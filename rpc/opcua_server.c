/* =====================================================================
 *  opcua_server.c  ——  OPC UA Server (契约 P4: 对外标准通道)
 *
 *  实现 movecontrol (linux-port-cnc 分支) doc/CNC_OPCUA_地址空间契约.md 定义的地址空间:
 *    ns=1;s=CNC.Machine.Status / CNC.Machine.{ActualSpeed,*Override} /
 *         CNC.Program.* / CNC.Alarm.* /
 *         CNC.Axis.<axis>.<attr> (轴对象 Browse 动态发现)
 *  方法: CNC.Program.Load/Start/Pause/Resume/Stop, CNC.System.Reset,
 *        CNC.Jog.Move — 回调直接调既有 SMC_* API (零运动逻辑重写)。
 *        CNC.Overtravel.Retreat/Stop (2026-12-04): 越程退限, 心跳语义 — 上位机
 *        周期性重发 Retreat 维持 150 RT 周期窗口, 失联由 RT 自动撤销; 详见方法注释。
 *
 *  设计要点:
 *    - 单后台线程 (模仿 rpc_event_server 先例), UA_Server_run_iterate 驱动
 *    - 变量节点全部 DataSource 回调: 读现拉 SnapshotHub (seqlock) /
 *      g_axis / g_parser_ctrl / EventLogger, 无缓存一致性问题
 *    - 写回调仅 3 个 override 节点, 钳制后调 SMC_SetOverride (-1=不改语义)
 *    - 契约单位 (§1): ActualSpeed = mm/min (快照 mm/s × 60), Override = % (快照 pct 原值);
 *      与上位机接口 ICncAxis 同单位, 适配器不再换算
 *    - SecurityPolicy None + 匿名 (与 movecontrol P2 客户端现状匹配,
 *      生产环境再启用 UA TLS, 见契约 §8)
 *
 *  @Context: 全模块 Non-RealTime Background Thread (独立 pthread)
 *  @Safe: malloc/阻塞 I/O/printf 均允许; 不触碰 RT 路径
 * ===================================================================== */

#include "opcua_server.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <pthread.h>
#include <stdatomic.h>
#include <unistd.h>
#include <time.h>
#include <ctype.h>
#include <math.h>            /* isfinite (SetPulsePerUnit 入参) */
#include <sys/stat.h>

#include "open62541.h"

#include "global_def.h"        /* g_axis/g_axis_map/g_parser_ctrl/g_current_line_no/... */
#include "snapshot_hub.h"      /* SnapshotHub_ReadLatest */
#include "event_logger.h"      /* EventLogger_ReadSince / GetWriteSeq */
#include "smc_api.h"           /* SMC_* API */
#include "laser_ctrl.h"        /* Laser (2026-09-03): g_laser_cfg 量程 (SetPower/SetGas 校验) */
#include "axis_cfg.h"          /* AXIS_NUM / FeedHoldState_t */
#include "smc_protocol.h"      /* SMC_MODE_SINGLE_BLOCK */
#include "gcode_parser.h"      /* ParserControl_t */
#include "global_def.h"        /* P3: g_axis / g_planner_config (CNC.Config 读) */
#include "plc_core.h"          /* P1-5: CNC.PLC watch 面 (status/snapshot) */
#include "periph_bus.h"        /* P1-5: F/G 区镜像 (atomic/seqlock 读) */
#include "kinematics.h"        /* P3: g_kin_config / KIN_HEAD_HEAD */
#include "param_store.h"       /* P3: CNC.Config 配置面 (写入即存 + WriteProtect) */
#include "overtravel.h"
#include "ecat_core.h"         /* 2026-11-27: ecat_servo_err_code (Axis.DriveAlarmCode) */

/* ---- 配置常量 ---- */
#define OPCUA_PORT              4840
#define OPCUA_NAMESPACE_INDEX   1
#define OPCUA_ALARM_MAX         8      /* Alarm.List 最多条数 (契约未定上限, 8 条够 HMI 显示) */
#define OPCUA_ALARM_SCAN_WIN    256    /* 报警扫描窗口 (最近 N 条事件) */
#define OPCUA_RESET_WAIT_MS     1000   /* System.Reset 等 parser 退出的上限 */

/* 程序根目录 (Syntec 生态同款: 共享文件系统 + 路径触发加载):
 * 上位把 .nc 写入共享目录 (SMB), Load 传 Windows 形式路径/裸文件名时
 * 取 basename 在此目录下回退查找。环境变量 SMC_PROGRAM_DIR 可覆盖。 */
#define CNC_PROGRAM_DIR_DEFAULT "/home/server/nc"

/* ---- 契约机器状态枚举 (契约 §1) ---- */
#define CNC_ST_IDLE    0
#define CNC_ST_RUN     1
#define CNC_ST_PAUSE   2
#define CNC_ST_ALARM   3
#define CNC_ST_RESET   4
#define CNC_ST_HOMING  5

/* ---- 契约操作模式枚举 (契约 §1) ---- */
#define CNC_MODE_AUTO  0
#define CNC_MODE_STEP  1

/* =====================================================================
 *  节点上下文 (静态池, 注册期分配, 运行期只读)
 * ===================================================================== */

typedef enum {
    OV_MACHINE_STATUS = 0,
    OV_MACHINE_MODE,
    OV_MACHINE_POWERON,
    OV_MACHINE_DATETIME,
    OV_PROGRAM_NAME,
    OV_PROGRAM_MAINNAME,
    OV_PROGRAM_CURRENTLINE,
    OV_PROGRAM_LINECOUNT,
    OV_ALARM_COUNT,
    OV_ALARM_LIST,
    OV_ACTUAL_SPEED,
    OV_FEED_OVERRIDE,
    OV_RAPID_OVERRIDE,
    OV_SPINDLE_OVERRIDE,
    OV_AXIS_ACTUAL_POS,
    OV_AXIS_CMD_POS,
    OV_AXIS_MECH_POS,
    OV_AXIS_PROG_POS,
    OV_AXIS_REMAIN_DIST,
    OV_AXIS_ACTIVE,
    OV_HOME_STATE,
    OV_HOME_PROGRESS,
    /* ---- P3 (2026-08-28): CNC.Config 配置面 (契约 §10) ---- */
    OV_CFG_MAX_SPEED,        /* 每轴 Double: 单轴最大速度 */
    OV_CFG_MAX_ACC,          /* 每轴 Double */
    OV_CFG_MAX_DEC,          /* 每轴 Double */
    OV_CFG_PPU,              /* 每轴 Double: 脉冲当量 */
    OV_CFG_AXIS_TYPE,        /* 每轴 Int32: 0=线性 1=旋转 */
    OV_CFG_EQ_RADIUS,        /* 每轴 Double: 旋转轴等效半径 */
    OV_CFG_SL_ENABLE,        /* 每轴 Int32: 软限位使能 */
    OV_CFG_SL_NEG,           /* 每轴 Double: 软限位负向 */
    OV_CFG_SL_POS,           /* 每轴 Double: 软限位正向 */
    OV_CFG_TOOL_LEN,         /* 全局 Double: 刀长 */
    OV_CFG_PIVOT_X,          /* 全局 Double */
    OV_CFG_PIVOT_Y,
    OV_CFG_PIVOT_Z,
    OV_CFG_CORNER_TOL,       /* 全局 Double: G64 拐角容差 */
    OV_CFG_CENTRI_ACC,       /* 全局 Double: 最大向心加速度 */
    OV_CFG_DIRTY,            /* 全局 Int32: 档案脏标志 */
    OV_CFG_WRITE_PROTECT,    /* 全局 Boolean RW: 写保护 (仿 Fanuc PWE) */
    /* ---- Laser (2026-09-03): CNC.Laser 状态面 (契约 §11, SMC_GetLaserState 同源) ---- */
    OV_LASER_ENABLE,         /* Int32: 主使能 (M3=1) */
    OV_LASER_SHUTTER,        /* Int32: 光闸 (M62=1) */
    OV_LASER_POWER_W,        /* Double: 当前功率 W (P-v 耦合后) */
    OV_LASER_FREQ_HZ,        /* Double: 频率 Hz */
    OV_LASER_GAS_SELECT,     /* Int32: 0=off 1=N2 2=O2 3=Air */
    OV_LASER_GAS_PRESSURE,   /* Double: 气压设定 bar (M13) */
    OV_LASER_INTERLOCK,      /* Int32: 互锁位图 */
    OV_LASER_EKILL,          /* Int32: 急停锁存 */
    OV_LASER_P_BASE,         /* Double: 基准功率 W */
    OV_LASER_V_ACTUAL,       /* Double: 瞬时速度 mm/s */
    OV_LASER_COUPLING_MODE,  /* Int32: 段级耦合模式 */
    OV_LASER_IS_PIERCING,    /* Int32: 穿孔中 (M64/M76) */
    OV_LASER_SEG_FLAGS,      /* Int32: 段工艺标记 bit0/b1 */
    OV_LASER_PIERCE_COUNT,   /* Int32: 累计穿孔次数 */
    OV_LASER_ON_TIME,        /* Int64: 累计出光 ms */
    /* ---- PLC (2026-09-12): CNC.PLC watch 面 (契约 §12, P1-5) ---- */
    OV_PLC_STATE,            /* Int32: 0=EMPTY 1=STOPPED 2=RUNNING 3=ERROR */
    OV_PLC_NVARS,            /* Int32: 用户变量数 */
    OV_PLC_NSTMTS,           /* Int32: 顶层语句数 */
    OV_PLC_TEXTLEN,          /* Int32: 程序文本字节 */
    OV_PLC_HEARTBEAT,        /* UInt32: 扫描周期计数 */
    OV_PLC_CYCLE_US,         /* UInt32: 最近周期耗时 µs */
    OV_PLC_ERR_LINE,         /* Int32: 运行期错误行 (0=无) */
    OV_PLC_ERR_MSG,          /* String */
    OV_PLC_F_PERIPHERAL_OK,  /* Int32: F 区镜像 (watch PLC 侧发布值) */
    OV_PLC_F_STATUS,         /* Int32 */
    OV_PLC_F_MCODE_FIN,      /* Int32 */
    OV_PLC_G_MCODE,          /* Int32: G 区镜像 (M 码握手调试) */
    OV_PLC_G_MCODE_STROBE,   /* Int32 */
    /* ---- 伺服状态 (2026-11-27, 契约 §24/§25) ---- */
    OV_AXIS_STATUS_WORD,     /* 每轴 UInt16: 主驱 CiA402 状态字原始值 */
    OV_AXIS_DRIVE_ALARM,     /* 每轴 Int32: 驱动器故障码 (0x603F), 诊断线程缓存 */
    OV_SAFETY_SERVO_OK,      /* Boolean: 全部已配置轴 Operation enabled 且总线无故障 */
    /* ---- MPG 手轮 (2026-12-02): CNC.Mpg 状态面 (SMC_MpgStatus 同源) ---- */
    OV_MPG_ACTIVE_AXIS,      /* String: 0=无轴选, 否则轴字母 */
    OV_MPG_ENABLED,          /* Boolean: 软使能 */
    OV_MPG_VEL_MODE,         /* Boolean: 0 位置模式 1 速度模式 */
    OV_MPG_DEVICE_STATE,     /* Int32: 0 无 1 虚拟 2 USB */
    OV_MPG_SCALE,            /* Double: 每计数位移 mm/count */
    OV_MPG_MOVING,           /* Boolean: RT 追目标规划器活动 */
    /* ---- 参考点 (2026-12-03): 快照 v7 镜像 ---- */
    OV_HOME_REFERENCED_MASK, /* UInt32: bit i = 轴 i G53 已建立参考 (全轴建立 = 可跑程序) */
    OV_AXIS_REFERENCED,      /* 每轴 Boolean: 该轴 G53 已建立 (0 = 只允许点动/手轮) */
    /* ---- 越程保护 (2026-12-04): CNC.Safety 状态 + CNC.Limit 诊断 ---- */
    OV_SAFETY_OT_LOCKED,     /* Boolean: 越程锁定 (运动被锁, 需复位 + 退限) */
    OV_SAFETY_OT_BRAKING,    /* Boolean: 组制动进行中 (退限须等其结束) */
    OV_SAFETY_OT_RETREATING, /* Boolean: 退限进行中 (制动中或退限命令活动) */
    OV_LIMIT_DIAG,           /* String[]: 逐 轴×方向 限位映射诊断行 (见 build_limit_diag) */
    /* ---- 2026-12-05: 警告/保护动作面 (severity >= WARN, 含手轮软限位钳位 0x0049/0x004F、
     *      闸门减速停 0x0048、点动被拒 0x0056 等) — Alarm.List 只收 >= ALARM, 这些看不到 ---- */
    OV_WARN_COUNT,           /* Int32: 当前警告条数 */
    OV_WARN_LIST,            /* String[]: 每行 "code|severity|source|text" (同 Alarm.List 契约) */
    /* ---- 2026-12-05: 退限拒绝原因 (OT_RETREAT_*, 见 inc/overtravel.h) ----
     * Retreat 方法的出参固定为 Boolean (add_method 硬编码), 原因码走独立变量节点,
     * 上位机在调用失败后读它给出可操作提示 (如"开关已释放 → 请直接复位")。 */
    OV_OT_LAST_REASON,       /* Int32: 最近一次退限请求的原因码 (0=受理) */
    /* ---- 2026-12-06: 回零配置读回 (契约 §18.1) — 读运行值 g_homing_cfg, 经
     *      SMC_GetHomingConfig / SMC_GetHomingAllConfig; 写走 Config.SetHoming / SetHomingOrder ---- */
    OV_CFG_HOME_ENABLE,      /* 每轴 Int32: 该轴回零已配置 */
    OV_CFG_HOME_METHOD,      /* 每轴 Int32: 回零方法 (当前只支持 35) */
    OV_CFG_HOME_SPEED,       /* 每轴 Double: 回零速度 mm/s (0 = 轴最大速度) */
    OV_CFG_HOME_DIRECTION,   /* 每轴 Int32: 1 或 -1 (method 35 的运动方向不取此值) */
    OV_CFG_HOME_TIMEOUT,     /* 每轴 Int32: 超时 ms */
    OV_CFG_HOMING_ORDER,     /* String: 回零顺序, 如 "ZXYBC"; 空串 = 未配置 */
    OV_CFG_HOMING_AUTO_INIT, /* Int32: 1 = 上电自动回零 */
    OV_CFG_KIN_APPLIED,      /* Boolean: [kinematics] 四项齐全且已应用 (false = RTCP 不可用) */
    /* ---- 手轮模拟 (2026-12-08): CNC.Mpg.Sim* 状态面 (SMC_HwVerifyStatus 同源, RT best-effort) ---- */
    OV_HWSIM_ACTIVE,         /* Boolean: 会话中 (SMC_MODE_HW_VERIFY 已置) */
    OV_HWSIM_STATE,          /* Int32: 0 未激活 / 1 静止待手轮 / 2 前进 / 3 倒退 / 4 收尾中 */
    OV_HWSIM_FLAGS,          /* Int32: bit0 已到路径末端 / bit1 历史环溢出 / bit2 正按规划剖面走 */
    OV_HWSIM_DIRECTION,      /* Int32: 自动前进/后退方向 0 停 / 1 前进 / 2 后退 */
    OV_HWSIM_SPEED,          /* Double: 实际速度 mm/s (带符号) */
    OV_HWSIM_POS,            /* Double: 当前位置沿路径的长度 mm (会话起点 = 0) */
    OV_HWSIM_DETENTS,        /* Int32: 累计格数 (带符号) */
    OV_HWSIM_MAX_SPEED,      /* Double: 模拟最高速度 mm/s */
    OV_HWSIM_LAST_RC,        /* Int32: 最近一次 Sim* 方法的内核返回码 (0=成功)。
                              * 方法出参固定 Boolean, 拒绝原因走本节点 (同退限
                              * LastRetreatReason 的做法), 上位机失败后读它给提示 */
    OV_KIND_COUNT
} OpcVarKind;

typedef enum {
    OM_PROGRAM_LOAD = 0,
    OM_PROGRAM_START,
    OM_PROGRAM_PAUSE,
    OM_PROGRAM_RESUME,
    OM_PROGRAM_STOP,
    OM_SYSTEM_RESET,
    OM_SYSTEM_ESTOP,
    OM_HOME_ALL,
    OM_HOME_AXIS,
    OM_HOME_ORDER,
    OM_JOG_MOVE,
    OM_JOG_MOVE_INC,
    /* v1.5 (2026-08-28): 当前位设为激活 WCS 零点 (main 时代 SetZero 语义) */
    OM_HOME_SET_ORIGIN,
    /* ---- P3: CNC.Config 方法 (返回 Int32 生效码, 契约 §10) ---- */
    OM_CONFIG_SET_DYNAMICS,
    OM_CONFIG_SET_SOFTLIMIT,
    OM_CONFIG_SET_PLANNER,
    OM_CONFIG_SET_KINEMATICS,
    OM_CONFIG_SET_PPU,
    OM_CONFIG_SAVE_PROFILE,
    /* ---- Laser (2026-09-03): CNC.Laser 方法 (Boolean out, 运行时工艺参数,
     *      刻意不入 config_cb — 不受 WriteProtect 写保护, 对齐 Fanuc HMI
     *      运行中调功率语义) ---- */
    OM_LASER_SET_POWER,
    OM_LASER_SET_FREQ,
    OM_LASER_SET_GAS,
    OM_LASER_SET_COUPLING,
    OM_LASER_CONFIG_GAS_RANGE,
    OM_LASER_CONFIG_MICRO_JOINT,
    OM_LASER_CONFIG_RANGE,
    /* ---- PLC (2026-09-12): CNC.PLC.ReadVar (watch 用户变量) ---- */
    OM_PLC_READVAR,
    /* ---- P1.5-2 (2026-09-15): CNC.PLC.ForceVar/ForceClear (调机工具,
    *      运行时语义 — 刻意不入写保护白名单外的 config 语义, 见 cb 闸门) ---- */
    OM_PLC_FORCEVAR,
    OM_PLC_FORCECLEAR,
    /* ---- MPG 手轮 (2026-12-02): CNC.Mpg 方法 (Boolean out, 运行时语义) ---- */
    OM_MPG_INJECT,
    OM_MPG_CONFIG,
    /* ---- 参考点 (2026-12-03): CNC.Home.SetReference (Int32 out = SMC_SetReference 返回码;
     *      改档案 + 重定义 G53 → 走 config_cb 写保护) ---- */
    OM_HOME_SET_REFERENCE,
    /* ---- 越程退限 (2026-12-04): CNC.Overtravel.Retreat/Stop (Boolean out, 心跳语义) ---- */
    OM_OVERTRAVEL_RETREAT,
    OM_OVERTRAVEL_STOP,
    /* ---- 回零配置 (2026-12-06, 契约 §18.2): 走 config_cb 写保护, Int32 生效码 ---- */
    OM_CONFIG_SET_HOMING,
    OM_CONFIG_SET_HOMING_ORDER,
    /* ---- 手轮模拟 (2026-12-08): CNC.Mpg.SimStart/SimStop/SimRun/SimConfig
     *      (Boolean out, 运行时语义 — 刻意不入写保护, 与 MPG/Laser 同类) ---- */
    OM_HWSIM_START,
    OM_HWSIM_STOP,
    OM_HWSIM_RUN,
    OM_HWSIM_CONFIG
} OpcMethodKind;

/* P3: 配置写保护 (server 级开关, 仿 Fanuc PWE 参数写使能)。
 * 默认 1=保护: 所有 CNC.Config Set 方法拒绝 (-2);
 * 客户端写 CNC.Config.WriteProtect=false 解锁。通道安全策略, 不入档案。 */
static int g_cfg_write_protect = 1;

/* 手轮模拟 (2026-12-08): 最近一次 CNC.Mpg.Sim* 方法的内核返回码 (0=成功)。
 * 方法出参固定 Boolean, 拒绝原因经 CNC.Mpg.SimLastRc 供上位机读取。
 * @Thread-Safety: server 线程方法回调单写单读 (open62541 server 单线程模型)。 */
static UA_Int32 g_hwsim_last_rc = 0;

typedef struct {
    uint8_t kind;      /* OpcVarKind / OpcMethodKind */
    int8_t  axis_idx;  /* 轴节点: g_axis 索引; 非轴节点 -1 */
} OpcNodeCtx;

/* 静态上下文池: 注册期线性分配。
 * P3 扩容: config 面 +53 变量 (9×5 轴 + 8 全局) + 6 方法 → var 192 / mtd 32
 * 2026-11-27 扩容: var 256 / mtd 64 — 契约 §28.1: 池满时节点被静默丢弃, 加节点前必须先扩
 * (此前 192 格约用 142; 本次加 Safety.ServoOk + 每轴 StatusWord/DriveAlarmCode 共 11 格) */
static OpcNodeCtx g_var_ctx_pool[288];
static int        g_var_ctx_n;
static OpcNodeCtx g_mtd_ctx_pool[64];
static int        g_mtd_ctx_n;

static OpcNodeCtx *var_ctx_new(uint8_t kind, int axis_idx)
{
    if ((size_t)g_var_ctx_n >= sizeof(g_var_ctx_pool) / sizeof(g_var_ctx_pool[0]))
        return NULL;
    OpcNodeCtx *c = &g_var_ctx_pool[g_var_ctx_n++];
    c->kind = kind;
    c->axis_idx = (int8_t)axis_idx;
    return c;
}

static OpcNodeCtx *mtd_ctx_new(uint8_t kind)
{
    if ((size_t)g_mtd_ctx_n >= sizeof(g_mtd_ctx_pool) / sizeof(g_mtd_ctx_pool[0]))
        return NULL;
    OpcNodeCtx *c = &g_mtd_ctx_pool[g_mtd_ctx_n++];
    c->kind = kind;
    c->axis_idx = -1;
    return c;
}

/* =====================================================================
 *  线程生命周期
 * ===================================================================== */

static _Atomic int        g_opcua_running;
static pthread_t          g_opcua_tid;
static UA_Server         *g_opcua_server;

/* =====================================================================
 *  业务辅助 (全部 Non-RT 安全读路径)
 * ===================================================================== */

/* @Context: Non-RealTime Background Thread
 * @Safe: SnapshotHub seqlock 读 + SMC 查询 API, 可阻塞。
 * 状态派生优先级: ALARM > HOMING > PAUSE > RUN > IDLE (契约枚举) */
static int32_t derive_machine_status(void)
{
    SMC_Snapshot_t snap = {0};   /* 兜底清零: 1000 次重试全落在写窗口时防 UB */
    SnapshotHub_ReadLatest(&snap);   /* -1 时 *out 亦是最后一次拷贝, best-effort */

    if (snap.sys_alarm_state == 1 || overtravel_locked())
        return CNC_ST_ALARM;

    int hstate = 0, haxis = 0;
    double hprog = 0.0;
    if (SMC_GetHomingState(&hstate, &haxis, &hprog) == 0 && (hstate == 1 || hstate == 2))
        return CNC_ST_HOMING;   /* PENDING / RUNNING */

    if (snap.parser_is_paused || snap.hold_state == HOLD_PAUSED)
        return CNC_ST_PAUSE;

    if (snap.parser_is_running || snap.is_moving)
        return CNC_ST_RUN;

    return CNC_ST_IDLE;
}

/* basename("路径") — 同时容忍 '/' 与 '\\' (Windows 客户端传入的路径) */
static const char *path_basename(const char *path)
{
    const char *p = strrchr(path, '/');
    const char *q = strrchr(path, '\\');
    if (q && (!p || q > p)) p = q;
    return p ? p + 1 : path;
}

/* Windows 盘符路径 → WSL 路径宽容转换 (仅当以 "X:" 开头才转换)
 * "D:\\a\\b.nc" / "D:/a/b.nc" → "/mnt/d/a/b.nc"; 已是 "/" 开头原样拷贝 */
static void path_to_wsl(const char *in, char *out, size_t outsz)
{
    if (in[0] == '\0') { out[0] = '\0'; return; }

    if (isalpha((unsigned char)in[0]) && in[1] == ':') {
        size_t o = 0;
        o += (size_t)snprintf(out, outsz, "/mnt/%c", (char)tolower((unsigned char)in[0]));
        for (size_t i = 2; in[i] != '\0' && o + 1 < outsz; i++) {
            char c = (in[i] == '\\') ? '/' : in[i];
            out[o++] = c;
        }
        out[o] = '\0';
        return;
    }
    snprintf(out, outsz, "%s", in);
}

/* 程序路径解析 (Syntec 生态对等: 共享文件系统 + 路径触发):
 *   1. 输入先经 path_to_wsl 规范化 (盘符 → /mnt/…)
 *   2. Linux 绝对路径且文件存在 → 原样
 *   3. 否则取 basename → 程序根目录 (SMC_PROGRAM_DIR 或默认) 下查找
 *      (上位经 SMB 共享写入的文件按文件名命中, 传 Windows 路径/UNC/
 *       裸文件名均可)
 *   4. 都未命中 → 返回规范化路径 (SMC_LoadProgram 报错, 路径明确) */
static void resolve_program_path(const char *in, char *out, size_t outsz)
{
    static const char *prog_dir;      /* 首次调用缓存 */
    if (!prog_dir) {
        const char *env = getenv("SMC_PROGRAM_DIR");
        prog_dir = (env && env[0]) ? env : CNC_PROGRAM_DIR_DEFAULT;
    }

    char norm[512];
    path_to_wsl(in, norm, sizeof(norm));

    struct stat st;
    if (norm[0] == '/' && stat(norm, &st) == 0) {
        snprintf(out, outsz, "%s", norm);
        return;
    }

    const char *base = path_basename(norm);
    if (base[0] != '\0' && base[0] != '/') {
        char cand[512];
        snprintf(cand, sizeof(cand), "%s/%s", prog_dir, base);
        if (stat(cand, &st) == 0) {
            snprintf(out, outsz, "%s", cand);
            return;
        }
    }

    snprintf(out, outsz, "%s", norm);
}

/* Alarm.List 缓存: EventLogger 无新事件时跳过重扫 (读回调可能 10ms 级采样) */
static char     g_alarm_cache[OPCUA_ALARM_MAX + 4*AXIS_NUM][224];
static int      g_alarm_cache_n;
static uint64_t g_alarm_cache_seq;

/* @Context: Non-RealTime Background Thread (OPC UA server)
 * @Safe: 原子读 + 直接读 RT 单写者字段 (best-effort, 撕裂仅影响一帧判定)。
 * 机器当前是否"健康且空闲": 无系统报警 / 无轴故障锁存 / 无总线故障 / 无越程锁存 /
 * 无进行中的 MPG 保护动作 (追目标规划器活动 或 软限位钳位锁存) / 无程序运行。
 *
 * 用途 (2026-12-05): Alarm.List / WarnList 是"当前"视图, 但由事件窗口构造, 清空只认
 *   0x0041; 而 0x0041 仅由 RT 在**系统报警复位**路径推送 (ecat_core.c),
 *   SMC_ClearAlarm 只在 alarm||overtravel_locked() 时才提交 api_alarm_reset。
 *   → 仅轴故障锁存 (无系统报警) 的场景复位后不推 0x0041, 事件窗口里的旧条目永久残留,
 *   HMI 表现为"复位完成但列表不清"。健康空闲时把两张表判空 = 语义正确 (没有当前问题
 *   就不该有行), 且不会隐藏正在进行的保护动作 (钳位/规划器活动时本函数返回 0)。 */
static int machine_healthy_idle(void)
{
    if (atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire) != 0) return 0;
    uint32_t cfg = atomic_load_explicit(&g_servo_config_mask, memory_order_acquire);
    uint32_t lt  = atomic_load_explicit(&g_servo_latched_mask, memory_order_acquire);
    if (lt & cfg) return 0;
    if (atomic_load_explicit(&g_servo_bus_fault, memory_order_acquire) != 0) return 0;
    if (overtravel_locked()) return 0;
    if (g_interpolator.mpg_active || g_interpolator.mpg_clamp_latched) return 0;
    if (g_parser_ctrl.is_running) return 0;
    return 1;
}

/* @Context: Non-RealTime Background Thread
 * @Safe: EventLogger 多读者安全。扫最近 OPCUA_ALARM_SCAN_WIN 条事件,
 *        收集 severity>=ALARM 的最后 OPCUA_ALARM_MAX 条, 格式
 *        "code|severity|source|text" (契约 §3)。
 * @return 缓存内报警条数 (0=无报警) */
static int build_event_alarm_list(void)
{
    uint64_t wseq = EventLogger_GetWriteSeq();
    /* 实时状态门控 (2026-12-05): 健康空闲 → 当前无报警, 事件窗口里的旧条目一律不上表 */
    if (machine_healthy_idle()) {
        g_alarm_cache_n   = 0;
        g_alarm_cache_seq = wseq;
        return 0;
    }
    if (wseq == g_alarm_cache_seq)
        return g_alarm_cache_n;

    g_alarm_cache_n = 0;
    g_alarm_cache_seq = wseq;

    uint64_t from = (wseq > OPCUA_ALARM_SCAN_WIN) ? (wseq - OPCUA_ALARM_SCAN_WIN) : 0;
    SmcEvent_t ev[EVENT_READ_MAX];
    while (from < wseq) {
        uint64_t next = 0;
        int got = EventLogger_ReadSince(from, ev, EVENT_READ_MAX, &next);
        if (got <= 0) break;   /* 覆盖/异常, 停止扫描 */
        for (int i = 0; i < got; i++) {
            /* 0x0041 = 报警已清除 (RT 确认, ecat_core.c:668 推送):
             * 扫描为旧→新单向, 遇清除标记即清空已收集条目 — 更早的 ALARM
             * 事件视为历史, 不再上 Alarm.List。否则复位后列表残留最近
             * 256 条窗口内的旧报警, HMI 上表现为"报警永不消失"。 */
            if (ev[i].source == SOURCE_MANUAL
                && (ev[i].code == 0x0041 || ev[i].code == 0x0042)) {
                g_alarm_cache_n = 0;
                continue;
            }
            if (ev[i].severity < SEVERITY_ALARM) continue;
            /* The live latch supplies these rows, including after acknowledgment. */
            if (ev[i].source == SOURCE_DRIVE && (ev[i].code == 0x0060 || ev[i].code == 0x0061)) continue;
            if (g_alarm_cache_n == OPCUA_ALARM_MAX) {
                /* 滚动: 丢最旧, 留最新 */
                memmove(g_alarm_cache[0], g_alarm_cache[1],
                        sizeof(g_alarm_cache[0]) * (OPCUA_ALARM_MAX - 1));
                g_alarm_cache_n--;
            }
            snprintf(g_alarm_cache[g_alarm_cache_n], sizeof(g_alarm_cache[0]),
                     "%u|%u|%u|%s",
                     (unsigned)ev[i].code, (unsigned)ev[i].severity,
                     (unsigned)ev[i].source, ev[i].message);
            g_alarm_cache_n++;
        }
        if (next <= from) break;
        from = next;
    }
    return g_alarm_cache_n;
}

/* ---- 警告/保护动作面 (2026-12-05) ----
 * 与 build_event_alarm_list 同语义 (最近 OPCUA_ALARM_SCAN_WIN 条窗口 / 遇 0x0041 清空 /
 * 最多 OPCUA_ALARM_MAX 条滚动), 唯一差别是 severity 门槛降到 SEVERITY_WARN:
 * 手轮软限位钳位 0x0049/0x004F、闸门减速停 0x0048、点动被拒 0x0056、回零目标越限
 * 等"保护动作"此前只推 WARN, 进不了 Alarm.List, HMI 完全看不到。
 * 刻意与报警路径分开实现 (各自独立缓存), 不改动已验证的 Alarm.List 行为。 */
static char     g_warn_cache[OPCUA_ALARM_MAX][224];
static int      g_warn_cache_n;
static uint64_t g_warn_cache_seq;

/* @Context: Non-RealTime Background Thread (OPC UA server)
 * @Safe: EventLogger 多读者安全。
 * @return 缓存内警告条数 (0=无) */
static int build_warn_list(void)
{
    uint64_t wseq = EventLogger_GetWriteSeq();
    /* 注意 (2026-12-05): 警告面**不做**实时状态门控 — 手轮顶到软限位后目标落定,
     * mpg_active / mpg_clamp_latched 归零, 门控会把刚发生的保护动作立刻清掉
     * (表现为"不点复位也自动刷新")。警告面语义 = 最近保护动作记录, 保留到
     * 复位标记 (0x0041 / 0x0042) 或 8 条滚动淘汰。 */
    if (wseq == g_warn_cache_seq) return g_warn_cache_n;

    g_warn_cache_n   = 0;
    g_warn_cache_seq = wseq;

    uint64_t from = (wseq > OPCUA_ALARM_SCAN_WIN) ? (wseq - OPCUA_ALARM_SCAN_WIN) : 0;
    SmcEvent_t ev[EVENT_READ_MAX];
    while (from < wseq) {
        uint64_t next = 0;
        int got = EventLogger_ReadSince(from, ev, EVENT_READ_MAX, &next);
        if (got <= 0) break;
        for (int i = 0; i < got; i++) {
            /* 0x0041 = RT 确认报警已清除 / 0x0042 = UI 复位请求 (非 RT 标记):
             * 清空更早条目 (视图 = "当前") */
            if (ev[i].source == SOURCE_MANUAL
                && (ev[i].code == 0x0041 || ev[i].code == 0x0042)) {
                g_warn_cache_n = 0;
                continue;
            }
            if (ev[i].severity < SEVERITY_WARN) continue;
            if (g_warn_cache_n == OPCUA_ALARM_MAX) {
                memmove(g_warn_cache[0], g_warn_cache[1],
                        sizeof(g_warn_cache[0]) * (OPCUA_ALARM_MAX - 1));
                g_warn_cache_n--;
            }
            snprintf(g_warn_cache[g_warn_cache_n], sizeof(g_warn_cache[0]),
                     "%u|%u|%u|%s",
                     (unsigned)ev[i].code, (unsigned)ev[i].severity,
                     (unsigned)ev[i].source, ev[i].message);
            g_warn_cache_n++;
        }
        if (next <= from) break;
        from = next;
    }
    return g_warn_cache_n;
}

// @Context: Non-RealTime Background Thread (OPC UA server).
// Keep the four-field alarm contract. Each mechanical letter/direction/cause
// gets a stable number independent of profile order and the phase text.
static int build_alarm_list(void)
{
    int n = build_event_alarm_list();
    for (int a = 0; a < AXIS_NUM; ++a) {
        for (int d = 0; d < 2; ++d) {
            unsigned state = overtravel_alarm_state(a, d);
            char axis = g_axis[a].axis_name[0];
            if (axis < 'A' || axis > 'Z') continue;
            int id = 2*(axis - 'A') + d;
            char sign = d ? '-' : '+';
            if (state & OT_TRIPPED) {
                const char *phase = state & OT_BRAKING ? "正在制动" :
                    state & OT_INVALID ? "输入未知，禁止退限" :
                    !(state & OT_ACTIVE) ? "开关已释放，报警仍锁存" :
                    state & OT_RETREAT ? "开关仍有效，仅允许反向退限" :
                    "开关仍有效，运动已锁定";
                snprintf(g_alarm_cache[n++], sizeof(g_alarm_cache[0]),
                         "%u|%u|%u|%c%c 限位触发：%s", 0x6000u + id,
                         SEVERITY_ALARM, SOURCE_DRIVE, axis, sign, phase);
            }
            if (state & OT_LOST) {
                snprintf(g_alarm_cache[n++], sizeof(g_alarm_cache[0]),
                         "%u|%u|%u|%c%c 限位输入失效：%s", 0x6100u + id,
                         SEVERITY_ALARM, SOURCE_DRIVE, axis, sign,
                         state & OT_INVALID ? "输入未知，运动已锁定" : "输入已恢复，报警仍锁存");
            }
        }
    }
    return n;
}

/* 限位诊断行缓存: 每个已配置拓扑的 轴×方向 一行 (条数随拓扑固定, 客户端可据此判稳) */
static char g_limit_diag_cache[2 * AXIS_NUM][128];

/* @Context: Non-RealTime Background Thread (OPC UA server)
 * @Safe: SMC_QueryLimitDiag 走 Non-RT 诊断路径 (GL10 快照 / 伺服 0x60FD 样本);
 *        limit_map_runtime() 初始化后只读; overtravel_alarm_state 为单次原子读。
 * 行格式: "<轴><+|->|<state>|<slave>|<input>|<level>|<raw>|<stop_distance>|<alarm>"
 *   state  = 0 未配置 / 1 未知 / 2 正常 / 3 触发 (LimitResult_t)
 *   input  = di1..di4 / nl / pl / gl10_chN ("-" = 未配置)
 *   level  = high / low / func (nl·pl 功能位不反相) / "-"
 *   raw    = 来源站输入字原值 (8 位十六进制)
 *   alarm  = overtravel_alarm_state 位图 (十六进制; 1=已触发 2=输入失效 4=仍有效
 *            8=输入未知 16=制动中 32=可退限)
 * @return 行数 (0 = 诊断读取失败) */
static int build_limit_diag(void)
{
    static const char *inp_names[] = { "-", "di1", "di2", "di3", "di4", "nl", "pl" };
    SmcLimitDiagEntry_t e[2 * AXIS_NUM];
    if (SMC_QueryLimitDiag(e) != 0) return 0;
    /* limit_map_eval 形参退化为行指针 (*)[2]; runtime 表返回 (*)[AXIS_NUM][2]
     * 指向同一平铺块, 此处对齐类型 (与 smc_api.c SMC_QueryLimitDiag 同款) */
    const LimitSrcCfg_t (*cfg)[2] = (const LimitSrcCfg_t (*)[2])limit_map_runtime();
    int n = 0;
    for (int i = 0; i < AXIS_NUM; ++i) {
        if (!g_axis[i].slave_count) continue;
        char axis = g_axis[i].axis_name[0];
        if (axis < 'A' || axis > 'Z') continue;
        for (int d = 0; d < 2; ++d) {
            const LimitSrcCfg_t *c = &cfg[i][d];
            const SmcLimitDiagEntry_t *x = &e[i * 2 + d];
            char iname[16];
            if (!c->configured)
                snprintf(iname, sizeof(iname), "-");
            else if (limit_is_gl10(c->input))
                snprintf(iname, sizeof(iname), "gl10_ch%d", c->input - LMIN_GL10_CH1 + 1);
            else
                snprintf(iname, sizeof(iname), "%s",
                         (c->input >= 1 && c->input <= 6) ? inp_names[c->input] : "?");
            const char *level = !c->configured ? "-"
                              : (c->input == LMIN_NL || c->input == LMIN_PL) ? "func"
                              : (c->active_high ? "high" : "low");
            snprintf(g_limit_diag_cache[n++], sizeof(g_limit_diag_cache[0]),
                     "%c%c|%u|%d|%s|%s|%08x|%g|%x",
                     axis, d ? '-' : '+', (unsigned)x->result,
                     c->configured ? c->slave : 0, iname, level,
                     (unsigned)x->raw_word, c->stop_distance,
                     overtravel_alarm_state(i, d));
        }
    }
    return n;
}


/* ISO8601 UTC 时间串 */
static void format_datetime(char *out, size_t outsz)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    struct tm tm;
    gmtime_r(&ts.tv_sec, &tm);
    snprintf(out, outsz, "%04d-%02d-%02dT%02d:%02d:%02dZ",
             tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
             tm.tm_hour, tm.tm_min, tm.tm_sec);
}

/* 开机时长 "12h30m" (契约 §1) */
static void format_poweron(char *out, size_t outsz, const SMC_Snapshot_t *snap)
{
    uint64_t total_min = (uint64_t)(snap->uptime_ms / 60000.0);
    snprintf(out, outsz, "%lluh%llum",
             (unsigned long long)(total_min / 60),
             (unsigned long long)(total_min % 60));
}

/* =====================================================================
 *  DataSource 读/写回调
 * ===================================================================== */

/* @Context: Non-RealTime Background Thread (server 线程 Read/采样)
 * @Safe: SnapshotHub seqlock 读 + 静态缓存读, 无阻塞无分配语义
 *        (setScalarCopy/setArrayCopy 内部分配由 server 统一释放)。
 * 错误约定 (v1.5.3): 状态码写入 value->status, 返回值仅用于日志。 */
static UA_StatusCode
opcua_ds_read(UA_Server *server, const UA_NodeId *sessionId, void *sessionContext,
              const UA_NodeId *nodeId, void *nodeContext,
              UA_Boolean includeSourceTimeStamp, const UA_NumericRange *range,
              UA_DataValue *value)
{
    (void)server; (void)sessionId; (void)sessionContext; (void)nodeId; (void)range;
    OpcNodeCtx *ctx = (OpcNodeCtx *)nodeContext;
    if (!ctx) {
        value->hasStatus = true;
        value->status = UA_STATUSCODE_BADINTERNALERROR;
        return UA_STATUSCODE_GOOD;
    }

    /* 大多数节点要快照; 一次性取一份 (seqlock 保证一致性) */
    SMC_Snapshot_t snap = {0};
    SnapshotHub_ReadLatest(&snap);

    UA_StatusCode sc = UA_STATUSCODE_GOOD;
    char buf[160];

    switch ((OpcVarKind)ctx->kind) {

    /* ---- PLC (2026-09-12): CNC.PLC watch 面 (plc_core status / F-G 区镜像) ---- */
    case OV_PLC_STATE:
    case OV_PLC_NVARS:
    case OV_PLC_NSTMTS:
    case OV_PLC_TEXTLEN:
    case OV_PLC_HEARTBEAT:
    case OV_PLC_CYCLE_US:
    case OV_PLC_ERR_LINE:
    case OV_PLC_F_PERIPHERAL_OK:
    case OV_PLC_F_STATUS:
    case OV_PLC_F_MCODE_FIN:
    case OV_PLC_G_MCODE:
    case OV_PLC_G_MCODE_STROBE: {
        PlcCoreStatus_t st;
        plc_core_get_status(&st);
        UA_Int32 v = 0;
        switch ((OpcVarKind)ctx->kind) {
        case OV_PLC_STATE:     v = (UA_Int32)st.state;    break;
        case OV_PLC_NVARS:     v = (UA_Int32)st.n_vars;   break;
        case OV_PLC_NSTMTS:    v = (UA_Int32)st.n_stmts;  break;
        case OV_PLC_TEXTLEN:   v = (UA_Int32)st.text_len; break;
        case OV_PLC_HEARTBEAT: v = (UA_Int32)st.heartbeat; break;
        case OV_PLC_CYCLE_US:  v = (UA_Int32)st.cycle_us; break;
        case OV_PLC_ERR_LINE:  v = (UA_Int32)st.err_line; break;
        default: break;    /* F/G 镜像走下方 atomic 读 */
        }
        if ((OpcVarKind)ctx->kind == OV_PLC_F_PERIPHERAL_OK)
            v = (UA_Int32)atomic_load_explicit(&PeriphBus_GetF()->peripheral_ok,
                                               memory_order_acquire);
        else if ((OpcVarKind)ctx->kind == OV_PLC_F_STATUS)
            v = (UA_Int32)atomic_load_explicit(&PeriphBus_GetF()->f_status,
                                               memory_order_acquire);
        else if ((OpcVarKind)ctx->kind == OV_PLC_F_MCODE_FIN)
            v = (UA_Int32)atomic_load_explicit(&PeriphBus_GetF()->mcode_fin,
                                               memory_order_acquire);
        else if ((OpcVarKind)ctx->kind == OV_PLC_G_MCODE
                 || (OpcVarKind)ctx->kind == OV_PLC_G_MCODE_STROBE) {
            PeriphG_t g;
            if (PeriphBus_ReadG(&g) == 0)
                v = ((OpcVarKind)ctx->kind == OV_PLC_G_MCODE)
                    ? g.mcode_value : g.mcode_strobe;
        }
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    case OV_PLC_ERR_MSG: {
        PlcCoreStatus_t st;
        plc_core_get_status(&st);
        UA_String s = UA_STRING(st.err_msg);
        sc = UA_Variant_setScalarCopy(&value->value, &s, &UA_TYPES[UA_TYPES_STRING]);
        break;
    }

    /* ---- Laser (2026-09-03): Int32 组 (SMC_GetLaserState 同源, 未配置全零) ---- */
    case OV_LASER_ENABLE:
    case OV_LASER_SHUTTER:
    case OV_LASER_GAS_SELECT:
    case OV_LASER_INTERLOCK:
    case OV_LASER_EKILL:
    case OV_LASER_COUPLING_MODE:
    case OV_LASER_IS_PIERCING:
    case OV_LASER_SEG_FLAGS:
    case OV_LASER_PIERCE_COUNT: {
        SmcGetLaserStateRes r;
        memset(&r, 0, sizeof(r));      /* 未配置 (ret=-1) 时全零呈现 */
        (void)SMC_GetLaserState(&r);
        UA_Int32 v = 0;
        switch ((OpcVarKind)ctx->kind) {
        case OV_LASER_ENABLE:       v = (UA_Int32)r.enable;          break;
        case OV_LASER_SHUTTER:      v = (UA_Int32)r.shutter;         break;
        case OV_LASER_GAS_SELECT:   v = (UA_Int32)r.gas_select;      break;
        case OV_LASER_INTERLOCK:    v = (UA_Int32)r.interlock;       break;
        case OV_LASER_EKILL:        v = (UA_Int32)r.emergency_kill;  break;
        case OV_LASER_COUPLING_MODE:v = (UA_Int32)r.coupling_mode_rt;break;
        case OV_LASER_IS_PIERCING:  v = (UA_Int32)r.is_piercing;     break;
        case OV_LASER_SEG_FLAGS:    v = (UA_Int32)r.current_seg_flags;break;
        default:                    v = (UA_Int32)r.pierce_count;    break;
        }
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    /* ---- Laser: Double 组 ---- */
    case OV_LASER_POWER_W:
    case OV_LASER_FREQ_HZ:
    case OV_LASER_GAS_PRESSURE:
    case OV_LASER_P_BASE:
    case OV_LASER_V_ACTUAL: {
        SmcGetLaserStateRes r;
        memset(&r, 0, sizeof(r));
        (void)SMC_GetLaserState(&r);
        UA_Double v = 0.0;
        switch ((OpcVarKind)ctx->kind) {
        case OV_LASER_POWER_W:      v = (UA_Double)r.power_w;          break;
        case OV_LASER_FREQ_HZ:      v = (UA_Double)r.freq_hz;          break;
        case OV_LASER_GAS_PRESSURE: v = (UA_Double)r.gas_pressure_bar; break;
        case OV_LASER_P_BASE:       v = (UA_Double)r.P_base_w;         break;
        default:                    v = (UA_Double)r.v_actual_mm_s;    break;
        }
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    /* ---- Laser: Int64 出光时长 ---- */
    case OV_LASER_ON_TIME: {
        SmcGetLaserStateRes r;
        memset(&r, 0, sizeof(r));
        (void)SMC_GetLaserState(&r);
        UA_Int64 v = (UA_Int64)r.laser_on_time_ms;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT64]);
        break;
    }

    case OV_MACHINE_STATUS: {
        UA_Int32 v = (UA_Int32)derive_machine_status();
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    case OV_MACHINE_MODE: {
        /* 契约 §1: 0=AUTO 1=STEP...; 映射 single_block 位 → STEP */
        UA_Int32 v = (snap.mode_flags & SMC_MODE_SINGLE_BLOCK) ? CNC_MODE_STEP : CNC_MODE_AUTO;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    case OV_MACHINE_POWERON: {
        format_poweron(buf, sizeof(buf), &snap);
        UA_String s = UA_STRING(buf);
        sc = UA_Variant_setScalarCopy(&value->value, &s, &UA_TYPES[UA_TYPES_STRING]);
        break;
    }
    case OV_MACHINE_DATETIME: {
        format_datetime(buf, sizeof(buf));
        UA_String s = UA_STRING(buf);
        sc = UA_Variant_setScalarCopy(&value->value, &s, &UA_TYPES[UA_TYPES_STRING]);
        break;
    }

    case OV_PROGRAM_NAME:
    case OV_PROGRAM_MAINNAME: {
        /* 加载/运行中显示程序文件名, 空闲时空串 (契约未定义空态哨兵) */
        const char *base = path_basename(g_parser_ctrl.filepath);
        UA_String s = UA_STRING((char *)base);
        sc = UA_Variant_setScalarCopy(&value->value, &s, &UA_TYPES[UA_TYPES_STRING]);
        break;
    }
    case OV_PROGRAM_CURRENTLINE: {
        UA_Int32 v = g_current_line_no;   /* parser 写, 1-based */
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    case OV_PROGRAM_LINECOUNT: {
        UA_Int32 v = g_program_total_lines;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }

    case OV_ALARM_COUNT: {
        UA_Int32 v = (UA_Int32)build_alarm_list();
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    case OV_ALARM_LIST: {
        int n = build_alarm_list();
        if (n > 0) {
            UA_String arr[OPCUA_ALARM_MAX + 4*AXIS_NUM];
            for (int i = 0; i < n; i++)
                arr[i] = UA_STRING(g_alarm_cache[i]);
            /* 深拷贝, 栈数组指向静态缓存无需释放 */
            sc = UA_Variant_setArrayCopy(&value->value, arr, (size_t)n,
                                         &UA_TYPES[UA_TYPES_STRING]);
        } else {
            /* 无报警: 带 type 的 0 长度 String 数组 (哨兵, clear 时掩码安全)。
             * 不能返回全空 variant — open62541 检查 "空值只允许 BaseDataType"
             * (dataType=String 会 BadInternalError)。valueRank=-2 (Any) 下
             * 哨兵数组通过 typecheck (实证 mini 复现)。 */
            UA_Variant_setArray(&value->value, UA_EMPTY_ARRAY_SENTINEL, 0,
                                &UA_TYPES[UA_TYPES_STRING]);
            sc = UA_STATUSCODE_GOOD;
        }
        break;
    }

    case OV_WARN_COUNT: {
        UA_Int32 v = (UA_Int32)build_warn_list();
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    case OV_OT_LAST_REASON: {
        /* 退限拒绝原因码 (OT_RETREAT_*): 0=受理; 上位机失败后读它给可操作提示 */
        UA_Int32 v = (UA_Int32)overtravel_last_retreat_reason();
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    case OV_WARN_LIST: {
        int n = build_warn_list();
        if (n > 0) {
            UA_String arr[OPCUA_ALARM_MAX];
            for (int i = 0; i < n; i++)
                arr[i] = UA_STRING(g_warn_cache[i]);
            sc = UA_Variant_setArrayCopy(&value->value, arr, (size_t)n,
                                         &UA_TYPES[UA_TYPES_STRING]);
        } else {
            /* 同 Alarm.List: 0 长度带 type 哨兵数组 (空 variant 会被 open62541 拒) */
            UA_Variant_setArray(&value->value, UA_EMPTY_ARRAY_SENTINEL, 0,
                                &UA_TYPES[UA_TYPES_STRING]);
            sc = UA_STATUSCODE_GOOD;
        }
        break;
    }

    case OV_ACTUAL_SPEED: {
        /* 契约单位 mm/min = snapshot mm/s × 60 */
        UA_Double v = snap.v_current_mm_s * 60.0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_FEED_OVERRIDE: {
        UA_Double v = (UA_Double)snap.feed_override_pct;   /* 契约单位 % */
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_RAPID_OVERRIDE: {
        UA_Double v = (UA_Double)snap.rapid_override_pct;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_SPINDLE_OVERRIDE: {
        UA_Double v = (UA_Double)snap.spindle_override_pct;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }

    case OV_AXIS_ACTUAL_POS:
    case OV_AXIS_CMD_POS:
    case OV_AXIS_MECH_POS: {
        /* v1: 反馈位置字段尚未回写 (sim/实机均指令坐标), 三者同源 machine_pos;
         * 实机编码器反馈接入后 ACTUAL 切换 g_axis[i].actual_pos / pulse_per_unit */
        UA_Double v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                      ? snap.machine_pos[ctx->axis_idx] : 0.0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_AXIS_PROG_POS: {
        UA_Double v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                      ? snap.logical_pos[ctx->axis_idx] : 0.0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_AXIS_REMAIN_DIST: {
        UA_Double v = 0.0;
        if (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
            v = snap.target_pos[ctx->axis_idx] - snap.machine_pos[ctx->axis_idx];
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_AXIS_ACTIVE: {
        /* 2026-11-27: 改读快照 v5 的就绪掩码 (RT 逐轴状态机汇总)。
         * 此前读 g_axis[].is_enabled, 而该字段从未被写入 → 本节点恒 false。 */
        UA_Boolean v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                       ? (UA_Boolean)((snap.servo_ready_mask >> ctx->axis_idx) & 1u)
                       : false;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_BOOLEAN]);
        break;
    }
    case OV_AXIS_STATUS_WORD: {
        UA_UInt16 v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                      ? snap.axis_status_word[ctx->axis_idx] : 0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_UINT16]);
        break;
    }
    case OV_AXIS_DRIVE_ALARM: {
        /* 诊断线程缓存的 0x603F: 0=无故障, >0=故障码, -1=读取失败, -2=使能超时 */
        UA_Int32 v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                     ? ecat_servo_err_code(ctx->axis_idx, 0) : 0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    case OV_SAFETY_SERVO_OK: {
        UA_Boolean v = (snap.servo_config_mask != 0
                        && snap.servo_ready_mask == snap.servo_config_mask
                        && snap.bus_fault == 0);
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_BOOLEAN]);
        break;
    }

    /* ---- 越程保护 (2026-12-04): 三个状态量直读 overtravel_* 原子字, 不经快照
     * (锁存/制动/退限是 RT 单写者的即时状态, 上位机据此决定何时复位/退限/停)。 ---- */
    case OV_SAFETY_OT_LOCKED: {
        UA_Boolean v = (UA_Boolean)(overtravel_locked() != 0);
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_BOOLEAN]);
        break;
    }
    case OV_SAFETY_OT_BRAKING: {
        UA_Boolean v = (UA_Boolean)(overtravel_braking() != 0);
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_BOOLEAN]);
        break;
    }
    case OV_SAFETY_OT_RETREATING: {
        UA_Boolean v = (UA_Boolean)(overtravel_moving() != 0);
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_BOOLEAN]);
        break;
    }
    case OV_LIMIT_DIAG: {
        int n = build_limit_diag();
        if (n > 0) {
            UA_String arr[2 * AXIS_NUM];
            for (int i = 0; i < n; i++)
                arr[i] = UA_STRING(g_limit_diag_cache[i]);
            sc = UA_Variant_setArrayCopy(&value->value, arr, (size_t)n,
                                         &UA_TYPES[UA_TYPES_STRING]);
        } else {
            /* 同 Alarm.List: 带 type 的 0 长度 String 数组哨兵 (valueRank=-2) */
            UA_Variant_setArray(&value->value, UA_EMPTY_ARRAY_SENTINEL, 0,
                                &UA_TYPES[UA_TYPES_STRING]);
            sc = UA_STATUSCODE_GOOD;
        }
        break;
    }

    /* ---- MPG 手轮 (2026-12-02): 面板状态面。
     * active_axis/moving/device_state 读快照 v6 (RT 同源);
     * enabled/vel_mode/scale 读 SMC_MpgStatus (共享快照, snapshot 未含)。 ---- */
    case OV_MPG_ACTIVE_AXIS: {
        /* 快照 v6 的 mpg_axis = 轴字母 ('A'..'Z') 或 0=无轴选 */
        char buf[2] = { '-', '\0' };
        if (snap.mpg_axis >= 'A' && snap.mpg_axis <= 'Z') buf[0] = (char)snap.mpg_axis;
        UA_String s = UA_STRING(buf);
        sc = UA_Variant_setScalarCopy(&value->value, &s, &UA_TYPES[UA_TYPES_STRING]);
        break;
    }
    case OV_MPG_ENABLED: {
        SmcMpgStatusRes st; memset(&st, 0, sizeof(st));
        SMC_MpgStatus(&st);
        UA_Boolean v = (UA_Boolean)(st.enabled != 0);
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_BOOLEAN]);
        break;
    }
    case OV_MPG_VEL_MODE: {
        SmcMpgStatusRes st; memset(&st, 0, sizeof(st));
        SMC_MpgStatus(&st);
        UA_Boolean v = (UA_Boolean)(st.vel_mode != 0);
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_BOOLEAN]);
        break;
    }
    case OV_MPG_DEVICE_STATE: {
        /* 0=无设备 1=虚拟注入 2=USB 手轮 */
        UA_Int32 v = (UA_Int32)snap.mpg_device_state;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    case OV_MPG_SCALE: {
        SmcMpgStatusRes st; memset(&st, 0, sizeof(st));
        SMC_MpgStatus(&st);
        sc = UA_Variant_setScalarCopy(&value->value, &st.scale_mm, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_MPG_MOVING: {
        UA_Boolean v = (UA_Boolean)(snap.mpg_moving != 0);
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_BOOLEAN]);
        break;
    }

    /* ---- 手轮模拟 (2026-12-08): CNC.Mpg.Sim* 状态面, SMC_HwVerifyStatus 同源
     * (g_hwsim 为 RT 单写者, 此处 best-effort 读, 仅显示用)。
     * @Thread-Safety: 只读; active 取快照 mode_flags (与 Machine.Mode 同源)。 ---- */
    case OV_HWSIM_ACTIVE: {
        UA_Boolean v = (UA_Boolean)((snap.mode_flags & SMC_MODE_HW_VERIFY) != 0);
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_BOOLEAN]);
        break;
    }
    case OV_HWSIM_STATE:
    case OV_HWSIM_FLAGS:
    case OV_HWSIM_DIRECTION:
    case OV_HWSIM_SPEED:
    case OV_HWSIM_POS:
    case OV_HWSIM_DETENTS:
    case OV_HWSIM_MAX_SPEED: {
        SmcHwVerifyStatusRes st;
        SMC_HwVerifyStatus(&st);
        if (ctx->kind == OV_HWSIM_STATE) {
            UA_Int32 v = (UA_Int32)st.state;
            sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        } else if (ctx->kind == OV_HWSIM_FLAGS) {
            UA_Int32 v = (UA_Int32)st.flags;
            sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        } else if (ctx->kind == OV_HWSIM_DIRECTION) {
            UA_Int32 v = (UA_Int32)st.direction;
            sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        } else if (ctx->kind == OV_HWSIM_SPEED) {
            sc = UA_Variant_setScalarCopy(&value->value, &st.speed_mm_s, &UA_TYPES[UA_TYPES_DOUBLE]);
        } else if (ctx->kind == OV_HWSIM_POS) {
            sc = UA_Variant_setScalarCopy(&value->value, &st.path_pos_mm, &UA_TYPES[UA_TYPES_DOUBLE]);
        } else if (ctx->kind == OV_HWSIM_DETENTS) {
            UA_Int32 v = (UA_Int32)st.detents;
            sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        } else {
            sc = UA_Variant_setScalarCopy(&value->value, &st.max_speed_mm_s, &UA_TYPES[UA_TYPES_DOUBLE]);
        }
        break;
    }
    case OV_HWSIM_LAST_RC: {
        UA_Int32 v = g_hwsim_last_rc;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }

    case OV_AXIS_REFERENCED: {
        /* 参考点 (2026-12-03): 快照 v7, 该轴 G53 是否已建立 */
        UA_Boolean v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                       ? (UA_Boolean)(snap.axis_referenced[ctx->axis_idx] != 0) : false;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_BOOLEAN]);
        break;
    }
    case OV_HOME_REFERENCED_MASK: {
        UA_UInt32 v = 0;
        for (int i = 0; i < AXIS_NUM; i++)
            if (snap.axis_referenced[i]) v |= (1u << i);
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_UINT32]);
        break;
    }
    case OV_HOME_STATE: {
        /* 与 SMC_GetHomingState 同源: 0=IDLE 1=PENDING 2=RUNNING 3=DONE 4=FAULT
         * (Machine.Status 派生 HOMING 态亦用此状态) */
        int hstate = 0, haxis = 0;
        double hprog = 0.0;
        SMC_GetHomingState(&hstate, &haxis, &hprog);
        UA_Int32 v = (UA_Int32)hstate;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    case OV_HOME_PROGRESS: {
        int hstate = 0, haxis = 0;
        double hprog = 0.0;
        SMC_GetHomingState(&hstate, &haxis, &hprog);
        sc = UA_Variant_setScalarCopy(&value->value, &hprog, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }

    /* ---- P3: CNC.Config 读路径 (契约 §10) — 现读 g_axis / 规划器 / 运动学,
     * 与 override 节点同模式 DataSource 无缓存, monitored item 天然最新值 ---- */
    case OV_CFG_MAX_SPEED: {
        UA_Double v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                      ? g_axis[ctx->axis_idx].max_speed : 0.0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_CFG_MAX_ACC: {
        UA_Double v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                      ? g_axis[ctx->axis_idx].max_acc : 0.0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_CFG_MAX_DEC: {
        UA_Double v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                      ? g_axis[ctx->axis_idx].max_dec : 0.0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_CFG_PPU: {
        UA_Double v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                      ? g_axis[ctx->axis_idx].pulse_per_unit : 0.0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_CFG_AXIS_TYPE: {
        UA_Int32 v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                     ? g_axis[ctx->axis_idx].axis_type : 0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    case OV_CFG_EQ_RADIUS: {
        UA_Double v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                      ? g_axis[ctx->axis_idx].equivalent_radius : 0.0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_CFG_SL_ENABLE: {
        UA_Int32 v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                     ? g_axis[ctx->axis_idx].enable_soft_limit : 0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    case OV_CFG_SL_NEG: {
        UA_Double v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                      ? g_axis[ctx->axis_idx].soft_limit_neg : 0.0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_CFG_SL_POS: {
        UA_Double v = (ctx->axis_idx >= 0 && ctx->axis_idx < AXIS_NUM)
                      ? g_axis[ctx->axis_idx].soft_limit_pos : 0.0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_CFG_TOOL_LEN: {
        UA_Double v = g_kin_config.tool_offset[2];
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_CFG_PIVOT_X: {
        UA_Double v = g_kin_config.pivot_offset[0];
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_CFG_PIVOT_Y: {
        UA_Double v = g_kin_config.pivot_offset[1];
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_CFG_PIVOT_Z: {
        UA_Double v = g_kin_config.pivot_offset[2];
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_CFG_CORNER_TOL: {
        UA_Double v = g_planner_config.corner_tolerance;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_CFG_CENTRI_ACC: {
        UA_Double v = g_planner_config.max_centripetal_acc;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
        break;
    }
    case OV_CFG_DIRTY: {
        UA_Int32 v = param_store_dirty() ? 1 : 0;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    case OV_CFG_WRITE_PROTECT: {
        UA_Boolean v = (g_cfg_write_protect != 0);
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_BOOLEAN]);
        break;
    }

    /* ---- 2026-12-06: 回零配置读回 (契约 §18.1) — 读运行值, 不读档案影子 ---- */
    case OV_CFG_HOME_ENABLE:
    case OV_CFG_HOME_METHOD:
    case OV_CFG_HOME_SPEED:
    case OV_CFG_HOME_DIRECTION:
    case OV_CFG_HOME_TIMEOUT: {
        int enabled = 0, method = 0, dir = 0, timeout = 0;
        double speed = 0.0;
        if (ctx->axis_idx < 0 || ctx->axis_idx >= AXIS_NUM
            || g_axis[ctx->axis_idx].axis_name[0] == '\0'
            || SMC_GetHomingConfig(g_axis[ctx->axis_idx].axis_name[0],
                                   &enabled, &method, &speed, &dir, &timeout) != 0) {
            sc = UA_STATUSCODE_BADINTERNALERROR;
            break;
        }
        switch (ctx->kind) {
        case OV_CFG_HOME_ENABLE: {
            UA_Int32 v = (UA_Int32)enabled;
            sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
            break;
        }
        case OV_CFG_HOME_METHOD: {
            UA_Int32 v = (UA_Int32)method;
            sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
            break;
        }
        case OV_CFG_HOME_SPEED: {
            UA_Double v = (UA_Double)speed;
            sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_DOUBLE]);
            break;
        }
        case OV_CFG_HOME_DIRECTION: {
            UA_Int32 v = (UA_Int32)dir;
            sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
            break;
        }
        default: {   /* OV_CFG_HOME_TIMEOUT */
            UA_Int32 v = (UA_Int32)timeout;
            sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
            break;
        }
        }
        break;
    }
    case OV_CFG_HOMING_ORDER: {
        /* buf 是函数级 160 字节缓冲; 未配置回零时 getter 输出空串 */
        if (SMC_GetHomingAllConfig(buf, (int)sizeof(buf), NULL) < 0) {
            sc = UA_STATUSCODE_BADINTERNALERROR;
            break;
        }
        UA_String s = { strlen(buf), (UA_Byte *)buf };
        sc = UA_Variant_setScalarCopy(&value->value, &s, &UA_TYPES[UA_TYPES_STRING]);
        break;
    }
    case OV_CFG_HOMING_AUTO_INIT: {
        int auto_on = 0;
        if (SMC_GetHomingAllConfig(buf, (int)sizeof(buf), &auto_on) < 0) {
            sc = UA_STATUSCODE_BADINTERNALERROR;
            break;
        }
        UA_Int32 v = (UA_Int32)auto_on;
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_INT32]);
        break;
    }
    case OV_CFG_KIN_APPLIED: {
        /* 2026-12-07: 区分"运动学未配置"与"配置了但读不到"。
         * machine_start.c 的 apply 条件是四项全部非哨兵 (tool_len/pivot_x/y/z);
         * 哨兵未填即整组跳过 → ToolLen/Pivot* 读到的是内核默认而非档案值, 上位机
         * 必须据此显示"未配置 (RTCP 不可用)"而不是把内核默认当成现场值。 */
        const MachineProfile_t *hw = param_store_get();
        UA_Boolean v = (UA_Boolean)(hw != NULL
                                    && hw->tool_len != PS_TODO_D
                                    && hw->pivot_x != PS_TODO_D
                                    && hw->pivot_y != PS_TODO_D
                                    && hw->pivot_z != PS_TODO_D);
        sc = UA_Variant_setScalarCopy(&value->value, &v, &UA_TYPES[UA_TYPES_BOOLEAN]);
        break;
    }

    default: {
        value->hasStatus = true;
        value->status = UA_STATUSCODE_BADINTERNALERROR;
        return UA_STATUSCODE_GOOD;
    }
    }

    if (sc != UA_STATUSCODE_GOOD) {
        value->hasStatus = true;
        value->status = sc;
        return UA_STATUSCODE_GOOD;
    }
    value->hasValue = true;
    if (includeSourceTimeStamp) {
        value->hasSourceTimestamp = true;
        value->sourceTimestamp = UA_DateTime_now();
    }
    return UA_STATUSCODE_GOOD;
}

/* @Context: Non-RealTime Background Thread (server 线程 Write)
 * @Safe: 调 SMC_SetOverride (非 RT 写 RT 单写者字段, 项目既有约定)。
 * 可写节点 (accessLevel 已限制, 此处按 kind 二次防线):
 *   3 个 override (Double) + P3 的 WriteProtect (Boolean)。
 * 按 kind 先分派再验类型 — override 族 Double / WriteProtect Boolean。 */
static UA_StatusCode
opcua_ds_write(UA_Server *server, const UA_NodeId *sessionId, void *sessionContext,
               const UA_NodeId *nodeId, void *nodeContext,
               const UA_NumericRange *range, const UA_DataValue *value)
{
    (void)server; (void)sessionId; (void)sessionContext; (void)nodeId; (void)range;
    OpcNodeCtx *ctx = (OpcNodeCtx *)nodeContext;
    if (!ctx || !value || !value->hasValue)
        return UA_STATUSCODE_BADTYPEMISMATCH;

    switch ((OpcVarKind)ctx->kind) {
    case OV_FEED_OVERRIDE:
    case OV_RAPID_OVERRIDE:
    case OV_SPINDLE_OVERRIDE: {
        if (!UA_Variant_hasScalarType(&value->value, &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADTYPEMISMATCH;
        UA_Double pct_d = *(UA_Double *)value->value.data;   /* 契约单位 % */
        /* 负值与 NaN 一律按 0 处理 (NaN 参与比较恒假); 超上限由 SMC_SetOverride 钳制 */
        if (!(pct_d >= 0.0)) pct_d = 0.0;
        int pct = (int)(pct_d + 0.5);
        if (ctx->kind == OV_FEED_OVERRIDE) {
            printf("[opcua] write FeedOverride %.1f%% -> SMC_SetOverride(%d)\n", pct_d, pct);
            SMC_SetOverride(pct, -1, -1, 0, 0, NULL, NULL, NULL, NULL);
        } else if (ctx->kind == OV_RAPID_OVERRIDE) {
            SMC_SetOverride(-1, pct, -1, 0, 0, NULL, NULL, NULL, NULL);
        } else {
            SMC_SetOverride(-1, -1, pct, 0, 0, NULL, NULL, NULL, NULL);
        }
        return UA_STATUSCODE_GOOD;
    }
    case OV_CFG_WRITE_PROTECT: {
        /* P3: 写保护开关 (仿 Fanuc PWE)。true=锁定 (默认), false=解锁可改参数。
         * 开关本身不受保护限制 (否则锁死无法解锁), 切换记审计事件。 */
        if (!UA_Variant_hasScalarType(&value->value, &UA_TYPES[UA_TYPES_BOOLEAN]))
            return UA_STATUSCODE_BADTYPEMISMATCH;
        UA_Boolean v = *(UA_Boolean *)value->value.data;
        g_cfg_write_protect = v ? 1 : 0;
        printf("[opcua] Config.WriteProtect -> %s\n", g_cfg_write_protect ? "ON" : "OFF");
        EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE,
                         g_cfg_write_protect,
                         g_cfg_write_protect ? "write protect ON"
                                             : "write protect OFF (params editable)");
        return UA_STATUSCODE_GOOD;
    }
    default:
        return UA_STATUSCODE_BADNOTWRITABLE;
    }
}

/* =====================================================================
 *  方法回调 (契约 §6, 返回 Boolean = 对应 SMC_* 成功)
 * ===================================================================== */

/* @Context: Non-RealTime Background Thread (server 线程 MethodCall)
 * @Safe: SMC_* API 非阻塞设计; System.Reset 最多阻塞 OPCUA_RESET_WAIT_MS。 */
static UA_StatusCode
opcua_method_cb(UA_Server *server, const UA_NodeId *sessionId, void *sessionContext,
                const UA_NodeId *methodId, void *methodContext,
                const UA_NodeId *objectId, void *objectContext,
                size_t inputSize, const UA_Variant *input,
                size_t outputSize, UA_Variant *output)
{
    (void)server; (void)sessionId; (void)sessionContext;
    (void)methodId; (void)objectId; (void)objectContext; (void)outputSize;
    OpcNodeCtx *ctx = (OpcNodeCtx *)methodContext;
    if (!ctx) return UA_STATUSCODE_BADINTERNALERROR;

    UA_Boolean ok = false;
    char path[512];
    char axis_letter = 'X';
    UA_Int32 jog_dir = 0;
    UA_Double jog_speed = 0.0;
    UA_Double jog_distance = 0.0;

    switch ((OpcMethodKind)ctx->kind) {

    case OM_PROGRAM_LOAD:
        /* in: String filePath → Boolean。宽容转换 Windows 盘符路径 → /mnt */
        if (inputSize != 1 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        {
            UA_String *s = (UA_String *)input[0].data;
            size_t len = (s && s->length < sizeof(path) - 1) ? s->length : 0;
            if (s && s->data && len > 0) {
                memcpy(path, s->data, len);
                path[len] = '\0';
            } else {
                path[0] = '\0';
            }
        }
        {
            char resolved[512];
            resolve_program_path(path, resolved, sizeof(resolved));
            printf("[opcua] Program.Load: \"%s\" -> \"%s\"\n", path, resolved);
            ok = (SMC_LoadProgram(resolved) == 0);
        }
        break;

    case OM_PROGRAM_START:
        ok = (SMC_RunLoadedProgram() == 0);
        break;

    case OM_PROGRAM_PAUSE:
        SMC_PauseProcessing();      /* void, 恒成功 */
        ok = true;
        break;

    case OM_PROGRAM_RESUME:
        SMC_ResumeProcessing();
        ok = true;
        break;

    case OM_PROGRAM_STOP:
        /* 2026-11-25: 程序 Stop = 刹停 + 丢弃残余段 + 关工艺输出, 不报警 (SMC_StopProgram)。
         * 此前调 SMC_AbortProcessing 只停解析, 已入队段照常走完 → "按了停止还在走"。
         * 异步不可拒: 刹停约 200ms, 期间 Status=PAUSE, 完成事件 0x0035 后回 IDLE;
         * 完成前 Start 被拒 (-2, RunLoadedProgram 的 Stop 闸)。 */
        SMC_StopProgram();
        ok = true;
        break;

    case OM_SYSTEM_RESET:
        /* 工业语义: 停 + 清报警。ClearAlarm 在 parser running 时拒绝 (-1),
         * 故先停程序再等 parser 退出 (上限 OPCUA_RESET_WAIT_MS)。
         * 2026-11-25: "停" 改用 SMC_StopProgram (刹停 + 清队列), 与 CNC.Program.Stop 同一
         * 语义; 此前用 AbortProcessing 只停解析, 运行中复位要等残余段自然走完, 1s 内
         * 走不完则 ClearAlarm 被拒。两请求同时挂起时由 RT 报警复位分支 (超集) 统一执行。 */
        if (SMC_IsParserRunning()) {
            SMC_StopProgram();
            for (int i = 0; i < OPCUA_RESET_WAIT_MS / 10; i++) {
                if (!SMC_IsParserRunning()) break;
                usleep(10000);
            }
        }
        ok = (SMC_ClearAlarm() == 0);
        if (ok) {
            /* 等 RT 清理真正完成 (alarm_reset_request 1→0): RT 清理路径会强停
             * JOG/homing/队列 (ecat_core "报警必停车"), 若在提交后立即返回,
             * 上层 Reset 后立刻点动会被延迟执行的清理吞掉 (竞态窗口)。
             * 上限 5s 覆盖 SafeLiftZ 自动抬升时长 (hw profile: 报警时 Z 先抬
             * 完 alarm_reset 才被 RT 放行清零, 如 50mm@20mm/s = 2.5s)。
             * Reset 返回 = 系统真正回到可操作态。 */
            for (int i = 0; i < 500; i++) {
                if (atomic_load_explicit(&g_interpolator.alarm_reset_request,
                                         memory_order_acquire) == 0)
                    break;
                usleep(10000);
            }
        }
        break;

    case OM_SYSTEM_ESTOP:
        /* 软急停 (ISO 13850 软件层): Abort + 软停机刹车 + 激光 kill +
         * SafeLift (若配 auto_on_alarm)。不可拒, 恒成功。
         * reason=1 (外部系统/上位软件触发)。恢复走 System.Reset。 */
        printf("[opcua] System.EStop triggered by client\n");
        SMC_EmergencyStop(1, "OPC UA CNC.System.EStop");
        ok = true;
        break;

    case OM_HOME_ALL:
        /* 全轴串行回零 (Z 优先, all-or-nothing 回滚)。异步提交, 进度看
         * CNC.Home.State / CNC.Home.Progress。未配置/冲突时返回 false。 */
        ok = (SMC_HomeAll() == 0);
        break;

    case OM_HOME_AXIS:
        /* 单轴回零。in: String axis (轴字母) */
        if (inputSize != 1 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        {
            UA_String *s = (UA_String *)input[0].data;
            if (s && s->length > 0 && s->data)
                axis_letter = (char)toupper((unsigned char)((char *)s->data)[0]);
        }
        ok = (SMC_HomeAxis(axis_letter) == 0);
        break;

    case OM_HOME_ORDER:
        /* 子集串行回零 (如 "BC" 旋转回零): in: String axes (轴字母连写)。
         * 复用 HomeAll 的 worker/all-or-nothing 回滚, 仅轴集合不同。 */
        if (inputSize != 1 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        {
            UA_String *s = (UA_String *)input[0].data;
            size_t len = (s && s->length < sizeof(path) - 1) ? s->length : 0;
            if (s && s->data && len > 0) {
                memcpy(path, s->data, len);
                path[len] = '\0';
            } else {
                path[0] = '\0';
            }
        }
        ok = (SMC_HomeOrder(path) == 0);
        break;

    case OM_JOG_MOVE:
        /* in: String axis, Int32 dir(-1/0/1), Double speed */
        if (inputSize != 3 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_INT32]) ||
            !UA_Variant_hasScalarType(&input[2], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        {
            UA_String *s = (UA_String *)input[0].data;
            if (s && s->length > 0 && s->data)
                axis_letter = (char)toupper((unsigned char)((char *)s->data)[0]);
            jog_dir   = *(UA_Int32 *)input[1].data;
            jog_speed = *(UA_Double *)input[2].data;
        }
        if (jog_dir == 0)
            ok = (SMC_JogStop(axis_letter) == 0);
        else
            ok = (SMC_JogStart(axis_letter, (int)jog_dir, jog_speed) == 0);
        break;

    case OM_HOME_SET_ORIGIN:
        /* v1.5: 当前位设为激活 WCS 零点 (纯偏置写, 无运动)。in: String axis
         * ("ALL"/空 = 全部轴)。G53 模态拒绝 (false)。 */
        if (inputSize != 1 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        {
            UA_String *s = (UA_String *)input[0].data;
            char a = SMC_AXIS_ALL;
            if (s && s->length == 1 && s->data)   /* 长度 1 = 单轴字母 */
                a = (char)toupper((unsigned char)((char *)s->data)[0]);
            ok = (SMC_SetOriginHere(a) == 0);
        }
        break;

    case OM_JOG_MOVE_INC: {
        /* 增量寸动: in String axis, Int32 dir(±1), Double distance(>0),
         * Double speed(>0, mm/s)。精确走 distance mm — 底层复用
         * SMC_MoveRelative (与 RPC MoveRelative 同源, plan_cursor 基准),
         * 零新运动学路径。 */
        if (inputSize != 4 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_INT32]) ||
            !UA_Variant_hasScalarType(&input[2], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[3], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        {
            UA_String *s = (UA_String *)input[0].data;
            if (s && s->length > 0 && s->data)
                axis_letter = (char)toupper((unsigned char)((char *)s->data)[0]);
            jog_dir      = *(UA_Int32 *)input[1].data;
            jog_distance = *(UA_Double *)input[2].data;
            jog_speed    = *(UA_Double *)input[3].data;
        }
        /* 边界校验: SMC_MoveRelative 为 void fire-and-forget (轴不存在只
         * printf 后静默忽略), 越界入参必须在方法层拒收 */
        {
            int aidx = (axis_letter >= 'A' && axis_letter <= 'Z')
                           ? g_axis_map[axis_letter - 'A'] : -1;
            if (aidx < 0 || aidx >= AXIS_NUM
                || (jog_dir != 1 && jog_dir != -1)
                || !(jog_distance > 0.0) || !(jog_speed > 0.0)) {
                ok = false;
                break;
            }
        }
        /* 与 SMC_JogStart 同源互斥: Homing/SafeLift/parser 活动期拒绝。
         * SMC_MoveRelative 自身无互斥检查, 手动段混入自动流程队列是
         * 硬伤, 此守卫不可省。homing DONE(3) 除外 (已完成静止态,
         * 同 SMC_JogStart 2026-08-26 修正, 否则回零后增量寸动永久锁死)。 */
        if ((g_interpolator.homing_state != 0 && g_interpolator.homing_state != 3)
            || g_interpolator.safe_lift_state != 0
            || SMC_IsParserRunning()) {
            ok = false;
            break;
        }
        /* 连续 JOG 进行中则幂等全停: ALL 路径恒返回 0, 恢复 time_scale
         * 并同步 plan_cursor 到当前实际位置 (P0-1 hotfix #2) — 保证增量
         * 基准是此刻位置而非 JOG 前旧值。空闲态调用无害 (幂等)。 */
        SMC_JogStop(SMC_AXIS_ALL);
        /* 有符号距离 = distance × dir; void 返回, 与 RPC 层 fire-and-forget
         * 语义对等。连续两次增量: plan_cursor 已推进, 距离正确累加。 */
        SMC_MoveRelative(axis_letter, jog_distance * (double)jog_dir, jog_speed);
        ok = true;
        break;
    }

    /* ==================== MPG 手轮 (2026-12-02) ==================== */
    case OM_MPG_INJECT: {
        /* in: String axis, Int32 delta(计数增量), Double scale(mm/count, <=0 沿用),
         * Boolean enable。直调 SMC_MpgInject (与 RPC 0x008F 同源, 闸门内置)。
         * 运动中注入被闸门拒绝 → 返回 false (不排队, 手轮语义 = 即时增量)。 */
        if (inputSize != 4 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_INT32]) ||
            !UA_Variant_hasScalarType(&input[2], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[3], &UA_TYPES[UA_TYPES_BOOLEAN]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        {
            char a = 0;
            UA_String *s = (UA_String *)input[0].data;
            if (s && s->length > 0 && s->data)
                a = (char)toupper((unsigned char)((char *)s->data)[0]);
            int32_t delta = *(UA_Int32 *)input[1].data;
            double  scale = *(UA_Double *)input[2].data;
            int     en    = *(UA_Boolean *)input[3].data ? 1 : 0;
            ok = (SMC_MpgInject(a, delta, scale, en) == 0);
        }
        break;
    }
    case OM_MPG_CONFIG: {
        /* in: Boolean velMode(0 位置 1 速度), Double accelFraction[0.05,1.0],
         * Boolean enable。直调 SMC_MpgConfigure (写 RT + 持久化)。
         * 刻意不入写保护白名单 — 与 Laser 同为运行时工艺语义。 */
        if (inputSize != 3 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_BOOLEAN]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[2], &UA_TYPES[UA_TYPES_BOOLEAN]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        {
            int    vm = *(UA_Boolean *)input[0].data ? 1 : 0;
            double fr = *(UA_Double *)input[1].data;
            int    en = *(UA_Boolean *)input[2].data ? 1 : 0;
            ok = (SMC_MpgConfigure(vm, fr, en) == 0);
        }
        break;
    }

    /* ==================== 手轮模拟 (2026-12-08): 沿程序路径的手轮连续跟随 ====================
     * 四个方法的内核返回码都记入 g_hwsim_last_rc (经 CNC.Mpg.SimLastRc 可读):
     * 出参 Boolean 只表达成败, 拒绝原因 (-1..-6) 由此节点带给上位机。
     * 返回码语义见 inc/smc_api.h SMC_HwVerify* 注释 (契约 §31 同文)。 */
    case OM_HWSIM_START:
        /* 无入参。已加载的主程序以手轮跟随方式运行 (前置检查同 Program.Start)。 */
        g_hwsim_last_rc = SMC_HwVerifyStart();
        ok = (g_hwsim_last_rc == 0);
        break;
    case OM_HWSIM_STOP:
        /* 无入参。运行中 = 程序 Stop; 末尾停放中 = 解除停放走正常收尾。 */
        g_hwsim_last_rc = SMC_HwVerifyStop();
        ok = (g_hwsim_last_rc == 0);
        break;
    case OM_HWSIM_RUN: {
        /* in: Int32 direction (0 停 / 1 前进 / 2 后退), Double speedMmS (>0)。
         * 界面虚拟手轮"按住"用: 500ms 租约, 客户端须周期性重发 (界面每 80ms)。 */
        if (inputSize != 2 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_INT32]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        {
            int32_t dir = *(UA_Int32 *)input[0].data;
            double  spd = *(UA_Double *)input[1].data;
            g_hwsim_last_rc = SMC_HwVerifyRun((int)dir, spd);
            ok = (g_hwsim_last_rc == 0);
        }
        break;
    }
    case OM_HWSIM_CONFIG: {
        /* in: Double maxSpeedMmS (>0, <=5000; 默认 25)。模拟最高速度, 不入档案。 */
        if (inputSize != 1 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        g_hwsim_last_rc = SMC_HwVerifyConfig(*(UA_Double *)input[0].data);
        ok = (g_hwsim_last_rc == 0);
        break;
    }

    /* ==================== Laser (2026-09-03): 运行时工艺参数 ==================== */
    case OM_LASER_SET_POWER: {
        /* in: Double powerW — 写 parser pending (下段快照生效, 与 M67 同一写入点)。
         * @Thread-Safety: server 线程写 / parser 线程 api_push 快照读, double
         * 非原子撕裂窗口 ms 级, AO 侧量程钳制 (65535 cap) 兜底 — Fanuc HMI
         * 运行中调功率同语义, 接受此工程折衷。 */
        if (inputSize != 1 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        {
            double w = *(UA_Double *)input[0].data;
            if (w < 0.0 || w > g_laser_cfg.power_max_w) { ok = false; break; }
            g_state.laser_power_pending = w;
            ok = true;
        }
        break;
    }
    case OM_LASER_SET_FREQ: {
        /* in: Double freqHz — 与 M68 同一写入点 */
        if (inputSize != 1 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        {
            double f = *(UA_Double *)input[0].data;
            if (f < 0.0 || f > g_laser_cfg.freq_max_hz) { ok = false; break; }
            g_state.laser_freq_pending = f;
            ok = true;
        }
        break;
    }
    case OM_LASER_SET_GAS: {
        /* in: Int32 select(0-3), Double pressureBar — 与 M10-12/M13 同写入点 */
        if (inputSize != 2 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_INT32]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        {
            UA_Int32 sel = *(UA_Int32 *)input[0].data;
            double p     = *(UA_Double *)input[1].data;
            if (sel < 0 || sel > 3) { ok = false; break; }
            /* pressure>0 但量程未配 (max=0) → 拒绝 (与 M13 防呆一致) */
            if (p != 0.0 && (p < 0.0 || p > g_laser_cfg.pressure_max_bar)) {
                ok = false; break;
            }
            g_state.gas_select = (int)sel;
            g_state.laser_gas_pressure_pending = p;
            ok = true;
        }
        break;
    }
    case OM_LASER_SET_COUPLING: {
        /* in: Int32 mode(0/1), Double vThresh — 直调 SMC_ConfigLaserCoupling */
        if (inputSize != 2 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_INT32]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        ok = (SMC_ConfigLaserCoupling(*(UA_Int32 *)input[0].data,
                                       *(UA_Double *)input[1].data) == 0);
        break;
    }
    case OM_LASER_CONFIG_GAS_RANGE: {
        /* in: Int32 ch(0-3), Double maxBar — 直调 SMC_ConfigLaserGas (RPC 0x0067 同源) */
        if (inputSize != 2 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_INT32]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        ok = (SMC_ConfigLaserGas((uint8_t)*(UA_Int32 *)input[0].data,
                                  *(UA_Double *)input[1].data) == 0);
        break;
    }
    case OM_LASER_CONFIG_MICRO_JOINT: {
        /* in: Double ratio((0,1]) — 直调 SMC_ConfigLaserMicroJoint (M77/RPC 0x0068 同源) */
        if (inputSize != 1 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        ok = (SMC_ConfigLaserMicroJoint(*(UA_Double *)input[0].data) == 0);
        break;
    }
    case OM_LASER_CONFIG_RANGE: {
        /* in: Double powerMaxW, Double freqMaxHz, Double powerMinW —
         * 直调 SMC_ConfigLaserRange (RPC 0x0054 同源)。sim 下 kernel_init 不配
         * 激光量程 (生产由上位机配置), 独立冒烟测试须先经此方法配量程, 否则
         * SetPower/SetFrequency 越界 (0-0) 被防呆拒。 */
        if (inputSize != 3 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[2], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        ok = (SMC_ConfigLaserRange(*(UA_Double *)input[0].data,
                                   *(UA_Double *)input[1].data,
                                   *(UA_Double *)input[2].data) == 0);
        break;
    }

    case OM_OVERTRAVEL_RETREAT: {
        /* 越程退限 (方案 B, 2026-12-04): in: String axis, Int32 dir(±1), Double speed。
         * 心跳语义: 每次调用都重新武装 hold_ticks (150 RT 周期) + 幂等续期
         * (overtravel_retreat 对同参数重复调用返回 0)。上位机须周期性重发 (建议 100ms),
         * 失联即由 RT 自动撤销; 主动停止调 CNC.Overtravel.Stop。
         * dir = 运动方向 (X+ 压住 → -1); speed 钳到 max_speed*5% 与 10 的较小值。
         * 前置: 已 System.Reset (放开 retreat_allowed) 且开关仍有效、制动已结束。 */
        if (inputSize != 3 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_INT32]) ||
            !UA_Variant_hasScalarType(&input[2], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        {
            UA_String *s = (UA_String *)input[0].data;
            if (s && s->length > 0 && s->data)
                axis_letter = (char)toupper((unsigned char)((char *)s->data)[0]);
            jog_dir   = *(UA_Int32 *)input[1].data;
            jog_speed = *(UA_Double *)input[2].data;
        }
        int idx = (axis_letter >= 'A' && axis_letter <= 'Z')
                  ? g_axis_map[axis_letter - 'A'] : -1;
        if (idx < 0 || idx >= AXIS_NUM || !g_axis[idx].slave_count) { ok = false; break; }
        overtravel_console_hold(1);          /* 武装 150 周期心跳 (幂等) */
        ok = (overtravel_retreat(idx, (int)jog_dir, jog_speed) == 0);
        break;
    }

    case OM_OVERTRAVEL_STOP:
        /* 停止退限: 撤销命令字 (RT 下一周期生效); 无命令时幂等, 恒成功。 */
        overtravel_stop_retreat();
        ok = true;
        break;
    }

    return UA_Variant_setScalarCopy(output, &ok, &UA_TYPES[UA_TYPES_BOOLEAN]);
}

/* 2026-12-06: 是否属于"改机床参数"的配置方法 (被拒时记审计事件 0x0004)。
 * 此前写作 ctx->kind < OM_PLC_FORCEVAR, 依赖枚举顺序 — Home.SetReference 与 SetHoming*
 * 排在 PLC Force 族之后, 被拒时不进审计。PLC Force 是运行时调机工具, 不算配置。 */
static int opcua_is_config_kind(uint8_t kind)
{
    switch ((OpcMethodKind)kind) {
    case OM_CONFIG_SET_DYNAMICS:
    case OM_CONFIG_SET_SOFTLIMIT:
    case OM_CONFIG_SET_PLANNER:
    case OM_CONFIG_SET_KINEMATICS:
    case OM_CONFIG_SET_PPU:
    case OM_CONFIG_SAVE_PROFILE:
    case OM_HOME_SET_REFERENCE:
    case OM_CONFIG_SET_HOMING:
    case OM_CONFIG_SET_HOMING_ORDER:
        return 1;
    default:
        return 0;
    }
}

/* =====================================================================
 *  P3: CNC.Config 方法回调 (契约 §10)
 *
 *  返回码 (Int32, 生效级语义 — 市场对齐 Fanuc 参数生效级/Siemens MD 等级):
 *    0  = 已生效 (SMC_Config* 静止闸门保证 idle, 对后续运动段生效)
 *    2  = 已保存待重启生效 (ppu: 运行期改会撕裂 RT 位置映射, 只入档案)
 *    3  = 运行值已生效, 但档案落盘 I/O 失败 (ProfileDirty=1, 重启后回退;
 *         sim 默认路径按设计不落盘, 不算失败) — 2026-12-07
 *   -1  = 被拒 (运行中 / 校验失败 / 轴不存在)
 *   -2  = 写保护 (WriteProtect=true, 仿 Fanuc PWE 锁定)
 *
 *  写入即存: SMC_Config* 内部 param_store_notify → 审计 0x0003 + 原子落盘
 *  (落盘 I/O 失败另推 0x0005 ALARM)。
 * ===================================================================== */
/* SMC_Config* 成功后的生效码: 运行值已改; 写入即存遇到 I/O 失败则回 3。 */
// @Context: Non-RealTime Background Thread (OPC UA server 线程)
// @Safe: Math functions, blocking, and I/O are allowed.
static UA_Int32 cfg_rc(int smc_rc)
{
    /* 2026-12-08: 保留负向细分拒绝码 (-11..-16 = 机器未静止的具体原因),
     * 让上位机能把"为什么被拒"直接显示给操作员; 其余非零仍归 -1。 */
    if (smc_rc < 0) return (UA_Int32)smc_rc;
    if (smc_rc != 0) return -1;
    return param_store_save_failed() ? 3 : 0;
}

static UA_StatusCode
opcua_config_method_cb(UA_Server *server, const UA_NodeId *sessionId, void *sessionContext,
                       const UA_NodeId *methodId, void *methodContext,
                       const UA_NodeId *objectId, void *objectContext,
                       size_t inputSize, const UA_Variant *input,
                       size_t outputSize, UA_Variant *output)
{
    (void)server; (void)sessionId; (void)sessionContext;
    (void)methodId; (void)objectId; (void)objectContext; (void)outputSize;
    OpcNodeCtx *ctx = (OpcNodeCtx *)methodContext;
    if (!ctx) return UA_STATUSCODE_BADINTERNALERROR;

    UA_Int32 rc = -1;
    char axis_letter = '\0';

    /* 公共闸门: 写保护锁定 → 拒绝 (含 SaveProfile, 防误触)。
     * P1.5-2 白名单: PLC Force 族是运行时调机工具 (同 Laser 工艺方法语义,
     * 不改档案), 不受 PWE 写保护约束。 */
    if (g_cfg_write_protect
        && ctx->kind != OM_PLC_FORCEVAR && ctx->kind != OM_PLC_FORCECLEAR) {
        rc = -2;
        EventLogger_Push(SEVERITY_WARN, SOURCE_CONFIG, PS_EV_WRITE_PROTECT,
                         ctx->kind, "config method rejected (write protected)");
        goto out;
    }

    switch ((OpcMethodKind)ctx->kind) {

    case OM_CONFIG_SET_DYNAMICS: {
        /* in: String axis, Int32 type(0线/1旋), Double v, a, d, r */
        if (inputSize != 6 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_INT32]) ||
            !UA_Variant_hasScalarType(&input[2], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[3], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[4], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[5], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        UA_String *s = (UA_String *)input[0].data;
        if (s && s->length > 0 && s->data)
            axis_letter = (char)toupper((unsigned char)((char *)s->data)[0]);
        UA_Int32 type = *(UA_Int32 *)input[1].data;
        UA_Double v = *(UA_Double *)input[2].data;
        UA_Double a = *(UA_Double *)input[3].data;
        UA_Double d = *(UA_Double *)input[4].data;
        UA_Double r = *(UA_Double *)input[5].data;
        printf("[opcua] Config.SetAxisDynamics %c t=%d v=%.3f a=%.3f d=%.3f r=%.3f\n",
               axis_letter, type, v, a, d, r);
        rc = cfg_rc(SMC_ConfigAxisDynamics(axis_letter, (int)type, v, a, d, r));
        break;
    }

    case OM_CONFIG_SET_SOFTLIMIT: {
        /* in: String axis, Int32 enable, Double neg, pos */
        if (inputSize != 4 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_INT32]) ||
            !UA_Variant_hasScalarType(&input[2], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[3], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        UA_String *s = (UA_String *)input[0].data;
        if (s && s->length > 0 && s->data)
            axis_letter = (char)toupper((unsigned char)((char *)s->data)[0]);
        UA_Int32 en = *(UA_Int32 *)input[1].data;
        UA_Double neg = *(UA_Double *)input[2].data;
        UA_Double pos = *(UA_Double *)input[3].data;
        printf("[opcua] Config.SetSoftLimit %c en=%d [%.3f, %.3f]\n",
               axis_letter, en, neg, pos);
        rc = cfg_rc(SMC_ConfigSoftLimit(axis_letter, (int)en, neg, pos));
        break;
    }

    case OM_CONFIG_SET_PLANNER: {
        /* in: Double cornerTolerance, Double maxCentripetalAcc */
        if (inputSize != 2 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        UA_Double tol = *(UA_Double *)input[0].data;
        UA_Double acc = *(UA_Double *)input[1].data;
        printf("[opcua] Config.SetPlannerParams tol=%.4f acc=%.1f\n", tol, acc);
        rc = cfg_rc(SMC_ConfigPlannerParams(tol, acc));
        break;
    }

    case OM_CONFIG_SET_KINEMATICS: {
        /* in: Double toolLen, pivotX, pivotY, pivotZ (Head-Head B绕Y/C绕Z 固定) */
        if (inputSize != 4 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[2], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[3], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        UA_Double tool = *(UA_Double *)input[0].data;
        UA_Double px = *(UA_Double *)input[1].data;
        UA_Double py = *(UA_Double *)input[2].data;
        UA_Double pz = *(UA_Double *)input[3].data;
        printf("[opcua] Config.SetKinematics tool=%.2f pivot=(%.2f, %.2f, %.2f)\n",
               tool, px, py, pz);
        int krc = SMC_ConfigKinematicsOffset(tool, px, py, pz);
        double tool_off[3]  = {0.0, 0.0, tool};
        double pivot_off[3] = {px, py, pz};
        if (SMC_ConfigKinematics(KIN_HEAD_HEAD,
                                 g_axis_map['B'-'A'], 1,
                                 g_axis_map['C'-'A'], 2,
                                 tool_off, pivot_off) != 0)
            krc = -1;
        rc = cfg_rc(krc);
        break;
    }

    case OM_CONFIG_SET_PPU: {
        /* in: String axis, Double ppu — 重启级: 只入档案不动 g_axis
         * (RT 公式 脉冲 = 机械坐标 × ppu + offset, 运行期改必撕裂坐标映射) */
        if (inputSize != 2 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        UA_String *s = (UA_String *)input[0].data;
        if (s && s->length > 0 && s->data)
            axis_letter = (char)toupper((unsigned char)((char *)s->data)[0]);
        UA_Double ppu = *(UA_Double *)input[1].data;
        printf("[opcua] Config.SetPulsePerUnit %c ppu=%.4f (pending restart)\n",
               axis_letter, ppu);
        if (!isfinite(ppu) || !(ppu > 0.0)) {
            rc = -1;
            break;
        }
        int prc = param_store_set_axis_ppu(axis_letter, ppu);
        rc = (prc == 0) ? 2 : -1;   /* 2 = 已保存待重启生效 */
        break;
    }

    case OM_CONFIG_SAVE_PROFILE: {
        /* 显式落盘兜底 (正常路径写入即存, 此方法供运维/上位"保存"按钮) */
        printf("[opcua] Config.SaveProfile\n");
        rc = (param_store_save() == 0) ? 0 : -1;
        break;
    }

    /* ---- P1.5-2 (2026-09-15): PLC Force 族 (调机工具, 见闸门白名单) ---- */
    case OM_PLC_FORCEVAR: {
        /* in: String name, Double val, Int32 on (1=强制 0=解除) */
        if (inputSize != 3 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[2], &UA_TYPES[UA_TYPES_INT32]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        UA_String *s = (UA_String *)input[0].data;
        char name[40];
        size_t nlen = (s && s->data) ? s->length : 0;
        if (nlen >= sizeof(name)) nlen = sizeof(name) - 1;
        if (nlen > 0 && s->data) memcpy(name, s->data, nlen);
        name[nlen] = '\0';
        UA_Double val = *(UA_Double *)input[1].data;
        UA_Int32 on = *(UA_Int32 *)input[2].data;
        printf("[opcua] PLC.ForceVar %s=%.6g on=%d\n", name, val, on);
        rc = plc_core_force_var(name, val, on);
        break;
    }
    case OM_PLC_FORCECLEAR: {
        /* 无参: 清除全部强制 */
        printf("[opcua] PLC.ForceClear\n");
        rc = plc_core_force_var(NULL, 0.0, 0);
        break;
    }

    /* ---- 参考点 (2026-12-03): CNC.Home.SetReference ---- */
    case OM_HOME_SET_REFERENCE: {
        /* in: String axis, Double g53Pos → SMC_SetReference (标定 / 参考丢失后重新采纳)。
         * 返回码 = API 返回值: 0=成功, -1=前置条件不满足, -3=RT 拒绝 (轴忙), -4=位置非法,
         * -5=未启用软限位, -6=非绝对式轴; -2 仍是本回调的"写保护"。
         * 改档案 + 重定义 G53, 故走写保护。 */
        if (inputSize != 2 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_DOUBLE]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        UA_String *s = (UA_String *)input[0].data;
        if (s && s->length > 0 && s->data)
            axis_letter = (char)toupper((unsigned char)((char *)s->data)[0]);
        rc = (axis_letter != '\0')
           ? SMC_SetReference(axis_letter, *(UA_Double *)input[1].data) : -1;
        break;
    }

    /* ---- 回零配置 (2026-12-06, 契约 §18.2) ---- */
    case OM_CONFIG_SET_HOMING: {
        /* in: String axis, Int32 method, Double speedMmS, Int32 direction, Int32 timeoutMs。
         * 与当前运行值相同的字段不改动 — SMC_ConfigHomingParams 按字段更新, 不经
         * SMC_ConfigHoming 整组重写 (那会清掉双驱轴的龙门预对中容差)。 */
        if (inputSize != 5 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_INT32]) ||
            !UA_Variant_hasScalarType(&input[2], &UA_TYPES[UA_TYPES_DOUBLE]) ||
            !UA_Variant_hasScalarType(&input[3], &UA_TYPES[UA_TYPES_INT32]) ||
            !UA_Variant_hasScalarType(&input[4], &UA_TYPES[UA_TYPES_INT32]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        UA_String *s = (UA_String *)input[0].data;
        if (s && s->length > 0 && s->data)
            axis_letter = (char)toupper((unsigned char)((char *)s->data)[0]);
        UA_Int32 method  = *(UA_Int32 *)input[1].data;
        UA_Double speed  = *(UA_Double *)input[2].data;
        UA_Int32 dir     = *(UA_Int32 *)input[3].data;
        UA_Int32 timeout = *(UA_Int32 *)input[4].data;
        printf("[opcua] Config.SetHoming %c method=%d speed=%.3f dir=%d timeout=%d\n",
               axis_letter, (int)method, speed, (int)dir, (int)timeout);
        rc = cfg_rc(SMC_ConfigHomingParams(axis_letter, (int)method, speed,
                                           (int)dir, (int)timeout));
        break;
    }

    case OM_CONFIG_SET_HOMING_ORDER: {
        /* in: String order, Int32 autoOnInit (-1 = 保持当前值) */
        if (inputSize != 2 ||
            !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]) ||
            !UA_Variant_hasScalarType(&input[1], &UA_TYPES[UA_TYPES_INT32]))
            return UA_STATUSCODE_BADINVALIDARGUMENT;
        UA_String *s = (UA_String *)input[0].data;
        char order[32];
        size_t nlen = (s && s->data) ? s->length : 0;
        if (nlen >= sizeof(order)) nlen = sizeof(order) - 1;
        if (nlen > 0 && s->data) memcpy(order, s->data, nlen);
        order[nlen] = '\0';
        int auto_on = (int)*(UA_Int32 *)input[1].data;
        if (auto_on == -1) {
            char cur[AXIS_NUM + 1];
            if (SMC_GetHomingAllConfig(cur, (int)sizeof(cur), &auto_on) < 0) auto_on = 0;
        }
        printf("[opcua] Config.SetHomingOrder \"%s\" auto_on_init=%d\n", order, auto_on);
        rc = cfg_rc(SMC_ConfigHomingAllEx(order, auto_on));
        break;
    }

    default:
        return UA_STATUSCODE_BADINTERNALERROR;
    }

    if (rc == -1 && opcua_is_config_kind(ctx->kind))
        EventLogger_Push(SEVERITY_WARN, SOURCE_CONFIG, PS_EV_REJECT, ctx->kind,
                         "config method rejected (busy/validation)");

out:
    return UA_Variant_setScalarCopy(output, &rc, &UA_TYPES[UA_TYPES_INT32]);
}

/* =====================================================================
 *  地址空间构建
 * ===================================================================== */

/* 变量节点注册 helper: ns=1;s=<id> 挂 <parent> 下 (HasComponent) */
static UA_StatusCode
add_var(UA_Server *s, const char *id_suffix, const UA_NodeId parent,
        const char *browse_name, const UA_NodeId *data_type,
        uint8_t kind, int axis_idx, UA_Boolean writable, UA_Int32 value_rank)
{
    OpcNodeCtx *ctx = var_ctx_new(kind, axis_idx);
    if (!ctx) return UA_STATUSCODE_BADINTERNALERROR;

    char nodeid_str[128];
    snprintf(nodeid_str, sizeof(nodeid_str), "CNC.%s", id_suffix);

    UA_VariableAttributes attr;
    UA_VariableAttributes_init(&attr);
    attr.displayName = UA_LOCALIZEDTEXT("en-US", (char *)browse_name);
    attr.description = UA_LOCALIZEDTEXT("en-US", (char *)browse_name);
    attr.dataType = *data_type;
    attr.valueRank = value_rank;
    attr.accessLevel = UA_ACCESSLEVELMASK_READ |
                       (writable ? UA_ACCESSLEVELMASK_WRITE : 0);

    const UA_DataSource ds = { opcua_ds_read, opcua_ds_write };
    UA_StatusCode sc = UA_Server_addDataSourceVariableNode(
        s,
        UA_NODEID_STRING(OPCUA_NAMESPACE_INDEX, nodeid_str),
        parent,
        UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT),
        UA_QUALIFIEDNAME(OPCUA_NAMESPACE_INDEX, (char *)browse_name),
        UA_NODEID_NUMERIC(0, UA_NS0ID_BASEDATAVARIABLETYPE),
        attr, ds, ctx, NULL);
    if (sc != UA_STATUSCODE_GOOD)
        fprintf(stderr, "[opcua] add var node %s fail: 0x%08x\n", nodeid_str, sc);
    return sc;
}

/* 方法节点注册 helper: ns=1;s=CNC.<id> 挂 <parent> 对象下。
 * 入参由 caller 用 arg_in_* 构造数组传入 (无参传 NULL/0), 出参恒 Boolean。 */
static UA_StatusCode
add_method(UA_Server *s, const char *id_suffix, const UA_NodeId parent,
           const char *browse_name, const char *desc, uint8_t kind,
           const UA_Argument *in_args, size_t n_in)
{
    OpcNodeCtx *ctx = mtd_ctx_new(kind);
    if (!ctx) {
        fprintf(stderr, "[opcua] add method %s fail: ctx pool exhausted\n", id_suffix);
        return UA_STATUSCODE_BADINTERNALERROR;
    }

    char nodeid_str[128];
    snprintf(nodeid_str, sizeof(nodeid_str), "CNC.%s", id_suffix);

    UA_MethodAttributes ma;
    UA_MethodAttributes_init(&ma);
    ma.displayName = UA_LOCALIZEDTEXT("en-US", (char *)browse_name);
    ma.description = UA_LOCALIZEDTEXT("en-US", (char *)(desc ? desc : browse_name));
    ma.executable = true;
    ma.userExecutable = true;

    UA_Argument out_arg;
    UA_Argument_init(&out_arg);
    out_arg.name = UA_STRING((char *)"result");
    out_arg.description = UA_LOCALIZEDTEXT("en-US", (char *)"true on success");
    out_arg.dataType = UA_TYPES[UA_TYPES_BOOLEAN].typeId;
    out_arg.valueRank = -1;

    UA_StatusCode sc = UA_Server_addMethodNode(
        s,
        UA_NODEID_STRING(OPCUA_NAMESPACE_INDEX, nodeid_str),
        parent,
        UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT),
        UA_QUALIFIEDNAME(OPCUA_NAMESPACE_INDEX, (char *)browse_name),
        ma, opcua_method_cb,
        n_in, in_args, 1, &out_arg,
        ctx, NULL);
    if (sc != UA_STATUSCODE_GOOD)
        fprintf(stderr, "[opcua] add method node %s fail: 0x%08x\n", nodeid_str, sc);
    return sc;
}

/* P3: 配置方法注册 helper — 与 add_method 同形, 区别:
 * 出参 Int32 生效码 (0/2/-1/-2, 见 opcua_config_method_cb 头注释) 而非 Boolean */
static UA_StatusCode
add_config_method(UA_Server *s, const char *id_suffix, const UA_NodeId parent,
                  const char *browse_name, const char *desc, uint8_t kind,
                  const UA_Argument *in_args, size_t n_in)
{
    OpcNodeCtx *ctx = mtd_ctx_new(kind);
    if (!ctx) {
        fprintf(stderr, "[opcua] add config method %s fail: ctx pool exhausted\n", id_suffix);
        return UA_STATUSCODE_BADINTERNALERROR;
    }

    char nodeid_str[128];
    snprintf(nodeid_str, sizeof(nodeid_str), "CNC.%s", id_suffix);

    UA_MethodAttributes ma;
    UA_MethodAttributes_init(&ma);
    ma.displayName = UA_LOCALIZEDTEXT("en-US", (char *)browse_name);
    ma.description = UA_LOCALIZEDTEXT("en-US", (char *)(desc ? desc : browse_name));
    ma.executable = true;
    ma.userExecutable = true;

    UA_Argument out_arg;
    UA_Argument_init(&out_arg);
    out_arg.name = UA_STRING((char *)"result");
    out_arg.description = UA_LOCALIZEDTEXT(
        "en-US", (char *)"0=applied / 2=saved,pending restart / -1=rejected / -2=write protected");
    out_arg.dataType = UA_TYPES[UA_TYPES_INT32].typeId;
    out_arg.valueRank = -1;

    UA_StatusCode sc = UA_Server_addMethodNode(
        s,
        UA_NODEID_STRING(OPCUA_NAMESPACE_INDEX, nodeid_str),
        parent,
        UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT),
        UA_QUALIFIEDNAME(OPCUA_NAMESPACE_INDEX, (char *)browse_name),
        ma, opcua_config_method_cb,
        n_in, in_args, 1, &out_arg,
        ctx, NULL);
    if (sc != UA_STATUSCODE_GOOD)
        fprintf(stderr, "[opcua] add config method node %s fail: 0x%08x\n", nodeid_str, sc);
    return sc;
}

/* =====================================================================
 *  P1-5 (2026-09-12): CNC.PLC.ReadVar — watch 用户变量
 *  in: String 变量名 (大小写不敏感); out: Double value + Int32 ret
 *  (0=找到 / -1=未找到或无程序)。数据源 plc_core 变量快照 (mutex 拷贝,
 *  与 RPC 0x007A 同源; PLC 状态面无需走 config_cb 写保护)。
 * ===================================================================== */
static UA_StatusCode
opcua_plc_readvar_cb(UA_Server *server, const UA_NodeId *sessionId, void *sessionContext,
                     const UA_NodeId *methodId, void *methodContext,
                     const UA_NodeId *objectId, void *objectContext,
                     size_t inputSize, const UA_Variant *input,
                     size_t outputSize, UA_Variant *output)
{
    (void)server; (void)sessionId; (void)sessionContext;
    (void)methodId; (void)methodContext; (void)objectId; (void)objectContext;
    (void)outputSize;
    if (inputSize != 1 || !UA_Variant_hasScalarType(&input[0], &UA_TYPES[UA_TYPES_STRING]))
        return UA_STATUSCODE_BADINVALIDARGUMENT;

    /* 变量名大写规范化 (ST 变量名存储为大写) */
    char name[40];
    size_t nlen = ((UA_String *)input[0].data)->length;
    if (nlen == 0 || nlen >= sizeof(name)) nlen = sizeof(name) - 1;
    for (size_t i = 0; i < nlen; i++) {
        char c = ((const char *)((UA_String *)input[0].data)->data)[i];
        name[i] = (char)((c >= 'a' && c <= 'z') ? c - 'a' + 'A' : c);
    }
    name[nlen] = '\0';

    PlcVarSnap_t snaps[PLC_USER_VAR_MAX + 4];
    int n_total = 0;
    int nsnap = plc_core_snapshot_vars(snaps, PLC_USER_VAR_MAX + 4, &n_total);
    double val = 0.0;
    UA_Int32 ret = -1;
    for (int i = 0; i < nsnap; i++) {
        if (strcmp(snaps[i].name, name) == 0) {
            val = snaps[i].value;
            ret = 0;
            break;
        }
    }
    UA_Double dv = val;
    UA_Variant_setScalarCopy(&output[0], &dv, &UA_TYPES[UA_TYPES_DOUBLE]);
    UA_Variant_setScalarCopy(&output[1], &ret, &UA_TYPES[UA_TYPES_INT32]);
    return UA_STATUSCODE_GOOD;
}

/* ReadVar 注册 (专用 helper: 2 出参 Double+Int32, 既有 helper 均单出参) */
static UA_StatusCode
add_plc_readvar_method(UA_Server *s, const char *id_suffix, const UA_NodeId parent,
                       const char *browse_name, const char *desc)
{
    OpcNodeCtx *ctx = mtd_ctx_new(OM_PLC_READVAR);
    if (!ctx) {
        fprintf(stderr, "[opcua] add method %s fail: ctx pool exhausted\n", id_suffix);
        return UA_STATUSCODE_BADINTERNALERROR;
    }
    char nodeid_str[128];
    snprintf(nodeid_str, sizeof(nodeid_str), "CNC.%s", id_suffix);

    UA_MethodAttributes ma;
    UA_MethodAttributes_init(&ma);
    ma.displayName = UA_LOCALIZEDTEXT("en-US", (char *)browse_name);
    ma.description = UA_LOCALIZEDTEXT("en-US", (char *)desc);
    ma.executable = true;
    ma.userExecutable = true;

    UA_Argument in_arg;
    UA_Argument_init(&in_arg);
    in_arg.name = UA_STRING((char *)"name");
    in_arg.description = UA_LOCALIZEDTEXT("en-US", (char *)"PLC variable name (case-insensitive)");
    in_arg.dataType = UA_TYPES[UA_TYPES_STRING].typeId;
    in_arg.valueRank = -1;

    UA_Argument out_args[2];
    UA_Argument_init(&out_args[0]);
    out_args[0].name = UA_STRING((char *)"value");
    out_args[0].description = UA_LOCALIZEDTEXT("en-US", (char *)"variable value");
    out_args[0].dataType = UA_TYPES[UA_TYPES_DOUBLE].typeId;
    out_args[0].valueRank = -1;
    UA_Argument_init(&out_args[1]);
    out_args[1].name = UA_STRING((char *)"ret");
    out_args[1].description = UA_LOCALIZEDTEXT("en-US", (char *)"0=found / -1=not found");
    out_args[1].dataType = UA_TYPES[UA_TYPES_INT32].typeId;
    out_args[1].valueRank = -1;

    UA_StatusCode sc = UA_Server_addMethodNode(
        s,
        UA_NODEID_STRING(OPCUA_NAMESPACE_INDEX, nodeid_str),
        parent,
        UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT),
        UA_QUALIFIEDNAME(OPCUA_NAMESPACE_INDEX, (char *)browse_name),
        ma, opcua_plc_readvar_cb,
        1, &in_arg, 2, out_args,
        ctx, NULL);
    if (sc != UA_STATUSCODE_GOOD)
        fprintf(stderr, "[opcua] add method node %s fail: 0x%08x\n", nodeid_str, sc);
    return sc;
}

/* 标量入参构造 (add_method 配套) */
static UA_Argument arg_in_string(const char *name, const char *desc)
{
    UA_Argument a;
    UA_Argument_init(&a);
    a.name = UA_STRING((char *)name);
    a.description = UA_LOCALIZEDTEXT("en-US", (char *)desc);
    a.dataType = UA_TYPES[UA_TYPES_STRING].typeId;
    a.valueRank = -1;
    return a;
}
static UA_Argument arg_in_int32(const char *name, const char *desc)
{
    UA_Argument a;
    UA_Argument_init(&a);
    a.name = UA_STRING((char *)name);
    a.description = UA_LOCALIZEDTEXT("en-US", (char *)desc);
    a.dataType = UA_TYPES[UA_TYPES_INT32].typeId;
    a.valueRank = -1;
    return a;
}
static UA_Argument arg_in_double(const char *name, const char *desc)
{
    UA_Argument a;
    UA_Argument_init(&a);
    a.name = UA_STRING((char *)name);
    a.description = UA_LOCALIZEDTEXT("en-US", (char *)desc);
    a.dataType = UA_TYPES[UA_TYPES_DOUBLE].typeId;
    a.valueRank = -1;
    return a;
}
static UA_Argument arg_in_boolean(const char *name, const char *desc)
{
    UA_Argument a;
    UA_Argument_init(&a);
    a.name = UA_STRING((char *)name);
    a.description = UA_LOCALIZEDTEXT("en-US", (char *)desc);
    a.dataType = UA_TYPES[UA_TYPES_BOOLEAN].typeId;
    a.valueRank = -1;
    return a;
}

/* 对象节点注册 helper: nodeid_full 即完整 id (如 "CNC" / "CNC.Axis") */
static UA_NodeId
add_obj(UA_Server *s, const char *nodeid_full, const UA_NodeId parent,
        const UA_NodeId ref_type, const char *browse_name)
{
    UA_ObjectAttributes attr;
    UA_ObjectAttributes_init(&attr);
    attr.displayName = UA_LOCALIZEDTEXT("en-US", (char *)browse_name);

    UA_NodeId out = UA_NODEID_NULL;
    UA_Server_addObjectNode(
        s,
        UA_NODEID_STRING(OPCUA_NAMESPACE_INDEX, (char *)nodeid_full),
        parent, ref_type,
        UA_QUALIFIEDNAME(OPCUA_NAMESPACE_INDEX, (char *)browse_name),
        UA_NODEID_NUMERIC(0, UA_NS0ID_BASEOBJECTTYPE),
        attr, NULL, &out);
    return out;
}

/* @Context: Non-RealTime Background Thread (server 线程启动期一次)
 * 按 kernel_init 已配置的轴拓扑 (g_axis_map) 创建轴对象与属性节点。
 * 客户端 ScanAxesAndSubscribe Browse "ns=1;s=CNC.Axis" 只取 Object 子节点,
 * browseName 即轴名 — 与本函数创建结构一致。 */
static void build_axis_nodes(UA_Server *s, const UA_NodeId axis_parent)
{
    /* type = UA_TYPES 下标; kind = 读回调分支 */
    static const struct { const char *attr; uint8_t kind; UA_UInt32 type; } attrs[] = {
        { "ActualPosition",   OV_AXIS_ACTUAL_POS,   UA_TYPES_DOUBLE  },
        { "CommandPosition",  OV_AXIS_CMD_POS,      UA_TYPES_DOUBLE  },
        { "MechanicalPosition", OV_AXIS_MECH_POS,   UA_TYPES_DOUBLE  },
        { "ProgramPosition",  OV_AXIS_PROG_POS,     UA_TYPES_DOUBLE  },
        { "RemainingDistance", OV_AXIS_REMAIN_DIST, UA_TYPES_DOUBLE  },
        { "Active",           OV_AXIS_ACTIVE,       UA_TYPES_BOOLEAN },
        /* 契约 §25 (2026-11-27 落地): 伺服状态字 + 驱动器故障码 */
        { "StatusWord",       OV_AXIS_STATUS_WORD,  UA_TYPES_UINT16  },
        { "DriveAlarmCode",   OV_AXIS_DRIVE_ALARM,  UA_TYPES_INT32   },
        /* 参考点 (2026-12-03): 该轴 G53 是否已建立 (快照 v7) */
        { "Referenced",       OV_AXIS_REFERENCED,   UA_TYPES_BOOLEAN },
    };

    for (int letter = 0; letter < 26; letter++) {
        int idx = g_axis_map[letter];
        if (idx < 0 || idx >= AXIS_NUM) continue;

        const char *axis_name = g_axis[idx].axis_name;   /* 如 "X" */
        if (axis_name[0] == '\0') continue;

        char axis_obj_id[32];
        snprintf(axis_obj_id, sizeof(axis_obj_id), "CNC.Axis.%s", axis_name);
        UA_NodeId axis_obj = add_obj(s, axis_obj_id, axis_parent,
                                     UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT),
                                     axis_name);

        for (size_t k = 0; k < sizeof(attrs) / sizeof(attrs[0]); k++) {
            const UA_NodeId *dt = &UA_TYPES[attrs[k].type].typeId;
            char leaf[64];
            snprintf(leaf, sizeof(leaf), "Axis.%s.%s", axis_name, attrs[k].attr);
            UA_StatusCode sc = add_var(s, leaf, axis_obj, attrs[k].attr,
                                       dt, attrs[k].kind, idx, false, -1);
            if (sc != UA_STATUSCODE_GOOD)
                fprintf(stderr, "[opcua] add axis var %s fail: 0x%08x\n", leaf, sc);
        }
        printf("[opcua] axis object exposed: %s (idx=%d)\n", axis_name, idx);
    }
}

/* @Context: Non-RealTime Background Thread (server 线程启动期一次)
 * P3: CNC.Config 对象 (契约 §10) — 全局配置变量 + 每轴配置变量 + 配置方法。
 * 2026-12-06: 契约 §18 回零配置落地 — 每轴 +5 变量 (Home*), 全局 +2 (HomingOrder /
 * HomingAutoOnInit), +2 方法 (SetHoming / SetHomingOrder)。
 * 变量 DataSource 现读 g_axis/g_planner_config/g_kin_config (无缓存);
 * 方法处理器调 SMC_Config* (与 9527 RPC 复用同一批入口)。
 * 拓扑不暴露 (重启级, 仅档案文件); ppu 变量只读, 写走 SetPulsePerUnit。 */
static void build_config_nodes(UA_Server *s, const UA_NodeId ns_cnc)
{
    UA_NodeId ns_cfg = add_obj(s, "CNC.Config", ns_cnc,
            UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), "Config");

    /* ---- 全局配置变量 ---- */
    add_var(s, "Config.ToolLen",          ns_cfg, "ToolLen",          &UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_CFG_TOOL_LEN,     -1, false, -1);
    add_var(s, "Config.PivotX",           ns_cfg, "PivotX",           &UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_CFG_PIVOT_X,      -1, false, -1);
    add_var(s, "Config.PivotY",           ns_cfg, "PivotY",           &UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_CFG_PIVOT_Y,      -1, false, -1);
    add_var(s, "Config.PivotZ",           ns_cfg, "PivotZ",           &UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_CFG_PIVOT_Z,      -1, false, -1);
    add_var(s, "Config.CornerTolerance",  ns_cfg, "CornerTolerance",  &UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_CFG_CORNER_TOL,   -1, false, -1);
    add_var(s, "Config.MaxCentripetalAcc",ns_cfg, "MaxCentripetalAcc",&UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_CFG_CENTRI_ACC,   -1, false, -1);
    add_var(s, "Config.ProfileDirty",     ns_cfg, "ProfileDirty",     &UA_TYPES[UA_TYPES_INT32].typeId,    OV_CFG_DIRTY,        -1, false, -1);
    /* 写保护开关 (仿 Fanuc PWE): 唯一可写配置变量, 默认 true=锁定 */
    add_var(s, "Config.WriteProtect",     ns_cfg, "WriteProtect",     &UA_TYPES[UA_TYPES_BOOLEAN].typeId,  OV_CFG_WRITE_PROTECT,-1, true,  -1);
    /* 契约 §18.1 (2026-12-06 落地): 回零顺序与上电自动回零, 读运行值 */
    add_var(s, "Config.HomingOrder",      ns_cfg, "HomingOrder",      &UA_TYPES[UA_TYPES_STRING].typeId,   OV_CFG_HOMING_ORDER, -1, false, -1);
    add_var(s, "Config.HomingAutoOnInit", ns_cfg, "HomingAutoOnInit", &UA_TYPES[UA_TYPES_INT32].typeId,    OV_CFG_HOMING_AUTO_INIT, -1, false, -1);
    /* 运动学是否已应用: false 时 ToolLen/Pivot* 是内核默认而非档案值 (RTCP 不可用) */
    add_var(s, "Config.KinematicsApplied", ns_cfg, "KinematicsApplied", &UA_TYPES[UA_TYPES_BOOLEAN].typeId, OV_CFG_KIN_APPLIED, -1, false, -1);

    /* ---- 每轴配置变量 (按 g_axis_map 拓扑动态, 仿 build_axis_nodes) ---- */
    static const struct {
        const char *attr;
        uint8_t     kind;
        int         is_int;   /* 1=Int32, 0=Double */
    } attrs[] = {
        { "MaxSpeed",        OV_CFG_MAX_SPEED,  0 },
        { "MaxAccel",        OV_CFG_MAX_ACC,    0 },
        { "MaxDecel",        OV_CFG_MAX_DEC,    0 },
        { "PulsePerUnit",    OV_CFG_PPU,        0 },
        { "AxisType",        OV_CFG_AXIS_TYPE,  1 },
        { "EqRadius",        OV_CFG_EQ_RADIUS,  0 },
        { "SoftLimitEnable", OV_CFG_SL_ENABLE,  1 },
        { "SoftLimitNeg",    OV_CFG_SL_NEG,     0 },
        { "SoftLimitPos",    OV_CFG_SL_POS,     0 },
        /* 契约 §18.1 (2026-12-06 落地): 回零参数读回 */
        { "HomeEnable",      OV_CFG_HOME_ENABLE,   1 },
        { "HomeMethod",      OV_CFG_HOME_METHOD,   1 },
        { "HomeSpeed",       OV_CFG_HOME_SPEED,    0 },
        { "HomeDirection",   OV_CFG_HOME_DIRECTION,1 },
        { "HomeTimeoutMs",   OV_CFG_HOME_TIMEOUT,  1 },
    };

    for (int letter = 0; letter < 26; letter++) {
        int idx = g_axis_map[letter];
        if (idx < 0 || idx >= AXIS_NUM) continue;
        const char *axis_name = g_axis[idx].axis_name;
        if (axis_name[0] == '\0') continue;

        char axis_obj_id[40];
        snprintf(axis_obj_id, sizeof(axis_obj_id), "CNC.Config.Axis.%s", axis_name);
        UA_NodeId axis_obj = add_obj(s, axis_obj_id, ns_cfg,
                                     UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT),
                                     axis_name);

        for (size_t k = 0; k < sizeof(attrs) / sizeof(attrs[0]); k++) {
            const UA_NodeId *dt = attrs[k].is_int
                ? &UA_TYPES[UA_TYPES_INT32].typeId
                : &UA_TYPES[UA_TYPES_DOUBLE].typeId;
            char leaf[72];
            snprintf(leaf, sizeof(leaf), "Config.Axis.%s.%s", axis_name, attrs[k].attr);
            UA_StatusCode sc = add_var(s, leaf, axis_obj, attrs[k].attr,
                                       dt, attrs[k].kind, idx, false, -1);
            if (sc != UA_STATUSCODE_GOOD)
                fprintf(stderr, "[opcua] add config var %s fail: 0x%08x\n", leaf, sc);
        }
    }

    /* ---- 6 配置方法 (返回 Int32 生效码) ---- */
    {
        UA_Argument in[6] = {
            arg_in_string("axis",      "axis letter"),
            arg_in_int32("type",       "0=linear 1=rotary"),
            arg_in_double("maxSpeed",  "max speed (mm/s or deg/s)"),
            arg_in_double("maxAccel",  "max accel"),
            arg_in_double("maxDecel",  "max decel"),
            arg_in_double("eqRadius",  "equivalent radius (rotary, mm)"),
        };
        add_config_method(s, "Config.SetAxisDynamics", ns_cfg, "SetAxisDynamics",
                          "set axis dynamics (idle only)", OM_CONFIG_SET_DYNAMICS, in, 6);
    }
    {
        UA_Argument in[4] = {
            arg_in_string("axis",   "axis letter"),
            arg_in_int32("enable",  "0=off 1=on"),
            arg_in_double("neg",    "negative limit"),
            arg_in_double("pos",    "positive limit"),
        };
        add_config_method(s, "Config.SetSoftLimit", ns_cfg, "SetSoftLimit",
                          "set soft limits", OM_CONFIG_SET_SOFTLIMIT, in, 4);
    }
    {
        UA_Argument in[2] = {
            arg_in_double("cornerTolerance",   "G64 corner tolerance (mm)"),
            arg_in_double("maxCentripetalAcc", "max centripetal accel (mm/s^2)"),
        };
        add_config_method(s, "Config.SetPlannerParams", ns_cfg, "SetPlannerParams",
                          "set planner params", OM_CONFIG_SET_PLANNER, in, 2);
    }
    {
        UA_Argument in[4] = {
            arg_in_double("toolLen", "tool length (mm)"),
            arg_in_double("pivotX",  "pivot offset X"),
            arg_in_double("pivotY",  "pivot offset Y"),
            arg_in_double("pivotZ",  "pivot offset Z"),
        };
        add_config_method(s, "Config.SetKinematics", ns_cfg, "SetKinematics",
                          "set 5-axis kinematics offsets (idle only)", OM_CONFIG_SET_KINEMATICS, in, 4);
    }
    {
        UA_Argument in[2] = {
            arg_in_string("axis", "axis letter"),
            arg_in_double("ppu",  "pulse per unit (>0)"),
        };
        add_config_method(s, "Config.SetPulsePerUnit", ns_cfg, "SetPulsePerUnit",
                          "set ppu (saved, takes effect after restart)", OM_CONFIG_SET_PPU, in, 2);
    }
    add_config_method(s, "Config.SaveProfile", ns_cfg, "SaveProfile",
                      "explicit save machine profile", OM_CONFIG_SAVE_PROFILE, NULL, 0);
    /* 契约 §18.2 (2026-12-06 落地): 回零配置写方法 */
    {
        UA_Argument in[5] = {
            arg_in_string("axis",     "axis letter"),
            arg_in_int32("method",    "homing method (35 only)"),
            arg_in_double("speedMmS", "homing speed mm/s (0 = axis max speed; must not exceed it)"),
            arg_in_int32("direction", "+1 / -1 (not used by method 35)"),
            arg_in_int32("timeoutMs", "timeout 1000..60000"),
        };
        add_config_method(s, "Config.SetHoming", ns_cfg, "SetHoming",
                          "set per-axis homing params; fields equal to current values are left untouched",
                          OM_CONFIG_SET_HOMING, in, 5);
    }
    {
        UA_Argument in[2] = {
            arg_in_string("order",     "homing order, e.g. ZXYBC"),
            arg_in_int32("autoOnInit", "1 = home on power-up, 0 = manual, -1 = keep current"),
        };
        add_config_method(s, "Config.SetHomingOrder", ns_cfg, "SetHomingOrder",
                          "set homing order (idle only)", OM_CONFIG_SET_HOMING_ORDER, in, 2);
    }
}

/* @Context: Non-RealTime Background Thread (server 线程启动期一次)
 * P0-3 (2026-09-03): CNC.Laser 激光面 — 契约 §11。
 * 状态 15 变量全只读 (DataSource 现拉 SMC_GetLaserState, 与 RPC 0x0033 同源);
 * 6 方法 Boolean out (opcua_method_cb, 运行时工艺参数不走 config_cb 写保护)。
 * ctx 池余量: 变量 192 用 ~114 → +15 OK; 方法 32 用 ~24 → +6 OK。 */
static void build_laser_nodes(UA_Server *s, const UA_NodeId ns_cnc)
{
    UA_NodeId ns_laser = add_obj(s, "CNC.Laser", ns_cnc,
            UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), "Laser");

    add_var(s, "Laser.Enable",        ns_laser, "Enable",        &UA_TYPES[UA_TYPES_INT32].typeId,   OV_LASER_ENABLE,       -1, false, -1);
    add_var(s, "Laser.Shutter",       ns_laser, "Shutter",       &UA_TYPES[UA_TYPES_INT32].typeId,   OV_LASER_SHUTTER,      -1, false, -1);
    add_var(s, "Laser.PowerW",        ns_laser, "PowerW",        &UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_LASER_POWER_W,      -1, false, -1);
    add_var(s, "Laser.FreqHz",        ns_laser, "FreqHz",        &UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_LASER_FREQ_HZ,      -1, false, -1);
    add_var(s, "Laser.GasSelect",     ns_laser, "GasSelect",     &UA_TYPES[UA_TYPES_INT32].typeId,   OV_LASER_GAS_SELECT,   -1, false, -1);
    add_var(s, "Laser.GasPressure",   ns_laser, "GasPressure",   &UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_LASER_GAS_PRESSURE, -1, false, -1);
    add_var(s, "Laser.Interlock",     ns_laser, "Interlock",     &UA_TYPES[UA_TYPES_INT32].typeId,   OV_LASER_INTERLOCK,    -1, false, -1);
    add_var(s, "Laser.EmergencyKill", ns_laser, "EmergencyKill", &UA_TYPES[UA_TYPES_INT32].typeId,   OV_LASER_EKILL,        -1, false, -1);
    add_var(s, "Laser.BasePowerW",    ns_laser, "BasePowerW",    &UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_LASER_P_BASE,       -1, false, -1);
    add_var(s, "Laser.ActualSpeed",   ns_laser, "ActualSpeed",   &UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_LASER_V_ACTUAL,     -1, false, -1);
    add_var(s, "Laser.CouplingMode",  ns_laser, "CouplingMode",  &UA_TYPES[UA_TYPES_INT32].typeId,   OV_LASER_COUPLING_MODE,-1, false, -1);
    add_var(s, "Laser.IsPiercing",    ns_laser, "IsPiercing",    &UA_TYPES[UA_TYPES_INT32].typeId,   OV_LASER_IS_PIERCING,  -1, false, -1);
    add_var(s, "Laser.SegFlags",      ns_laser, "SegFlags",      &UA_TYPES[UA_TYPES_INT32].typeId,   OV_LASER_SEG_FLAGS,    -1, false, -1);
    add_var(s, "Laser.PierceCount",   ns_laser, "PierceCount",   &UA_TYPES[UA_TYPES_INT32].typeId,   OV_LASER_PIERCE_COUNT, -1, false, -1);
    add_var(s, "Laser.OnTimeMs",      ns_laser, "OnTimeMs",      &UA_TYPES[UA_TYPES_INT64].typeId,   OV_LASER_ON_TIME,      -1, false, -1);

    {
        UA_Argument in[1] = { arg_in_double("powerW", "laser base power (W)") };
        add_method(s, "Laser.SetPower", ns_laser, "SetPower",
                   "set laser base power (W, next-segment effective)",
                   OM_LASER_SET_POWER, in, 1);
    }
    {
        UA_Argument in[1] = { arg_in_double("freqHz", "laser frequency (Hz)") };
        add_method(s, "Laser.SetFrequency", ns_laser, "SetFrequency",
                   "set laser frequency (Hz)", OM_LASER_SET_FREQ, in, 1);
    }
    {
        UA_Argument in[2] = {
            arg_in_int32("select",       "0=off 1=N2 2=O2 3=Air"),
            arg_in_double("pressureBar", "assist gas pressure (bar)"),
        };
        add_method(s, "Laser.SetGas", ns_laser, "SetGas",
                   "select gas and set pressure (next-segment effective)",
                   OM_LASER_SET_GAS, in, 2);
    }
    {
        UA_Argument in[2] = {
            arg_in_int32("mode",    "0=off 1=table lookup"),
            arg_in_double("vThresh", "low-speed threshold (mm/s)"),
        };
        add_method(s, "Laser.SetCoupling", ns_laser, "SetCoupling",
                   "set power-speed coupling", OM_LASER_SET_COUPLING, in, 2);
    }
    {
        UA_Argument in[2] = {
            arg_in_int32("channel", "AO channel (0-3)"),
            arg_in_double("maxBar", "pressure range (bar, >0)"),
        };
        add_method(s, "Laser.ConfigGasRange", ns_laser, "ConfigGasRange",
                   "configure gas pressure AO channel and range",
                   OM_LASER_CONFIG_GAS_RANGE, in, 2);
    }
    {
        UA_Argument in[1] = { arg_in_double("ratio", "micro-joint power ratio (0,1]") };
        add_method(s, "Laser.ConfigMicroJoint", ns_laser, "ConfigMicroJoint",
                   "set micro-joint power ratio", OM_LASER_CONFIG_MICRO_JOINT, in, 1);
    }
    {
        UA_Argument in[3] = {
            arg_in_double("powerMaxW", "power full-scale (W, >0)"),
            arg_in_double("freqMaxHz", "frequency full-scale (Hz, >0)"),
            arg_in_double("powerMinW", "power minimum (W, >=0)"),
        };
        add_method(s, "Laser.ConfigRange", ns_laser, "ConfigRange",
                   "configure laser power/frequency full-scale range",
                   OM_LASER_CONFIG_RANGE, in, 3);
    }
}

/* @Context: Non-RealTime Background Thread (server 线程启动期一次)
 * P1-5 (2026-09-12): CNC.PLC watch 面 — 契约 §12。
 * 13 只读变量 (plc_core status / F-G 区镜像) + ReadVar 方法 (watch 用户变量)。
 * ctx 池余量: 变量 ~129+13=142/192 OK; 方法 ~26+1=27/32 OK。 */
static void build_plc_nodes(UA_Server *s, const UA_NodeId ns_cnc)
{
    UA_NodeId ns_plc = add_obj(s, "CNC.PLC", ns_cnc,
            UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), "PLC");

    add_var(s, "PLC.State",         ns_plc, "State",         &UA_TYPES[UA_TYPES_INT32].typeId,  OV_PLC_STATE,     -1, false, -1);
    add_var(s, "PLC.NVars",         ns_plc, "NVars",         &UA_TYPES[UA_TYPES_INT32].typeId,  OV_PLC_NVARS,     -1, false, -1);
    add_var(s, "PLC.NStmts",        ns_plc, "NStmts",        &UA_TYPES[UA_TYPES_INT32].typeId,  OV_PLC_NSTMTS,    -1, false, -1);
    add_var(s, "PLC.TextLen",       ns_plc, "TextLen",       &UA_TYPES[UA_TYPES_INT32].typeId,  OV_PLC_TEXTLEN,   -1, false, -1);
    add_var(s, "PLC.Heartbeat",     ns_plc, "Heartbeat",     &UA_TYPES[UA_TYPES_INT32].typeId,  OV_PLC_HEARTBEAT, -1, false, -1);
    add_var(s, "PLC.CycleUs",       ns_plc, "CycleUs",       &UA_TYPES[UA_TYPES_INT32].typeId,  OV_PLC_CYCLE_US,  -1, false, -1);
    add_var(s, "PLC.ErrLine",       ns_plc, "ErrLine",       &UA_TYPES[UA_TYPES_INT32].typeId,  OV_PLC_ERR_LINE,  -1, false, -1);
    add_var(s, "PLC.ErrMsg",        ns_plc, "ErrMsg",        &UA_TYPES[UA_TYPES_STRING].typeId, OV_PLC_ERR_MSG,   -1, false, -1);
    add_var(s, "PLC.FPeripheralOk", ns_plc, "FPeripheralOk", &UA_TYPES[UA_TYPES_INT32].typeId,  OV_PLC_F_PERIPHERAL_OK, -1, false, -1);
    add_var(s, "PLC.FStatus",       ns_plc, "FStatus",       &UA_TYPES[UA_TYPES_INT32].typeId,  OV_PLC_F_STATUS,  -1, false, -1);
    add_var(s, "PLC.FMcodeFin",     ns_plc, "FMcodeFin",     &UA_TYPES[UA_TYPES_INT32].typeId,  OV_PLC_F_MCODE_FIN, -1, false, -1);
    add_var(s, "PLC.GMcode",        ns_plc, "GMcode",        &UA_TYPES[UA_TYPES_INT32].typeId,  OV_PLC_G_MCODE,   -1, false, -1);
    add_var(s, "PLC.GMcodeStrobe",  ns_plc, "GMcodeStrobe",  &UA_TYPES[UA_TYPES_INT32].typeId,  OV_PLC_G_MCODE_STROBE, -1, false, -1);

    add_plc_readvar_method(s, "PLC.ReadVar", ns_plc, "ReadVar",
                           "read PLC user variable value by name");

    /* P1.5-2: Force 族 (config-style Int32 出参; 写保护白名单见 cb 闸门) */
    {
        UA_Argument in[3] = {
            arg_in_string("name", "PLC variable name (case-insensitive)"),
            arg_in_double("val",  "forced value"),
            arg_in_int32("on",    "1=force 0=release"),
        };
        add_config_method(s, "PLC.ForceVar", ns_plc, "ForceVar",
                          "force PLC user variable (output-force semantics)",
                          OM_PLC_FORCEVAR, in, 3);
    }
    add_config_method(s, "PLC.ForceClear", ns_plc, "ForceClear",
                      "clear all PLC variable forces", OM_PLC_FORCECLEAR, NULL, 0);
}

/* @Context: Non-RealTime Background Thread (server 线程启动期一次) */
static void build_address_space(UA_Server *s)
{
    const UA_NodeId ns_cnc = UA_NODEID_STRING(OPCUA_NAMESPACE_INDEX, "CNC");

    /* 根对象 CNC 挂 Objects 文件夹 (Organizes) */
    add_obj(s, "CNC", UA_NODEID_NUMERIC(0, UA_NS0ID_OBJECTSFOLDER),
            UA_NODEID_NUMERIC(0, UA_NS0ID_ORGANIZES), "CNC");

    /* ---- Machine 对象 ---- */
    UA_NodeId ns_machine = add_obj(s, "CNC.Machine", ns_cnc,
            UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), "Machine");
    add_var(s, "Machine.Status",      ns_machine, "Status",      &UA_TYPES[UA_TYPES_INT32].typeId,   OV_MACHINE_STATUS,    -1, false, -1);
    add_var(s, "Machine.Mode",        ns_machine, "Mode",        &UA_TYPES[UA_TYPES_INT32].typeId,   OV_MACHINE_MODE,      -1, false, -1);
    add_var(s, "Machine.PowerOnSpan", ns_machine, "PowerOnSpan", &UA_TYPES[UA_TYPES_STRING].typeId,  OV_MACHINE_POWERON,   -1, false, -1);
    add_var(s, "Machine.DateTime",    ns_machine, "DateTime",    &UA_TYPES[UA_TYPES_STRING].typeId,  OV_MACHINE_DATETIME,  -1, false, -1);
    /* 速度/倍率归 CNC.Machine (契约 §1; 2026-11-26 自 CNC 根迁入 — 原路径与契约、
     * 客户端 CncNodeMap.h 不一致, 客户端读到 BadNodeIdUnknown 被静默吞成 0) */
    add_var(s, "Machine.ActualSpeed",    ns_machine, "ActualSpeed",    &UA_TYPES[UA_TYPES_DOUBLE].typeId, OV_ACTUAL_SPEED,    -1, false, -1);
    add_var(s, "Machine.FeedOverride",   ns_machine, "FeedOverride",   &UA_TYPES[UA_TYPES_DOUBLE].typeId, OV_FEED_OVERRIDE,   -1, true,  -1);
    add_var(s, "Machine.RapidOverride",  ns_machine, "RapidOverride",  &UA_TYPES[UA_TYPES_DOUBLE].typeId, OV_RAPID_OVERRIDE,  -1, true,  -1);
    add_var(s, "Machine.SpindleOverride",ns_machine, "SpindleOverride",&UA_TYPES[UA_TYPES_DOUBLE].typeId, OV_SPINDLE_OVERRIDE,-1, true,  -1);

    /* ---- Program 对象 (变量 + 5 方法) ---- */
    UA_NodeId ns_program = add_obj(s, "CNC.Program", ns_cnc,
            UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), "Program");
    add_var(s, "Program.Name",        ns_program, "Name",        &UA_TYPES[UA_TYPES_STRING].typeId,  OV_PROGRAM_NAME,        -1, false, -1);
    add_var(s, "Program.MainName",    ns_program, "MainName",    &UA_TYPES[UA_TYPES_STRING].typeId,  OV_PROGRAM_MAINNAME,    -1, false, -1);
    add_var(s, "Program.CurrentLine", ns_program, "CurrentLine", &UA_TYPES[UA_TYPES_INT32].typeId,   OV_PROGRAM_CURRENTLINE, -1, false, -1);
    add_var(s, "Program.LineCount",   ns_program, "LineCount",   &UA_TYPES[UA_TYPES_INT32].typeId,   OV_PROGRAM_LINECOUNT,   -1, false, -1);

    add_method(s, "Program.Start",  ns_program, "Start",  "cycle start", OM_PROGRAM_START,  NULL, 0);
    add_method(s, "Program.Pause",  ns_program, "Pause",  "feedhold",    OM_PROGRAM_PAUSE,  NULL, 0);
    add_method(s, "Program.Resume", ns_program, "Resume", "resume",      OM_PROGRAM_RESUME, NULL, 0);
    add_method(s, "Program.Stop",   ns_program, "Stop",   "abort",       OM_PROGRAM_STOP,   NULL, 0);

    /* Program.Load(String filePath): G 代码路径 (Linux 路径; Windows 盘符
     * 路径自动转 /mnt, 仅 WSL2 部署有意义) */
    {
        UA_Argument in = arg_in_string("filePath", "G-code file path");
        add_method(s, "Program.Load", ns_program, "Load", "Load G-code file (preview)",
                   OM_PROGRAM_LOAD, &in, 1);
    }

    /* ---- Alarm 对象 ---- */
    UA_NodeId ns_alarm = add_obj(s, "CNC.Alarm", ns_cnc,
            UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), "Alarm");
    add_var(s, "Alarm.Count", ns_alarm, "Count", &UA_TYPES[UA_TYPES_INT32].typeId,  OV_ALARM_COUNT, -1, false, -1);
    /* valueRank=-2 (Any): open62541 addNode 静态 typecheck 拒绝 valueRank=1
     * (一维数组) 且无 attr.value 初值的 DataSource 节点 (BadTypeMismatch)。
     * -2 是规范合法的宽松声明, 客户端按值类型 (String[]) 解析, 不受影响。 */
    add_var(s, "Alarm.List",  ns_alarm, "List",  &UA_TYPES[UA_TYPES_STRING].typeId, OV_ALARM_LIST,  -1, false, -2);
    /* 2026-12-05: 警告/保护动作面 (severity >= WARN) — 手轮软限位钳位、闸门减速停等 */
    add_var(s, "Alarm.WarnCount", ns_alarm, "WarnCount", &UA_TYPES[UA_TYPES_INT32].typeId, OV_WARN_COUNT, -1, false, -1);
    add_var(s, "Alarm.WarnList",  ns_alarm, "WarnList",  &UA_TYPES[UA_TYPES_STRING].typeId, OV_WARN_LIST, -1, false, -2);

    /* ---- System / Home / Jog 对象 ---- */
    UA_NodeId ns_system = add_obj(s, "CNC.System", ns_cnc,
            UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), "System");
    add_method(s, "System.Reset", ns_system, "Reset",
               "stop + clear alarm", OM_SYSTEM_RESET, NULL, 0);
    /* 软急停 (ISO 13850 软件层): Abort + 软停机刹车 + 激光 kill + SafeLift;
     * 不可拒恒 true, 恢复走 System.Reset */
    add_method(s, "System.EStop", ns_system, "EStop",
               "software emergency stop (recover via Reset)", OM_SYSTEM_ESTOP, NULL, 0);

    /* Home 对象: 回零状态/进度 + 单轴/全轴回零 (实机 G53 基准) */
    UA_NodeId ns_home = add_obj(s, "CNC.Home", ns_cnc,
            UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), "Home");
    add_var(s, "Home.State",    ns_home, "State",    &UA_TYPES[UA_TYPES_INT32].typeId,  OV_HOME_STATE,    -1, false, -1);
    add_var(s, "Home.Progress", ns_home, "Progress", &UA_TYPES[UA_TYPES_DOUBLE].typeId, OV_HOME_PROGRESS, -1, false, -1);
    add_method(s, "Home.All", ns_home, "All",
               "home all axes (serial, Z first)", OM_HOME_ALL, NULL, 0);
    {
        UA_Argument in = arg_in_string("axis", "axis letter");
        add_method(s, "Home.Axis", ns_home, "Axis",
                   "home single axis", OM_HOME_AXIS, &in, 1);
    }
    {
        UA_Argument in = arg_in_string("axes", "axis letters, e.g. \"BC\"");
        add_method(s, "Home.Order", ns_home, "Order",
                   "home axis subset in order", OM_HOME_ORDER, &in, 1);
    }
    /* v1.5 (2026-08-28): 当前位设为激活 WCS 零点 (main 时代 SetZero 语义,
     * 纯偏置写无运动); 之后 Home.* 回零物理回到该点 */
    {
        UA_Argument in = arg_in_string("axis", "axis letter (length 1) or \"ALL\"");
        add_method(s, "Home.SetOrigin", ns_home, "SetOrigin",
                   "set current position as active WCS origin (no motion)",
                   OM_HOME_SET_ORIGIN, &in, 1);
    }
    /* 参考点 (2026-12-03): 逐轴 G53 是否已建立 (bit i = 轴 i) + SetReference 方法
     * (标定 / 参考丢失后重新采纳; 改档案 → 注册为 config 方法, 受 WriteProtect 约束) */
    add_var(s, "Home.ReferencedMask", ns_home, "ReferencedMask",
            &UA_TYPES[UA_TYPES_UINT32].typeId, OV_HOME_REFERENCED_MASK, -1, false, -1);
    {
        UA_Argument in[2] = {
            arg_in_string("axis", "axis letter"),
            arg_in_double("g53Pos", "current G53 coordinate of this axis (0 = set zero here)")
        };
        add_config_method(s, "Home.SetReference", ns_home, "SetReference",
                          "tell the system where this axis is (calibrate / re-adopt G53 reference)",
                          OM_HOME_SET_REFERENCE, in, 2);
    }

    UA_NodeId ns_jog = add_obj(s, "CNC.Jog", ns_cnc,
            UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), "Jog");
    {
        UA_Argument in[3] = {
            arg_in_string("axis",   "axis letter"),
            arg_in_int32("dir",     "-1/0/1 (0=stop)"),
            arg_in_double("speed",  "mm/s"),
        };
        add_method(s, "Jog.Move", ns_jog, "Move", "JOG move", OM_JOG_MOVE, in, 3);
    }
    {
        UA_Argument in[4] = {
            arg_in_string("axis",     "axis letter"),
            arg_in_int32("dir",       "-1/+1 direction"),
            arg_in_double("distance", "travel distance (mm, > 0)"),
            arg_in_double("speed",    "mm/s (> 0)"),
        };
        add_method(s, "Jog.MoveInc", ns_jog, "MoveInc", "incremental JOG move",
                   OM_JOG_MOVE_INC, in, 4);
    }

    /* ---- MPG 手轮 (2026-12-02): 状态面 6 变量 + 注入/配置 2 方法 ---- */
    UA_NodeId ns_mpg = add_obj(s, "CNC.Mpg", ns_cnc,
            UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), "Mpg");
    add_var(s, "Mpg.ActiveAxis",   ns_mpg, "ActiveAxis",   &UA_TYPES[UA_TYPES_STRING].typeId,  OV_MPG_ACTIVE_AXIS,  -1, false, -1);
    add_var(s, "Mpg.Enabled",      ns_mpg, "Enabled",      &UA_TYPES[UA_TYPES_BOOLEAN].typeId, OV_MPG_ENABLED,      -1, false, -1);
    add_var(s, "Mpg.VelMode",      ns_mpg, "VelMode",      &UA_TYPES[UA_TYPES_BOOLEAN].typeId, OV_MPG_VEL_MODE,     -1, false, -1);
    add_var(s, "Mpg.DeviceState",  ns_mpg, "DeviceState",  &UA_TYPES[UA_TYPES_INT32].typeId,   OV_MPG_DEVICE_STATE, -1, false, -1);
    add_var(s, "Mpg.Scale",        ns_mpg, "Scale",        &UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_MPG_SCALE,        -1, false, -1);
    add_var(s, "Mpg.Moving",       ns_mpg, "Moving",       &UA_TYPES[UA_TYPES_BOOLEAN].typeId, OV_MPG_MOVING,       -1, false, -1);
    {
        /* Mpg.Inject: 即时增量注入, 与 RPC 0x008F 同源 (闸门拒绝时返回 false) */
        UA_Argument in[4] = {
            arg_in_string("axis",   "axis letter, e.g. \"X\""),
            arg_in_int32("delta",   "count delta (signed, per-detent counts)"),
            arg_in_double("scale",  "mm per count (<=0 keeps current)"),
            arg_in_boolean("enable","1=inject 0=soft-disable"),
        };
        add_method(s, "Mpg.Inject", ns_mpg, "Inject", "MPG virtual injection",
                   OM_MPG_INJECT, in, 4);
    }
    {
        /* Mpg.Config: 速度模式 + 加速分数 + 软使能 (持久化到 [mpg]) */
        UA_Argument in[3] = {
            arg_in_boolean("velMode",       "0=position mode 1=velocity mode"),
            arg_in_double("accelFraction",  "[0.05,1.0] x max_acc"),
            arg_in_boolean("enable",        "1=enable 0=disable"),
        };
        add_method(s, "Mpg.Config", ns_mpg, "Config", "MPG planner configuration",
                   OM_MPG_CONFIG, in, 3);
    }

    /* ---- 手轮模拟 (2026-12-08): CNC.Mpg.Sim* 状态面 9 变量 + 4 方法 ----
     * 语义: 已加载程序以手轮跟随方式运行 (顺时针前进/逆时针原路倒退, 可停在段中间,
     * M 段不入队, 工艺输出强制关)。方法返回 Boolean, 拒绝原因读 SimLastRc
     * (内核返回码原值, 见 inc/smc_api.h SMC_HwVerifyStart/Stop/Run/Config)。
     * SimRun 带 500ms 租约。 */
    add_var(s, "Mpg.SimActive",    ns_mpg, "SimActive",    &UA_TYPES[UA_TYPES_BOOLEAN].typeId, OV_HWSIM_ACTIVE,    -1, false, -1);
    add_var(s, "Mpg.SimState",     ns_mpg, "SimState",     &UA_TYPES[UA_TYPES_INT32].typeId,   OV_HWSIM_STATE,     -1, false, -1);
    add_var(s, "Mpg.SimFlags",     ns_mpg, "SimFlags",     &UA_TYPES[UA_TYPES_INT32].typeId,   OV_HWSIM_FLAGS,     -1, false, -1);
    add_var(s, "Mpg.SimDirection", ns_mpg, "SimDirection", &UA_TYPES[UA_TYPES_INT32].typeId,   OV_HWSIM_DIRECTION, -1, false, -1);
    add_var(s, "Mpg.SimSpeed",     ns_mpg, "SimSpeed",     &UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_HWSIM_SPEED,     -1, false, -1);
    add_var(s, "Mpg.SimPos",       ns_mpg, "SimPos",       &UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_HWSIM_POS,       -1, false, -1);
    add_var(s, "Mpg.SimDetents",   ns_mpg, "SimDetents",   &UA_TYPES[UA_TYPES_INT32].typeId,   OV_HWSIM_DETENTS,   -1, false, -1);
    add_var(s, "Mpg.SimMaxSpeed",  ns_mpg, "SimMaxSpeed",  &UA_TYPES[UA_TYPES_DOUBLE].typeId,  OV_HWSIM_MAX_SPEED, -1, false, -1);
    add_var(s, "Mpg.SimLastRc",    ns_mpg, "SimLastRc",    &UA_TYPES[UA_TYPES_INT32].typeId,   OV_HWSIM_LAST_RC,   -1, false, -1);
    add_method(s, "Mpg.SimStart", ns_mpg, "SimStart",
               "start handwheel simulation of the loaded program", OM_HWSIM_START, NULL, 0);
    add_method(s, "Mpg.SimStop", ns_mpg, "SimStop",
               "stop handwheel simulation (program Stop mid-run / release at end)", OM_HWSIM_STOP, NULL, 0);
    {
        UA_Argument in[2] = {
            arg_in_int32("direction",  "0=stop 1=forward 2=backward"),
            arg_in_double("speedMmS",   "auto-run speed mm/s (>0); 500ms lease, resend periodically"),
        };
        add_method(s, "Mpg.SimRun", ns_mpg, "SimRun",
                   "auto forward/backward for the on-screen handwheel", OM_HWSIM_RUN, in, 2);
    }
    {
        UA_Argument in[1] = {
            arg_in_double("maxSpeedMmS", "max speed mm/s (>0, <=5000, default 25)"),
        };
        add_method(s, "Mpg.SimConfig", ns_mpg, "SimConfig",
                   "handwheel simulation max speed", OM_HWSIM_CONFIG, in, 1);
    }

    /* ---- 轴对象 (按 kernel_init 配置的拓扑动态创建) ---- */
    UA_NodeId ns_axis = add_obj(s, "CNC.Axis", ns_cnc,
            UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), "Axis");
    build_axis_nodes(s, ns_axis);

    /* ---- P3: CNC.Config 配置面 (契约 §10) ---- */
    build_config_nodes(s, ns_cnc);

    /* ---- Laser: CNC.Laser 激光面 (契约 §11, 2026-09-03) ---- */
    build_laser_nodes(s, ns_cnc);
    build_plc_nodes(s, ns_cnc);      /* P1-5: CNC.PLC watch 面 */

    /* ---- Safety 对象 (契约 §24): 本次只落地 ServoOk, 其余安全信号随 §24 后续步骤 ----
     * ServoOk = 全部已配置轴 Operation enabled 且总线无故障 (快照 v5 掩码)。
     * 有轴故障锁存时为 false — 与 Alarm.List 里的伺服故障文字、Axis.<X>.Active 互补。 */
    {
        UA_NodeId ns_safety = add_obj(s, "CNC.Safety", ns_cnc,
                UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), "Safety");
        add_var(s, "Safety.ServoOk", ns_safety, "ServoOk",
                &UA_TYPES[UA_TYPES_BOOLEAN].typeId, OV_SAFETY_SERVO_OK, -1, false, -1);
        /* 越程保护三态 (2026-12-04): 上位机据此决定何时复位 / 可否退限 / 是否已停。
         * 与 Alarm.List 的 0x6000/0x6100 行互补 — 那里给可读阶段文字, 这里给布尔量。 */
        add_var(s, "Safety.OvertravelLocked", ns_safety, "OvertravelLocked",
                &UA_TYPES[UA_TYPES_BOOLEAN].typeId, OV_SAFETY_OT_LOCKED, -1, false, -1);
        add_var(s, "Safety.OvertravelBraking", ns_safety, "OvertravelBraking",
                &UA_TYPES[UA_TYPES_BOOLEAN].typeId, OV_SAFETY_OT_BRAKING, -1, false, -1);
        add_var(s, "Safety.OvertravelRetreating", ns_safety, "OvertravelRetreating",
                &UA_TYPES[UA_TYPES_BOOLEAN].typeId, OV_SAFETY_OT_RETREATING, -1, false, -1);
    }

    /* ---- Overtravel 对象 (2026-12-04): 退限方法 (心跳语义, 方案 B) ---- */
    {
        UA_NodeId ns_ot = add_obj(s, "CNC.Overtravel", ns_cnc,
                UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), "Overtravel");
        UA_Argument in[3] = {
            arg_in_string("axis",  "axis letter"),
            arg_in_int32("dir",    "motion direction +1/-1 (retreat away from the active switch)"),
            arg_in_double("speed", "axis units/s (clamped to max_speed*5% and 10)"),
        };
        add_method(s, "Overtravel.Retreat", ns_ot, "Retreat",
                   "retreat from an active hard limit; call repeatedly as heartbeat",
                   OM_OVERTRAVEL_RETREAT, in, 3);
        add_method(s, "Overtravel.Stop", ns_ot, "Stop",
                   "stop retreat", OM_OVERTRAVEL_STOP, NULL, 0);
        /* 2026-12-05: 退限拒绝原因码 (方法出参固定 Boolean, 原因走变量节点) */
        add_var(s, "Overtravel.LastRetreatReason", ns_ot, "LastRetreatReason",
                &UA_TYPES[UA_TYPES_INT32].typeId, OV_OT_LAST_REASON, -1, false, -1);
    }

    /* ---- Limit 对象 (2026-12-04): 限位映射静态诊断 (未触发时也能核对配置与输入有效性) ---- */
    {
        UA_NodeId ns_limit = add_obj(s, "CNC.Limit", ns_cnc,
                UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT), "Limit");
        /* valueRank=-2 (Any): 同 Alarm.List — DataSource 数组节点静态 typecheck 需宽松声明 */
        add_var(s, "Limit.Diag", ns_limit, "Diag", &UA_TYPES[UA_TYPES_STRING].typeId,
                OV_LIMIT_DIAG, -1, false, -2);
    }

    /* 2026-12-06: 池占用可见化 — 池满时节点被静默丢弃 (契约 §28.1), 加节点前据此核对余量 */
    printf("[opcua] ctx pools: var %d/%d, method %d/%d\n",
           g_var_ctx_n, (int)(sizeof(g_var_ctx_pool) / sizeof(g_var_ctx_pool[0])),
           g_mtd_ctx_n, (int)(sizeof(g_mtd_ctx_pool) / sizeof(g_mtd_ctx_pool[0])));
}

/* =====================================================================
 *  线程与生命周期
 * ===================================================================== */

/* @Context: Non-RealTime Background Thread (opcua server 主线程)
 * @Safe: open62541 内部 select 循环 + DataSource 回调 (Non-RT 读路径)。 */
static void *opcua_thread_func(void *arg)
{
    (void)arg;

    g_opcua_server = UA_Server_new();
    if (!g_opcua_server) {
        fprintf(stderr, "[opcua] UA_Server_new failed\n");
        atomic_store(&g_opcua_running, 0);
        return NULL;
    }

    UA_ServerConfig *config = UA_Server_getConfig(g_opcua_server);
    /* SecurityPolicy None + 匿名 + 4840 (契约 §8: 默认不加密);
     * bind 全接口 — Windows movecontrol 经 WSL2 localhost 转发可达 */
    UA_StatusCode sc = UA_ServerConfig_setMinimal(config, OPCUA_PORT, NULL);
    if (sc != UA_STATUSCODE_GOOD) {
        fprintf(stderr, "[opcua] setMinimal fail: 0x%08x\n", sc);
        UA_Server_delete(g_opcua_server);
        g_opcua_server = NULL;
        atomic_store(&g_opcua_running, 0);
        return NULL;
    }

    build_address_space(g_opcua_server);

    /* 程序根目录确保存在 (上位 SMB 共享写入目标; 已存在则 no-op) */
    {
        const char *env = getenv("SMC_PROGRAM_DIR");
        const char *dir = (env && env[0]) ? env : CNC_PROGRAM_DIR_DEFAULT;
        mkdir(dir, 0755);
    }

    sc = UA_Server_run_startup(g_opcua_server);
    if (sc != UA_STATUSCODE_GOOD) {
        fprintf(stderr, "[opcua] run_startup fail: 0x%08x (port %d busy?)\n", sc, OPCUA_PORT);
        UA_Server_delete(g_opcua_server);
        g_opcua_server = NULL;
        atomic_store(&g_opcua_running, 0);
        return NULL;
    }

    printf("[opcua] OPC UA server listening on opc.tcp://0.0.0.0:%d (ns=1, no security)\n",
           OPCUA_PORT);

    while (atomic_load_explicit(&g_opcua_running, memory_order_acquire)) {
        /* block=true: 内部 select 等待网络事件, 空闲不耗 CPU;
         * stop 时最多延迟一个 iterate 周期退出 */
        UA_Server_run_iterate(g_opcua_server, true);
    }

    UA_Server_run_shutdown(g_opcua_server);
    UA_Server_delete(g_opcua_server);
    g_opcua_server = NULL;
    printf("[opcua] server stopped\n");
    return NULL;
}

int opcua_server_start(void)
{
    if (atomic_load_explicit(&g_opcua_running, memory_order_acquire))
        return 0;

    atomic_store_explicit(&g_opcua_running, 1, memory_order_release);
    if (pthread_create(&g_opcua_tid, NULL, opcua_thread_func, NULL) != 0) {
        perror("[opcua] pthread_create");
        atomic_store_explicit(&g_opcua_running, 0, memory_order_release);
        return -1;
    }
    pthread_detach(g_opcua_tid);
    return 0;
}

void opcua_server_stop(void)
{
    if (!atomic_load_explicit(&g_opcua_running, memory_order_acquire))
        return;
    atomic_store_explicit(&g_opcua_running, 0, memory_order_release);
    /* detached 线程, 不 join; run_iterate 唤醒后自行退出清理 */
}
