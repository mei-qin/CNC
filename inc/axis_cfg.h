#ifndef AXIS_CFG_H
#define AXIS_CFG_H

#include <stdint.h>
#include <string.h>
#include <stdatomic.h>
typedef int32_t int32;
typedef uint16_t uint16;
/************************ 核心宏定义 ************************/
#define AXIS_NUM         5      // 五轴核心宏！改此值可灵活增减轴数
#define EC_TIMEOUTMON    500     // SOEM超时时间
#define NSEC_PER_SEC     1000000000
#define CYCLE_TIME_NS    1000000  // 1ms实时周期，五轴共用

/************************ CiA402 控制字（台达B3-E标准） ************************/
#define CW_FAULT_RESET   0x0080
#define CW_SHUTDOWN      0x0006
#define CW_SWITCH_ON     0x0007
#define CW_ENABLE_OP     0x000F
#define CW_PP_TRIGGER    0x001F   // bit4上升沿触发
#define CW_CSP_ENABLE    0x004F 

/************************ CiA402 状态字（掩码+标准状态） ************************/
#define SW_MASK          0x006F   // CiA402状态字有效位掩码
#define SW_FAULT_CLEAR   0x0000   // 故障位(bit3)清零
#define SW_SHUTDOWN_RDY  0x0021   // 关机就绪
#define SW_SWITCHED_ON   0x0023   // 伺服上电完成
#define SW_OP_ENABLED    0x0027   // 操作使能就绪
#define SW_TARGET_REACH  0x0400   // 目标位置到达

/************************ PDO 字节偏移（台达B3-E标准，所有轴统一） ************************/
#define PDO_CW_BYTE0     0
#define PDO_CW_BYTE1     1
#define PDO_POS_BYTE0    2
#define PDO_POS_BYTE1    3
#define PDO_POS_BYTE2    4
#define PDO_POS_BYTE3    5
#define PDO_SW_BYTE0     0
#define PDO_SW_BYTE1     1
#define PDO_FOLLOW_BYTE0 6   // 0x60F4 跟随误差（32位，小端）
#define PDO_FOLLOW_BYTE1 7
#define PDO_FOLLOW_BYTE2 8
#define PDO_FOLLOW_BYTE3 9
/* 0x60FD 数字输入字 (32位, 小端): 仅当限位来源用到 di/nl/pl 时才追加映射到 0x1A00 第 4 项,
 * 未映射的从站 Ibytes=10 — 读字节 10-13 会越界到邻站, 读取前必须核对 Ibytes。 */
#define PDO_LIMIT_WORD_BYTE0 10
#define PDO_LIMIT_WORD_BYTE1 11
#define PDO_LIMIT_WORD_BYTE2 12
#define PDO_LIMIT_WORD_BYTE3 13
#define PDO_SERVO_INPUT_BYTES_LIMIT 14
extern _Atomic int g_servo_pdo_has_limit_word;  /* 1 = 本次 bring-up 已把 0x60FD 映射进伺服 TxPDO */

// 补全所有未定义的对象字典标识符
#define OD6060_MODE_OF_OPERATION 0x6060  // 操作模式
#define OD607A_TARGET_POSITION   0x607A  // 目标位置（32位有符号）
#define OD6081_MAX_SPEED         0x6081  // 最大速度（32位无符号）
#define OD6083_ACCELERATION      0x6083  // 加速时间（32位无符号）
#define OD6084_DECELERATION      0x6084  // 减速时间（32位无符号）
#define OD6040_CONTROL_WORD      0x6040  // 控制字（备用）
#define OD6041_STATUS_WORD       0x6041  // 状态字（备用）
#define OD60FF_TARGET_SPEED      0x60FF  // 目标速度（32位有符号）


// 状态字位掩码
#define SW_READY_FUNC_START  0x0001  // bit0：准备功能启动
#define SW_SERVO_READY       0x0002  // bit1：伺服准备完成
#define SW_SERVO_ENABLE      0x0004  // bit2：伺服使能
#define SW_ERROR             0x0008  // bit3：异常信号
#define SW_MAIN_POWER_ON     0x0010  // bit4：入力侧供电
#define SW_EMERGENCY_STOP    0x0020  // bit5：紧急停止
#define SW_READY_FUNC_OFF    0x0040  // bit6：准备功能关闭
#define SW_WARNING           0x0080  // bit7：警告信号
#define SW_REMOTE_CTRL       0x0200  // bit9：远程控制
#define SW_TARGET_REACH      0x0400  // bit10：目标到达

// 核心状态组合宏（便于上层判断）
#define SW_IS_NORMAL         ((SW_ERROR == 0) && (SW_EMERGENCY_STOP == 0)) // 无异常无急停
#define SW_IS_ENABLED        (SW_SERVO_ENABLE == 1)                        // 伺服使能
#define SW_IS_TARGET_REACH   (SW_TARGET_REACH == 1)                        // 目标到达

// ========== CSP模式相关宏 ==========
// CiA402模式值
#define CSP_MODE           0x08    // CSP模式（循环同步位置）
#define PP_MODE            0x01    // PP模式（点位，原有）

// CSP轨迹生成参数
#define CSP_AMPLITUDE      10000   // 轨迹幅值（脉冲）
#define CSP_FREQUENCY      1.0f    // 轨迹频率（Hz）
#define CSP_OFFSET         0       // 轨迹偏移（脉冲）

//#define LOGICAL_AXIS_NUM 5
#define AXIS_ALL -1

#define MAX_SLAVES_PER_AXIS 2
#define MIN_FEED_SPEED  0.5   // 合成速度下限（mm/s），低于此值钳制
#define MIN_FEED_ACC   10.0   // 合成加速度下限（mm/s^2），防止龟速蠕动
#define MIN_FEED_DEC   10.0   // 合成减速度下限（mm/s^2）
#define QUEUE_SIZE 1024 // 命令队列大小

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define DEG_TO_RAD (M_PI / 180.0)

/************************ 命令类型宏 ************************/
#define CMD_TYPE_MOTION  0   // 运动段（G00/G01/G02/G03）
#define CMD_TYPE_MCODE   1   // M代码段（辅助功能）

// ---- P0-b v1: TrajectorySegment_t.motion_type 字段枚举 ----
// parser case 'G' 设置, 用于 UI 轨迹上色 + 段类型识别
#define MOTION_TYPE_RAPID    0   // G00 快速移动
#define MOTION_TYPE_LINEAR   1   // G01 直线插补
#define MOTION_TYPE_ARC_CW   2   // G02 顺时针圆弧
#define MOTION_TYPE_ARC_CCW  3   // G03 逆时针圆弧
#define MOTION_TYPE_NURBS    4   // NURBS/B-Spline 平滑段
#define MOTION_TYPE_OTHER    0xFF // 其他 (固定循环展开段/未知)

// ---- Laser Phase B4: TrajectorySegment_t.seg_flags 字段 bit 定义 ----
// parser case 'M' M72-M75 modal 设置, 用于 UI 区分引线/微连接段
//   M72/M73 包裹的段 → SEG_FLAG_LEAD_IN 置位
//   M74/M75 包裹的段 → SEG_FLAG_MICRO_JOINT 置位
// 两者可叠加 (M72 后又 M74, 段 flags = LEAD_IN|MICRO_JOINT)
// bit2-7 保留 (未来 pierce / over-burn / tab 等)
#define SEG_FLAG_LEAD_IN     0x01   // bit0: 引线段 (CAM 输出, UI 虚线橙)
#define SEG_FLAG_MICRO_JOINT 0x02   // bit1: 微连接段 (CAM 输出, UI 虚线紫)

#define MCODE_WAIT_TIMEOUT_MS  5000  // M代码等待绝对超时（ms），防止队列死锁

/************************ 逐轴伺服使能 (2026-11-27) ************************/
/* RT 线程逐轴跑 CiA402 状态机, 每轴独立走到终态 (就绪 / 故障锁存),
 * 他轴故障不阻塞本轴使能; 汇总为掩码供门控与上位机读取。 */
typedef enum {
    SERVO_IDLE = 0,        /* 未开始握手 (上电初期 / 总线故障解除后) */
    SERVO_ENABLING,        /* CiA402 握手中 (case 0/1/2) */
    SERVO_OP_ENABLED,      /* Operation enabled: 力矩保持, 可受控 */
    SERVO_FAULT_PROBE,     /* 故障已检出: 整轴撤销使能, 等诊断线程读回驱动器故障码 */
    SERVO_FAULT_LATCHED,   /* 自动复位超限 / 使能超时: 等 System.Reset */
    SERVO_BUS_FAULT,       /* EtherCAT wkc 故障锁存: 状态字不可信 */
} ServoState_t;

/* fault_stage: 故障被检出时轴所处的阶段 (诊断线程据此组织文字) */
#define SERVO_FAULT_STAGE_INIT    0   /* 上电握手 (case 0/1/2) */
#define SERVO_FAULT_STAGE_RUN     1   /* 运行期 (case 3) */
#define SERVO_FAULT_STAGE_TIMEOUT 2   /* 握手停留超时 (驱动器未到位, 无故障位) */

#define SERVO_ENABLE_TIMEOUT_MS   4000  /* 单轴握手停留上限 (输出生效后计时), 超时锁存 */
#define SERVO_FAULT_RETRY_MAX        3  /* 自动故障复位次数上限, 超限锁存等 System.Reset */
#define SERVO_FAULT_PROBE_MS        50  /* 故障取证等待上限 (诊断线程读 0x603F) */
#define SERVO_FAULT_RESET_WAIT_MS  500  /* 发出故障复位后等故障位清除的上限, 超时判复位无效 */
#define SERVO_STABLE_MS           2000  /* 轴在 Operation enabled 连续停留满此时长, 清重试计数 */
#define SERVO_WKC_FAULT_MS           3  /* wkc != expectedWKC 连续周期数, 达到即锁存总线故障 */

/************************ 跟随误差监控参数 ************************/
#define FOLLOW_ERR_MAX_PULSE     5000   // 跟随误差硬限（脉冲），超过立即停机
#define FOLLOW_ERR_WARN_PULSE    3000   // 跟随误差警告阈值（脉冲）
#define FOLLOW_ERR_WARN_TIME_MS  200    // 警告阈值持续时长（ms），超过则停机

/************************ 实时线程环形日志缓冲 ************************/
#define RT_LOG_BUF_SIZE  64
#define RT_LOG_MSG_LEN   128

typedef struct {
    char buffer[RT_LOG_BUF_SIZE][RT_LOG_MSG_LEN];
    volatile int head;
    volatile int tail;
} RtLog_t;


/************************ 轴参数结构体（单轴所有参数独立封装） ************************/
// 每个轴的独立配置/状态，五轴通过数组管理
typedef struct {
    // ① 静态配置（初始化赋值，运行中不变）
    int slave_id; 
    int slave_ids[MAX_SLAVES_PER_AXIS];  // 关联的从站ID数组（支持多从站）
    int slave_count;      // 有效的从站数量（<= MAX_SLAVES_PER_AXIS）
    char axis_name[16];    // 轴名（例如 "X","Y","Z","A","B"）
    int32 pp_target_pos;   // PP模式目标位置（脉冲/PUU，32位有符号）
    int32 csp_base_pos;    // CSP模式的基准位置（用于相对轨迹计算）
    float csp_speed;       // CSP模式速度，单位为 脉冲/ms（浮点）
   


    // ② 动态状态（运行时实时更新，每个轴独立）
    int cia_step;          // CiA402状态机步骤（0-6）
    int cia_step_delay;    // 步骤延时计数器
    int pp_trigger_sent;   // PP触发标志（0=未触发，1=已触发）
    int is_op_ready;       // 操作使能就绪（0=否，1=是）
    int is_target_reach;   // 目标到达（0=否，1=是）
    int is_error;          // 故障标志（0=无错，1=故障）
    int state;
    int is_enabled;
    int32_t target_pos;    // 目标位置（脉冲），由上层命令或轨迹生成器设置
    int32_t actual_pos;    // 实际位置（脉冲），从驱动器或编码器反馈

    // v2 home_offset 常量化重构 (2026-07-20):
    //   home_offset[s]:  安装时常量, 首周期锚定一次, 之后严格只读 (CLAUDE.md 红线)
    //                    物理含义: 驱动器编码器零点 ↔ G53 机械原点的固定偏移
    //   homing_shift[s]: 运行时变量, 每次 homing 后改 (Non-RT 写)
    //                    物理含义: 本次回零引入的偏移量 = cur_pulse - home_offset
    //   公式: phys_pulse = logical_pulse + home_offset[s] + homing_shift[s] + (s ? standby_trim : 0)
    //   数学等价 v1 (改 home_offset), 但 home_offset 严格常量化消除 RT/Non-RT race
    int32_t home_offset[MAX_SLAVES_PER_AXIS];  // v2: 安装时常量 (首周期锚定, 之后 RT 只读)
    int32_t homing_shift[MAX_SLAVES_PER_AXIS]; // v2 NEW: homing 后偏移 (初始 0)
    // v2: 首周期锚定完成标志. 0=未锚定 (RT 首周期前), 1=已锚定.
    //   Non-RT (SMC_HomeAxis 等) 入口检查此标志, 防止抢跑读到 home_offset=0 旧值.
    _Atomic int home_offset_anchored;          // v2 NEW: 首周期锚定完成标志 (atomic)
    // 参考点 (2026-12-03): ref_type 0=上电锚定 (现状) 1=绝对式 (档案存编码器零位)。
    //   ref_type/ref_calibrated/ref_offset 初始化期由 Non-RT 写 (SMC_ConfigAxisReference), RT 只读。
    //   referenced: 1 = 该轴 G53 已建立 (软限位生效与程序门控的依据)。上电锚定型由 RT
    //     首周期置 1; 绝对式由 Non-RT 上电校验 (SMC_ReferenceValidateAll) 或 SetReference 收尾置 1。
    //   ref_powerup_pos: RT 首周期发布的实测位置 (由 home_offset_anchored 的 release/acquire 定序)。
    int      ref_type;
    _Atomic int ref_calibrated;
    int32_t  ref_offset[MAX_SLAVES_PER_AXIS];
    _Atomic int referenced;
    double   ref_powerup_pos;
    // 双驱轴上电瞬间 (RT 首周期, 使能前) 的主从逻辑偏差 (脉冲) = 相对标定时的倾斜变化量。
    // 使能后从驱伺服会把倾斜收掉, 所以上电校验只认这个采样值。单驱轴恒 0。
    int64_t  ref_powerup_tilt;
    _Atomic int64_t encoder_sample[MAX_SLAVES_PER_AXIS]; /* diagnostic only, pulse+2^31+1, zero invalid */
    _Atomic int64_t pair_skew; /* one coherent RT sample; INT64_MAX when unavailable */
    int32_t enable_hold[MAX_SLAVES_PER_AXIS];
    int pair_limit_configured;
    int32_t pair_limit;
    _Atomic int32_t standby_trim; /* RT only: retain the accepted secondary displacement.
                            Never subtract this from measured skew or persist it. */
    _Atomic int position_blocked;
    double recovery_origin; /* bounded manual jog, captured before request publication */
    // SMC_SetReference 请求: Non-RT 先写 ref_set_pos, 再 release 写 ref_set_req=1;
    //   RT 认领为 4 → 2=完成 / 3=拒绝。完成后 ref_set_result[s] = 生效零位
    //   (home_offset[s] + homing_shift[s])。
    _Atomic int ref_set_req;
    double   ref_set_pos;
    int32_t  ref_set_result[MAX_SLAVES_PER_AXIS];
    // 软限位 RT 后备检查的边沿状态 (RT 单写者): 上周期是否在界外 / 是否已越过"开始生效"那一周期
    uint8_t  sl_outside;
    uint8_t  sl_armed;
    double current_cmd_pos; // 当前命令位置（以工程单位表示，用于UI/控制）
    double pulse_per_unit; // 脉冲/单位（如 脉冲/mm 或 脉冲/度），用于位置/速度换算

    // ⑤ 仿真存根字段 (仅 g_sim_mode == 1 时使用)
    // sim_actual_pos 已迁移到 sim_drive.c 的 g_sim_axis[].motor[].pos
    // (一阶低通推算, 不再等于 sim_target_pos, 可产生真实跟随误差)
    uint16_t sim_cmd_cw;       // 上周期 RT 线程发送的控制字
    int32_t sim_target_pos;    // 上周期 RT 线程发送的目标位置 (脉冲)

    // ④ 轴动力学参数（由 SMC_ConfigAxisDynamics 配置）
    int axis_type;        // 0: 线性轴 (Linear), 1: 旋转轴 (Rotary)
    double max_speed;     // 单轴最大允许速度 (mm/s 或 deg/s)
    double max_acc;       // 单轴最大允许加速度 (mm/s^2 或 deg/s^2)
    double max_dec;       // 单轴最大允许减速度 (mm/s^2 或 deg/s^2)
    double max_jerk;      // 单轴最大加加速度 (mm/s^3 或 deg/s^3)，默认 5000.0
    double equivalent_radius; // 旋转轴的物理半径，单位: mm (用于弧长换算: mm = deg * (PI/180) * radius)

    // ③  软件限位参数（可选，视驱动器支持情况而定）
    int enable_soft_limit;   // 软件限位使能（0=否，1=是）
    double soft_limit_pos;  // 软件限位位置- 正向限位
    double soft_limit_neg;  // 软件限位位置- 负向限位
    // P0 旋转轴最短路径解缠绕: 1=G90 绝对指令目标角 wrap-to-nearest (默认随
    // axis_type==1 开启, INI rot_wrap_enable=0 可关)。仅 parser 层生效。
    int rot_wrap_enable;

    //
    int enable_sync_alarm;    // 同步报警使能（0=否，1=是）
    int32_t sync_tolerance_pulse; // 同步容差（脉冲），用于判断同步异常
    int32_t sync_max_err_pulse;   // 同步最大误差（脉冲），超过则判定为同步故障
    int sync_err_time_ms;       // 同步误差持续时间（ms），超过则判定为同步故障
    int _current_sync_timer;    // 同步误差计时器（ms），用于跟踪同步异常持续时间

    int32_t _follow_err_timer;  // 跟随误差警告持续时间计时器（ms）
    // 跟随误差事件边沿锁存 (2026-12-05): 持续超差期间 0x0003/0x0004 只推一条,
    // 防 1ms/条 冲刷 1024 事件环把首因报警挤出; 误差回落 (或进入回零豁免窗口) 即清零重新武装。
    uint8_t _follow_err_warn_latched;   // 0x0004 警告事件已推 (持续期不再重复推)
    uint8_t _follow_err_hard_latched;   // 0x0003 硬限事件已推 (持续期不再重复推)

    // ⑥ 逐轴伺服状态 (RT 单写者; 带 _req 的由 Non-RT 写, RT 读后清)
    int      servo_state;                               // ServoState_t
    int      enable_wait_ms;                            // 本次握手已停留 ms (case 0/1/2 累计)
    int      op_stable_ms;                              // case 3 连续停留 ms
    int      retry_count;                               // 本轮已用掉的自动复位次数
    int      fault_seen;                                // 本次使能过程中出过故障 (回 case 3 时发恢复事件)
    int      hold_fixed;                                // 故障后重新使能且插补器刹停: 指令位固定在重锚定值, 不追随插补器
    uint8_t  fault_stage;                               // SERVO_FAULT_STAGE_*
    uint8_t  fault_step;                                // 检出时所处的 cia_step
    int8_t   fault_slave;                               // 检出故障的从站子下标, -1 = 无
    uint16_t fault_sw;                                  // 检出时该从站的状态字
    uint16_t status_word[MAX_SLAVES_PER_AXIS];          // 本周期各从站状态字 (总线故障时为残留值)
    _Atomic uint32_t fault_seq;                         // 每检出一次故障 +1, 诊断线程据此取证
    _Atomic int    fault_probe_done;                    // 诊断线程取证完成置 1, RT 读后清
    _Atomic int    fault_reset_req;                     // System.Reset: 人工复位 (清重试计数)

} AxisCtrl_t;

// 软限位是否生效 (2026-12-03): 已使能 且 该轴 G53 已建立参考。未建立参考的轴 G53 无物理意义,
// 软限位不参与任何检查/钳位 (入队检查、点动/手轮钳位、越程退让、RT 后备检查统一走这里)。
/* @Context: RT and configuration. Reject travel that would cross a signed
 * PDO boundary. No motor turn count can be inferred from a wrapped word. */
static inline int axis_interval_fits(double lo, double hi, int64_t offset)
{
    return lo<hi && lo>=INT32_MIN && hi<=INT32_MAX &&
           lo+offset>=INT32_MIN && hi+offset<=INT32_MAX;
}

static inline int axis_span_fits(const AxisCtrl_t *a, int64_t offset)
{
    return !a->enable_soft_limit ||
           axis_interval_fits(a->soft_limit_neg*a->pulse_per_unit,
                              a->soft_limit_pos*a->pulse_per_unit,offset);
}

static inline int axis_skew_limit(const AxisCtrl_t *a, int tol)
{
    if(tol<=0 && a->ref_type==0) tol=a->sync_tolerance_pulse;
    if(a->pair_limit_configured && a->pair_limit<tol) tol=a->pair_limit;
    if(a->enable_sync_alarm && a->sync_tolerance_pulse<tol) tol=a->sync_tolerance_pulse;
    if(a->enable_sync_alarm && a->sync_max_err_pulse<tol) tol=a->sync_max_err_pulse;
    return tol>0?tol:0;
}

/* @Context: shared planner/RT. The usable interval is the intersection
 * of both sides' travel in the master's coordinate system. */
static inline double axis_lower(const AxisCtrl_t *a)
{
    int32_t t=atomic_load_explicit(&a->standby_trim,memory_order_relaxed);
    return a->soft_limit_neg-(t<0?t/a->pulse_per_unit:0.0);
}
static inline double axis_upper(const AxisCtrl_t *a)
{
    int32_t t=atomic_load_explicit(&a->standby_trim,memory_order_relaxed);
    return a->soft_limit_pos-(t>0?t/a->pulse_per_unit:0.0);
}

/* @Context: shared RT/non-RT reference policy. */
static inline int axis_needs_reference(const AxisCtrl_t *a)
{
    return a->ref_type == 1 && !atomic_load_explicit(&a->referenced, memory_order_acquire);
}

static inline double axis_recovery_speed(const AxisCtrl_t *a)
{
    double cap = a->max_speed * 0.05;
    return cap < 1.0 ? cap : 1.0;
}

static inline int axis_sl_active(const AxisCtrl_t *ax)
{
    return ax->enable_soft_limit &&
           atomic_load_explicit(&ax->referenced, memory_order_relaxed);
}

/************************ 规划器全局参数 ************************/
typedef struct {
    double corner_tolerance;      // G64 拐角容差 (mm)
    double max_centripetal_acc;   // G64 最大向心加速度 (mm/s^2)
} PlannerConfig_t;

extern PlannerConfig_t g_planner_config;

// P0 RTCP 奇异点检测阈值 (定义在 axis_ctrl.c): 直线 R_max 预估 / 圆弧逐微段
// phys/log 比超过则硬报警 (0x0026 + alarm + 中止文件)。<=0 禁用。默认 30.0。
// @Thread-Safety: 初始化期 Non-RT 写入 (SMC_ConfigSingularityRmax), 运行期 parser 只读
extern double g_rtcp_singularity_rmax;


// ================== P0-3: Safe Z Lift 配置 (init 阶段, 非RT) ==================
// 报警时自动 / 操作员手动把 Z 轴抬到固定 G53 绝对高度, 防激光头停工件上方碰撞.
// 抬升动作由 RT 子状态机执行 (不走段消费环, 不走 time_scale), 见 ecat_core.c.
typedef struct {
    int    enabled;           // 主开关 (默认 0; SMC_ConfigSafeLiftZ 成功后置 1)
    int    z_axis_idx;        // 配置时由 z_letter 经 axis_lookup 解析, -1=未配置
    double safe_z_target_mm;  // G53 绝对机床坐标目标 (推荐 +50mm)
    double lift_speed_mm_s;   // 抬升速度 (默认 20.0; pulse 步长 = speed × ppu / 1000)
    int    auto_on_alarm;     // 0/1: 报警路径是否自动触发 (emergency_kill 同周期)
} SafeLiftConfig_t;

extern SafeLiftConfig_t g_safe_lift_cfg;  // 定义在 smc_api.c


// ================== P0-1 Homing (工业级回零) 配置 ==================
// 触发: SMC_HomeAxis/SMC_HomeAll API + G28 G 代码
// 多轴顺序: 串行 Z 优先 (Z → X → Y → B → C 默认, 可配置)
// 回零方法: v1 method 35 (软件法, 把当前位置标为零, 需 JOG 前置定位)
//          v2 method 1-19 (硬件 home switch, 当前硬件未接入)
// 错误恢复: FAULT 状态 + alarm + all-or-nothing 回滚 (HomeAll 串行第 N 轴失败时回滚前 N-1 轴)
typedef struct {
    int    enabled;             // 0/1: 该轴是否参与回零
    int    method;              // 35 (v1.5 = 回 WCS 零点运动) / 1-19 (v2 预留开关回零)
    double search_speed_mm_s;   // v1.5: m35 回零速度 (>0 固定 mm/s; 0 = 轴 max_speed)
    double creep_speed_mm_s;    // method 1-19 蠕动速度 (v2 用)
    int    direction;           // +1 / -1 (method 1-19 寻零方向)
    int    timeout_ms;          // 默认 10000
    int    home_switch_pdo_bit; // method 1-19 DI bit 偏移 (v2 用)
    // 使能、重新使能和回零前检查偏差。普通回零不重新校正机械对齐。
    _Atomic int32_t gantry_align_tol_pulse;
    int gantry_align_timeout_ms;         // 仅保留旧配置接口兼容性
} HomingAxisCfg_t;

typedef struct {
    int             enabled;        // SMC_ConfigHomingAll 成功后置 1
    int             order[AXIS_NUM]; // 回零轴顺序 (axis_idx 数组, 默认 {Z,X,Y,B,C})
    int             order_count;    // 实际有效轴数
    HomingAxisCfg_t axis[AXIS_NUM];
    // B4 (2026-07-23): 开机自动回零开关
    // 0=默认, 上电后操作员手动调 SMC_HomeAll 或写 G28
    // 1=SMC_InitAndStart 末尾伺服就绪后自动调 axis_homing_multi
    //   失败 (任一轴 FAULT) 进 alarm, 操作员手动介入 (不自动重试, 防掩盖硬件问题)
    int             auto_on_init;
} HomingGlobalConfig_t;

extern HomingGlobalConfig_t g_homing_cfg;  // 定义在 smc_api.c

// Homing 部分成功 all-or-nothing 回滚快照 (axis_homing_multi 内部用)
// v2 (2026-07-20): home_offset 常量化后, 快照只需 homing_shift + current_cmd_pos.
//   home_offset 是安装时常量, homing 不会修改, 无需 snapshot.
typedef struct {
    int     axis_idx;
    int     slave_count_snapshot;
    int32_t homing_shift_snapshot[MAX_SLAVES_PER_AXIS];  // v2: 改名 (原 home_offset_snapshot)
    double  current_cmd_pos_snapshot;
} HomingRollbackEntry_t;


typedef enum{
    HOLD_NORMAL=0,
    HOLD_BRAKING,
    HOLD_PAUSED,
    HOLD_RESUMING //

}FeedHoldState_t;

typedef struct{
    _Atomic int is_moving;

    double start_pos[AXIS_NUM];
    double target_pos[AXIS_NUM];
    double dir_vec[AXIS_NUM];

    double current_pos[AXIS_NUM];
    double v_max,v_start,v_end;

    double virtual_time_ms;
    double time_scale;
    FeedHoldState_t hold_state;
    int pause_request;
    _Atomic int alarm_reset_request;
    /* 2026-11-25 程序 Stop 清队列请求。
     * 写者: parser_thread 在退出路径置 1 (release) — parser 是运动段唯一生产者, 它退出后
     *   队列只减不增, 不存在 "清完又推" 的撕裂窗口。
     * 读者/清零: RT 在安全点 (全轴 op_ready + 静止或 HOLD_PAUSED) 丢弃全部残余段后清 0。
     * 与 alarm_reset_request 正交: 不清报警、不解除激光急停锁存; 报警复位是本操作的超集。 */
    _Atomic int stop_flush_request;

    double total_distance;

    // ---- 7段式 S 曲线绝对解析参数（由 planner 预计算，RT 线程只读）----
    // T[n] = 第 n 阶段结束时的累计虚拟时间（ms），T7 = 总时长
    double T1, T2, T3, T4, T5, T6, T7;
    // v[n] = 第 n 阶段入口处的瞬时速度（mm/ms）
    double v0, v1, v2, v3, v4, v5, v6;
    // s[n] = 第 n 阶段入口处的累计位移（mm）
    double s0, s1, s2, s3, s4, s5, s6;
    // 各阶段控制量：j=jerk(mm/ms^3), a=加速度(mm/ms^2)
    double j1, a2, j3, j5, a6, j7;

    double v_target;
    double acc;
    double dec;

    double v_current;  // 当前周期的真实物理瞬时速度 (mm/ms),由 S 曲线 7 段解析求得
    int current_phase; // S 曲线当前 phase (1..7),跨周期缓存,以减少 if-else 链分支预测失败
    double phase_T_curr; // 当前 phase 下边界 T_{phase-1} (phase=1 时为 0),用于 dt = t - _T_curr
    double phase_T_next; // 当前 phase 上边界 T_phase (phase=7 时为 T7),用于前向 phase 推进判定

    int is_waiting_mcode;       // M代码等待屏障标志
    int32_t mcode_wait_timer;   // M代码非阻塞延时计数器（ms）
    int current_mcode;          // 当前等待中的M代码编号

    // ---- P1': 辅助状态机 RT 镜像 (RT 单写者, 消费 M 代码段时从 seg 同步) ----
    // parser 端 g_state 的对应 modal 字段先快照到 TrajectorySegment_t,
    // RT 消费时拷到这里, 供 sim CSV trace / 未来 HMI RPC 读出。
    int    spindle_mode_rt;     // 0=off(M5), 1=CW(M3), 2=CCW(M4)
    double spindle_rpm_rt;      // S 代码最近值 (rpm)
    int    coolant_state_rt;    // bit flags: bit0=flood(M8), bit1=mist(M7); 0/1/2/3 见 g_state 注释
    int    current_tool_id_rt;  // T 代码当前刀号 (M6 切换后)

    // ---- P0-Laser: RT 镜像 (RT 单写者, 消费 seg 时同步) ----
    // 与 spindle_*_rt / coolant_state_rt 同语义, 供 sim CSV trace / 未来 HMI 读出.
    // 写入点: ecat_thread_rt 段消费环 seg 拷出后, 由 laser_rt_apply_aux() 推进.
    // Phase B2: G04 dwell 等 M 段携带参数 (M64 段 p_value=dwell_ms)
    double mcode_p_value_ms;   // 段消费时从 seg.p_value 同步, switch case 64 读

    int    laser_enable_rt;
    int    laser_shutter_rt;
    double laser_power_w_rt;
    double laser_freq_hz_rt;
    int    gas_select_rt;

    // ---- P1-4 (2026-09-03): M76 渐进穿孔子状态 (M 段等待屏障域, RT 单写者) ----
    // -1=未激活; 0..N-1=当前台阶 (M76 段加载置 0, 等待块逐级推进, 整体完成回 -1)。
    // 读点全部由 current_mcode==76 门控, 初值 0 无害 (仅防御语义)。
    int    pierce_stage_idx;

    // ---- P0-c: 实时光标 (RT 消费段时记录, snapshot 镜像, UI 高亮当前段) ----
    // current_seg_id_rt: 段加载时从 seg.seg_id 拷贝 (ecat_thread_rt 段消费环).
    //                    UI 据此在 G 代码编辑器高亮当前行 + 在轨迹上标记当前段。
    //                    静止时 (is_moving=0) 保留上一段 id, UI 可显示"刚执行完"。
    uint64_t current_seg_id_rt;

    // ---- P0-Laser-Q: 段级工艺标记镜像 (与 current_seg_id_rt 同步) ----
    // M 段 + 运动段消费时都从 seg.seg_flags 拷贝, HMI 据此判断:
    //   "当前段是不是引线/微连接" + "穿孔 dwell 期间是不是 lead_in 上下文"
    // 段级快照原则 (B1 教训): 走段消费环同步, 不走全局读 g_state.laser_seg_flags.
    uint8_t  current_seg_flags_rt;

    // ---- P0-3: Safe Z Lift RT 子状态机 (RT 单写者字段) ----
    // 4 状态: 0=IDLE, 1=PENDING (等安全点), 2=RUNNING (抬升中), 3=DONE
    // 触发: API 手动 (safe_lift_pending_req) 或 报警路径自动 (auto_on_alarm=1)
    // 消费: RT 在 cycle 头检测 pending_req → PENDING; PENDING 在安全点 → RUNNING;
    //       RUNNING 每 cycle 给 current_cmd_pos[z] 加固定 pulse 步长 → DONE;
    //       DONE 在 alarm_reset 路径或 manual cancel 时清 → IDLE.
    // @Thread-Safety: pending_req/cancel_req 由非RT API atomic_store 写,
    //   RT acquire 读后清. 其余字段 RT 单写者.
    _Atomic int safe_lift_pending_req;  // SMC_SafeLiftZ 触发, RT IDLE→PENDING 消费
    _Atomic int safe_lift_cancel_req;   // SMC_CancelSafeLiftZ 触发, RT 消费 (仅 PENDING/DONE 有效)
    int     safe_lift_state;            // 0/1/2/3; 4=blocked (reset required)
    int     safe_lift_source;           // SOURCE_DRIVE / SOURCE_MANUAL (EventLogger 区分)
    double  safe_lift_start_z;          // PENDING→RUNNING 时锚定, 进度查询用
    double  safe_lift_pulse_step;       // PENDING→RUNNING 时预计算 = lift_speed × ppu / 1000
    int     safe_lift_pending_fresh;    // 本 cycle 刚进入 PENDING=1, 供 implant B 跳过当周提升,
                                        // 保证 PENDING(1) 在 1ms CSV 中至少记录一次 (0->1->2->3 可见)

    // ---- P0-1 Homing: RT 协同字段 (RT 单写者, API/parser_thread Non-RT 写 atomic req) ----
    // 5 状态: 0=IDLE, 1=PENDING (等安全点), 2=RUNNING (axis_homing 阻塞中),
    //         3=DONE, 4=FAULT
    // RT 仅做状态字段维护 + 冻结 queue; 实际 SDO 写 + 轮询 status bit12 在 Non-RT
    // (parser_thread G28 路径 或 SMC_HomeAxis/HomeAll 异步路径)
    _Atomic int homing_pending_req;    // SMC_HomeAxis/HomeAll/G28 触发
    _Atomic int homing_cancel_req;     // SMC_CancelHoming
    int     homing_state;              // 0/1/2/3/4
    int     homing_axis_idx;           // 当前回零轴 (-1=HomeAll 顺序模式)
    int     homing_source;             // SOURCE_DRIVE/MANUAL/PARSER (EventLogger 区分)
    int     homing_method_in_use;      // 触发时拷贝 (RT 读出上报 UI)
    int     homing_pending_fresh;      // P0-1 fix: 本 cycle 刚进 PENDING=1, 供 RT 延迟一周期再
                                       // 提升到 RUNNING, 保证 PENDING(1) 在 1ms CSV 至少记录一次
                                       // (与 safe_lift_pending_fresh 同构; 否则 0->1->2 同周不可见)
    // ---- v1.5 (2026-08-28) m35 回零运动块状态 (RT 单写者, target Non-RT 触发时写) ----
    // m35 语义: 回当前激活 WCS 逻辑零点的物理运动 (G54 偏置默认 0 时 = 上电锚定
    // 机械零点)。RT 推进 current_cmd_pos (仿 JOG 斜坡防速度阶跃)。
    double  homing_target_pos;         // 回零目标 (机械坐标 mm; = WCS 零点的 G53 投影)
    double  homing_cur_step_mm;        // 斜坡当前步长 (mm/cycle), promote 时清 0

    // ---- P0-1 JOG: RT 协同字段 (与 SafeLift/Homing 同模式) ----
    // JOG: 持续运动直到 SMC_JogStop 或撞软限位. method 35 前置依赖 (手动定位参考位)
    // RT 每 cycle: current_cmd_pos[axis] += jog_step_mm; 软限位撞停自停 + event 0x000B
    // 不切 op-mode (复用 CSP), 与 SafeLift 完全同构
    _Atomic int jog_active_req;        // SMC_JogStart 设 1, SMC_JogStop 设 0
    int     jog_axis_idx;              // JOG 中的轴 (-1=未激活)
    int     jog_direction;             // +1 / -1
    double  jog_speed_mm_s;            // 速度 (mm/s)
    double  jog_step_mm;               // 预计算每 cycle 步长 = speed × direction / 1000
    double  jog_cur_step_mm;           // 斜坡当前步长 (JogStart 清 0, RT 每 cycle 按 max_acc 爬向 jog_step_mm)

    // ---- MPG 手轮: RT 协同字段 (追目标规划器, 与 JOG/SafeLift/Homing 同模式) ----
    // 设计: 借鉴 LinuxCNC simple_tp — 设备层只给累计计数, RT 取 Δcounts 累加到
    //   mpg_target, 规划器追目标. 无 sqrt: 周期速度用整数 n (单位 dv=a_eff*1ms),
    //   离散三档制动律 (减速/保持/加速, 见 ecat_core.c rt_mpg_step), 精确落点无反向.
    // 闸门触发 → 受控减速停: target := 制动点 n(n-1)/2*dstep (剩余行程丢弃).
    // 吞计数: mpg_old_counts 每周期无条件更新 (LinuxCNC control.c:1062-1066 同源).
    // @Thread-Safety: mpg_accel_frac 由非 RT (SMC_MpgConfigure) 写, RT 读 —
    //   double 对齐天然原子; 其余字段 RT 单写者, 非 RT 读仅作互斥提示 (best-effort).
    int      mpg_active;               // RT: 规划器活动 (有速度或未达目标) 1/0
    int      mpg_axis_idx;             // RT: 规划器当前驱动轴 (-1=空闲)
    int      mpg_vel_n;                // RT: 周期速度, 单位 dv (带符号整数)
    double   mpg_target;               // RT: 规划目标 (机械绝对 mm)
    int32_t  mpg_old_counts[AXIS_NUM]; // RT: 各轴计数基线 (吞计数规则)
    int8_t   mpg_axis_sel;             // RT: 已处理的轴选字母 (0=无)
    uint8_t  mpg_enabled_prev;         // RT: 上周期设备使能 (上升沿检测)
    uint8_t  mpg_gate_latched;         // RT: 减速停事件 0x0048 去抖
    uint8_t  mpg_clamp_latched;        // RT: 软限位钳位事件 0x0049 去抖
    uint8_t  mpg_dev_state;            // RT: 最近读到的设备状态 (0/1/2, snapshot 用)
    uint32_t mpg_epoch_seen;           // RT: 已处理的设备 epoch
    double   mpg_accel_frac;           // 加速度比例 (a_eff = max_acc × frac, [0.05,1.0], 默认 0.5)

    // ---- P2-A: 实时倍率 + 模式标志 (RT 单写者字段) ----
    // 设计原因: CNC 操作面板必备 Feed/Rapid/Spindle 倍率旋钮 + 单段/空运行开关.
    //          完全复用现有 time_scale 机制 (feedhold envelope 测试充分).
    //          RT 在 ms_budget 计算时把 time_scale × override_ratio 得到 eff_scale.
    // @Thread-Safety: 由非 RT 线程 (SMC_SetOverride) 写, RT 每 cycle 读.
    //   int/double 对齐天然原子, 单字段读写不会撕裂 (与 g_parser_ctrl.* 同模式).
    //   非一致快照容忍 (操作员旋钮转一刻度 → 1-2 个 cycle 内全部生效).
    //
    // v1 范围: feed/rapid 都是 [0.0, 1.0] (超 100% 留待 v2 验证 envelope 后开放).
    //          spindle [0.0, 1.2] (50-120% 工业惯例, v1 允许 0% 完全停转).
    double   feed_override_ratio;      // 默认 1.0, G01/G02/G03 段用
    double   rapid_override_ratio;     // 默认 1.0, G00 段用 (dry_run 时所有段用此)
    double   spindle_override_ratio;   // 默认 1.0, M3/M4 输出时乘 (连续生效, 见 ecat_core.c)
    uint16_t mode_flags;               // SMC_MODE_* 位图 (见 smc_protocol.h)
    int      _mode_pad16;              // 4B 对齐填充 (uint16 + 隐式 2B pad → 显式补 4B)
    int      current_motion_type_rt;   // 段消费时从 seg.motion_type 拷贝 (0=G00/1=G01/2=G02/3=G03)
    int      current_seg_is_exact_stop_rt;  // P2-A-4: 段消费时从 seg.is_exact_stop 拷贝 (精准停段=1)

    // ---- P2-A-2: Override + Dry-Run 后的"有效输出"镜像 (RT 单写者) ----
    // 设计原因: spindle/coolant/laser 的 raw 状态由 M 段消费时同步 (spindle_mode_rt 等),
    //          但实际下发给 PDO/sim/snapshot 的应是 override 后的 effective 值.
    //          干运行 (dry_run) 时强制 0 (industry std prove-out: 不出力).
    // RT 每 cycle (seg-load while 之后) 一次性计算, 所有消费者 (sim_engine_push /
    //   SnapshotHub_Publish / 未来 PDO 写) 都读 eff_*, 不读 raw *_rt.
    int     eff_spindle_mode_rt;    // dry_run 时强制 0; 否则 = spindle_mode_rt
    double  eff_spindle_rpm_rt;     // dry_run 时 0; 否则 = spindle_rpm_rt * spindle_override_ratio
    int     eff_coolant_state_rt;   // dry_run 时 0; 否则 = coolant_state_rt
    int     eff_laser_enable_rt;    // dry_run 时 0; 否则 = laser_enable_rt (laser_rt_apply_aux 处理 shutter/power)

}Interpolator_t;

/*
 * Interpolator_t 字段说明（绝对解析式 S 曲线版）
 * RT 线程通过 virtual_time_ms 与 T1~T7 比较确定当前阶段，
 * 使用预计算的 v[n]/s[n]/控制量 进行无状态绝对解析求 s。
 * T1=加加速结束, T2=匀加速结束, T3=减加速结束, T4=匀速结束,
 * T5=加减速结束, T6=匀减速结束, T7=减减速结束=总时长。
 */

// ================================================================
// 坐标系枚举 — 必须在 TrajectorySegment_t 之前定义
// (TrajectorySegment_t.active_wcs / CoordManager_t.current_coord 都用此类型)
// ================================================================
typedef enum{

    COORD_G53=0,
    COORD_G54=1,
    COORD_G55=2,
    COORD_G56=3,
    COORD_G57=4,
    COORD_G58=5,
    COORD_G59=6,

}CoordSystem_t;

typedef struct{
    double target_pos[AXIS_NUM];
    _Atomic int is_ready;
    int32_t speed;

    int cmd_type;       // CMD_TYPE_MOTION 或 CMD_TYPE_MCODE
    // ---- P0-b v1: 段元数据 (UI 预览/光标用, 不参与 RT 插补决策) ----
    // seg_id:    axis_ctrl.c 入队时 atomic fetch_add g_seg_id_counter, 全局唯一单调递增.
    //            UI 用此 ID 做丢帧检测 (相邻段 +1) + 实时光标定位 (P0-c 用).
    // line_no:   parser 入口设 = g_current_program->lines[g_pc].line_no (1-based 源行号).
    //            UI G 代码编辑器据此高亮当前执行行.
    // motion_type: parser case 'G' 设 (0=G00/1=G01/2=G02/3=G03/4=NURBS/0xFF=OTHER).
    //              UI 用此字段给轨迹上色 (G00 灰/G01 蓝/G02-G03 绿/NURBS 紫).
    // seg_flags: Laser B4 段级工艺标记 (SEG_FLAG_LEAD_IN/MICRO_JOINT), parser M72-M75 modal.
    //            UI 据此区分引线/微连接段 (虚线渲染), 不影响 RT 插补/激光功率.
    //            注: 加此 1B 字段复用 motion_type 后的 padding, 结构体总大小不变.
    uint64_t seg_id;
    int32_t  line_no;
    uint8_t  motion_type;
    uint8_t  seg_flags;
    /* ---- 论文1 S10 block 级计时插桩 (2026-09-20) ----
     * block_uid:      所属 G-code block 实例号 (parser bt_block_open 分配, 1-based;
     *                 0 = 未插桩路径, RT 不做 block 记账)。
     * block_seg_index:本微段在 block 内的 0-based 序号。
     * block_seg_count:parser 声明为本 block 生成的微段总数 (第一个微段就得带上,
     *                 因为段按值入队、无法事后回填)。
     * block_budget_cmd_ms / _sum_ms: 指令 block 时长 / 实际下发微段时长之和 (ms)。
     * 仅诊断元数据, 不参与插补决策。 */
    uint32_t block_uid;
    uint32_t block_seg_index;
    uint32_t block_seg_count;
    double   block_budget_cmd_ms;
    double   block_budget_sum_ms;
    int is_fillet;      // 几何锁定标识(0/1)：1=圆弧子段、G93微段、B-样条透传段。标记为1时，禁止 Planner 对其进行 G64 拐角二次抹圆篡改。
    int is_g93_strict;  // 1=G93 强一致性段: 纯匀速,planner 不得 S 曲线限幅
    int is_rtcp_active; // 1=RTCP 路径产生段(经 Kinematics_Inverse 物理逆解);
                        // 仅元数据: 供 Trace 日志分类与未来度量扩展,
                        // 不参与插补决策 (target_pos 已是物理关节坐标)
    // P2-A-4: G09/G61 精准停标记
    // 0=连续切削 (G64 默认, 拐角允许 G64 容差内过弯不减速到 0)
    // 1=精准停 (G09 单次 / G61 模态): planner 反向扫描强制 v_end=0, 正向扫描强制下段 v_start=0,
    //   fillet_preprocess 跳过圆角化. 工业用途: 拐角清根/防过切/精密定位.
    // 盖章时机: api_push_trajectory_impl 入队时 = g_state.modal_exact_stop || exact_stop_this_block
    int is_exact_stop;
    // 工件坐标系索引 (G53..G59)，由 Parser 在 push 时从 g_state.modal_wcs 盖章。
    // RT 线程在消费本段时据此更新 g_coord_mgr.current_coord，避免 parser/RT 时序错位
    // 导致 UI 显示与宏系统变量 #5001+ 跳变到"未来坐标系"。
    // 见 CLAUDE.md 红线 #2: 段内 target_pos 已是机械绝对坐标，本字段仅用于 UI/宏显示侧。
    CoordSystem_t active_wcs;
    // WCS 偏置向量快照 (H-1 修复): 段入队时刻 work_offsets[wcs-1] 的值拷贝。
    // RT 线程消费段时拷到 g_coord_mgr.active_offset, 用于 current_logical_pos 推导。
    // 目的: 杜绝 parser 解析中途 `#5221=..` / G10 L2 改 work_offsets 时,
    // RT 用新偏置推旧位置的瞬间撕裂。G53 段此向量全 0。
    // P1 (2026-09-07) G68.2: 语义升级为"总平移"= w + G52 + tilt_origin (active_offset 同)。
    double wcs_offset_snap[AXIS_NUM];
    // P1 G68.2 (v4 布局): 倾斜面旋转快照 (行主序 3x3, 列=[u v n])。
    // RT 反推 logical: p = Rᵀ·(g53 − active_offset); tilt=0 时盖单位阵, 反推退化减法。
    int is_tilt_active;
    double wcs_rot_snap[9];
    int m_code;         // M代码编号（如 3=M03, 5=M05）
    double s_value;     // S值（如主轴转速）
    double p_value;     // P参数（激光功率、宏程序参数等）
    double q_value;     // Q参数
    double r_value;     // R参数
    // ---- P1': 辅助状态机快照 (parser 入队时从 g_state 拷贝) ----
    // RT 消费 M 代码段时同步到 g_interpolator 的 _rt 镜像字段。
    int    aux_spindle_mode;    // 0=off, 1=CW, 2=CCW
    double aux_spindle_rpm;     // rpm
    int    aux_coolant;         // bit flags: bit0=flood, bit1=mist (与 g_state.coolant_state 同语义)
    int    aux_tool_id;         // 当前刀号

    // ---- P0-Laser: 激光辅助状态机快照 (parser → seg → RT 同步链路) ----
    // parser 入队时从 g_state 拷贝; RT 消费 seg 时同步到 laser_*_rt + g_laser_rt.
    // 每段都拷 (含运动段), 保证激光开/关与运动段 1ms 边界严格对齐.
    int    aux_laser_enable;       // 0=off, 1=on (与 M3/M5 联动)
    int    aux_laser_shutter;      // 0=off, 1=on (M62/M63 同步)
    double aux_laser_power_w;      // M67 E<n> 设置 (W)
    double aux_laser_freq_hz;      // M68 E<n> 设置 (Hz)
    int    aux_gas_select;         // 0=off, 1=N2, 2=O2, 3=Air (M10/M11/M12)
    double aux_laser_gas_pressure; // M13 P<bar> 辅助气压 (P0-2, 不受 can_emit 门)
    // ---- Phase B1: 段级耦合配置快照 (修复架构 BUG) ----
    // 历史设计错误: 把 coupling_mode 作为全局运行时状态, RT 每 cycle 读 g_laser_cfg.
    //   后果: parser 在 RT 第一次读之前就把 mode 改回 (M70 P1 → M70 P0 顺序覆盖),
    //         RT 全程看到 mode=0.
    // 正确设计: 段级快照, parser 入队时把当时的 mode 冻结到 seg, RT 消费段时同步.
    //   保证段执行期间用入队时的 mode, 不受后续 M70 写入影响.
    int    aux_laser_coupling_mode;   // 入队时 g_laser_cfg.coupling_mode 快照
    double aux_laser_v_thresh;        // 入队时 g_laser_cfg.v_thresh_mm_s 快照
    double aux_laser_mj_ratio;        // P1-5: 入队时 g_laser_cfg.mj_ratio 快照 (微连接系数)

    double total_distance;
    double dir_vec[AXIS_NUM];
    //double dir_x,dir_y,dir_z; // 运动方向单位向量
    
    double v_max;
    double v_start;
    double v_end;

    // ---- 7段式 S 曲线绝对解析参数（由 planner 预计算）----
    double T1, T2, T3, T4, T5, T6, T7;
    double v0, v1, v2, v3, v4, v5, v6;
    double s0, s1, s2, s3, s4, s5, s6;
    double j1, a2, j3, j5, a6, j7;
    double T_total;  // = T7，总时长（ms）

    double v_target;
    double acc;
    double dec;
    double jerk;
}TrajectorySegment_t;


/* ================================================================
 * CommandQueue_t — Hybrid Concurrency 环形队列 (Cache-Line Isolated)
 *
 * 并发模型 (混合并发):
 *   ✦ RT 线程 (ecat_thread_rt): 绝对 Lock-Free 消费者
 *     - 仅 acquire 读 is_ready, release 写 read_tail
 *     - 永不接触 queue_spinlock,保证 1ms 硬实时不受任何锁影响
 *     - 优先级反转免疫: 高优先级 RT 不会被低优先级后台线程卡住
 *
 *   ✦ 后台线程 (Parser / BSpline / Planner / Watchdog): queue_spinlock 互斥
 *     - 所有修改 buffer 内容 + 推进 write_head 的操作必须持锁
 *     - 包括 fillet 的内存平移 (dst=src+K 批量 memcpy 风格拷贝)
 *     - 生产者 push: spin-wait 获取锁,临界区极短 (µs 级)
 *     - Planner: try-lock 避让,失败立即返回 (不阻塞生产者)
 *     - Watchdog: spin-wait 获取锁,保证 force_flush 必然成功
 *
 * 设计契约 (不可打破的不变量):
 *   1. queue_spinlock 持有期间: write_head 不会变化 (其他后台写者全部阻塞)
 *   2. RT 线程消费侧: is_ready=1 (release) → is_ready==1 (acquire)
 *      建立 happens-before,RT 线程通过此屏障看到所有 buffer 修改
 *   3. read_tail 单写者: 仅 RT 线程写入,其他线程只读
 *
 * Happens-before 链 (生产者数据 → RT 可见):
 *   producer write buffer[N] (relaxed)
 *     → producer release queue_spinlock
 *     → planner acquire queue_spinlock
 *     → planner write is_ready=1 (release)
 *     → RT acquire is_ready
 *     → RT read buffer[N]
 *   由 C11 传递性,所有 relaxed 写都被正确发布。
 *
 * Cache-Line 隔离 (_Alignas(64)):
 *   消除 write_head / read_tail / queue_spinlock 之间的 False-Sharing。
 * ================================================================
 */
typedef struct {
    TrajectorySegment_t buffer[QUEUE_SIZE];

    /* 生产者 (Parser / BSpline) 独占写入 —— 自身 cache line */
    _Alignas(64) _Atomic int write_head;

    /* 消费者 (RT 线程) 独占写入 —— 自身 cache line */
    _Alignas(64) _Atomic int read_tail;

    /* 后台线程互斥锁 (producer/planner/watchdog 共用) —— 自身 cache line */
    _Alignas(64) atomic_flag queue_spinlock;
} CommandQueue_t;

/* ================================================================
 * 手轮模拟 HWSIM (2026-12-08) — 沿程序路径的手轮连续跟随 + 原路倒退
 *
 * 语义: SMC_MODE_HW_VERIFY 置位期间, 插补器不再按时间消费队列, 而是由手轮追目标律
 *   给出"沿路径的带符号时间比例": 前进 = virtual_time_ms 增大; 倒退 = 同一段的
 *   virtual_time_ms 从 T7 减回 0。位置始终由 S 曲线绝对解析求得 (不引入增量积分),
 *   倒退因此是原路的精确回放。已执行段记入静态历史环, 倒退/重做都从历史环取段
 *   (与 LinuxCNC 2.9 tp->reverse_run + tcqBackStep 同思路)。
 *
 * @Thread-Safety: hist[] 与 rt_* 字段 RT 单写者, 非实时只做 best-effort 读
 *   (SMC_HwVerifyStatus); max_speed_mm_s / auto_dir / auto_speed_mm_s 非实时写、RT 读
 *   (对齐单字读, 撕裂只影响一拍取值); auto_seq 原子, 每次 SMC_HwVerifyRun 调用 +1,
 *   RT 读到新值即续租 (界面断线后自动前进自停)。
 * ================================================================ */
#define HWSIM_HIST_N            8192    /* 历史环容量 (微段数) */
#define HWSIM_DEF_MAX_SPEED     25.0    /* 默认最高速度 mm/s (SMC_HwVerifyConfig 可改) */
#define HWSIM_AUTO_LEASE_MS     500     /* 自动前进/后退租约 (ms) */

/* rt_state 取值 */
#define HWSIM_STATE_OFF      0          /* 未激活 */
#define HWSIM_STATE_WAITING  1          /* 会话中, 静止待手轮 */
#define HWSIM_STATE_FORWARD  2          /* 前进中 */
#define HWSIM_STATE_REVERSE  3          /* 倒退中 */
#define HWSIM_STATE_ENDING   4          /* 会话已结束, 等 RT 收尾 */

/* rt_flags 位 */
#define HWSIM_FLAG_AT_END     0x01     /* 已到已下发路径末端, 前进需求被钳在当前位置 */
#define HWSIM_FLAG_TRUNCATED  0x02     /* 历史环溢出, 更早的段不可倒退 */
#define HWSIM_FLAG_CAPPED     0x04     /* 手轮需求超过规划速度, 正按规划剖面走 */

/* 事件码 (SOURCE_MANUAL) */
#define HWSIM_EV_START        0x0070   /* 会话开始 */
#define HWSIM_EV_END          0x0071   /* 会话结束 */
#define HWSIM_EV_FLOOR        0x0072   /* 已到可倒退范围的地面 */
#define HWSIM_EV_TRUNCATED    0x0073   /* 历史环溢出 */
#define HWSIM_EV_STUCK        0x0074   /* 收尾受阻: 等 RT 清模式位超时 */

/* 历史环条目: 一个已执行运动段的完整 S 曲线剖面 (段首次出队时拷入) */
typedef struct {
    double start_pos[AXIS_NUM];     /* 段起点 (G53), 首次出队时的 current_pos */
    double target_pos[AXIS_NUM];    /* 段终点 (G53) */
    double dir_vec[AXIS_NUM];
    double total_distance;          /* mm */
    double path_off;                /* 段起点沿路径的累计长度 (会话起点 = 0) */
    double T[7];                    /* T1..T7 (ms) */
    double v[7];                    /* v0..v6 (mm/ms) */
    double s[7];                    /* s0..s6 (mm) */
    double j1, a2, j3, j5, a6, j7;
    double v_end;
    double acc;                     /* 规划加速度 (mm/s^2), 手轮律用 */
    double T_total;
    uint64_t seg_id;
    int32_t  line_no;
    CoordSystem_t active_wcs;
    uint8_t  motion_type;
    uint8_t  is_exact_stop;
    uint8_t  is_tilt_active;
    double wcs_offset_snap[AXIS_NUM];
    double wcs_rot_snap[9];
} HwSimHist_t;

typedef struct {
    /* ---- 非实时写, RT 读 ---- */
    double max_speed_mm_s;          /* 模拟最高速度 */
    int    auto_dir;                /* 自动前进/后退: 0 停 / 1 前进 / 2 后退 */
    double auto_speed_mm_s;
    _Atomic uint32_t auto_seq;      /* 续租序号 */

    /* ---- RT 单写者 ---- */
    HwSimHist_t hist[HWSIM_HIST_N];
    int64_t  rec;                   /* 已记录段数 (单调增) */
    int64_t  cur;                   /* 当前装入插补器的段下标, -1 = 无 */
    int      n;                     /* 手轮律速度档数 (带符号) */
    double   dv;                    /* 每周期速度增量 mm/s */
    double   dstep;                 /* n=1 每周期位移 mm */
    int      n_lim;                 /* 最高速度对应的档数上限 */
    double   v_prof;                /* 当前虚拟时刻的规划速度 (mm/ms, >= 0) */
    double   path_pos;              /* 当前位置沿路径的长度 (mm, 会话起点 = 0) */
    double   target;                /* 路径长度目标 (mm) */
    double   scale_mm;              /* 最近读到的手轮每格位移 */
    int32_t  wheel_old;             /* wheel_counts 基线 */
    uint32_t epoch_seen;
    uint32_t auto_seq_seen;
    int      auto_lease_ms;
    int64_t  detents_total;         /* 累计格数 (带符号) */
    int      rt_state;              /* HWSIM_STATE_* */
    uint32_t rt_flags;              /* HWSIM_FLAG_* */
    int8_t   move_dir;              /* 本周期运动方向 +1 / -1 / 0 */
    uint8_t  wheel_seen;            /* 基线已建立 */
    uint8_t  enabled_prev;
    uint8_t  gate_latched;
    uint8_t  floor_evt;             /* 到地面事件去抖 */
    uint8_t  cross_dir;             /* 当前段最近一次走完端点的方向: 0 未走过 / 1 正向到终点 / 2 倒退到起点
                                       (零时长段 vt==0==T7, 不能只看虚拟时间) */
    uint8_t  floor_dem;             /* 目标曾被地面钳住, 机器回到地面后补报一次事件 */
    uint8_t  vel_mode;              /* 手轮速度模式 (档案 [mpg]): 0 位置 (格数=行程) 1 限积压 */
} HwSimRt_t;

extern HwSimRt_t g_hwsim;           /* 定义在 smc_api.c (与 g_safe_lift_cfg 同模式) */

typedef struct{

    CoordSystem_t current_coord;   // 当前坐标系 (RT 线程为唯一写者: 消费段时 = seg.active_wcs)
    double work_offsets[6][AXIS_NUM]; // 各坐标系的工件坐标偏置（mm或度），例如 word_offsets[1] 就是 G54 的偏置
                                   // NOTE: 此表 RT 不再读 — RT 用 active_offset 推导逻辑坐标。
                                   //       仅 parser / SMC API / Macro 读, parser 可直接写。
    double work_offsets_ext[48][AXIS_NUM]; // P5': G54.1 P1-P48 扩展 WCS 偏置 (Fanuc 标准 48 组)
                                   // 写入路径: macro_eval.c #7001-#7948, 或未来 G10 L20 Pn
    double active_offset[AXIS_NUM]; // 当前生效偏置向量 (RT 单写者, = seg.wcs_offset_snap)
                                    // current_logical_pos = current_g53_pos - active_offset
                                    // P1 G68.2: 语义为总平移 (含 tilt_origin); tilt 激活时
                                    // XYZ 反推为 p = active_tilt_rotᵀ·(g53 − active_offset)
    double current_g53_pos[AXIS_NUM]; // 当前G53坐标位置（机床坐标），实时更新用于UI显示和坐标转换
    double current_logical_pos[AXIS_NUM];// 当前逻辑坐标位置（相对于当前坐标系），实时更新用于UI显示和控制

    // ---- P1 (2026-09-07): G68.2/G68.3 倾斜面帧 ----
    // @Thread-Safety: tilt_rot/tilt_origin/tilt_active 为 parser 单写者 (G68.2 捕获块/
    //   G69/M30 清零); active_tilt_rot/active_tilt 为 RT 单写者镜像 (= seg 快照)。
    //   后台(UI/宏)只读 current_logical_pos, 不直接读这些字段。
    double tilt_rot[9];             // 倾斜面旋转 (行主序, 列=[u v n]); tilt=0 时无意义
    double tilt_origin[AXIS_NUM];   // 倾斜面原点 (WCS 逻辑系, 仅 XYZ 分量有意义)
    int    tilt_active;             // 0=未激活 (纯平移, 既有路径), 1=G68.2/G68.3 激活
    double active_tilt_rot[9];      // RT 镜像 (= seg.wcs_rot_snap)
    int    active_tilt;             // RT 镜像 (= seg.is_tilt_active)

}CoordManager_t;

#endif // AXIS_CFG_H
