#include "overtravel.h"
#include "ecat_core.h"
#include "gl10_input.h"
#include "global_def.h"
#include "axis_ctrl.h"
#include "param_store.h"
#include "planner.h"
#include "trace_logger.h"
#include "sim_engine.h"
#include "sim_drive.h"
#include "snapshot_hub.h"
#include "periph_bus.h"    /* P0-1: PeriphBus_PublishG (软 PLC 地基) */
#include "periph_ai.h"     /* P1.5-1: periph_ai_rt_poll (AI → G 区) */
#include "plc_core.h"      /* P1-3: plc_rt_is_running/heartbeat (看门狗数据源) */
#include "laser_ctrl.h"    /* B1: laser_rt_coupling_update (cycle 末功率耦合) */
#include "event_logger.h"   /* P1-b: EventLogger_Push (RT 安全, 无锁无 malloc) */
#include "mpg.h"            /* MPG 手轮: 设备无关共享快照 (seqlock 单次尝试读) */
#include "block_timing.h"   /* 论文1 S10: block 级计时插桩 (bt_rt_*) */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdarg.h>
#include <time.h>
#include <sched.h>      /* sched_setscheduler / sched_yield */
#include <string.h>     /* memset: hwsim_rt_init */

/************************ 全局变量定义（SOEM+实时控制相关） ************************/
// SOEM核心变量
ecx_contextt ctx;
uint8 IOmap[4096];
OSAL_THREAD_HANDLE thread_rt;
OSAL_THREAD_HANDLE thread_chk;
OSAL_THREAD_HANDLE thread_parser;
OSAL_THREAD_HANDLE thread_bspline;
int expectedWKC;
int wkc;
int mappingdone = 0;
volatile int dorun = 0;
int inOP = 0;
_Atomic int g_sys_alarm_state = 0;
int dowkccheck = 0, currentgroup = 0;
int g_all_axis_enabled = 0;
int g_sim_mode = 0;

/* ---- 逐轴伺服状态汇总 (2026-11-27): RT 单写者, Non-RT 只读 ---- */
_Atomic uint32_t g_servo_ready_mask    = 0;   /* bit i = 轴 i Operation enabled */
_Atomic uint32_t g_servo_latched_mask  = 0;   /* bit i = 轴 i 故障锁存 (等 System.Reset) */
_Atomic uint32_t g_servo_config_mask   = 0;   /* bit i = 轴 i 已配置从站 */
_Atomic int      g_servo_bus_fault     = 0;   /* 1 = EtherCAT wkc 故障锁存 (RT 置, Non-RT 解除) */
_Atomic uint32_t g_servo_bus_fault_seq = 0;   /* 总线故障锁存次数 (+1/次), 诊断线程据此取证 */
_Atomic int      g_servo_sim_bus_inject = 0;  /* sim-only: 1 = 模拟 wkc 丢失 (测试钩子写) */
_Atomic int      g_rt_exit            = 0;    /* 1 = RT 线程退出主循环 (SMC_Close 在 ecx_close 后置) */
static _Atomic int g_wkc_bad_ms        = 0;    /* wkc != expectedWKC 的连续周期数 (仅实机) */
/* 限位输入来源含 di/nl/pl 时, bring-up 把 0x60FD 追加进伺服 TxPDO (ecat_bringup 写一次, 之后只读) */
_Atomic int g_servo_pdo_has_limit_word  = 0;

/* ---- P0-4a (2026-09-10): 期望拓扑表 (kernel_init_hw 注入, bring-up 校验) ---- */
static EcatTopoExpect_t g_topo_expect[ECAT_TOPO_MAX];
static int g_topo_count = 0;

/* @Context: Non-RealTime (kernel_init_hw, SMC_InitAndStart 之前) */
void ecat_set_expected_topo(const EcatTopoExpect_t *list, int count)
{
    g_topo_count = 0;
    if (list == NULL || count <= 0) return;
    if (count > ECAT_TOPO_MAX) count = ECAT_TOPO_MAX;
    for (int i = 0; i < count; i++) g_topo_expect[i] = list[i];
    g_topo_count = count;
    printf("[ECAT] 期望拓扑表已装载: %d 站 (bring-up 校验)\n", count);
}

/* @Context: Non-RealTime (ecat_bringup 内, ecx_config_init 之后)
 * @return 0=通过或未配置; -1=从站数不符; -2=第 idx 站 vendor/product 不符 */
static int ecat_topo_check(void)
{
    if (g_topo_count <= 0) return 0;
    if (ctx.slavecount != g_topo_count) {
        printf("[ECAT错误] 拓扑不符: 期望 %d 站, 实际 %d 站 "
               "(增减从站 = slave_id 全体漂移, 拒绝启动)\n",
               g_topo_count, ctx.slavecount);
        return -1;
    }
    for (int i = 1; i <= ctx.slavecount; i++) {
        uint32_t v = ctx.slavelist[i].eep_man;
        uint32_t p = ctx.slavelist[i].eep_id;
        if ((g_topo_expect[i-1].vendor != 0 && v != g_topo_expect[i-1].vendor)
            || (g_topo_expect[i-1].product != 0 && p != g_topo_expect[i-1].product)) {
            printf("[ECAT错误] 拓扑不符: 站 %d 期望 vendor=0x%08X product=0x%08X, "
                   "实际 vendor=0x%08X product=0x%08X\n",
                   i, g_topo_expect[i-1].vendor, g_topo_expect[i-1].product, v, p);
            return -2;
        }
    }
    printf("[ECAT] 拓扑校验通过 (%d 站)\n", ctx.slavecount);
    return 0;
}

// 实时控制变量
int cycle = 0;

/* ---- 论文1 S10 (2026-09-20): block 级计时钩子 ----
 * @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: 仅整数赋值/加法 + 一次 double 除法, NO BLOCKING / NO MATH.H / NO PRINTF.
 * 目的: 用 RT 周期计数器 `cycle` 直接给 block 打起止刻度, 彻底摆脱
 *       "从 CSV trace 行数反推时长" 的口径 (窗口两端丢行 ⇒ 恒少 1)。 */
static void rt_bt_on_segment_load(const TrajectorySegment_t *seg, int cyc)
{
    if (seg == 0 || seg->block_uid == 0) return;   /* 未插桩路径 (G00/刀补/B-Spline) */
    if (!g_bt.cur_active || g_bt.cur_uid != seg->block_uid) {
        bt_rt_block_start(seg->block_uid, seg->line_no, seg->block_seg_count,
                          seg->block_budget_cmd_ms, seg->block_budget_sum_ms, cyc);
    }
    /* V13.1 H3: 装载时刻的 T_total = planner 最终决定值 (段被消费后 planner
     * 不再改写), 每段恰好记录一次。normal 段与 snap 微段共用本钩子。 */
    bt_rt_record_plan_segment(seg->T_total);
}
static void rt_bt_on_segment_done(int cyc)
{
    if (g_bt.cur_uid != 0) bt_rt_segment_done(cyc);
}

int g_csp_ready = 0;
int64 cycletime = CYCLE_TIME_NS;
int64 syncoffset = 500000;
int64 timeerror;
float pgain = 0.01f;
float igain = 0.00002f;
extern struct timespec ts;

/************************ 实时线程环形日志 ************************/
RtLog_t g_rt_log = {{0}, 0, 0};

/* ---- 轴名消息表 (2026-12-05) ----
 * RT 线程禁 sprintf/malloc, EventLogger_Push 的 message 必须是常量串或预分配缓冲;
 * 轴名动态 (axis_name 首字符, 允许 "X1"/"X轴" 这类多字符名), 故用编译期常量表按字母索引。
 * 覆盖 DRIVE 0x0003/0x0004 与 MANUAL 0x0048/0x0049/0x004F — 修复前这些 message 是固定串,
 * 事件里完全没有轴信息, UI 报警/警告列表无法定位是哪一轴。 */
#define FERR_HARD_MSG(c)      "follow err hard limit exceeded (axis " #c ")"
#define FERR_WARN_MSG(c)      "follow err warn persistent (axis " #c ")"
#define MPG_GATE_MSG(c)       "mpg ramp-stop (gate closed, axis " #c ")"
#define MPG_CLAMP_POS_MSG(c)  "mpg target clamped at soft limit + (axis " #c ")"
#define MPG_CLAMP_NEG_MSG(c)  "mpg target clamped at soft limit - (axis " #c ")"
#define MPG_BLOCK_POS_MSG(c)  "mpg blocked: already outside soft limit + (axis " #c ")"
#define MPG_BLOCK_NEG_MSG(c)  "mpg blocked: already outside soft limit - (axis " #c ")"
#define AXIS_MSG_TABLE(M) { \
    M(A), M(B), M(C), M(D), M(E), M(F), M(G), M(H), M(I), M(J), M(K), M(L), M(M), \
    M(N), M(O), M(P), M(Q), M(R), M(S), M(T), M(U), M(V), M(W), M(X), M(Y), M(Z) }

static const char *const k_ferr_hard_msg[26]     = AXIS_MSG_TABLE(FERR_HARD_MSG);
static const char *const k_ferr_warn_msg[26]     = AXIS_MSG_TABLE(FERR_WARN_MSG);
static const char *const k_mpg_gate_msg[26]      = AXIS_MSG_TABLE(MPG_GATE_MSG);
static const char *const k_mpg_clamp_pos_msg[26] = AXIS_MSG_TABLE(MPG_CLAMP_POS_MSG);
static const char *const k_mpg_clamp_neg_msg[26] = AXIS_MSG_TABLE(MPG_CLAMP_NEG_MSG);
static const char *const k_mpg_block_pos_msg[26] = AXIS_MSG_TABLE(MPG_BLOCK_POS_MSG);
static const char *const k_mpg_block_neg_msg[26] = AXIS_MSG_TABLE(MPG_BLOCK_NEG_MSG);

/* @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: 纯查表 + 两次字符比较, 无 sprintf / malloc / 阻塞 / MATH.H。
 * axis_name 为空或首字符非字母 → 返回无轴名的兜底常量串。 */
static inline const char *axis_msg(const char *const tbl[26], const char *axis_name)
{
    char c = (axis_name != NULL) ? axis_name[0] : '\0';
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    if (c >= 'A' && c <= 'Z') return tbl[c - 'A'];
    return "axis name unavailable";
}

static void rt_log(const char *fmt, ...)
{
    int next = (g_rt_log.head + 1) % RT_LOG_BUF_SIZE;
    if (next == g_rt_log.tail) return; // 缓冲满，丢弃
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(g_rt_log.buffer[g_rt_log.head], RT_LOG_MSG_LEN, fmt, ap);
    va_end(ap);
    __sync_synchronize(); // 写内存屏障：确保 buffer 内容对 drain 线程可见后再更新 head
    g_rt_log.head = next;
}

static void rt_log_drain(void)
{
    while (1) {
        __sync_synchronize(); // 读屏障：确保看到最新的 head 和 buffer 内容
        if (g_rt_log.tail == g_rt_log.head) break;
        printf("%s\n", g_rt_log.buffer[g_rt_log.tail]);
        g_rt_log.tail = (g_rt_log.tail + 1) % RT_LOG_BUF_SIZE;
        __sync_synchronize(); // 写屏障：确保 tail 更新对实时线程可见
    }
}




/************************ 时间工具：纳秒级时间累加 ************************/
void add_time_ns(ec_timet *ts, int64 addtime)
{
    ec_timet addts;
    addts.tv_nsec = addtime % NSEC_PER_SEC;
    addts.tv_sec  = (addtime - addts.tv_nsec) / NSEC_PER_SEC;
    osal_timespecadd(ts, &addts, ts);
}


/**
 * 同步函数：根据从站DC时间调整主站下一个周期的唤醒时刻。
 */
void ec_sync(int64 reftime,int64 cycletime,int64 *offsettime){
    static int64 integral=0;
    int64 delta;
    delta=(reftime-syncoffset)%cycletime;
    if(delta>(cycletime/2)){
        delta=delta-cycletime;
    }
    timeerror=-delta;
    integral+=timeerror;
    *offsettime=(int64)((timeerror*pgain)+(integral*igain));
}

// ====================================================================
// rt_resolve_scurve_step — 7段式 S 曲线绝对解析 (RT 内联函数)
// @Context: 1ms Hard-RT Thread (ecat_thread_rt 内部)
// @Danger: NO BLOCKING, NO MATH.H (sqrt/acos), NO PRINTF, NO MALLOC.
//
// 输入: g_interpolator.virtual_time_ms 已被调用方更新到目标时刻
// 输出: 更新 g_interpolator.current_pos[AXIS_NUM], v_current, is_moving,
//            current_phase, phase_T_curr, phase_T_next
//
// 双重优化 (与旧版逐位兼容):
//   (a) Phase-Cached Switch: 跨周期 phase 缓存替代 7 层 if-else 链
//   (b) 2-Double Bound Cache: 仅缓存当前 phase 下/上边界 (16B),
//       全量 T1..T7 (56B) 仅在 phase 转换时懒构建
//
// 关键修复 (阶段 1-A): case 7 末态 v_now = v_end (而非硬编码 0.0),
//   保证跨段瞬间速度连续 (v_end_A = v_start_B by planner 反向扫描)。
// 2026-12-08 手轮模拟: 本体改为 rt_scurve_eval, 支持虚拟时间倒走 (reverse=1, 相位回退);
//   rt_resolve_scurve_step 保留为正向包装, 前向消费环的调用方式与行为不变。
// ====================================================================
static inline void rt_scurve_eval(int reverse, double v_scale,
                                  double *v_prof_out, double *s_out)
{
    double t = g_interpolator.virtual_time_ms;
    double s = 0.0;
    double v_now = 0.0;

    int phase = g_interpolator.current_phase;
    if (phase < 1) phase = 1;
    if (phase > 7) phase = 7;

    double _T_curr = g_interpolator.phase_T_curr;
    double _T_next = g_interpolator.phase_T_next;

    // Phase 状态机前向推进: t 单调递增 → phase 仅递增
    if (t > _T_next && phase < 7) {
        const double T_arr[8] = {0.0, g_interpolator.T1, g_interpolator.T2,
                                 g_interpolator.T3, g_interpolator.T4,
                                 g_interpolator.T5, g_interpolator.T6,
                                 g_interpolator.T7};
        do {
            _T_curr = _T_next;
            phase++;
            _T_next = T_arr[phase];
        } while (phase < 7 && t > _T_next);
    } else if (reverse && t < _T_curr && phase > 1) {
        // 手轮模拟倒退: 虚拟时间递减 → 相位回退 (与上式对称)
        const double T_arr[8] = {0.0, g_interpolator.T1, g_interpolator.T2,
                                 g_interpolator.T3, g_interpolator.T4,
                                 g_interpolator.T5, g_interpolator.T6,
                                 g_interpolator.T7};
        do {
            _T_next = _T_curr;
            phase--;
            _T_curr = T_arr[phase - 1];
        } while (phase > 1 && t < _T_curr);
    }

    g_interpolator.current_phase = phase;
    g_interpolator.phase_T_curr = _T_curr;
    g_interpolator.phase_T_next = _T_next;

    double dt = t - _T_curr;

    switch (phase) {
        case 1:
            s = g_interpolator.s0 + g_interpolator.v0*dt
              + g_interpolator.j1*dt*dt*dt/6.0;
            v_now = g_interpolator.v0 + 0.5*g_interpolator.j1*dt*dt;
            break;
        case 2:
            s = g_interpolator.s1 + g_interpolator.v1*dt
              + 0.5*g_interpolator.a2*dt*dt;
            v_now = g_interpolator.v1 + g_interpolator.a2*dt;
            break;
        case 3:
            s = g_interpolator.s2 + g_interpolator.v2*dt
              + 0.5*g_interpolator.a2*dt*dt
              + g_interpolator.j3*dt*dt*dt/6.0;
            v_now = g_interpolator.v2 + g_interpolator.a2*dt
                  + 0.5*g_interpolator.j3*dt*dt;
            break;
        case 4:
            // T4 匀速段: v_current 由段加载时预置的 seg.v3,跳过 v_now 写入
            s = g_interpolator.s3 + g_interpolator.v3*dt;
            break;
        case 5:
            s = g_interpolator.s4 + g_interpolator.v4*dt
              + g_interpolator.j5*dt*dt*dt/6.0;
            v_now = g_interpolator.v4 + 0.5*g_interpolator.j5*dt*dt;
            break;
        case 6:
            s = g_interpolator.s5 + g_interpolator.v5*dt
              + 0.5*g_interpolator.a6*dt*dt;
            v_now = g_interpolator.v5 + g_interpolator.a6*dt;
            break;
        case 7:
        default:
            if (!reverse && t >= _T_next) {
                // 段末态: s = total_distance, v_now = v_end (阶段 1-A 修复)
                // (倒退时 t==T7 是刚装入的段起点状态, 必须走下方解析式, 不得清 is_moving)
                s = g_interpolator.total_distance;
                v_now = g_interpolator.v_end;
                g_interpolator.is_moving = 0;
            } else {
                s = g_interpolator.s6 + g_interpolator.v6*dt
                  + 0.5*g_interpolator.a6*dt*dt
                  + g_interpolator.j7*dt*dt*dt/6.0;
                v_now = g_interpolator.v6 + g_interpolator.a6*dt
                      + 0.5*g_interpolator.j7*dt*dt;
            }
            break;
    }

    double ratio = 0.0;
    if (g_interpolator.total_distance > 1e-6) {
        ratio = s / g_interpolator.total_distance;
    }
    if (ratio > 1.0) ratio = 1.0;
    if (ratio < 0.0) ratio = 0.0;

    for (int j = 0; j < AXIS_NUM; j++) {
        g_interpolator.current_pos[j] = g_interpolator.start_pos[j]
            + (g_interpolator.target_pos[j] - g_interpolator.start_pos[j]) * ratio;
    }

    // T4 phase 跳过 v_current 写入 (已预置); 其他 phase 写回 v_now
    // P2-A: v_current 必须是"物理瞬时速度" = 段内 S 曲线速度(ds/dτ) × 实际时间缩放(eff_scale).
    //   eff_scale = time_scale × override_ratio, 即 virtual_time 相对 wall-clock 的真实推进速率.
    //   不乘 eff_scale 则 override/feedhold 期间 v_current 仍显示满速, 与 operator HMI/探针语义不符
    //   (代码注释 line 740 明确标注 v_current = "物理瞬时速度"). 正常加工 eff_scale=1.0, 行为不变.
    if (phase != 4) {
        if (v_now < 0.0) v_now = 0.0;
        g_interpolator.v_current = v_now * v_scale;
    }
    if (v_prof_out) *v_prof_out = (phase == 4) ? g_interpolator.v3 : v_now;
    if (s_out) *s_out = s;
}

/* @Context: 1ms Hard-RT Thread (ecat_thread_rt 内部)
 * @Danger: NO BLOCKING, NO MATH.H (sqrt/acos/pow), NO PRINTF, NO MALLOC.
 * 正向消费环的解析入口: 行为与拆分前逐位一致 (reverse=0, 不取出参)。 */
static inline void rt_resolve_scurve_step(double eff_scale)
{
    rt_scurve_eval(0, eff_scale, NULL, NULL);
}

/* F2 (2026-08-28): 报警路径中止 JOG — RT 上下文, 幂等, 仅 JOG 激活时动作。
 *
 * 背景 (实机 2026-08-28 复现): 跟随误差超限/SW_ERROR 置 g_sys_alarm_state 后,
 * 原实现不清 jog_active_req → 标志卡 1 → SMC_JogStart 对所有轴返回
 * "已有 JOG 进行中" (smc_api.c 单轴 JOG 互斥) → 寸动全轴锁死。
 *
 * 语义与 SMC_JogStop(SMC_AXIS_ALL) (Non-RT) 对齐: 清 ACTIVE/axis_idx/斜坡,
 * 恢复 time_scale=1.0 (2026-07-20 hotfix 的 RT 侧对齐, 否则段消费永久屏蔽)。
 * plan_cursor 故意不同步: 增量寸动方法层每次必先 SMC_JogStop(ALL) (其内部
 * api_sync_planner_cursor), RT 侧零 Non-RT 调用。
 *
 * @Context: 1ms Hard-RT Thread
 * @Danger: 仅 atomic store + 常量串 EventLogger_Push (无锁 ring 写), 无阻塞。 */
static void rt_jog_abort(const char *why)
{
    if (atomic_load_explicit(&g_interpolator.jog_active_req,
                             memory_order_acquire) == 0)
        return;
    int j = g_interpolator.jog_axis_idx;
    atomic_store_explicit(&g_interpolator.jog_active_req, 0, memory_order_release);
    g_interpolator.jog_axis_idx    = -1;
    g_interpolator.jog_cur_step_mm = 0.0;
    g_interpolator.time_scale      = 1.0;
    /* JOG 激活期必有 is_moving=0 (Start/段互斥), 无 HOLD_BRAKING 冲突 */
    EventLogger_Push(SEVERITY_WARN, SOURCE_DRIVE, 0x000B, j, why);
}

static void rt_jog_abort_on_alarm(void)
{
    rt_jog_abort("jog aborted by system alarm");
}

/* ====================================================================
 * MPG 手轮 (2026-12-02): RT 追目标规划器
 * 数据链: 非实时设备层 → MpgShared_t (inc/mpg.h, seqlock) → 本函数每 1ms
 * 取 Δcounts → 基线无条件更新 (吞计数, LinuxCNC control.c:1062-1066 同源)
 * → 闸门 → 累加规划目标 → 无 sqrt 整数周期速度三档律 → current_cmd_pos
 * → CSP PDO (现有出口, 双驱轴 slave 组天然跟随)。
 * 红线落地:
 *   R1 RT 禁 MATH.H → 制动律用 n(n±1)/2·dstep 离散公式, 精确落点无反向;
 *   R2 overtravel 速度包络 (步长 > max_speed·1ms 即 trip 0x0062) → 峰值
 *      速度钳 0.98×max_speed;
 *   R3 禁 static 继承位置 → 全部状态在 Interpolator_t (mpg_* 字段)。
 * ==================================================================== */
#define MPG_VEL_HEADROOM 0.98

/* 前置声明: 定义在下方 CiA402 状态机辅助段 (本文件 static) */
static int rt_servo_axis_ready(int j);

/* 0x0048 ramp-stop 原因码 (事件 value 字段) */
#define MPG_GATE_FEEDHOLD    1
#define MPG_GATE_SERVO       2
#define MPG_GATE_MODE        3
#define MPG_GATE_DISABLED    4
#define MPG_GATE_AXIS_SWITCH 5
#define MPG_GATE_ALARM       6

/* @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: NO BLOCKING, NO MATH.H, NO PRINTF, NO MALLOC.
 * 立即丢弃规划器状态 (报警/越程路径, 位置控制权交 trip() 的制动/回退或报警
 * 冻结), 不写位置、不同步 plan_cursor — 与 rt_jog_abort 同语义。 */
static void rt_mpg_force_idle(void)
{
    if (!g_interpolator.mpg_active) return;
    g_interpolator.mpg_active        = 0;
    g_interpolator.mpg_axis_idx      = -1;
    g_interpolator.mpg_vel_n         = 0;
    g_interpolator.mpg_gate_latched  = 0;
    g_interpolator.mpg_clamp_latched = 0;
    g_interpolator.time_scale        = 1.0;
}

/* @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: NO BLOCKING, NO MATH.H, NO PRINTF, NO MALLOC.
 *   仅整数/浮点四则 + 比较 + 常量串 EventLogger_Push (无锁 ring 写)。
 * @Thread-Safety: MpgShared_t 经 mpg_shared_try_read 单次尝试读取 (失败只延迟
 *   1 周期, 累计计数保证零丢失, 不自旋); mpg_* 状态字段 RT 单写者;
 *   mpg_accel_frac 为非实时配置 (SMC_MpgConfigure 写, double 单字对齐读,
 *   容忍瞬间撕裂 — 下周期自然收敛, 仅影响一拍的加速度取值)。
 * 返回 1 = 本周期写入了指令位置 (调用方须置 ms_budget=0 冻结段消费)。 */
static int rt_mpg_step(void)
{
    MpgShared_t s;
    if (mpg_shared_try_read(&s) != 0) return 0;   /* 撕裂/发布中: 跳过本拍 */

    Interpolator_t *I = &g_interpolator;
    I->mpg_dev_state = s.device_state;

    /* 1. 基线重置: epoch 变化 (设备连接/断开/重配) / 使能上升沿 / 轴选切换
     *    → 基线对齐当前计数。断连重连的计数回绕、使能瞬间积压在此全轴吞掉
     *    (LinuxCNC 同源语义)。
     *    虚拟注入语义修正 (2026-12-02): 仅"纯轴选切换"(无 epoch/使能沿) 时,
     *    新选中轴保留旧基线 — SMC_MpgInject 把轴选与 Δ 同拍原子发布, 若一并
     *    重置会把本次合法 Δ 吞掉 (表现为首次注入/切轴永远丢一拍)。规划器忙于
     *    他轴时该 Δ 仍被消费环拒绝且基线同拍过期 (与"减速期新轴计数丢弃"一致)。
     *    epoch/使能沿优先级更高: 禁用期积压必须全吞 (S3 吞计数判据)。 */
    {
        int mpg_epo  = (s.epoch != I->mpg_epoch_seen);
        int mpg_edge = (!I->mpg_enabled_prev && s.enabled);
        int mpg_selc = (I->mpg_axis_sel != s.active_axis);
        if (mpg_epo || mpg_edge || mpg_selc) {
            int32_t keep_old = 0;
            int     keep_j   = -1;
            if (mpg_selc && !mpg_epo && !mpg_edge
                && s.active_axis >= 'A' && s.active_axis <= 'Z') {
                keep_j = g_axis_map[s.active_axis - 'A'];
                if (keep_j >= 0) keep_old = I->mpg_old_counts[keep_j];
                else keep_j = -1;
            }
            for (int a = 0; a < AXIS_NUM; ++a) I->mpg_old_counts[a] = s.counts[a];
            if (keep_j >= 0) I->mpg_old_counts[keep_j] = keep_old;
            I->mpg_epoch_seen = s.epoch;
            I->mpg_axis_sel   = s.active_axis;
        }
    }
    I->mpg_enabled_prev = s.enabled;

    /* 2. 吞计数: 基线每周期无条件先更新 — 闸门拒绝期间转动手轮, 计数被吞,
     *    无积压 (重新放行不会突然窜出补偿运动)。 */
    int32_t d[AXIS_NUM];
    for (int a = 0; a < AXIS_NUM; ++a) {
        d[a] = s.counts[a] - I->mpg_old_counts[a];
        I->mpg_old_counts[a] = s.counts[a];
    }

    int jn = (s.active_axis >= 'A' && s.active_axis <= 'Z')
             ? g_axis_map[s.active_axis - 'A'] : -1;

    /* 3. 闸门判定 (0=放行; 编号即 0x0048 事件 value) */
    int gate = 0;
    if (!s.enabled || jn < 0) gate = MPG_GATE_DISABLED;
    else if (atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire) != 0
             || overtravel_locked()) gate = MPG_GATE_ALARM;
    else if (atomic_load_explicit(&I->jog_active_req, memory_order_acquire) != 0)
        gate = MPG_GATE_MODE;   /* JOG/MPG RT 级互斥 (两侧 RPC 检查存在 TOCTOU 缝隙) */
    else if (!rt_servo_axis_ready(jn)) gate = MPG_GATE_SERVO;
    else if (axis_needs_reference(&g_axis[jn])) gate = MPG_GATE_MODE;
    else if ((I->homing_state != 0 && I->homing_state != 3)
             || I->safe_lift_state != 0
             || g_parser_ctrl.is_running) gate = MPG_GATE_MODE;
    else if (I->pause_request || I->hold_state != HOLD_NORMAL) gate = MPG_GATE_FEEDHOLD;

    /* 4. 报警/越程: 立即强停 (与 rt_jog_abort_on_alarm 同级语义), 本拍不写位置 */
    if (gate == MPG_GATE_ALARM) { rt_mpg_force_idle(); return 0; }

    /* 5. 加速度分数 (非实时配置, RT 侧钳制) */
    double frac = I->mpg_accel_frac;
    if (frac < 0.05) frac = 0.05;
    else if (frac > 1.0) frac = 1.0;

    /* 6. 新计数只进 "规划器空闲" 或 "同轴" — 切轴减速期新轴计数被吞, 防脏 Δ */
    if (gate == 0 && jn >= 0 && d[jn] != 0
        && (!I->mpg_active || I->mpg_axis_idx == jn)) {
        if (!I->mpg_active) {
            I->mpg_active        = 1;
            I->mpg_axis_idx      = jn;
            I->mpg_vel_n         = 0;
            I->mpg_target        = g_axis[jn].current_cmd_pos;
            I->mpg_gate_latched  = 0;
            I->mpg_clamp_latched = 0;
            EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, 0x0047, jn,
                             "mpg start (axis index)");
        }
        I->mpg_target += (double)d[jn] * s.scale_mm;

        double dv    = g_axis[jn].max_acc * frac * 0.001;  /* 每周期速度增量 */
        double dstep = dv * 0.001;                          /* n=1 每周期位移 */
        int    n_lim = (dv > 1e-12)
                       ? (int)(g_axis[jn].max_speed * MPG_VEL_HEADROOM / dv) : 0;
        if (n_lim < 1) n_lim = 1;

        if (s.vel_mode) {
            /* 速度模式: 目标领先指令位不超过离散制动距离 (多余计数丢弃, 限积压) */
            double cmd  = g_axis[jn].current_cmd_pos;
            double stop = 0.5 * (double)n_lim * ((double)n_lim + 1.0) * dstep;
            if (I->mpg_target > cmd + stop)      I->mpg_target = cmd + stop;
            else if (I->mpg_target < cmd - stop) I->mpg_target = cmd - stop;
        }
        if (axis_sl_active(&g_axis[jn])) {
            /* 2026-12-03 界外规则: 当前指令位已在界外且目标继续向外 → 目标钉在当前指令位
             * (0x004F), 不再把目标钳回界内造成"摇向外却反向走"。其余仍钳在限位 (0x0049)。 */
            double cmd_now = g_axis[jn].current_cmd_pos;
            if (I->mpg_target > axis_upper(&g_axis[jn])) {
                if (cmd_now > axis_upper(&g_axis[jn])) {
                    if (I->mpg_target > cmd_now) I->mpg_target = cmd_now;
                    if (!I->mpg_clamp_latched) {
                        I->mpg_clamp_latched = 1;
                        EventLogger_Push(SEVERITY_WARN, SOURCE_MANUAL, 0x004F, jn,
                                         axis_msg(k_mpg_block_pos_msg, g_axis[jn].axis_name));
                    }
                } else {
                    I->mpg_target = axis_upper(&g_axis[jn]);
                    if (!I->mpg_clamp_latched) {
                        I->mpg_clamp_latched = 1;
                        EventLogger_Push(SEVERITY_WARN, SOURCE_MANUAL, 0x0049, jn,
                                         axis_msg(k_mpg_clamp_pos_msg, g_axis[jn].axis_name));
                    }
                }
            } else if (I->mpg_target < axis_lower(&g_axis[jn])) {
                if (cmd_now < axis_lower(&g_axis[jn])) {
                    if (I->mpg_target < cmd_now) I->mpg_target = cmd_now;
                    if (!I->mpg_clamp_latched) {
                        I->mpg_clamp_latched = 1;
                        EventLogger_Push(SEVERITY_WARN, SOURCE_MANUAL, 0x004F, jn,
                                         axis_msg(k_mpg_block_neg_msg, g_axis[jn].axis_name));
                    }
                } else {
                    I->mpg_target = axis_lower(&g_axis[jn]);
                    if (!I->mpg_clamp_latched) {
                        I->mpg_clamp_latched = 1;
                        EventLogger_Push(SEVERITY_WARN, SOURCE_MANUAL, 0x0049, jn,
                                         axis_msg(k_mpg_clamp_neg_msg, g_axis[jn].axis_name));
                    }
                }
            } else {
                I->mpg_clamp_latched = 0;
            }
        }
    }

    if (!I->mpg_active) return 0;
    int j = I->mpg_axis_idx;
    if (j < 0 || j >= AXIS_NUM) { rt_mpg_force_idle(); return 0; }

    /* 7. 轴切换: 老轴受控减速停 (dstep 用老轴 j 参数; 减速期新轴计数已吞) */
    if (gate == 0 && jn >= 0 && jn != j) gate = MPG_GATE_AXIS_SWITCH;

    double dv_j    = g_axis[j].max_acc * frac * 0.001;
    double dstep_j = dv_j * 0.001;
    if (!(dstep_j > 1e-15)) { rt_mpg_force_idle(); return 0; }  /* 除零防线 */
    int    n_lim_j = (dv_j > 1e-12)
                     ? (int)(g_axis[j].max_speed * MPG_VEL_HEADROOM / dv_j) : 0;
    if (n_lim_j < 1) n_lim_j = 1;

    int n  = I->mpg_vel_n;
    int an = (n < 0) ? -n : n;

    /* 8. 闸门 → 受控减速停: target := 制动点 (纯减速精确落点, 无反向) */
    if (gate != 0) {
        if (!I->mpg_gate_latched) {
            I->mpg_gate_latched = 1;
            EventLogger_Push(SEVERITY_WARN, SOURCE_MANUAL, 0x0048, gate,
                             axis_msg(k_mpg_gate_msg, g_axis[j].axis_name));
        }
        double pos = g_axis[j].current_cmd_pos;
        if (n == 0) {
            I->mpg_target = pos;   /* 静止: 就地停 */
        } else {
            double d_decel = 0.5 * (double)an * ((double)an - 1.0) * dstep_j;
            double err     = I->mpg_target - pos;
            double aerr    = (err < 0.0) ? -err : err;
            if (!((err > 0.0) == (n > 0) && aerr <= d_decel))
                I->mpg_target = pos + ((n > 0) ? d_decel : -d_decel);
            /* 原目标已在制动距离内 → 保留 (减速精确停到原目标, 更近) */
        }
    } else {
        I->mpg_gate_latched = 0;
    }

    /* 9. 无 sqrt 追目标规划器 (decide-then-move 整数周期速度三档律):
     *    减速触发 ae ≤ n(n+1)/2·dstep → 施加 (n-1), 链式精确收敛;
     *    制动总距离 (施加 n-1..0) = n(n-1)/2·dstep, 与步骤 8 制动点一致。 */
    double pos = g_axis[j].current_cmd_pos;
    double err = I->mpg_target - pos;
    double ae  = (err < 0.0) ? -err : err;
    int sgn_n = (n > 0) - (n < 0);
    int sgn_e = (err > 0.0) - (err < 0.0);
    int nnew;
    if (n != 0 && ((err > 0.0) != (n > 0))) {
        nnew = n - sgn_n;   /* 反向指令: 先减速过 0 (下拍加速分支接管换向) */
    } else if (ae <= 0.5 * (double)an * ((double)an + 1.0) * dstep_j) {
        nnew = n - sgn_n;   /* 减速 (n=0 时 sgn_n=0 → 保持 0, 交由 snap 收尾) */
    } else if (ae <= 0.5 * (double)(an + 1) * ((double)an + 2.0) * dstep_j) {
        nnew = n;           /* 保持 */
    } else {
        nnew = n + sgn_e;   /* 加速 */
        int anl = (nnew < 0) ? -nnew : nnew;
        if (anl > n_lim_j) nnew = (nnew > 0) ? n_lim_j : -n_lim_j;
    }
    pos += (double)nnew * dstep_j;
    I->mpg_vel_n = nnew;

    /* 10. 收尾: 速度归零且剩余误差 < 1 格 → 精确贴齐目标并退出空闲
     *     (离散律的亚格残差用 snap 消除; 残差 > 1 格时加速分支会继续追) */
    int idle_exit = 0;
    double resid = I->mpg_target - pos;
    if (nnew == 0 && resid <= dstep_j && resid >= -dstep_j) {
        pos = I->mpg_target;
        idle_exit = 1;
    }

    g_axis[j].current_cmd_pos   = pos;
    I->current_pos[j]           = pos;
    I->time_scale               = 0.0;

    if (idle_exit) {
        I->mpg_active        = 0;
        I->mpg_axis_idx      = -1;
        I->mpg_gate_latched  = 0;
        I->mpg_clamp_latched = 0;
        api_sync_planner_cursor();   /* plan_cursor 回归当前指令位 (SafeLift DONE 先例) */
        I->time_scale        = 1.0;
    }
    return 1;   /* 本拍动过位置: 冻结段消费 */
}

/* ====================================================================
 * 手轮模拟 HWSIM (2026-12-08): 沿程序路径的手轮连续跟随 + 原路倒退
 *
 * 接管方式: 模式位 SMC_MODE_HW_VERIFY 置位期间, 调用方把 ms_budget 置 0 (前向消费环
 *   不运行), 本模块用自己的带符号预算遍历队列/历史环:
 *     前进 = virtual_time_ms 增大                  → rt_scurve_eval(0, ·)
 *     倒退 = 同一段 virtual_time_ms 从 T7 减回 0  → rt_scurve_eval(1, ·)
 *   位置永远由 S 曲线绝对解析求得 (红线 #3), 倒退是原路精确回放。
 *
 * 速度: 手轮追目标律与 rt_mpg_step 同源 (整数周期速度档数 n, 无 sqrt), 作用在
 *   "沿路径的长度" 上。律的需求速度 n·dv 经"规划速度钳制"换算成时间比例:
 *     需求 <= 规划速度 → 比例 = 需求/规划 (实际速度 = n·dv, 加速度 = a_eff)
 *     需求 >  规划速度 → 比例取满 (跟规划剖面), n 钉在规划可兑现的档数
 *   所以实际速度 <= min(最高速度, 规划速度), 加速度 <= max(a_eff, 规划加速度)。
 *
 * 换向: 误差变号后 n 先减到 0 再反向, 速度自然过零 (LinuxCNC 同款: 停稳才换向)。
 *
 * 历史环: 段首次出队时 rt_hwsim_record 记一条; 前进时 cur+1 < rec 走历史重做,
 *   否则取队列; 倒退取 cur-1。环溢出 → 最老的段不可倒退 (TRUNCATED 标志)。
 *
 * 模式位所有权: 只允许本模块置/清。清除条件 = 会话已结束 且 律已静止 且
 *   (队列为空 或 有清队列/报警待办)。清位时把插补器归零, 停在半段的状态不会
 *   交给前向消费环 (否则正在倒退的机器会突然按倍率前冲)。
 * ==================================================================== */
#define HWSIM_ITER_CAP       64       /* 与前向消费环 RT_ITER_CAP 同值防御 */
#define HWSIM_VPROF_EPS      1e-9     /* mm/ms: 规划速度低于此值视为静止 */

/* @Context: Non-RealTime (SMC_InitAndStart, RT 线程启动前)
 * @Safe: memset 静态数组 (约 4MB) + 默认值, 仅初始化阶段调用。
 * @Thread-Safety: RT 线程启动前或已退出后调用, 与 g_interpolator 字段初始化同条件。 */
void hwsim_rt_init(void)
{
    memset(&g_hwsim, 0, sizeof(g_hwsim));   /* 顺带预热历史环 (进程无 mlockall) */
    atomic_store_explicit(&g_hwsim.auto_seq, 0, memory_order_relaxed);
    g_hwsim.max_speed_mm_s = HWSIM_DEF_MAX_SPEED;
    g_hwsim.cur            = -1;
}

/* @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: 仅字段赋值, NO BLOCKING / NO MATH.H / NO PRINTF / NO MALLOC.
 * 会话状态归零 (不动配置字段与历史环内容)。 */
static void rt_hwsim_reset(void)
{
    HwSimRt_t *W = &g_hwsim;
    W->rec = 0;
    W->cur = -1;
    W->n = 0;
    W->dv = 1.0;
    W->dstep = 1.0e-6;
    W->n_lim = 1;
    W->v_prof = 0.0;
    W->path_pos = 0.0;
    W->target = 0.0;
    W->wheel_old = 0;
    W->epoch_seen = 0;
    W->auto_lease_ms = 0;
    W->detents_total = 0;
    W->rt_flags = 0;
    W->move_dir = 0;
    W->wheel_seen = 0;
    W->gate_latched = 0;
    W->floor_evt = 0;
    W->cross_dir = 0;
    W->floor_dem = 0;
}

/* @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: 仅字段赋值 + 常量串 EventLogger_Push, NO BLOCKING / NO MATH.H / NO PRINTF / NO MALLOC.
 * 立即退出会话: 清模式位并把插补器归零。队列被清空 (报警复位 / 程序 Stop) 时也调用 —
 * 历史环随之失效, 残余会话状态不得留给下一次运动。幂等。 */
static void rt_hwsim_force_off(void)
{
    if (!(g_interpolator.mode_flags & SMC_MODE_HW_VERIFY)) return;
    rt_hwsim_reset();
    g_interpolator.mode_flags &= (uint16_t)~SMC_MODE_HW_VERIFY;
    g_interpolator.is_moving = 0;
    g_interpolator.v_current = 0.0;
    g_hwsim.rt_state = HWSIM_STATE_OFF;
    EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, HWSIM_EV_END, 0,
                     "hwsim session end");
}

/* @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: 定长结构体字段拷贝 + 一次取模, NO BLOCKING / NO MATH.H / NO PRINTF / NO MALLOC.
 * 把首次出队的运动段记入历史环。path_off 取前一条的终点 (首条 = 0, 即会话起点)。 */
static void rt_hwsim_record(const TrajectorySegment_t *seg)
{
    HwSimRt_t *W = &g_hwsim;
    int64_t idx = W->rec;
    HwSimHist_t *e = &W->hist[idx % HWSIM_HIST_N];

    if (idx > 0) {
        const HwSimHist_t *prev = &W->hist[(idx - 1) % HWSIM_HIST_N];
        e->path_off = prev->path_off + prev->total_distance;
    } else {
        e->path_off = 0.0;
    }
    for (int j = 0; j < AXIS_NUM; j++) {
        e->start_pos[j]  = g_interpolator.current_pos[j];
        e->target_pos[j] = seg->target_pos[j];
        e->dir_vec[j]    = seg->dir_vec[j];
        e->wcs_offset_snap[j] = seg->wcs_offset_snap[j];
    }
    e->total_distance = seg->total_distance;
    e->T[0] = seg->T1; e->T[1] = seg->T2; e->T[2] = seg->T3; e->T[3] = seg->T4;
    e->T[4] = seg->T5; e->T[5] = seg->T6; e->T[6] = seg->T7;
    e->v[0] = seg->v0; e->v[1] = seg->v1; e->v[2] = seg->v2; e->v[3] = seg->v3;
    e->v[4] = seg->v4; e->v[5] = seg->v5; e->v[6] = seg->v6;
    e->s[0] = seg->s0; e->s[1] = seg->s1; e->s[2] = seg->s2; e->s[3] = seg->s3;
    e->s[4] = seg->s4; e->s[5] = seg->s5; e->s[6] = seg->s6;
    e->j1 = seg->j1; e->a2 = seg->a2; e->j3 = seg->j3;
    e->j5 = seg->j5; e->a6 = seg->a6; e->j7 = seg->j7;
    e->v_end = seg->v_end;
    e->acc   = seg->acc * 1.0e6;          /* mm/ms^2 → mm/s^2 */
    e->T_total = seg->T_total;
    e->seg_id  = seg->seg_id;
    e->line_no = seg->line_no;
    e->active_wcs     = seg->active_wcs;
    e->motion_type    = seg->motion_type;
    e->is_exact_stop  = (uint8_t)(seg->is_exact_stop ? 1 : 0);
    e->is_tilt_active = (uint8_t)(seg->is_tilt_active ? 1 : 0);
    for (int k = 0; k < 9; k++) e->wcs_rot_snap[k] = seg->wcs_rot_snap[k];

    W->rec = idx + 1;
    if (idx >= HWSIM_HIST_N && !(W->rt_flags & HWSIM_FLAG_TRUNCATED)) {
        W->rt_flags |= HWSIM_FLAG_TRUNCATED;
        EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, HWSIM_EV_TRUNCATED, 0,
                         "hwsim history full: older segments cannot be reversed");
    }
}

/* @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: 字段拷贝 + 两次除法 (除数均有下限), NO BLOCKING / NO MATH.H / NO PRINTF / NO MALLOC.
 * 把历史环第 idx 条装入插补器: reverse=0 停在段起点 (vt=0), reverse=1 停在段终点 (vt=T7)。
 * 装完 is_moving=0, 待预算到来再动。同时按本段规划加速度重算手轮律的 dv/dstep/n_lim,
 * n 按换段前的实际速度重新量化 (G00/G01 换段不产生速度台阶)。 */
static void rt_hwsim_load(int64_t idx, int reverse)
{
    HwSimRt_t *W = &g_hwsim;
    const HwSimHist_t *e = &W->hist[idx % HWSIM_HIST_N];
    Interpolator_t *I = &g_interpolator;
    double v_prev = (double)W->n * W->dv;      /* 换段前的实际速度 mm/s */
    int k;

    for (k = 0; k < AXIS_NUM; k++) {
        I->start_pos[k]  = e->start_pos[k];
        I->target_pos[k] = e->target_pos[k];
        I->dir_vec[k]    = e->dir_vec[k];
    }
    I->total_distance = e->total_distance;
    I->T1 = e->T[0]; I->T2 = e->T[1]; I->T3 = e->T[2]; I->T4 = e->T[3];
    I->T5 = e->T[4]; I->T6 = e->T[5]; I->T7 = e->T[6];
    I->v0 = e->v[0]; I->v1 = e->v[1]; I->v2 = e->v[2]; I->v3 = e->v[3];
    I->v4 = e->v[4]; I->v5 = e->v[5]; I->v6 = e->v[6];
    I->s0 = e->s[0]; I->s1 = e->s[1]; I->s2 = e->s[2]; I->s3 = e->s[3];
    I->s4 = e->s[4]; I->s5 = e->s[5]; I->s6 = e->s[6];
    I->j1 = e->j1; I->a2 = e->a2; I->j3 = e->j3;
    I->j5 = e->j5; I->a6 = e->a6; I->j7 = e->j7;
    I->v_end = e->v_end;
    I->acc   = e->acc * 1.0e-6;               /* mm/s^2 → mm/ms^2 (插补器内部单位) */
    I->current_seg_id_rt            = e->seg_id;
    I->current_motion_type_rt       = e->motion_type;
    I->current_seg_is_exact_stop_rt = e->is_exact_stop;
    I->current_seg_flags_rt         = 0;

    /* WCS/倾斜镜像同步 (与前向消费环装段处同款, g_coord_mgr 这些字段 RT 单写者) */
    g_coord_mgr.current_coord = e->active_wcs;
    for (k = 0; k < AXIS_NUM; k++) g_coord_mgr.active_offset[k] = e->wcs_offset_snap[k];
    g_coord_mgr.active_tilt = e->is_tilt_active;
    for (k = 0; k < 9; k++) g_coord_mgr.active_tilt_rot[k] = e->wcs_rot_snap[k];

    {
        double frac = I->mpg_accel_frac;
        double a_eff, n_lim_f, nq_f;
        int nq;
        if (frac < 0.05) frac = 0.05;
        else if (frac > 1.0) frac = 1.0;
        a_eff = e->acc * frac;
        if (!(a_eff > 0.0)) a_eff = 1.0;      /* mm/s^2 下限, dv 恒为正 */
        W->dv = a_eff * 0.001;
        W->dstep = W->dv * 0.001;
        n_lim_f = W->max_speed_mm_s / W->dv;
        if (!(n_lim_f >= 1.0)) n_lim_f = 1.0;
        W->n_lim = (int)n_lim_f;
        nq_f = v_prev / W->dv + ((v_prev >= 0.0) ? 0.5 : -0.5);
        nq = (int)nq_f;
        if (nq > W->n_lim) nq = W->n_lim;
        else if (nq < -W->n_lim) nq = -W->n_lim;
        W->n = nq;
    }

    if (reverse) {
        I->virtual_time_ms = e->T[6];
        I->current_phase = 7;
        I->phase_T_curr  = e->T[5];
        I->phase_T_next  = e->T[6];
        for (k = 0; k < AXIS_NUM; k++) I->current_pos[k] = e->target_pos[k];
        W->v_prof = e->v_end;
    } else {
        I->virtual_time_ms = 0.0;
        I->current_phase = 1;
        I->phase_T_curr  = 0.0;
        I->phase_T_next  = e->T[0];
        for (k = 0; k < AXIS_NUM; k++) I->current_pos[k] = e->start_pos[k];
        W->v_prof = e->v[0];
    }
    I->v_current = 0.0;
    I->is_moving = 0;
    W->cur = idx;
    W->cross_dir = 0;
}

/* @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: 整段拷贝 (~1KB, 与前向消费环同款) + 原子读写, NO BLOCKING / NO MATH.H / NO PRINTF / NO MALLOC.
 * 从队列取下一段并记录、装入 (正向)。返回 0 = 已装入; -1 = 暂无可走段 (队列为空或规划
 * 未释放)。parser 已在末尾停放而队列已空 → 已到路径末端, 前进需求钳在当前位置。 */
static int rt_hwsim_take_queue(void)
{
    HwSimRt_t *W = &g_hwsim;

    for (int guard = 0; guard < 8; guard++) {
        int head = atomic_load_explicit(&g_cmd_queue.write_head, memory_order_acquire);
        int tail = atomic_load_explicit(&g_cmd_queue.read_tail, memory_order_acquire);
        if (head == tail) {
            if (g_parser_ctrl.hw_park) {
                W->target = W->path_pos;
                W->rt_flags |= HWSIM_FLAG_AT_END;   /* 已到路径末端 (状态位, 不发事件) */
            }
            return -1;
        }
        TrajectorySegment_t *slot = &g_cmd_queue.buffer[tail];
        if (atomic_load_explicit(&slot->is_ready, memory_order_acquire) != 1) return -1;
        TrajectorySegment_t seg = *slot;      /* 整段拷出, 与前向消费环同款 */
        atomic_store_explicit(&g_cmd_queue.read_tail, (tail + 1) % QUEUE_SIZE,
                              memory_order_release);
        if (seg.cmd_type == CMD_TYPE_MCODE) continue;   /* 防御: 模拟中 M 段不入队, 出现即丢弃 */
        rt_hwsim_record(&seg);
        W->rt_flags &= ~(uint32_t)HWSIM_FLAG_AT_END;
        rt_hwsim_load(W->rec - 1, 0);
        return 0;
    }
    return -1;
}

/* @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: 内部调用 load/take_queue + 常量串 EventLogger_Push, NO BLOCKING / NO MATH.H / NO PRINTF / NO MALLOC.
 * 静止时按预算方向备好下一段。返回 0 = 可以走, -1 = 无段可走。
 *   段中 (0 < vt < T7): 两个方向都可直接走
 *   停在段起点: 前进走本段; 倒退取历史里的前一条 (cur-1), 到地面则停
 *   停在段终点: 倒退走本段; 前进取下一条 (历史重做, 否则队列)
 * 端点判定不能只看虚拟时间: 零时长段 (如停在原地的 G01 X0) vt==0==T7, 起点终点同值,
 * 必须结合 cross_dir (最近一次走完端点的方向) 区分 "刚装入/倒退回到起点" 与 "正向走到终点"。 */
static int rt_hwsim_ensure(int forward)
{
    HwSimRt_t *W = &g_hwsim;
    Interpolator_t *I = &g_interpolator;
    double vt = I->virtual_time_ms;

    if (W->cur >= 0 && vt > 0.0 && vt < I->T7) return 0;

    if (forward) {
        if (W->cur >= 0 && vt <= 0.0 && W->cross_dir != 1) return 0;
        if (W->cur >= 0 && W->cur + 1 < W->rec) {
            rt_hwsim_load(W->cur + 1, 0);
            return 0;
        }
        return rt_hwsim_take_queue();
    }

    if (W->cur >= 0 && vt >= I->T7 && W->cross_dir != 2) return 0;
    {
        int64_t floor = W->rec - HWSIM_HIST_N;
        if (floor < 0) floor = 0;
        if (W->cur > floor) {
            rt_hwsim_load(W->cur - 1, 1);
            W->floor_evt = 0;
            return 0;
        }
    }
    W->target = W->path_pos;
    if (!W->floor_evt) {
        W->floor_evt = 1;
        EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, HWSIM_EV_FLOOR, 0,
                         "hwsim at start of reversible path");
    }
    return -1;
}

/* @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: 仅四则运算 + 比较; 除数均有下限, NO BLOCKING / NO MATH.H / NO PRINTF / NO MALLOC.
 * 手轮追目标律: 按路径误差决定本周期的带符号时间比例 (未乘 time_scale)。
 *   gate != 0 (进给保持 / 报警 / 会话收尾): 目标钉到制动点, 此后按律自然减速。
 *   limit_en: 本周期目标不超过 limit (下一段未就绪时限制在本段终点), 不改 W->target。
 * 返回值单位: ms 虚拟时间 / ms 周期, 范围 [-1, 1]。 */
static double rt_hwsim_law(int gate, int limit_en, double limit)
{
    HwSimRt_t *W = &g_hwsim;
    int n = W->n;
    int an = (n < 0) ? -n : n;

    if (gate) {
        if (!W->gate_latched) {
            W->gate_latched = 1;
            if (n == 0) {
                W->target = W->path_pos;
            } else {
                /* 制动总距离 n(n-1)/2·dstep (与 rt_mpg_step 步骤 8 同款) */
                double d_dec = 0.5 * (double)an * ((double)an - 1.0) * W->dstep;
                double err0  = W->target - W->path_pos;
                double aerr0 = (err0 < 0.0) ? -err0 : err0;
                if (!((err0 > 0.0) == (n > 0) && aerr0 <= d_dec))
                    W->target = W->path_pos + ((n > 0) ? d_dec : -d_dec);
            }
        }
    } else {
        W->gate_latched = 0;
    }

    double tgt = W->target;
    if (limit_en && tgt > limit) tgt = limit;
    double err = tgt - W->path_pos;
    double ae  = (err < 0.0) ? -err : err;

    /* 规划速度对律自身状态的钳制: n 不得超过规划速度能兑现的档数 */
    int n_cap = 0;
    if (W->v_prof > HWSIM_VPROF_EPS && W->dv > 1e-12) {
        double c = (W->v_prof * 1000.0) / W->dv;
        n_cap = (int)c;
        if (n_cap > W->n_lim) n_cap = W->n_lim;
    }
    if (n > n_cap) n = n_cap;
    else if (n < -n_cap) n = -n_cap;
    an = (n < 0) ? -n : n;

    int sgn_n = (n > 0) - (n < 0);
    int sgn_e = (err > 0.0) - (err < 0.0);
    int nnew;
    if (n != 0 && ((err > 0.0) != (n > 0))) {
        nnew = n - sgn_n;       /* 反向指令: 先减速过 0 */
    } else if (ae <= 0.5 * (double)an * ((double)an + 1.0) * W->dstep) {
        nnew = n - sgn_n;       /* 减速 */
    } else if (ae <= 0.5 * (double)(an + 1) * ((double)an + 2.0) * W->dstep) {
        nnew = n;               /* 保持 */
    } else {
        nnew = n + sgn_e;       /* 加速 */
        int anl = (nnew < 0) ? -nnew : nnew;
        if (anl > W->n_lim) nnew = (nnew > 0) ? W->n_lim : -W->n_lim;
    }

    int sgn_d = (nnew > 0) - (nnew < 0);
    int annew = (nnew < 0) ? -nnew : nnew;
    double ratio;
    if (annew > n_cap) {
        /* 需求超过规划可兑现速度: 跟规划剖面走 (含从静止起步: n_cap=0) */
        nnew = (sgn_d > 0) ? n_cap : -n_cap;
        ratio = (double)sgn_d;
        W->rt_flags |= HWSIM_FLAG_CAPPED;
    } else {
        W->rt_flags &= ~(uint32_t)HWSIM_FLAG_CAPPED;
        ratio = (nnew == 0) ? 0.0
              : ((double)nnew * W->dv * 0.001) / W->v_prof;
             /* annew <= n_cap 且 nnew != 0 ⇒ v_prof > dv/1000, 比例 <= 1 */
    }
    /* 末段细爬: 律已静止而剩余不足一格 → 小数比例精确走完 (无位置跳变)。
     * 规划速度已趋近 0 (段起点/终点) 时无法按比例细爬, 改走满一步: 从静止起步时 S 曲线
     * 每毫秒位移极小, 不会过冲; 到段尾则正好越过边界 — 否则会停在离终点 1e-11mm 处
     * 永远"没走完", 解析器等不到队列排空。 */
    if (nnew == 0 && !gate && ae > 0.0 && ae <= W->dstep) {
        ratio = (W->v_prof > HWSIM_VPROF_EPS) ? (err / W->v_prof)
                                             : ((err > 0.0) ? 1.0 : -1.0);
        if (ratio > 1.0) ratio = 1.0;
        else if (ratio < -1.0) ratio = -1.0;
    }
    W->n = nnew;
    return ratio;
}

/* @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: 每次迭代一次 rt_scurve_eval (解析式四则运算), 迭代有上限,
 *   NO BLOCKING / NO MATH.H / NO PRINTF / NO MALLOC.
 * 按带符号预算沿路径遍历: budget > 0 前进 (虚拟时间增大), < 0 倒退 (虚拟时间减小)。
 * 所有段 (含微段) 都走解析式, 不做位置跳变。段中停下时 is_moving 保持 1 (段在进行中)。 */
static void rt_hwsim_traverse(double budget, double scale)
{
    HwSimRt_t *W = &g_hwsim;
    Interpolator_t *I = &g_interpolator;

    for (int iter = 0; iter < HWSIM_ITER_CAP; iter++) {
        if (!(budget > 1e-12) && !(budget < -1e-12)) break;
        if (!I->is_moving && rt_hwsim_ensure(budget > 0.0) != 0) break;
        W->move_dir = (budget > 0.0) ? 1 : -1;
        double vt = I->virtual_time_ms;
        double vprof = 0.0, s = 0.0;
        int cross = 0;
        if (budget > 0.0) {
            double rem = I->T7 - vt;
            if (budget < rem) {
                I->virtual_time_ms = vt + budget;
                budget = 0.0;
            } else {
                I->virtual_time_ms = I->T7;
                budget -= rem;
                cross = 1;
            }
            rt_scurve_eval(0, scale, &vprof, &s);
        } else {
            if (-budget < vt) {
                I->virtual_time_ms = vt + budget;
                budget = 0.0;
            } else {
                I->virtual_time_ms = 0.0;
                budget += vt;
                cross = 2;
            }
            rt_scurve_eval(1, scale, &vprof, &s);
        }
        I->is_moving = cross ? 0 : 1;
        if (cross) W->cross_dir = (uint8_t)cross;   /* 1 = 正向到终点, 2 = 倒退到起点 */
        I->v_current = vprof * scale;
        W->v_prof    = vprof;
        W->path_pos  = W->hist[W->cur % HWSIM_HIST_N].path_off + s;
    }
    if (W->move_dir == 0) I->v_current = 0.0;
}

/* @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: 一次 seqlock 单次尝试读 + 四则运算 + 常量串 EventLogger_Push,
 *   NO BLOCKING / NO MATH.H / NO PRINTF / NO MALLOC / NO SPIN.
 * @Thread-Safety: g_parser_ctrl.hw_verify/hw_park/is_running 为非实时写的 int (与 rt_mpg_step
 *   读 is_running 同模式); g_hwsim 配置字段非实时写、RT 读。
 * 手轮模拟每周期入口。模式位未置且无会话意图时立即返回 0。
 * 返回 1 = 本周期有段装入或位置推进 (调用方据此放行轨迹落盘)。 */
static int rt_hwsim_step(void)
{
    HwSimRt_t *W = &g_hwsim;
    Interpolator_t *I = &g_interpolator;
    int want = (g_parser_ctrl.hw_verify != 0 && g_parser_ctrl.is_running != 0);
    int on   = (I->mode_flags & SMC_MODE_HW_VERIFY) != 0;

    if (want && !on) {
        rt_hwsim_reset();
        I->mode_flags |= SMC_MODE_HW_VERIFY;
        on = 1;
        I->is_moving = 0;
        I->is_waiting_mcode = 0;
        W->rt_state = HWSIM_STATE_WAITING;
        EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, HWSIM_EV_START, 0,
                         "hwsim session start");
    }
    if (!on) return 0;

    int alarm = (atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire) != 0
                 || overtravel_locked());
    int ending = !want;
    if (ending) W->rt_state = HWSIM_STATE_ENDING;

    /* 1. 读手轮: 基线每周期无条件更新 — 闸门/收尾期间转动的格数被吞, 无积压 */
    int32_t d = 0;
    int enabled = W->enabled_prev;
    {
        MpgShared_t s;
        if (mpg_shared_try_read(&s) == 0) {
            if (!W->wheel_seen || s.epoch != W->epoch_seen) {
                W->wheel_old = s.wheel_counts;
                W->wheel_seen = 1;
                W->epoch_seen = s.epoch;
            }
            d = s.wheel_counts - W->wheel_old;
            W->wheel_old = s.wheel_counts;
            W->scale_mm = s.scale_mm;
            W->vel_mode = s.vel_mode;
            enabled = (s.enabled != 0);
        }
    }
    W->enabled_prev = (uint8_t)(enabled ? 1 : 0);

    /* 2. 自动前进/后退租约 (界面每 80ms 续租; 断线 500ms 后自停) */
    {
        uint32_t seq = atomic_load_explicit(&W->auto_seq, memory_order_acquire);
        if (seq != W->auto_seq_seen) {
            W->auto_seq_seen = seq;
            W->auto_lease_ms = HWSIM_AUTO_LEASE_MS;
        } else if (W->auto_lease_ms > 0) {
            W->auto_lease_ms--;
        }
    }

    /* 3. 闸门: 报警/越程、会话收尾、进给保持、回零/抬升/点动 — 期间不吃新格数 */
    int gate = (alarm || ending || I->pause_request || I->hold_state != HOLD_NORMAL
                || I->homing_state != 0 || I->safe_lift_state != 0
                || atomic_load_explicit(&I->jog_active_req, memory_order_acquire) != 0);

    /* 可倒退范围的地面 = 历史环最老可用段的起点 (会话起点 = 0) */
    double floor_pos = 0.0;
    if (W->rec > HWSIM_HIST_N) floor_pos = W->hist[W->rec % HWSIM_HIST_N].path_off;

    /* 4. 新行程只进无闸门期 */
    if (!gate) {
        if (enabled && d != 0) {
            W->target += (double)d * W->scale_mm;
            W->detents_total += d;
            /* 速度模式 (档案 [mpg] vel_mode=1, 与点动同语义): 超前量不超过制动距离,
             * 转得比机器跟得上更快的格数丢弃, 不积压 */
            if (W->vel_mode) {
                double stop = 0.5 * (double)W->n_lim * ((double)W->n_lim + 1.0) * W->dstep;
                double lead = W->target - W->path_pos;
                if (lead > stop) W->target = W->path_pos + stop;
                else if (lead < -stop) W->target = W->path_pos - stop;
            }
        }
        /* 自动前进/后退 (界面虚拟手轮"按住"): 目标不积分, 每周期重设为
         *   当前位置 + 方向 × (有效速度的制动距离 + 余量)
         * 有效速度 = min(自动速度, 当前规划速度)。松手后最多再走一个制动距离;
         * 路径规划速度低时 (微段 ~1mm/s) 也不会积压行程 — 否则松手或反向后机器
         * 还会按积压继续走。除数 dv 在装段时有下限, 恒为正。 */
        if (W->auto_lease_ms > 0 && W->auto_dir != 0) {
            double n_a = W->auto_speed_mm_s / W->dv;
            double n_c = 0.0;
            double lead;
            if (n_a > (double)W->n_lim) n_a = (double)W->n_lim;
            if (W->v_prof > HWSIM_VPROF_EPS) n_c = (W->v_prof * 1000.0) / W->dv;
            if (n_c > n_a) n_c = n_a;
            lead = 0.5 * n_c * (n_c + 1.0) * W->dstep + 3.0 * W->dstep;
            W->target = W->path_pos + ((W->auto_dir == 1) ? lead : -lead);
        }
        /* 目标不越过地面; 机器回到地面后补报一次到地面事件 */
        if (W->target < floor_pos) {
            W->target = floor_pos;
            W->floor_dem = 1;
        }
    }

    /* 4b. 下一段尚未就绪 (规划未释放) 时, 本周期把律的目标限制在本段终点: 律提前减速,
     *    到边界正好停稳, 而不是带着速度撞在未释放段的边界上。只限制本周期, 不改
     *    W->target — 下一段就绪后原有行程继续有效 (格数不丢)。 */
    int limit_en = 0;
    double limit = 0.0;
    if (!gate && W->cur >= 0 && I->is_moving && W->target > W->path_pos) {
        int ready;
        if (W->cur + 1 < W->rec) {
            ready = 1;
        } else {
            int head = atomic_load_explicit(&g_cmd_queue.write_head, memory_order_acquire);
            int tail = atomic_load_explicit(&g_cmd_queue.read_tail, memory_order_acquire);
            ready = (head != tail)
                    && (atomic_load_explicit(&g_cmd_queue.buffer[tail].is_ready,
                                             memory_order_acquire) == 1);
        }
        if (!ready) {
            const HwSimHist_t *e = &W->hist[W->cur % HWSIM_HIST_N];
            limit_en = 1;
            limit = e->path_off + e->total_distance;
        }
    }

    /* 5. 时间比例 (含进给保持的 time_scale); 报警/越程: 立即冻结并丢弃剩余行程 */
    double ts = I->time_scale;
    if (ts > 1.0) ts = 1.0;
    else if (ts < 0.0) ts = 0.0;
    double scale = 0.0;
    if (alarm) {
        W->n = 0;
        W->target = W->path_pos;
        W->gate_latched = 0;
        W->auto_lease_ms = 0;
        I->is_moving = 0;
    } else {
        scale = rt_hwsim_law(gate, limit_en, limit) * ts;
    }

    /* 6. 遍历 */
    int64_t cur0 = W->cur;
    W->move_dir = 0;
    rt_hwsim_traverse(scale, scale);

    if (!ending) {
        if (W->move_dir > 0) {
            W->rt_state = HWSIM_STATE_FORWARD;
            W->floor_evt = 0;
            W->floor_dem = 0;
        } else if (W->move_dir < 0) {
            W->rt_state = HWSIM_STATE_REVERSE;
            W->rt_flags &= ~(uint32_t)HWSIM_FLAG_AT_END;
            W->floor_dem = 1;        /* 倒退途中: 回到地面后补报一次到地面事件 */
        } else {
            W->rt_state = HWSIM_STATE_WAITING;
            /* 已回到地面 (倒退到此, 或向后需求被地面钳住): 报一次事件, 离开地面前不重复 */
            if (W->floor_dem && W->path_pos <= floor_pos + 1e-9) {
                W->floor_dem = 0;
                if (!W->floor_evt) {
                    W->floor_evt = 1;
                    EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, HWSIM_EV_FLOOR, 0,
                                     "hwsim at start of reversible path");
                }
            }
        }
    }

    /* 7. 收尾 (自然结束路径): 会话已结束 + 解析器已退出 + 律已静止 + 队列为空。
     * 不把"清队列待办 / 报警"算作满足条件: 那两条路径各自的安全点会直接调
     * rt_hwsim_force_off (且同样等解析器退出)。这样 SimActive 清零严格意味着
     * 解析器已停、队列已清, 之后可以立即重新开始。 */
    if (ending) {
        int rest = (W->n == 0 && W->move_dir == 0);
        int qempty = (atomic_load_explicit(&g_cmd_queue.write_head, memory_order_acquire)
                      == atomic_load_explicit(&g_cmd_queue.read_tail, memory_order_acquire));
        if (rest && qempty && g_parser_ctrl.is_running == 0) rt_hwsim_force_off();
    }

    return (W->move_dir != 0 || W->cur != cur0) ? 1 : 0;
}

/* ====================================================================
 * 逐轴伺服状态机辅助 (2026-11-27) — RT 内联
 * @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: 仅整数运算 + 字段赋值 + 常量串 EventLogger_Push。
 *          NO BLOCKING / NO MATH.H / NO PRINTF / NO MALLOC。
 * ==================================================================== */

/* 轴内全部从站的 CiA402 状态 (掩码后) 是否都等于 state */
static inline int rt_axis_all_sw(const AxisCtrl_t *ax, uint16_t state)
{
    for (int s = 0; s < ax->slave_count; s++) {
        if ((ax->status_word[s] & SW_MASK) != state) return 0;
    }
    return ax->slave_count > 0;
}

/* 把指令位锚定到主驱实际位置 (与各握手步入口的锚定同式, 保证 PDO 输出连续) */
/* @Context: 1 ms RT. Compare against permanent calibration even after a
 * restart. The secondary hold trim is output-only, never part of this test. */
static inline int64_t rt_feedback(const AxisCtrl_t *a, int s)
{
    return (int64_t)axis_pdo_read_pos(a->slave_ids[s])-a->home_offset[s]-a->homing_shift[s];
}

/* @Context: RT. Validate the entire pair before sending either control word.
 * A signed counter boundary is ambiguous without drive-specific wrap semantics. */
static inline int rt_enable_positions(int i, int capture, int32_t target[])
{
    AxisCtrl_t *a=&g_axis[i];
    int64_t master=rt_feedback(a,0);
    if(master<INT32_MIN || master>INT32_MAX) return 0;
    for(int s=0;s<a->slave_count;s++){
        int32_t actual=axis_pdo_read_pos(a->slave_ids[s]);
        if(capture) a->enable_hold[s]=actual;
        target[s]=a->enable_hold[s];
        int64_t drift=(int64_t)actual-target[s];
        if(drift>FOLLOW_ERR_MAX_PULSE || drift<-(int64_t)FOLLOW_ERR_MAX_PULSE) return 0;
        int64_t pos=rt_feedback(a,s);
        if(pos<INT32_MIN || pos>INT32_MAX) return 0;
        if(a->ref_type==1 && atomic_load_explicit(&a->referenced,memory_order_acquire)){
            double x=(double)pos/a->pulse_per_unit;
            double margin=a->axis_type==1?10.0:20.0;
            if(!a->enable_soft_limit || !(x>=a->soft_limit_neg-margin &&
                                        x<=a->soft_limit_pos+margin)) return 0;
        }
        if(s){
            int64_t delta=pos-master;
            int tol=axis_skew_limit(a,g_homing_cfg.axis[i].gantry_align_tol_pulse);
            if(tol<0 || delta>tol || delta<-(int64_t)tol) return 0;
            if(capture) a->standby_trim=(int32_t)delta;
        }
        if(a->ref_type==1 && a->ref_calibrated &&
           !axis_span_fits(a,(int64_t)a->home_offset[s]+a->homing_shift[s]+(s?a->standby_trim:0)))
            return 0;
    }
    return 1;
}

/* @Context: RT. Stage all physical targets in 64 bits. No partial pair writes. */
static inline int rt_motion_targets(AxisCtrl_t *a, int32_t target[])
{
    double p=a->current_cmd_pos*a->pulse_per_unit;
    if(!(p>=INT32_MIN && p<=INT32_MAX)) return 0;
    int64_t logical=(int64_t)(p>=0?p+0.5:p-0.5);
    for(int s=0;s<a->slave_count;s++){
        int64_t raw=logical+a->home_offset[s]+a->homing_shift[s]+(s?a->standby_trim:0);
        if(raw<INT32_MIN || raw>INT32_MAX) return 0;
        int64_t gap=raw-axis_pdo_read_pos(a->slave_ids[s]);
        if(gap>INT32_MAX || gap<-(int64_t)INT32_MAX) return 0;
        target[s]=(int32_t)raw;
    }
    return 1;
}

/* @Context: RT. A reset starts a new handshake and must pass the same checks. */
static inline void rt_position_latch(int i)
{
    AxisCtrl_t *a=&g_axis[i];
    a->cia_step=5;
    a->cia_step_delay=0;
    a->servo_state=SERVO_FAULT_LATCHED;
    atomic_store_explicit(&a->position_blocked,1,memory_order_release);
    if(a->ref_type==1) atomic_store_explicit(&a->referenced,0,memory_order_release);
    atomic_store_explicit(&g_sys_alarm_state,1,memory_order_release);
    EventLogger_Push(SEVERITY_ALARM,SOURCE_DRIVE,0x0057,i,
                     "position invalid or gantry skew: enable inhibited");
}

static inline void rt_axis_anchor_cmd(AxisCtrl_t *ax)
{
    int64_t raw = rt_feedback(ax,0);
    double ppu = ax->pulse_per_unit;
    ax->current_cmd_pos = (ppu > 1e-6) ? (double)raw / ppu : 0.0;
}

/* 握手停留计时: 输出生效 (全局 OP / sim) 后每周期 +1, 超过 SERVO_ENABLE_TIMEOUT_MS 返回 1 */
static inline int rt_servo_enable_timed_out(AxisCtrl_t *ax)
{
    if (!(g_sim_mode || inOP)) return 0;
    if (ax->enable_wait_ms < 0x7FFFFFFF) ax->enable_wait_ms++;
    return ax->enable_wait_ms > SERVO_ENABLE_TIMEOUT_MS;
}

/* 故障检出入口: 记录阶段/步骤/从站/状态字, 转 case 4 取证并通知诊断线程读故障码。
 * 系统报警由调用方决定 (运行期故障置, 上电握手故障不置: 否则健康轴也被锁死)。 */
static void rt_servo_fault_enter(int i, int stage, int sub)
{
    AxisCtrl_t *ax = &g_axis[i];
    ax->fault_step  = (uint8_t)ax->cia_step;
    ax->fault_stage = (uint8_t)stage;
    ax->fault_slave = (int8_t)sub;
    ax->fault_sw    = (sub >= 0 && sub < MAX_SLAVES_PER_AXIS) ? ax->status_word[sub]
                                                              : ax->status_word[0];
    ax->servo_state = SERVO_FAULT_PROBE;
    ax->fault_seen  = 1;
    atomic_store_explicit(&ax->fault_probe_done, 0, memory_order_release);
    atomic_fetch_add_explicit(&ax->fault_seq, 1, memory_order_release);
    EventLogger_Push(SEVERITY_WARN, SOURCE_DRIVE, 0x0002, i,
                     (stage == SERVO_FAULT_STAGE_RUN) ? "drive fault detected (runtime)"
                                                       : "drive fault detected (enable handshake)");
    ax->cia_step          = 4;
    ax->cia_step_delay    = 0;
    ax->_follow_err_timer = 0;
}

/* 握手停留超时: 驱动器未到位且无故障位, 锁存为"使能超时"故障, 等 System.Reset */
static void rt_servo_timeout_latch(int i)
{
    AxisCtrl_t *ax = &g_axis[i];
    ax->fault_step  = (uint8_t)ax->cia_step;
    ax->servo_state = SERVO_FAULT_LATCHED;
    ax->fault_stage = SERVO_FAULT_STAGE_TIMEOUT;
    ax->fault_slave = -1;
    ax->fault_sw    = ax->status_word[0];
    atomic_fetch_add_explicit(&ax->fault_seq, 1, memory_order_release);
    EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x000E,
                     ((int)ax->fault_step << 8) | i, "servo enable timeout, Reset required");
    ax->cia_step       = 5;
    ax->cia_step_delay = 0;
}

/* 每轴都已到终态 (就绪或锁存) 且总线无故障: 报警复位可执行的门 */
static inline int rt_servo_settled(void)
{
    uint32_t cfg = atomic_load_explicit(&g_servo_config_mask, memory_order_relaxed);
    uint32_t rdy = atomic_load_explicit(&g_servo_ready_mask, memory_order_relaxed);
    uint32_t lt  = atomic_load_explicit(&g_servo_latched_mask, memory_order_relaxed);
    return cfg != 0 && ((rdy | lt) == cfg)
        && atomic_load_explicit(&g_servo_bus_fault, memory_order_relaxed) == 0;
}

/* idx 轴是否 Operation enabled (idx 越界或未指定 = -1 时要求全轴就绪) */
static inline int rt_servo_axis_ready(int idx)
{
    if (idx < 0 || idx >= AXIS_NUM) return g_all_axis_op_ready;
    return (int)((atomic_load_explicit(&g_servo_ready_mask, memory_order_relaxed) >> idx) & 1u);
}

/* 总线故障锁存: wkc 连续 SERVO_WKC_FAULT_MS 周期不符, 各站状态字不可信 */
static void rt_servo_bus_fault_latch(void)
{
    int wk = wkc;
    gl10_invalidate();
    atomic_store_explicit(&g_servo_bus_fault, 1, memory_order_release);
    atomic_fetch_add_explicit(&g_servo_bus_fault_seq, 1, memory_order_release);
    atomic_store_explicit(&g_sys_alarm_state, 1, memory_order_release);
    rt_jog_abort("jog aborted: EtherCAT bus fault");
    /* value = (期望 wkc << 16) | 实际 wkc; 实际为 0xFFFF 表示本周期没有帧返回 */
    EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x0050,
                     ((expectedWKC & 0xFFFF) << 16) | (wk & 0xFFFF),
                     "EtherCAT wkc lost, outputs held, Reset required");
}

/************************ 实时控制线程（核心！1ms周期，五轴同周期控制） ************************/
OSAL_THREAD_FUNC_RT ecat_thread_rt(void *arg)
{
    ec_timet ts;
    int ht;
    static int64_t toff = 0;
    uint16 sw = 0;

    dorun=0;
    while (!mappingdone) osal_usleep(100);
    osal_get_monotonic_time(&ts);

    // ============================================================
    // 调度策略: 硬件模式 = SCHED_FIFO 99 + 锁 Core 3 (硬实时)
    //           仿真模式 = SCHED_OTHER + 不锁核 (避免饿死同核线程)
    // 仿真模式若保留 SCHED_FIFO 99, 主循环空转 (ecat_core.c:250)
    // 会以最高优先级独占 Core 3, 把同核的 parser/chk/BSpline 线程
    // 饿死, 在 WSL2 等核心数受限的环境下进一步触发 OS 卡死。
    // ============================================================
    if (g_sim_mode) {
        struct sched_param sp_sim = {.sched_priority = 0};
        sched_setscheduler(0, SCHED_OTHER, &sp_sim);
        rt_log("[RT] 仿真模式: 已降级 SCHED_OTHER, 不锁 CPU 亲和性");
    } else {
        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        CPU_SET(3, &cpuset);
        pthread_setaffinity_np(pthread_self(), sizeof(cpuset), &cpuset);

        struct sched_param sp = {.sched_priority = 99};
        pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

        struct sched_param param;
        param.sched_priority = 99;
        sched_setscheduler(0, SCHED_FIFO, &param);
        rt_log("[RT] 已设置FIFO调度，优先级99");
    }

    osal_get_monotonic_time(&ts);
    ht = (ts.tv_nsec / 1000000) + 1;
    ts.tv_nsec = ht * 1000000;
    if (!g_sim_mode) ecx_send_processdata(&ctx);
    rt_log("[RT] 初始化完成，等待dorun启动");

    while (1)
    {
        /* SMC_Close 已关网卡: 退出主循环 (此前线程会继续对已关闭的 ctx 发过程数据帧) */
        if (atomic_load_explicit(&g_rt_exit, memory_order_acquire)) break;

        // ================================================================
        // 仿真模式节流 (避免 tight loop 饿死 I/O 线程):
        //   默认 500us = 节流到 wall-clock ≈ 0.5× 实时 (5000 cycles ≈ 2.5s/5mm G01)
        //   SIM_RT_SLEEP_US=0    = 真正 tight loop (超光速, 验证场景慎用)
        //   SIM_RT_SLEEP_US=1000 = 严格匹配 1ms cycletime (真实节拍)
        //
        // 问题背景: 此前 sim 模式 cycle 末有 osal_usleep(10000) (10ms 周期),
        // RT 线程实际 wall-clock = 10ms/cycle, 38 段队列 × 5000 cycles × 10ms
        // = 31 分钟, 远超 30s 安全停超时, 造成 "Q:N 始终清不完"。
        //
        // 修复: cycle 内由 SIM_RT_SLEEP_US 节流 (默认 500us), cycle 末 sim 模式
        //       不再额外 sleep, wall-clock ≈ 0.5ms/cycle, 38 段 × 2.5s = 95s
        //       (仍可能超 30s 超时, 但比 31 分钟好; 验证推荐 SIM_RT_SLEEP_US=100)
        // ================================================================
        if (g_sim_mode) {
            static int sim_sleep_us = -1;
            if (sim_sleep_us < 0) {
                const char *env = getenv("SIM_RT_SLEEP_US");
                sim_sleep_us = env ? atoi(env) : 500;
                rt_log("[RT] 仿真节流: SIM_RT_SLEEP_US=%d us (来源: %s)",
                       sim_sleep_us, env ? "环境变量" : "默认值");
            }
            if (sim_sleep_us > 0) osal_usleep(sim_sleep_us);
            // sim_sleep_us == 0: 真正 tight loop (用户显式要求超光速)
        } else {
            add_time_ns(&ts, cycletime + toff);
            osal_monotonic_sleep(&ts);
        }

        if(dorun == 1){
            cycle++;

            // ---- 仿真模式: 全局周期计数 (sim_drive_step_axis 用此去重) ----
            // CLAUDE.md 红线 #3 的最小例外: 仅一行原子递增, 不引入分支逻辑
            if (g_sim_mode) {
                atomic_fetch_add_explicit(&g_sim_rt_cycle, 1, memory_order_relaxed);
            }

            // ---- 仿真模式: 跳过真实 EtherCAT 收发 ----
            int bus_live = 1;   /* 本周期过程数据可信 (sim 恒为 1, 限位仿真适配器不使用) */
            if (g_sim_mode) {
                wkc = expectedWKC > 0 ? expectedWKC : 1;
                // 跳过 ec_sync (无物理 DC 时钟)
            } else {
                wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
                /* 过程数据可信度与总线故障锁存同口径: 连续坏帧 < SERVO_WKC_FAULT_MS 时沿用
                 * 上帧数据, 达到即判不可信。GL10 发布与限位消费共用 — 坏帧时原始 IOmap 读到的
                 * 就是上帧, GL10 若按单帧失效则两种限位来源口径不一。 */
                int bad_ms = atomic_load_explicit(&g_wkc_bad_ms, memory_order_relaxed) + (wkc != expectedWKC);
                bus_live = inOP && expectedWKC > 0 && bad_ms < SERVO_WKC_FAULT_MS &&
                           !atomic_load_explicit(&g_servo_bus_fault, memory_order_relaxed);
                gl10_publish_cycle(bus_live,
                                   (uint64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000);
            }

            /* ---- EtherCAT 工作计数监控 (2026-11-27) ----
             * expectedWKC 此前只计算不比较: 丢帧或从站掉 OP 时 RT 读到的是残留输入,
             * 状态机照跑且无报警。这里累计 wkc 不符的连续周期数, 全局 OP 后连续
             * SERVO_WKC_FAULT_MS 周期不符即在下方轴循环前锁存总线故障。
             * @Danger: 1 次整数比较 + relaxed atomic store。 */
            if (!g_sim_mode) {
                if (inOP && wkc != expectedWKC) {
                    int b = atomic_load_explicit(&g_wkc_bad_ms, memory_order_relaxed);
                    if (b < 0x7FFF) atomic_store_explicit(&g_wkc_bad_ms, b + 1, memory_order_relaxed);
                } else {
                    atomic_store_explicit(&g_wkc_bad_ms, 0, memory_order_relaxed);
                }
            }

            static int is_first_run=1;
            int fresh_positions=g_sim_mode || (inOP && expectedWKC>0 && wkc==expectedWKC && bus_live);
            if(is_first_run && fresh_positions){
                for(int i=0;i<AXIS_NUM;i++){
                    for(int s=0;s<g_axis[i].slave_count;s++){
                        int slave_id=g_axis[i].slave_ids[s];
                        /* 参考点 (2026-12-03): 绝对式已标定轴用档案零位 (G53 跨断电固定),
                         * 其余沿用上电锚定 (home_offset = 当前编码器计数 → 逻辑位置从 0 起)。 */
                        g_axis[i].home_offset[s]= (g_axis[i].ref_type==1 && g_axis[i].ref_calibrated)
                                                 ? g_axis[i].ref_offset[s]
                                                 : axis_pdo_read_pos(slave_id);
                        // v2 (2026-07-20): homing_shift 显式清零 (虽然 g_axis 全局零初始化,
                        //   此处显式 = 0 保证可读性 + 防首周期前 Non-RT 抢跑读到旧值).
                        g_axis[i].homing_shift[s]=0;
                    }
                    // v2: 首周期锚定完成标志置位. 必须在所有 home_offset[s]/homing_shift[s]
                    //   写入完成后才置 1 (memory_order_release 保证顺序可见性).
                    //   Non-RT (SMC_HomeAxis 等) acquire 读此标志, 0 时拒绝执行防抢跑.
                    /* 参考点 (2026-12-03): 指令位/插补器位置同步到实测逻辑位置 — 绝对式轴
                     * 上电位置非零, 不能再依赖 BSS 的 0。与握手锚定 (rt_axis_anchor_cmd) 及
                     * case 3 同步同式。上电锚定型沿用"软限位即生效"的既有语义置 referenced=1;
                     * 绝对式由 Non-RT 上电校验 (SMC_ReferenceValidateAll) 置 1。 */
                    if(g_axis[i].slave_count>0){
                        rt_axis_anchor_cmd(&g_axis[i]);
                        g_interpolator.current_pos[i]=g_axis[i].current_cmd_pos;
                        /* SAFE_OP cycles can precede the first trustworthy position.
                         * Publishing G53 here must not look like a speed excursion. */
                        overtravel_rt_reanchor(i);
                        g_axis[i].ref_powerup_pos=g_axis[i].current_cmd_pos;
                        /* Record skew before enabling. Never square by jumping the secondary. */
                        if(g_axis[i].slave_count>=2 && g_axis[i].ref_type==1
                           && g_axis[i].ref_calibrated){
                            g_axis[i].ref_powerup_tilt=rt_feedback(&g_axis[i],0)-rt_feedback(&g_axis[i],1);
                        }
                    }
                    atomic_store_explicit(&g_axis[i].referenced,
                                          (g_axis[i].ref_type==1)?0:1, memory_order_relaxed);
                    atomic_store_explicit(&g_axis[i].home_offset_anchored, 1,
                                          memory_order_release);
                }
                api_sync_planner_cursor();   /* 规划光标 = 各轴指令位 (已有 RT 调用先例) */
                // P0 修复: is_first_run=0 必须在 if 块内, 只有 wkc>0 锚定成功才置 0.
                // 原 BUG: is_first_run=0 在 if 块外, 首周期 wkc=0 (EtherCAT 刚启动 PDO 未交换)
                //         时 home_offset[] 保持 0 但 is_first_run 已置 0, 下次永不锚定.
                //         后果: 下游 axis_pdo_read_pos(slave_id) - home_offset[0] 持续错位,
                //               机械坐标系整体偏移, 撞机风险.
                // 修复后: 首周期 wkc=0 时 is_first_run 保持 1, 下个周期重试直到锚定成功.
                // sim 模式: wkc stub 始终>0, 首周期立即锚定, 行为不变.
                is_first_run=0;
                rt_log("[RT] home_offset 锚定完成 (cycle=%d wkc=%d)", cycle, wkc);
            }

            if (!g_sim_mode && ctx.slavelist[0].hasdc && (wkc > 0))
                ec_sync(ctx.DCtime, cycletime, &toff);

            overtravel_rt_inputs(bus_live);
            /* Publish both sides from one frame. Background RPC and homing
             * readers must not combine positions from different PDO cycles. */
            for(int i=0;i<AXIS_NUM;i++){
                AxisCtrl_t *a=&g_axis[i];
                for(int k=0;k<a->slave_count;k++)
                    atomic_store_explicit(&a->encoder_sample[k],fresh_positions ?
                        (int64_t)axis_pdo_read_pos(a->slave_ids[k])-INT32_MIN+1 : 0,
                        memory_order_relaxed);
                if(a->slave_count==2)
                    atomic_store_explicit(&a->pair_skew,
                        fresh_positions?rt_feedback(a,0)-rt_feedback(a,1):INT64_MAX,
                        memory_order_release);
            }

            // ---- P1-3 (2026-09-12): 软 PLC 看门狗 ----
            // RUNNING 且 heartbeat 30ms 未刷新 → 软停机 + 事件 0x0004 (单次锁存,
            // heartbeat 恢复流动自动解除锁存重武装)。非 RUNNING 不武装 (EMPTY/
            // STOPPED/ERROR 无安全职责)。放在安全门之前: 报警同周期联动激光关断。
            // @Context: 1ms Hard-RT Thread
            // @Danger: 2×atomic relaxed load + static 簿记, 无锁无阻塞。
            {
                static uint32_t wd_last_hb = 0;
                static int      wd_last_cycle = 0;
                static int      wd_latched = 0;
                if (plc_rt_is_running()) {
                    uint32_t hb = plc_rt_heartbeat();
                    if (hb != wd_last_hb) {
                        wd_last_hb = hb;
                        wd_last_cycle = cycle;
                        wd_latched = 0;          /* 恢复流动 → 解除锁存 */
                    } else if (!wd_latched && (cycle - wd_last_cycle) > 30) {
                        wd_latched = 1;
                        atomic_store_explicit(&g_sys_alarm_state, 1,
                                              memory_order_release);
                        EventLogger_Push(SEVERITY_ALARM, SOURCE_PLC, 0x0004,
                                         (int32_t)(cycle - wd_last_cycle),
                                         "PLC watchdog: heartbeat stale >30ms");
                    }
                } else {
                    wd_last_hb = plc_rt_heartbeat();
                    wd_last_cycle = cycle;
                    wd_latched = 0;
                }
            }

            // ---- P0-Laser: cycle 头安全门 (alarm_reset 之前, 段消费之前) ----
            // 检查 DI 互锁 + g_sys_alarm_state, 异常时立即关激光 + 锁存 emergency_kill.
            // 必须早于段消费环: 段消费时会调 laser_rt_apply_aux, 如果 emergency_kill=1
            // 则 apply_aux 屏蔽 seg 推进, 保证段消费不会重新打开激光.
            /* 边沿采样: safety_gate 在报警锁存期间每周期返回 1, 事件仅在 kill
             * 新锁存或互锁位图变化时推一次 — 否则 1ms/条 × 1024 环容 ≈ 1s 冲掉
             * 整个事件环, 真正的首因报警 (如驱动器 SW_ERROR) 被挤出, UI 只见
             * 一墙互锁警告, 排障方向被误导。 */
            int     laser_was_killed = g_laser_rt.emergency_kill;
            uint16_t laser_prev_mask = g_laser_rt.interlock_status;
            if (laser_rt_safety_gate()) {
                // DI 互锁异常触发系统软停机 (与跟随误差超差同等级别)
                // safety_gate 内部已 set g_laser_rt, 这里只需保证运动也停车
                atomic_store_explicit(&g_sys_alarm_state, 1, memory_order_release);
                if (!laser_was_killed
                    || g_laser_rt.interlock_status != laser_prev_mask) {
                    /* P1-b: 互锁报警事件 — 位图==0x8000 是系统报警联动 (跟随者,
                     * 非激光自身故障), 文案分开避免误导排障方向 (常量串, RT 安全) */
                    if (g_laser_rt.interlock_status == 0x8000) {
                        EventLogger_Push(SEVERITY_ALARM, SOURCE_LASER, 0x0010,
                                         (int32_t)g_laser_rt.interlock_status,
                                         "laser killed by system alarm (bit15, follower)");
                    } else {
                        EventLogger_Push(SEVERITY_ALARM, SOURCE_LASER, 0x0010,
                                         (int32_t)g_laser_rt.interlock_status,
                                     "laser safety interlock triggered (door/estop/alm/water/gas)");
                    }
                }

                /* P0-3 SafeLift: 报警路径自动触发抬升 (若配置 auto_on_alarm=1)
                 * 设计: 与 emergency_kill 同周期触发, RT 后续在安全点 (HOLD_PAUSED)
                 *       才真正启动抬升, 避免与 feedhold 平滑刹车冲突.
                 * 幂等保护: 仅 IDLE→PENDING, 已 PENDING/RUNNING/DONE 时 no-op. */
                /* 参考点 (2026-12-03): Z 未建立参考时 SafeZ 无意义, 不自动抬升 */
                int blocked_position=0;
                for(int k=0;k<AXIS_NUM;k++)
                    blocked_position |= atomic_load_explicit(&g_axis[k].position_blocked,memory_order_relaxed);
                if (!blocked_position && !overtravel_locked() && g_safe_lift_cfg.enabled && g_safe_lift_cfg.auto_on_alarm
                    && g_interpolator.safe_lift_state == 0
                    && (g_safe_lift_cfg.z_axis_idx < 0
                        || atomic_load_explicit(&g_axis[g_safe_lift_cfg.z_axis_idx].referenced,
                                                memory_order_relaxed))) {
                    g_interpolator.safe_lift_state  = 1;  /* PENDING */
                    g_interpolator.safe_lift_pending_fresh = 1;  /* 本 cycle 刚入 PENDING */
                    g_interpolator.safe_lift_source = SOURCE_DRIVE;
                    EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x0005,
                                     (int32_t)g_laser_rt.interlock_status,
                                     "safe_z_lift pending (alarm)");
                }
            }

            // === P0-3 SafeLift: 手动 API 触发消费 (在 alarm_reset 块之前) ===
            // API 端 atomic_store safe_lift_pending_req=1, 此处 acquire 读后清.
            // 幂等: 仅 IDLE 时转 PENDING, 已激活状态忽略重复请求.
            {
                int pending = atomic_load_explicit(&g_interpolator.safe_lift_pending_req,
                                                    memory_order_acquire);
                if (pending) {
                    if (g_interpolator.safe_lift_state == 0) {
                        g_interpolator.safe_lift_state  = 1;  /* PENDING */
                        g_interpolator.safe_lift_pending_fresh = 1;  /* 本 cycle 刚入 PENDING */
                        g_interpolator.safe_lift_source = SOURCE_MANUAL;
                        EventLogger_Push(SEVERITY_WARN, SOURCE_MANUAL, 0x0043, 0,
                                         "safe_z_lift pending (manual)");
                    }
                    atomic_store_explicit(&g_interpolator.safe_lift_pending_req, 0,
                                          memory_order_release);
                }
            }

            // === P0-3 SafeLift: 手动 cancel 消费 (仅 PENDING/DONE 有效, RUNNING 拒绝) ===
            // SMC_CancelSafeLiftZ 在 state==2 时已经返回 -1, 这里仅作 RT 内 final check.
            {
                int cancel = atomic_load_explicit(&g_interpolator.safe_lift_cancel_req,
                                                   memory_order_acquire);
                if (cancel) {
                    int st = g_interpolator.safe_lift_state;
                    if (st == 1 || st == 3) {  /* PENDING 或 DONE 才允许 cancel */
                        g_interpolator.safe_lift_state = 0;  /* → IDLE */
                        if (st == 3) {
                            g_interpolator.time_scale = 1.0;  /* 解冻 */
                        }
                        EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, 0x0043, 1,
                                         "safe_z_lift cancelled");
                    }
                    atomic_store_explicit(&g_interpolator.safe_lift_cancel_req, 0,
                                          memory_order_release);
                }
            }

            /* === P0-1 Homing: pending_req 消费 (IDLE→PENDING) ===
             * SMC_HomeAxis/HomeAll/G28 通过 atomic_store 设 pending_req=1
             * RT 这里 acquire 读, 仅 IDLE 时转 PENDING, 已激活状态忽略重复请求.
             * 互斥检查: SafeLift/JOG 激活时拒绝 (cycle 头三者互斥) */
            {
                int hpending = atomic_load_explicit(&g_interpolator.homing_pending_req,
                                                     memory_order_acquire);
                if (hpending) {
                    /* 互斥源三合一: SafeLift / JOG / 悬挂未执行的报警复位。
                     * 复位悬挂期拒绝新握手: 复位执行门 (下方 op_ready+静止) 未满足时,
                     * 新握手与本复位在状态机上互踩 (kickoff timeout 根因 B)。 */
                    int mutex_ok = (g_interpolator.safe_lift_state == 0
                                    && g_interpolator.alarm_reset_request == 0
                                    && atomic_load_explicit(&g_interpolator.jog_active_req,
                                                            memory_order_acquire) == 0
                                    && g_interpolator.mpg_active == 0);
                    if (g_interpolator.homing_state == 0 && mutex_ok) {
                        g_interpolator.homing_state = 1;  /* PENDING */
                        g_interpolator.homing_pending_fresh = 1;  /* P0-1 fix: PENDING 至少可见一周期 */
                        atomic_store_explicit(&g_interpolator.homing_pending_req, 0,
                                              memory_order_release);
                        EventLogger_Push(SEVERITY_INFO,
                                         g_interpolator.homing_source,
                                         0x0006, 1, "homing pending");
                    }
                    /* mutex 拒绝时保留 pending_req, 下周期重试 — 互斥源 (JOG/SafeLift/
                     * 报警复位) 消失后握手自然收敛, 不再静默吞请求 (kickoff timeout
                     * 根因 A)。放弃时由 Non-RT 调用方撤回 (axis_homing_multi 超时
                     * 路径 store 0), 不会泄漏。 */
                }
            }

            /* === P0-1 Homing: cancel_req 消费 (仅 PENDING/DONE) === */
            {
                int hcancel = atomic_load_explicit(&g_interpolator.homing_cancel_req,
                                                    memory_order_acquire);
                if (hcancel) {
                    int st = g_interpolator.homing_state;
                    if (st == 1 || st == 3) {
                        g_interpolator.homing_state = 0;  /* → IDLE */
                        if (st == 3) g_interpolator.time_scale = 1.0;
                        EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, 0x0006, 4,
                                         "homing cancelled");
                    }
                    atomic_store_explicit(&g_interpolator.homing_cancel_req, 0,
                                          memory_order_release);
                }
            }

            // === 报警复位安全点：必须在 g_all_axis_op_ready 门控之外 ===
            // 若复位逻辑在门控内，op_ready=0 时请求永远无法被消费 → 死锁。
            // 但消费条件必须同时满足：插补器已停稳 + 驱动器全部就绪。
            // 若驱动器仍在 case 4 故障恢复中，此条件不满足，RT 线程安全空转等待。
            if(g_interpolator.alarm_reset_request && !overtravel_braking()){
                /* P0-3 SafeLift: alarm_reset 与抬升状态机的协同
                 *   state==2 (RUNNING): 拒绝本周期清, 等下个 cycle 抬完. 否则 Z 卡在
                 *                        工件与安全高度之间, 下次 motion 必撞.
                 *   state==3 (DONE):    清 safe_lift_state→IDLE, 落入常规 alarm_reset.
                 *   state==1 (PENDING): 直接清 → IDLE (无需抬升, 安全无碰撞风险).
                 *   state==0 (IDLE):    无 SafeLift 上下文, 直接走常规 alarm_reset. */
                if (g_interpolator.safe_lift_state == 2) {
                    /* 抬升中: alarm_reset_request 保持 1, 跳过本周期清, 不进 if 主体 */
                } else {
                    if (g_interpolator.safe_lift_state == 4
                        || g_interpolator.safe_lift_state == 3
                        || g_interpolator.safe_lift_state == 1) {
                        g_interpolator.safe_lift_state = 0;  /* → IDLE */
                    }
                    /* P0-1 Homing: alarm_reset 协同 — 残留 homing_state 清理已移入
                     * 下方执行门内。原位置在门外: 悬挂未执行的复位请求每周期回打
                     * 新鲜 PENDING(1), 吞掉刚发起的握手 = kickoff timeout 根因 B。 */
                    /* P0-1 JOG: alarm_reset 时强停 JOG (alarm 必停车) */
                    if (atomic_load_explicit(&g_interpolator.jog_active_req,
                                              memory_order_acquire) != 0) {
                        atomic_store_explicit(&g_interpolator.jog_active_req, 0,
                                              memory_order_release);
                        g_interpolator.jog_axis_idx = -1;
                    }
                    /* MPG: 同款强停 (rt_mpg_force_idle 内部幂等, 已空闲则无操作) */
                    rt_mpg_force_idle();
                    /* 手轮模拟: 队列即将被清空 → 历史环失效, 立即退出会话 (幂等) */
                    rt_hwsim_force_off();
                /* 门 = 每轴都已到终态 (就绪或故障锁存) 且总线无故障: 锁存轴不再永久挡住复位 */
                if(rt_servo_settled() && (!g_interpolator.is_moving || g_interpolator.hold_state == HOLD_PAUSED)){
                    /* P0-1 Homing: 残留状态清理 (仅复位真正执行时回打):
                     * DONE(3) / FAULT(4) / 迟到 PENDING(1) → IDLE;
                     * RUNNING(2) 拒绝清 (axis_homing 在 Non-RT 跑, 不能中断)。 */
                    if (g_interpolator.homing_state != 0
                        && g_interpolator.homing_state != 2) {
                        g_interpolator.homing_state = 0;  /* → IDLE */
                    }
                    g_interpolator.is_moving = 0;
                    g_interpolator.is_waiting_mcode = 0;
                    g_interpolator.time_scale = 1.0;
                    g_interpolator.hold_state = HOLD_NORMAL;
                    g_interpolator.alarm_reset_request = 0;
                    // P0-Laser: 报警复位时清激光急停锁存 (不自动重开激光, 需 M3 重发)
                    laser_rt_reset();
                    // Lock-Free 队列报警复位: 把 read_tail 推到 write_head,
                    // 丢弃所有未消费段。RT 线程是 read_tail 的唯一写者,这里
                    // release 写保证后续 ecx_send_processdata 看到的 read_tail
                    // 已永久推进,生产者下次 acquire 读 read_tail 也会立即观察到。
                    {
                        int cur_head = atomic_load_explicit(&g_cmd_queue.write_head,
                                                            memory_order_acquire);
                        atomic_store_explicit(&g_cmd_queue.read_tail, cur_head,
                                              memory_order_release);
                    }
                    // 同步插补器位置到驱动器实际位置，防止故障恢复后位置偏差
                    for(int j=0;j<AXIS_NUM;j++){
                        if(g_axis[j].slave_count < 1 || g_axis[j].slave_ids[0] <= 0) continue;
                        // v2 (2026-07-20): 公式加 - homing_shift[0] (与 PDO 写入对称)
                        int64_t raw_pulse_j = (int64_t)axis_pdo_read_pos(g_axis[j].slave_ids[0])
                                            - (int64_t)g_axis[j].home_offset[0]
                                            - (int64_t)g_axis[j].homing_shift[0];
                        double ppu = g_axis[j].pulse_per_unit;
                        g_axis[j].current_cmd_pos = (ppu > 1e-6) ? (double)raw_pulse_j / ppu : 0.0;
                        g_interpolator.current_pos[j] = g_axis[j].current_cmd_pos;
                    }
                    api_sync_planner_cursor();
                    overtravel_rt_reset();
                    atomic_store_explicit(&g_sys_alarm_state, 0, memory_order_release);
                    /* 2026-11-25: 报警复位是程序 Stop 的超集 (同样丢弃全队列), 顺手取走
                     * 尚未执行的 Stop 请求, 防其悬挂到之后的运动上被延迟执行。
                     * Stop 请求附带的 pause_request (刹停用) 必须一并解除, 否则清队列后
                     * 下一周期 feedhold 状态机又进 HOLD_BRAKING → 复位后卡在暂停。 */
                    if (atomic_exchange_explicit(&g_interpolator.stop_flush_request, 0,
                                                 memory_order_acq_rel)) {
                        g_interpolator.pause_request = 0;
                    }
                    rt_log("[RT] 报警复位已执行，队列已清空，位置已同步");
                    /* P1-b: 通知 UI alarm 已清 (异步 ClearAlarm 的最终确认) */
                    EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, 0x0041, 0,
                                     "alarm cleared by RT (queue flushed, pos synced)");
                }
                }  /* close else (safe_lift_state != 2) */
            }

            /* === 程序 Stop 清队列安全点 (2026-11-25) ===
             * 请求链: SMC_StopProgram → abort parser + pause_request=1 (立即开始减速)
             *   → parser 退出路径置 stop_flush_request=1 → 本安全点执行。
             * 安全条件与 alarm_reset 相同: 全轴 op_ready + 插补器停稳 (静止 或 HOLD_PAUSED)。
             *   运动中先经 HOLD_BRAKING (time_scale 每 ms -0.005, 约 200ms) 刹停。
             * 与 alarm_reset 的区别: 不清 g_sys_alarm_state、不解除激光急停锁存
             *   (laser_rt_reset)、不动回零状态 ⇒ 不产生报警, 无需复位即可再次启动。
             * 报警中不执行 (报警复位是本操作的超集, 会取走本请求)。
             * @Context: 1ms Hard-RT Thread
             * @Danger: 仅原子读写 + 赋值 + 常量串 EventLogger_Push + api_sync_planner_cursor
             *   (纯赋值无锁), 无阻塞 / malloc / printf / math.h。 */
            if (atomic_load_explicit(&g_interpolator.stop_flush_request, memory_order_acquire)
                && atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire) == 0
                && g_all_axis_op_ready
                && (!g_interpolator.is_moving || g_interpolator.hold_state == HOLD_PAUSED)) {
                /* JOG: 与 alarm_reset 对齐 (清队列必停车), 防 jog_active_req 卡 1 锁死寸动 */
                if (atomic_load_explicit(&g_interpolator.jog_active_req,
                                         memory_order_acquire) != 0) {
                    atomic_store_explicit(&g_interpolator.jog_active_req, 0,
                                          memory_order_release);
                    g_interpolator.jog_axis_idx = -1;
                }
                /* MPG: 同款强停 (幂等) */
                rt_mpg_force_idle();
                /* 手轮模拟: 队列即将被清空 → 历史环失效, 退出会话 (幂等)。只在解析器已退出
                 * 时在这里清; 解析器还在退出路径上时留给 rt_hwsim_step 的收尾 (它等
                 * !is_running), 保证 SimActive 清零时解析器确已停, 之后可立即重新开始。 */
                if (!g_parser_ctrl.is_running) rt_hwsim_force_off();
                g_interpolator.is_moving = 0;
                g_interpolator.is_waiting_mcode = 0;
                g_interpolator.pause_request = 0;
                g_interpolator.time_scale = 1.0;
                g_interpolator.hold_state = HOLD_NORMAL;
                /* 丢弃全部未消费段: RT 是 read_tail 唯一写者, release 写 (同 alarm_reset) */
                {
                    int cur_head = atomic_load_explicit(&g_cmd_queue.write_head,
                                                        memory_order_acquire);
                    atomic_store_explicit(&g_cmd_queue.read_tail, cur_head,
                                          memory_order_release);
                }
                /* 规划游标回到停住的位置: 否则下次入队以"被丢弃段的终点"为起点链式推算 */
                api_sync_planner_cursor();
                /* 工艺输出关: 队列丢弃后不再有段调 laser_rt_apply_aux 刷新 RT 镜像,
                 * 最后一段的出光/气阀快照会原样留下 (hold 一解除光闸即重开)。
                 * RT 是 g_laser_rt 的写者, 此处直接关; 不置 emergency_kill (非互锁事件)。 */
                g_laser_rt.enable           = 0;
                g_laser_rt.shutter          = 0;
                g_laser_rt.power_w          = 0.0;
                g_laser_rt.freq_hz          = 0.0;
                g_laser_rt.gas_select       = 0;
                g_laser_rt.gas_pressure_bar = 0.0;
                g_interpolator.spindle_mode_rt  = 0;
                g_interpolator.spindle_rpm_rt   = 0.0;
                g_interpolator.coolant_state_rt = 0;
                g_interpolator.laser_enable_rt  = 0;
                g_interpolator.laser_shutter_rt = 0;
                g_interpolator.laser_power_w_rt = 0.0;
                g_interpolator.laser_freq_hz_rt = 0.0;
                g_interpolator.gas_select_rt    = 0;
                atomic_store_explicit(&g_sim_force_log, 1, memory_order_release);
                atomic_store_explicit(&g_interpolator.stop_flush_request, 0,
                                      memory_order_release);
                rt_log("[RT] 程序 Stop 已执行: 已刹停, 队列已清空, 工艺输出已关");
                EventLogger_Push(SEVERITY_INFO, SOURCE_PARSER, 0x0035, 0,
                                 "program stopped (braked, queue flushed)");
            }

            /* P0-3 SafeLift: PENDING → RUNNING 转换
             * 安全条件: 插补器已停 (is_moving=0 或 HOLD_PAUSED) + Z 轴就绪 + 全轴 op_ready.
             * 决策:
             *   - safe_z ≤ current_z: 直接 DONE (不下降, 防撞已抬高的场景)
             *   - 否则: 锚定 start_z, 预计算 pulse_step = lift_speed × ppu / 1000, 进入 RUNNING
             *           并冻结 time_scale=0 (与段消费 while gate 双保险).
             * @Context: 1ms Hard-RT Thread
             * @Danger: 仅整数 + 乘除, 无 math.h/malloc/printf. */
            if (g_interpolator.safe_lift_state == 1
                && g_safe_lift_cfg.enabled) {
                int z = g_safe_lift_cfg.z_axis_idx;
                int safe_now = (!g_interpolator.is_moving)
                            || (g_interpolator.hold_state == HOLD_PAUSED);
                if (safe_now
                    && z >= 0 && z < AXIS_NUM
                    && g_axis[z].slave_count >= 1
                    && g_axis[z].slave_ids[0] > 0) {
                    /* 刚进入 PENDING 的当周不提升: 让 PENDING(1) 在 1ms CSV 至少记录一次,
                     * 否则 0->1->2 同周完成会令 CSV 看不到 state=1 (用户验收要求 0->1->2->3 可见).
                     * 仅延迟一个 RT 周期, 对报警避让时序无任何影响. */
                    if (g_interpolator.safe_lift_pending_fresh) {
                        g_interpolator.safe_lift_pending_fresh = 0;
                    } else {
                    /* P0-3 设计要点: 此处【不】要求 g_all_axis_op_ready。
                     * Safe Z Lift 的触发源正是报警 (含他轴故障, 如 X 轴 ALM/跟随误差),
                     * 而报警会清零 g_all_axis_op_ready。若在此门控内, 抬升会在最该
                     * 触发时被拦截 -> 完全违背"报警自动抬 Z 避让"的初衷。
                     * 仅需 Z 轴自身已配置有效从站 (上面两项已保证 PDO 能写到 Z 驱动器);
                     * Z 自身故障时抬升虽无法物理移动, 但状态机仍安全推进, 不崩溃。
                     * 注意: PDO 写入循环 (L1062+) 本身无条件每周期执行, 故 Z 就绪时必抬。 */
                    double cur_z = g_axis[z].current_cmd_pos;
                    if (axis_needs_reference(&g_axis[z]) ||
                        (axis_sl_active(&g_axis[z]) && g_safe_lift_cfg.safe_z_target_mm>axis_upper(&g_axis[z]))) {
                        g_interpolator.safe_lift_state=4;
                        atomic_store_explicit(&g_sys_alarm_state,1,memory_order_release);
                        EventLogger_Push(SEVERITY_ALARM,SOURCE_DRIVE,0x0024,z,
                                         "lift rejected: reference or paired travel invalid");
                    } else if (g_safe_lift_cfg.safe_z_target_mm <= cur_z) {
                        g_interpolator.safe_lift_state = 3;  /* DONE 直接 */
                        EventLogger_Push(SEVERITY_INFO,
                                         g_interpolator.safe_lift_source,
                                         0x0005, 0,
                                         "safe_z_lift done (already above target)");
                    } else {
                        g_interpolator.safe_lift_start_z    = cur_z;
                        g_interpolator.safe_lift_pulse_step =
                            g_safe_lift_cfg.lift_speed_mm_s
                            * g_axis[z].pulse_per_unit / 1000.0;
                        g_interpolator.safe_lift_state      = 2;  /* RUNNING */
                        g_interpolator.time_scale           = 0.0;  /* 冻结段消费 */
                        EventLogger_Push(SEVERITY_INFO,
                                         g_interpolator.safe_lift_source,
                                         0x0005, 2,
                                         "safe_z_lift running");
                    }
                    }  /* end else (非 fresh 周, 执行提升) */
                }
            }

            /* P0-1 Homing: PENDING → RUNNING 转换
             * 安全条件: 插补器已停 + 全轴 op_ready (与 SafeLift 不同, Homing 不能在 alarm 期间执行)
             * 进入 RUNNING 后, RT 仅冻结 queue + 跳过该轴 CSP PDO 写;
             * 实际 SDO/轮询由 Non-RT (parser_thread/SMC_HomeAxis 异步路径) 的 axis_homing() 完成.
             * Non-RT axis_homing 入口会再次设 state==2 (idempotent). */
            /* 门控改逐轴 (2026-11-27): 回零轴已使能就绪即可 (回零轴未指定 = -1 时要求全轴) */
            if(g_interpolator.homing_state==1 && g_interpolator.homing_axis_idx>=0 &&
               !axis_pair_aligned(g_interpolator.homing_axis_idx)){
                g_interpolator.homing_state=4;
                atomic_store_explicit(&g_sys_alarm_state,1,memory_order_release);
                EventLogger_Push(SEVERITY_ALARM,SOURCE_DRIVE,0x0057,
                                 g_interpolator.homing_axis_idx,"homing blocked: check paired positions");
            }
            if (g_interpolator.homing_state == 1
                && g_homing_cfg.enabled
                && rt_servo_axis_ready(g_interpolator.homing_axis_idx)) {
                int safe_now = (!g_interpolator.is_moving)
                            || (g_interpolator.hold_state == HOLD_PAUSED);
                if (safe_now) {
                    /* P0-1 fix: 刚进 PENDING 的当周不提升, 让 PENDING(1) 在 1ms CSV
                     * 至少记录一次 (与 safe_lift_pending_fresh 同构). 否则 cycle 头
                     * 消费 pending_req 置 state=1 后, 本块同 cycle 立刻推到 2,
                     * CSV 只见 state=2, 验收要求 0->1->2->3 可见的 PENDING 丢失. */
                    if (g_interpolator.homing_pending_fresh) {
                        g_interpolator.homing_pending_fresh = 0;
                    } else {
                        g_interpolator.homing_state = 2;  /* RUNNING */
                        g_interpolator.time_scale   = 0.0;  /* 冻结段消费 */
                        /* v1.5 m35: 运动斜坡清零 (RT 运动块据此起步, 防 promote 前
                         * 残留上次步长造成速度阶跃) */
                        g_interpolator.homing_cur_step_mm = 0.0;
                        /* event 推送由 Non-RT axis_homing 入口负责 (避免 RT 内重复推) */
                    }
                }
            }

            // ==== 无缝连续插补消费环 (Seamless Continuous Interpolation) ====
            // @Context: 1ms Hard-RT Thread (EtherCAT)
            // @Danger: NO BLOCKING, NO MATH.H, NO PRINTF, NO MALLOC.
            //
            // 架构原则 (阶段 2 重构):
            //   旧版每个 1ms 周期只走一段的一部分,跨段在两个周期边界发生,
            //   量化伪影掩盖了 S 曲线的微小不连续。
            //   新版用 while 循环消费 ms_budget = time_scale 时间预算,
            //   允许同一周期内跨过多段 (消除量化伪影),
            //   实现真正的无缝连续插补环。
            //
            // 关键不变量:
            //   ① ms_budget 总量 = time_scale (feedhold 控制流速)
            //   ② 跨段瞬间: current_pos 连续 (start_pos_B = current_pos_A),
            //                v_current 连续 (v_end_A = v_start_B by planner 反向扫描)
            //   ③ 微段 Snap 必须扣除 ms_budget (防死循环)
            //   ④ 迭代上限 RT_ITER_CAP = 64 (防御病态输入)

            // ---- feedhold 状态机 (前移到 while 之前) ----
            // 必须在 ms_budget 取值前递减 time_scale,否则 HOLD_BRAKING 失效。
            // is_moving=0 时也允许执行 (resume 状态可能从静止恢复),
            // 但 hold_state 转换只在 is_moving=1 时触发 (静止时无需 刹车/恢复)。
            {
                int alarm_active = atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire);
                if (g_interpolator.is_moving) {
                    if (alarm_active) {
                        if (g_interpolator.hold_state != HOLD_PAUSED
                            && g_interpolator.hold_state != HOLD_BRAKING) {
                            g_interpolator.hold_state = HOLD_BRAKING;
                        }
                    } else {
                        if (g_interpolator.pause_request && g_interpolator.hold_state == HOLD_NORMAL) {
                            g_interpolator.hold_state = HOLD_BRAKING;
                        } else if (!g_interpolator.pause_request
                                   && g_interpolator.hold_state == HOLD_PAUSED) {
                            g_interpolator.hold_state = HOLD_RESUMING;
                        }
                    }
                } else {
                    // P2-A-3: 单段死锁修复 (Plan agent 发现的关键 BUG)
                    // 现象: G93 strict 段完成时 v_current=v_target (非 0), 段完成 is_moving 1→0,
                    //       原状态机因 if(is_moving) gate 跳过 → pause_request 永不消费 → 死锁.
                    //       同样问题在普通段 + 单段模式时也发生 (段完成瞬间 is_moving=0).
                    // 修复: !is_moving && pause_request && hold_state==NORMAL → 直接 HOLD_PAUSED.
                    //       无需刹车 (本就静止), 直接进入 PAUSED 等待 ResumeProcessing.
                    //       time_scale 置 0 防止 ms_budget 误判本周期仍要插补.
                    if (g_interpolator.pause_request
                        && g_interpolator.hold_state == HOLD_NORMAL) {
                        g_interpolator.hold_state = HOLD_PAUSED;
                        g_interpolator.time_scale = 0.0;
                    } else if (!g_interpolator.pause_request
                               && g_interpolator.hold_state == HOLD_PAUSED) {
                        // P2-A-3 单段模式 resume 修复 (补 is_moving=0 分支):
                        //   段完成瞬间 is_moving=0 且 hold_state=HOLD_PAUSED, 若只在
                        //   is_moving=1 分支处理 !pause_request→HOLD_RESUMING, 则 resume
                        //   清掉 pause_request 后本分支无出口 → 永久 HOLD_PAUSED 死锁
                        //   (D4 单段只停一次且 done=False 的根因). 此处补上静止态 resume.
                        g_interpolator.hold_state = HOLD_RESUMING;
                    }
                }

                const double TIME_DEC_STEP = 0.005;
                if (g_interpolator.hold_state == HOLD_BRAKING) {
                    g_interpolator.time_scale -= TIME_DEC_STEP;
                    if (g_interpolator.time_scale <= 0.0) {
                        g_interpolator.time_scale = 0.0;
                        g_interpolator.hold_state = HOLD_PAUSED;
                    }
                } else if (g_interpolator.hold_state == HOLD_RESUMING) {
                    g_interpolator.time_scale += TIME_DEC_STEP;
                    if (g_interpolator.time_scale >= 1.0) {
                        g_interpolator.time_scale = 1.0;
                        g_interpolator.hold_state = HOLD_NORMAL;
                    }
                }

                // ---- P0-1 (2026-09-03): feedhold 光闸 gate ----
                // BRAKING/PAUSED 置 1 (光闸关 + M64/M76 计时冻结), NORMAL/RESUMING 清 0.
                // gate 不锁存: 与 emergency_kill (报警锁存链) 语义正交;
                // 报警路径两者同周期生效, alarm_reset 强置 HOLD_NORMAL → gate 自动清.
                // @Context: 1ms Hard-RT Thread (EtherCAT)
                // @Danger: 仅 int 赋值, 无 malloc/阻塞/math.h
                g_laser_rt.hold_gate_off =
                    (g_interpolator.hold_state == HOLD_BRAKING
                     || g_interpolator.hold_state == HOLD_PAUSED) ? 1 : 0;
            }

            // ---- 无缝插补消费环 ----
            // just_loaded_seg 跨周期锁存: while 内置 1, trace 块消费清 0
            // 必须在 while 之前声明 (C 语法: 先声明后使用)
            static int just_loaded_seg = 0;
            /* 修复 B (V13.1.1, 2026-09-24, 用户裁决): 逐周期采样完整性。
             * 根因: 微段恰在周期边界结束时 (路径 B: ms_budget -= remaining_time 恰为 0),
             *   while 退出且未加载下一段 ⇒ is_moving=0 ∧ just_loaded_seg=0 ⇒ 该边界周期
             *   不落盘, `motion_span_cycles` 记 raw_sample_gap = n_blocks-1。
             *   H1 依赖逐周期峰值, 缺口须 fail-closed (不得豁免/插值)。
             * 修复: 本周期**有段完成**时也落盘 (末态位置 + 末态速度都是真实逐周期证据),
             *   使分析窗口内每个 RT 周期都有一行。仅影响落盘闸门, 不触碰 ms_budget /
             *   规划 / 轴输出 ⇒ 控制行为不变。 */
            static int just_finished_seg = 0;
            #define RT_ITER_CAP 64  // 防御: 64 段/周期 已足够覆盖最密集微段场景
            // ---- P2-A: 实时倍率数学 ----
            // @Context: 1ms Hard-RT Thread (EtherCAT)
            // @Danger: NO BLOCKING / NO MATH.H / NO PRINTF / NO MALLOC. 仅乘法 + clamp.
            //
            // 设计原则: 完全复用 time_scale feedhold 机制. eff_scale 是 time_scale × override_ratio.
            //   - time_scale 由 feedhold 状态机维护 (HOLD_BRAKING/RESUMING 平滑过渡)
            //   - override_ratio 由 SMC_SetOverride (非 RT) 写, RT 每 cycle 读
            //   - G00 段用 rapid_override_ratio, G01/G02/G03 用 feed_override_ratio
            //   - dry_run 模式下所有段都走 rapid_override (industry std prove-out)
            //   - G93 strict 段也受影响 (与 LinuxCNC/Fanuc 一致: virtual time 流速变慢 → wall-clock 翻倍)
            //
            // 红线 #3 (无缝插补无 static 状态继承): ms_budget 仅缩放 virtual_time_ms 推进步长,
            //   7 段 S 曲线解析方程 s(τ) = s_n + v_n·τ + ½·a_n·τ² + ⅙·j_n·τ³ 不变.
            // v1 clamp: eff_scale ≤ 1.0 (与 feedhold envelope 测试一致, v2 开放到 1.5).
            double eff_scale = g_interpolator.time_scale;
            if (g_interpolator.is_moving) {
                int is_rapid = (g_interpolator.current_motion_type_rt == 0);  // G00 = motion_type 0
                if (g_interpolator.mode_flags & SMC_MODE_DRY_RUN) is_rapid = 1;  // dry_run 强制 rapid 通道
                double ratio = is_rapid ? g_interpolator.rapid_override_ratio
                                        : g_interpolator.feed_override_ratio;
                eff_scale *= ratio;
                if (eff_scale > 1.0) eff_scale = 1.0;  // v1 不允许超 100% (待 v2 envelope 验证)
                if (eff_scale < 0.0) eff_scale = 0.0;  // 防御 (override 不应为负, 但 clamp 兜底)
            }
            double ms_budget = overtravel_locked() ? 0 : eff_scale;
            int rt_iter = 0;

            /* P0-3 SafeLift: RUNNING 每周期动作 (段消费 while 之前, PDO 写入之前)
             * 数学: step_mm = pulse_step / ppu = lift_speed_mm_s / 1000 (恒定, 每周期 1ms)
             *       收敛检测: step_mm >= remaining → 锁定 target, 转 DONE
             * @Danger: 仅 + - * /, 无 math.h; EventLogger_Push 非阻塞 ring 写.
             * 双驱天然适配: 仅改 current_cmd_pos[z], PDO 写入循环 (L1062 附近)
             *               内 for(s) 自动用相同 logical_pulse, 仅 home_offset[s] 不同. */
            if (g_interpolator.safe_lift_state == 2) {
                int z = g_safe_lift_cfg.z_axis_idx;
                double ppu       = g_axis[z].pulse_per_unit;
                double remaining = g_safe_lift_cfg.safe_z_target_mm
                                   - g_axis[z].current_cmd_pos;
                double step_mm   = (ppu > 1e-9)
                                   ? g_interpolator.safe_lift_pulse_step / ppu
                                   : 0.0;
                if (step_mm >= remaining) {
                    /* 收敛: 锁定目标, 转 DONE */
                    g_axis[z].current_cmd_pos       = g_safe_lift_cfg.safe_z_target_mm;
                    g_interpolator.current_pos[z]   = g_axis[z].current_cmd_pos;
                    g_interpolator.safe_lift_state  = 3;  /* DONE */
                    /* time_scale 保持 0, 由 alarm_reset 路径或 cancel 恢复 1.0 */
                    /* 2026-09-09: RT 直写收尾即重同步 plan_cursor (报警路径原本
                     * 经 alarm_reset 的 sync 兜底, 手动抬升无报警伴随则裸奔 —
                     * 抬升后 Z 轴增量指令会用抬升前旧基准)。有界 5 拷贝, RT 安全
                     * (与报警复位路径的同名调用同模式)。 */
                    api_sync_planner_cursor();
                    EventLogger_Push(SEVERITY_INFO,
                                     g_interpolator.safe_lift_source,
                                     0x0005, 3, "safe_z_lift done");
                } else {
                    g_axis[z].current_cmd_pos      += step_mm;
                    g_interpolator.current_pos[z]   = g_axis[z].current_cmd_pos;
                }
                /* 强冻结本周期段消费 (即使 feedhold 路径设过 time_scale, 这里覆盖保险) */
                g_interpolator.time_scale = 0.0;
                ms_budget = 0.0;
            }

            /* P0-1 Homing: RUNNING 期间冻结段消费 (m35 运动块驱动, 其余 method
             * 的 SDO/轮询由 Non-RT axis_homing 完成, 这里只冻结)
             * @Danger: 仅 + - * / 比较, 无 math.h/malloc/printf; EventLogger 常量串。 */
            if (g_interpolator.homing_state == 2) {
                g_interpolator.time_scale = 0.0;
                ms_budget = 0.0;

                /* v1.5 (2026-08-28) m35 回零运动块: 朝当前激活 WCS 逻辑零点
                 * (homing_target_pos, G54 偏置默认 0 时 = 上电锚定机械零点)
                 * 推进 current_cmd_pos (物理回到"原点"), 驱动器全程保持 CSP (不切 HM)。
                 * 斜坡仿 JOG (max_acc 爬升, 防速度阶跃冲 0x60F4); 到达锁 target → DONE(3)。
                 * 速度 = 档案 homing_speed (>0 固定 mm/s; ≤0 用轴 max_speed)。
                 * 报警即中止 (镜像 F1): 真实跟随误差由 case-3 监控捕获 (m35 不豁免,
                 * 见 F7 门), 置 alarm 后本块下周期检测到 → FAULT(4) 停止推进。 */
                if (g_interpolator.homing_method_in_use == 35) {
                    int h = g_interpolator.homing_axis_idx;
                    if (h >= 0 && h < AXIS_NUM) {
                        if (atomic_load_explicit(&g_sys_alarm_state,
                                                 memory_order_acquire) != 0) {
                            g_interpolator.homing_state = 4;
                            g_interpolator.homing_cur_step_mm = 0.0;
                            EventLogger_Push(SEVERITY_ALARM,
                                             (uint8_t)g_interpolator.homing_source,
                                             0x0008, h,
                                             "homing aborted by system alarm");
                        } else {
                            double pos = g_axis[h].current_cmd_pos;
                            double tgt = g_interpolator.homing_target_pos;
                            double speed = g_homing_cfg.axis[h].search_speed_mm_s;
                            if (!(speed > 0.0)) speed = g_axis[h].max_speed;
                            if (speed > 0.0) {
                                double dir = (tgt > pos) ? 1.0 : -1.0;   /* 朝目标 */
                                double target_step = dir * speed / 1000.0;
                                double accel_step  = g_axis[h].max_acc / 1000000.0;
                                double cur = g_interpolator.homing_cur_step_mm;
                                double delta = target_step - cur;
                                if (delta > accel_step)       cur += accel_step;
                                else if (delta < -accel_step) cur -= accel_step;
                                else                          cur  = target_step;
                                g_interpolator.homing_cur_step_mm = cur;
                                double new_pos = pos + cur;
                                /* 到达: 下一步将越过目标 → 锁定 target, DONE */
                                if ((new_pos - tgt) * dir >= 0.0) {
                                    g_axis[h].current_cmd_pos = tgt;
                                    g_interpolator.current_pos[h] = tgt;
                                    g_interpolator.homing_state = 3;   /* DONE */
                                    g_interpolator.homing_cur_step_mm = 0.0;
                                    EventLogger_Push(SEVERITY_INFO,
                                                     (uint8_t)g_interpolator.homing_source,
                                                     0x0006, 3,
                                                     "homing done (m35, at origin)");
                                } else {
                                    g_axis[h].current_cmd_pos = new_pos;
                                    g_interpolator.current_pos[h] = new_pos;
                                }
                            }
                        }
                    }
                }
            }

            /* P0-1 JOG: ACTIVE 期间每 cycle 增量 + 软限位撞停 (method 35 前置依赖)
             * @Danger: 仅 + - * / 和软限位比较, 无 math.h; EventLogger_Push 非阻塞 ring.
             * 与 SafeLift/Homing 互斥 (cycle 头 SMC_JogStart 已检查, 这里 RT 信任 active_req) */
            if (atomic_load_explicit(&g_interpolator.jog_active_req,
                                      memory_order_acquire) != 0) {
                /* F1 (2026-08-28): 报警冻结 — 段消费环在下方 while 内有"报警
                 * 冻结"检查, JOG 块原先没有: 报警置位后指令位置仍每 ms 推进,
                 * 与堵转实际位置持续发散, 二次触发驱动器大偏差故障 (AL009)。
                 * 报警即中止 (清 ACTIVE + 恢复 time_scale), 本周期不推进。 */
                if (atomic_load_explicit(&g_sys_alarm_state,
                                         memory_order_acquire) != 0) {
                    rt_jog_abort_on_alarm();
                } else {
                int j = g_interpolator.jog_axis_idx;
                if (j >= 0 && j < AXIS_NUM && !rt_servo_axis_ready(j)) {
                    /* 该轴不在 Operation enabled (握手/故障/总线恢复中): 指令位不推进, 中止 */
                    rt_jog_abort("jog aborted: axis servo not ready");
                } else if (j >= 0 && j < AXIS_NUM) {
                    /* JOG 加速斜坡 (2026-08-27 实机首测修复): 原实现第 1 周期即以
                     * jog_step_mm 全速推进 → 指令速度 0→v 阶跃, 伺服跟不上, 0x60F4
                     * 跟随误差冲高 (警告阈值 3000p 持续 200ms) → 报警 + SafeLiftZ
                     * 自动抬 Z (X 轴 100% 倍率实测复现; 增量寸动走 planner S 曲线
                     * 故平缓)。斜坡: 每周期步长增量 = 轴 max_acc/1e6 (mm/s²→mm/cycle²),
                     * 爬向含方向的目标步长。停止路径不变 (JogStop 冻结指令, 误差收敛)。
                     * @Danger: 仅 + - 与钳制比较, 无 math.h/无分配;
                     * jog_cur_step_mm RT 单写者 (JogStart barrier 前清 0)。 */
                    double new_pos;
                    {
                        double target_step = g_interpolator.jog_step_mm;
                        double cur_step    = g_interpolator.jog_cur_step_mm;
                        double accel_step  = g_axis[j].max_acc / 1000000.0;
                        double delta       = target_step - cur_step;
                        if (delta > accel_step)
                            cur_step += accel_step;
                        else if (delta < -accel_step)
                            cur_step -= accel_step;
                        else
                            cur_step = target_step;
                        g_interpolator.jog_cur_step_mm = cur_step;
                        new_pos = g_axis[j].current_cmd_pos + cur_step;
                    }
                    /* Recovery jog: at most one machine unit per press, including
                     * axes whose absolute coordinate is not yet trustworthy. */
                    if(axis_needs_reference(&g_axis[j])){
                        double origin=g_axis[j].recovery_origin;
                        if(new_pos>=origin+1 || new_pos<=origin-1){
                            new_pos=new_pos>origin?origin+1:origin-1;
                            rt_jog_abort("reference recovery jog distance reached");
                        }
                    }
                    /* 软限位撞停 */
                    if (axis_sl_active(&g_axis[j])) {
                        /* 2026-12-03 界外规则: 当前位置已在界外时不再钳回 — 继续向外 → 原地不动
                         * 并停止 (0x0056); 向内 → 放行原步长 (原实现把 new_pos 钳到限位,
                         * 一周期跳到限位 = 位置阶跃)。从界内越过才停在限位 (0x000B)。 */
                        double cur_pos = g_axis[j].current_cmd_pos;
                        int stopped = 0, refused = 0, hi = 0;
                        if (new_pos > axis_upper(&g_axis[j])) {
                            hi = 1;
                            if (cur_pos > axis_upper(&g_axis[j])) {
                                if (new_pos > cur_pos) { new_pos = cur_pos; refused = 1; }
                            } else {
                                new_pos = axis_upper(&g_axis[j]); stopped = 1;
                            }
                        } else if (new_pos < axis_lower(&g_axis[j])) {
                            if (cur_pos < axis_lower(&g_axis[j])) {
                                if (new_pos < cur_pos) { new_pos = cur_pos; refused = 1; }
                            } else {
                                new_pos = axis_lower(&g_axis[j]); stopped = 1;
                            }
                        }
                        if (stopped || refused) {
                            atomic_store_explicit(&g_interpolator.jog_active_req, 0,
                                                  memory_order_release);
                            g_interpolator.jog_axis_idx = -1;
                            EventLogger_Push(SEVERITY_WARN, SOURCE_DRIVE,
                                             refused ? 0x0056 : 0x000B, j,
                                             hi ? (refused ? "jog refused: already outside soft limit +"
                                                           : "jog stopped at soft limit +")
                                                : (refused ? "jog refused: already outside soft limit -"
                                                           : "jog stopped at soft limit -"));
                        }
                    }
                    g_axis[j].current_cmd_pos       = new_pos;
                    g_interpolator.current_pos[j]   = new_pos;
                    g_interpolator.time_scale       = 0.0;
                    ms_budget = 0.0;
                }
                }   /* F1 else (非报警) 结束 */
            }

            /* MPG 手轮: 追目标规划器 (JOG 块之后; 活动期与段消费互斥)。
             * 动过位置即冻结本拍段消费 (与 JOG 置 ms_budget=0 同款)。 */
            if (rt_mpg_step()) ms_budget = 0.0;

            /* 手轮模拟 (HWSIM, 2026-12-08): 模式位置位期间接管运动 — ms_budget 置 0,
             * 前向消费环不运行, rt_hwsim_step 用自己的带符号预算沿程序路径前进/倒退。
             * 每周期都调用 (无会话且模式位未置时立即返回), 以便在会话沿上同步模式位。 */
            int hw_moved = rt_hwsim_step();
            if (g_interpolator.mode_flags & SMC_MODE_HW_VERIFY) ms_budget = 0.0;

            // 论文1 S10: 记录本周期虚拟时间预算起点 (SafeLift/Homing/JOG 冻结路径
            // 已把 ms_budget 置 0, 故此处捕获的是"实际可推进"的预算)。
            // 周期末 (ms_budget_initial - ms_budget) = 本周期真实推进的虚拟时间。
            double ms_budget_initial = ms_budget;

            while (ms_budget > 1e-6 && rt_iter < RT_ITER_CAP
                   && g_interpolator.safe_lift_state != 2
                   && g_interpolator.homing_state != 2
                   && atomic_load_explicit(&g_interpolator.jog_active_req,
                                            memory_order_acquire) == 0
                   && g_interpolator.mpg_active == 0) {
                rt_iter++;

                // (1) M 代码屏障: 冻结插补,等待 mcode_wait_timer 计时
                if (g_interpolator.is_waiting_mcode) break;

                // (2) 报警冻结: 不消费预算,等下一周期处理
                if (atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire) != 0) break;

                // (3) 加载新段 (当 is_moving=0 时尝试加载)
                if (!g_interpolator.is_moving) {
                    int rt_head = atomic_load_explicit(&g_cmd_queue.write_head, memory_order_acquire);
                    int rt_tail = atomic_load_explicit(&g_cmd_queue.read_tail, memory_order_acquire);

                    if (rt_head == rt_tail) {
                        // 队列真实枯竭 (Starvation):
                        //   解析器仍运行 → 等待 planner 释放段,break 不归零 v_current
                        //   解析器已停   → 彻底没指令,v_current 强制归零 (防止残留速度误导 trace)
                        if (!g_parser_ctrl.is_running) {
                            g_interpolator.v_current = 0.0;
                        }
                        break;
                    }

                    if (atomic_load_explicit(&g_cmd_queue.buffer[rt_tail].is_ready,
                                              memory_order_acquire) != 1) {
                        // 队列有数据但 Planner 还没算完 (Starvation)
                        break;
                    }

                    // 拷出整段 + 推进 read_tail (release)
                    TrajectorySegment_t seg = g_cmd_queue.buffer[rt_tail];
                    atomic_store_explicit(&g_cmd_queue.read_tail,
                                          (rt_tail + 1) % QUEUE_SIZE,
                                          memory_order_release);

                    // 段内带内 WCS + 偏置快照同步:
                    //   current_coord = seg.active_wcs (WCS 切换不超前)
                    //   active_offset  = seg.wcs_offset_snap (隔离 #5221/G10 L2 中途改 work_offsets 的污染)
                    // 两者都是 g_coord_mgr 内 RT 单写者字段。普通 store 即可 — UI/宏/TCP 都是读者,
                    // 通过下个 PDO 周期的 happens-before 自然可见,无需原子或锁。
                    g_coord_mgr.current_coord = seg.active_wcs;
                    for(int j = 0; j < AXIS_NUM; j++){
                        g_coord_mgr.active_offset[j] = seg.wcs_offset_snap[j];
                    }
                    // P1 (2026-09-07) G68.2: 倾斜面旋转快照同步 (RT 单写者镜像)
                    g_coord_mgr.active_tilt = seg.is_tilt_active;
                    for(int j = 0; j < 9; j++){
                        g_coord_mgr.active_tilt_rot[j] = seg.wcs_rot_snap[j];
                    }

                    // ---- Phase B1: 段级耦合配置同步 (cmd_type 分支前, M 段 + 运动段共用) ----
                    // 把入队时快照的 coupling_mode/v_thresh 同步到 g_laser_rt.*_rt 镜像.
                    // 段执行期间 coupling_update 读 *_rt 镜像, 不再读全局 g_laser_cfg.
                    // 修复架构 BUG: parser 单线程解析快, M70 P1 → M70 P0 顺序覆盖会在 RT 第一次读
                    //   之前完成, RT 全程看到 mode=0. 段级快照让 mode 在段执行期间稳定.
                    laser_rt_sync_config(&seg);

                    // M 代码段: 进入等待屏障
                    if (seg.cmd_type == CMD_TYPE_MCODE) {
                        g_interpolator.is_waiting_mcode = 1;
                        g_interpolator.mcode_wait_timer = 0;
                        g_interpolator.current_mcode = seg.m_code;
                        // ---- P1': 同步 aux 状态镜像 (RT 单写者, CSV 读) ----
                        // parser 入队时已把 g_state aux 字段快照到 seg;
                        // 这里消费 seg 时一次性拷到 g_interpolator._rt, 供 sim CSV trace。
                        g_interpolator.spindle_mode_rt    = seg.aux_spindle_mode;
                        g_interpolator.spindle_rpm_rt     = seg.aux_spindle_rpm;
                        g_interpolator.coolant_state_rt   = seg.aux_coolant;
                        g_interpolator.current_tool_id_rt = seg.aux_tool_id;
                        // Phase B2: G04 dwell P 值传递 (M64 段, switch case 64 读)
                        g_interpolator.mcode_p_value_ms = seg.p_value;
                        // ---- P0-Laser: 同步激光镜像 (仅 M 段, 运动段保持模态) ----
                        // 设计原因: 运动段的 aux_laser_* 未填 (api_push_trajectory_impl
                        // 不写这些字段, 与 P1' spindle/coolant 同模式). 若运动段也同步,
                        // memset=0 的 aux_laser_* 会清零 g_laser_rt, 破坏激光模态.
                        // 正确语义: 激光开/关由 M62/M63/M67/M68/M10/M3/M5 等 M 段触发,
                        //           运动段沿用上次模态状态 (Fanuc 标准).
                        g_interpolator.laser_enable_rt  = seg.aux_laser_enable;
                        g_interpolator.laser_shutter_rt = seg.aux_laser_shutter;
                        g_interpolator.laser_power_w_rt = seg.aux_laser_power_w;
                        g_interpolator.laser_freq_hz_rt = seg.aux_laser_freq_hz;
                        g_interpolator.gas_select_rt    = seg.aux_gas_select;
                        // P0-Laser-Q: 段级工艺标记镜像 (M 段消费时同步)
                        // M 段 (含 M64 dwell / M72-M75 段标记) 也要同步 seg_flags,
                        // 让 HMI 在穿孔 dwell 期间能读到正确的 lead_in 上下文.
                        g_interpolator.current_seg_flags_rt = seg.seg_flags;
                        laser_rt_apply_aux(&seg);
                        // P1-4 (2026-09-03): M76 渐进穿孔启动 — 首台阶立即生效
                        // (置于 apply_aux 之后: 台阶值覆盖段快照功率/频率,
                        //  整体完成时由等待块恢复 laser_power_w_rt 快照)
                        if (seg.m_code == 76) {
                            g_interpolator.pierce_stage_idx = 0;
                            laser_rt_apply_pierce_stage(0);
                        }
                        break;
                    }

                    // 运动段: 装载 S 曲线参数
                    for (int j = 0; j < AXIS_NUM; j++) {
                        g_interpolator.start_pos[j] = g_interpolator.current_pos[j];
                        g_interpolator.target_pos[j] = seg.target_pos[j];
                        g_interpolator.dir_vec[j] = seg.dir_vec[j];
                    }
                    g_interpolator.total_distance = seg.total_distance;
                    g_interpolator.T1=seg.T1; g_interpolator.T2=seg.T2;
                    g_interpolator.T3=seg.T3; g_interpolator.T4=seg.T4;
                    g_interpolator.T5=seg.T5; g_interpolator.T6=seg.T6;
                    g_interpolator.T7=seg.T7;
                    g_interpolator.v0=seg.v0; g_interpolator.v1=seg.v1;
                    g_interpolator.v2=seg.v2; g_interpolator.v3=seg.v3;
                    g_interpolator.v4=seg.v4; g_interpolator.v5=seg.v5;
                    g_interpolator.v6=seg.v6;
                    g_interpolator.s0=seg.s0; g_interpolator.s1=seg.s1;
                    g_interpolator.s2=seg.s2; g_interpolator.s3=seg.s3;
                    g_interpolator.s4=seg.s4; g_interpolator.s5=seg.s5;
                    g_interpolator.s6=seg.s6;
                    g_interpolator.j1=seg.j1; g_interpolator.a2=seg.a2;
                    g_interpolator.j3=seg.j3;
                    g_interpolator.j5=seg.j5; g_interpolator.a6=seg.a6;
                    g_interpolator.j7=seg.j7;
                    g_interpolator.v_target=seg.v_target;
                    g_interpolator.acc=seg.acc;
                    g_interpolator.dec=seg.dec;
                    g_interpolator.v_start=seg.v_start;
                    g_interpolator.v_end=seg.v_end;
                    g_interpolator.virtual_time_ms = 0.0;
                    g_interpolator.current_seg_id_rt = seg.seg_id;  // P0-c: 记录当前段 ID
                    // P2-A: 同步当前段 motion_type 给 RT 倍率数学 (区分 feed/rapid 通道)
                    // 必须在 ms_budget 计算前完成 (本块在 while 主循环内, 下次 cycle 立即生效).
                    // 注意: 第一次进入本块时 is_moving=0, ms_budget 不读 current_motion_type_rt
                    //       (eff_scale 计算有 is_moving 门控), 无 stale read 风险.
                    g_interpolator.current_motion_type_rt = seg.motion_type;
                    // P2-A-4: 镜像精准停标记 (E2E 可观测, 客户端/测试据此识别精准停拐角)
                    g_interpolator.current_seg_is_exact_stop_rt = seg.is_exact_stop;
                    // P0-Laser-Q: 段级工艺标记镜像 (运动段消费时同步)
                    // 运动段 (G00-G03) 的 seg_flags 由 parser M72-M75 modal 快照而来,
                    // HMI 据此判断 "当前切割段是不是引线/微连接".
                    g_interpolator.current_seg_flags_rt = seg.seg_flags;
                    g_interpolator.current_phase = 1;
                    g_interpolator.phase_T_curr = 0.0;
                    g_interpolator.phase_T_next = seg.T1;

                    // 论文1 S10: block 归属切换时打开始刻度 (Snap 与正常段共用)
                    rt_bt_on_segment_load(&seg, cycle);

                    if (seg.T_total > 0.5) {
                        // 正常段: 进入插补消费
                        g_interpolator.is_moving = 1;
                        g_interpolator.v_current = seg.v3 * eff_scale;  // T4 预置 (case 1 会立即覆盖)
                    } else {
                        // 微段 Snap (阶段 1-B 修复死循环):
                        //   T_total ≤ 0.5ms 时无法稳定插补,直接快进到 target_pos。
                        //   必须扣除 ms_budget = seg.T_total (按段时长),
                        //   否则连续 Snap 微段会触发 while 死循环。
                        //   下限 0.001ms 防御 T_total=0 病态值。
                        for (int j = 0; j < AXIS_NUM; j++) {
                            g_interpolator.current_pos[j] = g_interpolator.target_pos[j];
                        }
                        double snap_time = (seg.T_total > 0.001) ? seg.T_total : 0.001;
                        ms_budget -= snap_time;
                        rt_bt_on_segment_done(cycle);   // 论文1 S10: 本周期即完成
                        just_loaded_seg = 1;  // 触发 trace 记录 Snap 落点
                        just_finished_seg = 1;  // 修复 B: 完成周期必须落盘
                        // 不置 is_moving,继续 while 加载下一段
                        continue;
                    }

                    just_loaded_seg = 1;  // 触发 trace 记录新段落点
                }

                // (4) 执行 S 曲线插补消费 (此时 is_moving=1)
                //   两条路径:
                //     A. ms_budget < remaining_time → 停留在本段内部,预算耗尽
                //     B. ms_budget >= remaining_time → 本段结束,扣除预算,继续 while
                {
                    double remaining_time = g_interpolator.T7 - g_interpolator.virtual_time_ms;
                    if (remaining_time < 1e-6) remaining_time = 1e-6;  // 防御 T7≈0

                    if (ms_budget < remaining_time) {
                        // 路径 A: 预算不够走完本段,停留
                        g_interpolator.virtual_time_ms += ms_budget;
                        rt_resolve_scurve_step(eff_scale);  // 解析当前 phase,更新 current_pos/v_current
                        ms_budget = 0.0;  // 预算耗尽,while 退出
                    } else {
                        // 路径 B: 跨段! 本段在本周期内结束
                        g_interpolator.virtual_time_ms = g_interpolator.T7;
                        rt_resolve_scurve_step(eff_scale);  // 末态: s=total_distance, v_current=v_end
                        ms_budget -= remaining_time;
                        g_interpolator.is_moving = 0;  // 标记本段结束,下次 while 加载新段
                        /* 论文1 S10: exclusive-end 刻度 (完成周期 + 1) */
                        rt_bt_on_segment_done(cycle);
                        just_finished_seg = 1;  // 修复 B: 边界周期必须落盘 (见声明处)
                        // P2-A-3: 单段模式 re-arm (运动段完成时)
                        // 读 mode_flags 当前值, 允许 UI 中途 toggle off (下次完成时不再 re-arm).
                        // 设 ms_budget=0 强制 while 退出, 防止本 cycle 内连续吃多段.
                        // 下个 cycle 顶部状态机会检测到 pause_request 并进 HOLD_PAUSED.
                        if (g_interpolator.mode_flags & SMC_MODE_SINGLE_BLOCK) {
                            g_interpolator.pause_request = 1;
                            ms_budget = 0.0;
                        }
                        // while 继续 (若 ms_budget 还有,加载下一段)
                    }
                }
            }  // end while

            if(!is_first_run) overtravel_rt_output();

            // ---- 论文1 S10: 周期级计时累加 ----
            // @Context: 1ms Hard-RT Thread (EtherCAT)
            // @Danger: 仅减法/加法/比较, NO BLOCKING / NO MATH.H / NO PRINTF.
            //   virtual_inc_ms  = 本周期真实推进的虚拟时间 (feedhold 时 eff_scale=0 ⇒ 0)
            //   hold_active     = feedhold 生效 (BRAKING/PAUSED, 与 hold_gate_off 同判据)
            {
                double virt_inc = ms_budget_initial - ms_budget;
                if (virt_inc < 0.0) virt_inc = 0.0;      // 防御 (不应为负)
                int hold_on = (g_interpolator.hold_state == HOLD_BRAKING
                               || g_interpolator.hold_state == HOLD_PAUSED) ? 1 : 0;
                /* eff_scale = 本周期真实时间缩放 (time_scale × override_ratio,
                 *   v1 clamp ≤ 1.0); moving = 段在飞 (override 只对运动段生效)。 */
                /* 手轮模拟不走 block 计时插桩 (虚拟时间比例由手轮决定, 不是规划时长) */
                if (!(g_interpolator.mode_flags & SMC_MODE_HW_VERIFY)) {
                    bt_rt_cycle(cycle, virt_inc, hold_on,
                                (double)cycletime / 1000000.0,
                                eff_scale, g_interpolator.is_moving ? 1 : 0);
                }
            }

            // ---- P2-A-2: Override + Dry-Run "有效输出"计算 (RT 单写者) ----
            // @Context: 1ms Hard-RT Thread (EtherCAT)
            // @Danger: 仅乘法 + 条件赋值, NO BLOCKING / NO MATH.H / NO PRINTF.
            //
            // 设计原因: 主轴倍率必须连续生效 (操作员旋钮实时性要求), 不能只在 seg-load 时乘.
            //          Dry-Run 是工业 prove-out 安全机制: 强制 spindle/coolant/laser 不出力,
            //          让程序空跑验证轨迹不碰撞, 但主轴/激光不实际启动.
            //
            // 计算时机: 在 seg-load while 之后, sim_engine_push / SnapshotHub_Publish 之前.
            //          每 cycle 1 次 (不论段边界), 保证操作员旋钮变化 1 cycle 内可见.
            //
            // 红线合规:
            //   - 仅修改输出镜像, 不改 *_rt 原始模态 (dry_run 关闭后立即恢复正常)
            //   - 不影响 ms_budget (override 时间缩放在前面已完成)
            //   - laser_enable_rt 强制 0 后, laser_rt_apply_aux 不会重开 (emergency_kill 同机制)
            //   2026-12-08: 手轮模拟 (HW_VERIFY) 同样强制 0 — 模拟只看轨迹, 工艺输出不出力
            //   (g_laser_rt → PDO 另有 laser_rt_flush_pdos 的输出闸门兜底)。
            if (g_interpolator.mode_flags & (SMC_MODE_DRY_RUN | SMC_MODE_HW_VERIFY)) {
                // Dry-Run / 手轮模拟: 强制 0
                g_interpolator.eff_spindle_mode_rt  = 0;
                g_interpolator.eff_spindle_rpm_rt   = 0.0;
                g_interpolator.eff_coolant_state_rt = 0;
                g_interpolator.eff_laser_enable_rt  = 0;
            } else {
                // 正常: 应用主轴倍率 (连续生效, 旋钮变化 1 cycle 内可见)
                g_interpolator.eff_spindle_mode_rt  = g_interpolator.spindle_mode_rt;
                g_interpolator.eff_spindle_rpm_rt   = (g_interpolator.spindle_mode_rt != 0)
                    ? g_interpolator.spindle_rpm_rt * g_interpolator.spindle_override_ratio
                    : 0.0;
                g_interpolator.eff_coolant_state_rt = g_interpolator.coolant_state_rt;
                g_interpolator.eff_laser_enable_rt  = g_interpolator.laser_enable_rt;
            }

            // ---- 无锁轨迹探针 + 仿真采集 (阶段 3 精简) ----
            // @Context: 1ms Hard-RT Thread (EtherCAT)
            // @Danger: TraceLogger_Push / sim_engine_push 均无锁非阻塞, 满时静默丢弃。
            //
            // 新架构 (while 消费环) 下的触发语义:
            //   旧版 is_falling_edge 在新架构中失去意义 —— 跨段在 while 内部消化,
            //   退出 while 后的 is_moving 状态可能是 "刚跨完段正在等下一段"
            //   (is_moving=0 但运动未真正结束)。检测 1→0 下降沿会产生大量误触发。
            //
            //   新版触发条件 (二选一):
            //   (a) is_moving == 1            —— 正常连续插补中
            //   (b) just_loaded_seg == 1      —— while 内刚加载过段 (含 Snap 路径)
            //
            //   just_loaded_seg 在 while 内置 1, 此处消费后清 0。
            //   Snap 微段 (T_total ≤ 0.5) 的 v_current 无物理意义,log_velocity 置零。
            int current_is_moving = atomic_load_explicit(&g_interpolator.is_moving,
                                                          memory_order_acquire);
            // P0-Laser: 检查强制日志标志 (parser M30 抢写 g_laser_rt 后置 1)
            // 用途: M30 Step 4 抢写后 RT 静止 (is_moving=0 ∧ just_loaded_seg=0),
            //       should_log=0 → sim_engine_push 不调 → CSV 末尾保留旧值.
            //       force_log=1 时下个 cycle 强制记录一次新状态, 然后自动清 0.
            int force_log = atomic_load_explicit(&g_sim_force_log, memory_order_acquire);
            // Phase B2: M 段等待期间也记录 (dwell/M3/M5 等 freeze 期 is_moving=0 但状态机在变)
            // 不加此项: G04 P1000 dwell 期间 CSV 0 行, 无法验证 dwell power_w=P_base
            int in_mcode_wait = (g_interpolator.is_waiting_mcode != 0);
            // P0-1 fix: JOG 停止落盘补记. jog_active_req 1->0 时 (JogStop / 软限位撞停),
            //   should_log 的 jog 条件立刻失效 -> jog_active=0 那一行永不落盘, CSV 末行
            //   卡在 jog_active=1, 验收看不到归零. 检测下降沿后强制补记 3 个 cycle,
            //   保证 jog_active=0 + jog_axis_idx=-1 至少落盘一次.
            static int prev_jog_active = 0;
            static int jog_stop_flush  = 0;
            int cur_jog_active = atomic_load_explicit(&g_interpolator.jog_active_req,
                                                      memory_order_acquire);
            if (prev_jog_active != 0 && cur_jog_active == 0) {
                jog_stop_flush = 3;
            }
            prev_jog_active = cur_jog_active;
            // MPG: 与 jog_stop_flush 同款 — mpg_active 1->0 下降沿后补记 3 个
            //   cycle, 保证 idle 退出 / ramp-stop 终态 (mpg_active=0) 至少落盘一次。
            static int prev_mpg_active  = 0;
            static int mpg_stop_flush   = 0;
            int cur_mpg_active = g_interpolator.mpg_active;
            if (prev_mpg_active != 0 && cur_mpg_active == 0) {
                mpg_stop_flush = 3;
            }
            prev_mpg_active = cur_mpg_active;
            int should_log_this_cycle = current_is_moving || just_loaded_seg
                                     || just_finished_seg
                                     || force_log || in_mcode_wait
                                     // P0-3: 抬升期间插补器被冻结 (time_scale=0, is_moving=0),
                                     // 但 Z 经 current_cmd_pos 直接抬升且状态机在变
                                     // (0->1->2->3)。若不加此项, 静止后 should_log=0 ->
                                     // 整段抬升轨迹(尤其 PENDING/DONE 瞬时态)漏记,
                                     // CSV 末两列无法验证 0->1->2->3 / 5->50.
                                     || (g_interpolator.safe_lift_state != 0)
                                     // P0-1: JOG/Homing 同理 —— 二者 RT 期间 time_scale=0
                                     // (无段消费, is_moving=0), 但 jog_active 时 z_cmd 每
                                     // cycle 增量、homing_state 0->1->2->3(4) 状态机在变。
                                     // 不加此项则程序结束后静止, should_log=0 -> JOG 轨迹
                                     // 与 homing 状态转换漏记, CSV 末 4 列无法验证.
                                     || (atomic_load_explicit(&g_interpolator.jog_active_req,
                                                              memory_order_acquire) != 0)
                                     || (g_interpolator.homing_state != 0)
                                     // MPG: 手轮期间追目标规划器直接写 current_cmd_pos
                                     // (time_scale=0, is_moving=0), 同理必须显式落盘,
                                     // 否则整段手轮轨迹漏记 (WP6 场景 1/2 取证依赖)。
                                     || (g_interpolator.mpg_active != 0)
                                     // P0-1: JOG 停止下降沿补记 (见上 jog_stop_flush)
                                     || (jog_stop_flush > 0)
                                     || (mpg_stop_flush > 0)
                                     // 越程: trip 之后 is_moving=0 且 JOG/MPG/homing 均被清,
                                     // 但本模块正在写制动/退限轨迹 — 不显式落盘则整段不可见。
                                     || overtravel_moving()
                                     // 手轮模拟: 追目标律按带符号预算直接驱动 virtual_time_ms
                                     // (ms_budget 已被置 0), 段装入/推进须显式落盘。
                                     || (hw_moved != 0);
            if (force_log) {
                atomic_store_explicit(&g_sim_force_log, 0, memory_order_release);
            }
            if (jog_stop_flush > 0) {
                jog_stop_flush--;
            }
            if (mpg_stop_flush > 0) {
                mpg_stop_flush--;
            }

            // 探针速度基准: 物理瞬时速度 v_current
            int is_snap_segment = just_loaded_seg && (g_interpolator.T7 <= 0.5);
            double log_velocity = g_interpolator.v_current;
            if (is_snap_segment || (!current_is_moving && !just_loaded_seg
                                    && !just_finished_seg)) {
                // Snap 微段或完全静止时, log_velocity 强制 0.0
                // ⚠ 修复 B: 段完成周期不算"静止" —— 该周期 v_current 已被
                //   rt_resolve_scurve_step 更新为末态速度 (真实逐周期证据),
                //   若在此清零会把边界行伪造成 v=0, 污染峰值/均匀性分析。
                log_velocity = 0.0;
            }

            // 消费跨周期锁存标志
            int was_loaded = just_loaded_seg;
            just_loaded_seg = 0;
            just_finished_seg = 0;

            // ---- 真实硬件探针: 运动中每 5ms 降采样 + 加载立即记录 ----
            if (!g_sim_mode && should_log_this_cycle
                && (cycle % 5 == 0 || was_loaded)) {
                int idx_x = g_axis_map['X' - 'A'];
                int idx_y = g_axis_map['Y' - 'A'];
                int idx_z = g_axis_map['Z' - 'A'];
                int idx_b = g_axis_map['B' - 'A'];
                int idx_c = g_axis_map['C' - 'A'];
                TraceLogger_Push(
                    cycle,
                    g_interpolator.virtual_time_ms,
                    (idx_x >= 0) ? g_interpolator.current_pos[idx_x] : 0.0,
                    (idx_y >= 0) ? g_interpolator.current_pos[idx_y] : 0.0,
                    (idx_z >= 0) ? g_interpolator.current_pos[idx_z] : 0.0,
                    (idx_b >= 0) ? g_interpolator.current_pos[idx_b] : 0.0,
                    (idx_c >= 0) ? g_interpolator.current_pos[idx_c] : 0.0,
                    log_velocity
                );
            }

            // ---- 仿真模式: 每周期全量轨迹采集 (1ms 精度, 无降采样, 绝不漏 Snap) ----
            // @Context: 1ms Hard-RT Thread
            // @Danger: sim_engine_push 无锁无阻塞, 双缓冲原子交换+sem_post
            // 生产 1:1 完整物理轨迹供上位机 3D 渲染比对
            if (g_sim_mode && should_log_this_cycle) {
                double local_off[3];
                for (int i = 0; i < 3; i++) local_off[i] = g_coord_mgr.active_offset[i];
                int x_idx = g_axis_map['X' - 'A'];
                double off_g54_x = (x_idx >= 0) ? g_coord_mgr.work_offsets[0][x_idx] : 0.0;
                // v2 (2026-07-20): gather home_offset / homing_shift 到栈数组
                //   供 sim_engine_push CSV 暴露 (T1/T2 验证用)
                int32_t ho_dump[AXIS_NUM];
                int32_t hs_dump[AXIS_NUM];
                for (int i = 0; i < AXIS_NUM; i++) {
                    ho_dump[i] = (g_axis[i].slave_count > 0)
                                 ? g_axis[i].home_offset[0] : 0;
                    hs_dump[i] = (g_axis[i].slave_count > 0)
                                 ? g_axis[i].homing_shift[0] : 0;
                }
                sim_engine_push((uint64_t)cycle,
                                g_interpolator.virtual_time_ms,
                                g_interpolator.current_pos,
                                log_velocity,
                                (int)g_coord_mgr.current_coord,
                                g_coord_mgr.current_logical_pos,
                                local_off,
                                off_g54_x,
                                g_interpolator.eff_spindle_mode_rt,
                                g_interpolator.eff_spindle_rpm_rt,
                                g_interpolator.eff_coolant_state_rt,
                                g_interpolator.current_tool_id_rt,
                                // P0-Laser: 7 个激光状态镜像 (从 g_laser_rt 读)
                                g_laser_rt.enable,
                                g_laser_rt.shutter,
                                g_laser_rt.power_w,
                                g_laser_rt.freq_hz,
                                g_laser_rt.gas_select,
                                g_laser_rt.emergency_kill,
                                g_laser_rt.interlock_status,
                                // Phase B1: 当前周期瞬时速度 (供验证 P-v 耦合曲线)
                                g_laser_rt.v_actual_mm_s,
                                // P0-Laser-Q: 状态查询闭环 4 字段
                                g_laser_rt.pierce_count,
                                g_laser_rt.laser_on_time_ms,
                                g_interpolator.current_seg_flags_rt,
                                // is_piercing 派生: G04 dwell (M64) / M76 渐进穿孔等待期间为 1
                                (g_interpolator.is_waiting_mcode &&
                                 (g_interpolator.current_mcode == 64 ||
                                  g_interpolator.current_mcode == 76)) ? 1 : 0,
                                // P0-1: feedhold 光闸 gate
                                g_laser_rt.hold_gate_off,
                                // P0-2: 辅助气压设定
                                g_laser_rt.gas_pressure_bar,
                                // P0-3 SafeLift: 抬升状态机 2 字段
                                g_interpolator.safe_lift_state,
                                (g_safe_lift_cfg.enabled && g_safe_lift_cfg.z_axis_idx >= 0)
                                    ? g_axis[g_safe_lift_cfg.z_axis_idx].current_cmd_pos
                                    : 0.0,
                                // P0-1 Homing + JOG: 状态机 4 字段
                                g_interpolator.homing_state,
                                g_interpolator.homing_axis_idx,
                                atomic_load_explicit(&g_interpolator.jog_active_req,
                                                      memory_order_acquire),
                                g_interpolator.jog_axis_idx,
                                // MPG 手轮: 追目标规划器 4 字段
                                g_interpolator.mpg_active,
                                g_interpolator.mpg_axis_idx,
                                (g_interpolator.mpg_active
                                    && g_interpolator.mpg_axis_idx >= 0
                                    && g_interpolator.mpg_axis_idx < AXIS_NUM)
                                    ? (g_interpolator.mpg_target
                                       - g_axis[g_interpolator.mpg_axis_idx].current_cmd_pos)
                                    : 0.0,
                                (g_interpolator.mpg_axis_idx >= 0
                                 && g_interpolator.mpg_axis_idx < AXIS_NUM
                                 && g_axis[g_interpolator.mpg_axis_idx].max_acc > 0.0)
                                    ? ((double)g_interpolator.mpg_vel_n
                                       * g_axis[g_interpolator.mpg_axis_idx].max_acc
                                       * g_interpolator.mpg_accel_frac * 0.001)
                                    : 0.0,
                                // v2 (2026-07-20): home_offset + homing_shift 暴露
                                ho_dump, hs_dump);
            }

            // ---- P0-a: 状态快照推送 (所有模式, 无条件) ----
            // @Context: 1ms Hard-RT Thread
            // @Danger: SnapshotHub_Publish 仅 atomic store + memcpy, 无锁无阻塞.
            //         不受 should_log_this_cycle / g_sim_mode 约束:
            //         静止时也要推, 让 HMI 看到 alarm/feedhold 状态变化.
            //         g_state / g_parser_ctrl 字段 best-effort 读, 撕裂容忍.
            SnapshotHub_Publish((uint32_t)cycle);

            // ---- P0-1 (2026-09-09): 外围 G/F 信号表 G 区发布 (软 PLC 地基) ----
            // @Context: 1ms Hard-RT Thread
            // @Danger: PeriphBus_PublishG 仅 atomic store + 字段赋值, 无锁无阻塞.
            //          与 SnapshotHub 同约束: 不受 should_log_this_cycle / g_sim_mode
            //          限制, 静止时也发布 (外围侧联动逻辑依赖连续时基).
            // P1.5-1: AI 采样先行 (PublishG 把 g_periph_ai_rt 带入 G 区 ai[4]).
            periph_ai_rt_poll();
            PeriphBus_PublishG((uint32_t)cycle);

            {
                uint32_t rdy_now = atomic_load_explicit(&g_servo_ready_mask, memory_order_relaxed);
                for(int i=0;i<AXIS_NUM;i++){
                    if(!(rdy_now & (1u << i))) continue;   /* 未就绪轴不检测; 他轴故障不屏蔽本轴 */
                    if(g_axis[i].slave_count>=2&&g_axis[i].enable_sync_alarm){
                        int slave_1=g_axis[i].slave_ids[0], slave_2=g_axis[i].slave_ids[1];
                        // v2 (2026-07-20): gantry 同步检测公式加 - homing_shift
                        int64_t skew=rt_feedback(&g_axis[i],0)-rt_feedback(&g_axis[i],1);
                        if(skew<0) skew=-skew;
                        int32_t diff=skew>INT32_MAX?INT32_MAX:(int32_t)skew;
                        if(diff>g_axis[i].sync_max_err_pulse){
                           rt_log("同步异常！轴%d 从站%d与%d位置差%d超过最大误差%d", i, slave_1, slave_2, diff, g_axis[i].sync_max_err_pulse);
                           atomic_store_explicit(&g_sys_alarm_state, 1, memory_order_release);
                           EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x0001, diff,
                                            "gantry sync err: position diff exceeds max");
                           continue;
                        }

                        if(diff>g_axis[i].sync_tolerance_pulse){
                            g_axis[i]._current_sync_timer++;
                            if(g_axis[i]._current_sync_timer>g_axis[i].sync_err_time_ms){
                                rt_log("同步报警！轴%d 从站%d与%d差%d持续%dms超限%d", i, slave_1, slave_2, diff, g_axis[i]._current_sync_timer, g_axis[i].sync_err_time_ms);
                                atomic_store_explicit(&g_sys_alarm_state, 1, memory_order_release);
                                EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x0001, diff,
                                                 "gantry sync err: persistent tolerance breach");
                            }
                        }else{
                            g_axis[i]._current_sync_timer=0;
                        }
                    }
                }
            }

            // ---- 非阻塞 M 代码等待计时 (阶段 2 保留) ----
            // 段加载逻辑已移到 while 消费环,此处仅保留 mcode_wait_timer 递增。
            // P0-1: hold_gate_off 冻结门 — feedhold 刹车/暂停期间计时与完成判定
            //       整体冻结 (闸关不计时), 防止暂停时 M64/M76 穿孔"盲走完"。
            //       RESUMING 继续计时 (闸已开, 与 laser_on_time 累加语义一致)。
            if(g_all_axis_op_ready && g_interpolator.is_waiting_mcode
               && !g_laser_rt.hold_gate_off){
                if(g_interpolator.mcode_wait_timer < INT32_MAX) {
                    g_interpolator.mcode_wait_timer++;
                }
                int wait_target_ms;
                switch(g_interpolator.current_mcode){
                    // ---- P1': 按语义分类的等待时间 ----
                    case 3:  wait_target_ms=2000; break;  // M3 spindle CW 加速
                    case 4:  wait_target_ms=2000; break;  // M4 spindle CCW
                    case 5:  wait_target_ms=1500; break;  // M5 spindle stop (含减速)
                    case 6:  wait_target_ms=3000; break;  // M6 换刀 (sim 中占位)
                    case 7:  wait_target_ms=500;  break;  // M7 mist coolant
                    case 8:  wait_target_ms=500;  break;  // M8 flood coolant
                    case 9:  wait_target_ms=500;  break;  // M9 coolant off
                    case 19: wait_target_ms=1000; break;  // M19 spindle orient
                    // ---- Phase B2: G04 dwell (M64 段携带 dwell_ms 在 p_value) ----
                    case 64: wait_target_ms = (int)(g_interpolator.mcode_p_value_ms + 0.5);
                             if(wait_target_ms < 1) wait_target_ms = 1;
                             if(wait_target_ms > MCODE_WAIT_TIMEOUT_MS)
                                 wait_target_ms = MCODE_WAIT_TIMEOUT_MS;
                             break;
                    // ---- P1-4 (2026-09-03): M76 渐进穿孔 ----
                    // mcode_p_value_ms=级数 (parser 传), pierce_stage_idx=当前台阶,
                    // 每级停留取台阶表; 台阶推进在下方完成判定分支。
                    case 76: wait_target_ms = g_laser_cfg.pierce_table[
                                     g_interpolator.pierce_stage_idx].dwell_ms;
                             if(wait_target_ms < 1) wait_target_ms = 1;
                             if(wait_target_ms > MCODE_WAIT_TIMEOUT_MS)
                                 wait_target_ms = MCODE_WAIT_TIMEOUT_MS;
                             break;
                    // ---- P1-3 (2026-09-12): M80-M89 PLC 域 M 码 ----
                    // 等待 PLC 的 F_MCODE_FIN == 码值 (VM 侧 strobe 上升沿已清 FIN,
                    // 防止上一次握手的 stale FIN 重触发); 5000ms (绝对超时) 未 FIN
                    // → 软停机 + 事件 0x0005。FIN 到达即可完成, 不等 timer。
                    case 80: case 81: case 82: case 83: case 84:
                    case 85: case 86: case 87: case 88: case 89:
                             wait_target_ms = MCODE_WAIT_TIMEOUT_MS;
                             break;
                    default: wait_target_ms=500;  break;
                }
                /* P1-3: PLC 域 M 码 FIN 提前完成判定 (早于超时门) */
                int plc_fin_done = 0;
                if (g_interpolator.current_mcode >= 80
                    && g_interpolator.current_mcode <= 89) {
                    uint16_t fin = atomic_load_explicit(
                        &PeriphBus_GetF()->mcode_fin, memory_order_acquire);
                    plc_fin_done = ((int)fin == g_interpolator.current_mcode);
                }
                if(plc_fin_done ||
                   g_interpolator.mcode_wait_timer >= wait_target_ms ||
                   g_interpolator.mcode_wait_timer >= MCODE_WAIT_TIMEOUT_MS){
                    // P1-3: PLC 域 M 码超时 (非 FIN 完成) → 软停机 + 事件 (常量串, RT 安全)
                    if (g_interpolator.current_mcode >= 80
                        && g_interpolator.current_mcode <= 89 && !plc_fin_done) {
                        atomic_store_explicit(&g_sys_alarm_state, 1,
                                              memory_order_release);
                        EventLogger_Push(SEVERITY_ALARM, SOURCE_PLC, 0x0005,
                                         g_interpolator.current_mcode,
                                         "PLC-domain M-code FIN timeout (5000ms)");
                    }
                    // ---- P1-4 (2026-09-03): M76 台阶推进 ----
                    // 未到最后一级: 切换下一级 (timer 清 0 复用本屏障, 不引入第二
                    // 计时器); pierce_count 只在整体完成时 +1 (一次渐进穿孔计 1 次)。
                    // @Context: 1ms Hard-RT Thread
                    // @Danger: 仅 int 赋值 + apply_pierce_stage (数组读+赋值)
                    if (g_interpolator.current_mcode == 76
                        && g_interpolator.pierce_stage_idx
                           < (int)(g_interpolator.mcode_p_value_ms + 0.5) - 1) {
                        g_interpolator.pierce_stage_idx++;
                        laser_rt_apply_pierce_stage(g_interpolator.pierce_stage_idx);
                        g_interpolator.mcode_wait_timer = 0;
                    } else {
                        g_interpolator.is_waiting_mcode=0;
                        g_interpolator.mcode_wait_timer=0;
                        // P0-Laser-Q: M64 (G04 dwell) 完成时累计穿孔次数
                        // @Context: 1ms Hard-RT Thread
                        // @Danger: 仅 int32 ++, 无 malloc/阻塞/math.h
                        // 必须判 current_mcode==64: 该完成分支处理所有 M 段 (M0/M1/M60-M75),
                        // 只有 M64 (G04 dwell 转换来的穿孔段) 才算穿孔.
                        if (g_interpolator.current_mcode == 64) {
                            g_laser_rt.pierce_count++;
                        }
                        // P1-4: M76 整体完成 — 计数 + 回 -1 + 恢复段快照切割参数
                        // (穿孔期 apply_pierce_stage 覆盖了 M67/M68 值, 此处切回;
                        //  laser_*_w_rt 在 M 段加载时已从 seg.aux 快照, 单写者本线程)
                        if (g_interpolator.current_mcode == 76) {
                            g_laser_rt.pierce_count++;
                            g_interpolator.pierce_stage_idx = -1;
                            g_laser_rt.P_base_w = g_interpolator.laser_power_w_rt;
                            g_laser_rt.power_w  = g_interpolator.laser_power_w_rt;
                            g_laser_rt.freq_hz  = g_interpolator.laser_freq_hz_rt;
                        }
                        // P2-A-3: 单段模式 re-arm (M 段完成时)
                        // M 段 (M3/M5/M8/M64 dwell 等) 完成后, 若 single_block 模式,
                        // 设 pause_request=1, 下个 cycle 进 HOLD_PAUSED 等 Cycle Start.
                        if (g_interpolator.mode_flags & SMC_MODE_SINGLE_BLOCK) {
                            g_interpolator.pause_request = 1;
                        }
                    }
                }
            }

            // ---- 坐标系管理器更新 (阶段 2 保留) ----
            // H-1 修复: 不再读 g_coord_mgr.work_offsets[idx] (那张表可被 parser 中途写污染),
            // 改读 RT 单写者的 active_offset (段消费时已 = seg.wcs_offset_snap)。
            // G53 段的 active_offset 全零,等价于"逻辑坐标 = 机械坐标",不再需要分支。
            // P1 (2026-09-07) G68.2: 倾斜面激活时 XYZ 反推 p = Rᵀ·(g53 − offset)
            //   (R 行主序, 列=[u v n]; Rᵀ 取列即行 — 纯乘加, 无 math.h libcall);
            //   旋转轴 B/C 仍线性减法; 未激活时走原语句 (字节等价)。
            // @Context: 1ms Hard-RT Thread
            // @Danger: 仅数组读 + 乘加赋值, 无 malloc/阻塞/math.h/printf
            {
                /* 逐轴更新 (2026-11-27): 就绪轴跟随插补器, 锁存轴取锚定指令位 (物理位置),
                 * 握手/总线故障中的轴保持上次值 — 他轴故障不再冻结整机坐标显示 */
                uint32_t rdy_now = atomic_load_explicit(&g_servo_ready_mask, memory_order_relaxed);
                uint32_t lt_now  = atomic_load_explicit(&g_servo_latched_mask, memory_order_relaxed);
                for(int j=0;j<AXIS_NUM;j++){
                    if(rdy_now & (1u << j))
                        g_coord_mgr.current_g53_pos[j]=g_interpolator.current_pos[j];
                    else if(lt_now & (1u << j))
                        g_coord_mgr.current_g53_pos[j]=g_axis[j].current_cmd_pos;
                    else if(atomic_load_explicit(&g_axis[j].home_offset_anchored,
                                                  memory_order_relaxed))
                        /* 参考点 (2026-12-03): 已锚定未使能的轴位置自锚定起即为实测值
                         * (绝对式轴上电位置非零), 显示不再等到使能 */
                        g_coord_mgr.current_g53_pos[j]=g_interpolator.current_pos[j];
                }
                if(!g_coord_mgr.active_tilt){
                    for(int j=0;j<AXIS_NUM;j++){
                        g_coord_mgr.current_logical_pos[j]=g_coord_mgr.current_g53_pos[j]
                                                           - g_coord_mgr.active_offset[j];
                    }
                }else{
                    int xi = g_axis_map['X' - 'A'];
                    int yi = g_axis_map['Y' - 'A'];
                    int zi = g_axis_map['Z' - 'A'];
                    for(int j=0;j<AXIS_NUM;j++){
                        g_coord_mgr.current_logical_pos[j]=g_coord_mgr.current_g53_pos[j]
                                                           - g_coord_mgr.active_offset[j];
                    }
                    if(xi >= 0 && yi >= 0 && zi >= 0){
                        const double *R = g_coord_mgr.active_tilt_rot;
                        double dx = g_coord_mgr.current_g53_pos[xi] - g_coord_mgr.active_offset[xi];
                        double dy = g_coord_mgr.current_g53_pos[yi] - g_coord_mgr.active_offset[yi];
                        double dz = g_coord_mgr.current_g53_pos[zi] - g_coord_mgr.active_offset[zi];
                        g_coord_mgr.current_logical_pos[xi] = R[0]*dx + R[3]*dy + R[6]*dz;
                        g_coord_mgr.current_logical_pos[yi] = R[1]*dx + R[4]*dy + R[7]*dz;
                        g_coord_mgr.current_logical_pos[zi] = R[2]*dx + R[5]*dy + R[8]*dz;
                    }
                }
            }

            /* 总线故障锁存判定 (在逐轴状态机之前):
             * 实机 = wkc 连续 SERVO_WKC_FAULT_MS 周期不符; sim = 测试钩子注入 */
            if (atomic_load_explicit(&g_servo_bus_fault, memory_order_acquire) == 0) {
                int wkc_bad = g_sim_mode
                    ? (atomic_load_explicit(&g_servo_sim_bus_inject, memory_order_acquire) != 0)
                    : (inOP && atomic_load_explicit(&g_wkc_bad_ms, memory_order_relaxed)
                                >= SERVO_WKC_FAULT_MS);
                if (wkc_bad) rt_servo_bus_fault_latch();
            }
            int bus_fault_now = (atomic_load_explicit(&g_servo_bus_fault, memory_order_acquire) != 0);

            /* ================================================================
             * 逐轴 CiA402 伺服状态机 (RT 单写者; 2026-11-27 改为逐轴独立)
             *   cia_step: 0 Shutdown / 1 Switch on / 2 Enable op / 3 运行 /
             *             4 故障取证 (整轴撤销使能, 等诊断线程读回 0x603F) /
             *             5 锁存 (等 System.Reset) / 6 故障复位等待
             *   - 晋升与故障判定看轴内全部从站 (双驱轴从驱故障同样检出)
             *   - 每轴独立走到终态 (3 就绪 / 5 锁存), 他轴故障不阻塞本轴使能
             *   - 未配置从站的轴不参与 (配置轴数 < AXIS_NUM 时其余轴跳过)
             *   汇总: g_servo_ready_mask / g_servo_latched_mask / g_servo_config_mask,
             *         g_all_axis_op_ready = 就绪掩码覆盖全部已配置轴
             * @Context: 1ms Hard-RT Thread (EtherCAT)
             * @Danger: 仅整数运算 + 常量串 EventLogger_Push, NO BLOCKING / MATH.H / PRINTF / MALLOC
             * ================================================================ */
            uint32_t ready_mask=0, latched_mask=0, config_mask=0;

            for(int i=0;i<AXIS_NUM;i++){
                int nsl=g_axis[i].slave_count;
                if(nsl<1||nsl>MAX_SLAVES_PER_AXIS||g_axis[i].slave_ids[0]<=0){
                    g_axis[i].servo_state=SERVO_IDLE;
                    g_axis[i].is_enabled=0;
                    continue;
                }
                config_mask|=(1u<<i);

                /* 主驱实际位置缓存 (诊断用: 指令位 vs 实际位; 总线故障期间为残留值) */
                g_axis[i].actual_pos = axis_pdo_read_pos(g_axis[i].slave_ids[0]);

                /* 轴内各从站状态字快照; 任一从站故障位置位即判该轴故障 */
                int err_sub=-1;
                int disabled_sub=-1;
                for(int s=0;s<nsl;s++){
                    uint16_t sws=axis_pdo_read_sw(g_axis[i].slave_ids[s]);
                    g_axis[i].status_word[s]=sws;
                    if(disabled_sub<0 && (sws & SW_MASK)!=SW_OP_ENABLED) disabled_sub=s;
                    if(err_sub<0&&(sws&SW_ERROR)) err_sub=s;
                }
                int has_err=(err_sub>=0);

                if(bus_fault_now){
                    /* 总线故障锁存: 状态字是上一帧残留, 不可信。状态机停推进,
                     * PDO 输出保持上一周期写入值 (本周期不写) */
                    g_axis[i].servo_state=SERVO_BUS_FAULT;
                    g_axis[i].is_enabled=0;
                    continue;
                }
                if(g_axis[i].servo_state==SERVO_BUS_FAULT){
                    /* 总线故障刚解除: 从 Shutdown 重新握手 */
                    g_axis[i].cia_step=0;
                    g_axis[i].cia_step_delay=0;
                    g_axis[i].enable_wait_ms=0;
                    g_axis[i].servo_state=SERVO_IDLE;
                }

                /* 人工复位 (System.Reset): 清重试计数; 锁存轴回 case 0, 握手中的轴重新计时 */
                if(atomic_load_explicit(&g_axis[i].fault_reset_req,memory_order_acquire)){
                    atomic_store_explicit(&g_axis[i].fault_reset_req,0,memory_order_release);
                    g_axis[i].retry_count=0;
                    if(g_axis[i].cia_step==5){
                        g_axis[i].cia_step=0;
                        g_axis[i].cia_step_delay=0;
                        rt_log("[CiA402] %s 人工复位, 重新使能",g_axis[i].axis_name);
                    }
                    g_axis[i].enable_wait_ms=0;
                }

                if(is_first_run || (!fresh_positions && g_axis[i].cia_step<3)){
                    for(int s=0;s<nsl;s++){
                        int sid=g_axis[i].slave_ids[s];
                        axis_pdo_write(sid,CW_SHUTDOWN,axis_pdo_read_pos(sid));
                    }
                    g_axis[i].cia_step=0;
                    g_axis[i].cia_step_delay=0;
                    g_axis[i].is_enabled=0;
                    continue;
                }
                int prior_step=g_axis[i].cia_step;
                int first_enable=prior_step==2 && g_axis[i].cia_step_delay==0;
                if(g_axis[i].cia_step_delay<INT32_MAX-1) g_axis[i].cia_step_delay++;

                /* 参考点 (2026-12-03): SMC_SetReference 重标请求 — 轴循环内执行, 同一周期先改
                 * 偏移再写 PDO, 指令脉冲逐脉冲不变 (纯坐标重标, 无物理影响)。
                 *   lp_base: 仅在 case 3 保持中取当前指令位。
                 *   同一个 Δ 加到每个从站的 homing_shift → PDO 目标不变,
                 *   主从逻辑偏差保持 (同步监控不被致盲)。home_offset 不动 (CLAUDE.md 红线)。
                 * @Danger: 仅四则/比较/整数转换, 无 math.h/malloc/printf/IO。 */
                int pending_ref=1;
                if(atomic_load_explicit(&g_axis[i].ref_set_req,memory_order_acquire)==1 &&
                   atomic_compare_exchange_strong_explicit(&g_axis[i].ref_set_req,&pending_ref,4,
                                                           memory_order_acq_rel,memory_order_acquire)){
                    int quiet = fresh_positions && !has_err && disabled_sub<0 && axis_pair_aligned(i) &&
                                g_axis[i].cia_step==3 && g_axis[i].cia_step_delay>1 &&
                                !atomic_load_explicit(&g_axis[i].position_blocked,memory_order_acquire) &&
                                atomic_load_explicit(&g_interpolator.is_moving,memory_order_relaxed)==0
                             && g_interpolator.homing_state!=1 && g_interpolator.homing_state!=2
                             && g_interpolator.safe_lift_state==0
                             && g_interpolator.jog_axis_idx!=i
                             && g_interpolator.mpg_active==0
                             && !g_axis[i].hold_fixed
                             && atomic_load_explicit(&g_sys_alarm_state,memory_order_relaxed)==0
                             && !overtravel_locked() && !overtravel_moving()
                             && g_axis[i].pulse_per_unit>1e-6;
                    if(!quiet){
                        atomic_store_explicit(&g_axis[i].ref_set_req,3,memory_order_release);
                    }else{
                        double ppu=g_axis[i].pulse_per_unit;
                        double np=g_axis[i].ref_set_pos*ppu;
                        double cp=g_axis[i].current_cmd_pos*ppu;
                        int valid=np>=INT32_MIN && np<=INT32_MAX && cp>=INT32_MIN && cp<=INT32_MAX;
                        int64_t lp_new=valid?(int64_t)(np>=0?np+0.5:np-0.5):0;
                        int64_t lp_base=valid?(int64_t)(cp>=0?cp+0.5:cp-0.5):0;
                        int64_t dd=lp_base-lp_new;
                        for(int s=0;s<nsl;s++){
                            int64_t shift=g_axis[i].homing_shift[s]+dd;
                            int64_t offset=g_axis[i].home_offset[s]+shift;
                            if(shift<INT32_MIN || shift>INT32_MAX || offset<INT32_MIN ||
                               offset>INT32_MAX || offset==PS_TODO_I ||
                               !axis_span_fits(&g_axis[i],offset+(s?g_axis[i].standby_trim:0))) valid=0;
                        }
                        if(!valid){
                            atomic_store_explicit(&g_axis[i].ref_set_req,3,memory_order_release);
                        }else{
                            atomic_store_explicit(&g_axis[i].referenced,0,memory_order_release);
                            for(int s=0;s<nsl;s++){
                                g_axis[i].homing_shift[s]+=dd;
                                g_axis[i].ref_set_result[s]=g_axis[i].home_offset[s]
                                                           +g_axis[i].homing_shift[s];
                            }
                            g_axis[i].current_cmd_pos=g_axis[i].ref_set_pos;
                            g_interpolator.current_pos[i]=g_axis[i].ref_set_pos;
                            g_interpolator.target_pos[i]=g_axis[i].ref_set_pos;
                            g_interpolator.start_pos[i]=g_axis[i].ref_set_pos;
                            overtravel_rt_reanchor(i);
                            atomic_store_explicit(&g_axis[i].ref_set_req,2,memory_order_release);
                        }
                    }
                }

                int32_t output_cw=CW_ENABLE_OP;

                switch(g_axis[i].cia_step){
                    case 0:
                    /* 逐轴使能 (2026-11-27): 握手期故障 (含驱动器带锁存故障重启, 原 F8 场景)
                     * 路由到 case 4 取证 → 自动复位 (上限 SERVO_FAULT_RETRY_MAX 次) →
                     * 回 case 0 全握手; 超限锁存等 System.Reset。判定看轴内全部从站。 */
                    if(has_err){
                        rt_servo_fault_enter(i, SERVO_FAULT_STAGE_INIT, err_sub);
                        output_cw = CW_SHUTDOWN;
                        break;
                    }
                    output_cw=CW_SHUTDOWN;
                    if(g_axis[i].cia_step_delay==1){
                        rt_axis_anchor_cmd(&g_axis[i]);
                        g_axis[i].servo_state = SERVO_ENABLING;
                    }
                    if(rt_servo_enable_timed_out(&g_axis[i])){
                        rt_servo_timeout_latch(i);
                        output_cw = CW_SHUTDOWN;
                        break;
                    }
                    if(g_axis[i].cia_step_delay>50&&rt_axis_all_sw(&g_axis[i], SW_SHUTDOWN_RDY)){
                        g_axis[i].cia_step++;
                        g_axis[i].cia_step_delay=0;
                    }
                    break;

                    case 1:
                    /* 握手期故障: 同 case 0 (取证 → 自动复位 → 超限锁存) */
                    if(has_err){
                        rt_servo_fault_enter(i, SERVO_FAULT_STAGE_INIT, err_sub);
                        output_cw = CW_SHUTDOWN;
                        break;
                    }
                    output_cw=CW_SWITCH_ON;
                    if(g_axis[i].cia_step_delay==1){
                        rt_axis_anchor_cmd(&g_axis[i]);
                        g_axis[i].servo_state = SERVO_ENABLING;
                    }
                    if(rt_servo_enable_timed_out(&g_axis[i])){
                        rt_servo_timeout_latch(i);
                        output_cw = CW_SHUTDOWN;
                        break;
                    }
                    if(g_axis[i].cia_step_delay>50&&rt_axis_all_sw(&g_axis[i], SW_SWITCHED_ON)){
                        if(llabs(timeerror)<80000){
                            g_axis[i].cia_step++;
                            g_axis[i].cia_step_delay=0;
                        }
                    }
                    break;

                    case 2:
                    /* 握手期故障: 同 case 0 (取证 → 自动复位 → 超限锁存) */
                    if(has_err){
                        rt_servo_fault_enter(i, SERVO_FAULT_STAGE_INIT, err_sub);
                        output_cw = CW_SHUTDOWN;
                        break;
                    }
                    output_cw=CW_ENABLE_OP;
                    if(g_axis[i].cia_step_delay==1){
                        rt_axis_anchor_cmd(&g_axis[i]);
                        g_axis[i].servo_state = SERVO_ENABLING;
                    }
                    if(rt_servo_enable_timed_out(&g_axis[i])){
                        rt_servo_timeout_latch(i);
                        output_cw = CW_SHUTDOWN;
                        break;
                    }
                    if(rt_axis_all_sw(&g_axis[i], SW_OP_ENABLED)){
                        g_axis[i].cia_step_delay++;
                        if(g_axis[i].cia_step_delay>50){
                            g_axis[i].cia_step_delay=0;
                            g_axis[i].cia_step=3;

                            rt_axis_anchor_cmd(&g_axis[i]);
                            api_sync_planner_cursor();
                            g_axis[i].op_stable_ms=0;
                            g_axis[i].hold_fixed = g_axis[i].fault_seen && g_interpolator.is_moving;
                            if(g_axis[i].fault_seen){
                                g_axis[i].fault_seen=0;
                                EventLogger_Push(SEVERITY_INFO, SOURCE_DRIVE, 0x0054, i,
                                                 "servo re-enabled after fault reset");
                            }
                        }
                    }
                    break;

                    case 3:
                    output_cw=CW_ENABLE_OP;

                    // 驱动器故障检测：必须在跟随误差监控之前。轴内任一从站故障位置位
                    // (如 AL009) 即转 case 4 取证 (整轴撤销使能) → 自动复位 → 重新使能。
                    // 绝对禁止在此处置 is_moving=0！仅触发报警，让虚拟时间轴平滑刹车。
                    if(has_err || disabled_sub>=0){
                        rt_servo_fault_enter(i, SERVO_FAULT_STAGE_RUN, has_err ? err_sub : disabled_sub);
                        atomic_store_explicit(&g_sys_alarm_state, 1, memory_order_release);
                        rt_jog_abort_on_alarm();   /* F2: 报警同步中止 JOG */
                        output_cw = CW_SHUTDOWN;
                        break;
                    }
                    // 稳定运行满 SERVO_STABLE_MS: 本轮自动复位次数清零 (间歇故障各算一轮)
                    if(g_axis[i].op_stable_ms < SERVO_STABLE_MS
                       && ++g_axis[i].op_stable_ms == SERVO_STABLE_MS){
                        g_axis[i].retry_count = 0;
                    }

                    if(g_axis[i].cia_step_delay==1){
                        int64_t primary_pulse = (int64_t)g_axis[i].enable_hold[0]
                                              - (int64_t)g_axis[i].home_offset[0]
                                              - (int64_t)g_axis[i].homing_shift[0];

                        double ppu = g_axis[i].pulse_per_unit;
                        g_axis[i].current_cmd_pos = (ppu > 1e-6) ? (double)primary_pulse / ppu : 0.0;
                        // 仅在插补器完全静止时才同步位置，运动/刹车中禁止覆写 current_pos！
                        // 否则插补器下一周期会用 start_pos + dir_vec*ratio 覆盖回来，产生位置阶跃。
                        if(!g_interpolator.is_moving) {
                            g_interpolator.current_pos[i] = g_axis[i].current_cmd_pos;
                        }
                        /* 越程: 该锚定把指令位跳到实际位置 — 速度包络守护须同步重锚定 (否则误报
                         * 0x0062); 越程锁定中则让该轴保持在反馈位, 不再回到过期的制动终点。 */
                        overtravel_rt_reanchor(i);
                        /* 故障后重新使能且插补器刹停在段中: 撤销使能期间轴可能已被外力挪动,
                         * 此时追随插补器冻结位 = 上电瞬间跳回。指令位固定在重锚定值,
                         * 直到运动恢复 (报警复位会先把两侧位置重新同步)。 */
                    }else if(g_axis[i].hold_fixed){
                        if(g_interpolator.hold_state == HOLD_NORMAL
                           && atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire) == 0){
                            g_axis[i].hold_fixed = 0;   // 运动已恢复, 回到追随插补器
                        }
                    }else{
                        // 无论是否报警，只要轴在 case 3（健康运行），就必须追随插补器！
                        // 插补器已在报警时启动 HOLD_BRAKING 平滑减速，健康轴必须跟随减速，
                        // 否则等于硬停，违背平滑急停设计。
                        g_axis[i].current_cmd_pos=g_interpolator.current_pos[i];
                    }

                    // 跟随误差监控：直接从驱动器 TxPDO 0x60F4 读取（驱动器自身计算，无坐标系偏移风险）
                    // F7 (2026-08-28): 真回零窗口豁免 — 仅未来 method 1-19 (HM 开关回零):
                    // HM 模式下驱动器重定义坐标系, 0x60F4 变成"残留目标 vs 新坐标"的
                    // 全量伪偏差 (X 回零实测伪偏差 = 轴绝对位置, 必超硬限而轴没动)。
                    // v1.5 m35 (RT 运动块, 驱动器全程 CSP 不切模式) 无伪偏差,
                    // 监控保持激活 — m35 回零途中的真实堵转照样要抓。
                    if (g_interpolator.homing_state == 2
                        && g_interpolator.homing_axis_idx == i
                        && g_interpolator.homing_method_in_use != 35) {
                        g_axis[i]._follow_err_timer = 0;
                        /* 豁免窗口: 边沿锁存一并清零, 窗口结束后重新武装 */
                        g_axis[i]._follow_err_warn_latched = 0;
                        g_axis[i]._follow_err_hard_latched = 0;
                    } else {
                        int32_t abs_err=axis_peak_follow_error(i);
                        if(abs_err>FOLLOW_ERR_MAX_PULSE){
                            g_interpolator.is_moving = 0;
                            g_interpolator.is_waiting_mcode = 0;
                            atomic_store_explicit(&g_sys_alarm_state, 1, memory_order_release);
                            /* 边沿锁存 (2026-12-05): 持续超差期间只推一条事件 + 一条 rt_log。
                             * 修复前 1ms/条 冲刷 1024 事件环 (≈1s) 并把首因报警挤出,
                             * rt_log 同样每周期刷屏。误差回落即重新武装。 */
                            if(!g_axis[i]._follow_err_hard_latched){
                                g_axis[i]._follow_err_hard_latched=1;
                                g_axis[i]._follow_err_warn_latched=1;   /* 同源超差, 不再重复推警告 */
                                rt_log("[跟随误差] %s 硬限超差 %d 脉冲",g_axis[i].axis_name,abs_err);
                                EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x0003, abs_err,
                                                 axis_msg(k_ferr_hard_msg, g_axis[i].axis_name));
                            }
                            rt_jog_abort_on_alarm();   /* F2: 报警同步中止 JOG */
                        }else if(abs_err>FOLLOW_ERR_WARN_PULSE){
                            g_axis[i]._follow_err_timer++;
                            g_axis[i]._follow_err_hard_latched=0;   /* 已退出硬限带 → 硬限重新武装 */
                            if(g_axis[i]._follow_err_timer>=FOLLOW_ERR_WARN_TIME_MS){
                                atomic_store_explicit(&g_sys_alarm_state, 1, memory_order_release);
                                if(!g_axis[i]._follow_err_warn_latched){
                                    g_axis[i]._follow_err_warn_latched=1;
                                    rt_log("[跟随误差] %s 警告持续 %dms",g_axis[i].axis_name,g_axis[i]._follow_err_timer);
                                    EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x0004, abs_err,
                                                     axis_msg(k_ferr_warn_msg, g_axis[i].axis_name));
                                }
                            }
                        }else{
                            g_axis[i]._follow_err_timer=0;
                            g_axis[i]._follow_err_warn_latched=0;
                            g_axis[i]._follow_err_hard_latched=0;
                        }
                    }   /* F7 else (非回零窗口) 结束 */

                    break;

                    case 4:
                    /* 故障取证 (2026-11-27): 整轴撤销使能, 等诊断线程读回 0x603F 故障码
                     * (上限 SERVO_FAULT_PROBE_MS) 再复位 — 故障码是排障线索, 复位即被驱动器清除。
                     * 自动复位次数未超限 → case 6 发 FAULT_RESET; 超限 → case 5 锁存等人工复位。 */
                    output_cw = CW_SHUTDOWN;
                    rt_axis_anchor_cmd(&g_axis[i]);   // 命令位置咬住实际位置, 防恢复瞬间飞车追位
                    if(atomic_load_explicit(&g_axis[i].fault_probe_done,memory_order_acquire)
                       || g_axis[i].cia_step_delay >= SERVO_FAULT_PROBE_MS){
                        if(g_axis[i].retry_count < SERVO_FAULT_RETRY_MAX){
                            g_axis[i].retry_count++;
                            g_axis[i].cia_step=6;
                            g_axis[i].cia_step_delay=0;
                        }else{
                            g_axis[i].cia_step=5;
                            g_axis[i].cia_step_delay=0;
                            g_axis[i].servo_state=SERVO_FAULT_LATCHED;
                            EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x000F, i,
                                             "servo fault latched: auto reset exhausted, Reset required");
                            /* 再触发一次诊断: 诊断线程据此补一条带故障码的锁存报警文字 */
                            atomic_fetch_add_explicit(&g_axis[i].fault_seq, 1, memory_order_release);
                        }
                    }
                    break;

                    case 6:
                    /* 故障复位等待: 故障位清除 → 回 case 0 全握手;
                     * SERVO_FAULT_RESET_WAIT_MS 内未清除 = 复位无效, 回 case 4 重试 (次数在彼处用尽) */
                    output_cw = CW_FAULT_RESET;
                    if(!has_err){
                        g_axis[i].cia_step=0;
                        g_axis[i].cia_step_delay=0;
                        g_axis[i].enable_wait_ms=0;
                        rt_log("[CiA402] %s 故障已清除，重新使能", g_axis[i].axis_name);
                    }else if(g_axis[i].cia_step_delay >= SERVO_FAULT_RESET_WAIT_MS){
                        g_axis[i].cia_step=4;
                        g_axis[i].cia_step_delay=SERVO_FAULT_PROBE_MS;   // 故障码未变, 不必再取证
                    }
                    break;

                    case 5:
                    /* 锁存: 不再自动复位, 等 System.Reset (fault_reset_req 在 switch 之前处理) */
                    output_cw = 0x0000;
                    rt_axis_anchor_cmd(&g_axis[i]);
                    break;

                    default:
                    g_axis[i].cia_step=0;
                    g_axis[i].cia_step_delay=0;
                    output_cw=CW_SHUTDOWN;
                    break;
                }

                /* During every handshake hold each side's first enable sample.
                 * On entry to normal CSP retain only the accepted differential.
                 * The same path covers fault reset and bus recovery. */
                int32_t staged[MAX_SLAVES_PER_AXIS];
                int entering=prior_step==2 || (prior_step==3 && g_axis[i].cia_step_delay==1);
                if(output_cw==CW_ENABLE_OP){
                    int valid=entering ? (fresh_positions && rt_enable_positions(i,first_enable,staged))
                                       : rt_motion_targets(&g_axis[i],staged);
                    if(!valid){
                        rt_position_latch(i);
                        output_cw=CW_SHUTDOWN;
                    }else if(entering){
                        atomic_store_explicit(&g_axis[i].position_blocked,0,memory_order_release);
                    }
                }
                if(output_cw!=CW_ENABLE_OP)
                    for(int s=0;s<nsl;s++) staged[s]=axis_pdo_read_pos(g_axis[i].slave_ids[s]);

                /* 就绪 / 锁存掩码汇总 */
                if(g_axis[i].cia_step!=3){
                    g_axis[i].is_enabled=0;
                    if(g_axis[i].cia_step==5) latched_mask|=(1u<<i);
                }else{
                    ready_mask|=(1u<<i);
                    g_axis[i].is_enabled=1;
                    g_axis[i].servo_state=SERVO_OP_ENABLED;
                }

                /* P0-1 Homing: 该轴 RUNNING 时跳过 CSP PDO 写入 — 仅限驱动器侧接管
                 * 的 method (未来 1-19 真 HM 开关回零需写保护窗口)。
                 * v1.5 (2026-08-28) m35 例外: 回零运动块在 RT 推进 current_cmd_pos,
                 * 驱动器保持 CSP, 必须继续写 PDO (顺带解决 pre-align 实机 PDO 不下发的
                 * 架构债 — 临时 homing_shift 现在能实时生效)。
                 * JOG 不需要门: CSP 持续写 current_cmd_pos 增量即是 JOG 的实现 */
                if (g_interpolator.homing_state == 2
                    && g_interpolator.homing_axis_idx == i
                    && g_interpolator.homing_method_in_use != 35) {
                    continue;
                }

                /* 软限位 RT 后备检查 (2026-12-03): 只在程序插补期间 (is_moving) 检查即将下发的
                 * 指令位; 边沿触发 — 从界内跨到界外才报警, 已在界外 (静止时收紧限位 / 报警
                 * 复位后往回走 / 越程退让) 不重复报警。软限位从不生效变为生效的第一周期只
                 * 置状态。回零/手轮/点动/抬升各有自己的检查, 不走这里。
                 * @Danger: 仅比较 + 原子写 + 常量串事件, 无 math.h/malloc/printf。 */
                if (axis_sl_active(&g_axis[i])) {
                    double lo = axis_lower(&g_axis[i]), hi = axis_upper(&g_axis[i]);
                    double tol = (g_axis[i].pulse_per_unit > 1e-6)
                               ? 1.0 / g_axis[i].pulse_per_unit : 1e-6;
                    double cp = g_axis[i].current_cmd_pos;
                    int out = (cp > hi + tol) || (cp < lo - tol);
                    if (g_axis[i].sl_armed && out && !g_axis[i].sl_outside
                        && atomic_load_explicit(&g_interpolator.is_moving,
                                                memory_order_relaxed)) {
                        atomic_store_explicit(&g_sys_alarm_state, 1, memory_order_release);
                        EventLogger_Push(SEVERITY_ALARM, SOURCE_RT, 0x0024, i,
                                         "soft limit crossed (RT backup check)");
                    }
                    g_axis[i].sl_outside = (uint8_t)out;
                    g_axis[i].sl_armed = 1;
                } else {
                    g_axis[i].sl_armed = 0;
                }

                for(int s=0;s<g_axis[i].slave_count;s++){
                    int slave_id=g_axis[i].slave_ids[s];
                    int32_t phys_pos_to_send=staged[s];
                    if(g_sim_mode && (first_enable || (prior_step==3 && g_axis[i].cia_step_delay==2)))
                        rt_log("[sim-enable] axis=%d side=%d cw=%d actual=%d target=%d",i,s,output_cw,
                               axis_pdo_read_pos(slave_id),phys_pos_to_send);
                    axis_pdo_write(slave_id,output_cw,phys_pos_to_send);
                }
            }

            /* 全轴就绪 = 就绪掩码覆盖全部已配置轴; 三张掩码发布给 Non-RT 门控与快照 v5 */
            g_all_axis_enabled=(config_mask!=0&&ready_mask==config_mask);
            g_all_axis_op_ready=g_all_axis_enabled;
            atomic_store_explicit(&g_servo_config_mask,config_mask,memory_order_relaxed);
            atomic_store_explicit(&g_servo_ready_mask,ready_mask,memory_order_release);
            atomic_store_explicit(&g_servo_latched_mask,latched_mask,memory_order_release);

            // ---- P0-Laser Phase B1: 功率-速度耦合 (在 flush_pdos 前重算 power_w) ----
            // 读 g_interpolator.v_current + 耦合表, 重算 g_laser_rt.power_w.
            // coupling_mode=0 时内部直接 return, 不影响性能 (单次 int 比较).
            laser_rt_coupling_update();

            // ---- P0-Laser-Q: 加工统计累计 (cycle 尾, coupling 后, flush 前) ----
            // laser_on_time_ms: enable && shutter && !emergency_kill 时每 cycle += 1 (1ms)
            //   enable=主使能 (M3), shutter=激光闸 (M62), 两者都 1 才真出光 (Phase A 设计)
            //   emergency_kill 时禁累加 (急停后不计入加工时长)
            //   P0-1: hold_gate_off 期间禁累加 (feedhold 光闸已关, 非真出光)
            // @Context: 1ms Hard-RT Thread
            // @Danger: 仅 int64 += 1, 无 malloc/阻塞/math.h
            if (g_laser_rt.enable && g_laser_rt.shutter && !g_laser_rt.emergency_kill
                && !g_laser_rt.hold_gate_off) {
                g_laser_rt.laser_on_time_ms += 1;
            }

            // ---- P0-Laser: cycle 末刷新激光 PDO ----
            // 必须在 ecx_send_processdata 之前, 保证 DO/AO 在本周期 PDO 帧中生效.
            // sim 模式或 do_slave_id<0 时内部安全跳过, 仅保留 g_laser_rt 供 trace.
            laser_rt_flush_pdos();

            if (!g_sim_mode) ecx_mbxhandler(&ctx, 0, 4);
            if (!g_sim_mode) ecx_send_processdata(&ctx);

        }else if(dorun == 2){
            // ================================================================
            // 优雅下电状态机（1ms 实时心跳不断！）
            // @Context: 1ms Hard-RT Thread (EtherCAT)
            // @Danger: NO BLOCKING, NO MATH.H, NO PRINTF, NO MALLOC.
            // 抱闸闭合期间维持 EtherCAT 心跳，防止通信丢失。
            // ================================================================
            if (g_sim_mode) {
                // ============================================================
                // 仿真模式: 简化两步下电 (5ms Step0 + ≤10ms Step1)
                // 不真等 500ms 抱闸, 但走完 CiA402 降级时序, 让
                // ecat_thread_chk / 优雅下电状态机在 sim 中可观察。
                // 计数器用 cycle++ 的等价物 (sim_rt_cycle) 推进。
                // ============================================================
                static int sim_shutdown_step    = 0;
                static int sim_shutdown_counter = 0;

                if (sim_shutdown_step == 0) {
                    // Step 0: 维持 CW_SWITCH_ON + 锁定位置 5ms
                    for (int i = 0; i < AXIS_NUM; i++) {
                        for (int s = 0; s < g_axis[i].slave_count; s++) {
                            axis_pdo_write(g_axis[i].slave_ids[s], CW_SWITCH_ON,
                                           axis_pdo_read_pos(g_axis[i].slave_ids[s]));
                        }
                    }
                    if (++sim_shutdown_counter >= 5) {
                        sim_shutdown_step    = 1;
                        sim_shutdown_counter = 0;
                    }
                } else if (sim_shutdown_step == 1) {
                    // Step 1: 发 CW_SHUTDOWN 降级, 等所有 slave 回 SHUTDOWN_RDY
                    int all_back = 1;
                    for (int i = 0; i < AXIS_NUM; i++) {
                        for (int s = 0; s < g_axis[i].slave_count; s++) {
                            int slave_id = g_axis[i].slave_ids[s];
                            axis_pdo_write(slave_id, CW_SHUTDOWN,
                                           axis_pdo_read_pos(slave_id));
                            uint16_t sw = axis_pdo_read_sw(slave_id);
                            if ((sw & SW_MASK) != SW_SHUTDOWN_RDY) all_back = 0;
                        }
                    }
                    if (all_back || ++sim_shutdown_counter >= 10) {
                        sim_shutdown_step    = 0;
                        sim_shutdown_counter = 0;
                        dorun = 0;
                    }
                }
            } else {
                wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);

            static int shutdown_step = 0;
            static int shutdown_counter = 0;

            if(shutdown_step == 0){
                // Step 0: 抱闸闭合等待期 — 维持位置锁定 500ms
                for(int i=0;i<AXIS_NUM;i++){
                    for(int s=0;s<g_axis[i].slave_count;s++){
                        int slave_id=g_axis[i].slave_ids[s];
                        int32_t act=axis_pdo_read_pos(slave_id);
                        axis_pdo_write(slave_id, CW_SWITCH_ON, act);
                    }
                }
                ecx_send_processdata(&ctx);
                shutdown_counter++;
                if(shutdown_counter >= 500){
                    shutdown_step = 1;
                    shutdown_counter = 0;
                }
            }
            else if(shutdown_step == 1){
                // Step 1: CiA402 降级 — 切断动力，等待驱动器确认
                int all_ready = 1;
                for(int i=0;i<AXIS_NUM;i++){
                    for(int s=0;s<g_axis[i].slave_count;s++){
                        int slave_id=g_axis[i].slave_ids[s];
                        int32_t act=axis_pdo_read_pos(slave_id);
                        axis_pdo_write(slave_id, CW_SHUTDOWN, act);
                        uint16 sw = axis_pdo_read_sw(slave_id);
                        if((sw & SW_MASK) != SW_SHUTDOWN_RDY) all_ready = 0;
                    }
                }
                ecx_send_processdata(&ctx);
                shutdown_counter++;
                if(all_ready || shutdown_counter >= 1000){
                    // 所有轴已降级或超时，交还控制权给 SMC_Close
                    dorun = 0;
                    shutdown_step = 0;
                    shutdown_counter = 0;
                }
            }
            } // end else (real hardware shutdown)

        }else{
            // dorun == 0: 心跳兜底（SMC_Close 执行 EtherCAT 降级期间的过渡态）
            if (!g_sim_mode) {
                for(int i=0;i<AXIS_NUM;i++){
                   for(int s=0;s<g_axis[i].slave_count;s++){
                    int slave_id=g_axis[i].slave_ids[s];
                    int32_t act=axis_pdo_read_pos(slave_id);
                    axis_pdo_write(slave_id,CW_SHUTDOWN,act);
                   }
                }
                ecx_send_processdata(&ctx);
            }
        }

        // ============================================================
        // 仿真模式 cycle 末尾处理 (修订):
        //
        // 历史问题: 此前 sim 模式 cycle 末调 sched_yield() "让出 CPU 防止火力空转",
        // 但在 WSL2 + SCHED_OTHER + 多线程 (parser/chk/BSpline/trace_logger/SimEngine)
        // 竞争环境下, sched_yield 让出后 RT 线程要等数十 ms 才能再调度,
        // 导致 cycle wall-clock 飙到 6.58s (而非预期的 500us), 38 段队列 30s 内
        // 一段都消费不完。
        //
        // 修复: cycle 末不再 sched_yield。CPU 让出已由 cycle 内的 osal_usleep
        // (SIM_RT_SLEEP_US) 承担 —— sleep 期间 OS 自然调度其他线程。
        // 硬实时模式绝对不能加 sched_yield 或任何 sleep 调用。
        // ============================================================
        // (sim 模式无操作; real 模式不能在此 yield)
    }
    return NULL;    /* osal_compat.h: OSAL_THREAD_FUNC_RT = void* (gcc14 须显式) */
}

/* ====================================================================
 * 从站角色表 + 伺服诊断 + 总线恢复 (Non-RT, 2026-11-27)
 *   bring-up 枚举后建一次角色表: 属于某轴从站表的是驱动器 (轴名 [+ sub]),
 *   其余是非伺服 I/O 站 — I/O 站不走 CiA402 握手, 只做 OP 状态监控与恢复。
 * ==================================================================== */
static char g_slave_role[ECAT_TOPO_MAX + 1][12];

static void ecat_build_slave_roles(void)
{
    for (int s = 0; s <= ECAT_TOPO_MAX; s++) g_slave_role[s][0] = '\0';
    for (int s = 1; s <= ctx.slavecount && s <= ECAT_TOPO_MAX; s++)
        snprintf(g_slave_role[s], sizeof(g_slave_role[s]), "IO");
    for (int i = 0; i < AXIS_NUM; i++) {
        const char *nm = g_axis[i].axis_name[0] ? g_axis[i].axis_name : "drv";
        for (int k = 0; k < g_axis[i].slave_count && k < MAX_SLAVES_PER_AXIS; k++) {
            int s = g_axis[i].slave_ids[k];
            if (s < 1 || s > ECAT_TOPO_MAX) continue;
            snprintf(g_slave_role[s], sizeof(g_slave_role[s]), "%s%s",
                     nm, k == 0 ? "" : " sub");
        }
    }
    for (int s = 1; s <= ctx.slavecount && s <= ECAT_TOPO_MAX; s++)
        printf("[ECAT] 站 %d: vendor=0x%08X product=0x%08X → %s\n", s,
               ctx.slavelist[s].eep_man, ctx.slavelist[s].eep_id, g_slave_role[s]);
}

const char *ecat_slave_role_name(int slave)
{
    if (slave < 1 || slave > ECAT_TOPO_MAX || g_slave_role[slave][0] == '\0') return "?";
    return g_slave_role[slave];
}

/* ---- 故障码缓存: 诊断线程单写者, OPC UA / SMC_GetAxisStatus 读 ----
 * 0 = 未检出故障, >0 = 0x603F 读回值, -1 = SDO 读取失败, -2 = 使能超时 (无驱动器故障) */
static int32_t  g_servo_err[AXIS_NUM][MAX_SLAVES_PER_AXIS];
static uint32_t g_servo_diag_seq[AXIS_NUM];
static uint32_t g_bus_diag_seq = 0;

int ecat_servo_err_code(int axis_idx, int sub)
{
    if (axis_idx < 0 || axis_idx >= AXIS_NUM || sub < 0 || sub >= MAX_SLAVES_PER_AXIS) return 0;
    return g_servo_err[axis_idx][sub];
}

/* @Context: Non-RealTime Background Thread (诊断线程, 10ms)
 * @Safe: SDO 阻塞读 + printf + 事件推送。
 * RT 在 case 4 等 fault_probe_done (上限 SERVO_FAULT_PROBE_MS) 才发故障复位,
 * 所以这里读到的 0x603F 是本次故障的现行故障码。 */
static void ecat_diag_servo_faults(void)
{
    for (int i = 0; i < AXIS_NUM; i++) {
        AxisCtrl_t *ax = &g_axis[i];
        uint32_t seq = atomic_load_explicit(&ax->fault_seq, memory_order_acquire);
        if (seq == g_servo_diag_seq[i]) {
            /* 轴已重新使能: 故障码缓存回 0 (DriveAlarmCode 表示"当前有无故障", 不是历史记录)。
             * 缓存由本线程单写, 这里清零安全。 */
            if (ax->servo_state == SERVO_OP_ENABLED && g_servo_err[i][0] != 0) {
                for (int s = 0; s < MAX_SLAVES_PER_AXIS; s++) g_servo_err[i][s] = 0;
            }
            continue;
        }
        g_servo_diag_seq[i] = seq;

        int timeout_fault = (ax->fault_stage == SERVO_FAULT_STAGE_TIMEOUT);
        for (int s = 0; s < MAX_SLAVES_PER_AXIS; s++) {
            g_servo_err[i][s] = 0;
            if (s >= ax->slave_count) continue;
            if (g_sim_mode) continue;
            if (timeout_fault) { g_servo_err[i][s] = -2; continue; }
            int slave = ax->slave_ids[s];
            uint16_t v = 0;
            int sz = sizeof(v);
            int wkc = (slave > 0 && slave <= ctx.slavecount)
                      ? ecx_SDOread(&ctx, slave, 0x603F, 0x00, FALSE, &sz, &v, EC_TIMEOUTRXM) : 0;
            g_servo_err[i][s] = (wkc > 0 && sz == 2) ? (int32_t)v : -1;
        }

        int sub = (ax->fault_slave >= 0 && ax->fault_slave < MAX_SLAVES_PER_AXIS) ? ax->fault_slave : 0;
        int32_t err = g_servo_err[i][sub];
        int slave = (sub < ax->slave_count) ? ax->slave_ids[sub] : 0;
        char name = ax->axis_name[0] ? ax->axis_name[0] : (char)('A' + i);
        char msg[SMC_EVENT_MSG_LEN];
        if (timeout_fault) {
            snprintf(msg, sizeof(msg), "%c enable timeout: step%u sw=0x%04X s%d",
                     name, (unsigned)ax->fault_step, ax->fault_sw, slave);
        } else {
            const char *stage = (ax->fault_stage == SERVO_FAULT_STAGE_RUN) ? "run" : "init";
            snprintf(msg, sizeof(msg), "%c servo fault: err=0x%04X sw=0x%04X %s s%d",
                     name, (unsigned)(err >= 0 ? err : 0), ax->fault_sw, stage, slave);
        }
        int latched = (ax->servo_state == SERVO_FAULT_LATCHED);
        EventLogger_Push(latched ? SEVERITY_ALARM : SEVERITY_WARN, SOURCE_DRIVE, 0x0053, i, msg);
        printf("[servo] %s (axis=%d retry=%d/%d)\n", msg, i,
               ax->retry_count, SERVO_FAULT_RETRY_MAX);
        atomic_store_explicit(&ax->fault_probe_done, 1, memory_order_release);
    }
}

/* @Context: Non-RealTime Background Thread (诊断线程)
 * @Safe: ecx_readstate 阻塞 (SOEM 多线程标准用法, 与 RT 周期收发并行)。
 * RT 锁存总线故障后逐站读 AL 状态, 把非 OP 的站 (含非伺服 I/O 站) 报进报警流。 */
static void ecat_diag_bus_fault(void)
{
    uint32_t seq = atomic_load_explicit(&g_servo_bus_fault_seq, memory_order_acquire);
    if (seq == g_bus_diag_seq) return;
    g_bus_diag_seq = seq;

    int wk = wkc, exp = expectedWKC;
    if (g_sim_mode) {
        printf("[servo] 总线故障 (sim 注入): wkc=%d expected=%d\n", wk, exp);
        return;
    }
    (void)ecx_readstate(&ctx);
    printf("[servo] 总线故障: wkc=%d expected=%d, 逐站状态:\n", wk, exp);
    for (int s = 1; s <= ctx.slavecount; s++) {
        ec_slavet *sl = &ctx.slavelist[s];
        printf("        站 %d (%s): state=0x%02X ALstatuscode=0x%08X\n",
               s, ecat_slave_role_name(s), sl->state, sl->ALstatuscode);
        if (sl->state == EC_STATE_OPERATIONAL) continue;
        char msg[SMC_EVENT_MSG_LEN];
        snprintf(msg, sizeof(msg), "slave %d (%s) state=0x%02X AL=0x%08X",
                 s, ecat_slave_role_name(s), sl->state, sl->ALstatuscode);
        EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x0051, s, msg);
    }
}

/* @Context: Non-RealTime (System.Reset / SMC_ClearAlarm 调用线程)
 * @Safe: EtherCAT 状态读写, 可阻塞 (秒级)。
 * 总线故障恢复: wkc 已恢复且各站都回到 OP 才解除锁存 — 总线故障不自愈, 必须操作员复位。
 * 非 OP 的站: 处于 SAFE_OP 的直接请求回 OP; 更低状态的交给 SOEM ecx_reconfig_slave
 * 重配 (回 SAFE_OP, DC 站重启 sync0) 再请求 OP。任一站回不到 OP 返回 -2, 锁存保持。
 * sim: 测试钩子注入撤销即可解除。
 * @return 0=已解除, -1=wkc 仍不符, -2=有从站回不到 OP */
int ecat_bus_recover(void)
{
    if (g_sim_mode) {
        if (atomic_load_explicit(&g_servo_sim_bus_inject, memory_order_acquire)) return -1;
    } else {
        if (atomic_load_explicit(&g_wkc_bad_ms, memory_order_acquire) != 0) return -1;
    }

    int bad = 0;
    if (!g_sim_mode) {
        (void)ecx_readstate(&ctx);
        for (int s = 1; s <= ctx.slavecount; s++) {
            ec_slavet *sl = &ctx.slavelist[s];
            if (sl->state == EC_STATE_OPERATIONAL) continue;
            if (gl10_is_coupler(sl)) gl10_invalidate();
            printf("[servo] 站 %d (%s) 状态 0x%02X, 尝试恢复\n",
                   s, ecat_slave_role_name(s), sl->state);
            if ((sl->state & 0x0f) != EC_STATE_SAFE_OP) {
                int st = ecx_reconfig_slave(&ctx, s, EC_TIMEOUTRET3);
                if (st != EC_STATE_SAFE_OP) { bad++; continue; }
                if (sl->hasdc) ecx_dcsync0(&ctx, s, TRUE, (uint32_t)cycletime, 0);
            }
            sl->state = EC_STATE_OPERATIONAL;
            ecx_writestate(&ctx, s);
            if (ecx_statecheck(&ctx, s, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE)
                != EC_STATE_OPERATIONAL) {
                bad++;
            }
        }
    }
    if (bad) return -2;

    atomic_store_explicit(&g_servo_bus_fault, 0, memory_order_release);
    EventLogger_Push(SEVERITY_INFO, SOURCE_DRIVE, 0x0052, 0, "EtherCAT bus recovered");
    printf("[servo] 总线故障已解除\n");
    return 0;
}

/************************ 诊断线程 (10ms, Non-RT) ************************/
OSAL_THREAD_FUNC ecat_thread_chk(void *arg)
{
    (void)arg;
    // 饥饿看门狗状态
    static volatile int last_queue_head = -1;
    static int starvation_counter = 0;
    #define STARVATION_THRESHOLD 5  // 5 × 10ms = 50ms 无新指令视为饥饿
    // 解析器卡死二级检测
    static volatile int last_stuck_head = -1;
    static volatile int last_stuck_tail = -1;
    static int stuck_counter = 0;
    #define STUCK_THRESHOLD 200  // 200 × 10ms = 2s 队列无任何进展视为卡死

    while (1)
    {
        /* ---- 伺服故障取证 (RT 在 case 4 等本次读回才发故障复位) ---- */
        ecat_diag_servo_faults();

        /* ---- 总线故障取证 (逐站 AL 状态, 含非伺服 I/O 站) ---- */
        ecat_diag_bus_fault();

        // ---- 队列饥饿看门狗 ----
        // 路径 A：解析器已停止 → 队列中任意数量的未释放段均需强制释放
        // 路径 B：解析器标记为运行但实际卡死 → 二级超时兜底
        // 看门狗线程 (非 RT) acquire 读两侧游标,与生产者/RT 消费者 release 写配对。
        {
            int wd_head = atomic_load_explicit(&g_cmd_queue.write_head, memory_order_acquire);
            int wd_tail = atomic_load_explicit(&g_cmd_queue.read_tail, memory_order_acquire);
            int count = (wd_head - wd_tail + QUEUE_SIZE) % QUEUE_SIZE;
            if(count > 0 && !g_parser_ctrl.is_running) {
                // 路径 A：解析器已停，不限段数
                if(wd_head == last_queue_head) {
                    starvation_counter++;
                    if(starvation_counter >= STARVATION_THRESHOLD) {
                        planner_recalculate(1);
                        starvation_counter = 0;
                    }
                } else {
                    starvation_counter = 0;
                    last_queue_head = wd_head;
                }
            } else if(count > 0) {
                // 路径 B：解析器仍标记运行，但队列首尾均无进展 → 可能卡死
                if(wd_head == last_stuck_head &&
                   wd_tail == last_stuck_tail) {
                    stuck_counter++;
                    if(stuck_counter >= STUCK_THRESHOLD) {
                        planner_recalculate(1);
                        stuck_counter = 0;
                    }
                } else {
                    stuck_counter = 0;
                    last_stuck_head = wd_head;
                    last_stuck_tail = wd_tail;
                }
            } else {
                starvation_counter = 0;
                stuck_counter = 0;
                last_queue_head = wd_head;
                last_stuck_head = wd_head;
                last_stuck_tail = wd_tail;
            }
        }

        rt_log_drain();
        // ============================================================
        // cycle 末尾 sleep:
        //   real 模式: 10ms EtherCAT 周期 (与 DC 时钟同步)
        //   sim 模式:  不额外 sleep, cycle 内已由 SIM_RT_SLEEP_US 节流
        //              (此前 sim 模式也走 10ms sleep, 导致 wall-clock = 10ms/cycle
        //               远超虚拟时间 1ms, 38 段队列需 31 分钟才能清空)
        // ============================================================
        if (!g_sim_mode) {
            osal_usleep(10000);
        }
    }
    return NULL;    /* osal_compat.h: OSAL_THREAD_FUNC = void* (gcc14 须显式) */
}

/* SDO 写入并回读校验 (Non-RT, bring-up)。
 * verify_idx = 0: 回读同一对象; 非 0: 回读指定对象 (如 0x60C2 类成对参数无需, 0x6060→0x6061
 * 在 axis_sdo_config_mode 内单独处理)。任一步失败打印"站号 + 角色 + 对象 + 期望/实际"。
 * @return 0 = 写入成功且回读一致, -1 = 失败 (调用方拒绝进 OP) */
/* 统一的校验失败报告: 返回 1 = 失败 (用 bitwise-or 聚合, 不能用 -1 —
 *  -1 一旦并入 sdo_fail, 之后 "sdo_fail != slave_fail0" 恒为假,
 *  会把后续站点的失败误报成"校验通过")。 */
static int ecat_sdo_verify_fail(uint16_t slave, uint16_t idx, uint8_t sub,
                                const void *val, const uint8_t *buf, int sz,
                                int wkc_w, int wkc_r, const char *what)
{
    unsigned exp = 0, got = 0;
    for (int k = 0; k < sz && k < 4; k++) {
        exp |= (unsigned)((const uint8_t *)val)[k] << (8 * k);
        got |= (unsigned)buf[k] << (8 * k);
    }
    printf("[ECAT错误] 站 %d (%s) 对象 0x%04X:%u %s失败: "
           "write wkc=%d read wkc=%d, 期望=0x%X 实际=0x%X — 拒绝进 OP\n",
           slave, ecat_slave_role_name(slave), idx, (unsigned)sub, what,
           wkc_w, wkc_r, exp, got);
    return 1;
}

static int ecat_sdo_write_verify(uint16_t slave, uint16_t idx, uint8_t sub,
                                 const void *val, int sz)
{
    uint8_t buf[4] = {0, 0, 0, 0};
    int vsz = sz;
    int wkc_w = ecx_SDOwrite(&ctx, slave, idx, sub, FALSE, sz, val, EC_TIMEOUTRXM);
    int wkc_r = (wkc_w > 0) ? ecx_SDOread(&ctx, slave, idx, sub, FALSE, &vsz, buf, EC_TIMEOUTRXM) : 0;
    if (wkc_w > 0 && wkc_r > 0 && vsz == sz && memcmp(buf, val, (size_t)sz) == 0) return 0;
    return ecat_sdo_verify_fail(slave, idx, sub, val, buf, sz, wkc_w, wkc_r, "写入/回读校验");
}

/* 只写不校验: 条目在 count=0 窗口内按 CoE 语义"不存在", 立即回读会 SDO abort
 * (write wkc=1 / read wkc=0), 校验统一由 ecat_sdo_read_verify 在成链后执行。 */
static int ecat_sdo_write_only(uint16_t slave, uint16_t idx, uint8_t sub,
                               const void *val, int sz)
{
    int wkc_w = ecx_SDOwrite(&ctx, slave, idx, sub, FALSE, sz, val, EC_TIMEOUTRXM);
    if (wkc_w > 0) return 0;
    printf("[ECAT错误] 站 %d (%s) 对象 0x%04X:%u 写入失败 (wkc=%d) — 拒绝进 OP\n",
           slave, ecat_slave_role_name(slave), idx, (unsigned)sub, wkc_w);
    return 1;
}

/* 只读校验: 用于条目写入之后 (此时 count 已恢复, 子索引才可访问) */
static int ecat_sdo_read_verify(uint16_t slave, uint16_t idx, uint8_t sub,
                                const void *val, int sz)
{
    uint8_t buf[4] = {0, 0, 0, 0};
    int vsz = sz;
    int wkc_r = ecx_SDOread(&ctx, slave, idx, sub, FALSE, &vsz, buf, EC_TIMEOUTRXM);
    if (wkc_r > 0 && vsz == sz && memcmp(buf, val, (size_t)sz) == 0) return 0;
    return ecat_sdo_verify_fail(slave, idx, sub, val, buf, sz, 0, wkc_r, "回读校验");
}

/************************ ECAT主站启动封装 ************************/
void ecat_bringup(char *ifname)
{
    if (!ecx_init(&ctx, ifname))
    {
        printf("[ECAT错误] 主站初始化失败！网卡：%s\n", ifname);
        exit(-1);
    }
    printf("[ECAT] 主站初始化成功，网卡：%s\n", ifname);

    if (ecx_config_init(&ctx) <= 0)
    {
        printf("[ECAT错误] 未扫描到任何EtherCAT从站！\n");
        ecx_close(&ctx);
        exit(-1);
    }
    printf("[ECAT] 扫描到%d个EtherCAT从站\n", ctx.slavecount);

    /* P0-4a (2026-09-10): 期望拓扑校验 — 在任何 PDO 重映射/IOmap 分配之前,
     * 失配即拒绝启动 (slave_id 引用按位置分配, 漂移=读邻站数据) */
    if (ecat_topo_check() != 0) {
        ecx_close(&ctx);
        exit(-1);
    }

    /* 从站角色表 (2026-11-27): 属于某轴从站表的是驱动器, 其余是非伺服 I/O 站。
     * 驱动器专属步骤 (PDO 重映射 / 0x1C32 / 0x60C2 / 0x6060) 只对轴从站执行。 */
    ecat_build_slave_roles();
    for (int sid = 1; sid <= ctx.slavecount; ++sid) {
        if (gl10_is_coupler(&ctx.slavelist[sid]) && strcmp(ecat_slave_role_name(sid), "IO") != 0) {
            fprintf(stderr, "[GL10] Coupler at station %d overlaps a drive or exceeds topology capacity\n", sid);
            ecx_close(&ctx);
            exit(EXIT_FAILURE);
        }
    }
    int sdo_fail = 0;

    /* 限位来源用到伺服 di/nl/pl 的受保护方向时, TxPDO 追加 0x60FD 数字输入字作第 4 项;
     * 其余机器保持 3 项, IOmap 字节布局不变 (驱动器不接受该映射 → 下方回读校验拒启)。 */
    int with_limit_word = 0;
    {
        const LimitSrcCfg_t (*cfg)[2] = *limit_map_runtime();
        for (int a = 0; a < AXIS_NUM && !with_limit_word; ++a)
            for (int d = 0; d < 2; ++d)
                if (cfg[a][d].configured && cfg[a][d].stop_distance > 0 && !limit_is_gl10(cfg[a][d].input)) {
                    with_limit_word = 1;
                    break;
                }
    }
    atomic_store_explicit(&g_servo_pdo_has_limit_word, with_limit_word, memory_order_release);

    // TxPDO 重映射：添加 0x60F4 跟随误差到 PDO 输入（必须在 config_map_group 之前）
    for(int i=0;i<AXIS_NUM;i++){
        for(int s=0;s<g_axis[i].slave_count;s++){
            uint16_t slave=g_axis[i].slave_ids[s];
            if(slave==0) continue;
            int slave_fail0 = sdo_fail;

            // 切到 PRE-OP 才能改 PDO 映射
            ctx.slavelist[slave].state=EC_STATE_PRE_OP;
            ecx_writestate(&ctx,slave);
            ecx_statecheck(&ctx,slave,EC_STATE_PRE_OP,EC_TIMEOUTSTATE);

            /* 每步写入后回读校验 (2026-11-27): 此前全部不看返回值。映射错误 = 读到错位的
             * 状态字/位置, 属安全问题; SAFE_OP 检查只能给出"进不了 SAFE_OP", 这里给出
             * "哪一站哪个对象失败"。
             *
             * 时序修正 (2026-12-01): ASDA-B3-E 的 CoE 语义下, 0x1A00:00 / 0x1C13:00
             * 置 0 后条目 0x1A00:01..03 与 0x1C13:01 视为"不存在", 写入仍成功但立即
             * 回读会被 SDO abort (write wkc=1 / read wkc=0, 实际=0x0)。
             * 故条目在 count=0 窗口内只写不读, 成链后用 ecat_sdo_read_verify 统一校验。 */
            // 禁用 TxPDO 分配
            uint8_t zero=0;
            sdo_fail |= ecat_sdo_write_verify(slave,0x1C13,0x00,&zero,1);

            // 清空映射对象 0x1A00
            sdo_fail |= ecat_sdo_write_verify(slave,0x1A00,0x00,&zero,1);

            // 写入映射：状态字(16bit) + 实际位置(32bit) + 跟随误差(32bit) [+ 数字输入字(32bit)]
            uint32_t map_sw   =0x60410010;
            uint32_t map_pos  =0x60640020;
            uint32_t map_ferr =0x60F40020;
            uint32_t map_lword=0x60FD0020;
            sdo_fail |= ecat_sdo_write_only(slave,0x1A00,0x01,&map_sw,4);
            sdo_fail |= ecat_sdo_write_only(slave,0x1A00,0x02,&map_pos,4);
            sdo_fail |= ecat_sdo_write_only(slave,0x1A00,0x03,&map_ferr,4);
            if (with_limit_word)
                sdo_fail |= ecat_sdo_write_only(slave,0x1A00,0x04,&map_lword,4);

            // 设置映射条目数
            uint8_t map_cnt = with_limit_word ? 4 : 3;
            sdo_fail |= ecat_sdo_write_verify(slave,0x1A00,0x00,&map_cnt,1);

            // 绑定到 TxPDO 分配
            uint16_t pdo_idx=0x1A00;
            sdo_fail |= ecat_sdo_write_only(slave,0x1C13,0x01,&pdo_idx,2);

            // 启用 TxPDO 分配
            uint8_t one=1;
            sdo_fail |= ecat_sdo_write_verify(slave,0x1C13,0x00,&one,1);

            // 成链后条目才可访问: 统一回读校验映射内容与分配绑定
            sdo_fail |= ecat_sdo_read_verify(slave,0x1A00,0x01,&map_sw,4);
            sdo_fail |= ecat_sdo_read_verify(slave,0x1A00,0x02,&map_pos,4);
            sdo_fail |= ecat_sdo_read_verify(slave,0x1A00,0x03,&map_ferr,4);
            if (with_limit_word)
                sdo_fail |= ecat_sdo_read_verify(slave,0x1A00,0x04,&map_lword,4);
            sdo_fail |= ecat_sdo_read_verify(slave,0x1C13,0x01,&pdo_idx,2);

            printf("[PDO] 从站%d TxPDO: 0x6041+0x6064+0x60F4%s (%s)\n", slave,
                   with_limit_word ? "+0x60FD" : "",
                   (sdo_fail != slave_fail0) ? "校验失败" : "校验通过");
        }
    }
    if (sdo_fail) {
        printf("[ECAT错误] TxPDO 重映射校验失败, 拒绝启动\n");
        ecx_close(&ctx);
        exit(-1);
    }

    // SOEM 读取更新后的 PDO 映射，自动分配 IOmap 偏移
    int mapped_bytes = ecx_config_map_group(&ctx, IOmap, 0);
    if (mapped_bytes <= 0 || (size_t)mapped_bytes > sizeof(IOmap)) {
        fprintf(stderr, "[ECAT] Invalid IOmap size: %d bytes\n", mapped_bytes);
        ecx_close(&ctx);
        exit(EXIT_FAILURE);
    }
    if (gl10_prepare_configured(&ctx) < 0) {
        fprintf(stderr, "[GL10] Configured limit input could not be verified; aborting before OP.\n");
        ecx_close(&ctx);
        exit(EXIT_FAILURE);
    }
    /* 伺服来源的限位 (di/nl/pl): 每个受保护方向的来源站必须是伺服站, 且 TxPDO 确实带上了
     * 0x60FD (Ibytes >= 14)。IOmap 连续布局, 缺这一项时读字节 10-13 读到的是邻站。 */
    {
        const LimitSrcCfg_t (*cfg)[2] = *limit_map_runtime();
        for (int a = 0; a < AXIS_NUM; ++a) {
            for (int d = 0; d < 2; ++d) {
                const LimitSrcCfg_t *c = &cfg[a][d];
                if (!c->configured || c->stop_distance <= 0 || limit_is_gl10(c->input)) continue;
                int sid = c->slave;
                if (sid < 1 || sid > ctx.slavecount ||
                    strcmp(ecat_slave_role_name(sid), "IO") == 0 ||
                    ctx.slavelist[sid].Ibytes < PDO_SERVO_INPUT_BYTES_LIMIT) {
                    fprintf(stderr, "[overtravel] %s %s: servo station %d carries no 0x60FD input word; aborting before OP.\n",
                            g_axis[a].axis_name, d ? "negative" : "positive", sid);
                    ecx_close(&ctx);
                    exit(EXIT_FAILURE);
                }
            }
        }
    }
    ecx_configdc(&ctx);

    /* DC sync0 只对支持 DC 的站激活: vendored ecx_dcsync0 不判 hasdc (ec_dc.c),
     * 对无 DC 能力的 I/O 站也会写 DC 寄存器 */
    for(int i=1;i<=ctx.slavecount;i++){
        if (ctx.slavelist[i].hasdc) ecx_dcsync0(&ctx,i,TRUE,cycletime,0);
    }

    printf("[ECAT] trun to PRE_OP!\n");
    for(int i=0;i<AXIS_NUM;i++){
        for(int s=0;s<g_axis[i].slave_count;s++){
          uint16_t slave=g_axis[i].slave_ids[s];
          if(slave==0) continue;

          ctx.slavelist[slave].state=EC_STATE_PRE_OP;
          ecx_writestate(&ctx,slave);
          ecx_statecheck(&ctx,slave,EC_STATE_PRE_OP,EC_TIMEOUTSTATE);

          uint16_t sync_mode=2;
          int r1=ecat_sdo_write_verify(slave,0x1C32,0x01,&sync_mode,2);
          int r2=ecat_sdo_write_verify(slave,0x1C33,0x01,&sync_mode,2);
          if(r1==0&&r2==0){
              printf("[ECAT] 站 %d: 0x1C32/0x1C33 = 2 (DC sync0) 校验通过\n", slave);
          }
          sdo_fail |= r1 | r2;
          ctx.slavelist[slave].state=EC_STATE_SAFE_OP;
          ecx_writestate(&ctx,slave);
          ecx_statecheck(&ctx,slave,EC_STATE_SAFE_OP,EC_TIMEOUTSTATE);
        }
    }

    for(int i=0;i<AXIS_NUM;i++){
        for(int s=0;s<g_axis[i].slave_count;s++){
          uint16_t slave=g_axis[i].slave_ids[s];
          if(slave==0) continue;

          uint8_t time_value=1;
          int8_t time_index=-3;
          int r1=ecat_sdo_write_verify(slave,0x60C2,0x01,&time_value,1);
          int r2=ecat_sdo_write_verify(slave,0x60C2,0x02,&time_index,1);
          sdo_fail |= r1 | r2;

          if(r1==0&&r2==0){
              printf("[ECAT] 站 %d: 0x60C2 插补周期 = 1 x 10^-3 s 校验通过\n", slave);
          }
        }
    }

    if (sdo_fail) {
        printf("[ECAT错误] 同步模式 (0x1C32/0x1C33) / 插补周期 (0x60C2) SDO 校验失败, 拒绝启动\n");
        ecx_close(&ctx);
        exit(-1);
    }

    expectedWKC = ctx.grouplist[0].outputsWKC * 2 + ctx.grouplist[0].inputsWKC;
    printf("[ECAT] PDO映射+DC配置完成，期望WKC值：%d\n", expectedWKC);

    for (int i = 0; i < AXIS_NUM; i++)
    {
        for(int s=0;s<g_axis[i].slave_count;s++){
            uint16_t slave=g_axis[i].slave_ids[s];
            ctx.slavelist[slave].state = EC_STATE_SAFE_OP;
            ecx_writestate(&ctx, slave);
            if (ecx_statecheck(&ctx, slave, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE) != EC_STATE_SAFE_OP)
            {
               printf("[ECAT错误] %s 无法进入SAFE_OP状态！\n", g_axis[i].axis_name);
               ecx_close(&ctx);
               exit(-1);
            }
        }
    }
    printf("[ECAT] 所有轴已进入SAFE_OP状态，开始SDO配置\n");

    for (int i = 0; i < AXIS_NUM; i++)
    {
        if (axis_sdo_config_pp(i) != 0) sdo_fail = 1;
    }
    if (sdo_fail) {
        printf("[ECAT错误] CSP 模式 (0x6060/0x6061) 校验失败, 拒绝进 OP\n");
        ecx_close(&ctx);
        exit(-1);
    }

    mappingdone = 1;
    dorun = 1;
    osal_usleep(1000000);

    /* 上电位置读数 (2026-11-27): 各轴从站的编码器位置 (0x6064)。判别编码器位置是否断电保持:
     * 两次上电之间不动机床, 两次读数相同 = 绝对式保持 (G53 可做成绝对机床坐标), 不同 = 增量式。 */
    for (int i = 0; i < AXIS_NUM; i++) {
        for (int s = 0; s < g_axis[i].slave_count; s++) {
            int slave = g_axis[i].slave_ids[s];
            if (slave <= 0) continue;
            printf("[ECAT] 上电位置读数: 站 %d (%s) = %d\n", slave,
                   ecat_slave_role_name(slave), axis_pdo_read_pos(slave));
        }
    }

    ctx.slavelist[0].state = EC_STATE_OPERATIONAL;
    ecx_writestate(&ctx, 0);
    if (ecx_statecheck(&ctx, 0, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE) != EC_STATE_OPERATIONAL)
    {
        printf("[ECAT错误] 无法进入全局OP状态！\n");
        ecx_close(&ctx);
        exit(-1);
    }

    inOP = 1;
    printf("[ECAT] 全局OP状态进入成功，五轴伺服系统启动完成！\n");
}
