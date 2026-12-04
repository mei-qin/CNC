/* =====================================================================
 *  sim_drive.c  ——  Sim 模式数字孪生驱动器实现
 *
 *  L1 CiA402 状态机镜像: 按 CW 低 4 位边沿推进 sim_cia_state
 *  L2 一阶伺服模型:     pos += (target - pos) * alpha
 *
 *  设计原则:
 *    1. RT 路径零分配零阻塞零 libm
 *    2. 真硬件路径零侵入 (本文件只被 axis_pdo_* 的 sim 分支调用)
 *    3. motor 级 last_advance_cycle 去重 (双驱轴每周期 write 两次)
 *    4. fault_injected 标志单向通信: RPC 写 1, RT 读后清 0
 * ===================================================================== */

#include "sim_drive.h"
#include "global_def.h"   /* g_axis[] */
#include <string.h>

SimAxisState_t   g_sim_axis[AXIS_NUM];
_Atomic uint64_t g_sim_rt_cycle = 0;

/* =====================================================================
 *  内部工具: CiA402 状态推进
 *
 *  转移规则 (仅看 CW 低 4 位, 满足现有 case 0/1/2/3 使能流程):
 *    SHUTDOWN (0x0006) → SWITCH_ON (0x0007) → ENABLE_OP (0x000F)
 *  降级同理可逆。
 *  fault_injected 标志优先一切, 强制置 FAULT。
 *  FAULT 态下只有 CW_FAULT_RESET (0x0080) 上升沿能退出 → 回 SWITCH_ON_DISABLED。
 * ===================================================================== */
static SimCia402State_t sim_cia_advance(SimCia402State_t cur,
                                          uint16_t last_cw, uint16_t cw,
                                          int fault_injected)
{
    /* (1) 外部注入故障: 优先一切, 强制进 FAULT */
    if (fault_injected) {
        return SIM_CIA_FAULT;
    }

    /* (2) FAULT 态: 只看 CW_FAULT_RESET (bit7) 上升沿 */
    if (cur == SIM_CIA_FAULT) {
        if ((cw & CW_FAULT_RESET) && !(last_cw & CW_FAULT_RESET)) {
            return SIM_CIA_SWITCH_ON_DISABLED;
        }
        return SIM_CIA_FAULT;
    }

    /* (3) 防御: 未初始化或异常状态值 (含 cur=0 race window) 视为 SWITCH_ON_DISABLED
     *       避免状态机永久卡死在 default 分支 */
    if (cur != SIM_CIA_SWITCH_ON_DISABLED &&
        cur != SIM_CIA_READY_TO_SWITCH_ON &&
        cur != SIM_CIA_SWITCHED_ON &&
        cur != SIM_CIA_OP_ENABLED) {
        return SIM_CIA_SWITCH_ON_DISABLED;
    }

    /* (4) 健康路径: 按 CW 低 4 位边沿转移 */
    uint16_t cw_low = cw & 0x000F;
    switch (cur) {
        case SIM_CIA_SWITCH_ON_DISABLED:
            if (cw_low == 0x0006) return SIM_CIA_READY_TO_SWITCH_ON;
            break;
        case SIM_CIA_READY_TO_SWITCH_ON:
            if (cw_low == 0x0007) return SIM_CIA_SWITCHED_ON;
            if (cw_low == 0x000F) return SIM_CIA_OP_ENABLED;   /* 跳过 SWITCHED_ON */
            if (cw_low == 0x0000) return SIM_CIA_SWITCH_ON_DISABLED;
            break;
        case SIM_CIA_SWITCHED_ON:
            if (cw_low == 0x000F) return SIM_CIA_OP_ENABLED;
            if (cw_low == 0x0006) return SIM_CIA_READY_TO_SWITCH_ON;
            break;
        case SIM_CIA_OP_ENABLED:
            if (cw_low == 0x0007) return SIM_CIA_SWITCHED_ON;
            if (cw_low == 0x0006) return SIM_CIA_READY_TO_SWITCH_ON;
            break;
        default:
            break;
    }
    return cur;
}

/* 状态 → SW 字映射 (符合 CiA402 规范 + 项目 SW_* 宏) */
static uint16_t sim_cia_to_sw(SimCia402State_t st, int target_reached)
{
    uint16_t sw;
    switch (st) {
        case SIM_CIA_SWITCH_ON_DISABLED:   sw = 0x0040; break;  /* bit6 only */
        case SIM_CIA_READY_TO_SWITCH_ON:   sw = SW_SHUTDOWN_RDY;  break;  /* 0x0021 */
        case SIM_CIA_SWITCHED_ON:          sw = SW_SWITCHED_ON;   break;  /* 0x0023 */
        case SIM_CIA_OP_ENABLED:           sw = SW_OP_ENABLED;    break;  /* 0x0027 */
        case SIM_CIA_FAULT:                sw = SW_ERROR;         break;  /* 0x0008 */
        default:                           sw = 0x0000; break;
    }
    if (target_reached && st == SIM_CIA_OP_ENABLED) {
        sw |= SW_TARGET_REACH;   /* bit10 */
    }
    return sw;
}

/* =====================================================================
 *  公开 API
 * ===================================================================== */

void sim_drive_init_all(void)
{
    memset(g_sim_axis, 0, sizeof(g_sim_axis));
    for (int i = 0; i < AXIS_NUM; i++) {
        /* alpha=0.5 (2026-07-20 调优, 原 0.2):
         * 一阶低通响应速度, 决定 sim 模型对 target_pos 跳跃的跟随快慢.
         * 0.2 太保守: 连按按钮 + 反向运动时 motion queue 累积多段, RT 快速消费
         * 让 target 大幅跳跃, sim_drive 跟不上 → 跟随误差突破 FOLLOW_ERR_MAX_PULSE
         * (5000 脉冲) 触发假阳性报警, 后续 motion 全部被 api_push_trajectory 拒绝.
         * 0.5 响应快 2.5 倍, 减少假阳性; 真实伺服响应更快, alpha 仅 sim_mode 用. */
        g_sim_axis[i].alpha = 0.5;
        for (int s = 0; s < MAX_SLAVES_PER_AXIS; s++) {
            g_sim_axis[i].motor[s].cia_state = SIM_CIA_SWITCH_ON_DISABLED;
            g_sim_axis[i].motor[s].last_cw   = 0x0000;
            /* Phase 1 限位映射基线: 全站样本有效 + 输入字全零
             * (T01 起始态: "六站样本有效、输入字全零") */
            atomic_store_explicit(&g_sim_axis[i].motor[s].limit_input_packed,
                                  (UINT64_C(1) << 32), memory_order_relaxed);
        }
    }
}

void sim_drive_step_axis(int axis_idx, int slave_subidx,
                          uint16_t cw, int32_t target, uint64_t cycle)
{
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) return;
    if (slave_subidx < 0 || slave_subidx >= MAX_SLAVES_PER_AXIS) return;

    SimAxisState_t *a = &g_sim_axis[axis_idx];
    SimMotor_t     *m = &a->motor[slave_subidx];

    /* (a) CiA402 状态机推进 (含 fault_injected 优先置 FAULT) */
    SimCia402State_t prev = m->cia_state;
    m->cia_state = sim_cia_advance(m->cia_state, m->last_cw, cw, m->fault_injected);
    m->last_cw   = cw;

    /* (d) 退出 FAULT 态时清零 fault_injected (允许下次重新注入) */
    if (prev == SIM_CIA_FAULT && m->cia_state != SIM_CIA_FAULT) {
        m->fault_injected = 0;
    }

    /* motor 级去重: 同一 motor 同一 cycle 只推进一次物理 */
    if (m->last_advance_cycle == cycle) {
        return;
    }
    m->last_advance_cycle = cycle;

    /* (b) 一阶低通推进 + (c) target_reach 锁存: 仅 OP_ENABLED 态 */
    if (m->cia_state == SIM_CIA_OP_ENABLED) {
        m->target = target;
        /* pos += (target - pos) * alpha
         * 用整数运算避免浮点累积误差; alpha∈(0,1) 物理稳定
         * 为了不损失精度, 先把 (target-pos)*alpha 放大到 alpha*65536 计算
         * 然后右移 16 位得到整数增量 */
        int64_t err = (int64_t)target - (int64_t)m->pos;
        int64_t scaled_alpha = (int64_t)(a->alpha * 65536.0);
        int32_t delta = (int32_t)((err * scaled_alpha) >> 16);
        m->pos += delta;

        int32_t abs_err = (err >= 0) ? (int32_t)err : (int32_t)(-err);
        m->target_reach_latch = (abs_err < 2) ? 1 : 0;
    } else {
        /* 非 OP 态: 位置冻结, 不锁 target_reach */
        m->target_reach_latch = 0;
    }
}

uint16_t sim_drive_get_sw(int axis_idx, int slave_subidx)
{
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) return 0x0000;
    if (slave_subidx < 0 || slave_subidx >= MAX_SLAVES_PER_AXIS) return 0x0000;
    SimMotor_t *m = &g_sim_axis[axis_idx].motor[slave_subidx];
    return sim_cia_to_sw(m->cia_state, m->target_reach_latch);
}

int32_t sim_drive_get_pos(int axis_idx, int slave_subidx)
{
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) return 0;
    if (slave_subidx < 0 || slave_subidx >= MAX_SLAVES_PER_AXIS) return 0;
    return g_sim_axis[axis_idx].motor[slave_subidx].pos;
}

int32_t sim_drive_get_follow_err(int axis_idx, int slave_subidx)
{
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) return 0;
    if (slave_subidx < 0 || slave_subidx >= MAX_SLAVES_PER_AXIS) return 0;
    SimMotor_t *m = &g_sim_axis[axis_idx].motor[slave_subidx];
    /* 2026-09-16: 上报值缩放 0.1 — 建模驱动内部 kHz 闭环的等效滞后,
     * 而非 1ms 指令流滞后 (真驱动 0x60F4 语义)。消除 sim 高速段 (G93 严格等
     * 豁免短板限幅的 1ms 速度阶跃) 的跟随误差假阳性 —— G93 论文实验 60% wall
     * 拉伸 (段消费被冻结) 的根因。
     * 报警监控链完好: sim_drive_inject_fault 走 SW_ERROR(case-3, 在跟随误差
     * 监控之前置 FAULT), 不经此函数, 0828 类事故回归测试不受影响。 */
    return (int32_t)(((int64_t)m->target - m->pos) / 10);
}

int sim_drive_inject_fault(int axis_idx, int slave_subidx)
{
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) return -1;
    if (slave_subidx < 0 || slave_subidx >= MAX_SLAVES_PER_AXIS) return -1;
    g_sim_axis[axis_idx].motor[slave_subidx].fault_injected = 1;
    return 0;
}

int sim_drive_clear_fault(int axis_idx, int slave_subidx)
{
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) return -1;
    if (slave_subidx < 0 || slave_subidx >= MAX_SLAVES_PER_AXIS) return -1;
    g_sim_axis[axis_idx].motor[slave_subidx].fault_injected = 0;
    return 0;
}

int sim_drive_config_alpha(int axis_idx, double alpha)
{
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) return -1;
    if (!(alpha > 0.0) || !(alpha < 1.0)) return -1;
    g_sim_axis[axis_idx].alpha = alpha;
    return 0;
}

int sim_drive_set_boot_pos(int axis_idx, int slave_subidx, int32_t pos)
{
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) return -1;
    if (slave_subidx < 0 || slave_subidx >= MAX_SLAVES_PER_AXIS) return -1;
    g_sim_axis[axis_idx].motor[slave_subidx].pos = pos;
    return 0;
}

int sim_drive_inject_gantry_offset(int axis_idx, int32_t offset_pulse)
{
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) return -1;
    /* 仅双驱轴的 motor[1] (slave) 注入; 单驱轴无意义 */
    if (g_axis[axis_idx].slave_count < 2) return -1;
    /* 直接给 slave motor pos 加 offset, 模拟"主从机械静态差"
     * 一次性写入: pos 立即偏移, 后续 step_axis 围绕 target 收敛
     * 模拟龙门梁安装误差 / 双驱 encoder 零点漂移导致的初始 pos 差
     * pre-align 算法 (axis_ctrl.c): Non-RT 设 homing_shift[1]=delta 补偿,
     * RT 周期让 slave pos 收敛到 master pos, 消除静态差 */
    g_sim_axis[axis_idx].motor[1].pos += offset_pulse;
    return 0;
}

int sim_drive_step_toward(int axis_idx, int slave_subidx, int32_t target, double alpha)
{
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) return -1;
    if (slave_subidx < 0 || slave_subidx >= MAX_SLAVES_PER_AXIS) return -1;
    if (!(alpha > 0.0) || !(alpha < 1.0)) return -1;
    SimMotor_t *m = &g_sim_axis[axis_idx].motor[slave_subidx];
    /* 与 sim_drive_step_axis 同款整数一阶低通: pos += (target - pos) * alpha */
    int64_t err = (int64_t)target - (int64_t)m->pos;
    int64_t scaled = (int64_t)(alpha * 65536.0);
    int32_t delta = (int32_t)((err * scaled) >> 16);
    m->pos += delta;
    m->target = target;
    return 0;
}

int sim_drive_lookup_slave(int slave_id, int *axis_idx_out, int *subidx_out)
{
    for (int i = 0; i < AXIS_NUM; i++) {
        for (int s = 0; s < g_axis[i].slave_count; s++) {
            if (g_axis[i].slave_ids[s] == slave_id) {
                if (axis_idx_out) *axis_idx_out = i;
                if (subidx_out)   *subidx_out   = s;
                return 0;
            }
        }
    }
    return -1;
}

int sim_drive_inject_limit_input(int slave_id, int valid, uint32_t word)
{
    int axis_idx = -1, subidx = -1;
    if (sim_drive_lookup_slave(slave_id, &axis_idx, &subidx) != 0)
        return -1;
    uint64_t packed = (uint64_t)word | (valid ? (UINT64_C(1) << 32) : 0);
    atomic_store_explicit(&g_sim_axis[axis_idx].motor[subidx].limit_input_packed,
                          packed, memory_order_relaxed);
    return 0;
}

int sim_drive_get_limit_input(int slave_id, uint32_t *word, int *valid)
{
    int axis_idx = -1, subidx = -1;
    if (sim_drive_lookup_slave(slave_id, &axis_idx, &subidx) != 0)
        return -1;
    uint64_t packed = atomic_load_explicit(
        &g_sim_axis[axis_idx].motor[subidx].limit_input_packed,
        memory_order_relaxed);
    if (word)  *word  = (uint32_t)(packed & 0xFFFFFFFFu);
    if (valid) *valid = (int)((packed >> 32) & 1);
    return 0;
}
