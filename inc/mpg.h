/*
 * mpg.h — 手轮 (MPG) 控制子系统: 设备无关共享快照
 *
 * 架构 (借鉴 LinuxCNC HAL jog 接口思想, 不引入 HAL):
 *   非实时设备层 (虚拟手轮 RPC / M2 USB hidraw 驱动) 维护 "每轴独立累计计数",
 *   经 MpgShared_t 发布给 RT; RT 每 1ms 取 Δcounts → 闸门 → 累加规划目标 →
 *   无 sqrt 追目标规划器 (ecat_core.c rt_mpg_step) → current_cmd_pos → CSP PDO。
 *
 * 关键语义 (LinuxCNC control.c:1062-1066 同源):
 *   - 计数基线由 RT 每周期无条件更新 → 使能/闸门拒绝期间转动手轮, 计数被吞, 无积压。
 *   - 每轴独立累计器, 轴选切换不清零 → 切轴永远不产生脏 Δ。
 *   - epoch 变化 (设备连接/断开/重配) → RT 重置基线, 防计数回绕/重连跳变。
 */
#ifndef SMC_MPG_H
#define SMC_MPG_H

#include <stdint.h>
#include <stdatomic.h>
#include "axis_cfg.h" /* AXIS_NUM */

/* MpgShared_t.device_state 取值 */
#define MPG_DEV_NONE    0u /* 无设备接入 */
#define MPG_DEV_VIRTUAL 1u /* 虚拟手轮 (RPC 0x008F / OPC UA CNC.Mpg.Inject) */
#define MPG_DEV_USB     2u /* USB 物理手轮 (M2: WHB04B-6 hidraw) */

/*
 * 设备无关手轮状态快照。
 * // @Thread-Safety: 非实时侧单写者集合 (经 mpg_read_current/mpg_commit 序列化,
 * // 字段修改只允许发生在 mpg_commit 的 seqlock 写段内); RT 侧单读者
 * // (mpg_shared_try_read 单次尝试, 不自旋不重试, 失败只延迟 1 周期)。
 * // 严禁 seq_cst (MFENCE 抖动) — 与 snapshot_hub 同规约。
 */
typedef struct {
    _Atomic uint32_t seq;          /* seqlock: 奇=写入中, 偶=稳定 */
    int32_t  counts[AXIS_NUM];     /* 每轴独立累计计数 (增量语义由消费方基线差分) */
    int32_t  wheel_counts;         /* 与轴选无关的手轮累计格数 (2026-12-08 手轮模拟用):
                                      只要有手轮增量就累加 (轴选 OFF / Lead 档也计),
                                      虚拟注入同步累加; RT rt_hwsim_step 基线差分消费 */
    int8_t   active_axis;          /* 0=无轴选, 否则轴字母 ('X'..'B') */
    uint8_t  enabled;              /* 软使能; 0→RT 不消费新计数 (基线仍更新) */
    uint8_t  vel_mode;             /* 0 位置模式 (计数=位移) 1 速度模式 (限积压) */
    uint8_t  device_state;         /* MPG_DEV_* */
    uint8_t  _pad0;
    uint32_t epoch;                /* 设备连接/断开/重配 +1 → RT 重置基线 */
    double   scale_mm;             /* 每计数位移 (mm/count) */
    uint64_t stamp_ns;             /* 最近发布时间戳 (诊断) */
} MpgShared_t;

extern MpgShared_t g_mpg_shared;

/* 非实时: 初始化 g_mpg_shared (seq=0, epoch=1, 其余清零, active_axis=0)。
 * // @Context: Non-RealTime (进程初始化) */
void mpg_shared_init(void);

/* 非实时: 取当前快照副本到 *scratch (互斥保护)。修改 *scratch 后调 mpg_commit。
 * // @Context: Non-RealTime Background Thread */
void mpg_read_current(MpgShared_t *scratch);

/* 非实时: 将 *scratch 经 seqlock 写回 g_mpg_shared (写段内完成全部字段修改)。
 * // @Context: Non-RealTime Background Thread */
void mpg_commit(const MpgShared_t *scratch);

/* RT (1ms 硬实时): 单次尝试 seqlock 读。
 * 返回 0 = *out 有效; -1 = 正在发布或撕裂 (调用方本周期跳过, 累计计数保证零丢失)。
 * // @Context: 1ms Hard-RT Thread (EtherCAT)
 * // @Danger: NO BLOCKING, NO MATH.H, NO PRINTF, NO MALLOC, NO SPIN */
int mpg_shared_try_read(MpgShared_t *out);

#endif /* SMC_MPG_H */
