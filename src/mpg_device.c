/*
 * mpg_device.c — 手轮 (MPG) 设备无关共享快照层
 *
 * 职责: g_mpg_shared 的生命周期 + seqlock 发布/消费。
 *   - 非实时写者集合 (虚拟手轮 RPC / M2 USB hidraw 线程) 经
 *     mpg_read_current → 修改 → mpg_commit 序列化发布 (互斥 + seqlock)。
 *   - RT 侧 mpg_shared_try_read 单次尝试 (不自旋不重试, 失败只延迟 1 周期;
 *     counts 为每轴独立累计计数, 撕裂读最多丢失"这一拍"的可见性, 下拍补齐,
 *     基线差分语义保证零丢失)。
 * 写段规约 (与 snapshot_hub 同源): seq 奇=写入中, 偶=稳定;
 *   严禁 seq_cst (MFENCE 抖动) — 全部 acquire/release/relaxed。
 */
#include "mpg.h"
#include <pthread.h>
#include <string.h>

MpgShared_t g_mpg_shared;

/* 非实时侧单写者集合互斥 (虚拟 RPC / USB 线程 / 参数通知, 全部短临界区) */
static pthread_mutex_t g_mpg_mutex = PTHREAD_MUTEX_INITIALIZER;

/* @Context: Non-RealTime (进程初始化, 单线程早期)
 * @Safe: memset + atomic store。幂等。 */
void mpg_shared_init(void)
{
    memset(&g_mpg_shared, 0, sizeof(g_mpg_shared));
    atomic_store_explicit(&g_mpg_shared.seq, 0, memory_order_release);
    g_mpg_shared.epoch = 1;   /* 非零初值: RT 侧 mpg_epoch_seen=0 → 首拍必对齐基线 */
}

/* @Context: Non-RealTime Background Thread
 * @Safe: 互斥 + memcpy, 可阻塞。取副本后修改字段, 再经 mpg_commit 发布。 */
void mpg_read_current(MpgShared_t *scratch)
{
    pthread_mutex_lock(&g_mpg_mutex);
    memcpy(scratch, &g_mpg_shared, sizeof(MpgShared_t));
    pthread_mutex_unlock(&g_mpg_mutex);
}

/* @Context: Non-RealTime Background Thread
 * @Safe: 互斥 + memcpy + atomic store, 可阻塞。
 * 写段内完成全部字段修改: seq 首成员, 整体拷贝跳过首部 seq 字段,
 * 保持奇数 "写入中" 标记不被 scratch 里的陈旧偶值覆盖。 */
void mpg_commit(const MpgShared_t *scratch)
{
    pthread_mutex_lock(&g_mpg_mutex);
    /* ---- Step 1: 标记写中 (seq 奇数) ---- */
    uint32_t s = atomic_load_explicit(&g_mpg_shared.seq, memory_order_relaxed);
    atomic_store_explicit(&g_mpg_shared.seq, s + 1, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);

    /* ---- Step 2: 写字段 (跳过 seq) ---- */
    memcpy((unsigned char *)&g_mpg_shared + sizeof(g_mpg_shared.seq),
           (const unsigned char *)scratch + sizeof(scratch->seq),
           sizeof(MpgShared_t) - sizeof(g_mpg_shared.seq));

    /* ---- Step 3: 标记写完成 (seq 偶数) ---- */
    atomic_thread_fence(memory_order_release);
    atomic_store_explicit(&g_mpg_shared.seq, s + 2, memory_order_relaxed);
    pthread_mutex_unlock(&g_mpg_mutex);
}

/* @Context: 1ms Hard-RT Thread (EtherCAT)
 * @Danger: NO BLOCKING, NO MATH.H, NO PRINTF, NO MALLOC, NO SPIN.
 * 单次尝试 seqlock 读: 写中或撕裂一律返回 -1, 调用方本周期跳过
 * (累计计数 + 基线差分语义保证计数零丢失, 仅延迟 1 周期)。
 * memcpy 整体拷贝 (含 payload 里的 seq 副本, 消费方不使用该字段)。 */
int mpg_shared_try_read(MpgShared_t *out)
{
    if (out == NULL) return -1;
    uint32_t s1 = atomic_load_explicit(&g_mpg_shared.seq, memory_order_acquire);
    if (s1 & 1u) return -1;                 /* 写者正在写 */
    memcpy(out, &g_mpg_shared, sizeof(MpgShared_t));
    atomic_thread_fence(memory_order_acquire);
    uint32_t s2 = atomic_load_explicit(&g_mpg_shared.seq, memory_order_acquire);
    return (s1 == s2) ? 0 : -1;             /* 读期间发生发布 → 撕裂 */
}
