/*
* mpg_trace.c — 实机 MPG 手轮轨迹 CSV 采样器 (非实时)
*
* 职责: 周期采样 "设备层计数 → RT 规划器 → 指令位 / 反馈位 / 驱动器跟随误差" 全链,
*   落 CSV, 供实机排障 (典型场景: 快速拨手轮触发 DRIVE 0x0004 跟随误差警告)。
*
* 线程模型: 单个非实时 pthread, 周期 usleep; 文件 I/O 全部在本线程 (RT 线程零参与)。
* 红线: 本模块不写任何 RT 数据结构, 不改 g_mpg_shared; 只读。
*/
#include "mpg_trace.h"
#include "mpg.h"            /* MpgShared_t / mpg_read_current */
#include "snapshot_hub.h"   /* SMC_Snapshot_t / SnapshotHub_ReadLatest */
#include "global_def.h"     /* g_axis[] / inOP */
#include "axis_ctrl.h"      /* axis_peak_follow_error (TxPDO 0x60F4) */
#include <stdatomic.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <time.h>

#define MPG_TRACE_DEFAULT_MS   10        /* 100Hz */
#define MPG_TRACE_MAX_MS       1000
#define MPG_TRACE_MAX_ROWS     2000000ul /* 写满后停止写行 (防撑爆磁盘), 线程继续存活 */

/* ================== 静态状态 (无动态分配) ================== */
static pthread_t  g_tid;
static atomic_int g_active;              /* 幂等守卫 */
static atomic_int g_stop;                /* 退出请求 */
static int        g_period_ms = MPG_TRACE_DEFAULT_MS;
static FILE      *g_fp;

/* @Context: Non-RealTime Background Thread (采样线程)
 * @Safe: fprintf, 可阻塞。列序与 write_row 严格一致。 */
static void write_header(FILE *fp)
{
    fprintf(fp, "ts_ms,cycle,dev_state,axis_sel,scale_mm,epoch,enabled,vel_mode");
    for (int a = 0; a < AXIS_NUM; ++a) fprintf(fp, ",counts%d", a);
    fprintf(fp, ",mpg_axis,mpg_moving,mpg_vel_mm_s,mpg_target_pos");
    for (int a = 0; a < AXIS_NUM; ++a) fprintf(fp, ",cmd%d", a);
    for (int a = 0; a < AXIS_NUM; ++a) fprintf(fp, ",fb%d", a);
    for (int a = 0; a < AXIS_NUM; ++a) fprintf(fp, ",ferr%d", a);
    fprintf(fp, ",alarm\n");
}

/* @Context: Non-RealTime Background Thread (采样线程)
 * @Safe: fprintf + fflush, 可阻塞。
 * @Thread-Safety: snapshot 经 seqlock 单次读; g_axis[].current_cmd_pos 为 RT 单写者
 *   字段的 best-effort 读 (double 对齐, 撕裂仅影响单行诊断值);
 *   axis_peak_follow_error 读 IOmap, 仅 inOP 时采 (非 OP 时写 -1, 防读到残留值)。 */
static void write_row(FILE *fp, const SMC_Snapshot_t *s, const MpgShared_t *m,
                      const int32_t ferr[AXIS_NUM])
{
    fprintf(fp, "%.1f,%u,%u,%d,%.4f,%u,%d,%d",
            s->uptime_ms, s->cycle, (unsigned)m->device_state, (int)m->active_axis,
            m->scale_mm, m->epoch, (int)m->enabled, (int)m->vel_mode);
    for (int a = 0; a < AXIS_NUM; ++a) fprintf(fp, ",%d", m->counts[a]);
    fprintf(fp, ",%d,%u,%.4f,%.4f",
            (int)s->mpg_axis, (unsigned)s->mpg_moving,
            s->mpg_vel_mm_s, s->mpg_target_pos);
    for (int a = 0; a < AXIS_NUM; ++a) fprintf(fp, ",%.4f", g_axis[a].current_cmd_pos);
    for (int a = 0; a < AXIS_NUM; ++a) fprintf(fp, ",%.4f", s->machine_pos[a]);
    for (int a = 0; a < AXIS_NUM; ++a) fprintf(fp, ",%d", ferr[a]);
    fprintf(fp, ",%d\n", s->sys_alarm_state);
    fflush(fp);
}

/* @Context: Non-RealTime Background Thread (独立 pthread, 非 RT)
 * @Safe: usleep / SnapshotHub_ReadLatest / mpg_read_current / fprintf 全部允许。
 * @Danger: 严禁写 g_interpolator / g_axis[] / g_mpg_shared — 本线程只读。
 * @Thread-Safety: g_stop/g_active 为 atomic; 文件句柄仅本线程使用。 */
static void *mpg_trace_thread(void *arg)
{
    (void)arg;
    int32_t      last_counts[AXIS_NUM];
    int32_t      ferr[AXIS_NUM];
    int          last_dev    = -1;
    int          last_moving = -1;
    int          last_alarm  = -1;
    unsigned long tick = 0;
    unsigned long rows = 0;
    int          capped = 0;
    int          heartbeat = 1000 / g_period_ms;

    memset(last_counts, 0, sizeof(last_counts));
    if (heartbeat < 1) heartbeat = 1;

    while (!atomic_load_explicit(&g_stop, memory_order_acquire)) {
        usleep((useconds_t)g_period_ms * 1000u);
        tick++;

        SMC_Snapshot_t s;
        if (SnapshotHub_ReadLatest(&s) != 0 && s.magic != SMC_SNAPSHOT_MAGIC)
            continue;                       /* hub 尚未发布或帧无效 */
        if (s.magic != SMC_SNAPSHOT_MAGIC) continue;

        MpgShared_t m;
        mpg_read_current(&m);

        /* 跟随误差 (驱动器 0x60F4): 仅总线 OP 时采, 否则写 -1 */
        int ferr_hot = 0;
        for (int a = 0; a < AXIS_NUM; ++a) {
            ferr[a] = inOP ? axis_peak_follow_error(a) : -1;
            if (ferr[a] > FOLLOW_ERR_WARN_PULSE) ferr_hot = 1;
        }

        int changed = ferr_hot;
        for (int a = 0; a < AXIS_NUM; ++a) {
            if (m.counts[a] != last_counts[a]) { changed = 1; break; }
        }
        if ((int)s.mpg_moving != last_moving)        changed = 1;
        if ((int)s.mpg_device_state != last_dev)     changed = 1;
        if (s.sys_alarm_state != last_alarm)         changed = 1;
        if (tick % (unsigned long)heartbeat == 0)    changed = 1;   /* 1s 心跳行 */

        if (!changed) continue;

        if (rows >= MPG_TRACE_MAX_ROWS) {
            if (!capped) {
                printf("[mpg_trace] 已达 %lu 行上限, 停止写盘 (线程保持存活)\n",
                       MPG_TRACE_MAX_ROWS);
                capped = 1;
            }
            continue;
        }

        write_row(g_fp, &s, &m, ferr);
        rows++;

        memcpy(last_counts, m.counts, sizeof(last_counts));
        last_dev    = (int)s.mpg_device_state;
        last_moving = (int)s.mpg_moving;
        last_alarm  = s.sys_alarm_state;
    }

    printf("[mpg_trace] 采样线程退出 (共写 %lu 行)\n", rows);
    return NULL;
}

/* ================== 对外 API ================== */

/* @Context: Non-RealTime (进程初始化 / 停机阶段)
 * @Safe: fopen/fprintf/pthread_create, 可阻塞。
 * @Thread-Safety: atomic_compare_exchange_strong 保证幂等 (并发重复调用只起一个线程)。 */
int mpg_trace_start(int period_ms)
{
    int expected = 0;
    if (!atomic_compare_exchange_strong(&g_active, &expected, 1)) return 0;

    const char *v;
    if (period_ms > 0) g_period_ms = period_ms;
    if ((v = getenv("MPG_TRACE_PERIOD_MS")) && atoi(v) > 0)
        g_period_ms = atoi(v);
    if (g_period_ms < 1)             g_period_ms = 1;
    if (g_period_ms > MPG_TRACE_MAX_MS) g_period_ms = MPG_TRACE_MAX_MS;

    const char *dir = getenv("MPG_TRACE_DIR");
    if (!dir || !*dir) dir = ".";

    char path[256];
    time_t now = time(NULL);
    struct tm tmv;
    localtime_r(&now, &tmv);
    char stamp[32];
    strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &tmv);
    snprintf(path, sizeof(path), "%s/mpg_trace_%s.csv", dir, stamp);

    g_fp = fopen(path, "w");
    if (!g_fp) {
        printf("[mpg_trace] 无法创建 %s\n", path);
        atomic_store_explicit(&g_active, 0, memory_order_release);
        return -1;
    }
    write_header(g_fp);
    fflush(g_fp);

    atomic_store_explicit(&g_stop, 0, memory_order_release);
    if (pthread_create(&g_tid, NULL, mpg_trace_thread, NULL) != 0) {
        printf("[mpg_trace] 线程创建失败\n");
        fclose(g_fp);
        g_fp = NULL;
        atomic_store_explicit(&g_active, 0, memory_order_release);
        return -1;
    }

    printf("[mpg_trace] CSV 已开启: %s (周期 %d ms, 仅变化时写行 + 1s 心跳)\n",
           path, g_period_ms);
    return 0;
}

/* @Context: Non-RealTime (停机阶段)
 * @Safe: pthread_join + fclose 阻塞。 */
void mpg_trace_stop(void)
{
    if (!atomic_load_explicit(&g_active, memory_order_acquire)) return;
    atomic_store_explicit(&g_stop, 1, memory_order_release);
    pthread_join(g_tid, NULL);
    if (g_fp) { fclose(g_fp); g_fp = NULL; }
    atomic_store_explicit(&g_active, 0, memory_order_release);
    printf("[mpg_trace] 采样线程已停止\n");
}

/* @Context: 任意线程
 * @Thread-Safety: atomic_int acquire 读, 无锁。 */
int mpg_trace_active(void)
{
    return atomic_load_explicit(&g_active, memory_order_acquire);
}
