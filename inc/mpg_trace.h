/*
* mpg_trace.h — 实机 MPG 手轮轨迹 CSV 采样器 (非实时)
*
* 定位: sim 模式已有 cnc_trace_log_*.csv (含 MPG 4 列), 但实机不写 (smc_api.c 只在
*   sim 分支调 sim_engine_init)。本模块补上实机侧证据链: 非实时线程周期采样
*   "设备层计数 → RT 规划器 → 指令位/反馈位/驱动器跟随误差" 全链, 落 CSV,
*   用于定位"快速拨手轮 → 0x0004 跟随误差警告"这类问题。
*
* 采样源 (全部非实时安全):
*   - SMC_Snapshot_t  (SnapshotHub_ReadLatest, seqlock 单次读, RT 单写者镜像)
*   - MpgShared_t     (mpg_read_current, 互斥读, 设备层计数/倍率/轴选)
*   - g_axis[].current_cmd_pos (RT 写, best-effort 读)
*   - axis_peak_follow_error() (驱动器 TxPDO 0x60F4, 非 RT 诊断读; 仅 inOP 时采)
*
* 写盘策略: 只在"有变化"时写行 (计数变化 / 规划器活动沿 / 设备状态沿 / 报警沿 /
*   跟随误差超警告阈值) + 每 1s 一行心跳, 避免 100Hz 长时间刷爆磁盘。
*/
#ifndef SMC_MPG_TRACE_H
#define SMC_MPG_TRACE_H

/* 启动采样线程 (幂等: 已启动返回 0)。
 * period_ms: 采样周期, <=0 用默认 10ms, 有效范围 [1,1000]。
 * 环境变量:
 *   MPG_TRACE=1            各入口 (machine_start / rpc_server / cnc_test) 据此启动
 *   MPG_TRACE_DIR=<dir>    CSV 输出目录 (默认当前目录)
 *   MPG_TRACE_PERIOD_MS=N  覆盖采样周期
 * // @Context: Non-RealTime (进程初始化 / 停机阶段)
 * // @Safe: fopen/fprintf/fflush/pthread_create, 可阻塞。
 * 返回: 0=已启动; -1=文件或线程创建失败 */
int mpg_trace_start(int period_ms);

/* 停止采样线程并 join + 关闭文件 (未启动则无操作)。
 * // @Context: Non-RealTime (停机阶段) */
void mpg_trace_stop(void);

/* 诊断: 采样线程是否在跑 (1=是)。
 * // @Context: 任意线程
 * // @Thread-Safety: atomic_int 读, 无锁。 */
int mpg_trace_active(void);

#endif /* SMC_MPG_TRACE_H */
