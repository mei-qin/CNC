/*
* mpg_usb.h — M2: USB 物理手轮 (XHC WHB04B-6) hidraw 设备层
*
* 定位 (inc/mpg.h 架构中的 "非实时设备层", 与虚拟手轮 SMC_MpgInject 平级):
*   本线程把物理手轮的 轴选旋钮 / 倍率旋钮 / 手轮增量 翻译成 MpgShared_t,
*   经 mpg_read_current → mpg_commit 发布; RT 侧 ecat_core.c rt_mpg_step 每 1ms
*   消费 Δcounts。本层不含任何运动学/规划逻辑, 也不直接触碰 RT 数据结构。
*
* 设备: XHC WHB04B-6 无线 6 轴手轮, USB VID:PID = 10CE:EB93
*   (LinuxCNC 2.9 src/hal/user_comps/xhc-whb04b-6 逆向, LGPL;
*    另有 10CE:EB70 报为旧版/有线 HB04, 报文布局不同 → 本驱动拒收)
*
* 线程模型: 单个非实时后台线程, 阻塞 poll/read; 设备不在位时 500ms 重扫, 支持热插拔。
*/
#ifndef SMC_MPG_USB_H
#define SMC_MPG_USB_H

/* 启动 hidraw 轮询线程 (幂等: 已启动则直接返回 0)。
 * 调用前提: mpg_shared_init() 已完成 (与 SMC_MpgConfigure 同序, 早于 RT 线程启动)。
 * 启动前读环境变量 (全部可选):
 *   MPG_USB_DEV       强制设备路径 (如 /dev/hidraw2); 置位则跳过 VID:PID 校验
 *   MPG_USB_VERBOSE   1 = 打印轴选/倍率/按键变化
 *   MPG_USB_RAW       1 = 打印每个输入报文原始 hex (协议核对用)
 *   MPG_USB_LCD       1 = 连接时发送 LCD 报告 (默认关; 实测 0x06 为 Feature 报告,
 *                     走 HIDIOCSFEATURE; 负载格式未实机验证, 见 mpg_usb.c)
 *   MPG_USB_SCALE_MAX mm/count 上限 (默认 1.0, 上限 10.0) — 首次上机防误触大步距
 * // @Context: Non-RealTime (进程初始化 / 停机阶段)
 * // @Safe: pthread_create + getenv, 可阻塞。
 * 返回: 0 = 已启动; -1 = 线程创建失败 (手轮不可用, 虚拟注入不受影响) */
int mpg_usb_start(void);

/* 停止轮询线程并 join (未启动则无操作)。发布 device_state=MPG_DEV_NONE + epoch++。
 * // @Context: Non-RealTime (停机阶段, RT 线程退出后)
 * // @Safe: pthread_join 阻塞。 */
void mpg_usb_stop(void);

/* 诊断: 设备当前是否在线 (1=已连接并通过 VID:PID 校验)。
 * // @Context: 任意线程
 * // @Thread-Safety: atomic_int 读, 无锁。 */
int mpg_usb_online(void);

#endif /* SMC_MPG_USB_H */
