/*
* mpg_usb.c — M2: USB 物理手轮 (XHC WHB04B-6) hidraw 设备层
*
* 职责: 把物理手轮的 轴选旋钮 / 倍率旋钮 / 手轮增量 翻译成 MpgShared_t, 经
*   mpg_read_current → mpg_commit 发布给 RT (ecat_core.c rt_mpg_step)。
*   本文件是 inc/mpg.h 架构里的 "非实时设备层", 与虚拟手轮 SMC_MpgInject 平级,
*   不含任何运动学/规划逻辑。
*
* 协议来源: LinuxCNC 2.9 src/hal/user_comps/xhc-whb04b-6 (LGPL, R. Rubien / alkabal)
*   USB VID:PID = 10CE:EB93 (WHB04B-6 无线 6 轴)
*   本机实测 (2026-12-04, /dev/hidraw3, HID_NAME=KTURT.LTD, drv=hid-generic) 报告描述符:
*     06 00 ff 09 01 a1 01 | 85 04 09 01 15 00 26 ff 00 95 07 75 08 81 02 c0
*       → 输入 Report ID 0x04 + 7 字节 = 8 字节 (与下方偏移表逐字节吻合)
*     06 00 ff 09 01 a1 01 | 85 06 09 01 15 00 26 ff 00 95 07 75 08 b1 06 c0
*       → 0x06 声明为 Feature 报告 (b1 06), 非 Output → 发送必须用 HIDIOCSFEATURE
*   实机抓包验证 (2026-12-04, root hexdump, 旋钮扫档):
*     连接形态: 手柄经 USB 线直插工控机 (有线模式, USB 总线供电) — 无线模式
*               才需要电池, 本形态无电池依赖; /dev/hidraw3 在线 = 手柄真实在线
*     轴选 [5]: 06=OFF 11=X 12=Y 13=Z 14=A 15=B 16=C — 码表逐档命中
*     手轮 [6]: 每包独立增量 (非累计): 正拨 2 格 = +1,0,+1,0; 反拨 2 格 = FE,0
*               → counts[idx] += delta 语义正确; 0 增量包不发布
*     倍率 [4]: 0x0D 档命中; 0x0E..0x1B/Lead 与按键 [2][3] 尚未扫档 (未验证项)
*   输入包 8 字节 (hidraw read 首字节即 report id):
*     [0] header                  = 0x04 (输入 report id)
*     [1] randomByte              厂商随机字节 (不用)
*     [2] buttonKeyCode1          按键码 (见 k_button_names)
*     [3] buttonKeyCode2          第二键码 (Fn 修饰键 = 0x0C)
*     [4] rotaryButtonFeedKeyCode 倍率/步距旋钮码
*     [5] rotaryButtonAxisKeyCode 轴选旋钮码
*     [6] stepCount               手轮增量 (int8, 带符号补码)
*     [7] crc                     算法未公开 → 不校验 (与 LinuxCNC 同)
*   输出包 (LCD): 3 × 8 字节 block, 每 block 首字节 report id 0x06, 承载 21 字节
*     逻辑数据 (header 0xFDFE + seed + displayModeFlags + 3 坐标 + feedRate +
*     spindleFeedRate + padding)。本版本默认不发, 见 lcd_send_display()。
*
* 架构红线 (与 inc/mpg.h / AGENTS.md 一致):
*   1. 绝不直接写 g_mpg_shared 本体, 只经 mpg_read_current/mpg_commit (写者集合互斥)。
*   2. 绝不改 enabled / vel_mode — 软使能与模式归 SMC_MpgConfigure / 档案 [mpg] 管。
*   3. 绝不写 counts 清零 — 每轴独立累计器, 切轴/重连都不清 (RT 侧 epoch + 基线
*      无条件更新负责吞掉脏 Δ)。
*   4. 只在非实时线程运行: poll/read/open/printf 允许; 严禁触碰 RT 数据结构。
*   5. 连接/断开必须 epoch++ → RT 重置基线, 防重连计数回绕跳变。
*/
#include "mpg_usb.h"
#include "mpg.h"            /* MpgShared_t / mpg_read_current / mpg_commit */
#include "global_def.h"     /* g_axis_map (字母 → 轴索引) */
#include "event_logger.h"   /* EventLogger_Push: 0x004A 设备状态变化 */
#include <stdatomic.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>
#include <errno.h>
#include <time.h>
#include <sys/ioctl.h>
#include <linux/hidraw.h>   /* HIDIOCSFEATURE (LCD 走 Feature 报告) */

/* ================== 设备标识 / 报文常量 ================== */
#define MPG_USB_VID          0x10CEu
#define MPG_USB_PID_WHB04B6  0xEB93u   /* WHB04B-6 无线 6 轴 */
#define MPG_USB_REPORT_LEN   8
#define MPG_USB_HDR_IN       0x04u     /* 输入 report id */
#define MPG_USB_HDR_OUT      0x06u     /* 输出 report id (LCD) */
#define MPG_USB_SCAN_MAX     64        /* /dev/hidraw0..63 */
#define MPG_USB_POLL_MS      200       /* poll 超时 = 心跳周期 */
#define MPG_USB_RESCAN_MS    500       /* 设备不在位时的重扫间隔 */
#define MPG_USB_SCALE_CAP_D  1.0       /* mm/count 默认上限 (首次上机保守值) */
#define MPG_USB_SCALE_CAP_MX 10.0      /* 上限允许的最大配置值 */

/* 输入包字节偏移 (协议唯一维护点 — 实机核对后只改这里) */
enum {
    MPG_OFF_HEADER = 0,
    MPG_OFF_RANDOM = 1,
    MPG_OFF_KEY1   = 2,
    MPG_OFF_KEY2   = 3,
    MPG_OFF_FEED   = 4,
    MPG_OFF_AXIS   = 5,
    MPG_OFF_STEP   = 6,
    MPG_OFF_CRC    = 7
};

/* 轴选旋钮码 → 轴字母 (0x06 = OFF, 0x00 = 未定义 → 返回 0 = 无轴选) */
static const struct { uint8_t code; char letter; } k_axis_codes[] = {
    { 0x11, 'X' }, { 0x12, 'Y' }, { 0x13, 'Z' },
    { 0x14, 'A' }, { 0x15, 'B' }, { 0x16, 'C' },
};

/* 倍率旋钮码 → 每计数位移 mm/count (STEP 模式步距表, 与 LinuxCNC
 * HandwheelStepModeStepSize {0.001,0.01,0.1,1,5,10} 同源) */
static const struct { uint8_t code; double mm_per_count; } k_feed_codes[] = {
    { 0x0D, 0.001 }, { 0x0E, 0.01 }, { 0x0F, 0.1  },
    { 0x10, 1.0   }, { 0x1A, 5.0  }, { 0x1B, 10.0 },
};
#define MPG_FEED_LEAD_A 0x1Cu   /* Lead 档 (主轴倍率语义) */
#define MPG_FEED_LEAD_B 0x9Bu   /* 另一固件版本的 Lead 档 */

/* 按键码 → 名称 (仅用于日志; 本版本不把任何按键绑定到运动/工艺命令) */
static const struct { uint8_t code; const char *name; } k_button_names[] = {
    { 0x01, "reset"      }, { 0x02, "stop"       }, { 0x03, "start-pause" },
    { 0x04, "feed-plus"  }, { 0x05, "feed-minus" }, { 0x06, "spindle-plus" },
    { 0x07, "spindle-minus" }, { 0x08, "m-home"   }, { 0x09, "safe-z" },
    { 0x0A, "w-home"     }, { 0x0B, "s-on-off"   }, { 0x0C, "fn" },
    { 0x0D, "probe-z"    }, { 0x0E, "mode-continuous" }, { 0x0F, "mode-step" },
    { 0x10, "macro-10"   },
};

/* ================== 线程私有静态状态 (无动态分配) ================== */
static pthread_t      g_tid;
static atomic_int     g_started;              /* 幂等守卫 */
static atomic_int     g_online;               /* 诊断: 设备在线 */
static atomic_int     g_stop;                 /* 退出请求 */
static int            g_verbose;
static int            g_raw;
static int            g_lcd;
static double         g_scale_cap = MPG_USB_SCALE_CAP_D;
static const char    *g_dev_override;

/* ================== 纯函数: 码表翻译 ================== */

/* @Context: Non-RealTime Background Thread
 * @Safe: 纯查表, 无副作用。
 * 返回轴字母 ('X'..'C'); OFF(0x06)/未定义(0x00)/未知码 → 0 (无轴选) */
static char axis_code_to_letter(uint8_t code)
{
    for (size_t i = 0; i < sizeof(k_axis_codes) / sizeof(k_axis_codes[0]); ++i)
        if (k_axis_codes[i].code == code) return k_axis_codes[i].letter;
    return 0;
}

/* @Context: Non-RealTime Background Thread
 * @Safe: 纯查表, 无副作用。
 * 返回 0 = 已知档位 (*out 有效); 1 = Lead 档 (禁动); -1 = 未知码 (保持原档) */
static int feed_code_to_scale(uint8_t code, double *out)
{
    if (code == MPG_FEED_LEAD_A || code == MPG_FEED_LEAD_B) return 1;
    for (size_t i = 0; i < sizeof(k_feed_codes) / sizeof(k_feed_codes[0]); ++i) {
        if (k_feed_codes[i].code == code) {
            if (out) *out = k_feed_codes[i].mm_per_count;
            return 0;
        }
    }
    return -1;
}

/* @Context: Non-RealTime Background Thread
 * @Safe: 纯查表, 无副作用。未知码返回 NULL (供日志标注) */
static const char *button_name(uint8_t code)
{
    for (size_t i = 0; i < sizeof(k_button_names) / sizeof(k_button_names[0]); ++i)
        if (k_button_names[i].code == code) return k_button_names[i].name;
    return NULL;
}

static uint64_t now_ns(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_REALTIME, &ts) != 0) return 0;
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

/* ================== 快照发布 (唯一写 g_mpg_shared 的入口) ================== */

typedef struct {
    uint8_t  dev_state;   /* MPG_DEV_* */
    int      bump_epoch;  /* 1 = epoch++ (RT 重置基线) */
    int      set_axis;    /* 1 = 写 active_axis */
    int8_t   axis;        /* 轴字母, 0 = 无轴选 */
    int      set_scale;   /* 1 = 写 scale_mm */
    double   scale;
    int      axis_idx;    /* >=0 且 delta!=0 → counts[axis_idx] += delta */
    int32_t  delta;
    int32_t  wheel_delta; /* !=0 → wheel_counts += wheel_delta (与轴选/Lead 无关, 手轮模拟用) */
} MpgUsbPub_t;

/* @Context: Non-RealTime Background Thread (mpg_usb 轮询线程)
 * @Safe: 互斥 + seqlock 发布, 可阻塞。
 * @Thread-Safety: g_mpg_shared 写者集合成员 (虚拟 RPC / 参数通知 / 本线程),
 *   全部经 mpg_read_current/mpg_commit 序列化。
 *   已知缝隙: read 与 commit 之间不持锁, 与 SMC_MpgInject 并发时可能覆盖其
 *   同拍写入 — 与 smc_api.c 既有约定一致 (仅影响虚拟注入这一调试通道)。
 *   本线程只在"有变化"时发布, 把缝隙窗口压到最小。 */
static void publish(const MpgUsbPub_t *p)
{
    MpgShared_t s;
    mpg_read_current(&s);

    s.device_state = p->dev_state;
    if (p->bump_epoch) s.epoch += 1u;          /* uint32 自然回绕, RT 只比不等 */
    if (p->set_axis)   s.active_axis = p->axis;
    if (p->set_scale)  s.scale_mm    = p->scale;
    if (p->axis_idx >= 0 && p->axis_idx < AXIS_NUM && p->delta != 0)
        s.counts[p->axis_idx] += p->delta;     /* 累计器只增不清 */
    if (p->wheel_delta != 0)
        s.wheel_counts += p->wheel_delta;      /* 与轴选无关的累计格数 (手轮模拟) */
    s.stamp_ns = now_ns();

    mpg_commit(&s);
}

/* ================== 设备枚举 / 打开 ================== */

/* @Context: Non-RealTime Background Thread
 * @Safe: 文件 I/O (sysfs uevent), 可阻塞。
 * 校验 /sys/class/hidraw/<name>/device/uevent 的 HID_ID=bus:vendor:product */
static int dev_matches(const char *hidraw_name)
{
    char path[160], line[256];
    snprintf(path, sizeof(path), "/sys/class/hidraw/%s/device/uevent", hidraw_name);
    FILE *fp = fopen(path, "r");
    if (!fp) return 0;

    int ok = 0;
    while (fgets(line, sizeof(line), fp)) {
        unsigned bus = 0, vid = 0, pid = 0;
        if (sscanf(line, "HID_ID=%x:%x:%x", &bus, &vid, &pid) == 3) {
            ok = (vid == MPG_USB_VID && pid == MPG_USB_PID_WHB04B6);
            break;
        }
    }
    fclose(fp);
    return ok;
}

/* @Context: Non-RealTime Background Thread
 * @Safe: open() + sysfs 读取, 可阻塞。
 * 返回 fd (>=0) 并把设备路径写入 name_out; 未找到返回 -1 */
static int open_device(char *name_out, size_t cap)
{
    if (g_dev_override) {                       /* 强制路径: 跳过 VID:PID 校验 */
        int fd = open(g_dev_override, O_RDWR | O_CLOEXEC);
        if (fd < 0) fd = open(g_dev_override, O_RDONLY | O_CLOEXEC);
        if (fd >= 0 && name_out) snprintf(name_out, cap, "%s", g_dev_override);
        return fd;
    }

    for (int i = 0; i < MPG_USB_SCAN_MAX; ++i) {
        char dev[64], name[32];
        snprintf(dev,  sizeof(dev),  "/dev/hidraw%d", i);
        snprintf(name, sizeof(name), "hidraw%d", i);

        int fd = open(dev, O_RDWR | O_CLOEXEC);   /* LCD 发送需要写权限 */
        if (fd < 0) fd = open(dev, O_RDONLY | O_CLOEXEC);
        if (fd < 0) continue;

        if (!dev_matches(name)) { close(fd); continue; }
        if (name_out) snprintf(name_out, cap, "%s", dev);
        return fd;
    }
    return -1;
}

/* ================== LCD 输出 (可选, 默认关) ================== */

/* @Context: Non-RealTime Background Thread
 * @Safe: ioctl/write 阻塞 I/O。
 * ⚠ 报文格式取自 LinuxCNC 逆向; 本机实测报告描述符 (2026-12-04, /dev/hidraw3
 *   VID:PID=10CE:EB93, HID_NAME=KTURT.LTD) 已确认:
 *     85 04 / 95 07 / 75 08 / 81 02 → 输入 Report ID 0x04 + 7 字节 (共 8)
 *     85 06 / 95 07 / 75 08 / b1 06 → 0x06 声明为 **Feature** 报告 (不是 Output)
 *   ⇒ hidraw 必须用 HIDIOCSFEATURE 发送; write() 只发 Output report, 本设备未声明,
 *     会返回 -EINVAL。write() 仅作兜底 (其它固件可能声明为 Output)。
 *   21 字节负载 = header(2) seed(1) displayModeFlags(1) 坐标×3(12) feedRate(2)
 *   spindleFeedRate(2) padding(1), 拆成 3 个 7 字节 block。
 *   header 0xFDFE 按小端内存序发 FE FD (另一可能为 FD FE, 待实机确认)。
 *   坐标/倍率全部发 0 (LCD 只显示 0), 待后续接 g_axis[].current_cmd_pos。
 *   发送失败不致命: 只影响显示, 不影响手轮计数链。 */
static void lcd_send_display(int fd)
{
    uint8_t payload[21];
    memset(payload, 0, sizeof(payload));
    payload[0] = 0xFE;   /* header 0xFDFE, 小端内存序 (未实机验证) */
    payload[1] = 0xFD;
    payload[2] = 0x00;   /* seed */
    payload[3] = 0x02;   /* displayModeFlags: stepMode=MPG(2), isReset=0, 相对坐标=0 */

    for (int b = 0; b < 3; ++b) {
        uint8_t blk[8];
        blk[0] = MPG_USB_HDR_OUT;
        memcpy(&blk[1], &payload[b * 7], 7);
        /* HIDIOCSFEATURE 的长度含首字节 report id */
        if (ioctl(fd, HIDIOCSFEATURE((int)sizeof(blk)), blk) < 0) {
            ssize_t w = write(fd, blk, sizeof(blk));   /* 兜底: Output 型固件 */
            (void)w;
        }
    }
}

/* ================== 轮询线程主体 ================== */

/* @Context: Non-RealTime Background Thread (独立 pthread, 非 RT)
 * @Safe: poll/read/open/write/printf/usleep 全部允许 (非实时线程)。
 * @Danger: 严禁触碰 g_interpolator / g_axis[] 等 RT 数据结构; 本线程只写
 *   g_mpg_shared (经 publish) 与自身静态状态。
 * @Thread-Safety: g_online/g_stop 为 atomic; g_mpg_shared 经 publish 序列化。 */
static void *mpg_usb_thread(void *arg)
{
    (void)arg;
    char devname[96] = {0};

    while (!atomic_load_explicit(&g_stop, memory_order_acquire)) {

        int fd = open_device(devname, sizeof(devname));
        if (fd < 0) {
            usleep(MPG_USB_RESCAN_MS * 1000);
            continue;
        }

        /* ---- 上线: device_state=USB + epoch++ (RT 重置基线) + 无轴选 ---- */
        {
            MpgUsbPub_t p = { MPG_DEV_USB, 1, 1, 0, 0, 0.0, -1, 0 };
            publish(&p);
        }
        atomic_store_explicit(&g_online, 1, memory_order_release);
        EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, 0x004A, (int32_t)MPG_DEV_USB,
                         "mpg usb device connected");
        printf("[mpg_usb] 已连接 %s (VID:PID=%04X:%04X, scale_cap=%.3f mm/count)\n",
               devname, MPG_USB_VID, MPG_USB_PID_WHB04B6, g_scale_cap);

        if (g_lcd) lcd_send_display(fd);

        /* 会话内状态 (仅本线程读写) */
        int8_t  last_axis       = 0;
        uint8_t last_feed_code  = 0;
        int     last_inhibit    = 0;
        uint8_t last_key1       = 0;
        uint8_t last_key2       = 0;
        int     bad_reports     = 0;
        int     logged_unmapped = 0;
        int     logged_unknown_axis = 0;

        for (;;) {
            if (atomic_load_explicit(&g_stop, memory_order_acquire)) break;

            struct pollfd pfd;
            pfd.fd      = fd;
            pfd.events  = POLLIN;
            pfd.revents = 0;

            int pr = poll(&pfd, 1, MPG_USB_POLL_MS);
            if (pr < 0) {
                if (errno == EINTR) continue;
                break;                                   /* 其它错误 → 视为断开 */
            }
            if (pr == 0) {
                /* 心跳: 虚拟注入会把 device_state 改回 VIRTUAL, 这里夺回 USB
                 * (smc_api.c SMC_MpgInject 注释约定的行为) */
                MpgShared_t s;
                mpg_read_current(&s);
                if (s.device_state != MPG_DEV_USB) {
                    MpgUsbPub_t p = { MPG_DEV_USB, 0, 0, 0, 0, 0.0, -1, 0 };
                    publish(&p);
                }
                continue;
            }
            if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) break;

            uint8_t buf[MPG_USB_REPORT_LEN + 8];
            ssize_t n = read(fd, buf, sizeof(buf));
            if (n <= 0) break;                            /* 拔出 / EIO */

            if (n != MPG_USB_REPORT_LEN || buf[MPG_OFF_HEADER] != MPG_USB_HDR_IN) {
                if (++bad_reports <= 5)
                    printf("[mpg_usb] 丢弃异常报文 len=%zd hdr=0x%02X\n",
                           n, (n > 0) ? (unsigned)buf[MPG_OFF_HEADER] : 0u);
                continue;
            }
            if (g_raw) {
                printf("[mpg_usb] rx:");
                for (ssize_t i = 0; i < n; ++i) printf(" %02X", (unsigned)buf[i]);
                printf("\n");
            }

            uint8_t axis_code = buf[MPG_OFF_AXIS];
            uint8_t feed_code = buf[MPG_OFF_FEED];
            int8_t  delta     = (int8_t)buf[MPG_OFF_STEP];
            uint8_t key1      = buf[MPG_OFF_KEY1];
            uint8_t key2      = buf[MPG_OFF_KEY2];

            /* ---- 轴选 ---- */
            char letter   = axis_code_to_letter(axis_code);
            int  axis_idx = (letter >= 'A' && letter <= 'Z')
                            ? g_axis_map[letter - 'A'] : -1;
            if (letter && axis_idx < 0 && !logged_unmapped) {
                printf("[mpg_usb] 轴选 %c 在本机未配置 (g_axis_map=-1), 该轴计数丢弃\n",
                       letter);
                logged_unmapped = 1;
            }
            if (!letter && axis_code != 0x06 && axis_code != 0x00
                && !logged_unknown_axis) {
                printf("[mpg_usb] 未知轴选码 0x%02X (请记录, 便于补码表)\n",
                       (unsigned)axis_code);
                logged_unknown_axis = 1;
            }

            /* ---- 倍率旋钮 (Lead 档 = 主轴倍率语义 → 禁止手轮驱动轴) ---- */
            double sc = 0.0;
            int    fk = feed_code_to_scale(feed_code, &sc);
            int    inhibit = (fk == 1);
            if (inhibit && !last_inhibit)
                printf("[mpg_usb] 倍率旋钮 → Lead 档: 手轮计数暂停 (不驱动轴)\n");
            last_inhibit = inhibit;

            /* ---- 组装发布 (只在有变化时 commit) ---- */
            MpgUsbPub_t p = { MPG_DEV_USB, 0, 0, 0, 0, 0.0, -1, 0 };
            int dirty = 0;

            if ((int8_t)letter != last_axis) {
                last_axis  = (int8_t)letter;
                p.set_axis = 1;
                p.axis     = last_axis;
                dirty      = 1;
                if (g_verbose)
                    printf("[mpg_usb] 轴选 → %c (code=0x%02X)\n",
                           letter ? letter : '-', (unsigned)axis_code);
            }

            if (fk == 0 && feed_code != last_feed_code) {
                double use = sc;
                if (use > g_scale_cap) {
                    printf("[mpg_usb] 档位 %.3f mm/count 超上限 %.3f, 已钳制 "
                           "(MPG_USB_SCALE_MAX 可放宽)\n", sc, g_scale_cap);
                    use = g_scale_cap;
                }
                last_feed_code = feed_code;
                p.set_scale = 1;
                p.scale     = use;
                dirty       = 1;
                if (g_verbose)
                    printf("[mpg_usb] 倍率 → %.3f mm/count (code=0x%02X)\n",
                           use, (unsigned)feed_code);
            } else if (fk != 0) {
                /* 记住非档位码 (Lead/未知), 旋钮回到档位时必然触发一次更新 */
                last_feed_code = feed_code;
            }

            if (axis_idx >= 0 && !inhibit && delta != 0) {
                p.axis_idx = axis_idx;
                p.delta    = (int32_t)delta;
                dirty      = 1;
            }

            /* 手轮模拟 (2026-12-08): 与轴选/倍率旋钮无关的格数 — 轴选 OFF 或 Lead 档时
             * 单轴点动照旧不驱动, 但沿程序路径的手轮模拟仍要收到这一格 */
            if (delta != 0) {
                p.wheel_delta = (int32_t)delta;
                dirty          = 1;
            }

            if (dirty) publish(&p);

            /* ---- 按键: 只记录, 不绑定任何运动/工艺命令 ---- */
            if (key1 != last_key1 || key2 != last_key2) {
                if (g_verbose) {
                    printf("[mpg_usb] 按键 key1=0x%02X(%s) key2=0x%02X(%s)\n",
                           (unsigned)key1, button_name(key1) ? button_name(key1) : "?",
                           (unsigned)key2, button_name(key2) ? button_name(key2) : "?");
                } else if (key1 && !button_name(key1)) {
                    printf("[mpg_usb] 未知按键码 key1=0x%02X (请记录, 便于后续绑定)\n",
                           (unsigned)key1);
                }
                last_key1 = key1;
                last_key2 = key2;
            }
        }

        close(fd);

        /* ---- 下线: device_state=NONE + epoch++ + 无轴选 (RT 受控减速停) ---- */
        {
            MpgUsbPub_t p = { MPG_DEV_NONE, 1, 1, 0, 0, 0.0, -1, 0 };
            publish(&p);
        }
        atomic_store_explicit(&g_online, 0, memory_order_release);
        EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, 0x004A, (int32_t)MPG_DEV_NONE,
                         "mpg usb device disconnected");
        printf("[mpg_usb] 设备断开, %d ms 后重扫\n", MPG_USB_RESCAN_MS);
    }

    return NULL;
}

/* ================== 对外 API ================== */

/* @Context: Non-RealTime (进程初始化, RT 线程启动前后均可)
 * @Safe: getenv + pthread_create, 可阻塞。
 * @Thread-Safety: atomic_compare_exchange_strong 保证幂等 (并发重复调用只起一个线程)。 */
int mpg_usb_start(void)
{
    int expected = 0;
    if (!atomic_compare_exchange_strong(&g_started, &expected, 1)) return 0;

    const char *v;
    if ((v = getenv("MPG_USB_DEV"))     && *v) g_dev_override = v;
    if ((v = getenv("MPG_USB_VERBOSE")))       g_verbose = atoi(v);
    if ((v = getenv("MPG_USB_RAW")))           g_raw     = atoi(v);
    if ((v = getenv("MPG_USB_LCD")))           g_lcd     = atoi(v);
    if ((v = getenv("MPG_USB_SCALE_MAX"))) {
        double c = strtod(v, NULL);
        if (c > 0.0 && c <= MPG_USB_SCALE_CAP_MX) g_scale_cap = c;
        else printf("[mpg_usb] MPG_USB_SCALE_MAX=%s 越界 (0, %.1f], 忽略\n",
                    v, MPG_USB_SCALE_CAP_MX);
    }

    atomic_store_explicit(&g_stop, 0, memory_order_release);
    if (pthread_create(&g_tid, NULL, mpg_usb_thread, NULL) != 0) {
        atomic_store_explicit(&g_started, 0, memory_order_release);
        printf("[mpg_usb] 线程创建失败\n");
        return -1;
    }

    printf("[mpg_usb] hidraw 轮询线程已启动 (VID:PID=%04X:%04X, scale_cap=%.3f, "
           "lcd=%d, verbose=%d, raw=%d, dev=%s)\n",
           MPG_USB_VID, MPG_USB_PID_WHB04B6, g_scale_cap, g_lcd, g_verbose, g_raw,
           g_dev_override ? g_dev_override : "(自动扫描)");
    return 0;
}

/* @Context: Non-RealTime (停机阶段)
 * @Safe: pthread_join 阻塞。线程最长 MPG_USB_POLL_MS 后自行退出。 */
void mpg_usb_stop(void)
{
    if (!atomic_load_explicit(&g_started, memory_order_acquire)) return;
    atomic_store_explicit(&g_stop, 1, memory_order_release);
    pthread_join(g_tid, NULL);
    atomic_store_explicit(&g_started, 0, memory_order_release);
    printf("[mpg_usb] 轮询线程已停止\n");
}

/* @Context: 任意线程
 * @Thread-Safety: atomic_int acquire 读, 无锁。 */
int mpg_usb_online(void)
{
    return atomic_load_explicit(&g_online, memory_order_acquire);
}
