#include "overtravel.h"
#include "smc_api.h"
#include "global_def.h"
#include "ecat_core.h"
#include "axis_ctrl.h"
#include "gcode_parser.h"
#include "kinematics.h"
#include "bspline_engine.h"
#include "trace_logger.h"
#include "sim_drive.h"
#include "preview_streamer.h"   /* P0-b v2: PreviewStreamer_GetWriteSeq */
#include "event_logger.h"       /* P1-b: EventLogger_Push */
#include "param_store.h"        /* P2 (2026-08-28): Config* 钩子 — 写入即存 + 审计 */
#include "periph_ai.h"          /* P1.5-1: AI 通道 (G_AIx 数据源) */
#include "plc_core.h"           /* P1.5-2: plc_core_force_var */
#include "gl10_input.h"
#include "limit_map.h"          /* Phase 1: 限位映射共用逻辑 */
#include "mpg.h"                /* MPG 手轮: 共享快照发布 (seqlock) */
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <ctype.h>
#include <string.h>
#include <pthread.h>            /* P0-1 fix: RPC 触发 homing 的 Non-RT worker 线程 */
#include <sys/stat.h>           /* 断点续切: LoadProgram 指纹 (file size/mtime) */
#include <math.h>               /* 断点续切: fabs (指纹偏置比较) */

// 底层轴房间号自动分配计数器
static int g_allocated_axis_count = 0;

// SMC_Close 防重入 (信号关机与 RPC CLOSE 可能并发/重复)
static _Atomic int g_smc_close_done = 0;

// P0-3: Safe Z Lift 配置 (非RT init 阶段单写者)
// 默认 enabled=0, z_axis_idx=-1 (未配置), 调 SMC_ConfigSafeLiftZ 后激活
SafeLiftConfig_t g_safe_lift_cfg = { 0, -1, 50.0, 20.0, 0 };

// P0-1: Homing 配置 (非RT init 阶段单写者)
// 默认 enabled=0, order_count=0; 默认 timeout_ms=10000 / home_switch=-1 在 SMC_ConfigHoming 设
HomingGlobalConfig_t g_homing_cfg = {0};

// 字母 → 底层索引查表（内部工具函数）
// 返回 -1 表示轴未配置
static int axis_lookup(char axis_letter) {
    char c = toupper((unsigned char)axis_letter);
    if(c < 'A' || c > 'Z') return -1;
    return g_axis_map[c - 'A'];
}

// ================== 逐轴伺服状态 (2026-11-27) ==================
// 掩码 bit i = 房间号 i 的轴, 由 RT 每 1ms 汇总发布 (ecat_core.c 逐轴 CiA402 状态机)。

int SMC_IsServoAxisReady(int axis_idx)
{
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) return g_all_axis_op_ready;
    return (int)((atomic_load_explicit(&g_servo_ready_mask, memory_order_acquire) >> axis_idx) & 1u);
}

int SMC_ServoAxesReady(uint32_t axis_mask)
{
    uint32_t rdy = atomic_load_explicit(&g_servo_ready_mask, memory_order_acquire);
    return (axis_mask & ~rdy) == 0;
}

int SMC_IsServoSettled(void)
{
    uint32_t cfg = atomic_load_explicit(&g_servo_config_mask, memory_order_acquire);
    uint32_t rdy = atomic_load_explicit(&g_servo_ready_mask, memory_order_acquire);
    uint32_t lt  = atomic_load_explicit(&g_servo_latched_mask, memory_order_acquire);
    return cfg != 0 && ((rdy | lt) == cfg)
        && atomic_load_explicit(&g_servo_bus_fault, memory_order_acquire) == 0;
}

int SMC_WaitServoSettled(int timeout_ms)
{
    for (int t = 0; !SMC_IsServoSettled(); t += 20) {
        if (t >= timeout_ms) return -1;
        osal_usleep(20000);
    }
    return 0;
}

int SMC_GetAxisStatus(SmcGetAxisStatusRes *out)
{
    if (out == NULL) return -1;
    memset(out, 0, sizeof(*out));
    out->config_mask  = atomic_load_explicit(&g_servo_config_mask, memory_order_acquire);
    out->ready_mask   = atomic_load_explicit(&g_servo_ready_mask, memory_order_acquire);
    out->latched_mask = atomic_load_explicit(&g_servo_latched_mask, memory_order_acquire);
    out->bus_fault    = (atomic_load_explicit(&g_servo_bus_fault, memory_order_acquire) != 0);
    for (int i = 0; i < AXIS_NUM; i++) {
        SmcAxisStatusEntry_t *e = &out->axis[i];
        e->state       = (uint8_t)g_axis[i].servo_state;
        e->fault_stage = g_axis[i].fault_stage;
        e->fault_slave = g_axis[i].fault_slave;
        e->status_word = g_axis[i].status_word[0];
        e->err_code    = (uint16_t)ecat_servo_err_code(i, 0);
        e->retry_count = g_axis[i].retry_count;
    }
    return 0;
}

// 启动日志: 逐轴使能结果 (故障轴在此点名, 不阻塞启动)
/* 参考点 (2026-12-03) 上电校验余量: 硬限位开关在软限位之外, 轴可能停在软限位略外。 */
#define REF_RANGE_MARGIN_LINEAR 20.0   /* mm */
#define REF_RANGE_MARGIN_ROTARY 10.0   /* deg */

// 上电参考校验 (2026-12-03): 逐轴判定绝对式轴是否建立参考。
//   未标定 / 未启用软限位 / 上电位置越界 → 不建立 (WARN / ALARM 事件); 越界意味着档案零位、
//   驱动器绝对式配置或编码器数据至少一项不对, 此时 G53 不可信, 程序被门控挡住。
//   通过 → referenced=1, 之后的软限位与程序运动均以这个 G53 为准。
// @Context: Non-RealTime Background Thread (SMC_InitAndStart 内, 须早于自动回零)
// @Thread-Safety: 等 home_offset_anchored (acquire) 后读 RT 首周期发布的 ref_powerup_pos。
void SMC_ReferenceValidateAll(void)
{
    /* 等 RT 首周期锚定 (上限 3s; 总线未起则等不到 → 绝对式轴保持未建立参考) */
    for (int w = 0; w < 300; w++) {
        int pending = 0;
        for (int i = 0; i < AXIS_NUM; i++)
            if (g_axis[i].slave_count > 0 && g_axis[i].ref_type == 1
                && atomic_load_explicit(&g_axis[i].home_offset_anchored,
                                        memory_order_acquire) == 0) pending = 1;
        if (!pending) break;
        osal_usleep(10000);
    }

    for (int i = 0; i < AXIS_NUM; i++) {
        AxisCtrl_t *ax = &g_axis[i];
        if (ax->slave_count <= 0 || ax->ref_type != 1) continue;
        char msg[SMC_EVENT_MSG_LEN];
        if(!atomic_load_explicit(&ax->home_offset_anchored,memory_order_acquire) ||
           !SMC_IsServoAxisReady(i) || atomic_load(&ax->position_blocked)) continue;
        double pos = ax->ref_powerup_pos;

        /* 事件消息定长 64B (SMC_EVENT_MSG_LEN): 只放可判读的短句, 明细走 printf */
        if (!ax->ref_calibrated) {
            snprintf(msg, sizeof(msg), "ref not calibrated: %.8s (use SetReference)",
                     ax->axis_name);
            EventLogger_Push(SEVERITY_WARN, SOURCE_DRIVE, 0x0055, i, msg);
            printf("[SMC_API] %s, power-up pos %.3f\n", msg, pos);
            continue;
        }
        if (!ax->enable_soft_limit) {
            snprintf(msg, sizeof(msg), "ref no soft limits: %.8s (not referenced)",
                     ax->axis_name);
            EventLogger_Push(SEVERITY_WARN, SOURCE_DRIVE, 0x0055, i, msg);
            printf("[SMC_API] %s, power-up pos %.3f\n", msg, pos);
            continue;
        }
        double margin = (ax->axis_type == 1) ? REF_RANGE_MARGIN_ROTARY : REF_RANGE_MARGIN_LINEAR;
        if (!(pos >= ax->soft_limit_neg - margin && pos <= ax->soft_limit_pos + margin)) {
            snprintf(msg, sizeof(msg), "ref check FAILED: %.8s pos %.3f outside SL",
                     ax->axis_name, pos);
            EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x0055, i, msg);
            printf("[SMC_API] %s [%.1f, %.1f] (+/-%.1f)\n", msg,
                   ax->soft_limit_neg, ax->soft_limit_pos, margin);
            continue;
        }

        /* RT has already checked both sides before enabling. */
        if(ax->slave_count==2){
            int tol=axis_skew_limit(ax,g_homing_cfg.axis[i].gantry_align_tol_pulse);
            int64_t tilt=ax->ref_powerup_tilt;
            printf("[SMC_API] %s master-slave logical offset %lld pulse (enable tol %d)\n",
                   ax->axis_name,(long long)tilt,tol);
            double secondary=pos-(double)tilt/ax->pulse_per_unit;
            if(tilt>tol || tilt<-(int64_t)tol || secondary<ax->soft_limit_neg-margin ||
               secondary>ax->soft_limit_pos+margin) continue;
        }
        atomic_store_explicit(&ax->referenced, 1, memory_order_release);
        snprintf(msg, sizeof(msg), "ref established: %.8s pos %.3f", ax->axis_name, pos);
        EventLogger_Push(SEVERITY_INFO, SOURCE_DRIVE, 0x0055, i, msg);
        printf("[SMC_API] %s\n", msg);
    }
}

static void smc_servo_report(void)
{
    uint32_t cfg = atomic_load_explicit(&g_servo_config_mask, memory_order_acquire);
    uint32_t rdy = atomic_load_explicit(&g_servo_ready_mask, memory_order_acquire);
    uint32_t lt  = atomic_load_explicit(&g_servo_latched_mask, memory_order_acquire);
    printf("[SMC_API] 伺服使能结果: 就绪掩码=0x%X 锁存掩码=0x%X 配置掩码=0x%X 总线故障=%d\n",
           rdy, lt, cfg,
           atomic_load_explicit(&g_servo_bus_fault, memory_order_acquire));
    for (int i = 0; i < AXIS_NUM; i++) {
        if (!(cfg & (1u << i))) continue;
        const char *st = (rdy & (1u << i)) ? "就绪"
                       : (lt  & (1u << i)) ? "故障锁存 (等 System.Reset 重新使能)"
                                           : "未到终态 (握手中)";
        printf("[SMC_API]   轴 %s: %s\n", g_axis[i].axis_name, st);
    }
}

// 运动请求因伺服未就绪被拒: 事件流给上位机一条可读原因 (value = axis_idx, -1 = 全轴)
static void smc_reject_servo(int axis_idx, const char *what)
{
    printf("[SMC_API] %s (axis=%d)\n", what, axis_idx);
    EventLogger_Push(SEVERITY_WARN, SOURCE_MANUAL, 0x0046, axis_idx, what);
}

// 参考点 (2026-12-03): 运动请求因轴未建立参考被拒 (程序启动 / push / 回零 / 抬升 / 设工件零点)。
// 未建立参考不置系统报警 — 它是逐轴状态, 经快照 v7 / GET_REFERENCE 暴露。
static void smc_reject_unreferenced(int axis_idx, const char *what)
{
    printf("[SMC_API] %s (axis=%d)\n", what, axis_idx);
    EventLogger_Push(SEVERITY_WARN, SOURCE_MANUAL, 0x004C, axis_idx, what);
}

// 运行期改配置被越程保护拒绝: 组制动预算取自 max_speed/max_dec/max_jerk/pulse_per_unit,
// 启动后不可变。事件给上位机一条可读原因 (之前只静默返回 -1)。
static int smc_reject_armed(char axis_letter, const char *what)
{
    printf("[SMC_API] %s rejected: overtravel protection is armed, restart required\n", what);
    EventLogger_Push(SEVERITY_WARN, SOURCE_CONFIG, PS_EV_REJECT,
                     toupper((unsigned char)axis_letter), what);
    return -1;
}

// sim 测试钩子: SIM_BOOT_FAULT_MS=N → N ms 后自动撤销 SIM_BOOT_FAULT 的注入
// (验证"故障在自动复位次数用尽前消失 → 自愈重新使能, 不锁存")。仅 sim 路径创建此线程。
static void *sim_boot_fault_clear_fn(void *arg)
{
    int ms = (int)(intptr_t)arg;
    osal_usleep((uint32_t)ms * 1000u);
    const char *bf = getenv("SIM_BOOT_FAULT");
    for (const char *p = bf; p && *p; p++) {
        int a = axis_lookup(*p);
        if (a >= 0) sim_drive_clear_fault(a, 0);
    }
    return NULL;
}

/* 手轮模拟: RT 状态 + 历史环 (约 4MB BSS)。RT 单写者 (ecat_core.c rt_hwsim_*),
 * 这里只是单一定义点 (与 g_safe_lift_cfg 同模式)。 */
HwSimRt_t g_hwsim;

// ================== 系统管理 ==================
int SMC_InitAndStart(const char *netif_name)
{
    if (overtravel_enabled() && !atomic_load(&g_rt_exit)) return -1;
    if (overtravel_init(g_sim_mode && netif_name && strcmp(netif_name, "sim") == 0)) return -1;
    printf("[SMC_API] 正在初始化运动控制内核...\n");

    // 允许经 RPC INIT_AND_START 在 SMC_Close 之后反向重启 (旧兼容路径): 清上一轮的退出/关闭标记
    atomic_store_explicit(&g_rt_exit, 0, memory_order_release);
    atomic_store_explicit(&g_smc_close_done, 0, memory_order_relaxed);

    // P2-A: 实时倍率字段初始化 (必须在 RT 线程启动前完成)
    // g_interpolator 是 BSS 零初始化全局, override_ratio 必须 1.0 (非零) 才能
    //   保证未调 SMC_SetOverride 时正常加工 (feed=100% 默认).
    // mode_flags 默认 0: single_block=0 / dry_run=0 / override_persist=0 (M30 重置生效).
    g_interpolator.feed_override_ratio    = 1.0;
    g_interpolator.rapid_override_ratio   = 1.0;
    g_interpolator.spindle_override_ratio = 1.0;
    g_interpolator.mode_flags             = 0;
    g_interpolator.current_motion_type_rt = 0;

    // P0-3 SafeLift: RT 字段显式清零 (memset 已零初始化, 此处注释+可读性)
    // enabled 默认 0: 必须调 SMC_ConfigSafeLiftZ 才激活
    atomic_store_explicit(&g_interpolator.safe_lift_pending_req, 0,
                          memory_order_release);
    atomic_store_explicit(&g_interpolator.safe_lift_cancel_req, 0,
                          memory_order_release);
    g_interpolator.safe_lift_state       = 0;  /* IDLE */
    g_interpolator.safe_lift_source      = 0;
    g_interpolator.safe_lift_start_z     = 0.0;
    g_interpolator.safe_lift_pulse_step  = 0.0;

    // P0-1 Homing/JOG: RT 字段显式清零 (memset 已零初始化, 此处可读性)
    atomic_store_explicit(&g_interpolator.homing_pending_req, 0, memory_order_release);
    atomic_store_explicit(&g_interpolator.homing_cancel_req, 0, memory_order_release);
    g_interpolator.homing_state          = 0;  /* IDLE */
    g_interpolator.homing_axis_idx       = -1;
    g_interpolator.homing_source         = 0;
    g_interpolator.homing_method_in_use  = 0;
    atomic_store_explicit(&g_interpolator.jog_active_req, 0, memory_order_release);
    g_interpolator.jog_axis_idx          = -1;
    g_interpolator.jog_direction         = 0;
    g_interpolator.jog_speed_mm_s        = 0.0;
    g_interpolator.jog_step_mm           = 0.0;

    // 手轮模拟 (2026-12-08): RT 状态与历史环归零 + 默认最高速度 (必须在 RT 线程启动前)
    hwsim_rt_init();

    // sim 模式: sim_drive 必须在 RT 线程启动前初始化好
    // 否则 RT 主循环进入 dorun==1 后立即调 sim_drive_get_sw 会读到 cia_state=0,
    // 而 sim_cia_advance 对未初始化状态返回原值, 状态机永久卡死。
    if (g_sim_mode) {
        sim_drive_init_all();
        /* 参考点 sim 钩子 (2026-12-03): SIM_BOOT_ENCODER="X=-300000,Y=-12000,Y2=-9000" —
         * 各电机上电时的编码器计数 (轴字母后加 2 = 双驱轴从驱), 模拟断电重启时轴在别处。
         * 配合档案 ref_type=1 + ref_offset 验证 G53 跨断电固定。 */
        {
            char enc_buf[256];
            const char *boot_enc = getenv("SIM_BOOT_ENCODER");
            if (!boot_enc) boot_enc = "";
            strncpy(enc_buf, boot_enc, sizeof(enc_buf) - 1);
            enc_buf[sizeof(enc_buf) - 1] = '\0';
            for (char *tok = strtok(enc_buf, ","); tok; tok = strtok(NULL, ",")) {
                char *eq = strchr(tok, '=');
                if (!eq || !tok[0]) continue;
                *eq = '\0';
                int a = axis_lookup(tok[0]);
                int sub = (tok[1] >= '1' && tok[1] <= '9') ? (tok[1] - '1') : 0;
                long v = strtol(eq + 1, NULL, 10);
                if (a < 0 || sim_drive_set_boot_pos(a, sub, (int32_t)v) != 0)
                    printf("[SMC_API] SIM_BOOT_ENCODER: '%s' 越界, 忽略\n", tok);
            }
        }
        /* sim 测试钩子: 环境变量 SIM_BOOT_FAULT="Z" 或 "X,Z" — 指定轴的电机开机即处于故障,
         * 验证"故障轴不阻塞上电、其余轴正常使能、故障上报、System.Reset 后恢复" */
        const char *boot_fault = getenv("SIM_BOOT_FAULT");
        for (const char *p = boot_fault; p && *p; p++) {
            int a = axis_lookup(*p);
            if (a >= 0 && sim_drive_inject_fault(a, 0) == 0)
                printf("[SMC_API] SIM_BOOT_FAULT: 轴 %c 电机开机注入故障\n", *p);
        }
        const char *boot_fault_ms = getenv("SIM_BOOT_FAULT_MS");
        if (boot_fault && boot_fault[0] && boot_fault_ms && atoi(boot_fault_ms) > 0) {
            pthread_t tid;
            if (pthread_create(&tid, NULL, sim_boot_fault_clear_fn,
                               (void *)(intptr_t)atoi(boot_fault_ms)) == 0) {
                pthread_detach(tid);
                printf("[SMC_API] SIM_BOOT_FAULT_MS: %s ms 后自动撤销注入\n", boot_fault_ms);
            }
        }
        /* 重入 (RPC INIT_AND_START 再次调用, 既有"反向重启"路径): 仿真驱动器已被复位到上电态,
         * RT 侧各轴必须跟着重新握手 — 否则仍处于运行态的轴会把"状态字不再是 Operation enabled"
         * 判成运行期故障并置报警, 随后的 auto_on_init 回零被报警中止 (2026-11-30,
         * verify_g28_intermediate T6 实测)。首次调用时 RT 线程尚未创建, 写入即初值。 */
        for (int i = 0; i < AXIS_NUM; i++) {
            g_axis[i].cia_step       = 0;
            g_axis[i].cia_step_delay = 0;
            g_axis[i].servo_state    = SERVO_IDLE;
            g_axis[i].enable_wait_ms = 0;
            g_axis[i].retry_count    = 0;
            g_axis[i].hold_fixed     = 0;
        }
    }

    if (!osal_thread_create_rt(&thread_rt, 128000, &ecat_thread_rt, NULL)) {
        printf("[SMC_API] 实时控制线程创建失败！\n"); return -1;
    }
    if (!osal_thread_create(&thread_chk, 128000, &ecat_thread_chk, NULL)) {
        printf("[SMC_API] 故障检查线程创建失败！\n"); return -1;
    }
    if(!osal_thread_create(&thread_parser, 128000, &parser_thread_func, NULL)){
        printf("[SMC_API] G-code解析线程创建失败！\n"); return -1;
    }

    BSpline_Init();
    if(BSpline_StartThread() < 0){
        printf("[SMC_API] B-Spline平滑线程启动失败！\n"); return -1;
    }

    // 刀补引擎初始化: 设置输出回调为 api_push_trajectory_cutter (C3, 2026-07-27)
    // C3 加固: 刀补输出统一走 api_push_trajectory_cutter, 透传 G93 强一致性上下文
    //   is_fillet=1 (禁抹圆) + is_rtcp_active=0 (刀补是 2D) + parser_thread 读 g_state 冻结 WCS
    CutterComp_Init();
    CutterComp_SetOutput(api_push_trajectory_cutter);

    TraceLogger_Init();
    if (!g_sim_mode) {
        if(TraceLogger_StartThread() < 0){
            printf("[SMC_API] 轨迹探针线程启动失败！\n"); return -1;
        }
    }

    // 仿真模式: 启动高频双缓冲轨迹采集器
    if (g_sim_mode) {
        char ts_buf[300];
        time_t now = time(NULL);
        struct tm *tm_info = localtime(&now);
        strftime(ts_buf, sizeof(ts_buf),
                 "cnc_trace_log_%Y%m%d_%H%M%S.csv", tm_info);
        if (sim_engine_init(ts_buf, 0) != 0) {
            printf("[SMC_API] 仿真轨迹采集器初始化失败！\n"); return -1;
        }
        if (sim_engine_start() != 0) {
            printf("[SMC_API] 仿真轨迹落盘线程启动失败！\n"); return -1;
        }
    }

    if (g_sim_mode) {
        // ---- 仿真模式: 跳过 EtherCAT 硬件初始化 ----
        printf("[SMC_API] 仿真模式: 跳过 ecat_bringup\n");
        // sim_drive 已在函数入口初始化好, 此处只设 mappingdone/dorun 让 RT 进入主循环
        // 不设 g_all_axis_op_ready=1: 让下面的等待循环真正等 RT 状态机跑到 case 3
        // (sim_drive 状态机已稳定, 150 周期约 1-10ms 即可达 case 3, 远小于 100ms 等待粒度)
        // 旧实现设 1 会让等待循环首次读到 1 立即退出, 但 RT 此时还在 case 0/1/2,
        // 期间 client 查询 spindle/coolant 会拿到 -1
        mappingdone = 1;
        dorun = 1;
    } else {
        ecat_bringup((char*)netif_name);
    }

    /* 逐轴使能 (2026-11-27): 等每轴走到终态 (就绪 / 故障锁存), 上限 5s。
     * 故障轴不再阻塞启动 — 进程照常进入服务, 故障轴经快照 v5 / OPC UA / 报警流上报,
     * 待 System.Reset 重新使能。只有"没有任何已配置的伺服轴"才返回 -1。 */
    printf("[SMC_API] 等待各轴伺服使能 (逐轴, 故障轴不阻塞)...\n");
    (void)SMC_WaitServoSettled(5000);
    smc_servo_report();
    if (atomic_load_explicit(&g_servo_config_mask, memory_order_acquire) == 0) {
        printf("[SMC_API] 没有任何已配置的伺服轴, 内核启动失败！\n"); return -1;
    }

    // 给系统时钟收敛留时间
    osal_usleep(1000000);
    printf("[SMC_API] 内核启动完毕，伺服就绪！\n");

    // C1 (2026-07-24): 启动事件持久化 (在 auto-on-init 之前, 让 homing events 也能落盘)
    // 默认目录 EVENT_PERSIST_DIR (相对工作路径). 失败时降级内存 only, 不影响系统.
    {
        uint64_t boot_id = 0;
        int rc = EventLogger_StartPersistThread(NULL, &boot_id);
        if (rc < 0) {
            printf("[SMC_API] 事件持久化启动失败 (rc=%d), 降级内存 only\n", rc);
        }
    }

    // B4 (2026-07-23): 开机自动回零钩子
    // 仅当 SMC_ConfigHomingAllEx(order, auto_on_init=1) 已配置时触发
    // 调 axis_homing_multi 阻塞当前 init 线程, 完成或 FAULT 后返回
    // 失败时进 alarm (axis_homing_multi 内部已设), SMC_InitAndStart 仍返回 0
    //   (上电成功 ≠ 回零成功, 操作员据 alarm 状态判断是否介入)
    /* 参考点 (2026-12-03): 上电校验须早于自动回零 — 回零门控要求待回零轴已建立参考 */
    SMC_ReferenceValidateAll();

    if (g_homing_cfg.enabled && g_homing_cfg.auto_on_init == 1) {
        printf("[SMC_API] auto_on_init=1, 触发自动回零 (%d 轴顺序)\n",
               g_homing_cfg.order_count);
        int rc = axis_homing_multi(g_homing_cfg.order, g_homing_cfg.order_count,
                                    SOURCE_MANUAL);
        if (rc < 0) {
            printf("[SMC_API] auto_on_init 回零失败 (进入 alarm, 操作员需手动介入)\n");
        } else {
            printf("[SMC_API] auto_on_init 回零完成, 系统就绪\n");
        }
    }

    return 0;
}

void SMC_Close(void)
{
    /* 防重入: 信号关机与 RPC CLOSE 可能并发/重复触发 */
    int expected = 0;
    if (!atomic_compare_exchange_strong(&g_smc_close_done, &expected, 1)) {
        printf("[SMC_API] SMC_Close 已执行过, 忽略重复调用\n");
        return;
    }

    printf("\n[SMC_API] 收到关闭请求，触发优雅下电时序...\n");

    // === 关键修复: 必须先让 RT 线程完全停止, 再释放 SimEngine / TraceLogger 资源 ===
    // 原顺序: 先 BSpline_StopThread + sim_engine_finish()(free bufs) + TraceLogger_StopThread,
    //         再 dorun=2 等 RT 停。但 RT 线程在 dorun=2 期间仍每周期调用
    //         sim_engine_push() 写 bufs[idx][count]; 此时 bufs 已被 free ->
    //         use-after-free -> SIGSEGV (崩溃点: ecat_thread_rt -> sim_engine.h:214)。
    // 故调整为: 先请求 RT 优雅下电并等待其真正退出(dorun==0), 再 tear down 采集器。

    // 请求 RT 线程进入优雅下电状态机（抱闸闭合 + CiA402 降级）
    gl10_invalidate();
    dorun = 2;

    // 阻塞等待 RT 线程完成下电状态机（最多 3 秒）
    int wait_cycles = 30;
    while (dorun != 0 && wait_cycles > 0) {
        osal_usleep(100000);
        wait_cycles--;
    }
    if (dorun != 0) {
        printf("[SMC_API] 优雅下电超时（3s），强制降级！\n");
        dorun = 0;
        osal_usleep(200000);
    } else {
        printf("[SMC_API] RT 线程优雅下电完成。\n");
    }

    // 现在 RT 已停止, 不会再 push SimEngine / TraceLogger -> 安全 tear down
    // 先停止 B-Spline 平滑线程 (排空队列后退出)
    BSpline_StopThread();

    // 仿真模式: 停止双缓冲轨迹采集器 (排空残余数据后关闭文件 + free)
    if (g_sim_mode) {
        sim_engine_finish();
    }

    // 停止轨迹探针落盘线程 (排空残余数据后退出)
    TraceLogger_StopThread();

    // C1 (2026-07-24): 停止事件持久化线程 (flush 最后一批 events 后关闭文件)
    EventLogger_StopPersistThread();

    // 降级 EtherCAT 状态机：OP → SAFE_OP → INIT (仅真实硬件模式)
    if (!g_sim_mode) {
        ctx.slavelist[0].state = EC_STATE_SAFE_OP;
        ecx_writestate(&ctx, 0);
        if (ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE) != EC_STATE_SAFE_OP) {
            printf("[ECAT警告] 切换SAFE_OP失败，但继续执行降级流程\n");
        }
        ctx.slavelist[0].state = EC_STATE_INIT;
        ecx_writestate(&ctx, 0);
        if (ecx_statecheck(&ctx, 0, EC_STATE_INIT, EC_TIMEOUTSTATE) != EC_STATE_INIT) {
            printf("[ECAT警告] 切换INIT失败，但继续关闭主站\n");
        }
        ecx_close(&ctx);
    }
    /* 网卡已关: RT 线程退出主循环。此前线程会继续以 1ms 周期对已关闭的 ctx 发过程数据帧 */
    atomic_store_explicit(&g_rt_exit, 1, memory_order_release);
    printf("[SMC_API] 系统已安全关闭！\n");
}

// ================== 轴配置 ==================

// 全机静止 (2026-12-03 为改软限位而设, 现为所有改运动参数的 SMC_Config* 共用) —
// 程序未运行、轨迹已完、无点动/手轮/回零/抬升。后四者活动期间 is_moving=0,
// 只查队列与插补器会把它们当成静止放行。
// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
static int smc_motion_standstill(void)
{
    return !g_parser_ctrl.is_running && is_trajectory_finished()
        && (g_interpolator.homing_state == 0 || g_interpolator.homing_state == 3)
        && g_interpolator.safe_lift_state == 0
        && atomic_load_explicit(&g_interpolator.jog_active_req, memory_order_acquire) == 0
        && !g_interpolator.mpg_active;
}

/* 2026-12-08: 静止判定的"第一条阻塞原因"。原先各配置接口只打印"机器运动中",
 * 操作员无法区分是程序在跑、队列未清(暂停残留)、回零、Z 抬升、点动还是手轮。
 * 返回 NULL = 允许修改。
 * @Context: Non-RealTime Background Thread (API 线程)
 * @Safe: 只读标志位, 无锁。 */
static const char *smc_standstill_blocker(int *piIndex)
{
    /* 提示语同时进 EventLogger (SMC_EVENT_MSG_LEN=64 字节), 所以保持简短。
     * piIndex 输出 0..5, 供拒绝码 (-11 - index) 细分, 让上位机直接显示原因。 */
    if (g_parser_ctrl.is_running) { *piIndex = 0; return "程序运行中"; }
    if (!is_trajectory_finished()) { *piIndex = 1; return "轨迹未完成(队列/暂停)"; }
    if (!(g_interpolator.homing_state == 0 || g_interpolator.homing_state == 3))
        { *piIndex = 2; return "回零进行中"; }
    if (g_interpolator.safe_lift_state != 0) { *piIndex = 3; return "Z抬升进行中"; }
    if (atomic_load_explicit(&g_interpolator.jog_active_req, memory_order_acquire) != 0)
        { *piIndex = 4; return "点动进行中"; }
    if (g_interpolator.mpg_active) { *piIndex = 5; return "手轮控制中"; }
    *piIndex = -1;
    return NULL;
}

// @Context: Non-RealTime Background Thread（仅初始化阶段或停机重配置时调用）
// @Thread-Safety: Requires atomic operations or lock-free design.
//                 写入 g_axis[] 和 g_axis_map[]；机器运动中（程序/点动/手轮/回零/抬升）
//                 禁止调用，否则会撕裂 RT 线程读取的 slave_ids[]，引发 PDO 映射错乱。
//
// 语义说明：
//   - 字母尚未映射 → 分配新房间号（g_allocated_axis_count++）
//   - 字母已映射   → 走重新配置路径，覆盖现有槽位的拓扑参数，不消耗新房间号
//                    （生产场景：rpc_server 启动时硬编码 5 轴 fallback，CAM 启动后
//                     通过 RPC 覆盖同一批轴的 master/slave 配置）
int SMC_ConfigAxisTopology(const char* axis_name, int is_dual_drive, int master_id, int slave_id){
    if (overtravel_enabled()) return smc_reject_armed(axis_name ? axis_name[0] : '?', "ConfigAxisTopology");
    if(axis_name == NULL || axis_name[0] == '\0') {
        printf("[SMC_API] 轴名不能为空！\n");
        return -1;
    }

    // 首字母合法性校验前置（避免非法字母时被"房间号已满"误报掩盖真实错误）
    char letter = toupper((unsigned char)axis_name[0]);
    if(letter < 'A' || letter > 'Z') {
        printf("[SMC_API] 轴名首字母 '%c' 不在 A-Z 范围内！\n", axis_name[0]);
        return -1;
    }

    // ===== 重新配置分支：字母已映射，覆盖现有槽位的拓扑参数 =====
    int existing_idx = g_axis_map[letter - 'A'];
    if(existing_idx >= 0) {
        // 安全闸门：机器运动中禁止修改拓扑（与 SMC_ConfigAxisDynamics 一致）
        if (!smc_motion_standstill()) {
            printf("[SMC_API ERROR] 机器运动中 (程序/点动/手轮/回零/抬升), "
                   "禁止重新配置 '%s' 拓扑！\n", axis_name);
            return -1;
        }
        if(is_dual_drive){
            g_axis[existing_idx].slave_ids[0] = master_id;
            g_axis[existing_idx].slave_ids[1] = slave_id;
            g_axis[existing_idx].slave_count  = 2;
            printf("[SMC_API] 重新配置 '%s' → 房间[%d], 字母 '%c', 双驱 主ID:%d 从ID:%d\n",
                   axis_name, existing_idx, letter, master_id, slave_id);
        } else {
            g_axis[existing_idx].slave_ids[0] = master_id;
            g_axis[existing_idx].slave_count  = 1;
            printf("[SMC_API] 重新配置 '%s' → 房间[%d], 字母 '%c', 单驱 ID:%d\n",
                   axis_name, existing_idx, letter, master_id);
        }
        // 同步刷新轴名（用户可能把 "X轴" 重命名为 "X1"）
        strncpy(g_axis[existing_idx].axis_name, axis_name,
                sizeof(g_axis[existing_idx].axis_name) - 1);
        g_axis[existing_idx].axis_name[sizeof(g_axis[existing_idx].axis_name) - 1] = '\0';
        param_store_notify_topo(axis_name, is_dual_drive ? 1 : 0, master_id, slave_id);
        return 0;
    }

    // ===== 新分配分支：检查房间号是否用尽 =====
    if(g_allocated_axis_count >= AXIS_NUM) {
        printf("[SMC_API] 轴房间号已满(%d/%d)，无法继续分配 '%s'！\n",
               g_allocated_axis_count, AXIS_NUM, axis_name);
        return -1;
    }

    // 自动分配房间号
    int axis_idx = g_allocated_axis_count;

    // 写入轴名
    strncpy(g_axis[axis_idx].axis_name, axis_name, sizeof(g_axis[axis_idx].axis_name) - 1);
    g_axis[axis_idx].axis_name[sizeof(g_axis[axis_idx].axis_name) - 1] = '\0';

    // 注册字母 → 底层索引映射
    g_axis_map[letter - 'A'] = axis_idx;

    // 拓扑赋值
    if(is_dual_drive){
        g_axis[axis_idx].slave_ids[0] = master_id;
        g_axis[axis_idx].slave_ids[1] = slave_id;
        g_axis[axis_idx].slave_count  = 2;
        printf("[SMC_API] 配置 '%s' → 房间[%d], 字母 '%c', 双驱 主ID:%d 从ID:%d\n",
               axis_name, axis_idx, letter, master_id, slave_id);
    } else {
        g_axis[axis_idx].slave_ids[0] = master_id;
        g_axis[axis_idx].slave_count  = 1;
        printf("[SMC_API] 配置 '%s' → 房间[%d], 字母 '%c', 单驱 ID:%d\n",
               axis_name, axis_idx, letter, master_id);
    }

    g_allocated_axis_count++;
    param_store_notify_topo(axis_name, is_dual_drive ? 1 : 0, master_id, slave_id);
    return 0;
}

// 参考点 (2026-12-03): 参考点类型与档案零位。
//   绝对式轴: 已标定 → RT 首周期用档案零位作 home_offset, G53 跨断电固定;
//             未标定 → RT 首周期退回上电锚定, 且上电后不建立参考 (待 SMC_SetReference)。
// @Context: Non-RealTime Background Thread (初始化阶段, SMC_InitAndStart 之前调)
// @Safe: 只写 g_axis 的初始化期字段; 此刻 RT 线程尚未启动, 无并发。
int SMC_ConfigAxisReference(char axis_letter, int type, int off0, int off1){
    int idx = axis_lookup(axis_letter);
    if (idx < 0) {
        printf("[SMC_API] ConfigAxisReference 轴 '%c' 未配置\n",
               toupper((unsigned char)axis_letter));
        return -1;
    }
    if (type != 0 && type != 1) {
        printf("[SMC_API] ConfigAxisReference %s: ref_type=%d 非法 (0 或 1)\n",
               g_axis[idx].axis_name, type);
        return -1;
    }
    int n = g_axis[idx].slave_count;
    if(type==1 && n==2 && ((off0==PS_TODO_I)!=(off1==PS_TODO_I))){
        fprintf(stderr,"[reference] %c incomplete pair calibration\n",axis_letter);
        return -1;
    }
    int ok = (type == 1 && n >= 1 && off0 != PS_TODO_I && (n < 2 || off1 != PS_TODO_I));
    g_axis[idx].ref_type       = type;
    g_axis[idx].ref_calibrated = ok ? 1 : 0;
    if (ok) {
        g_axis[idx].ref_offset[0] = off0;
        g_axis[idx].ref_offset[1] = (n >= 2) ? off1 : off0;
    }
    printf("[SMC_API] %s: reference type=%d (%s)\n", g_axis[idx].axis_name, type,
           ok ? "calibrated, profile offsets" : (type == 1 ? "not calibrated" : "power-up anchor"));
    return 0;
}

int SMC_ConfigSoftLimit(char axis_letter, int enable, double neg_limit_mm, double pos_limit_mm){
    int idx = axis_lookup(axis_letter);
    if(idx < 0) {
        printf("[SMC_API] 轴 '%c' 未配置，无法设置软限位！\n", toupper((unsigned char)axis_letter));
        return -1;
    }
    /* 2026-12-03: 入参校验 + 运动中拒绝 (运动途中改限位会让在途段失去保护, 也让 RT 后备
     * 检查误报)。不要求当前位置落在新限位内 — 静止时收紧限位是允许的。 */
    if (enable && (!(neg_limit_mm < pos_limit_mm)
                   || !isfinite(neg_limit_mm) || !isfinite(pos_limit_mm))) {
        printf("[SMC_API] ConfigSoftLimit %c: neg=%f 必须 < pos=%f 且为有限值\n",
               toupper((unsigned char)axis_letter), neg_limit_mm, pos_limit_mm);
        EventLogger_Push(SEVERITY_WARN, SOURCE_CONFIG, PS_EV_REJECT,
                         toupper((unsigned char)axis_letter),
                         "soft limit rejected: neg must be < pos and finite");
        return -1;
    }
    {
        int iBlocker = -1;
        const char *Blocker = smc_standstill_blocker(&iBlocker);
        if (Blocker) {
            printf("[SMC_API] ConfigSoftLimit %c: 拒绝修改 — %s\n",
                   toupper((unsigned char)axis_letter), Blocker);
            char msg[SMC_EVENT_MSG_LEN];
            snprintf(msg, sizeof(msg), "soft limit rejected: %s", Blocker);
            EventLogger_Push(SEVERITY_WARN, SOURCE_CONFIG, PS_EV_REJECT,
                             toupper((unsigned char)axis_letter), msg);
            /* -11..-16: 细分"未静止"拒绝码 (0=程序运行中 1=轨迹未完成 2=回零
             * 3=Z抬升 4=点动 5=手轮), 经 cfg_rc 透传到 OPC UA 生效码, 上位机据此
             * 直接显示原因, 不必回看控制器终端。 */
            return -11 - iBlocker;
        }
    }
    AxisCtrl_t *a=&g_axis[idx];
    if(enable && a->ref_type==1 && atomic_load(&a->home_offset_anchored)){
        double lo=neg_limit_mm*a->pulse_per_unit, hi=pos_limit_mm*a->pulse_per_unit;
        int64_t trim=atomic_load(&a->standby_trim);
        if(hi-lo<=(trim<0?-trim:trim)) return -1;
        for(int s=0;s<a->slave_count;s++){
            int64_t offset=(int64_t)a->home_offset[s]+a->homing_shift[s]+(s?trim:0);
            if(!axis_interval_fits(lo,hi,offset)) return -1;
        }
    }
    if(!enable && a->ref_type==1) atomic_store(&a->referenced,0);
    g_axis[idx].enable_soft_limit = enable;
    g_axis[idx].soft_limit_neg    = neg_limit_mm;
    g_axis[idx].soft_limit_pos    = pos_limit_mm;
    param_store_notify_softlimit(axis_letter, enable, neg_limit_mm, pos_limit_mm);
    return 0;
}

// P0: 旋转轴 G90 最短路径解缠绕开关 (仅 parser 层消费)。
// @Context: Non-RealTime Background Thread (初始化阶段调用)
// @Thread-Safety: 停机期配置, 运行期 parser 只读
int SMC_ConfigRotWrapEnable(char axis_letter, int enable){
    int idx = axis_lookup(axis_letter);
    if(idx < 0) {
        printf("[SMC_API] 轴 '%c' 未配置，无法设置旋转轴 wrap！\n", toupper((unsigned char)axis_letter));
        return -1;
    }
    if(g_axis[idx].axis_type != 1) {
        printf("[SMC_API] %s 非旋转轴，wrap 无意义，拒绝！\n", g_axis[idx].axis_name);
        return -1;
    }
    g_axis[idx].rot_wrap_enable = enable ? 1 : 0;
    return 0;
}

// P0: RTCP 奇异点检测阈值 (R_max = 物理步长/逻辑步长 峰值)。
// rmax <= 0 显式禁用检测 (g_rtcp_singularity_rmax = 0)。
// @Context: Non-RealTime Background Thread (初始化阶段调用)
// @Thread-Safety: 停机期配置, 运行期 parser 只读
int SMC_ConfigSingularityRmax(double rmax){
    if(rmax <= 0.0) {
        g_rtcp_singularity_rmax = 0.0;
        printf("[SMC_API] RTCP 奇异点检测已禁用 (rmax=%.2f)\n", rmax);
        return 0;
    }
    g_rtcp_singularity_rmax = rmax;
    printf("[SMC_API] RTCP 奇异点阈值 = %.2f\n", rmax);
    return 0;
}

// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
// @Thread-Safety: Requires atomic operations or lock-free design.
//   写 g_axis[] 的龙门同步报警阈值 (RT 每周期读并累加 _current_sync_timer)。
//   机器运动中拒绝 (2026-12-07; 此前无闸门): 运动中放宽阈值并清计时器会掩盖
//   正在累积的龙门偏差报警。返回: 0=ok, -1=轴未配置/机器运动中
int SMC_ConfigGantrySyncAlarm(char axis_letter, int enable, int32_t tolerance_pulse, int32_t max_error_pulse, int time_ms){
    int idx = axis_lookup(axis_letter);
    if(idx < 0) {
        printf("[SMC_API] 轴 '%c' 未配置，无法设置龙门同步报警！\n", toupper((unsigned char)axis_letter));
        return -1;
    }
    if (!smc_motion_standstill()) {
        printf("[SMC_API] ConfigGantrySyncAlarm 机器运动中 (程序/点动/手轮/回零/抬升), 禁止修改\n");
        return -1;
    }
    g_axis[idx].enable_sync_alarm    = enable;
    g_axis[idx].sync_tolerance_pulse = tolerance_pulse;
    g_axis[idx].sync_max_err_pulse   = max_error_pulse;
    g_axis[idx].sync_err_time_ms     = time_ms;
    g_axis[idx]._current_sync_timer  = 0;
    /* 档案只存 tol/max/time 三值 (apply 侧 tol>0 即 enable; enable=0 时
     * 影子清零保持一致语义) */
    param_store_notify_gantry_sync(axis_letter,
                                   enable ? tolerance_pulse : 0,
                                   max_error_pulse, time_ms);
    return 0;
}

// P2 (2026-08-28): 加静止守卫 — ppu 变更会撕裂 RT 位置映射
//   (PDO 脉冲 = 机械坐标 × ppu + home_offset, 红线 #5), 运行中/队列未空一律拒绝。
// 2026-12-07: 守卫收紧为全机静止, 并只允许在 G53 零点改 — 位置非零时改 ppu 等于给伺服
//   一个 pos × Δppu 的指令阶跃, 而 home_offset 运行中不可重锚。上电路径在位置 0 调用,
//   不受影响; OPC UA SetPulsePerUnit 走档案 (重启级), 不经此处。
// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
// @Thread-Safety: Requires atomic operations or lock-free design.
//   写 g_axis[].pulse_per_unit (RT 每周期读); 全机静止闸门保证无并发运动。
// 返回: 0=已写入; -1=被拒 (越程武装 / 轴未配置 / 非有限正数 / 运动中 / 位置非零), 不写 g_axis
int SMC_ConfigPulsePerUnit(char axis_letter, double pulse_per_unit)
{
    if (overtravel_enabled()) {
        smc_reject_armed(axis_letter, "ConfigPulsePerUnit");
        return -1;
    }
    int idx = axis_lookup(axis_letter);
    if(idx < 0) {
        printf("[SMC_API] 轴 '%c' 未配置，无法设置脉冲当量！\n", toupper((unsigned char)axis_letter));
        return -1;
    }
    if (!isfinite(pulse_per_unit) || !(pulse_per_unit > 0.0)) {
        printf("[SMC_API ERROR] %s 脉冲当量 %.6g 非法 (须为有限正数)!\n",
               g_axis[idx].axis_name, pulse_per_unit);
        EventLogger_Push(SEVERITY_WARN, SOURCE_CONFIG, PS_EV_REJECT, idx,
                         "ppu rejected: must be finite and positive");
        return -1;
    }
    if (!smc_motion_standstill()) {
        printf("[SMC_API ERROR] 机器运动中 (程序/点动/手轮/回零/抬升), "
               "禁止修改 %s 脉冲当量 (位置映射连续性)!\n", g_axis[idx].axis_name);
        EventLogger_Push(SEVERITY_WARN, SOURCE_CONFIG, PS_EV_REJECT, idx,
                         "ppu change rejected (motion active)");
        return -1;
    }
    if (fabs(g_axis[idx].current_cmd_pos) > 1e-6) {
        printf("[SMC_API ERROR] %s 不在 G53 零点 (pos=%.6g), 禁止修改脉冲当量 (指令脉冲会阶跃)!\n",
               g_axis[idx].axis_name, g_axis[idx].current_cmd_pos);
        EventLogger_Push(SEVERITY_WARN, SOURCE_CONFIG, PS_EV_REJECT, idx,
                         "ppu change rejected (axis not at G53 zero)");
        return -1;
    }
    g_axis[idx].pulse_per_unit = pulse_per_unit;
    param_store_notify_ppu(axis_letter, pulse_per_unit);
    return 0;
}

// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
// @Thread-Safety: Requires atomic operations or lock-free design.
// 写入 g_axis[] 全局数组，仅允许在初始化阶段（机器静止时）调用。
// 返回: 0=ok; -1=越程武装 / 轴未配置 / 机器运动中 / 参数非法 (type 须 0 或 1; 速度与
//       加速度须为有限正数; 旋转轴 equivalent_radius 须为有限正数;
//       新最大速度不得低于该轴已配置的回零固定速度)
int SMC_ConfigAxisDynamics(char axis_letter, int type, double max_v, double max_a, double max_d, double equivalent_radius){
    if (overtravel_enabled()) return smc_reject_armed(axis_letter, "ConfigAxisDynamics");
    int idx = axis_lookup(axis_letter);
    if(idx < 0) {
        printf("[SMC_API ERROR] 轴 '%c' 未配置！\n", toupper((unsigned char)axis_letter));
        return -1;
    }
    if (!smc_motion_standstill()) {
        printf("[SMC_API ERROR] 机器运动中 (程序/点动/手轮/回零/抬升)，禁止修改轴动力学参数！\n");
        return -1;
    }
    if(type != 0 && type != 1) {
        printf("[SMC_API ERROR] %s 轴类型 type=%d 非法 (0=线性 1=旋转)！\n",
               g_axis[idx].axis_name, type);
        return -1;
    }
    if(!isfinite(max_v) || !isfinite(max_a) || !isfinite(max_d) || !isfinite(equivalent_radius)
       || !(max_v > 0.0) || !(max_a > 0.0) || !(max_d > 0.0)) {
        printf("[SMC_API ERROR] %s 动力学参数必须为有限正数！Vmax=%.6g, Amax=%.6g, Dmax=%.6g\n",
               g_axis[idx].axis_name, max_v, max_a, max_d);
        return -1;
    }
    if(type == 1 && !(equivalent_radius > 0.0)) {
        printf("[SMC_API ERROR] %s 为旋转轴，equivalent_radius 必须为有限正数！\n",
               g_axis[idx].axis_name);
        return -1;
    }
    /* m35 回零固定速度不受 max_speed 钳制: 调低最大速度时复查, 否则"先配回零速度、
     * 后调低最大速度"会留下一个超限的回零速度。要降速请先调低回零速度。 */
    if (g_homing_cfg.axis[idx].enabled && g_homing_cfg.axis[idx].search_speed_mm_s > 0.0
        && g_homing_cfg.axis[idx].search_speed_mm_s > max_v) {
        printf("[SMC_API ERROR] %s 回零固定速度 %.2f 超过新最大速度 %.2f, 先调低回零速度\n",
               g_axis[idx].axis_name, g_homing_cfg.axis[idx].search_speed_mm_s, max_v);
        return -1;
    }
    int old_type = g_axis[idx].axis_type;
    g_axis[idx].axis_type          = type;
    g_axis[idx].equivalent_radius  = equivalent_radius;
    /* P0: 旋转轴 wrap 默认随 axis_type 开启 — 只在轴类型变化时重置 (→旋转 开, →线性 恒 0)。
     * 类型不变时保留显式设置 (INI rot_wrap_enable=0 / SMC_ConfigRotWrapEnable): 无条件重置
     * 会让运行期改一次动力学就悄悄打开 wrap, 而运行期没有接口能关回去。 */
    if (old_type != type)
        g_axis[idx].rot_wrap_enable    = (type == 1) ? 1 : 0;
    __sync_synchronize();
    g_axis[idx].max_speed = max_v;
    g_axis[idx].max_acc   = max_a;
    g_axis[idx].max_dec   = max_d;
    __sync_synchronize();
    printf("[SMC_API] %s 动力学: type=%d, Vmax=%.1f, Amax=%.1f, Dmax=%.1f, eq_radius=%.2f\n",
           g_axis[idx].axis_name, type, max_v, max_a, max_d, equivalent_radius);
    param_store_notify_dyn(axis_letter, type, max_v, max_a, max_d, equivalent_radius);
    return 0;
}

// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
// @Thread-Safety: Requires atomic operations or lock-free design.
// 返回: 0=ok; -1=机器运动中 / 参数非法 (须为有限正数)
int SMC_ConfigPlannerParams(double tolerance, double max_centripetal_acc){
    if (!smc_motion_standstill()) {
        printf("[SMC_API ERROR] 机器运动中 (程序/点动/手轮/回零/抬升)，禁止修改规划器参数！\n");
        return -1;
    }
    if(!isfinite(tolerance) || !isfinite(max_centripetal_acc)
       || !(tolerance > 0.0) || !(max_centripetal_acc > 0.0)) {
        printf("[SMC_API ERROR] 规划器参数必须为有限正数！tolerance=%.6g, centripetal_acc=%.6g\n",
               tolerance, max_centripetal_acc);
        return -1;
    }
    __sync_synchronize();
    g_planner_config.corner_tolerance    = tolerance;
    g_planner_config.max_centripetal_acc = max_centripetal_acc;
    __sync_synchronize();
    printf("[SMC_API] 规划器参数: tolerance=%.4f, centripetal_acc=%.1f\n",
           tolerance, max_centripetal_acc);
    param_store_notify_planner(tolerance, max_centripetal_acc);
    return 0;
}

// 运动学偏置被 parser 线程逐段读 (RTCP 逆解), 加工途中改动会让后续段的映射突变,
// 故与其他 SMC_Config* 一样受全机静止闸门约束 (2026-12-07; 此前无闸门)。
// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
// @Thread-Safety: Requires atomic operations or lock-free design.
//   写 g_kin_config; 静止闸门保证 parser 不在解析运动段。
// 返回: 0=ok; -1=机器运动中 / 偏置非有限值
int SMC_ConfigKinematicsOffset(double tool_len, double pivot_x, double pivot_y, double pivot_z) {
    if (!smc_motion_standstill()) {
        printf("[SMC_API ERROR] 机器运动中 (程序/点动/手轮/回零/抬升), 禁止修改运动学偏置\n");
        return -1;
    }
    if (!isfinite(tool_len) || !isfinite(pivot_x) || !isfinite(pivot_y) || !isfinite(pivot_z)) {
        printf("[SMC_API ERROR] 运动学偏置须为有限值 (tool_len=%.6g, pivot=%.6g/%.6g/%.6g)\n",
               tool_len, pivot_x, pivot_y, pivot_z);
        return -1;
    }
    g_kin_config.tool_offset[0] = 0.0;
    g_kin_config.tool_offset[1] = 0.0;
    g_kin_config.tool_offset[2] = tool_len; // 沿 -Z 方向
    g_kin_config.pivot_offset[0] = pivot_x;
    g_kin_config.pivot_offset[1] = pivot_y;
    g_kin_config.pivot_offset[2] = pivot_z;
    printf("[SMC_API] 运动学偏置: tool_len=%.2f mm, pivot=(%.2f, %.2f, %.2f) mm\n",
           tool_len, pivot_x, pivot_y, pivot_z);
    param_store_notify_kinematics(tool_len, pivot_x, pivot_y, pivot_z);
    return 0;
}

// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
// @Thread-Safety: Requires atomic operations or lock-free design.
// 返回: 0=ok; -1=机器运动中 / 偏置非有限值
int SMC_ConfigKinematics(int type,
                          int r1_idx, int r1_axis,
                          int r2_idx, int r2_axis,
                          double tool_off[3], double pivot_off[3]) {
    if (!smc_motion_standstill()) {
        printf("[SMC_API ERROR] 机器运动中 (程序/点动/手轮/回零/抬升), 禁止修改运动学构型\n");
        return -1;
    }
    if (!isfinite(tool_off[0]) || !isfinite(tool_off[1]) || !isfinite(tool_off[2])
        || !isfinite(pivot_off[0]) || !isfinite(pivot_off[1]) || !isfinite(pivot_off[2])) {
        printf("[SMC_API ERROR] 运动学偏置须为有限值\n");
        return -1;
    }
    g_kin_config.type      = type;
    g_kin_config.rot_1_idx = r1_idx;
    g_kin_config.rot_1_axis = r1_axis;
    g_kin_config.rot_2_idx = r2_idx;
    g_kin_config.rot_2_axis = r2_axis;
    memcpy(g_kin_config.tool_offset, tool_off, sizeof(double) * 3);
    memcpy(g_kin_config.pivot_offset, pivot_off, sizeof(double) * 3);
    printf("[SMC_API] 运动学构型: type=%d, R1=[idx=%d,axis=%d], R2=[idx=%d,axis=%d]\n",
           type, r1_idx, r1_axis, r2_idx, r2_axis);
    /* 与 ConfigKinematicsOffset 连续调用时, 影子已同值 → no-op, 无重复审计 */
    param_store_notify_kinematics(tool_off[2], pivot_off[0], pivot_off[1], pivot_off[2]);
    return 0;
}

// P1 (2026-09-04): 配置双摆头链序 — G43.5 姿态解算与 Kinematics_Inverse 装配共用。
// 注意须在 SMC_ConfigKinematics 之后调 (后者不写 chain_order, 但顺序即规范)。
// @Context: Non-RealTime Background Thread (初始化阶段)
// @Thread-Safety: 停机期配置, parser 运行期只读。boot 级参数, 不入 param_store notify。
void SMC_ConfigKinematicsChain(int chain_order)
{
    if (chain_order != 0 && chain_order != 1) {
        printf("[SMC_API] ConfigKinematicsChain chain_order=%d 非法 (0 或 1), 忽略\n",
               chain_order);
        return;
    }
    g_kin_config.chain_order = chain_order;
    printf("[SMC_API] 双摆头链序: %s\n",
           chain_order ? "R2 外层 (C外B内腕)" : "R1 外层 (B外C内, 已交付默认)");
}

// ================== 坐标与状态 ==================
double SMC_GetLogicalPos(char axis_letter) {
    if(axis_letter == SMC_AXIS_ALL) return 0.0;
    int idx = axis_lookup(axis_letter);
    if(idx < 0) return 0.0;
    return g_coord_mgr.current_logical_pos[idx];
}

int SMC_IsParserRunning() { return g_parser_ctrl.is_running; }
int SMC_IsMotionDone() { return !overtravel_moving() && is_trajectory_finished(); }
int SMC_GetQueueCount() {
    // 非实时调用方 (UI / 上层管理线程): acquire 读两侧游标,
    // 与生产者 release 写 write_head、RT 消费者 release 写 read_tail 配对,
    // 返回一致性的队列长度快照。
    int h = atomic_load_explicit(&g_cmd_queue.write_head, memory_order_acquire);
    int t = atomic_load_explicit(&g_cmd_queue.read_tail,  memory_order_acquire);
    return (h - t + QUEUE_SIZE) % QUEUE_SIZE;
}

// @Thread-Safety: 只读 g_axis_map[]，初始化后不变
int SMC_IsAxisConfigured(char axis_letter) {
    char c = toupper((unsigned char)axis_letter);
    if(c < 'A' || c > 'Z') return 0;
    return (g_axis_map[c - 'A'] >= 0) ? 1 : 0;
}

// @Thread-Safety: 使用 atomic_load_explicit 读取原子变量，
// 普通 int 变量 (is_paused/is_running) 为 UI 显示容许短暂撕裂，不会触发总线错误
void SMC_GetSystemStatusStr(char* out_str, int max_len) {
    if(out_str == NULL || max_len <= 0) return;
    if(overtravel_locked() || atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire) == 1) {
        snprintf(out_str, max_len, "ALARM");
    } else if(g_parser_ctrl.is_paused == 1) {
        snprintf(out_str, max_len, "HOLD");
    } else if(g_parser_ctrl.is_running == 1 ||
              atomic_load_explicit(&g_interpolator.is_moving, memory_order_acquire) == 1) {
        snprintf(out_str, max_len, "RUN");
    } else {
        snprintf(out_str, max_len, "IDLE");
    }
}

// ================== 运动控制 ==================
void SMC_SetZero(char axis_letter) {
    if(axis_letter == SMC_AXIS_ALL) { api_set_zero(AXIS_ALL); return; }
    int idx = axis_lookup(axis_letter);
    if(idx < 0) {
        printf("[SMC_API] 轴 '%c' 未配置，无法设零！\n", toupper((unsigned char)axis_letter));
        return;
    }
    api_set_zero(idx);
}

void SMC_MoveRelative(char axis_letter, double distance, double speed) {
    if(axis_letter == SMC_AXIS_ALL) { api_move_relative(AXIS_ALL, distance, speed); return; }
    int idx = axis_lookup(axis_letter);
    if(idx < 0) {
        printf("[SMC_API] 轴 '%c' 未配置，无法点动！\n", toupper((unsigned char)axis_letter));
        return;
    }
    api_move_relative(idx, distance, speed);
}

void SMC_GoZero(char axis_letter, double speed) {
    if(axis_letter == SMC_AXIS_ALL) { api_go_zero(AXIS_ALL, speed); return; }
    int idx = axis_lookup(axis_letter);
    if(idx < 0) {
        printf("[SMC_API] 轴 '%c' 未配置，无法回零！\n", toupper((unsigned char)axis_letter));
        return;
    }
    api_go_zero(idx, speed);
}

// ================== G代码加工 ==================
int SMC_RunGCodeFile(const char *filepath) {
    if (overtravel_locked()) return -1;
    if (g_parser_ctrl.is_running) return -1;
    /* 参考点 (2026-12-03): 直跑路径同程序启动, 要求全轴已建立参考 */
    if (!axis_all_referenced()) {
        smc_reject_unreferenced(-1, "program start rejected: axis not referenced");
        return -5;
    }
    // 2026-09-09 fail-fast: 文件不可达同步拒绝 (UNC/笔误路径), 不进 parser 异步失败
    {
        struct stat st;
        if (filepath == NULL || filepath[0] == '\0') return -2;
        if (stat(filepath, &st) != 0) {
            printf("[SMC_API] RunGCodeFile: 文件不可达, 拒绝 (%s)\n", filepath);
            EventLogger_Push(SEVERITY_WARN, SOURCE_PARSER, 0x003A, 0,
                             "RunGCodeFile rejected: file not accessible");
            return -3;
        }
    }
    // 直跑路径同样作废续切冻结 (同 LoadProgram 理由)
    atomic_store_explicit(&g_program_resume_ready, 0, memory_order_release);
    atomic_store_explicit(&g_program_resume_result, 0, memory_order_release);
    api_program_identity_save();   // keep-last-good: 覆盖前暂存上一成功加载
    strncpy(g_parser_ctrl.filepath, filepath, sizeof(g_parser_ctrl.filepath)-1);
    g_parser_ctrl.abort_request = 0;
    g_parser_ctrl.is_paused = 0;
    g_parser_ctrl.is_running = 1;
    return 0;
}

void SMC_AbortProcessing() {
    g_parser_ctrl.abort_request = 1;
    EventLogger_Push(SEVERITY_WARN, SOURCE_PARSER, 0x0034, 0,
                     "program abort requested by UI");
}

void SMC_PauseProcessing(){
    g_parser_ctrl.is_paused = 1;
    api_motion_pause();
}

void SMC_ResumeProcessing(){
    // 2026-11-25: 程序 Stop 清队列尚未执行完时不恢复 — 残余段即将被丢弃, "继续"无对象。
    // (parser 侧 is_paused 仍清 0, Stop 语义下程序已不可继续。)
    g_parser_ctrl.is_paused = 0;
    if (atomic_load_explicit(&g_interpolator.stop_flush_request, memory_order_acquire)) return;
    api_motion_resume();
}

// ================== P-Stop (2026-11-25): 程序 Stop = 刹停 + 丢弃残余段 ==================
// 与 SMC_AbortProcessing 的区别: Abort 只停解析 (已入队段照常走完); Stop 是工业控制器
// "程序停止/复位" 语义 — 减速停住、丢弃缓冲运动、关工艺输出、不产生报警、无需复位。
// 原子序列 (顺序敏感):
//   ① abort_request=1            parser 停止解析并退出 (最长约一个解析行/dwell 轮询)
//   ② pause_request=1            RT 立即开始减速 (不等 parser 退出), ~200ms 到 HOLD_PAUSED
//   ③ stop_flush_pending=1       parser 在退出路径取走并提交 RT stop_flush_request
// RT 在安全点 (全轴 op_ready + 静止或 HOLD_PAUSED) 丢弃全队列、关激光/主轴/冷却液,
// 推事件 0x0035; 期间 Machine.Status 为 PAUSE, 完成后回 IDLE。再次 Start 即从头重跑。
// 异步且不可拒: 恒返回 0 (无程序在解析时无事可做, 同样返回 0)。
int SMC_StopProgram(void)
{
    if (!g_parser_ctrl.is_running) return 0;
    EventLogger_Push(SEVERITY_WARN, SOURCE_PARSER, 0x0034, 0,
                     "program stop requested by UI (brake + flush queue)");
    // 先置待办再置 abort: 防 parser 先看到 abort 退出、后看到待办而漏提交
    atomic_store_explicit(&g_parser_ctrl.stop_flush_pending, 1, memory_order_release);
    g_parser_ctrl.abort_request = 1;
    g_interpolator.pause_request = 1;
    return 0;
}

// ================== P0-b v2: LoadProgram / RunLoadedProgram ==================
int SMC_LoadProgram(const char *filepath) {
    if (filepath == NULL || filepath[0] == '\0') return -2;
    if (g_parser_ctrl.is_running) return -1;

    // 2026-09-09 fail-fast (opcua_probe §11-2/3): 文件不可达同步拒绝 (-3),
    // UNC/笔误路径不再进 parser 异步失败 — 那条路径曾把 load_done/total_lines
    // 清零污染上一成功加载 (LineCount=0 + Start 拒绝的根因之一)。
    {
        struct stat st;
        if (stat(filepath, &st) != 0) {
            printf("[SMC_API] LoadProgram: 文件不可达, 拒绝 (%s)\n", filepath);
            EventLogger_Push(SEVERITY_WARN, SOURCE_PARSER, 0x003A, 0,
                             "LoadProgram rejected: file not accessible");
            return -3;
        }
    }

    // 新程序加载 → 作废上一程序的续切冻结 (防 ResumeStart 误触旧边界)
    atomic_store_explicit(&g_program_resume_ready, 0, memory_order_release);
    atomic_store_explicit(&g_program_resume_result, 0, memory_order_release);
    // keep-last-good: 覆盖 parser_ctrl 前暂存上一成功加载身份
    // (若后续 Program_Load 异步失败, parser 失败分支恢复)
    api_program_identity_save();

    strncpy(g_parser_ctrl.filepath, filepath, sizeof(g_parser_ctrl.filepath) - 1);
    g_parser_ctrl.filepath[sizeof(g_parser_ctrl.filepath) - 1] = '\0';
    g_parser_ctrl.abort_request = 0;
    g_parser_ctrl.is_paused = 0;
    g_parser_ctrl.program_mode = PROGRAM_MODE_PREVIEW;   // P0-b v2: preview 模式

    // ---- 断点续切 (2026-09-08): 一致性指纹记录 ----
    // 续切前校验: 文件本体 (size+mtime) + WCS 偏置 (G54-G59 + G52) 任一被改 →
    // 拒绝续切 (几何已变, 必须重新 LoadProgram)。防"中途改 G54 → 续切错位"经典事故。
    // 注: Load 与 Run 之间改偏置是合法工作流 (RunLoadedProgram 不校验指纹);
    //     只有"续切"要求与加载时刻一致 — 续的是同一件活的未完部分。
    {
        struct stat st;
        if (stat(g_parser_ctrl.filepath, &st) == 0) {
            g_parser_ctrl.fp_file_size  = (long)st.st_size;
            g_parser_ctrl.fp_file_mtime = (long)st.st_mtime;
        } else {
            g_parser_ctrl.fp_file_size  = -1;
            g_parser_ctrl.fp_file_mtime = -1;
        }
        memcpy(g_parser_ctrl.fp_work_offsets, g_coord_mgr.work_offsets,
               sizeof(double) * 6 * AXIS_NUM);
        memcpy(g_parser_ctrl.fp_local_offset, g_state.local_offset,
               sizeof(double) * AXIS_NUM);
    }

    g_parser_ctrl.is_running = 1;                         // 触发 parser_thread
    return 0;
}

// @Context: Non-RealTime Background Thread (RPC/OPC UA client thread, is_running=0 门控下)
// @Safe: stat() 文件系统调用允许 (与 SMC_LoadProgram 同线程语义)。
// 加工完成态下再启动前的文件一致性校验: 只比对文件本体 (size + mtime, 与
// LoadProgram 记录的指纹同源), 不比对 WCS/G52 偏置 — 从头重跑本就按当前偏置执行,
// 与 "续切" 要求加载时刻一致是两种语义。
// 返回: 1=文件未变, 0=文件已变 / 不可访问 / 无指纹
static int rerun_file_unchanged(void)
{
    struct stat st;
    if (g_parser_ctrl.fp_file_size < 0) return 0;
    if (stat(g_parser_ctrl.filepath, &st) != 0) return 0;
    return ((long)st.st_size == g_parser_ctrl.fp_file_size &&
            (long)st.st_mtime == g_parser_ctrl.fp_file_mtime);
}

// @Context: Non-RealTime Background Thread (RPC/OPC UA client thread)
// @Safe: 无阻塞, 无 I/O (仅 rerun_file_unchanged 的一次 stat)。
// 两种可启动状态:
//   (a) 已加载待运行: g_program_load_done==1 (LoadProgram 完成后, 从未运行);
//   (b) 加工完成态:   上次运行已结束 (M30/EOF 或被 Stop 中止), load_done==0。
//       RunLoadedProgram 启动时会清 load_done 且运行结束不恢复, 此前该状态下
//       再启动恒返回 -1, 操作员必须重新 LoadProgram 才能重复加工。
//       现按 "同一文件、未被修改" 放行, 对应工业控制器 "循环结束后再次循环启动" 语义;
//       仍是整程序从头重跑 (不是断点续切, 续切走 SMC_ResumeSearch/ResumeStart)。
// 返回: 0=已启动,
//       -1=无已加载程序 (从未成功 LoadProgram),
//       -2=parser 正在运行 / 运动队列有残余段 (含 Stop 后未走完的段) /
//          已加载态下 filepath 为空,
//       -3=加工完成态但程序文件自加载后已变更 → 必须重新 LoadProgram
//          (否则界面预览与实际执行内容不一致)
//       -4=有伺服轴未就绪 (故障锁存 / 握手中 / 总线故障) — 2026-11-27 逐轴使能门控
int SMC_RunLoadedProgram(void) {
    if (overtravel_locked()) return -1;
    if (g_parser_ctrl.is_running) return -2;

    // 手轮模拟 (2026-12-08): 上一轮会话尚未被 RT 收尾 (模式位仍置) 时不得启动 —
    // 否则新程序的段会与手轮历史/倒退状态纠缠。
    if (g_interpolator.mode_flags & SMC_MODE_HW_VERIFY) {
        printf("[SMC_API] RunLoadedProgram: 手轮模拟会话尚未收尾, 拒绝启动\n");
        return -2;
    }

    // 伺服门控 (2026-11-27): 程序运动是多轴联动, 要求全部已配置轴使能就绪。
    // 返回 -4: 有轴未就绪 (故障锁存 / 握手中 / 总线故障), 可读原因见事件流 MANUAL 0x0046。
    if (!g_all_axis_op_ready) {
        smc_reject_servo(-1, "program start rejected: servo not all ready");
        return -4;
    }
    /* 参考点 (2026-12-03): 有轴未建立参考 → G53 不可信, 拒绝启动 (同 LinuxCNC 未回零禁 Auto) */
    if (!axis_all_referenced()) {
        smc_reject_unreferenced(-1, "program start rejected: axis not referenced");
        return -5;
    }

    // Stop 闸: 上次 Stop 的清队列尚未被 RT 执行完 (刹停中, 或驱动未就绪而悬挂) 时不得启动,
    // 否则新程序的段会被迟到的清队列丢弃, 或接在残余段之后。
    if (atomic_load_explicit(&g_interpolator.stop_flush_request, memory_order_acquire)) {
        printf("[SMC_API] RunLoadedProgram: 上次 Stop 尚未执行完, 拒绝启动\n");
        return -2;
    }

    // 残余段闸: SMC_AbortProcessing (RPC abort / 急停 ① / 报警联动) 只停 parser, 不清
    // 运动队列 (RT 无 abort 入口)。此后已入队的段仍由 RT 走完; 此刻若启动, 新程序的段
    // 会接在残余段之后 (cursor 按在途段链式基准), 表现为 "先走完旧的剩余部分, 再跑一遍
    // 新程序"。两种启动状态统一拒绝, 待队列排空 (is_moving=0) 再启动。
    // (程序 Stop 走 SMC_StopProgram, 其残余段由上一道 Stop 闸挡住。)
    if (!is_trajectory_finished()) {
        printf("[SMC_API] RunLoadedProgram: 上次运行/点动/回零的残余段仍在执行, 拒绝启动\n");
        return -2;
    }

    // MPG 互斥: 手轮追目标规划器活动期拒绝启动程序 (RT 消费环另有 mpg_active 门)
    if (g_interpolator.mpg_active) {
        printf("[SMC_API] RunLoadedProgram: MPG 手轮运动中, 拒绝启动\n");
        return -2;
    }

    if (!atomic_load_explicit(&g_program_load_done, memory_order_acquire)) {
        // 未处于"已加载待运行"。保持原返回码优先级: 从未成功加载 → -1。
        if (g_parser_ctrl.filepath[0] == '\0') return -1;
        // 加工完成态判定与 SMC_GetProgramStructure 的 is_loaded==3 (done) 同源
        if (PreviewStreamer_GetWriteSeq() == 0) return -1;
        if (!rerun_file_unchanged()) {
            // 仅 printf, 不发事件: 事件码表无对应码, 不借用 0x003A (加载失败) 语义
            printf("[SMC_API] RunLoadedProgram: 程序文件自加载后已变更或不可访问, "
                   "请重新加载 (%s)\n", g_parser_ctrl.filepath);
            return -3;
        }
        printf("[SMC_API] RunLoadedProgram: 加工完成态, 同一程序从头重跑 (%s)\n",
               g_parser_ctrl.filepath);
    } else if (g_parser_ctrl.filepath[0] == '\0') {
        return -2;
    }

    // 切回 RUN 模式, 同 filepath 再跑一遍
    g_parser_ctrl.program_mode = PROGRAM_MODE_RUN;
    atomic_store_explicit(&g_program_load_done, 0, memory_order_release);
    g_parser_ctrl.abort_request = 0;
    // 作废未被 parser 取走的 Stop 待办 (Stop 恰落在上一程序自然结束的同一瞬间才会残留),
    // 连同它留下的刹停请求 — 否则新程序首个运动段会被冻结在 HOLD_PAUSED。
    if (atomic_exchange_explicit(&g_parser_ctrl.stop_flush_pending, 0,
                                 memory_order_acq_rel)) {
        g_interpolator.pause_request = 0;
    }
    g_parser_ctrl.is_paused = 0;
    g_parser_ctrl.is_running = 1;
    return 0;
}

// ================== 断点续切 Phase 1 (2026-09-08) ==================

// 指纹校验 (文件本体 + WCS 偏置): 与 LoadProgram 记录一致返回 0, 不符返回 -1
// @Context: Non-RealTime Background Thread (RPC client thread, is_running=0 门控下)
static int resume_fingerprint_check(void)
{
    struct stat st;
    if (g_parser_ctrl.fp_file_size < 0) return -1;
    if (stat(g_parser_ctrl.filepath, &st) != 0) return -1;
    if ((long)st.st_size != g_parser_ctrl.fp_file_size ||
        (long)st.st_mtime != g_parser_ctrl.fp_file_mtime) return -1;

    for (int c = 0; c < 6; c++) {
        for (int i = 0; i < AXIS_NUM; i++) {
            if (fabs(g_coord_mgr.work_offsets[c][i] -
                     g_parser_ctrl.fp_work_offsets[c][i]) > 1e-9) return -1;
        }
    }
    for (int i = 0; i < AXIS_NUM; i++) {
        if (fabs(g_state.local_offset[i] -
                 g_parser_ctrl.fp_local_offset[i]) > 1e-9) return -1;
    }
    return 0;
}

// @Context: Non-RealTime Background Thread (RPC client thread)
// 断点续切第一步: 校验 target_line 是合法 G00 边界 + SEARCH 重放建立模态。
// 阻塞至 parser 完成重放 (整文件重放, 毫秒~百毫秒级; 5s 兜底), RPC 线程可阻塞。
// 成功后 g_program_resume_ready=1, 可调 SMC_ResumeStart。
int SMC_ResumeSearch(int32_t target_line)
{
    if (g_parser_ctrl.is_running) return -1;
    if (g_parser_ctrl.filepath[0] == '\0') return -2;
    // 判据不能用 g_program_load_done: 它是 "已加载待运行" 语义, gcode_parser
    // 在 RUN 模式启动时即清零 (gcode_parser.c PROGRAM_MODE_RUN 分支), 因此
    // "LoadProgram → RunLoadedProgram 完整跑 → ResumeSearch" 这条**正常续切
    // 路径**下该标志恒为 0, 会误判成 -2 (未加载/指纹不符)。
    // 改用 "程序结构仍有效": LoadProgram 已解析出行数 (RUN 结束后仍保留)。
    if (g_program_total_lines <= 0) return -2;
    // 任何新的定位请求都会作废上一次的冻结结果。指纹不符 / 目标越界等失败
    // 路径也必须同步清除, 否则 GetResumeState 返回陈旧的 ready=1, 误导 UI
    // 认为续切仍可用 (实际要等 ResumeStart 复查指纹返 -3 才兜底)。
    atomic_store_explicit(&g_program_resume_ready, 0, memory_order_release);
    atomic_store_explicit(&g_program_resume_result, 0, memory_order_release);
    g_parser_ctrl.resume_target_line = 0;
    memset(g_parser_ctrl.resume_target_pos, 0, sizeof(double) * AXIS_NUM);
    // 重定位前导依赖 SafeLiftZ 的 SafeZ 高度与 Z 轴索引
    if (!g_safe_lift_cfg.enabled || g_safe_lift_cfg.z_axis_idx < 0) return -4;
    if (resume_fingerprint_check() != 0) return -2;
    if (target_line < 1 || target_line > g_program_total_lines) return -5;

    // 触发 SEARCH 重放 (parser_thread)
    g_parser_ctrl.resume_target_line  = target_line;
    g_parser_ctrl.resume_active       = 0;   // SEARCH 用 target_line 比较, active 仅 RUN 用
    g_parser_ctrl.resume_boundary_hit = 0;
    g_parser_ctrl.abort_request = 0;
    g_parser_ctrl.is_paused = 0;
    g_parser_ctrl.program_mode = PROGRAM_MODE_SEARCH;
    g_parser_ctrl.is_running = 1;

    // 阻塞等结果 (parser 写 g_program_resume_result)
    for (int wait = 0; wait < 500; wait++) {           // 最多 5s
        int r = atomic_load_explicit(&g_program_resume_result, memory_order_acquire);
        if (r != 0) {
            return (r == 1) ? 0 : (r == 2 ? -3 : -5);
        }
        osal_usleep(10000);
    }
    return -6;
}

// @Context: Non-RealTime Background Thread (RPC client thread)
// 断点续切第二步: 从冻结边界起跑。parser 从头重放, 已执行区间由 axis_ctrl
// 跳段分支丢弃, 边界行拦截生成重定位前导 (激光模态恢复 + SafeZ 抬升/平移/下降)。
int SMC_ResumeStart(void)
{
    if (overtravel_locked()) return -1;
    if (g_parser_ctrl.is_running) return -2;
    if (!atomic_load_explicit(&g_program_resume_ready, memory_order_acquire)) return -1;
    // 伺服门控 (2026-11-27): 续切启动同程序启动, 要求全轴就绪
    if (!g_all_axis_op_ready) {
        smc_reject_servo(-1, "program start rejected: servo not all ready");
        return -4;
    }
    /* 参考点 (2026-12-03): 有轴未建立参考 → G53 不可信, 拒绝启动 (同 LinuxCNC 未回零禁 Auto) */
    if (!axis_all_referenced()) {
        smc_reject_unreferenced(-1, "program start rejected: axis not referenced");
        return -5;
    }
    // 指纹复查: search 之后文件/WCS 又被改 → 冻结作废
    if (resume_fingerprint_check() != 0) {
        atomic_store_explicit(&g_program_resume_ready, 0, memory_order_release);
        return -3;
    }

    atomic_store_explicit(&g_program_resume_ready, 0, memory_order_release);  // 消费
    g_parser_ctrl.resume_active       = 1;   // parser/axis_ctrl 跳段开关
    g_parser_ctrl.resume_boundary_hit = 0;
    g_parser_ctrl.program_mode = PROGRAM_MODE_RUN;
    g_parser_ctrl.abort_request = 0;
    g_parser_ctrl.is_paused = 0;
    g_parser_ctrl.is_running = 1;

    EventLogger_Push(SEVERITY_INFO, SOURCE_PARSER, 0x0037,
                     g_parser_ctrl.resume_target_line, "ResumeStart (from frozen boundary)");
    return 0;
}

// @Context: Non-RealTime Background Thread (RPC client thread)
// 查询续切状态 (0x0072): UI 轮询 ready 位 / 校验冻结目标
void SMC_GetResumeState(SmcGetResumeRes *out)
{
    if (out == NULL) return;
    memset(out, 0, sizeof(*out));
    out->ret_code = 0;
    out->resume_ready  = atomic_load_explicit(&g_program_resume_ready, memory_order_acquire);
    out->search_result = atomic_load_explicit(&g_program_resume_result, memory_order_acquire);
    out->target_line   = g_parser_ctrl.resume_target_line;
    memcpy(out->target_pos, g_parser_ctrl.resume_target_pos,
           sizeof(double) * AXIS_NUM);
}

// @Context: Non-RealTime Background Thread (RPC client thread, 程序运行中也可调)
// G93 jerk-bounded 转移剖面配置 (论文1 IV-E, 2026-09-16, RPC 0x0082):
// enable=0 时严格块完全退化为 IV-C 现行为 (实验 A/B 对照开关)。
// 返回: 0=已生效, -1=参数非法 (ε 超界)
int SMC_ConfigG93Jerk(int enable, double eps_v_pct, double eps_t_pct)
{
    if (eps_v_pct < 0.1 || eps_v_pct > 50.0) return -1;
    if (eps_t_pct < 0.1 || eps_t_pct > 20.0) return -1;
    g_g93_jerk_enable = enable ? 1 : 0;
    g_g93_jerk_eps_v  = eps_v_pct;
    g_g93_jerk_eps_t  = eps_t_pct;
    printf("[SMC_API] G93 jerk 转移: enable=%d eps_v=%.1f%% eps_t=%.1f%%\n",
           g_g93_jerk_enable, g_g93_jerk_eps_v, g_g93_jerk_eps_t);
    return 0;
}

// @Context: Non-RealTime Background Thread (RPC client thread)
// 论文1 B0′ 消融配置 (复审 P06 终解, 2026-09-17, RPC 0x0083):
// f_inherit=1 时禁用 IV-B 时间再分配, 每微段继承整块进给字 (τ_b=n_b·T_b),
// 即基线 B0 的可执行复现 (E2 消融)。
// 返回: 0=已生效, -2=程序运行中拒绝切换 (防同程序内混合语义段)
int SMC_ConfigG93Ablation(int f_inherit)
{
    if (f_inherit && g_parser_ctrl.is_running) {
        printf("[SMC_API] G93 B0′ 消融: 程序运行中拒绝切换\n");
        return -2;
    }
    g_g93_f_inherit = f_inherit ? 1 : 0;
    printf("[SMC_API] G93 B0′ F-inheritance 消融: %s\n",
           g_g93_f_inherit ? "ON (τ=n·T)" : "OFF (IV-B 正常分配)");
    return 0;
}

// @Context: Non-RealTime Background Thread (RPC client thread)
// 论文1 M1 替代设计 (2026-09-18, RPC 0x0085): 事后修正 (post-hoc correction)。
// enable=1 时关闭 IV-D 的先验长度重标定, 段按标称 T 执行, 段末按实测速度
// 累积赤字并把补偿落到下一段 (先测量再修正的可执行复现)。
// 返回: 0=已生效, -2=程序运行中拒绝切换 (防同程序内混合语义段)
int SMC_ConfigG93Posthoc(int enable)
{
    if (enable && g_parser_ctrl.is_running) {
        printf("[SMC_API] G93 M1 事后修正: 程序运行中拒绝切换\n");
        return -2;
    }
    g_g93_posthoc = enable ? 1 : 0;
    g_g93_posthoc_debt = 0.0;
    printf("[SMC_API] G93 M1 事后修正: %s\n",
           g_g93_posthoc ? "ON (标称 T + 速度赤字 carry-over)"
                         : "OFF (IV-D 先验长度重标定)");
    return 0;
}

// @Context: Non-RealTime Background Thread (RPC client thread)
// 论文1 V2 仿真战役 (2026-09-18, RPC 0x0086): IV-D 长度比重标定 关闭开关
// (Naive 基线)。ratio_off=1 时 LINE 体不按 L_act/L_prog 重标定, 段按标称
// 整段 T 执行 → v_act/v_cmd = γ, 用于 S5 的 Naive vs Proposed 实测对照。
// 返回: 0=已生效, -2=程序运行中拒绝切换
int SMC_ConfigG93Ratio(int ratio_off)
{
    if (g_parser_ctrl.is_running) {
        printf("[SMC_API] G93 ratio-off: 程序运行中拒绝切换\n");
        return -2;
    }
    g_g93_ratio_off = ratio_off ? 1 : 0;
    printf("[SMC_API] G93 长度比重标定: %s\n",
           g_g93_ratio_off ? "OFF (Naive 基线 T'=T)"
                           : "ON (IV-D T'=T×L_act/L_prog)");
    return 0;
}

// @Context: Non-RealTime Background Thread (RPC client thread)
// 论文1 B2 消融 (S3 planner-rate-limiting 战役, 2026-09-19, RPC 0x0087):
// strict_off=1 时关闭 G93 强一致性豁免, 下游 planner 对每段执行完整短板效应
// 限幅 (常规 G94 路径) — 即基线 B2 的可执行复现 (E3 机制实证案例)。
// strict_off=0 时恢复 Ours 强一致路径 (出厂默认)。
// 返回: 0=已生效, -2=程序运行中拒绝切换 (防同程序内混合语义段)
int SMC_ConfigG93StrictOff(int strict_off)
{
    if (g_parser_ctrl.is_running) {
        printf("[SMC_API] G93 strict-off: 程序运行中拒绝切换\n");
        return -2;
    }
    g_g93_strict_off = strict_off ? 1 : 0;
    printf("[SMC_API] G93 强一致豁免: %s\n",
           g_g93_strict_off ? "OFF (B2 下游 planner 正常限速)"
                            : "ON (Ours 保持 G93 时间预算)");
    return 0;
}

// 论文1 S10-H1 长度基消融 (IV-A 物理基, 2026-09-20, RPC 0x0088):
// tip_basis=1 时 RTCP G93 微段的"声明速度"改用刀尖欧氏长度 L^P 反推
//   (旋转轴折算不计入), 即 -H1 基线 —— 可行性门因此看不到旋转轴带来的
//   机械轴真实需求, 不可行段被判为可行, 绑定轴实际跑到 m·v_ref
//   (m = L^M/L^P)。这正是归档 S0 (B/C 越限达 5.33×) 的形态。
// tip_basis=0 时恢复 IV-A: 声明速度 = 机械轴等效长度 L^M / 时间预算。
// 返回: 0=已生效, -2=程序运行中拒绝切换 (防同程序内混合语义段)
int SMC_ConfigG93TipBasis(int tip_basis)
{
    if (g_parser_ctrl.is_running) {
        printf("[SMC_API] G93 tip-basis: 程序运行中拒绝切换\n");
        return -2;
    }
    g_g93_tip_basis = tip_basis ? 1 : 0;
    printf("[SMC_API] G93 RTCP 长度基: %s\n",
           g_g93_tip_basis ? "刀尖欧氏长度 L^P (-H1 消融)"
                           : "机械轴等效长度 L^M (IV-A 物理基)");
    return 0;
}

// @Context: Non-RealTime Background Thread (RPC client thread)
// 论文1 N22 (2026-09-17, RPC 0x0084): enqueue 临界区耗时统计查询。
// reset=1 时读后清零 (下一 run 从零累计)。
void SMC_GetEnqueueStats(int reset, uint64_t *count_all, uint64_t *count_strict,
                         double *mean_us_all, double *mean_us_strict,
                         double *max_us_strict)
{
    api_enqueue_stats_get(count_all, count_strict,
                          mean_us_all, mean_us_strict, max_us_strict);
    if (reset) api_enqueue_stats_reset();
}

int SMC_GetProgramStructure(SmcGetProgramStructureRes *out) {
    if (out == NULL) return -1;
    memset(out, 0, sizeof(*out));

    int is_running = g_parser_ctrl.is_running;
    int load_done = atomic_load_explicit(&g_program_load_done, memory_order_acquire);
    uint64_t total_segs = PreviewStreamer_GetWriteSeq();

    // 状态判定 (UI 据此显示 "未加载/loading/loaded/running/done")
    if (is_running && g_parser_ctrl.program_mode == PROGRAM_MODE_PREVIEW) {
        out->is_loaded = 4;   // loading preview
    } else if (is_running && g_parser_ctrl.program_mode == PROGRAM_MODE_RUN) {
        out->is_loaded = 2;   // running
    } else if (load_done) {
        out->is_loaded = 1;   // loaded (待 run)
    } else if (total_segs > 0) {
        out->is_loaded = 3;   // done (run 完成)
    } else {
        out->is_loaded = 0;   // 未加载
    }

    // 文件路径
    strncpy(out->filepath, g_parser_ctrl.filepath, SMC_FILEPATH_MAX_LEN - 1);

    // 元数据 (parser 完成时 g_current_program 已 free, 从 cache 全局读)
    out->total_lines   = g_program_total_lines;
    out->num_o_labels   = g_program_num_o_labels;
    out->num_n_labels   = g_program_num_n_labels;
    out->total_segments = (int32_t)total_segs;
    out->first_seg_id   = g_program_first_seg_id;
    out->last_seg_id    = g_program_last_seg_id;
    out->estimated_time_ms = g_program_total_time_ms;
    for (int i = 0; i < AXIS_NUM; i++) {
        out->bbox_min[i] = g_program_bbox_min[i];
        out->bbox_max[i] = g_program_bbox_max[i];
    }

    out->ret_code = (total_segs > 0 || load_done) ? 0 : -1;
    return 0;
}

// ================== 复位 (System.Reset / RPC ClearAlarm; 2026-11-27 重构) ==================
// 顺序: ① 总线故障锁存: Non-RT 把各站恢复到 OP 后解除 (解除不了返回 -3)
//       ② 对故障锁存的轴提交人工复位 (清重试计数, RT 回 case 0 重新握手);
//          其余未就绪轴 (握手/自动重试中) 一并清重试计数
//       ③ 系统报警: 提交 RT 报警复位 (RT 等各轴到终态后在安全点执行)
// 此前"有轴未就绪即拒绝 (-2)": 轴一旦故障就永远无法复位, 只能靠自动复位循环。
// 返回: 0=已受理 (或无事可做), -1=parser 正在运行, -3=总线故障尚未恢复
int SMC_ClearAlarm(void) {
    if (overtravel_braking()) return -1;
    /* 安全闸: parser 正在跑时拒绝清 alarm, 防 RT 清队列时撞刀。
     * 用户应先 Stop 程序, 再 Reset。 */
    if (g_parser_ctrl.is_running) {
        EventLogger_Push(SEVERITY_WARN, SOURCE_MANUAL, 0x0040, -1,
                         "ClearAlarm rejected: parser running, stop program first");
        return -1;
    }

    /* 2026-12-05: 列表清空标记 — 用户点复位即作废此前的事件窗口条目
     *   (OPC UA Alarm.List / WarnList 认 0x0041 与 0x0042)。
     *   0x0041 只由 RT 在**系统报警复位完成**时推; 仅轴故障锁存 (无系统报警) 的复位
     *   不走那条路径 → 旧条目永久残留, HMI 表现为"复位完成但列表不清"。
     *   这里在受理复位时补一条非 RT 标记, 与 0x0041 语义互补 (请求已受理, 非 RT 确认)。
     *   放在 parser 拒绝之后: 被拒的复位不清列表。 */
    EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, 0x0042, 0,
                     "alarm/warn list cleared by UI reset request");

    uint32_t cfg = atomic_load_explicit(&g_servo_config_mask, memory_order_acquire);
    uint32_t lt  = atomic_load_explicit(&g_servo_latched_mask, memory_order_acquire);
    int alarm = (atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire) != 0);
    int bus   = (atomic_load_explicit(&g_servo_bus_fault, memory_order_acquire) != 0);
    /* GL10 限位输入: 上次总线恢复后核对未通过时仍处于失效, 再次复位即重试 */
    int gl10_pending = (!g_sim_mode) && gl10_invalidated();

    if (!alarm && !bus && (lt & cfg) == 0 && !gl10_pending && !overtravel_locked()) {
        printf("[SMC_API] ClearAlarm: 无报警、无锁存轴, 无需复位\n");
        return 0;
    }

    if (bus) {
        if (ecat_bus_recover() != 0) {
            EventLogger_Push(SEVERITY_WARN, SOURCE_MANUAL, 0x0040, -3,
                             "ClearAlarm rejected: EtherCAT bus not recoverable yet");
            return -3;
        }
    }

    if (!g_sim_mode && gl10_invalidated()) {
        if (gl10_revalidate(&ctx) < 0)
            printf("[SMC_API] GL10 输入重新核对未通过, 限位诊断保持未知\n");
    }
    /* A diagnostics-only retry must not submit drive reset requests. */
    if (!alarm && !bus && (lt & cfg) == 0 && !overtravel_locked()) return 0;

    int n_reset = 0;
    for (int i = 0; i < AXIS_NUM; i++) {
        if (!(cfg & (1u << i))) continue;
        if ((lt & (1u << i)) || !SMC_IsServoAxisReady(i)) {
            atomic_store_explicit(&g_axis[i].fault_reset_req, 1, memory_order_release);
            n_reset++;
        }
    }

    EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, 0x0040, 0,
                     (n_reset > 0) ? "servo fault reset + ClearAlarm requested by UI"
                                   : "ClearAlarm requested by UI");
    if (alarm || overtravel_locked()) api_alarm_reset();   /* 设 alarm_reset_request, RT 等各轴到终态后在安全点执行 */
    return 0;
}

// ================== P0-A: EmergencyStop (2026-07-21) ==================
// 软急停一站式入口 (ISO 13850 软件层, MVP 阶段物理急停待硬件接入).
// 原子序列 (顺序敏感): abort 队列 → alarm 阻止重启 → 关激光 → 抬刀 → 推事件.
// 急停不可拒, 恒返回 0; UI 调用方据此立即红屏反馈, 内核最终一致.
int SMC_EmergencyStop(int reason_code, const char *message)
{
    /* ① 清 parser 队列, 防 RT 继续推段 (g_parser_ctrl.abort_request=1) */
    SMC_AbortProcessing();

    /* ② 设系统报警, 触发 RT HOLD_BRAKING 平滑刹车 (防 RT 重启运动) */
    atomic_store_explicit(&g_sys_alarm_state, 1, memory_order_release);

    /* ③ 关激光: laser_rt_safety_gate 在 RT 同周期响应 (关光闸/DO/气阀/alarm_lamp) */
    g_laser_rt.emergency_kill = 1;

    /* ④ SafeLift 抬刀 (若 auto_on_alarm=1): Z 抬升防撞工件, idempotent */
    if (g_safe_lift_cfg.enabled && g_safe_lift_cfg.auto_on_alarm) {
        SMC_SafeLiftZ();
    }

    /* ⑤ 推事件: LASER/0x0011 "急停软线" (EVENT_CODES.md §4.2 已预留) */
    EventLogger_Push(SEVERITY_ALARM, SOURCE_LASER, 0x0011, reason_code,
                     message ? message : "software E-STOP triggered");

    printf("[SMC_API] EmergencyStop triggered (reason=%d msg='%s')\n",
           reason_code, message ? message : "");
    return 0;
}

// ================== 仿真驱动器 API (仅 sim 模式) ==================

int SMC_InjectAxisFault(char axis_letter, int slave_subidx)
{
    if (!g_sim_mode) {
        printf("[SMC_API] InjectAxisFault 仅 sim 模式有效\n");
        return -2;
    }
    int idx = axis_lookup(axis_letter);
    if (idx < 0) {
        printf("[SMC_API] 轴 '%c' 未配置，无法注入故障\n",
               toupper((unsigned char)axis_letter));
        return -1;
    }
    printf("[SMC_API] 注入故障: 轴 %c motor %d\n",
           toupper((unsigned char)axis_letter), slave_subidx);
    return sim_drive_inject_fault(idx, slave_subidx);
}

// ================== sim-only 伺服测试钩子 (2026-11-27) ==================
// 非 sim 返回 -2。op: 1=置轴故障 2=清除注入 (电机停在 Fault, 等故障复位上升沿)
//              3=模拟 wkc 丢失 (总线故障) 4=wkc 恢复
int SMC_ServoTestHook(int op, char axis_letter, int slave_sub)
{
    if (!g_sim_mode) return -2;
    if (op == 3) { atomic_store_explicit(&g_servo_sim_bus_inject, 1, memory_order_release); return 0; }
    if (op == 4) { atomic_store_explicit(&g_servo_sim_bus_inject, 0, memory_order_release); return 0; }
    int idx = axis_lookup(axis_letter);
    if (idx < 0) return -1;
    if (op == 1) return sim_drive_inject_fault(idx, slave_sub);
    if (op == 2) return sim_drive_clear_fault(idx, slave_sub);
    return -1;
}

// sim-only (2026-12-03): 绕过 SMC_ConfigSoftLimit 的静止闸门直接写软限位 — 验证 RT 每周期
// 后备检查。Non-RT 写 double、RT 读, 可能有一周期的撕裂读 — 仅限仿真测试。
int SMC_SimForceSoftLimit(char axis_letter, int enable, double neg_limit_mm, double pos_limit_mm)
{
    if (!g_sim_mode) return -2;
    int idx = axis_lookup(axis_letter);
    if (idx < 0) return -1;
    g_axis[idx].enable_soft_limit = enable;
    g_axis[idx].soft_limit_neg    = neg_limit_mm;
    g_axis[idx].soft_limit_pos    = pos_limit_mm;
    printf("[SMC_API] SIM 强制软限位 %s: enable=%d [%.3f, %.3f]\n",
           g_axis[idx].axis_name, enable, neg_limit_mm, pos_limit_mm);
    return 0;
}

// B2 (2026-07-23): sim 模式注入双驱龙门静态差 (pre-align 验证用)
int SMC_InjectGantryOffset(char axis_letter, int32_t offset_pulse)
{
    if (!g_sim_mode) {
        printf("[SMC_API] InjectGantryOffset 仅 sim 模式有效\n");
        return -2;
    }
    int idx = axis_lookup(axis_letter);
    if (idx < 0) {
        printf("[SMC_API] 轴 '%c' 未配置\n", toupper((unsigned char)axis_letter));
        return -1;
    }
    if (g_axis[idx].slave_count < 2) {
        printf("[SMC_API] %s 非双驱轴, 无法注入 gantry offset\n",
               g_axis[idx].axis_name);
        return -1;
    }
    printf("[SMC_API] 注入 gantry offset: 轴 %c offset=%d pulse\n",
           toupper((unsigned char)axis_letter), offset_pulse);
    return sim_drive_inject_gantry_offset(idx, offset_pulse);
}

int SMC_ConfigSimDynamics(char axis_letter, double alpha)
{
    if (!g_sim_mode) {
        printf("[SMC_API] ConfigSimDynamics 仅 sim 模式有效\n");
        return -2;
    }
    int idx = axis_lookup(axis_letter);
    if (idx < 0) {
        printf("[SMC_API] 轴 '%c' 未配置\n", toupper((unsigned char)axis_letter));
        return -1;
    }
    if (!(alpha > 0.0) || !(alpha < 1.0)) {
        printf("[SMC_API] alpha=%.3f 越界 (0,1)\n", alpha);
        return -1;
    }
    return sim_drive_config_alpha(idx, alpha);
}

// ================== 激光切割子系统 API (Phase A) ==================
// @Thread-Safety: 主线程 init 阶段单写者; 必须在 SMC_InitAndStart 之前调
// RT 线程只读 g_laser_cfg, 所以 init 后再修改无效 (但不报错)
// sim 模式与硬件模式都允许配置 — sim 下 RT 路径会安全跳过 PDO 输出

int SMC_ConfigLaserIO(int do_slave_id, int ao_slave_id, int di_slave_id)
{
    if (do_slave_id < -1 || ao_slave_id < -1 || di_slave_id < -1) return -1;
    g_laser_cfg.do_slave_id = do_slave_id;
    g_laser_cfg.ao_slave_id = ao_slave_id;
    g_laser_cfg.di_slave_id = di_slave_id;
    return 0;
}

static uint8_t laser_validate_bit(uint8_t b)
{
    return (b > 15) ? 0 : b;  // 越界钳到 0
}

int SMC_ConfigLaserDOBits(uint8_t b_enable, uint8_t b_shutter,
                          uint8_t b_gas_n2, uint8_t b_gas_o2, uint8_t b_gas_air,
                          uint8_t b_alarm_lamp)
{
    g_laser_cfg.bit_laser_enable = laser_validate_bit(b_enable);
    g_laser_cfg.bit_laser_shutter= laser_validate_bit(b_shutter);
    g_laser_cfg.bit_gas_n2       = laser_validate_bit(b_gas_n2);
    g_laser_cfg.bit_gas_o2       = laser_validate_bit(b_gas_o2);
    g_laser_cfg.bit_gas_air      = laser_validate_bit(b_gas_air);
    g_laser_cfg.bit_alarm_lamp   = laser_validate_bit(b_alarm_lamp);
    return 0;
}

int SMC_ConfigLaserDIBits(uint8_t b_door, uint8_t b_estop, uint8_t b_laser_alm,
                          uint8_t b_water_t, uint8_t b_water_f, uint8_t b_gas_p)
{
    g_laser_cfg.bit_di_door       = laser_validate_bit(b_door);
    g_laser_cfg.bit_di_estop_soft = laser_validate_bit(b_estop);
    g_laser_cfg.bit_di_laser_alm  = laser_validate_bit(b_laser_alm);
    g_laser_cfg.bit_di_water_temp = laser_validate_bit(b_water_t);
    g_laser_cfg.bit_di_water_flow = laser_validate_bit(b_water_f);
    g_laser_cfg.bit_di_gas_press  = laser_validate_bit(b_gas_p);
    return 0;
}

// P0-2 (2026-09-09): 互锁链规则表配置
// @Thread-Safety: init 阶段单写者 (hw 参数表 apply / RPC 0x0074);
//                RT safety_gate 只读 — 与 couple_table 同模式。
// count=0 显式清规则表 = 回退默认 6 路链。
int SMC_ConfigLaserInterlock(const LaserIlRule_t *rules, int count)
{
    if (count < 0 || count > LASER_IL_MAX) {
        printf("[SMC_API] ConfigLaserInterlock count=%d 越界 (0..%d)\n",
               count, LASER_IL_MAX);
        return -1;
    }
    for (int i = 0; i < count; i++) {
        if (rules[i].bit > 15) {
            printf("[SMC_API] ConfigLaserInterlock 规则 %d bit=%d 越界 (0-15)\n",
                   i, rules[i].bit);
            return -1;
        }
        if (rules[i].mask == 0 || (rules[i].mask & 0x8000) || rules[i].reserved != 0) {
            printf("[SMC_API] ConfigLaserInterlock 规则 %d mask=0x%04X 非法 "
                   "(须非 0 且不含 bit15)\n", i, rules[i].mask);
            return -1;
        }
    }
    for (int i = 0; i < count; i++) {
        g_laser_cfg.il_bit[i]  = rules[i].bit;
        g_laser_cfg.il_mask[i] = rules[i].mask;
    }
    g_laser_cfg.il_count = count;
    printf("[SMC_API] 激光互锁规则表: %d 条%s\n", count,
           (count == 0) ? " (回退默认 6 路链)" : "");
    return 0;
}

// P0-3a (2026-09-09): DI 注入/强制 (P1.5-2 起实机亦有效)
//   sim: 传感器模拟 (互锁链可测); 实机: DI 强制 (调机隔离故障点, 覆盖 PDO)。
//   实机开/关强制推 LASER 事件 0x0015 审计 (物理互锁旁路属敏感操作)。
// @Thread-Safety: laser_sim_inject_di 字段级 atomic, RT acquire 读。
int SMC_InjectLaserDi(uint16_t pattern, uint16_t enable)
{
    laser_sim_inject_di(pattern, enable ? 1 : 0);
    if (!g_sim_mode) {
        EventLogger_Push(SEVERITY_WARN, SOURCE_LASER, 0x0015,
                         (int32_t)(((uint32_t)pattern << 16) | (enable ? 1u : 0u)),
                         enable ? "laser DI FORCE enabled (bypasses PDO)"
                                : "laser DI force cleared");
    }
    printf("[SMC_API] DI %s: pattern=0x%04X enable=%d%s\n",
           g_sim_mode ? "注入(sim)" : "强制(实机)", pattern, enable ? 1 : 0,
           g_sim_mode ? "" : " [物理互锁被旁路!]");
    return 0;
}

// Phase 1 (2026-11-23): 机械轴限位映射 sim 测试通道 (rpc_server → 本层 → sim_drive)
// @Thread-Safety: limit_input_packed 单原子打包 (word+valid 同样本), 见 sim_drive.h。
int SMC_InjectSimLimitInput(int slave_id, int valid, uint32_t word)
{
    if (!g_sim_mode)
        return -2;   /* 任务书一.4: 不新增实机可用的强制输入接口 */
    if (!overtravel_sim_input(slave_id, valid, word)) return 0;
    return sim_drive_inject_limit_input(slave_id, valid ? 1 : 0, word);
}

// Phase 1 (2026-11-23): 限位映射诊断查询 — 逐 轴×方向 走共用映射逻辑。
// 伺服来源取 sim 0x60FD；GL10 来源取实机 RT 输入快照。两种输入独立校验。
// @Thread-Safety: 配置表初始化后只读；GL10 输入字与时间戳成对原子发布。
int SMC_QueryLimitDiag(SmcLimitDiagEntry_t *out_entries)
{
    if (!out_entries) return -1;

    LimitSample_t gl_inputs[PS_ECAT_TOPO_MAX] = {0};
    if (g_sim_mode) overtravel_sim_snapshot(gl_inputs, PS_ECAT_TOPO_MAX);
    else gl10_snapshot(gl_inputs, PS_ECAT_TOPO_MAX);
    LimitSample_t samples[PS_ECAT_TOPO_MAX];
    int n_slaves = 0;
    for (int sid = 1; sid <= PS_ECAT_TOPO_MAX; sid++) {
        uint32_t w = 0;
        int v = 0;
        /* 伺服站 0x60FD: sim 取注入样本; 实机取 TxPDO 映射字 (字节 10-13),
         * 总线未进 OP 或已锁存故障则视为无效。 */
        if (axis_pdo_read_limit_input(sid, &w, &v) == 0) {
            if (!g_sim_mode &&
                (!inOP || atomic_load_explicit(&g_servo_bus_fault, memory_order_acquire)))
                v = 0;
            samples[sid - 1].word  = w;
            samples[sid - 1].valid = v;
            if (sid > n_slaves) n_slaves = sid;
        } else {
            samples[sid - 1].word  = 0;
            samples[sid - 1].valid = 0;   /* 站不在拓扑: 洞位样本无效 */
        }
    }

    /* limit_map_eval 形参退化为行指针 (*)[2]; runtime 表返回 (*)[AXIS_NUM][2]
     * 指向同一平铺块, 此处对齐类型 (gcc14 incompatible-pointer-types 严格化) */
    const LimitSrcCfg_t (*cfg)[2] = (const LimitSrcCfg_t (*)[2])limit_map_runtime();
    memset(out_entries, 0, sizeof(SmcLimitDiagEntry_t) * AXIS_NUM * 2);
    for (int i = 0; i < AXIS_NUM; i++) {
        for (int d = 0; d < 2; d++) {
            LimitDiag_t dg;
            int gl = limit_is_gl10(cfg[i][d].input);
            if (limit_map_eval(cfg, gl ? gl_inputs : samples,
                               gl ? PS_ECAT_TOPO_MAX : n_slaves, i, d, &dg) != 0)
                continue;   /* 非法表项不可能经档案路径出现; 防御留零 */
            SmcLimitDiagEntry_t *e = &out_entries[i * 2 + d];
            e->axis_letter = (uint8_t)g_axis[i].axis_name[0];
            e->dir         = (uint8_t)d;
            e->result      = (uint8_t)dg.result;
            e->input       = (uint8_t)dg.input;
            e->slave_id    = (uint16_t)dg.slave;
            e->flags       = (uint16_t)(dg.sample_valid ? 0x1 : 0x0);
            e->raw_word    = dg.raw_word;
        }
    }
    return 0;
}

// P1.5-1 (2026-09-14): 外围 AI 通道配置 (透传 periph_ai, 校验在其内部)
int SMC_ConfigPeriphAi(int slave_id, int byte_off, int stride, int count,
                       const double *fs)
{
    return periph_ai_config(slave_id, byte_off, stride, count, fs);
}

// P1.5-1: sim-only 传感器值注入
int SMC_InjectPeriphAi(int ch, double val)
{
    return periph_ai_inject(ch, val);
}

// P1.5-2 (2026-09-15): PLC 变量强制 (透传 plc_core)
int SMC_PlcForceVar(const char *name, double val, int on)
{
    return plc_core_force_var(name, val, on);
}

// P0-4a (2026-09-10): I/O 端子 PDO 布局配置 (选型适配)
// @Thread-Safety: init 阶段单写者 (hw 档案 apply / RPC 0x0075); RT HAL 只读。
int SMC_ConfigLaserPdoLayout(uint8_t di_off, uint8_t di_bytes,
                             uint8_t do_off, uint8_t do_bytes,
                             uint8_t ao_off, uint8_t ao_stride,
                             const uint8_t *reserved)
{
    if (di_bytes != 1 && di_bytes != 2) {
        printf("[SMC_API] ConfigLaserPdoLayout di_bytes=%d 非法 (1 或 2)\n", di_bytes);
        return -1;
    }
    if (do_bytes != 1 && do_bytes != 2) {
        printf("[SMC_API] ConfigLaserPdoLayout do_bytes=%d 非法 (1 或 2)\n", do_bytes);
        return -1;
    }
    if (ao_stride != 2 && ao_stride != 4) {
        printf("[SMC_API] ConfigLaserPdoLayout ao_stride=%d 非法 (2 或 4)\n", ao_stride);
        return -1;
    }
    if (di_off > 63 || do_off > 63 || ao_off > 63) {
        printf("[SMC_API] ConfigLaserPdoLayout byte_off > 63\n");
        return -1;
    }
    if (reserved != NULL && (reserved[0] != 0 || reserved[1] != 0)) {
        printf("[SMC_API] ConfigLaserPdoLayout reserved 必须 0\n");
        return -1;
    }
    g_laser_cfg.di_byte_off = di_off;
    g_laser_cfg.di_bytes    = di_bytes;
    g_laser_cfg.do_byte_off = do_off;
    g_laser_cfg.do_bytes    = do_bytes;
    g_laser_cfg.ao_byte_off = ao_off;
    g_laser_cfg.ao_stride   = ao_stride;
    printf("[SMC_API] 激光 PDO 布局: DI off=%d bytes=%d | DO off=%d bytes=%d | "
           "AO off=%d stride=%d\n", di_off, di_bytes, do_off, do_bytes, ao_off, ao_stride);
    return 0;
}

int SMC_ConfigLaserAOChannels(uint8_t ch_power, uint8_t ch_freq)
{
    g_laser_cfg.ch_ao_power = ch_power;
    g_laser_cfg.ch_ao_freq  = ch_freq;
    return 0;
}

int SMC_ConfigLaserRange(double power_max_w, double freq_max_hz, double power_min_w)
{
    if (power_max_w <= 0.0 || freq_max_hz <= 0.0 || power_min_w < 0.0) {
        printf("[SMC_API] ConfigLaserRange 量程越界 (power_max=%.1f freq_max=%.1f min=%.1f)\n",
               power_max_w, freq_max_hz, power_min_w);
        return -1;
    }
    g_laser_cfg.power_max_w = power_max_w;
    g_laser_cfg.freq_max_hz = freq_max_hz;
    g_laser_cfg.power_min_w = power_min_w;
    return 0;
}

// Phase B1: 功率-速度耦合配置
// @Thread-Safety: 主线程 init 阶段单写者; RT 线程只读 g_laser_cfg.coupling_mode/v_thresh
int SMC_ConfigLaserCoupling(int mode, double v_thresh_mm_s)
{
    if (mode != 0 && mode != 1) {
        printf("[SMC_API] ConfigLaserCoupling mode=%d 越界 (0 或 1)\n", mode);
        return -1;
    }
    if (v_thresh_mm_s < 0.0) {
        printf("[SMC_API] ConfigLaserCoupling v_thresh=%.2f 不能为负\n", v_thresh_mm_s);
        return -1;
    }
    atomic_store_explicit(&g_laser_cfg.coupling_mode, mode, memory_order_release);
    atomic_store_explicit(&g_laser_cfg.v_thresh_mm_s, v_thresh_mm_s, memory_order_release);
    return 0;
}

// P0-2 (2026-09-03): 辅助气压 AO 通道 + 量程
// @Context: Non-RealTime Background Thread (init 阶段, InitAndStart 前)
// @Thread-Safety: init 单写者; RT flush_pdos 只读
int SMC_ConfigLaserGas(uint8_t ch_ao_pressure, double pressure_max_bar)
{
    if (ch_ao_pressure > 3) {
        printf("[SMC_API] ConfigLaserGas 通道 %d 越界 (0-3)\n", ch_ao_pressure);
        return -1;
    }
    if (pressure_max_bar <= 0.0) {
        printf("[SMC_API] ConfigLaserGas 量程 %.2f bar 必须大于 0\n", pressure_max_bar);
        return -1;
    }
    g_laser_cfg.ch_ao_pressure  = ch_ao_pressure;
    g_laser_cfg.pressure_max_bar = pressure_max_bar;
    printf("[SMC_API] 激光气压 AO: ch=%d, 量程 %.2f bar\n",
           ch_ao_pressure, pressure_max_bar);
    return 0;
}

// P1-5 (2026-09-03): 微连接段功率系数
// @Thread-Safety: atomic store, 多写者 (M77/RPC/OPC UA); RT 经段级快照读
int SMC_ConfigLaserMicroJoint(double mj_ratio)
{
    if (mj_ratio <= 0.0 || mj_ratio > 1.0) {
        printf("[SMC_API] ConfigLaserMicroJoint ratio=%.3f 越界 (0,1]\n", mj_ratio);
        return -1;
    }
    atomic_store_explicit(&g_laser_cfg.mj_ratio, mj_ratio, memory_order_release);
    return 0;
}

// P1-4 (2026-09-03): 渐进穿孔台阶表
// @Thread-Safety: init 阶段单写者 (与 couple_table 同模式); RT 只读
int SMC_ConfigLaserPierceTable(const LaserPierceStep_t *steps, int count)
{
    if (!steps || count < 1 || count > LASER_PIERCE_TABLE_MAX) {
        printf("[SMC_API] ConfigLaserPierceTable count=%d 越界 (1-%d)\n",
               count, LASER_PIERCE_TABLE_MAX);
        return -1;
    }
    for (int i = 0; i < count; i++) {
        if (steps[i].power_w < 0.0 || steps[i].freq_hz < 0.0 || steps[i].dwell_ms < 1) {
            printf("[SMC_API] ConfigLaserPierceTable 第 %d 级非法 "
                   "(P=%.1fW F=%.1fHz T=%dms)\n", i,
                   steps[i].power_w, steps[i].freq_hz, steps[i].dwell_ms);
            return -1;
        }
    }
    memcpy(g_laser_cfg.pierce_table, steps, sizeof(LaserPierceStep_t) * count);
    g_laser_cfg.pierce_table_len = count;
    printf("[SMC_API] 渐进穿孔表: %d 级已配置\n", count);
    return 0;
}

// Phase B1: 配置功率-速度耦合表
// 约束: count ∈ [1, LASER_COUPLE_TABLE_MAX], v_mm_s 单调不减, ratio ∈ [0,1]
int SMC_ConfigLaserCoupleTable(const LaserCouplePoint_t *points, int count)
{
    if (points == NULL || count < 1 || count > LASER_COUPLE_TABLE_MAX) {
        printf("[SMC_API] ConfigLaserCoupleTable 参数越界 (count=%d, max=%d)\n",
               count, LASER_COUPLE_TABLE_MAX);
        return -1;
    }
    // 校验单调不减 + ratio 范围
    for (int i = 0; i < count; i++) {
        if (points[i].ratio < 0.0 || points[i].ratio > 1.0) {
            printf("[SMC_API] ConfigLaserCoupleTable 点 %d ratio=%.3f 越界 [0,1]\n",
                   i, points[i].ratio);
            return -1;
        }
        if (i > 0 && points[i].v_mm_s < points[i-1].v_mm_s - 1e-6) {
            printf("[SMC_API] ConfigLaserCoupleTable v_mm_s 必须单调不减 (点 %d %.2f < 点 %d %.2f)\n",
                   i, points[i].v_mm_s, i-1, points[i-1].v_mm_s);
            return -1;
        }
    }
    for (int i = 0; i < count; i++) {
        g_laser_cfg.couple_table[i] = points[i];
    }
    g_laser_cfg.couple_table_len = count;
    return 0;
}

// ================== P0-3: Safe Z Lift ==================
// @Context: Non-RealTime (init 阶段, SMC_InitAndStart 之前调)
// @Thread-Safety: g_safe_lift_cfg 是 init 阶段单写者, RT 线程启动后只读
// 设计: 配置时一次性解析 z_letter → z_axis_idx, RT 路径零字符串操作
int SMC_ConfigSafeLiftZ(char z_letter, double safe_z_mm,
                        double lift_speed_mm_s, int auto_on_alarm)
{
    int idx = axis_lookup(z_letter);
    if (idx < 0) {
        printf("[SMC_API] ConfigSafeLiftZ 轴 '%c' 未配置\n",
               toupper((unsigned char)z_letter));
        return -1;
    }
    if (!smc_motion_standstill()) {
        printf("[SMC_API] ConfigSafeLiftZ 机器运动中 (程序/点动/手轮/回零/抬升), 禁止修改\n");
        return -1;
    }
    // 旋转轴 (axis_type=1) 抬升语义无效, 拒绝
    if (g_axis[idx].axis_type != 0) {
        printf("[SMC_API] ConfigSafeLiftZ %s 是旋转轴, 仅线性 Z 轴合法\n",
               g_axis[idx].axis_name);
        return -1;
    }
    // NaN 会越过 "> 0" 与 "超软限位" 两个判定成为抬升目标, 须显式拦下
    if (!isfinite(lift_speed_mm_s) || !(lift_speed_mm_s > 0.0) || !isfinite(safe_z_mm)) {
        printf("[SMC_API] ConfigSafeLiftZ lift_speed=%.6g 须为有限正数, safe_z=%.6g 须为有限值\n",
               lift_speed_mm_s, safe_z_mm);
        return -1;
    }
    // safe_z 超软限位正限: 拒绝 + 报警事件 (event 0x0044)
    if (g_axis[idx].enable_soft_limit && safe_z_mm > axis_upper(&g_axis[idx])) {
        printf("[SMC_API] ConfigSafeLiftZ safe_z=%.2f 超过 Z 软限位正限 %.2f\n",
               safe_z_mm, axis_upper(&g_axis[idx]));
        EventLogger_Push(SEVERITY_ALARM, SOURCE_MANUAL, 0x0044,
                         (int32_t)(safe_z_mm * 100),
                         "safe_lift config rejected (over soft limit)");
        return -2;
    }
    if (auto_on_alarm != 0 && auto_on_alarm != 1) {
        printf("[SMC_API] ConfigSafeLiftZ auto_on_alarm=%d 必须 0 或 1\n",
               auto_on_alarm);
        return -1;
    }

    g_safe_lift_cfg.z_axis_idx      = idx;
    g_safe_lift_cfg.safe_z_target_mm = safe_z_mm;
    g_safe_lift_cfg.lift_speed_mm_s  = lift_speed_mm_s;
    g_safe_lift_cfg.auto_on_alarm    = auto_on_alarm;
    __sync_synchronize();
    g_safe_lift_cfg.enabled          = 1;  // 最后置 1, RT 看到时其他字段已就绪

    printf("[SMC_API] SafeLift 配置: z=%s, target=%.2f mm, speed=%.1f mm/s, auto_on_alarm=%d\n",
           g_axis[idx].axis_name, safe_z_mm, lift_speed_mm_s, auto_on_alarm);
    param_store_notify_safelift(safe_z_mm, lift_speed_mm_s, auto_on_alarm);
    return 0;
}

// @Context: Non-RealTime (HMI/CAM 通过 RPC 调用)
// @Thread-Safety: 仅 atomic_store 1 个标志位, RT 在 cycle 头 atomic_load 后清
// Idempotent: PENDING/RUNNING/DONE 中再调为 no-op, 返回 0
int SMC_SafeLiftZ(void)
{
    if (overtravel_locked()) return -1;
    /* 参考点 (2026-12-03): SafeZ 是 G53 值, Z 未建立参考时抬升目标无意义 → 拒绝 */
    if (g_safe_lift_cfg.z_axis_idx >= 0
        && atomic_load_explicit(&g_axis[g_safe_lift_cfg.z_axis_idx].referenced,
                                memory_order_acquire) == 0) {
        smc_reject_unreferenced(g_safe_lift_cfg.z_axis_idx,
                                "safe lift rejected: Z not referenced");
        return -1;
    }
    /* 手轮模拟会话中拒绝 (2026-12-08): 抬升会改写指令位置, 与沿程序路径走的手轮历史冲突 */
    if (g_parser_ctrl.hw_verify) {
        printf("[SMC_API] SafeLiftZ: 手轮模拟进行中, 拒绝\n");
        return -1;
    }
    if (!g_safe_lift_cfg.enabled) {
        printf("[SMC_API] SafeLiftZ 未配置, 调 SMC_ConfigSafeLiftZ 先\n");
        return -1;
    }
    atomic_store_explicit(&g_interpolator.safe_lift_pending_req, 1,
                          memory_order_release);
    return 0;
}

// @Context: Non-RealTime
// 仅 PENDING/DONE 可取消, RUNNING 拒绝 (避免 Z 卡在工件与安全高度之间)
// 返回: 0=已提交取消, -1=未配置或正在抬升拒绝
int SMC_CancelSafeLiftZ(void)
{
    if (!g_safe_lift_cfg.enabled) return -1;
    int st = g_interpolator.safe_lift_state;
    if (st == 2) {
        // RUNNING: 拒绝, 避免撞刀
        return -1;
    }
    atomic_store_explicit(&g_interpolator.safe_lift_cancel_req, 1,
                          memory_order_release);
    return 0;
}

// @Context: Non-RealTime (HMI 用, 60Hz 安全)
// @Thread-Safety: int/double 对齐天然原子; acquire 显式 happens-before 标注
int SMC_GetSafeLiftState(int *out_state, double *out_progress_mm)
{
    if (!g_safe_lift_cfg.enabled) {
        if (out_state)       *out_state       = 0;
        if (out_progress_mm) *out_progress_mm = 0.0;
        return -1;
    }
    int st = g_interpolator.safe_lift_state;
    if (out_state) *out_state = st;
    if (out_progress_mm) {
        int z = g_safe_lift_cfg.z_axis_idx;
        if (st == 2 || st == 3) {
            *out_progress_mm = g_axis[z].current_cmd_pos
                               - g_interpolator.safe_lift_start_z;
        } else {
            *out_progress_mm = 0.0;
        }
    }
    return 0;
}

// ================== P0-1 Homing: 工业级回零 ==================
// @Context: Non-RealTime (init 阶段, SMC_InitAndStart 之前调)
int SMC_ConfigHoming(char axis_letter, int method, double search_speed,
                     double creep_speed, int direction, int timeout_ms)
{
    int idx = axis_lookup(axis_letter);
    if (idx < 0) {
        printf("[SMC_API] ConfigHoming 轴 '%c' 未配置\n",
               toupper((unsigned char)axis_letter));
        return -1;
    }
    if (!smc_motion_standstill()) {
        printf("[SMC_API] ConfigHoming 机器运动中 (程序/点动/手轮/回零/抬升), 禁止修改\n");
        return -1;
    }
    // v1 仅支持 method 35; method 1-19 需硬件 home switch (未接入)
    if (method != 35) {
        printf("[SMC_API] ConfigHoming method=%d v1 不支持 (仅 35; 1-19 需 home switch)\n",
               method);
        EventLogger_Push(SEVERITY_WARN, SOURCE_DRIVE, 0x0009, method,
                         "homing method not supported in v1");
        return -3;
    }
    if (direction != 1 && direction != -1) {
        printf("[SMC_API] ConfigHoming direction=%d 必须 +1 或 -1\n", direction);
        return -1;
    }
    if (timeout_ms < 1000 || timeout_ms > 60000) {
        printf("[SMC_API] ConfigHoming timeout_ms=%d 越界 [1000, 60000]\n", timeout_ms);
        return -1;
    }
    // v1.5: search_speed 语义激活 — m35 回零速度 (>0 固定 mm/s; 0 = RT 用轴 max_speed)
    if (!isfinite(search_speed) || search_speed < 0.0) {
        printf("[SMC_API] ConfigHoming search_speed=%.6g 非法 (须为有限值且 >= 0; 0=轴 max_speed)\n",
               search_speed);
        return -1;
    }
    // m35 回零运动块直接用该固定速度且不受 max_speed 钳制 (判据同 SMC_ConfigHomingParams)。
    // 上电档案路径 (kernel_init_hw) 与 RPC 0x005B 都经此处, 此前只有运行期接口校验。
    if (search_speed > 0.0 && search_speed > g_axis[idx].max_speed) {
        printf("[SMC_API] ConfigHoming %s: search_speed=%.2f 超过轴最大速度 %.2f mm/s\n",
               g_axis[idx].axis_name, search_speed, g_axis[idx].max_speed);
        return -1;
    }

    HomingAxisCfg_t *cfg = &g_homing_cfg.axis[idx];
    cfg->enabled            = 1;
    cfg->method             = method;
    cfg->search_speed_mm_s  = search_speed;
    cfg->creep_speed_mm_s   = (creep_speed > 0.0) ? creep_speed : 1.0;
    cfg->direction          = direction;
    cfg->timeout_ms         = timeout_ms;
    cfg->home_switch_pdo_bit = -1;  // v2 用
    // 初始化偏差检查，硬件档案随后设置上限。
    cfg->gantry_align_tol_pulse  = 0;
    cfg->gantry_align_timeout_ms = 3000;

    printf("[SMC_API] ConfigHoming %s: method=%d, timeout=%d ms\n",
           g_axis[idx].axis_name, method, timeout_ms);
    param_store_notify_homing(axis_letter, method, search_speed, timeout_ms, direction);
    return 0;
}

// 双驱使能和回零前的偏差检查，保留旧接口。
int SMC_ConfigGantryAlign(char axis_letter, int32_t tol_pulse, int timeout_ms)
{
    int idx = axis_lookup(axis_letter);
    if (idx < 0) {
        printf("[SMC_API] ConfigGantryAlign 轴 '%c' 未配置\n",
               toupper((unsigned char)axis_letter));
        return -1;
    }
    if (!smc_motion_standstill()) {
        printf("[SMC_API] ConfigGantryAlign 机器运动中 (程序/点动/手轮/回零/抬升), 禁止修改\n");
        return -1;
    }
    if (g_axis[idx].slave_count < 2) {
        printf("[SMC_API] ConfigGantryAlign %s 非双驱轴 (slave_count=%d)\n",
               g_axis[idx].axis_name, g_axis[idx].slave_count);
        return -1;
    }
    if (tol_pulse < 0) {
        printf("[SMC_API] ConfigGantryAlign tol_pulse=%d 必须 >=0\n", tol_pulse);
        return -1;
    }
    if (timeout_ms < 500 || timeout_ms > 30000) {
        printf("[SMC_API] ConfigGantryAlign timeout_ms=%d 越界 [500, 30000]\n", timeout_ms);
        return -1;
    }
    HomingAxisCfg_t *cfg = &g_homing_cfg.axis[idx];
    cfg->gantry_align_tol_pulse  = tol_pulse;
    cfg->gantry_align_timeout_ms = timeout_ms;

    printf("[SMC_API] ConfigGantryAlign %s: tol=%d pulse, timeout=%d ms\n",
           g_axis[idx].axis_name, tol_pulse, timeout_ms);
    param_store_notify_gantry_align(axis_letter, tol_pulse, timeout_ms);
    return 0;
}

int SMC_ConfigHomingAll(const char *order_letters)
{
    // v1 wrapper: 不改 auto_on_init (保持现状, 默认 0)
    return SMC_ConfigHomingAllEx(order_letters,
                                  g_homing_cfg.auto_on_init);
}

// B4 (2026-07-23): v2 wrapper, 加 auto_on_init 参数
// auto_on_init: 0=不自动回零 (v1 默认), 1=SMC_InitAndStart 末尾自动调 axis_homing_multi
//   注: auto_on_init 仅在 SMC_InitAndStart 时检查, 此后修改无效 (与 enabled 同语义)
int SMC_ConfigHomingAllEx(const char *order_letters, int auto_on_init)
{
    if (order_letters == NULL || order_letters[0] == '\0') {
        printf("[SMC_API] ConfigHomingAllEx order_letters 为空\n");
        return -1;
    }
    if (!smc_motion_standstill()) {
        printf("[SMC_API] ConfigHomingAllEx 机器运动中 (程序/点动/手轮/回零/抬升), 禁止修改\n");
        return -1;
    }
    if (auto_on_init != 0 && auto_on_init != 1) {
        printf("[SMC_API] ConfigHomingAllEx auto_on_init=%d 必须 0 或 1\n", auto_on_init);
        return -1;
    }

    /* 2026-12-06: 先校验全部轴字母再改运行值 — 此前遇到未知轴才返回, 那时 order_count
     * 已清零, 运行时回零顺序被截断而档案未更新。超出 AXIS_NUM 的字母仍按原语义忽略。 */
    int order_idx[AXIS_NUM];
    int order_count = 0;
    for (int i = 0; order_letters[i] != '\0' && order_count < AXIS_NUM; i++) {
        int idx = axis_lookup(order_letters[i]);
        if (idx < 0) {
            printf("[SMC_API] ConfigHomingAllEx 轴 '%c' 未配置\n",
                   toupper((unsigned char)order_letters[i]));
            return -2;
        }
        order_idx[order_count++] = idx;
    }

    g_homing_cfg.order_count = 0;
    for (int i = 0; i < order_count; i++) {
        int idx = order_idx[i];
        // 默认每轴 method 35, timeout 10000, direction +1
        if (!g_homing_cfg.axis[idx].enabled) {
            HomingAxisCfg_t *cfg = &g_homing_cfg.axis[idx];
            cfg->enabled            = 1;
            cfg->method             = 35;
            /* 默认 10 mm/s, 但不得超过该轴 max_speed (m35 运动块不钳制) */
            cfg->search_speed_mm_s  = (g_axis[idx].max_speed > 0.0 && g_axis[idx].max_speed < 10.0)
                                    ? g_axis[idx].max_speed : 10.0;
            cfg->creep_speed_mm_s   = 1.0;
            cfg->direction          = 1;
            cfg->timeout_ms         = 10000;
            cfg->home_switch_pdo_bit = -1;
        }
        g_homing_cfg.order[g_homing_cfg.order_count++] = idx;
    }

    g_homing_cfg.auto_on_init = auto_on_init;

    __sync_synchronize();
    g_homing_cfg.enabled = 1;
    printf("[SMC_API] ConfigHomingAllEx: %d 轴顺序回零, auto_on_init=%d\n",
           g_homing_cfg.order_count, auto_on_init);
    param_store_notify_homing_all(order_letters, auto_on_init);
    return 0;
}

// 2026-12-06: 运行期按字段更新单轴回零参数 (OPC UA CNC.Config.SetHoming, 契约 §18.2)。
// 与 SMC_ConfigHoming 的区别: 只写与当前运行值不同的字段, 不碰 creep_speed /
// home_switch_pdo_bit / gantry_align_*。上电时 SMC_ConfigGantryAlign 排在回零配置之后
// (machine_start.c), 运行期整组重写会清掉双驱轴的预对中容差。
// RT 的 m35 回零运动块直接读 search_speed_mm_s 且不受 max_speed 钳制, 故回零 (及点动 /
// 抬升 / 手轮) 进行中拒绝, 固定速度不得超该轴 max_speed。
// @Context: Non-RealTime Background Thread (OPC UA server / RPC handler)
// @Safe: Math functions, blocking, and I/O are allowed.
// @Thread-Safety: 写 g_homing_cfg.axis[idx]; Non-RT 配置路径单写者, RT 只读这些字段。
// 返回: 0=ok, -1=轴未配置/参数非法/运行中/回零进行中, -3=method 不支持
int SMC_ConfigHomingParams(char axis_letter, int method, double search_speed,
                           int direction, int timeout_ms)
{
    int idx = axis_lookup(axis_letter);
    if (idx < 0) {
        printf("[SMC_API] ConfigHomingParams 轴 '%c' 未配置\n",
               toupper((unsigned char)axis_letter));
        return -1;
    }
    if (g_parser_ctrl.is_running || !is_trajectory_finished()) {
        printf("[SMC_API] ConfigHomingParams 系统运行中, 禁止修改\n");
        return -1;
    }
    if (!smc_motion_standstill()) {
        printf("[SMC_API] ConfigHomingParams 回零/点动/抬升/手轮进行中, 禁止修改\n");
        return -1;
    }
    if (method != 35) {
        printf("[SMC_API] ConfigHomingParams method=%d 不支持 (仅 35)\n", method);
        return -3;
    }
    if (direction != 1 && direction != -1) {
        printf("[SMC_API] ConfigHomingParams direction=%d 必须 +1 或 -1\n", direction);
        return -1;
    }
    if (timeout_ms < 1000 || timeout_ms > 60000) {
        printf("[SMC_API] ConfigHomingParams timeout_ms=%d 越界 [1000, 60000]\n", timeout_ms);
        return -1;
    }
    if (!isfinite(search_speed) || search_speed < 0.0) {
        printf("[SMC_API] ConfigHomingParams search_speed=%.2f 非法 (>=0, 0=轴 max_speed)\n",
               search_speed);
        return -1;
    }
    if (search_speed > 0.0 && search_speed > g_axis[idx].max_speed) {
        printf("[SMC_API] ConfigHomingParams %s: search_speed=%.2f 超过轴最大速度 %.2f mm/s\n",
               g_axis[idx].axis_name, search_speed, g_axis[idx].max_speed);
        return -1;
    }

    HomingAxisCfg_t *cfg = &g_homing_cfg.axis[idx];
    if (!cfg->enabled) {
        /* 与 SMC_ConfigHomingAllEx 的未启用轴默认值一致; gantry_align_* 保持原值 */
        cfg->method             = 35;
        cfg->search_speed_mm_s  = 10.0;
        cfg->creep_speed_mm_s   = 1.0;
        cfg->direction          = 1;
        cfg->timeout_ms         = 10000;
        cfg->home_switch_pdo_bit = -1;
    }
    cfg->enabled = 1;
    if (cfg->method != method)             cfg->method = method;
    if (cfg->search_speed_mm_s != search_speed) cfg->search_speed_mm_s = search_speed;
    if (cfg->direction != direction)       cfg->direction = direction;
    if (cfg->timeout_ms != timeout_ms)     cfg->timeout_ms = timeout_ms;

    printf("[SMC_API] ConfigHomingParams %s: method=%d v=%.2f mm/s dir=%d timeout=%d ms\n",
           g_axis[idx].axis_name, method, search_speed, direction, timeout_ms);
    param_store_notify_homing(axis_letter, method, search_speed, timeout_ms, direction);
    return 0;
}

// 2026-12-06: 回零参数读回 (契约 §18.1 Home* 节点的数据源; 读运行值)。不需要的出参传 NULL。
// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
// @Thread-Safety: 读 g_homing_cfg; 与 SMC_ConfigHoming* 同为 Non-RT 路径。
// 返回: 0=ok, -1=轴未配置
int SMC_GetHomingConfig(char axis_letter, int *enabled, int *method,
                        double *search_speed_mm_s, int *direction, int *timeout_ms)
{
    int idx = axis_lookup(axis_letter);
    if (idx < 0) return -1;
    const HomingAxisCfg_t *cfg = &g_homing_cfg.axis[idx];
    if (enabled)           *enabled = cfg->enabled;
    if (method)            *method = cfg->method;
    if (search_speed_mm_s) *search_speed_mm_s = cfg->search_speed_mm_s;
    if (direction)         *direction = cfg->direction;
    if (timeout_ms)        *timeout_ms = cfg->timeout_ms;
    return 0;
}

// 2026-12-06: 回零顺序与上电自动回零开关读回 (契约 §18.1 HomingOrder / HomingAutoOnInit)。
// order_letters 至少 order_size 字节; 未配置回零 (order_count==0) 时输出空串。
// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
// @Thread-Safety: 读 g_homing_cfg; 与 SMC_ConfigHomingAllEx 同为 Non-RT 路径。
// 返回: 顺序中的轴数 (>=0); -1=参数非法或缓冲区不足 (此时输出空串)
int SMC_GetHomingAllConfig(char *order_letters, int order_size, int *auto_on_init)
{
    if (!order_letters || order_size <= 0) return -1;
    order_letters[0] = '\0';
    int n = g_homing_cfg.order_count;
    if (n < 0) n = 0;
    if (n > AXIS_NUM) n = AXIS_NUM;
    if (order_size < n + 1) return -1;
    for (int i = 0; i < n; i++) {
        int idx = g_homing_cfg.order[i];
        order_letters[i] = (idx >= 0 && idx < AXIS_NUM) ? g_axis[idx].axis_name[0] : '?';
    }
    order_letters[n] = '\0';
    if (auto_on_init) *auto_on_init = g_homing_cfg.auto_on_init;
    return n;
}

// 内部 helper: 互斥检查 (SafeLift / Homing / JOG / MPG 四者)
static int homing_mutex_ok(void)
{
    if (g_interpolator.safe_lift_state != 0) return 0;
    if (atomic_load_explicit(&g_interpolator.jog_active_req, memory_order_acquire) != 0) return 0;
    if (g_interpolator.mpg_active) return 0;
    return 1;
}

// v2 (2026-07-20): 首周期锚定检查. 防止 Non-RT (SMC_HomeAxis/HomeAll) 在 RT 首周期
// 锚定完成前抢跑 - 否则会读到 home_offset=0 + homing_shift=0 的旧值, homing 重新锚定时
// homing_shift = cur_pulse - 0 = cur_pulse (而非 cur_pulse - home_offset), 错位.
// acquire 读 home_offset_anchored, RT 端 release 写保证 home_offset/homing_shift 已就绪.
static int axis_anchored_ok(void)
{
    for (int i = 0; i < AXIS_NUM; i++) {
        if (g_axis[i].slave_count > 0
            && atomic_load_explicit(&g_axis[i].home_offset_anchored,
                                    memory_order_acquire) == 0) {
            return 0;
        }
    }
    return 1;
}

// ================== P0-1 fix: RPC homing worker ==================
// @Context: Non-RealTime worker thread
// 背景: SMC_HomeAxis/HomeAll 仅能设 pending_req (RT 消费 -> PENDING -> RUNNING),
//       但 RUNNING(2) 的实际 SDO/轮询/DONE 收尾必须在 Non-RT 由 axis_homing 完成.
//       G28 parser 路径由 parser_thread 充当此 worker; RPC 路径原本【缺】worker,
//       导致 homing 永久卡在 RUNNING(2) + time_scale=0 -> 机床 DoS.
// 方案: RPC 触发时 spawn 一个 detached worker 调 axis_homing_multi (单轴 count=1),
//       统一走 "RT 协同 PENDING->RUNNING + fresh 延迟 + axis_homing 收尾" 路径.
static pthread_t g_homing_worker_tid;
static _Atomic int g_homing_worker_busy = 0;   // 1=worker 运行中 (防重入)
static int         g_homing_worker_order[AXIS_NUM];
static int         g_homing_worker_count = 0;

static void *homing_worker_fn(void *arg)
{
    (void)arg;
    // axis_homing_multi 内部逐轴驱动 pending_req + 等 RT RUNNING + axis_homing 收尾,
    // 全部成功后恢复 time_scale; 任一轴 FAULT 则 all-or-nothing 回滚.
    axis_homing_multi(g_homing_worker_order, g_homing_worker_count, SOURCE_MANUAL);
    atomic_store_explicit(&g_homing_worker_busy, 0, memory_order_release);
    return NULL;
}

// 启动 homing worker. order/count 拷入静态缓冲 (worker 生命周期内有效).
// 返回 0=已 spawn, -1=上一个 worker 未结束 (拒绝重入).
static int spawn_homing_worker(const int *order, int count)
{
    if (count <= 0 || count > AXIS_NUM) return -1;
    int expected = 0;
    if (!atomic_compare_exchange_strong_explicit(&g_homing_worker_busy, &expected, 1,
                                                 memory_order_acq_rel,
                                                 memory_order_acquire)) {
        printf("[SMC_API] homing worker 忙, 拒绝重入\n");
        return -1;
    }
    for (int i = 0; i < count; i++) g_homing_worker_order[i] = order[i];
    g_homing_worker_count = count;
    if (pthread_create(&g_homing_worker_tid, NULL, homing_worker_fn, NULL) != 0) {
        atomic_store_explicit(&g_homing_worker_busy, 0, memory_order_release);
        printf("[SMC_API] homing worker pthread_create 失败\n");
        return -1;
    }
    pthread_detach(g_homing_worker_tid);
    return 0;
}

// 参考点 (2026-12-03): 回零前置检查 — 待回零轴已建立参考, 且回零目标 (当前 WCS 逻辑零点的
// G53 投影) 在该轴软限位内 (m35 运动块自身不查软限位)。三个 RPC 入口同步调用 (立即返回失败);
// axis_homing_multi 入口另有同样的检查兜底 (G28 / auto_on_init 路径)。
// 返回 0=通过; -1=未建立参考 (0x004C) 或目标越界 (0x0024)
static int homing_precheck(int idx)
{
    if (idx < 0 || idx >= AXIS_NUM) return -1;
    if (!axis_pair_aligned(idx)) {
        EventLogger_Push(SEVERITY_ALARM,SOURCE_DRIVE,0x0057,idx,"gantry skew: homing rejected");
        return -1;
    }
    if (g_axis[idx].slave_count > 0
        && atomic_load_explicit(&g_axis[idx].referenced, memory_order_acquire) == 0) {
        smc_reject_unreferenced(idx, "homing rejected: axis not referenced");
        return -1;
    }
    if (axis_sl_active(&g_axis[idx])) {
        double tgt = (g_coord_mgr.current_coord == COORD_G53) ? 0.0
            : g_coord_mgr.work_offsets[g_coord_mgr.current_coord - 1][idx];
        if (tgt > axis_upper(&g_axis[idx]) || tgt < axis_lower(&g_axis[idx])) {
            printf("[SMC_API] Homing %s: 目标 %.3f 超软限位 [%.2f, %.2f], 拒绝\n",
                   g_axis[idx].axis_name, tgt, axis_lower(&g_axis[idx]), axis_upper(&g_axis[idx]));
            EventLogger_Push(SEVERITY_WARN, SOURCE_MANUAL, 0x0024, idx,
                             "homing target outside soft limit");
            return -1;
        }
    }
    return 0;
}

int SMC_HomeAxis(char axis_letter)
{
    if (overtravel_locked()) return -1;
    if (!g_homing_cfg.enabled) {
        printf("[SMC_API] HomeAxis 未配置, 调 SMC_ConfigHomingAll 先\n");
        return -1;
    }
    int idx = axis_lookup(axis_letter);
    if (idx < 0 || !g_homing_cfg.axis[idx].enabled) {
        printf("[SMC_API] HomeAxis 轴 '%c' 未配置回零\n",
               toupper((unsigned char)axis_letter));
        return -1;
    }
    // 伺服门控 (2026-11-27 逐轴): 仅要求回零轴就绪
    if (!SMC_IsServoAxisReady(idx)) {
        smc_reject_servo(idx, "homing rejected: axis servo not ready");
        return -3;
    }
    /* 参考点 (2026-12-03): 轴未建立参考 / 回零目标越界 → 同步拒绝 */
    if (homing_precheck(idx)) return -1;
    if (g_parser_ctrl.is_running || !is_trajectory_finished()) {
        printf("[SMC_API] HomeAxis 系统运行中, 先 Abort\n");
        return -1;
    }
    if (!homing_mutex_ok()) {
        printf("[SMC_API] HomeAxis 与 SafeLift/JOG 冲突\n");
        return -1;
    }
    // v2 (2026-07-20): 防 Non-RT 抢跑 - 等首周期锚定完成, 否则拒绝.
    if (!axis_anchored_ok()) {
        printf("[SMC_API] HomeAxis 等待 RT 首周期锚定完成\n");
        return -1;
    }

    g_interpolator.homing_source        = SOURCE_MANUAL;
    g_interpolator.homing_method_in_use = g_homing_cfg.axis[idx].method;
    // P0-1 fix: spawn Non-RT worker 执行实际回零 (axis_homing_multi 内部会设
    //   pending_req 让 RT 协同 + axis_homing 收尾). 不再仅设 pending_req 后返回,
    //   否则无 worker -> 永久卡 RUNNING(2).
    int one[1] = { idx };
    if (spawn_homing_worker(one, 1) != 0) {
        printf("[SMC_API] HomeAxis worker 启动失败\n");
        return -1;
    }
    return 0;
}

int SMC_HomeAll(void)
{
    if (overtravel_locked()) return -1;
    if (!g_homing_cfg.enabled || g_homing_cfg.order_count == 0) {
        printf("[SMC_API] HomeAll 未配置, 调 SMC_ConfigHomingAll 先\n");
        return -1;
    }
    // 伺服门控 (2026-11-27): Home.All 是全轴动作, 要求全部已配置轴就绪
    if (!g_all_axis_op_ready) {
        smc_reject_servo(-1, "homing rejected: servo not all ready");
        return -3;
    }
    /* 参考点 (2026-12-03): 任一已配置轴未建立参考 → 拒绝; 逐轴查回零目标 (同步拒绝) */
    if (!axis_all_referenced()) {
        smc_reject_unreferenced(-1, "homing rejected: axis not referenced");
        return -1;
    }
    for (int k = 0; k < g_homing_cfg.order_count; k++)
        if (homing_precheck(g_homing_cfg.order[k])) return -1;
    if (g_parser_ctrl.is_running || !is_trajectory_finished()) {
        printf("[SMC_API] HomeAll 系统运行中, 先 Abort\n");
        return -1;
    }
    if (!homing_mutex_ok()) {
        printf("[SMC_API] HomeAll 与 SafeLift/JOG 冲突\n");
        return -1;
    }
    // v2 (2026-07-20): 防 Non-RT 抢跑 - 等首周期锚定完成, 否则拒绝.
    if (!axis_anchored_ok()) {
        printf("[SMC_API] HomeAll 等待 RT 首周期锚定完成\n");
        return -1;
    }

    g_interpolator.homing_source        = SOURCE_MANUAL;
    g_interpolator.homing_method_in_use = 35;
    // P0-1 fix: spawn Non-RT worker 按配置 order 顺序回零 (all-or-nothing 回滚在
    //   axis_homing_multi 内). 原仅设 pending_req -> 无 worker -> 永久卡 RUNNING(2).
    if (spawn_homing_worker(g_homing_cfg.order, g_homing_cfg.order_count) != 0) {
        printf("[SMC_API] HomeAll worker 启动失败\n");
        return -1;
    }
    return 0;
}

// @Context: Non-RealTime (HMI/CAM 通过 RPC/OPC UA 调用)
// 子集回零: 按传入字母序串行回零 (如 "BC" = 旋转回零)。与 HomeAll 同一
// worker 机制 (all-or-nothing 回滚), 仅轴集合/顺序不同。任一字母未配置
// 回零 → 整体拒绝 (与 HomeAll 的 all-or-nothing 语义一致, 防半途误解)。
int SMC_HomeOrder(const char *axis_letters)
{
    if (overtravel_locked()) return -1;
    if (!g_homing_cfg.enabled) {
        printf("[SMC_API] HomeOrder 未配置, 调 SMC_ConfigHomingAll 先\n");
        return -1;
    }
    if (!axis_letters || axis_letters[0] == '\0') {
        printf("[SMC_API] HomeOrder 空轴列表\n");
        return -1;
    }

    int order[AXIS_NUM];
    int count = 0;
    for (const char *p = axis_letters; *p != '\0'; p++) {
        int idx = axis_lookup(*p);
        if (idx < 0 || !g_homing_cfg.axis[idx].enabled) {
            printf("[SMC_API] HomeOrder 轴 '%c' 未配置回零\n",
                   toupper((unsigned char)*p));
            return -1;
        }
        int dup = 0;
        for (int k = 0; k < count; k++)
            if (order[k] == idx) { dup = 1; break; }
        if (dup) continue;
        order[count++] = idx;
        if (count >= AXIS_NUM) break;
    }
    if (count == 0) {
        printf("[SMC_API] HomeOrder 无有效轴\n");
        return -1;
    }
    // 伺服门控 (2026-11-27 逐轴): 只要求参与回零的轴就绪
    for (int k = 0; k < count; k++) {
        if (!SMC_IsServoAxisReady(order[k])) {
            smc_reject_servo(order[k], "homing rejected: axis servo not ready");
            return -3;
        }
        if (homing_precheck(order[k])) return -1;
    }

    if (g_parser_ctrl.is_running || !is_trajectory_finished()) {
        printf("[SMC_API] HomeOrder 系统运行中, 先 Abort\n");
        return -1;
    }
    if (!homing_mutex_ok()) {
        printf("[SMC_API] HomeOrder 与 SafeLift/JOG 冲突\n");
        return -1;
    }
    if (!axis_anchored_ok()) {
        printf("[SMC_API] HomeOrder 等待 RT 首周期锚定完成\n");
        return -1;
    }

    g_interpolator.homing_source        = SOURCE_MANUAL;
    g_interpolator.homing_method_in_use = 35;
    if (spawn_homing_worker(order, count) != 0) {
        printf("[SMC_API] HomeOrder worker 启动失败 (上一次回零未结束?)\n");
        return -1;
    }
    return 0;
}

// v1.5 (2026-08-28): 当前位置设为原点 — main 时代 api_set_zero 语义 (WCS 偏置)。
// 把当前激活工件坐标系 (G54..G59; G53 拒绝) 的零点定义在当前物理位置:
//   work_offsets[wcs][axis] = 当前 G53 坐标 → 该点逻辑坐标变 0。
// 纯 WCS 表写入 (RT 不读 work_offsets, 逻辑坐标走段快照 active_offset),
// 无 homing_shift/PDO 参与, 无撕裂窗口。设原点后回零 (m35) 物理回到这里。
// axis_letter: 单轴字母 或 SMC_AXIS_ALL 全轴。
int SMC_SetOriginHere(char axis_letter)
{
    if (overtravel_locked()) return -1;
    if (g_coord_mgr.current_coord == COORD_G53) {
        printf("[SMC_API] SetOriginHere: 当前 G53 模态, 先激活工件坐标系 (G54..G59)\n");
        return -1;
    }
    int idx = -2;   /* -2 = ALL */
    if (axis_letter != SMC_AXIS_ALL) {
        idx = axis_lookup(axis_letter);
        if (idx < 0) {
            printf("[SMC_API] SetOriginHere 轴 '%c' 未配置\n",
                   toupper((unsigned char)axis_letter));
            return -1;
        }
    }
    if (g_parser_ctrl.is_running || !is_trajectory_finished()) {
        printf("[SMC_API] SetOriginHere 系统运行中, 先 Abort\n");
        return -1;
    }
    if (!homing_mutex_ok()) {
        printf("[SMC_API] SetOriginHere 与 Homing/SafeLift/JOG 冲突\n");
        return -1;
    }

    /* 参考点 (2026-12-03): 涉及的轴未建立参考 → 拒绝 (否则把错参考下的工件零点记下来) */
    for (int i = 0; i < AXIS_NUM; i++) {
        if (idx >= 0 && i != idx) continue;
        if (g_axis[i].slave_count > 0
            && atomic_load_explicit(&g_axis[i].referenced, memory_order_acquire) == 0) {
            smc_reject_unreferenced(i, "set origin rejected: axis not referenced");
            return -1;
        }
    }

    int coord_idx = g_coord_mgr.current_coord - 1;
    for (int i = 0; i < AXIS_NUM; i++) {
        if (idx >= 0 && i != idx) continue;
        g_coord_mgr.work_offsets[coord_idx][i] = g_coord_mgr.current_g53_pos[i];
        g_coord_mgr.current_logical_pos[i] = 0.0;
    }
    /* plan_cursor 是机械空间, 不随 WCS 改动 — 同步到当前实际位即可 */
    api_sync_planner_cursor();

    EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, 0x0045, g_coord_mgr.current_coord,
                     "origin set here (WCS zero at current pos)");
    printf("[SMC_API] SetOriginHere: G%d 零点已设于当前位%s\n",
           coord_idx + 54, (idx < 0) ? " (全部轴)" : "");
    return 0;
}

int SMC_CancelHoming(void)
{
    if (!g_homing_cfg.enabled) return -1;
    int st = g_interpolator.homing_state;
    if (st == 2) {
        // RUNNING: 拒绝 (axis_homing 内部轮询 cancel_req 才能安全退出)
        // v1 简化: 仅 PENDING/DONE 可 cancel; RUNNING 让 axis_homing 自己跑完
        return -1;
    }
    atomic_store_explicit(&g_interpolator.homing_cancel_req, 1, memory_order_release);
    return 0;
}

int SMC_GetHomingState(int *out_state, int *out_axis_idx, double *out_progress_pct)
{
    if (!g_homing_cfg.enabled) {
        if (out_state)        *out_state        = 0;
        if (out_axis_idx)     *out_axis_idx     = -1;
        if (out_progress_pct) *out_progress_pct = 0.0;
        return -1;
    }
    if (out_state)    *out_state    = g_interpolator.homing_state;
    if (out_axis_idx) *out_axis_idx = g_interpolator.homing_axis_idx;
    if (out_progress_pct) {
        if (g_interpolator.homing_axis_idx >= 0) {
            *out_progress_pct = (g_interpolator.homing_state == 3) ? 1.0 : 0.0;
        } else {
            // HomeAll 模式: 按 order_count 估算 (v1 简化)
            *out_progress_pct = (g_interpolator.homing_state == 3) ? 1.0 : 0.0;
        }
    }
    return 0;
}

// 参考点 (2026-12-03): SetReference 被拒 (事件 MANUAL 0x004E)
static void smc_reject_setref(int axis_idx, const char *what)
{
    printf("[SMC_API] SetReference rejected: %s (axis=%d)\n", what, axis_idx);
    EventLogger_Push(SEVERITY_WARN, SOURCE_MANUAL, 0x004E, axis_idx, what);
}

// 参考点 (2026-12-03): "告诉系统这个轴在哪" — 标定与参考丢失后的重新采纳共用。
//   重标由 RT 在轴循环内完成 (同一个 Δ 加到每个从站的 homing_shift, 指令脉冲不变,
//   home_offset 不动); 生效零位 (home_offset+homing_shift) 写入档案, 下次上电 RT 首周期
//   直接取它作 home_offset (homing_shift=0), 坐标系相同。
// @Context: Non-RealTime Background Thread (RPC / OPC UA 线程)
// @Thread-Safety: 请求经原子 ref_set_req 交给 RT; 完成后 ref_set_result 已就绪 (release/acquire)。
static int set_reference_locked(char axis_letter, double g53_pos)
{
    int idx = axis_lookup(axis_letter);
    if (idx < 0 || g_axis[idx].slave_count <= 0) {
        printf("[SMC_API] SetReference 轴 '%c' 未配置\n", toupper((unsigned char)axis_letter));
        return -1;
    }
    AxisCtrl_t *ax = &g_axis[idx];
    if (ax->ref_type != 1) {
        smc_reject_setref(idx, "axis is power-up anchored (type 0); use SetOrigin for WCS zero");
        return -6;   /* 不用 -2: OPC UA config 面里 -2 保留给"写保护" */
    }
    if (atomic_load_explicit(&ax->home_offset_anchored, memory_order_acquire) == 0) {
        smc_reject_setref(idx, "not anchored yet");
        return -1;
    }
    if (g_parser_ctrl.is_running || !is_trajectory_finished()) {
        smc_reject_setref(idx, "system running");
        return -1;
    }
    if (atomic_load_explicit(&g_homing_worker_busy, memory_order_acquire) || !homing_mutex_ok()) {
        smc_reject_setref(idx, "conflict with homing/SafeLift/JOG/MPG");
        return -1;
    }
    if (ax->hold_fixed || overtravel_locked() || overtravel_braking()
        || atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire) != 0) {
        smc_reject_setref(idx, "alarm / overtravel / fault hold active");
        return -1;
    }
    if (!isfinite(g53_pos) || !(ax->pulse_per_unit > 1e-6)) {
        smc_reject_setref(idx, "position not finite");
        return -4;
    }
    if (ax->enable_soft_limit
        && (g53_pos > axis_upper(ax) || g53_pos < axis_lower(ax))) {
        smc_reject_setref(idx, "position outside soft limits");
        return -4;
    }

    if (!(fabs(g53_pos * ax->pulse_per_unit) <= INT32_MAX)) return -4;
    /* 提交: 先写位置, 再 release 写请求; 等 RT 执行 (上限 500ms) */
    if (atomic_load_explicit(&ax->ref_set_req, memory_order_acquire) == 4) return -3;
    ax->ref_set_pos = g53_pos;
    atomic_store_explicit(&ax->ref_set_req, 1, memory_order_release);
    for (int w = 0; w < 500; w++) {
        int state = atomic_load_explicit(&ax->ref_set_req, memory_order_acquire);
        if (state != 1 && state != 4) break;
        osal_usleep(1000);
    }
    /* RT 未执行则撤回请求 (CAS: RT 恰好完成时 expected 被改写为其结果码) */
    int done = 1;
    atomic_compare_exchange_strong_explicit(&ax->ref_set_req, &done, 0,
                                            memory_order_acq_rel, memory_order_acquire);
    if (done != 2) {
        smc_reject_setref(idx, (done == 3) ? "axis busy (RT)"
                                           : "RT did not execute (not running?)");
        return -3;
    }

    /* 收尾: 规划光标跟随重标后的指令位; 零位落盘; 续切冻结的 G53 目标作废 */
    int n = ax->slave_count;
    int off0 = ax->ref_set_result[0];
    int off1 = (n >= 2) ? ax->ref_set_result[1] : PS_TODO_I;
    api_sync_planner_cursor();
    ax->ref_calibrated = 1;
    atomic_store_explicit(&g_program_resume_ready, 0, memory_order_release);
    if (param_store_notify_reference(toupper((unsigned char)axis_letter), off0, off1) != 0) {
        ax->ref_calibrated = 0;
        EventLogger_Push(SEVERITY_ALARM, SOURCE_CONFIG, PS_EV_SAVE, -1,
                         "reference profile save FAILED");
        return -7;
    }
    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "reference set: %.8s at %.3f", ax->axis_name, g53_pos);
    printf("[SMC_API] reference set: %s at %.3f (offset %d%s%d)\n", ax->axis_name, g53_pos,
           off0, (n >= 2) ? "/" : "", off1);
    EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, 0x004D, idx, msg);
    printf("[SMC_API] %s\n", msg);

    if (!ax->enable_soft_limit) {
        /* 无软限位就无法校验 → 不建立参考; 启用软限位后需再次下发 */
        EventLogger_Push(SEVERITY_WARN, SOURCE_DRIVE, 0x0055, idx,
                         "reference stored but axis has no soft limits: not referenced");
        return -5;
    }
    if(!SMC_IsServoAxisReady(idx) || atomic_load(&ax->position_blocked)) return -3;
    atomic_store_explicit(&ax->referenced, 1, memory_order_release);
    return 0;
}

// @Thread-Safety: serialize RPC and OPC UA calibration through persistence.
int SMC_SetReference(char axis_letter, double g53_pos)
{
    static atomic_flag busy = ATOMIC_FLAG_INIT;
    if (atomic_flag_test_and_set_explicit(&busy, memory_order_acquire)) return -3;
    int rc = set_reference_locked(axis_letter, g53_pos);
    atomic_flag_clear_explicit(&busy, memory_order_release);
    return rc;
}

int SMC_GetReference(SmcRefState_t out[AXIS_NUM])
{
    if (!out) return -1;
    for (int i = 0; i < AXIS_NUM; i++) {
        SmcRefState_t *e = &out[i];
        AxisCtrl_t *ax = &g_axis[i];
        e->type        = (uint8_t)ax->ref_type;
        e->referenced  = (uint8_t)(ax->slave_count > 0
                                   && atomic_load_explicit(&ax->referenced,
                                                           memory_order_acquire) != 0);
        e->calibrated  = (uint8_t)ax->ref_calibrated;
        e->_pad        = 0;
        for (int s = 0; s < 2; s++)
            e->offset[s] = (s < ax->slave_count)
                         ? (int32_t)((int64_t)ax->home_offset[s] + ax->homing_shift[s]) : 0;
        e->powerup_pos = ax->ref_powerup_pos;
        e->pos         = ax->current_cmd_pos;
    }
    return 0;
}

// ================== P0-1 JOG: 手动定位 (method 35 前置) ==================
// @Context: Non-RealTime (HMI/CAM 通过 RPC 调用)
int SMC_JogStart(char axis_letter, int direction, double speed_mm_s)
{
    int idx = axis_lookup(axis_letter);
    if (idx < 0) {
        printf("[SMC_API] JogStart 轴 '%c' 未配置\n",
               toupper((unsigned char)axis_letter));
        return -1;
    }
    if (direction != 1 && direction != -1) return -2;
    if (speed_mm_s <= 0.0) {
        printf("[SMC_API] JogStart speed=%.2f 必须 > 0\n", speed_mm_s);
        return -1;
    }
    // 伺服门控 (2026-11-27 逐轴): 仅要求本轴 Operation enabled, 他轴故障不影响本轴寸动
    if (!SMC_IsServoAxisReady(idx)) {
        smc_reject_servo(idx, "JOG rejected: axis servo not ready");
        return -3;
    }
    if(!isfinite(speed_mm_s)) return -1;
    if(axis_needs_reference(&g_axis[idx]) &&
       (g_axis[idx].slave_count!=1 || speed_mm_s>axis_recovery_speed(&g_axis[idx])
        || overtravel_locked())){
        smc_reject_unreferenced(idx,"only slow single-axis recovery jog permitted");
        return -1;
    }
    if (overtravel_locked()) return overtravel_retreat(idx, direction, speed_mm_s);
    // 三功能互斥。homing DONE(3) 除外 — 已完成静止态, 不占用资源
    // (PENDING/RUNNING/FAULT 仍封锁; FAULT 需 System.Reset 确认, 保持工业语义)。
    // 背景: 回零完成后 state 停在 3 不自动回 IDLE (仅 CancelHoming/报警复位清),
    // 若 DONE 参与互斥, 每次回零后 JOG 被永久锁死 (movecontrol 实测 2026-08-26)。
    // HomeAll owns motion from acceptance through the gaps between axes.
    if (atomic_load_explicit(&g_homing_worker_busy, memory_order_acquire)
        || (g_interpolator.homing_state != 0 && g_interpolator.homing_state != 3)
        || g_interpolator.safe_lift_state != 0
        || g_parser_ctrl.is_running) {
        printf("[SMC_API] JogStart 与 Homing/SafeLift/parser 冲突 (homing_state=%d)\n",
               g_interpolator.homing_state);
        return -1;
    }
    // MPG 互斥: 手轮追目标规划器活动期拒绝寸动 (RT 侧另有 gate 兜底 TOCTOU)
    if (g_interpolator.mpg_active) {
        printf("[SMC_API] JogStart 与 MPG 手轮冲突 (axis=%d)\n",
               g_interpolator.mpg_axis_idx);
        return -1;
    }
    // 检查当前是否已 JOG (单轴 JOG 模式 v1)
    if (atomic_load_explicit(&g_interpolator.jog_active_req, memory_order_acquire) != 0) {
        printf("[SMC_API] JogStart 已有 JOG 进行中 (axis=%d)\n",
               g_interpolator.jog_axis_idx);
        return -1;
    }

    g_axis[idx].recovery_origin=g_axis[idx].current_cmd_pos;
    g_interpolator.jog_axis_idx   = idx;
    g_interpolator.jog_direction  = direction;
    g_interpolator.jog_speed_mm_s = speed_mm_s;
    // step_mm 每 cycle 1ms 推进, 含方向; cur_step 从 0 起 (RT 按 max_acc 斜坡爬升,
    // 2026-08-27 实机修复: 全速阶跃导致跟随误差报警 + SafeLiftZ 误触发)
    g_interpolator.jog_step_mm    = speed_mm_s * (double)direction / 1000.0;
    g_interpolator.jog_cur_step_mm = 0.0;
    __sync_synchronize();
    atomic_store_explicit(&g_interpolator.jog_active_req, 1, memory_order_release);

    EventLogger_Push(SEVERITY_INFO, SOURCE_MANUAL, 0x000A, idx, "jog start");
    return 0;
}

int SMC_JogStop(char axis_letter)
{
    if (overtravel_locked()) { overtravel_stop_retreat(); return 0; }
    if (axis_letter == SMC_AXIS_ALL) {
        atomic_store_explicit(&g_interpolator.jog_active_req, 0, memory_order_release);
        g_interpolator.jog_axis_idx = -1;
        // P0-1 hotfix (2026-07-20): 恢复 time_scale=1.0
        // 背景: RT JOG 子状态机 (ecat_core.c L778) ACTIVE 期间每 cycle 强制 time_scale=0
        //   冻结段消费 (while gate 屏蔽 motion queue). jog_active_req=0 后 RT 不再写
        //   time_scale=0, 但**也没人恢复 time_scale=1.0**, 导致后续段消费永久屏蔽
        //   (ms_budget=0). 现象: 首次增量 MoveRelative 工作, 切连续 JogStart 后切回增量
        //   坐标不变 (增量段入队但 RT 不消费).
        // 修复: 与 axis_homing_multi (axis_ctrl.c L1614) / SafeLift (ecat_core.c L487)
        //   同 pattern — Non-RT 显式恢复 time_scale. x86_64 8B 对齐 double 天然原子,
        //   下一 cycle RT 读到新值, 无 race.
        g_interpolator.time_scale = 1.0;
        // P0-1 hotfix #2 (2026-07-20): 同步 plan_cursor = current_cmd_pos
        // 背景: RT JOG 子状态机只改 current_cmd_pos, 不动 plan_cursor. 切回增量模式
        //   api_move_relative 基于 plan_cursor 计算 target, 用了 JOG 前的旧位置.
        //   现象: 增量到 16 → 切连续 JOG 走到 100 → 切回增量按 + → target=16+1=17
        //   (期望 101, 工业增量模式应基于当前实际位置).
        // 修复: JOG 停止时把 plan_cursor 强制同步到 RT 实际位置, 后续 MoveRelative
        //   基于正确基准.
        api_sync_planner_cursor();
        return 0;
    }
    if (atomic_load_explicit(&g_interpolator.jog_active_req, memory_order_acquire) == 0) {
        return -1;
    }
    if (g_interpolator.jog_axis_idx != axis_lookup(axis_letter)) {
        return -1;  // 不是这个轴在 JOG
    }
    atomic_store_explicit(&g_interpolator.jog_active_req, 0, memory_order_release);
    g_interpolator.jog_axis_idx = -1;
    g_interpolator.time_scale = 1.0;  // P0-1 hotfix: 同 ALL 路径, 恢复段消费
    api_sync_planner_cursor();         // P0-1 hotfix #2: 同步 plan_cursor
    return 0;
}

double SMC_JogGetPos(char axis_letter)
{
    int idx = axis_lookup(axis_letter);
    if (idx < 0) return 0.0;
    return g_axis[idx].current_cmd_pos;
}

// ================== MPG 手轮: 虚拟注入 / 配置 / 状态 (2026-12-02) ==================
// @Context: Non-RealTime Background Thread (RPC 0x008F/0x0090/0x0091)
// @Safe: 互斥 + seqlock 发布 + EventLogger, 可阻塞。
// @Thread-Safety: g_mpg_shared 写者集合经 mpg_read_current/mpg_commit 序列化。

int SMC_MpgInject(char axis_letter, int32_t delta, double scale_mm, int enable)
{
    int idx = axis_lookup(axis_letter);
    if (idx < 0) {
        printf("[SMC_API] MpgInject 轴 '%c' 未配置\n",
               toupper((unsigned char)axis_letter));
        return -1;
    }
    if (scale_mm < 0.0 || !isfinite(scale_mm)) return -1;

    MpgShared_t s;
    mpg_read_current(&s);

    /* 软使能关闭: 仅发布 enabled=0 (RT 闸门 4 → 受控减速停, 计数吞掉)。
     * 不做闸门检查 — 关使能永远放行 (与 SMC_JogStop 同语义)。 */
    if (!enable) {
        s.enabled = 0;
        mpg_commit(&s);
        return 0;
    }

    /* 闸门与 JOG_START 同序: 模式互斥 → 伺服就绪。
     * 手轮模拟会话中放行 (2026-12-08): 此刻 parser 在运行, 单轴点动仍被 RT 的 is_running
     * 闸门挡住, 注入的格数只喂给沿程序路径的手轮模拟 (wheel_counts)。 */
    if ((g_interpolator.homing_state != 0 && g_interpolator.homing_state != 3)
        || g_interpolator.safe_lift_state != 0
        || (g_parser_ctrl.is_running && !g_parser_ctrl.hw_verify)
        || atomic_load_explicit(&g_interpolator.jog_active_req,
                                memory_order_acquire) != 0) {
        EventLogger_Push(SEVERITY_WARN, SOURCE_MANUAL, 0x004B, idx,
                         "mpg inject rejected: mode conflict");
        return -3;
    }
    if (!SMC_IsServoAxisReady(idx)) {
        smc_reject_servo(idx, "MPG rejected: axis servo not ready");
        EventLogger_Push(SEVERITY_WARN, SOURCE_MANUAL, 0x004B, idx,
                         "mpg inject rejected: servo not ready");
        return -3;
    }

    /* 互斥锁内读改写 (read_current 已释放锁, 这里 commit 串行化最终写回;
     * 多 RPC 并发注入各自 read-modify-commit, 短临界区可接受) */
    s.counts[idx] += delta;
    s.wheel_counts += delta;     /* 与轴选无关的累计格数: 手轮模拟据此沿程序路径走 */
    s.active_axis  = (char)toupper((unsigned char)axis_letter);
    s.enabled      = 1;
    s.device_state = MPG_DEV_VIRTUAL;   /* USB 在线时由 USB 线程改写回 MPG_DEV_USB */
    if (scale_mm > 0.0) s.scale_mm = scale_mm;
    s.stamp_ns = (uint64_t)time(NULL) * 1000000000ull;
    mpg_commit(&s);
    return 0;
}

int SMC_MpgConfigure(int vel_mode, double accel_fraction, int enable)
{
    if (vel_mode != 0 && vel_mode != 1) return -1;
    if (!(accel_fraction >= 0.05 && accel_fraction <= 1.0)
        || !isfinite(accel_fraction)) return -1;

    /* RT 生效值: double 单字对齐写, RT 容忍一拍撕裂 (rt_mpg_step 有 clamp) */
    g_interpolator.mpg_accel_frac = accel_fraction;

    MpgShared_t s;
    mpg_read_current(&s);
    s.vel_mode = (uint8_t)vel_mode;
    s.enabled  = enable ? 1u : 0u;
    s.stamp_ns = (uint64_t)time(NULL) * 1000000000ull;
    mpg_commit(&s);

    param_store_notify_mpg(vel_mode, accel_fraction);
    printf("[SMC_API] MpgConfigure: vel_mode=%d accel_fraction=%.2f enable=%d\n",
           vel_mode, accel_fraction, enable);
    return 0;
}

int SMC_MpgStatus(SmcMpgStatusRes *out)
{
    if (out == NULL) return -1;
    memset(out, 0, sizeof(*out));

    MpgShared_t s;
    mpg_read_current(&s);
    out->ret_code     = 0;
    out->active_axis  = (uint8_t)s.active_axis;
    out->enabled      = s.enabled;
    out->vel_mode     = s.vel_mode;
    out->device_state = s.device_state;
    out->epoch        = s.epoch;
    out->scale_mm     = s.scale_mm;
    for (int a = 0; a < AXIS_NUM; ++a) out->counts[a] = s.counts[a];

    /* RT best-effort (单写者字段, 允许瞬间撕裂; 仅诊断显示) */
    out->moving_axis    = g_interpolator.mpg_axis_idx;
    out->moving         = g_interpolator.mpg_active ? 1u : 0u;
    out->vel_n          = g_interpolator.mpg_vel_n;
    out->target_pos     = g_interpolator.mpg_target;
    out->accel_fraction = g_interpolator.mpg_accel_frac;
    int j = g_interpolator.mpg_axis_idx;
    if (j >= 0 && j < AXIS_NUM) {
        double dv = g_axis[j].max_acc * g_interpolator.mpg_accel_frac * 0.001;
        out->vel_mm_s = (double)g_interpolator.mpg_vel_n * dv * 1000.0;
    }
    return 0;
}

// ================== 手轮模拟 (2026-12-08): 开始 / 结束 / 自动前进后退 / 配置 / 状态 ==================
// 语义与并发模型见 inc/axis_cfg.h HWSIM 段: 会话意图经 g_parser_ctrl.hw_verify 传给 RT,
// 模式位 SMC_MODE_HW_VERIFY 由 RT 在会话沿上同步 (非实时不直接写)。

// @Context: Non-RealTime Background Thread (RPC client thread)
// @Safe: 仅读全局状态 + printf, 无阻塞。
// @Thread-Safety: is_running=0 门控下启动; hw_verify 先置 1 再调 SMC_RunLoadedProgram
//   (它最后才置 is_running=1), 保证 RT 看到会话意图时程序尚未开始按时间消费队列。
int SMC_HwVerifyStart(void) {
    if (g_parser_ctrl.is_running || g_parser_ctrl.hw_verify) return -2;
    if (g_interpolator.mode_flags & SMC_MODE_HW_VERIFY) {
        printf("[SMC_API] HwVerifyStart: 上一轮手轮模拟尚未收尾, 拒绝\n");
        return -2;
    }
    if (atomic_load_explicit(&g_interpolator.jog_active_req, memory_order_acquire) != 0) {
        printf("[SMC_API] HwVerifyStart: 点动进行中, 拒绝\n");
        return -2;
    }
    if (g_interpolator.safe_lift_state != 0) {
        printf("[SMC_API] HwVerifyStart: 安全抬升进行中, 拒绝\n");
        return -2;
    }
    /* 工艺输出必须已全关: 模拟期间 PDO 出口强制关断, 结束后按原模态恢复 —
     * 开始前就开着的输出, 结束时会"自己又亮起来" */
    if (g_laser_rt.enable || g_laser_rt.shutter || g_laser_rt.gas_select != 0
        || g_laser_rt.gas_pressure_bar > 0.0
        || g_interpolator.spindle_mode_rt != 0 || g_interpolator.coolant_state_rt != 0) {
        printf("[SMC_API] HwVerifyStart: 激光/主轴/冷却/气体仍在输出, 请先关闭\n");
        return -6;
    }

    g_parser_ctrl.hw_park = 0;
    g_parser_ctrl.hw_verify = 1;
    int rc = SMC_RunLoadedProgram();
    if (rc != 0) {
        g_parser_ctrl.hw_verify = 0;
        return rc;
    }
    printf("[SMC_API] HwVerifyStart: 手轮模拟开始 (%s), 转动手轮沿程序路径走\n",
           g_parser_ctrl.filepath);
    return 0;
}

// @Context: Non-RealTime Background Thread (RPC client thread)
// @Safe: 仅读全局状态 + printf; SMC_StopProgram 恒返回 0。
// @Thread-Safety: hw_verify 为 int, 与 parser/RT 的读同模式 (x86 读写原子)。
int SMC_HwVerifyStop(void) {
    if (!g_parser_ctrl.hw_verify) return -1;
    if (!g_parser_ctrl.is_running) {
        g_parser_ctrl.hw_verify = 0;
        return 0;
    }
    if (g_parser_ctrl.hw_park) {
        /* 已到程序末尾停放: 解除停放, parser 走正常收尾 (队列已空) */
        g_parser_ctrl.hw_verify = 0;
        printf("[SMC_API] HwVerifyStop: 末尾停放解除, 程序正常收尾\n");
        return 0;
    }
    printf("[SMC_API] HwVerifyStop: 运行中结束 = 程序 Stop\n");
    return SMC_StopProgram();
}

// @Context: Non-RealTime Background Thread (RPC client thread)
// @Safe: 仅写 g_hwsim 配置字段 + 原子自增。
// @Thread-Safety: 先写速度/方向, 再 release 自增 auto_seq; RT acquire 读到新序号才取用。
int SMC_HwVerifyRun(int direction, double speed_mm_s) {
    if (direction < 0 || direction > 2) return -1;
    if (!g_parser_ctrl.hw_verify) return -2;
    if (direction != 0) {
        if (!(speed_mm_s > 0.0) || !isfinite(speed_mm_s)) return -1;
        if (speed_mm_s > g_hwsim.max_speed_mm_s) speed_mm_s = g_hwsim.max_speed_mm_s;
        g_hwsim.auto_speed_mm_s = speed_mm_s;
    }
    g_hwsim.auto_dir = direction;
    atomic_fetch_add_explicit(&g_hwsim.auto_seq, 1u, memory_order_release);
    return 0;
}

// @Context: Non-RealTime Background Thread (RPC client thread)
// @Safe: 参数校验 + 一次 double 写。
// @Thread-Safety: max_speed_mm_s 对齐 double 写, RT 容忍一拍撕裂 (下次装段才取用)。
int SMC_HwVerifyConfig(double max_speed_mm_s) {
    if (!(max_speed_mm_s > 0.0) || !isfinite(max_speed_mm_s) || max_speed_mm_s > 5000.0)
        return -1;
    g_hwsim.max_speed_mm_s = max_speed_mm_s;
    return 0;
}

// @Context: Non-RealTime Background Thread (RPC client thread)
// @Safe: 纯读。
// @Thread-Safety: g_hwsim rt_* 字段 RT 单写者, 此处 best-effort 读 (允许瞬间撕裂, 仅显示)。
int SMC_HwVerifyStatus(SmcHwVerifyStatusRes *out) {
    if (!out) return -1;
    int64_t det = g_hwsim.detents_total;
    int64_t hc  = g_hwsim.rec;
    if (det > INT32_MAX) det = INT32_MAX;
    else if (det < INT32_MIN) det = INT32_MIN;
    if (hc > INT32_MAX) hc = INT32_MAX;

    out->ret_code       = 0;
    out->active         = (g_interpolator.mode_flags & SMC_MODE_HW_VERIFY) ? 1 : 0;
    out->state          = (uint8_t)g_hwsim.rt_state;
    out->parked         = g_parser_ctrl.hw_park ? 1 : 0;
    out->_pad           = 0;
    out->flags          = g_hwsim.rt_flags;
    /* 方向只反映"正在自动走": 租约到期或会话结束后回 0。auto_dir 是非实时写的配置,
     * 上次按住的方向会一直留着; 上位机见方向非 0 就不做手轮类型识别 (新代 R17578 语义:
     * 非 0 = 界面动作进行中), 不回 0 会让手轮页卡在"类型未知"。 */
    out->direction      = (out->active && g_hwsim.auto_lease_ms > 0)
                             ? g_hwsim.auto_dir : 0;
    out->detents        = (int32_t)det;
    out->hist_count     = (int32_t)hc;
    out->_pad2          = 0;
    out->path_pos_mm    = g_hwsim.path_pos;
    out->target_mm      = g_hwsim.target;
    out->speed_mm_s     = g_interpolator.v_current * 1000.0;
    out->max_speed_mm_s = g_hwsim.max_speed_mm_s;
    out->seg_id         = g_interpolator.current_seg_id_rt;
    return 0;
}

// ================== 辅助状态查询 API ==================
// 数据源: g_interpolator.*_rt 镜像字段 (RT 单写者, 此处单读者)
// 反映"RT 实际执行到的"模态, 而非 parser 解析到的"将来"模态
// M 段等待期间 mcode_wait_timer 走完前, 镜像保持上一次的值, 这是正确语义

// @Context: Non-RealTime (HMI/CAM 通过 RPC 调用)
// @Thread-Safety: int/double 对齐天然原子; 加 acquire 显式 happens-before 标注
int SMC_GetSpindleState(int *mode, double *rpm)
{
    if (!g_all_axis_op_ready) return -1;
    if (mode) *mode = g_interpolator.spindle_mode_rt;
    if (rpm)  *rpm  = g_interpolator.spindle_rpm_rt;
    return 0;
}

int SMC_GetCoolantState(int *state)
{
    if (!g_all_axis_op_ready) return -1;
    if (state) *state = g_interpolator.coolant_state_rt;
    return 0;
}

int SMC_GetCurrentTool(int *tool_id)
{
    if (!g_all_axis_op_ready) return -1;
    if (tool_id) *tool_id = g_interpolator.current_tool_id_rt;
    return 0;
}

// 激光器完整状态查询 (镜像 RT 单写者字段 g_laser_rt + g_interpolator 派生 + 加工统计)
// @Thread-Safety: g_laser_rt / g_interpolator 均为 RT 线程单写者, 此处 acquire 读.
//   int/double 字段对齐天然原子; pierce_count (int32) / laser_on_time_ms (int64)
//   在 32-bit 平台可能撕裂, HMI 容忍 1ms 级滞后 (统计字段非安全关键).
//   emergency_kill 与 enable 可能瞬间撕裂, HMI 容忍 1ms 级滞后.
// 返回: 0=成功 (out 已 fill), -1=out 为空或激光未配置 (do_slave_id<0)
int SMC_GetLaserState(SmcGetLaserStateRes *out)
{
    if (!out) return -1;
    /* 2026-11-27: IO 从站未配置 (do_slave_id < 0, 实机档案尚未接激光 I/O 站) 时不再提前返回 —
     * 状态镜像 (使能/光闸/互锁/出光时长) 与 IO 是否接线无关, 上位机 Laser.* 节点照常可读;
     * 仅以 ret_code = -1 标记"未配置 IO 从站"。 */

    // ---- 状态字段 (镜像 g_laser_rt) ----
    out->enable           = g_laser_rt.enable;
    out->shutter          = g_laser_rt.shutter;
    out->power_w          = g_laser_rt.power_w;
    out->freq_hz          = g_laser_rt.freq_hz;
    out->gas_select       = g_laser_rt.gas_select;
    out->gas_pressure_bar = g_laser_rt.gas_pressure_bar;
    out->interlock        = g_laser_rt.interlock_status;
    out->emergency_kill   = g_laser_rt.emergency_kill;
    out->P_base_w         = g_laser_rt.P_base_w;
    out->v_actual_mm_s    = g_laser_rt.v_actual_mm_s;
    // ---- 耦合模式: 空闲态回落配置源 (2026-09-09, opcua_probe §11-1 修复) ----
    // Phase B1 段级镜像语义: coupling_mode_rt 仅在 RT 消费运动段时刷新
    // (laser_ctrl.c laser_rt_sync_config)。空闲态镜像停留在旧值, 操作员
    // SetCoupling 后回读看不到变更 — 但空闲期"下一段将生效的值"就是配置值。
    // 规则: 队列空 && !is_moving && !is_waiting_mcode → 报 g_laser_cfg (配置态
    // = 空闲期的真实生效语义); 运动中/等待中 → RT 镜像 (在途真实值)。
    // 段间瞬态 is_moving 短暂为 0 但队列非空 → 不闪变。RPC 0x0033 与 OPC UA
    // Laser.CouplingMode 同源于此, 双面一致。
    {
        int queue_empty = (atomic_load_explicit(&g_cmd_queue.write_head,
                                                memory_order_acquire)
                           == atomic_load_explicit(&g_cmd_queue.read_tail,
                                                   memory_order_acquire));
        int idle = (queue_empty
                    && atomic_load_explicit(&g_interpolator.is_moving,
                                            memory_order_acquire) == 0
                    && !g_interpolator.is_waiting_mcode);
        out->coupling_mode_rt = idle
            ? (int)atomic_load_explicit(&g_laser_cfg.coupling_mode,
                                        memory_order_acquire)
            : g_laser_rt.coupling_mode_rt;
    }

    // ---- 派生字段 (从 g_interpolator 计算) ----
    // is_piercing: G04 dwell (M64) / M76 渐进穿孔等待期间为 1, 供 HMI 显示 "穿孔中"
    out->is_piercing = (g_interpolator.is_waiting_mcode &&
                        (g_interpolator.current_mcode == 64 ||
                         g_interpolator.current_mcode == 76)) ? 1 : 0;
    // current_seg_flags: 当前段工艺标记 (lead_in / micro_joint), 段消费环同步
    out->current_seg_flags = g_interpolator.current_seg_flags_rt;
    // P0-1: feedhold 光闸 gate (HOLD 状态机每 cycle 重写, 不锁存)
    out->hold_gate_off = g_laser_rt.hold_gate_off;

    // ---- 加工统计 (RT 累计, 跨程序不清零) ----
    out->pierce_count     = g_laser_rt.pierce_count;
    out->laser_on_time_ms = g_laser_rt.laser_on_time_ms;

    // ret_code: 0 = IO 从站已配置, -1 = 未配置 (状态字段仍有效)
    out->ret_code = (g_laser_cfg.do_slave_id < 0) ? -1 : 0;
    return out->ret_code;
}

// @Thread-Safety: 单写者 (此 API), 单读者 (parser M1 分支)
int SMC_SetOptionalStopEnable(int enable)
{
    g_optional_stop_enabled = enable ? 1 : 0;
    printf("[SMC_API] M1 可选停开关 -> %d\n", g_optional_stop_enabled);
    return 0;
}

// ================== P2-A: 实时倍率系统 ==================
// @Context: Non-RealTime (HMI/CAM 通过 RPC 调用)
// @Thread-Safety: 单写者 (此 API), RT 单读者 (每 cycle ms_budget 计算).
//   int/double 对齐天然原子, 单字段不会撕裂. 多字段非一致快照容忍
//   (操作员旋钮转一刻度 → 1-2 个 cycle 内全部生效).
//
// clamp 规则 (v1):
//   feed_pct   ∈ [0, 100]  (> 100 clamp 100, 不报错)
//   rapid_pct  ∈ [0, 100]
//   spindle_pct ∈ [0, 120]
// clamp 不视为错误, ret_code=0, 实际值通过 out_* 回读.
int SMC_SetOverride(int feed_pct, int rapid_pct, int spindle_pct,
                    uint16_t mode_mask, uint16_t mode_value,
                    int *out_feed, int *out_rapid, int *out_spindle,
                    uint16_t *out_mode)
{
    // 全 no-op 检测 (UI 误调用保护)
    if (feed_pct < 0 && rapid_pct < 0 && spindle_pct < 0 && mode_mask == 0) {
        if (out_feed)    *out_feed    = (int)(g_interpolator.feed_override_ratio   * 100.0 + 0.5);
        if (out_rapid)   *out_rapid   = (int)(g_interpolator.rapid_override_ratio  * 100.0 + 0.5);
        if (out_spindle) *out_spindle = (int)(g_interpolator.spindle_override_ratio * 100.0 + 0.5);
        if (out_mode)    *out_mode    = g_interpolator.mode_flags;
        return -1;
    }

    /* 手轮模拟 (2026-12-08): 会话中不接受模式位写入 (单段/空运行等与沿路径的手轮跟随
     * 无关, 且会与 RT 持有的模式位互相覆盖)。倍率旋钮 (mode_mask=0) 不受影响。 */
    if (mode_mask != 0 && (g_parser_ctrl.hw_verify
                           || (g_interpolator.mode_flags & SMC_MODE_HW_VERIFY))) {
        printf("[SMC_API] SetOverride: 手轮模拟会话中, 拒绝模式位写入\n");
        return -1;
    }

    // feed_override_ratio
    if (feed_pct >= 0) {
        int v = feed_pct;
        if (v > 100) v = 100;       // v1 锁 100
        g_interpolator.feed_override_ratio = v / 100.0;
    }
    // rapid_override_ratio
    if (rapid_pct >= 0) {
        int v = rapid_pct;
        if (v > 100) v = 100;
        g_interpolator.rapid_override_ratio = v / 100.0;
    }
    // spindle_override_ratio
    if (spindle_pct >= 0) {
        int v = spindle_pct;
        if (v > 120) v = 120;
        g_interpolator.spindle_override_ratio = v / 100.0;
    }
    // mode_flags: mask/value 模式 (与位寄存器同)
    if (mode_mask != 0) {
        /* SMC_MODE_HW_VERIFY 只归 RT: 从 mask 里剔除, 防止这里的读改写抹掉 RT 刚置上的位 */
        uint16_t safe_mask = (uint16_t)(mode_mask & (uint16_t)~SMC_MODE_HW_VERIFY);
        if (safe_mask != 0) {
            uint16_t cur = g_interpolator.mode_flags;
            uint16_t new_flags = (uint16_t)((cur & ~safe_mask) | (mode_value & safe_mask));
            g_interpolator.mode_flags = new_flags;
        }
    }

    // 回读 clamp 后实际生效值 (UI 旋钮位置同步用)
    if (out_feed)    *out_feed    = (int)(g_interpolator.feed_override_ratio   * 100.0 + 0.5);
    if (out_rapid)   *out_rapid   = (int)(g_interpolator.rapid_override_ratio  * 100.0 + 0.5);
    if (out_spindle) *out_spindle = (int)(g_interpolator.spindle_override_ratio * 100.0 + 0.5);
    if (out_mode)    *out_mode    = g_interpolator.mode_flags;

    printf("[SMC_API] Override: feed=%d%% rapid=%d%% spindle=%d%% mode=0x%04X\n",
           (int)(g_interpolator.feed_override_ratio   * 100.0 + 0.5),
           (int)(g_interpolator.rapid_override_ratio  * 100.0 + 0.5),
           (int)(g_interpolator.spindle_override_ratio * 100.0 + 0.5),
           g_interpolator.mode_flags);
    return 0;
}

int SMC_GetOverride(int *feed_pct, int *rapid_pct, int *spindle_pct,
                    uint16_t *mode_flags)
{
    if (!feed_pct && !rapid_pct && !spindle_pct && !mode_flags) return -1;
    if (feed_pct)    *feed_pct    = (int)(g_interpolator.feed_override_ratio   * 100.0 + 0.5);
    if (rapid_pct)   *rapid_pct   = (int)(g_interpolator.rapid_override_ratio  * 100.0 + 0.5);
    if (spindle_pct) *spindle_pct = (int)(g_interpolator.spindle_override_ratio * 100.0 + 0.5);
    if (mode_flags)  *mode_flags  = g_interpolator.mode_flags;
    return 0;
}
