#include <stdio.h>
#include <string.h>
#include <unistd.h>         /* access() */
#include "smc_api.h"
#include "global_def.h"
#include "kinematics.h"
#include "macro_eval.h"
#include "snapshot_hub.h"
#include "periph_bus.h"
#include "preview_streamer.h"
#include "event_logger.h"
#include "param_store.h"
#include "ecat_core.h"
#include "plc_core.h"
#include "periph_ai.h"
#include "mpg.h"
#include "mpg_usb.h"        /* M2: USB 物理手轮 hidraw 设备层 */
#include "mpg_trace.h"      /* M2: 实机 MPG 轨迹 CSV 采样器 (MPG_TRACE=1 启用) */
#include "machine_start.h"
#include "axis_ctrl.h"

/* =====================================================================
 *  kernel_init_hw —— 实机参数 profile (P1 档案化, 2026-08-28)
 *
 *  用法: sudo ./rpc_server <EtherCAT网卡名|sim> hw
 *    · 与 kernel_init (sim 默认值) 并存, 互不影响
 *    · "sim hw" 组合 = sim 运动 + hw 档案参数 (先在仿真里验证档案本身)
 *
 *  参数来源 (原编译期 g_hw_* 表已由 param_store 取代, 默认值单一维护点
 *  在 param_store.c ps_default_profile — 与旧表逐值等价):
 *    环境变量 SMC_MACHINE_PROFILE → 默认 ./machine_profile.ini
 *    · 文件缺失 → 实机拒绝启动 (FATAL 0x0002): 编译期默认是前期实机开发测试值,
 *      不得静默上实机; 仅 sim hw 仍用它自举 (WARN)。新机床建档: 设
 *      SMC_MACHINE_PROFILE 后以 "rpc_server sim hw" 启动, 解锁 WriteProtect 调
 *      SaveProfile 生成模板, 再按机床修改
 *    · 文件显式损坏/不可读 → 拒绝启动 (FATAL 0x0002, 修复轮 P1-2)
 *    · 文件含 PS_TODO_* 哨兵 → param_store_check A/B/C 分级
 *      (A 级 = 拓扑/当量/软限位/SafeLift/轴动力学/回零顺序一致性, 未填或不合法
 *      拒绝启动; B 级运动学跳过该项警告)
 *    · SMC_Config* 应用被拒 → 拒绝启动并列出参数组 (FATAL 0x0004); 此前返回值
 *      被丢弃, 被拒的项静默留在系统默认值上运行
 *    · 运行期经 OPC UA CNC.Config / 9527 RPC 修改的参数写入即存回此文件
 * =====================================================================
 */

/* 档案参数被 SMC_Config* 拒绝 → 终止启动 (具体原因由 SMC 层打印)。
 * 被拒的项若继续启动, 会静默留在系统默认值上运行, 与档案不一致。 */
// @Context: Non-RealTime Background Thread (kernel_init_hw, RT 线程创建前)
// @Safe: Math functions, blocking, and I/O are allowed.
static int hw_apply_rejected(const char *keys, char axis_letter)
{
    char msg[SMC_EVENT_MSG_LEN];
    if (axis_letter)
        snprintf(msg, sizeof(msg), "profile %s rejected on %c", keys, axis_letter);
    else
        snprintf(msg, sizeof(msg), "profile %s rejected", keys);
    fprintf(stderr, "[CNC][hw] 档案参数应用被拒, 拒绝启动: %s", keys);
    if (axis_letter) fprintf(stderr, " (轴 %c)", axis_letter);
    fputc('\n', stderr);
    EventLogger_Push(SEVERITY_FATAL, SOURCE_CONFIG, PS_EV_REJECT, axis_letter, msg);
    return -1;
}

// @Context: Non-RealTime Background Thread (main 启动早期, RT 线程创建前)
// @Safe: Math functions, blocking, and I/O are allowed.
// @Thread-Safety: Requires atomic operations or lock-free design.
//   启动期单线程; 任一 A 级校验或 SMC_Config* 应用失败 → 返回 -1, 调用方不得继续启动。
// 与 kernel_init 同序列, 数据源换为 param_store 机床参数档案。
int kernel_init_hw(const char *iface, int (*approve)(void))
{
    /* sim hw 也可写显式指定的档案，联调须使用独立副本。 */
    if (strcmp(iface, "sim") == 0) {
        g_sim_mode = 1;
        printf("[CNC] ### 仿真模式 + 实机参数档案 ###\n");
    }

    printf("\n==============================================\n");
    printf("     SMC 五轴高端数控系统内核 (V2.0-HW)\n");
    if (g_sim_mode) printf("     [SIMULATION MOTION + HW PROFILE]\n");
    printf("==============================================\n");

    /* 1. 底层初始化 (EventLogger 必须先于 param_store_load,
     *    否则档案回退 WARN 进不了事件环) */
    axis_sys_init();
    Macro_Init();
    SnapshotHub_Init();
    PeriphBus_Init();       /* P0-1: 外围 G/F 信号表 (RT 启动前就绪) */
    EventLogger_Init();     /* P1-b: 事件中心 (须早于 plc_core_init, 同 kernel_init) */
    periph_ai_init();       /* P1.5-1: 外围 AI 通道 */
    plc_core_init();        /* P1: 软 PLC 程序槽 + autoload */
    PreviewStreamer_Init();
    /* 2026-11-27: 激光子系统缺省值 (须早于 11.6 的档案 PDO 布局应用, 否则会被重置)。
     * 此前 rpc_server 路径从不调 laser_ctrl_init, g_laser_cfg 全靠 BSS 零值 —
     * 从站号 0 而非 -1, 实机上互锁 DI 链对 0 号站取数 (恒为 0), DI/DO 位偏移也全是 0。 */
    laser_ctrl_init();

    /* 2. 档案加载 + A/B/C 哨兵校验 (A 级未填 → 拒绝启动, 防 sim 值上实机)。
     *    修复轮 P1-2 (2026-11-24): 显式损坏档案 → load 返回 -1 → 此处
     *    拒绝启动, 不再回退编译期默认走到 SMC_InitAndStart。
     *    实机缺文件同样拒绝启动: load() 对缺文件回编译期默认 (前期实机开发
     *    测试值), 只有 sim / 诊断工具可以带着它继续。cnc_test 入口已有同款
     *    闸门 (main.c), rpc_server 入口此前没有。 */
    if (!g_sim_mode && access(param_store_path(), R_OK) != 0) {
        /* 2026-12-07: 默认路径相对当前工作目录解析, 开机自启/systemd 换 CWD 时最容易
         * 误判"档案缺失"。报错里给出绝对路径与可操作提示。 */
        char abs[1024];
        const char *p = param_store_path();
        char cwd[512];
        if (p[0] == '/') snprintf(abs, sizeof(abs), "%s", p);
        else if (getcwd(cwd, sizeof(cwd))) snprintf(abs, sizeof(abs), "%s/%s", cwd, p);
        else snprintf(abs, sizeof(abs), "%s", p);
        fprintf(stderr, "[CNC][hw] 实机档案缺失或不可读: %s, 拒绝启动\n"
                        "[CNC][hw] 提示: 默认路径相对当前工作目录解析; 开机自启请用 "
                        "SMC_MACHINE_PROFILE 指定绝对路径, 或先用 --init-profile 生成\n",
                abs);
        EventLogger_Push(SEVERITY_FATAL, SOURCE_CONFIG, PS_EV_LOAD_FALLBACK, 3,
                         "profile missing on real machine, startup aborted");
        return -1;
    }
    if (param_store_load() != 0)
        return -1;
    if (param_store_check() != 0)
        return -1;
    const MachineProfile_t *hw = param_store_get();

    /* 3. A1 轴拓扑 (axis_order 顺序 = 房间号分配顺序) */
    for (int i = 0; i < hw->axis_count && i < AXIS_NUM; i++)
        if (SMC_ConfigAxisTopology(hw->axis_order[i], hw->ax[i].is_dual,
                                   hw->ax[i].master_id, hw->ax[i].slave_id) != 0)
            return hw_apply_rejected("is_dual/master_id/slave_id",
                                     hw->axis_order[i][0]);

    /* 4. A2 脉冲当量 (上电时全机静止且位置为 0, 守卫必然通过) */
    for (int i = 0; i < hw->axis_count && i < AXIS_NUM; i++)
        if (SMC_ConfigPulsePerUnit(hw->axis_order[i][0], hw->ax[i].ppu) != 0)
            return hw_apply_rejected("pulse_per_unit", hw->axis_order[i][0]);

    /* 5. A 级轴动力学 (param_store_check 已保证整组必填且合法)。此前未填跳过 apply,
     *    轴带着系统默认 200mm/s 上电, 比档案值宽数倍 */
    for (int i = 0; i < hw->axis_count && i < AXIS_NUM; i++)
        if (SMC_ConfigAxisDynamics(hw->axis_order[i][0], hw->ax[i].dyn_type,
                                   hw->ax[i].max_speed, hw->ax[i].max_acc,
                                   hw->ax[i].max_dec, hw->ax[i].eq_radius) != 0)
            return hw_apply_rejected("axis_type/max_*/eq_radius",
                                     hw->axis_order[i][0]);

    /* 6. B2 五轴运动学 (Head-Head B绕Y/C绕Z 固定构型, 偏置来自档案;
     *    四项任一未填即整组跳过 → RTCP 不可用) */
    if (hw->tool_len != PS_TODO_D && hw->pivot_x != PS_TODO_D
        && hw->pivot_y != PS_TODO_D && hw->pivot_z != PS_TODO_D) {
        double tool_off[3]  = {0.0, 0.0, hw->tool_len};
        double pivot_off[3] = {hw->pivot_x, hw->pivot_y, hw->pivot_z};
        if (SMC_ConfigKinematicsOffset(hw->tool_len, hw->pivot_x,
                                       hw->pivot_y, hw->pivot_z) != 0
            || SMC_ConfigKinematics(KIN_HEAD_HEAD,
                                    g_axis_map['B'-'A'], 1,
                                    g_axis_map['C'-'A'], 2,
                                    tool_off, pivot_off) != 0)
            return hw_apply_rejected("[kinematics]", 0);
    }

    /* 6.5 P0: RTCP 奇异点阈值 (0 = 显式禁用; 哨兵未填跳过 → 编译默认 30.0) */
    if (hw->singularity_rmax != PS_TODO_D)
        SMC_ConfigSingularityRmax(hw->singularity_rmax);

    /* 6.6 P1 (2026-09-04): 双摆头链序 (置于 SMC_ConfigKinematics 之后 —
     *    后者不写 chain_order, 但调用顺序即规范)。0=已交付默认 no-op。 */
    SMC_ConfigKinematicsChain(hw->chain_order);

    /* 7. C 级规划器 (档案值; 回退默认 0.05/500) */
    if (hw->corner_tolerance > 0.0 && hw->max_centripetal_acc > 0.0
        && SMC_ConfigPlannerParams(hw->corner_tolerance, hw->max_centripetal_acc) != 0)
        return hw_apply_rejected("corner_tolerance/max_centripetal_acc", 0);

    /* 8. A3 软限位 (enable=1 的轴) */
    for (int i = 0; i < hw->axis_count && i < AXIS_NUM; i++)
        if (hw->ax[i].sl_enable
            && SMC_ConfigSoftLimit(hw->axis_order[i][0], 1,
                                   hw->ax[i].sl_neg, hw->ax[i].sl_pos) != 0)
            return hw_apply_rejected("soft_limit_neg/pos", hw->axis_order[i][0]);

    /* 8.5 P0: 旋转轴 G90 最短路径解缠绕 (ConfigAxisDynamics 已默认开,
     *        此处应用档案显式值 — ini rot_wrap_enable=0 关闭) */
    for (int i = 0; i < hw->axis_count && i < AXIS_NUM; i++)
        if (hw->ax[i].dyn_type == 1
            && SMC_ConfigRotWrapEnable(hw->axis_order[i][0],
                                       hw->ax[i].rot_wrap_enable) != 0)
            return hw_apply_rejected("rot_wrap_enable", hw->axis_order[i][0]);

    /* 8.6 参考点 (2026-12-03): ref_type 0=上电锚定 (现状) / 1=绝对式 (档案存编码器零位)。
     *     绝对式已标定的轴上电用档案零位 → G53 跨断电固定; 未标定则上电后不建立参考,
     *     待 SMC_SetReference 标定。必须在 SMC_InitAndStart (RT 首周期锚定) 之前。 */
    for (int i = 0; i < hw->axis_count && i < AXIS_NUM; i++)
        if (SMC_ConfigAxisReference(hw->axis_order[i][0], hw->ax[i].ref_type,
                                    hw->ax[i].ref_offset[0], hw->ax[i].ref_offset[1]) != 0)
            return hw_apply_rejected("ref_type/ref_offset_0/1", hw->axis_order[i][0]);

    /* 9. 双驱龙门 (按拓扑自动发现): sync 三值来自档案;
     *    align tol 由 ppu 折算 0.05mm (派生值, 不入档案) */
    for (int i = 0; i < hw->axis_count && i < AXIS_NUM; i++) {
        if (hw->ax[i].is_dual != 1) continue;
        char letter = hw->axis_order[i][0];
        if (hw->ax[i].gs_tol_pulse > 0
            && SMC_ConfigGantrySyncAlarm(letter, 1,
                                         hw->ax[i].gs_tol_pulse,
                                         hw->ax[i].gs_max_err_pulse,
                                         hw->ax[i].gs_err_time_ms) != 0)
            return hw_apply_rejected("gantry_tol/max_err/err_time_ms", letter);
        printf("[hw] 双驱轴 %c: 龙门同步报警 (档案)\n", letter);
    }

    /* 10. A4 Z 安全抬升 (auto_on_alarm 来自档案, 默认 0 — 2026-08-28 实机禁用
     *     自动抬升: 寸动调机期误触发 + DONE 态锁死全轴寸动; 档案改 1 启用,
     *     手动抬升 API 0x0057 不受影响) */
    if (hw->safe_z_mm != PS_TODO_D
        && SMC_ConfigSafeLiftZ('Z', hw->safe_z_mm, hw->lift_speed_mm_s,
                               hw->auto_on_alarm) != 0)
        return hw_apply_rejected("safe_z_mm/lift_speed_mm_s/auto_on_alarm", 'Z');

    /* 11. B 级回零 (v1.5 m35 = 回 WCS 零点运动; 顺序/速度/超时/auto_on_init 来自档案,
     *     hm_speed 0 = 轴 max_speed; auto_on_init=0 手动触发, 失败要人看见。
     *     硬件 home switch 接入后切 1-19) */
    for (int i = 0; i < hw->axis_count && i < AXIS_NUM; i++)
        if (hw->ax[i].hm_enable
            && SMC_ConfigHoming(hw->axis_order[i][0], hw->ax[i].hm_method,
                                hw->ax[i].hm_speed, 0, hw->ax[i].hm_direction,
                                hw->ax[i].hm_timeout_ms) != 0)
            return hw_apply_rejected("homing_*", hw->axis_order[i][0]);
    /* 顺序中的轴已全部由上面的循环按档案值使能 (param_store_check 保证顺序只含
     * homing_enable=1 的轴), ConfigHomingAllEx 在此只登记顺序 */
    if (hw->homing_order[0] != '\0'
        && SMC_ConfigHomingAllEx(hw->homing_order, hw->auto_on_init) != 0)
        return hw_apply_rejected("[homing] order/auto_on_init", 0);

    /* Configure after homing settings. The profile ceiling also applies
     * if a client subsequently changes the runtime gantry tolerance. */
    for(int i=0;i<hw->axis_count && i<AXIS_NUM;i++){
        if(hw->ax[i].is_dual!=1) continue;
        char letter=hw->axis_order[i][0];
        int idx=g_axis_map[letter-'A'];
        double derived=hw->ax[i].ppu*0.05;
        if(idx<0 || idx>=AXIS_NUM || !(derived>=0 && derived<=INT32_MAX)) return -1;
        int tol=hw->ax[i].gs_enable_tol;
        if(tol<0) tol=(int)derived;
        g_axis[idx].pair_limit_configured=1;
        g_axis[idx].pair_limit=tol;
        if(SMC_ConfigGantryAlign(letter,tol,3000)!=0) return -1;
        printf("[hw] %c gantry enable/home limit %d pulses; no automatic squaring\n",
               letter,axis_skew_limit(&g_axis[idx],tol));
    }

    /* 11.5 P0-2 (2026-09-09): 激光互锁规则表 (软 PLC 地基, 数据驱动互锁)
     *     count=0 跳过 = 内核默认 6 路链 (laser_ctrl.c bit_di_* 固定映射);
     *     越界已被 param_store 解析层拒绝, 此处 min() 双保险 */
    if (hw->laser_il_count > 0) {
        LaserIlRule_t rules[LASER_IL_MAX];
        int n = (hw->laser_il_count < LASER_IL_MAX) ? hw->laser_il_count : LASER_IL_MAX;
        for (int i = 0; i < n; i++) {
            rules[i].bit      = (uint8_t)hw->laser_il_bit[i];
            rules[i].reserved = 0;
            rules[i].mask     = (uint16_t)hw->laser_il_mask[i];
        }
        if (SMC_ConfigLaserInterlock(rules, n) != 0)
            return hw_apply_rejected("[laser_interlock]", 0);
    }

    /* 11.6 P0-4a (2026-09-10): 激光 I/O 端子 PDO 布局 (选型适配骨架)
     *     默认 EL 级 16-bit; 换端子 = 改档案 [laser_io], 内核代码不动 */
    if (SMC_ConfigLaserPdoLayout((uint8_t)hw->laser_io_di_off, (uint8_t)hw->laser_io_di_bytes,
                                 (uint8_t)hw->laser_io_do_off, (uint8_t)hw->laser_io_do_bytes,
                                 (uint8_t)hw->laser_io_ao_off, (uint8_t)hw->laser_io_ao_stride,
                                 NULL) != 0)
        return hw_apply_rejected("[laser_io]", 0);

    /* 11.7 MPG 手轮 (2026-12-02): 共享快照初始化 + 档案 [mpg] 应用。
     *     须早于 RT 线程启动 (mpg_shared_init 置 epoch=1, RT 首拍对齐基线) */
    mpg_shared_init();
    if (SMC_MpgConfigure(hw->mpg_vel_mode, hw->mpg_accel_fraction, hw->mpg_enable) != 0)
        return hw_apply_rejected("[mpg]", 0);
    {
        MpgShared_t s;
        mpg_read_current(&s);
        s.scale_mm = hw->mpg_scale_default_mm;   /* scale=0 注入沿用档案默认 */
        mpg_commit(&s);
    }
    printf("[hw] MPG: enable=%d vel_mode=%d accel_fraction=%.2f scale_default=%.4f\n",
           hw->mpg_enable, hw->mpg_vel_mode, hw->mpg_accel_fraction,
           hw->mpg_scale_default_mm);
    /* M2 (2026-12-04): USB 物理手轮 hidraw 轮询线程 (档案 [mpg] usb_enable=1 启用)。
     *     非实时线程, 只经 mpg_read_current/mpg_commit 写 g_mpg_shared;
     *     启动失败不影响内核 (虚拟注入通道照常可用)。 */
    if (hw->mpg_usb_enable) {
        if (mpg_usb_start() != 0)
            printf("[hw] MPG USB: 线程启动失败 (手轮不可用, 虚拟注入不受影响)\n");
    } else {
        printf("[hw] MPG USB: 未启用 (档案 [mpg] usb_enable=0)\n");
    }
    /* M2 (2026-12-05): 实机 MPG 轨迹 CSV (排障用, MPG_TRACE=1 启用; 非实时只读采样) */
    {
        const char *tr = getenv("MPG_TRACE");
        if (tr && atoi(tr) == 1) {
            if (mpg_trace_start(0) != 0)
                printf("[hw] MPG TRACE: 启动失败 (不影响内核)\n");
        }
    }

    /* 11.6b P1.5-1 (2026-09-14): 外围 AI 通道 (默认未配置, count=0 跳过) */
    if (hw->periph_ai_count > 0 && hw->periph_ai_slave >= 0) {
        if (SMC_ConfigPeriphAi(hw->periph_ai_slave, hw->periph_ai_off,
                               hw->periph_ai_stride, hw->periph_ai_count,
                               hw->periph_ai_fs) != 0)
            return hw_apply_rejected("[periph_ai]", 0);
    }

    /* 11.7 P0-4a: 期望拓扑表 (空表 = 不校验; 配置后 bring-up 失配拒绝进 OP,
     *     防 slave_id 按位置漂移)。必须在 SMC_InitAndStart (ecat_bringup) 之前 */
    if (hw->ecat_topo_count > 0) {
        EcatTopoExpect_t topo[ECAT_TOPO_MAX];
        int n = (hw->ecat_topo_count < ECAT_TOPO_MAX) ? hw->ecat_topo_count : ECAT_TOPO_MAX;
        for (int i = 0; i < n; i++) {
            topo[i].vendor  = hw->ecat_topo_vendor[i];
            topo[i].product = hw->ecat_topo_product[i];
        }
        ecat_set_expected_topo(topo, n);
    }

    /* 11.8 Phase 1 (2026-11-23): 机械轴限位输入来源 ([limit_src] → runtime 表)
     *     供 RPC 0x008C 诊断查询; 换站 = 改档案重启进程, 代码零改动。
     *     诊断来源为伺服仿真输入或 GL10 实机采样，映射结果供查询。
     *     kernel_init (非 hw 路径) 不 apply → 表保持零初始化 = 全 UNCONFIGURED */
    if (param_store_apply_limits() != 0) return -1;

    /* 11.9 激光 I/O 站号 (2026-11-27): 实机未接入激光 I/O 端子, 保持 -1 = 未配置 —
     *    互锁链明确不启用, 待接入后经 RPC 0x0050 配置。
     *    仿真 (含 sim hw): 与 cnc_test 一致配置 (0,0,0), 激光状态字段与注入链路照常可测。 */
    if (g_sim_mode) SMC_ConfigLaserIO(0, 0, 0);

    /* 12. 启动内核 (实机 = EtherCAT 组态 + CiA402 使能; sim = 软件驱动) */
    if (approve && !approve()) return -1;
    if (SMC_InitAndStart(iface) != 0) {
        fprintf(stderr, "[CNC] 内核启动失败\n");
        return -1;
    }
    (void)SMC_WaitServoSettled(1000);
    printf("[CNC][hw] 内核就绪 (实机参数档案)\n");

    puts("[hw] 请核对各轴 G53 参考状态和 G54 工件零点");
    return 0;
}

/* =====================================================================
 *  profile_init —— 实机档案自助初始化 (--init-profile, 2026-12-07)
 *
 *  解决死锁: 实机缺档案 → kernel_init_hw 拒启 → 进程进不去 → param_store 的
 *  "首次变更自动生成" 永远触发不了。本入口只枚举总线 (不使能伺服 / 不进 OP /
 *  不起 RT 线程), 把"编译期默认 + 实测拓扑"写成一份档案, 之后正常启动即可。
 *
 *  刻意不做的事 (猜错会撞机, 必须人工核对):
 *    · 不猜 轴↔站 映射: [axis.*] 的 master_id/slave_id 沿用档案/默认值
 *    · 不猜 pulse_per_unit / max_speed / max_acc / max_dec / soft_limit_*
 *    · 不写 [limit_src]: 未配置 = 无越程保护, 必须现场接线后人工填
 * ===================================================================== */
// @Context: Non-RealTime (独立工具进程, 不创建 RT 线程)
// @Safe: SOEM 枚举 + 文件 I/O 均允许。
int profile_init(const char *iface)
{
    static ecx_contextt bus;   /* 专用上下文: 不碰 ecat_core 的 ctx, 绝不起 RT */
    uint32_t vendor[PS_ECAT_TOPO_MAX], product[PS_ECAT_TOPO_MAX];
    int n = 0;

    /* 缺文件 → 编译期默认 (load 返回 0); 显式损坏 → -1, 此时不能覆盖, 让人先修 */
    if (param_store_load() != 0) {
        fprintf(stderr, "[init-profile] 现有档案损坏或不可读, 请先删除/修复后再运行\n");
        return 1;
    }
    if (!ecx_init(&bus, iface)) {
        fprintf(stderr, "[init-profile] 无法打开 EtherCAT 网卡 %s\n", iface);
        return 1;
    }
    if (ecx_config_init(&bus) <= 0) {
        fprintf(stderr, "[init-profile] 总线枚举失败 (从站未上电 / 接线 / 网卡选错?)\n");
        ecx_close(&bus);
        return 1;
    }
    for (int i = 1; i <= bus.slavecount && n < PS_ECAT_TOPO_MAX; ++i) {
        ec_slavet *s = &bus.slavelist[i];
        printf("[init-profile] station=%d vendor=%08X product=%08X revision=%08X %s\n",
               i, (unsigned)s->eep_man, (unsigned)s->eep_id, (unsigned)s->eep_rev, s->name);
        vendor[n]  = s->eep_man;
        product[n] = s->eep_id;
        n++;
    }
    ecx_close(&bus);
    if (!n) {
        fprintf(stderr, "[init-profile] 未发现任何从站\n");
        return 1;
    }

    param_store_notify_ecat_topo(vendor, product, n);   /* 写入即存 */
    if (param_store_save() != 0)
        fprintf(stderr, "[init-profile] 落盘失败 (权限/磁盘?), 请检查 %s 的写权限\n",
                param_store_path());

    printf("\n[init-profile] 已写入 %d 站期望拓扑, 档案: %s\n", n, param_store_path());

    /* ---- 双驱交叉校验 + 候选提示 (2026-12-07) ----
     * 主流做法 (LinuxCNC gantrykins / Siemens MD37100 / Fanuc Tandem / TwinCAT
     * P-AXIS-00070) 一律是"参数显式声明主从 + 启动校验", 没有自动识别 ——
     * 从站无法自证归属, 猜错会扭龙门。故此处只做校验与提示, 绝不自动写 is_dual。 */
    {
        const MachineProfile_t *hw = param_store_get();
        int declared_pairs = 0;
        if (hw) {
            for (int i = 0; i < hw->axis_count && i < AXIS_NUM; ++i) {
                if (hw->ax[i].is_dual != 1) continue;
                const int m = hw->ax[i].master_id, s = hw->ax[i].slave_id;
                const char *name = hw->axis_order[i];
                declared_pairs++;
                if (m < 1 || m > n || s < 1 || s > n) {
                    printf("[init-profile] ✗ %s 轴声明双驱 主%d/从%d, 但总线上只有 %d 站\n",
                           name, m, s, n);
                } else if (vendor[m - 1] != vendor[s - 1] || product[m - 1] != product[s - 1]) {
                    printf("[init-profile] ✗ %s 轴声明双驱 主%d/从%d, 但两站型号不同 "
                           "(%08X/%08X vs %08X/%08X) — 请核对\n",
                           name, m, s, vendor[m - 1], product[m - 1],
                           vendor[s - 1], product[s - 1]);
                } else {
                    printf("[init-profile] ✓ %s 轴双驱 主%d/从%d 与实测拓扑一致 (%08X/%08X)\n",
                           name, m, s, vendor[m - 1], product[m - 1]);
                }
            }
        }
        /* 候选提示: 站号相邻 + 同型号, 且尚未被任何轴声明为双驱对 */
        for (int i = 0; i + 1 < n; ++i) {
            if (vendor[i] != vendor[i + 1] || product[i] != product[i + 1]) continue;
            int taken = 0;
            if (hw) {
                for (int a = 0; a < hw->axis_count && a < AXIS_NUM; ++a) {
                    if (hw->ax[a].is_dual != 1) continue;
                    if ((hw->ax[a].master_id == i + 1 && hw->ax[a].slave_id == i + 2)
                        || (hw->ax[a].master_id == i + 2 && hw->ax[a].slave_id == i + 1))
                        taken = 1;
                }
            }
            if (taken) continue;
            printf("[init-profile] ? 站 %d 与站 %d 同型号且站号相邻, 可能是双驱主从对\n",
                   i + 1, i + 2);
            printf("[init-profile]   若确认, 请人工在档案中写 (本工具不自动写, 猜错会扭龙门):\n");
            printf("[init-profile]     [axis.<X>] is_dual=1 master_id=%d slave_id=%d\n",
                   i + 1, i + 2);
        }
        if (!declared_pairs)
            printf("[init-profile] 提示: 档案未声明任何双驱轴 (is_dual=1)。若本机有龙门,\n"
                   "[init-profile]       漏配会让从站被当独立轴 → 扭龙门, 必须人工声明。\n");
    }

    printf("[init-profile] ⚠ 上机前必须人工核对 (本工具不猜, 猜错会撞机):\n");
    printf("  1. [axis.*] master_id/slave_id 是否与上面站号一致 (双驱轴需主+从两个站)\n");
    printf("  2. [axis.*] pulse_per_unit / max_speed / max_acc / max_dec 是否为实机值\n");
    printf("  3. [axis.*] soft_limit_* 是否为实测行程 (未启用则由硬限位兜底)\n");
    printf("  4. [kinematics] tool_len / pivot_* 是否为实测 (未填齐则 RTCP 不可用)\n");
    printf("  5. [limit_src] 硬限位来源: 本工具不写, 未配置 = 无越程保护\n");
    return 0;
}
