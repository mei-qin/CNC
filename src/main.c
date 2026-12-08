#include <math.h>
#include <poll.h>
#include <signal.h>
#include <termios.h>
#include "machine_start.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <ctype.h>
#include <stdatomic.h>
#include "param_store.h"
#include "overtravel.h"
#include "global_def.h"
#include "axis_ctrl.h"
#include "kinematics.h"
#include "smc_api.h"
#include "macro_eval.h"   // 宏变量环境初始化
#include "sim_drive.h"    // g_sim_rt_cycle (RT cycle 诊断)
#include "event_logger.h" // P0 (2026-09-02): cnc_test 事件落盘 (对齐 rpc_server 两入口)
#include "mpg.h"         // M2 (2026-12-05): 手轮共享快照 (mpg_shared_init)
#include "mpg_usb.h"     // M2 (2026-12-05): USB 物理手轮 hidraw 设备层
#include "mpg_trace.h"   // M2 (2026-12-05): 实机 MPG 轨迹 CSV 采样器 (MPG_TRACE=1 启用)

// ============================================================================
// 动态轴坐标信息构建（安全 snprintf 拼接，防溢出）
// ============================================================================
static const char g_axis_letters[] = "XYZABCUVW";

static void build_axis_info_str(char* buf, int buf_size) {
    int offset = 0;
    buf[0] = '\0';
    for(int i = 0; g_axis_letters[i] != '\0'; i++) {
        char letter = g_axis_letters[i];
        if(!SMC_IsAxisConfigured(letter)) continue;
        double pos = SMC_GetLogicalPos(letter);
        int idx = g_axis_map[letter - 'A'];
        const char *unit = (g_axis[idx].axis_type == 1) ? "\xc2\xb0" : "mm";
        int remaining = buf_size - offset;
        if(remaining <= 1) break;
        int written = snprintf(buf + offset, remaining,
                                "%c:%8.3f %s  ", letter, pos, unit);
        if(written < 0 || written >= remaining) break;
        offset += written;
    }
}

// ============================================================================
// 辅助函数：阻塞等待运动完成，并实时刷新动态状态栏
// ============================================================================

// 诊断: cycle 速率计算 (每次 print_status_line 调用时计算增量)
// 显示格式: cyc_rt=N (delta_cycles / delta_ms ≈ kHz)
static uint64_t g_last_cycle = 0;
static double   g_last_ts_sec = 0.0;
static int      g_sim_debug = -1;   // -1=未初始化, 0=简洁, 1=详细诊断

extern _Atomic int g_sys_alarm_state;

/* 停机请求 (2026-12-04): 信号处理函数只置标志 (async-signal-safe), 关机动作由
 * main 收尾调用 SMC_Close。此前本进程没有处理函数: Ctrl-C/kill 直接杀进程,
 * RT 线程随之消失, 驱动器只能等总线超时掉力矩 → 伺服中断报警。 */
// @Context: signal handler (async, 非 RT 上下文)
// @Danger: 只允许 sig_atomic_t 写, NO PRINTF, NO MALLOC, NO LOCK.
static volatile sig_atomic_t g_quit_signal = 0;
static void on_quit_signal(int sig) { (void)sig; g_quit_signal = 1; }

static double monotonic_ts_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec / 1e9;
}

static void print_status_line(void) {
    char status_str[16];
    char axis_info[256];
    SMC_GetSystemStatusStr(status_str, sizeof(status_str));
    build_axis_info_str(axis_info, sizeof(axis_info));
    int q_cnt = SMC_GetQueueCount();

    // 首次调用时读 env (默认简洁模式)
    if (g_sim_debug < 0) {
        const char *env = getenv("SIM_RT_DEBUG");
        g_sim_debug = env ? atoi(env) : 0;
    }

    // RT cycle 速率 (轻量监控, 默认显示)
    uint64_t cur_cycle = atomic_load(&g_sim_rt_cycle);
    double   cur_ts    = monotonic_ts_sec();
    double   dt        = cur_ts - g_last_ts_sec;
    double   cyc_khz   = (dt > 1e-6) ? (cur_cycle - g_last_cycle) / dt / 1000.0 : 0.0;
    g_last_cycle = cur_cycle;
    g_last_ts_sec = cur_ts;

    int alarm = atomic_load(&g_sys_alarm_state);

    if (g_sim_debug) {
        // 详细诊断模式 (SIM_RT_DEBUG=1): 显示 S 曲线 phase + feedhold 状态机
        int    ph     = g_interpolator.current_phase;
        double vt     = g_interpolator.virtual_time_ms;
        double T7     = g_interpolator.T7;
        int    is_mv  = g_interpolator.is_moving;
        double tscal  = g_interpolator.time_scale;
        int    hstate = g_interpolator.hold_state;     // 0=NORMAL 1=BRAKING 2=PAUSED 3=RESUMING
        int    pausereq = g_interpolator.pause_request;
        int    op_ready = g_all_axis_op_ready;

        printf("\r\033[K[%-5s] Q:%3d | cyc=%llu (%.2fkHz) ALM=%d | "
               "ph=%d vt=%.1f/%.1f mv=%d ts=%.2f hs=%d pr=%d op=%d | %s",
               status_str, q_cnt,
               (unsigned long long)cur_cycle, cyc_khz, alarm,
               ph, vt, T7, is_mv, tscal, hstate, pausereq, op_ready, axis_info);
    } else {
        // 简洁模式 (默认): Q + cycle 速率 + 报警 + 坐标
        printf("\r\033[K[%-5s] Q:%3d | cyc=%llu (%.2fkHz) ALM=%d | %s",
               status_str, q_cnt,
               (unsigned long long)cur_cycle, cyc_khz, alarm, axis_info);
    }
    fflush(stdout);
}

void wait_and_print_status() {
    usleep(100000);
    int timeout_s = 0;
    while(SMC_IsParserRunning() || !SMC_IsMotionDone()) {
        if(g_quit_signal) break;      /* Ctrl-C: 不再等这一段跑完, 直接走优雅下电 */
        if(overtravel_locked()) break;
        print_status_line();
        usleep(50000);
        if (++timeout_s > 1200) {  /* 50ms * 1200 = 60s */
            printf("\n[警告] 等待运动完成超时 (60s), 强制返回菜单\n");
            break;
        }
    }
    print_status_line();
    printf("\n");
}

static int legacy_sim(char **argv)
{
    // ---- 仿真模式检测 ----
    if (strcmp(argv[1], "sim") == 0) {
        g_sim_mode = 1;
        printf("[SIM] *** 纯软件仿真模式已激活 ***\n");
    }

    printf("\n==============================================\n");
    printf("     SMC 五轴高端数控系统内核 (V2.0) \n");
    if (g_sim_mode) printf("     [SIMULATION MODE - 无真实硬件]\n");
    printf("==============================================\n");

    // ==========================================
    // 1. 系统底层内存与互斥锁初始化
    // ==========================================
    axis_sys_init();

    // ==========================================
    // 1.1 激光切割子系统初始化 (Phase A)
    // 默认 slave_id = -1 即"未配置激光"; RT 路径会安全跳过 PDO 输出
    // 用户接激光硬件时通过 SMC_ConfigLaserIO/DOBits/DIBits/AOChannels/Range 显式启用
    // ==========================================
    laser_ctrl_init();
    /* 与 rpc_server 的 kernel_init_hw 对齐: 只在 sim 下配 0 (启用激光状态字段输出)。
     * 实机绝不能配 0 —— slave_id 的"未配置"是 -1, 0 会被当成从站 0, 而 SOEM 里
     * slavelist[0].outputs/inputs 指向整组 IOmap 基址 = 站1(C 轴) 的控制字/状态字:
     *   - laser_rt_flush_pdos 每周期把 do_val 写进 C 轴控制字 (清 0 → 掉使能)
     *   - laser_rt_safety_gate 把 C 轴状态字当互锁 DI (ready/switch-on 位被误判成
     *     门开/软急停/激光 ALM) → 每周期 laser_emergency_kill + g_sys_alarm_state=1 */
    if (g_sim_mode) SMC_ConfigLaserIO(0, 0, 0);

    // ==========================================
    // 1.5 宏变量环境初始化（#500-#999 永久区清零，避免上电随机值）
    // ==========================================
    Macro_Init();

    // P0 (2026-09-02): 事件持久化 — cnc_test sim 路径补齐 (rpc_server 两入口已有)。
    // 否则 0x0024/0x0025/0x0026 等测试核验事件只进内存 ring, 不落 event_logs/。
    EventLogger_Init();

    // ==========================================
    // 2. 硬件拓扑配置（字母化 API，底层自动分配房间号）
    // ==========================================
    // 2026-12-07: 本路径不读档案的拓扑/PPU/动力学 (只 param_store_apply_limits 生效),
    // Y 被写死为双驱(主3/从4)。需要与现场档案一致请用 `sim hw` (kernel_init_hw)。
    printf("[cnc_test] 提示: 未带 hw 参数 → 拓扑/PPU/动力学为硬编码默认"
           "(X=5 Y=双驱3+4 Z=6 C=1 B=2); 需要档案一致请用 `sim hw`\n");
    SMC_ConfigAxisTopology("X", 0, 5, 0);
    SMC_ConfigAxisTopology("Y", 1, 3, 4); // Y轴双驱 (主站3, 从站4)
    SMC_ConfigAxisTopology("Z", 0, 6, 0);
    SMC_ConfigAxisTopology("C", 0, 1, 0);
    SMC_ConfigAxisTopology("B", 0, 2, 0);

    // ==========================================
    // 3. 脉冲当量配置 (1 单位对应多少个脉冲)
    // ==========================================
    SMC_ConfigPulsePerUnit('X', 10000.0);   // 1 mm = 10000 脉冲
    SMC_ConfigPulsePerUnit('Y', 10000.0);   // 1 mm = 10000 脉冲
    SMC_ConfigPulsePerUnit('Z', 1000.0);    // 1 mm = 1000 脉冲
    SMC_ConfigPulsePerUnit('C', 2777.7778); // 1 度 = 2777.8 脉冲
    SMC_ConfigPulsePerUnit('B', 2777.7778); // 1 度 = 2777.8 脉冲

    // ==========================================
    // 4. 动力学约束与量纲护城河配置
    // 参数: (轴字母, 类型[0线/1旋], 最大速度, 最大加速度, 最大减速度, 等效半径)
    // ==========================================
    SMC_ConfigAxisDynamics('X', 0, 50.0, 200.0, 200.0, 0.0);
    SMC_ConfigAxisDynamics('Y', 0, 50.0, 200.0, 200.0, 0.0);
    SMC_ConfigAxisDynamics('Z', 0, 30.0, 100.0, 100.0, 0.0); // Z轴带主轴较重，参数保守

    // 旋转轴 (速度 度/s, 加速度 度/s^2, 等效半径 mm)
    SMC_ConfigAxisDynamics('C', 1, 18.0, 72.0, 72.0, 50.0);
    SMC_ConfigAxisDynamics('B', 1, 18.0, 72.0, 72.0, 80.0);

    // ==========================================
    // 4.5 启动通用五轴运动学引擎 (Kinematics Chain)
    // ==========================================
    // 假设：刀具长度 150mm，上方 B 轴旋转中心离下方 C 轴旋转中心的高度差为 200mm
    double tool_off[3]  = {0.0, 0.0, 150.0};
    double pivot_off[3] = {0.0, 0.0, 200.0};

    // 配置为 Head-Head 构型：
    // 第 1 旋转轴：B 轴 (映射表找索引)，绕 Y 轴旋转 (1)
    // 第 2 旋转轴：C 轴 (映射表找索引)，绕 Z 轴旋转 (2)
    SMC_ConfigKinematicsOffset(150.0, 0.0, 0.0, 200.0); // 供记录用
    SMC_ConfigKinematics(KIN_HEAD_HEAD, 
                         g_axis_map['B'-'A'], 1, 
                         g_axis_map['C'-'A'], 2, 
                         tool_off, pivot_off);

    // ==========================================
    // 5. 规划器参数与安全预警配置
    // ==========================================
    SMC_ConfigPlannerParams(0.05, 500.0);
    SMC_ConfigGantrySyncAlarm('Y', 1, 1000, 8000, 100); // Y 轴龙门同步防撕裂
    SMC_ConfigSoftLimit('Z', 1, -500.0, 200.0);          // Z 轴防撞软限位 (放宽以适应RTCP逆解)
    // P0 (2026-09-02): 旋转轴软限位 — 与 rpc_server.c kernel_init / param_store.c
    // ps_default_profile 三处同步, 值以 param_store.c 为单一权威 (C±730°/B±110°)
    SMC_ConfigSoftLimit('C', 1, -730.0, 730.0);          // C 轴 (允两圈冗余)
    SMC_ConfigSoftLimit('B', 1, -110.0, 110.0);          // B 轴 (摆头行程)

    // ==========================================
    // 5.5 MPG 手轮 (2026-12-05): 共享快照初始化 + 虚拟注入配置 + USB 手轮线程
    //     须早于 SMC_InitAndStart (RT 首拍对齐基线; mpg_shared_init 置 epoch=1)。
    //     SMC_MpgConfigure 走 param_store_notify_mpg: vel_mode=0 / accel=0.5 与档案
    //     默认等值 → 早退, 不回写 machine_profile.ini。
    //     USB 线程用 MPG_USB_ENABLE=1 门控 (与 rpc_server 非 hw 路径同款)。
    // ==========================================
    mpg_shared_init();
    SMC_MpgConfigure(0, 0.5, 1);
    {
        MpgShared_t s;
        mpg_read_current(&s);
        s.scale_mm = 0.01;
        mpg_commit(&s);
    }
    {
        const char *usb = getenv("MPG_USB_ENABLE");
        if (usb && atoi(usb) == 1) {
            if (mpg_usb_start() != 0)
                printf("[系统] MPG USB: 线程启动失败 (手轮不可用, 虚拟注入不受影响)\n");
        }
        /* M2 (2026-12-05): MPG 轨迹 CSV (排障用, 非实时只读采样) */
        const char *tr = getenv("MPG_TRACE");
        if (tr && atoi(tr) == 1) {
            if (mpg_trace_start(0) != 0)
                printf("[系统] MPG TRACE: 启动失败 (不影响内核)\n");
        }
    }

    // ==========================================
    // 6. 启动 EtherCAT 内核
    // ==========================================
    if (param_store_load() || param_store_apply_limits()) return 1;
    for(const char *p="ZXYBC";*p;p++)
        if(SMC_ConfigHoming(*p,35,10,0,1,30000)) return 1;
    if(SMC_ConfigGantryAlign('Y',500,3000)||SMC_ConfigHomingAllEx("ZXYBC",0)) return 1;
    if (SMC_InitAndStart(argv[1]) != 0) {
        return -1;
    }

    if(!g_all_axis_op_ready) (void)SMC_WaitServoSettled(1000);
    if(!g_all_axis_op_ready) return 0;

    printf("\n[系统] 上电物理原点已锚定 (G53 机械坐标建立)。\n");

    // 默认给当前位置设一个 G54 工件原点，方便直接跑代码
    SMC_SetZero(SMC_AXIS_ALL);
    sleep(1);
    printf("[系统] G54 逻辑坐标系初始化完毕！准备接受操作员指令。\n");

    // ==========================================
    return 0;
}

// @Context: Non-RT commissioning console only. Read whole commands so
// malformed arguments cannot become the next menu selection.
static int line(const char *prompt, char buf[256])
{
    fputs(prompt,stdout);
    fflush(stdout);
    if(!fgets(buf,256,stdin)) return 0;
    char *end=strchr(buf,'\n');
    if(!end){
        int c;
        while((c=getchar())!=EOF && c!='\n') {}
        buf[0]=0;
        puts("输入过长或不完整");
    } else *end=0;
    return 1;
}

// @Context: Non-RT, before EtherCAT startup. Never sample a PDO here.
static int approve_start(void)
{
    char b[256];
    printf("实机档案 %s，自动回零=%d\n",param_store_path(),param_store_get()->auto_on_init);
    for(int i=0;i<AXIS_NUM;i++){
        AxisCtrl_t *a=&g_axis[i];
        if(!a->slave_count) continue;
        printf("%s PPU=%.4f %s 站%d",a->axis_name,a->pulse_per_unit,
               a->ref_type?"绝对":"上电锚定",a->slave_ids[0]);
        if(a->slave_count==2) printf("/%d",a->slave_ids[1]);
        for(int d=0;d<2;d++){
            LimitSrcCfg_t c=(*limit_map_runtime())[i][d];
            printf(" %c限位%s",d?'-':'+',c.configured && c.stop_distance>0?
                   "已配置保护":"无越程制动");
        }
        puts("");
    }
    puts("启动将请求伺服使能，请核对接线、急停、参考方式和自动回零设置。");
    return line("输入 ENABLE 继续: ",b) && !strcmp(b,"ENABLE");
}

static void limits(void)
{
    SmcLimitDiagEntry_t e[2*AXIS_NUM];
    const char *state[]={"未配置","未知","正常","触发"};
    const char *pin[]={"-","DI1","DI2","DI3","DI4","NL","PL"};
    if(SMC_QueryLimitDiag(e)!=0){ puts("读取失败"); return; }
    for(int j=0;j<2*AXIS_NUM;j++){
        int i=j/2,d=j%2;
        LimitSrcCfg_t c=(*limit_map_runtime())[i][d];
        printf("%s%c %s ",g_axis[i].axis_name,d?'-':'+',state[e[j].result]);
        if(c.configured){
            printf("站%d ",c.slave);
            if(limit_is_gl10(c.input)) printf("GL10_CH%d",c.input-LMIN_GL10_CH1+1);
            else printf("%s",pin[c.input]);
            printf(" %s raw=%08x 预算=%g %s alarm=0x%x",
                c.input==LMIN_NL||c.input==LMIN_PL?"功能位":c.active_high?"高有效":"低有效",
                e[j].raw_word,c.stop_distance,c.stop_distance>0?"保护":"仅监视",
                overtravel_alarm_state(i,d));
        }
        puts("");
    }
}

static void inspect(int mode)
{
    SmcRefState_t r[AXIS_NUM];
    SMC_GetReference(r);
    for(int i=0;i<AXIS_NUM;i++){
        AxisCtrl_t *a=&g_axis[i];
        if(!a->slave_count) continue;
        if(mode==9 && a->slave_count!=2) continue;
        printf("%s ",a->axis_name);
        if(mode==8){
            for(int k=0;k<a->slave_count;k++){
                int64_t v=atomic_load(&a->encoder_sample[k]);
                printf("站%d ",a->slave_ids[k]);
                if(v) printf("raw=%lld ",(long long)(v-1+INT32_MIN));
                else printf("无有效反馈 ");
            }
        } else if(mode==9){
            int64_t v=atomic_load(&a->pair_skew);
            if(v==INT64_MAX) printf("偏差未知");
            else printf("主减从=%lld 脉冲 (%g 轴单位)",(long long)v,v/a->pulse_per_unit);
            if(a->pair_limit_configured)
                printf(" 使能阈值=%d",axis_skew_limit(a,a->pair_limit));
        } else if(mode==11){
            /* 上电=本次 bring-up 首周期锚定的实测位置 (轴单位)。两次上下电之间不动
             * 机床, 两次读数相同 = 编码器断电保持 (绝对式), 不同 = 增量式。
             * 逐站原始脉冲 (0x6064) 用菜单 8; 该值在轴未动时等于上电读数。 */
            printf("%s referenced=%d calibrated=%d G53指令=%g 上电=%.4f offset=%d",
                r[i].type?"绝对":"上电锚定",r[i].referenced,r[i].calibrated,r[i].pos,
                r[i].powerup_pos,r[i].offset[0]);
            if(a->slave_count==2) printf(",%d",r[i].offset[1]);
        } else {
            printf("PPU=%.4f 软限位%s [%g,%g]",a->pulse_per_unit,
                   axis_sl_active(a)?"生效":a->enable_soft_limit?"待建立参考":"关闭",
                   a->soft_limit_neg,a->soft_limit_pos);
        }
        puts("");
    }
    if(mode==12) limits();
}

// @Context: Non-RT. Require two consecutive repeats before motion. The
// independent RT expiry also stops retreat if this process stops polling.
static void retreat(void)
{
    char b[256],axis,extra;
    int dir;
    double speed;
    struct termios saved,raw;
    if(!overtravel_locked() || tcgetattr(0,&saved)){
        puts("需要越程锁定及交互终端，先检查输入并申请复位"); return;
    }
    if(!line("轴 反向方向(-1/1) 速度(轴单位/s): ",b) ||
       sscanf(b," %c%d%lf %c",&axis,&dir,&speed,&extra)!=3 ||
       (dir!=1 && dir!=-1) || !isfinite(speed) || speed<=0) return;
    axis=toupper((unsigned char)axis);
    if(axis<'A'||axis>'Z'||!SMC_IsAxisConfigured(axis)) return;
    int i=g_axis_map[axis-'A'];
    puts("按住小写 r 连发退限，其他键停止。断续超过150周期停止，松键有延迟。");
    raw=saved;
    raw.c_lflag &= ~(ICANON|ECHO|ISIG);
    raw.c_cc[VMIN]=1;
    raw.c_cc[VTIME]=0;
    if(tcsetattr(0,TCSAFLUSH,&raw)) return;
    int seen=0,moving=0;
    struct pollfd p={0,POLLIN,0};
    for(;;){
        int n=poll(&p,1,seen?150:5000);
        if(!n && seen && !moving){ seen=0; continue; }
        char key;
        if(n!=1 || p.revents!=POLLIN || read(0,&key,1)!=1 || key!='r') break;
        if(!seen){ seen=1; continue; }
        if(!moving){
            // Dedicated retreat cannot fall through to ordinary JOG on unlock.
            overtravel_console_hold(1);
            if(!SMC_IsServoAxisReady(i)||overtravel_retreat(i,dir,speed)){
                puts("退限被拒绝，请检查参考、方向、报警与复位状态"); break;
            }
            moving=1;
        } else if(!overtravel_moving() || !overtravel_console_hold(0)) break;
    }
    overtravel_stop_retreat();
    tcsetattr(0,TCSAFLUSH,&saved);
    puts("退限请求已撤销，请核对反馈和限位");
}

int main(int argc,char **argv)
{
    if(argc<2 || argc>3 || (argc==3 && strcmp(argv[2],"hw"))){
        puts("cnc_test <网卡> [hw] | sim [hw]"); return 1;
    }
    setvbuf(stdin,NULL,_IONBF,0);
    setvbuf(stdout,NULL,_IOLBF,0);

    /* Ctrl-C / kill / 终端断开 → 优雅下电 (2026-12-04)。
     * 显式不设 SA_RESTART: 阻塞中的 fgets() 以 EINTR 返回 NULL → line() 返回 0
     * → main 跳出菜单 → SMC_Close() 走完整的抱闸/CiA402 降级时序。 */
    // @Context: Non-RT main thread, 启动早期
    {
        struct sigaction sa;
        memset(&sa, 0, sizeof(sa));
        sa.sa_handler = on_quit_signal;
        sigemptyset(&sa.sa_mask);
        sigaction(SIGINT,  &sa, NULL);
        sigaction(SIGTERM, &sa, NULL);
        sigaction(SIGHUP,  &sa, NULL);
    }

    int sim=!strcmp(argv[1],"sim");
    char b[256],axis,extra;
    if(sim && argc==3) printf("仿真档案 %s，显式指定时标定可写入，请使用副本。\n",param_store_path());
    if(!sim){
        if(access(param_store_path(),R_OK)){ perror("无法读取实机档案"); return 1; }
    }
    if((sim && argc==2 ? legacy_sim(argv) : kernel_init_hw(argv[1],sim?NULL:approve_start))) return 1;
    if(g_quit_signal){   /* 启动/使能期间就收到信号: 伺服已上电, 仍须走优雅下电 */
        puts("\n[系统] 启动期间收到退出信号, 开始优雅下电...");
        SMC_Close();
        return 0;
    }
    inspect(12);
    inspect(11);
    for(;;){
        if(g_quit_signal) break;      /* Ctrl-C/SIGTERM: 收尾走 SMC_Close 优雅下电 */
        puts("\n1 回工件零点  2 设置工件零点  3 相对移动  4 G代码  5 制动测试  6 按配置回零\n"
             "7 实时限位  8 编码器脉冲  9 双驱偏差  10 机械参考标定  11 参考状态\n"
             "12 软硬限位配置  13 报警复位  14 反向退限  0 退出");
        if(sim) puts("15 模拟GL10输入");
        int op;
        if(!line("选择> ",b)) break;
        if(sscanf(b,"%d %c",&op,&extra)!=1) continue;
        if(!op) break;
        double x,v;
        switch(op){
        case 1: SMC_GoZero(SMC_AXIS_ALL,1500); wait_and_print_status(); break;
        case 2: SMC_SetZero(SMC_AXIS_ALL); break;
        case 3:
            if(!line("轴(*全轴) 位移 速度(轴单位/s): ",b) ||
               sscanf(b," %c%lf%lf %c",&axis,&x,&v,&extra)!=3 ||
               !isfinite(x)||!isfinite(v)||v<=0) break;
            axis=toupper((unsigned char)axis);
            if(axis!='*'&&!SMC_IsAxisConfigured(axis)) break;
            SMC_MoveRelative(axis,x,v);
            wait_and_print_status();
            break;
        case 4:
            if(line("文件名: ",b)&&*b && !SMC_RunGCodeFile(b)) wait_and_print_status();
            break;
        case 5:
            if(!SMC_RunGCodeFile("test.txt")){
                sleep(3);
                SMC_PauseProcessing();
                if(line("输入 RESUME 恢复: ",b)&&!strcmp(b,"RESUME")){
                    SMC_ResumeProcessing();
                    wait_and_print_status();
                }
            }
            break;
        case 6:
            if(line("确认已配置回零方式及顺序，输入 HOME 执行: ",b)&&!strcmp(b,"HOME"))
                printf("回零提交=%d\n",SMC_HomeAll());
            break;
        case 7: {
            /* 实时限位: 每 300ms 整屏刷新, 按任意单键立即返回。
             * 旧实现先 poll 再 line("") — 非回车键会让 line() 阻塞等换行, 屏幕
             * 停在最后一帧且没有任何提示, 操作员只能 Ctrl-C 强杀。 */
            struct pollfd p={0,POLLIN,0};
            puts("实时限位 (300ms 刷新, 按任意键返回)");
            do { limits(); } while(!g_quit_signal && isatty(0) && poll(&p,1,300)<=0);
            if(isatty(0)) tcflush(0,TCIFLUSH);   /* 丢弃返回键, 防止被下一级菜单当成命令 */
            break;
        }
        case 8: case 9: case 11: case 12: inspect(op); break;
        case 10:
            if(!line("轴 当前实测G53坐标: ",b) ||
               sscanf(b," %c%lf %c",&axis,&x,&extra)!=2 || !isfinite(x)) break;
            axis=toupper((unsigned char)axis);
            inspect(8);
            inspect(9);
            printf("将当前位置标为 %c=%.10g，双驱须先确认机械对齐。标定后复核工件零点。\n",axis,x);
            if(line("输入 SET 确认覆盖参考: ",b)&&!strcmp(b,"SET")){
                int rc=SMC_SetReference(axis,x);
                printf("标定结果=%d %s\n",rc,!rc?"完成，请核对档案和重启读数":
                       rc==-5?"缺软限位，参考未建立":rc==-7?"保存失败，须重新标定":"拒绝");
                inspect(11);
            }
            break;
        case 13: printf("复位提交=%d，请复查报警与输入\n",SMC_ClearAlarm()); break;
        case 14: retreat(); break;
        case 15: {
            int sid,valid;
            unsigned word;
            if(sim && line("站号 有效(0/1) 十六进制输入字: ",b) &&
               sscanf(b,"%d%d%x %c",&sid,&valid,&word,&extra)==3 && (valid==0||valid==1))
                printf("输入结果=%d\n",overtravel_sim_input(sid,valid,word));
            break;
        }
        default: puts("无效选择");
        }
    }
    puts(g_quit_signal ? "\n[系统] 收到中断信号, 开始优雅下电 (SMC_Close)..."
                       : "\n[系统] 正常退出, 开始优雅下电 (SMC_Close)...");
    SMC_Close();
    return 0;
}
