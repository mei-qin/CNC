#include "overtravel.h"
#include "axis_ctrl.h"
#include "global_def.h"
#include "soem/soem.h"
#include "sim_drive.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include "planner.h"
#include "gcode_parser.h"
#include "preview_streamer.h"   /* P0-b v1: PreviewStreamer_Push */
#include "event_logger.h"       /* P0-1: EventLogger_Push + SEVERITY_* (homing/jog 事件) */
#include "block_timing.h"       /* 论文1 S10: block 级计时插桩 (bt_stamp_segment) */
/************************ 全局变量定义（仅轴相关，其余在ecat_core.c） ************************/
AxisCtrl_t g_axis[AXIS_NUM];            // 五轴核心数组，全局唯一定义
int g_axis_map[26];                     // 动态轴映射表：'A'-'Z' → 轴索引，-1=未映射
int g_all_axis_op_ready = 0;            // 五轴均使能就绪标志
int g_all_axis_reach = 0;               // 五轴均目标到达标志
Interpolator_t g_interpolator={0};
CommandQueue_t g_cmd_queue={0};
static double plan_cursor[AXIS_NUM]={0};
CoordManager_t g_coord_mgr={COORD_G54,{0},{0},{0}};
PlannerConfig_t g_planner_config={0.05, 500.0};
/* P0 RTCP 奇异点阈值: 编译期默认保证不调 setter 也有保护;
 * 运行期由 SMC_ConfigSingularityRmax (kernel_init_hw 档案) 覆盖 */
double g_rtcp_singularity_rmax = 30.0;

/* ---- P0-b v1: parser → axis_ctrl 段元数据传递 (定义在此, extern 在 global_def.h) ----
 * g_seg_id_counter: 段 ID 单调递增, atomic_fetch_add 在 api_push_trajectory_impl
 *                  内调用 (跨 parser/bspline 多线程入队, 必须 atomic)
 * g_current_line_no: parser 入口设 (= g_current_program->lines[g_pc].line_no)
 * g_current_motion_type: parser case 'G' 设 (G00/G01/G02/G03)
 *                       默认 MOTION_TYPE_OTHER (0xFF), parser 线程单写者
 */
_Atomic uint64_t g_seg_id_counter = 0;
int32_t          g_current_line_no = 0;
uint8_t          g_current_motion_type = MOTION_TYPE_OTHER;

/* ---- P0-b v2: 程序级统计 (定义在此, extern 在 global_def.h) ----
 * parser_thread_func 启动时清零 (filepath 设置后), 入队时累加/比较,
 * SMC_GetProgramStructure 读出。
 * g_program_bbox 初值用 ±1e18 哨兵, 首段必然更新; 程序无运动段时哨兵保留 (UI 自查)。
 */
double           g_program_total_time_ms = 0.0;
double           g_program_bbox_min[AXIS_NUM] = {0};
double           g_program_bbox_max[AXIS_NUM] = {0};
_Atomic int      g_program_load_done = 0;
uint64_t         g_program_first_seg_id = 0;
uint64_t         g_program_last_seg_id = 0;
int32_t          g_program_total_lines = 0;
int32_t          g_program_num_o_labels = 0;
int32_t          g_program_num_n_labels = 0;

/* ---- 断点续切 Phase 1 (2026-09-08): SEARCH 状态 (定义在此, extern 在 global_def.h) ----
 * parser_thread (SEARCH 收尾) 唯一写者; SMC_ResumeSearch/Start + snapshot_hub 读。
 * result: 0=未启动/进行中, 1=边界冻结成功, 2=行存在但非 G00 边界, 3=行不存在。 */
_Atomic int      g_program_resume_ready  = 0;
_Atomic int      g_program_resume_result = 0;

/* ---- 加载 keep-last-good 身份暂存 (2026-09-09, opcua_probe §11-2/3 修复) ----
 * 语义: Load/Run 的 Program_Load 异步失败时, 恢复上一成功加载的程序身份
 * (Fanuc 惯例: 选程失败保留旧程序), LineCount / RunLoadedProgram 语义不因
 * 一次失败加载归零。此前 parser 启动即清零 stats+load_done, 失败后不恢复,
 * "Load(UNC 坏路径) → LineCount=0 + Start 拒绝" 即此。
 * 写时序 (三阶段, 不并发):
 *   1. SMC_LoadProgram/RunGCodeFile (API 线程, is_running=0 门控): 覆盖前暂存
 *   2. parser 失败分支: Restore + WARN 事件
 *   3. 成功路径: 自然覆盖, 暂存保留供下次用 */
typedef struct {
    int      valid;                          // 1 = 存在可恢复的成功加载
    char     filepath[256];
    int32_t  total_lines, num_o_labels, num_n_labels;
    double   total_time_ms;
    double   bbox_min[AXIS_NUM], bbox_max[AXIS_NUM];
    uint64_t first_seg_id, last_seg_id;
    long     fp_file_size, fp_file_mtime;    // 断点续切指纹一并保留
    double   fp_work_offsets[6][AXIS_NUM];
    double   fp_local_offset[AXIS_NUM];
} ProgramIdentity_t;
static ProgramIdentity_t g_last_good_load = {{0}, {0}};

// @Context: Non-RealTime Background Thread (API 线程, is_running=0 门控下)
// 仅当上一加载已完成 (load_done==1) 时暂存其身份; 无成功加载则跳过。
void api_program_identity_save(void)
{
    if (!atomic_load_explicit(&g_program_load_done, memory_order_acquire)) {
        return;
    }
    strncpy(g_last_good_load.filepath, g_parser_ctrl.filepath,
            sizeof(g_last_good_load.filepath) - 1);
    g_last_good_load.filepath[sizeof(g_last_good_load.filepath) - 1] = '\0';
    g_last_good_load.total_lines   = g_program_total_lines;
    g_last_good_load.num_o_labels  = g_program_num_o_labels;
    g_last_good_load.num_n_labels  = g_program_num_n_labels;
    g_last_good_load.total_time_ms = g_program_total_time_ms;
    memcpy(g_last_good_load.bbox_min, g_program_bbox_min, sizeof(double) * AXIS_NUM);
    memcpy(g_last_good_load.bbox_max, g_program_bbox_max, sizeof(double) * AXIS_NUM);
    g_last_good_load.first_seg_id = g_program_first_seg_id;
    g_last_good_load.last_seg_id  = g_program_last_seg_id;
    g_last_good_load.fp_file_size  = g_parser_ctrl.fp_file_size;
    g_last_good_load.fp_file_mtime = g_parser_ctrl.fp_file_mtime;
    memcpy(g_last_good_load.fp_work_offsets, g_parser_ctrl.fp_work_offsets,
           sizeof(double) * 6 * AXIS_NUM);
    memcpy(g_last_good_load.fp_local_offset, g_parser_ctrl.fp_local_offset,
           sizeof(double) * AXIS_NUM);
    g_last_good_load.valid = 1;
}

// @Context: Non-RealTime Background Thread (parser 失败分支)
// 恢复上一成功加载身份。返回 0=已恢复, -1=无可恢复项 (从未成功加载过)。
int api_program_identity_restore(void)
{
    if (!g_last_good_load.valid) return -1;
    strncpy(g_parser_ctrl.filepath, g_last_good_load.filepath,
            sizeof(g_parser_ctrl.filepath) - 1);
    g_parser_ctrl.filepath[sizeof(g_parser_ctrl.filepath) - 1] = '\0';
    g_program_total_lines   = g_last_good_load.total_lines;
    g_program_num_o_labels  = g_last_good_load.num_o_labels;
    g_program_num_n_labels  = g_last_good_load.num_n_labels;
    g_program_total_time_ms = g_last_good_load.total_time_ms;
    memcpy(g_program_bbox_min, g_last_good_load.bbox_min, sizeof(double) * AXIS_NUM);
    memcpy(g_program_bbox_max, g_last_good_load.bbox_max, sizeof(double) * AXIS_NUM);
    g_program_first_seg_id = g_last_good_load.first_seg_id;
    g_program_last_seg_id  = g_last_good_load.last_seg_id;
    g_parser_ctrl.fp_file_size  = g_last_good_load.fp_file_size;
    g_parser_ctrl.fp_file_mtime = g_last_good_load.fp_file_mtime;
    memcpy(g_parser_ctrl.fp_work_offsets, g_last_good_load.fp_work_offsets,
           sizeof(double) * 6 * AXIS_NUM);
    memcpy(g_parser_ctrl.fp_local_offset, g_last_good_load.fp_local_offset,
           sizeof(double) * AXIS_NUM);
    atomic_store_explicit(&g_program_load_done, 1, memory_order_release);
    return 0;
}
/************************ 五轴系统初始化（核心配置，修改此函数即可调整轴参数） ************************/
// @Context: Non-RealTime Background Thread (parser 线程经 api_push_trajectory_impl 调用)
// @Safe: printf + EventLogger_Push 允许。越界拒绝时置系统报警 (对齐 G28 中间点
//        parser 级先例 gcode_parser.c: 软限位→alarm→中止文件), 事件 0x0024 仅在
//        拒绝分支发出 — 后续 push 被 alarm 前置检查短路, 天然单次不刷环。
static int check_soft_limits(double target_pos[AXIS_NUM]){
    for(int i=0;i<AXIS_NUM;i++){
        if(g_axis[i].enable_soft_limit){
            if(target_pos[i]>g_axis[i].soft_limit_pos||target_pos[i]<g_axis[i].soft_limit_neg){
                char ev_buf[64];
                printf("[软限位] %s 目标位置%.2f 超出范围 [%.2f, %.2f]\n",
                       g_axis[i].axis_name, target_pos[i],
                       g_axis[i].soft_limit_neg, g_axis[i].soft_limit_pos);
                snprintf(ev_buf, sizeof(ev_buf), "%s target %.2f SL [%.1f,%.1f]",
                         g_axis[i].axis_name, target_pos[i],
                         g_axis[i].soft_limit_neg, g_axis[i].soft_limit_pos);
                EventLogger_Push(SEVERITY_ALARM, SOURCE_PARSER, 0x0024, i, ev_buf);
                atomic_store_explicit(&g_sys_alarm_state, 1, memory_order_release);
                return 0;
            }
        }
    }
    return 1;
}

void api_sync_planner_cursor(){
    for(int i=0;i<AXIS_NUM;i++){
        plan_cursor[i]=g_axis[i].current_cmd_pos;
    }
}

double api_get_cursor(int axis_idx){
    if(axis_idx < 0 || axis_idx >= AXIS_NUM) return 0.0;
    return plan_cursor[axis_idx];
}


void wait_motion_done(){
    while(g_interpolator.is_moving) osal_usleep(10000);
}

// ===================================================================
// P1 G68.2 (2026-09-07): 「先等运动真正开始, 再等它结束」的同步等待。
//
// 竞态背景: api_push_trajectory() 只是把段放进 SPSC 命令队列, 而
//   g_interpolator.is_moving 是由 RT 线程在**真正开始消费该段时**才置 1
//   (ecat_core.c: `if (seg.T_total > 0.5) { ... is_moving = 1; }`)。
//   因此 push 之后立刻 `while(is_moving) sleep(...)` 存在窗口:
//   若 RT 尚未取到该段, is_moving 仍为 0, 等待**立即返回**, parser 会在
//   定位段还没走完时就去解析下一行。
//
// 实测后果 (P1 G68.2 规范 §4):
//   - TC-4 圆弧禁止 / TC-5 固定循环禁止: G68.2 自动定位段刚入队, 下一行的
//     G02/G81 立刻触发 0x0028 报警并锁存 g_sys_alarm_state, RT 侧放弃已入队的
//     定位段 → CSV 零数据行, B 轴根本没走到 45 (spec 要求「定位段已执行」)。
//   - TC-8 G28 中间点: 等待提前返回后立刻 axis_homing_multi, 回零 kickoff
//     握手与仍在飞的运动抢 RT, 2s 握手超时 → FAULT 回滚, 中间点被截断。
//
// 修法: 先等 is_moving 置 1 (有上限), 再等它归 0。
//   若超时仍未启动 (零长度段走 Snap 分支不会置 is_moving / 轴未使能),
//   退化为原语义直接返回 —— 不改变既有行为, 只是不再错误地提前放行。
// @Context: Non-RealTime Background Thread (parser 调用)
// @Safe: 阻塞等待允许; 有超时上限, 不会永久挂死。
// ===================================================================
#define MOTION_START_TIMEOUT_MS 500

// ===================================================================
// G93 可行性判定的相对容差 (2026-09-19, S5 γ=0.90 block3/4 异常根因修复)
// @Why: 判定式 `req_v > max_speed` 无容差, 而 req_v 是从 NC 文本反推出来的
//   (v_req = dist_total / (60/F), 见 gcode_parser.c:2485-2488), 携带 NC 文本
//   量化的相对误差: F 字写盘 4 位小数 (≈52 ⇒ ≈1e-6)、坐标写盘 4 位小数
//   (≈58mm ⇒ ≈1e-6), 再加上 dist/axis_ratio 的 sqrt 往返。
//   当 v_cmd 恰好等于硬限时 (S5 的 v_cmd=50 == X max_speed=50), "是否越限"
//   就由这个 1e-6 级的舍入决定 ⇒ 同一个程序的不同块随机掉出严格模式。
//   实测 (s5_g090_vprobe): 翻转阈值落在 X 限 ∈ (50.00001, 50.0001],
//   即需求速度的相对越界 ∈ (2e-7, 2e-6]。
// @语义: req_v == max_speed 是**可行**的 (不超限)。容差只把"相等"这件事判稳,
//   不放松任何真实越限 (r 明显 >1 的判定逐位不变)。
// @取值: 1e-5 相对 = 50 mm/s 时 5e-4 mm/s, 比实测上界 2e-6 留 5× 裕度,
//   且远低于任何伺服/编码器可分辨的量 (0.001% 级)。
// @Scope: 仅 G93 严格模式的可行性预检 (第三步.5)。第四步的短板限幅是连续
//   缩放 (r = max/req → 1.0), 无断崖, 不受影响, 保持原样。
// ===================================================================
#define G93_FEAS_REL_EPS 1e-5
void wait_motion_settle(void){
    int waited = 0;
    while(!atomic_load_explicit(&g_interpolator.is_moving, memory_order_acquire)
          && waited < MOTION_START_TIMEOUT_MS){
        osal_usleep(2000);
        waited += 2;
    }
    while(atomic_load_explicit(&g_interpolator.is_moving, memory_order_acquire)){
        osal_usleep(10000);
    }
}

void api_set_zero(int axis_idx){

    if(g_coord_mgr.current_coord==COORD_G53){
        printf("[API] G53坐标系不允许设置零点！\n");
        return;
    }

    int coord_idx=g_coord_mgr.current_coord-1; // G54对应0，G55对应1，以此类推
    for(int i=0;i<AXIS_NUM;i++){
        if(axis_idx==AXIS_ALL||axis_idx==i){
            g_coord_mgr.work_offsets[coord_idx][i]=g_coord_mgr.current_g53_pos[i];

            g_coord_mgr.current_logical_pos[i]=0.0; // 设置当前逻辑坐标为0
            plan_cursor[i]=0.0; // 同步规划器光标
        }
    }
    printf("[API] 已设置 %s 坐标系零点，当前G53位置 (%.3f, %.3f, %.3f)\n", 
            (g_coord_mgr.current_coord==COORD_G54)?"G54":"G55",
            g_coord_mgr.current_g53_pos[0], g_coord_mgr.current_g53_pos[1], g_coord_mgr.current_g53_pos[2]);
}


void api_go_zero(int axis_idx,double speed){
    // 2026-09-09 类修复 (opcua_probe §11-4): 空闲时以实际机床位置为基准。
    // plan_cursor 只在部分 RT 直写路径收尾时被重同步 (JOG 停止 hotfix #2 /
    // 报警复位 / 程序启动 / G28 / SetOriginHere), SafeLift DONE / Homing DONE
    // 补同步前仍可能残留偏差 — 入口统一兜底, 免疫所有现存与未来的直写路径。
    // 运动中绝不同步 (is_trajectory_finished=0): cursor 是在途段链式基准。
    if (is_trajectory_finished()) {
        api_sync_planner_cursor();
    }
    double t_pos[AXIS_NUM];
    for(int i=0;i<AXIS_NUM;i++){
        t_pos[i]=plan_cursor[i];
    }
    //double tx=plan_cursor_x;
    //double ty=plan_cursor_y;
    //double tz=plan_cursor_z;

    if(axis_idx==AXIS_ALL){
        for(int i=0;i<AXIS_NUM;i++){
            t_pos[i]=0.0;
        }
    }else if(axis_idx>=0.0&&axis_idx<AXIS_NUM){
        t_pos[axis_idx]=0.0;
    }

    api_push_trajectory(t_pos,speed,DEFAULT_ACC,DEFAULT_DEC);
}



void api_move_relative(int axis_idx,double distance,double speed){
    // 2026-09-09 类修复 (opcua_probe §11-4): 增量基准统一为"空闲时实际位置"。
    // 背景: 基准 plan_cursor 与回读 ActualPosition (反馈) 不同源, RT 直写路径
    // (JOG/SafeLift/Homing) 后残差直接进入增量 target — JogStop hotfix #2 修了
    // JOG 一处, 此处入口兜底修全类。连续增量 (队列非空) 保持链式基准不变。
    if (is_trajectory_finished()) {
        api_sync_planner_cursor();
    }
    double t_pos[AXIS_NUM];
    for(int i=0;i<AXIS_NUM;i++){
        t_pos[i]=plan_cursor[i];
    }

    if(axis_idx==AXIS_ALL){
        for(int i=0;i<AXIS_NUM;i++){
            t_pos[i]+=distance;
        }
    }else if(axis_idx>=0&&axis_idx<AXIS_NUM){
        t_pos[axis_idx]+=distance;
    }

    api_push_trajectory(t_pos,speed,DEFAULT_ACC,DEFAULT_DEC);
}


/* ---- 论文1 B0′ 消融开关 (复审 P06 终解, 2026-09-17) ----
 * g_g93_f_inherit=1: 禁用 IV-B 时间再分配 (F-inheritance 回退) — 每个微段
 * 直接继承所属块的进给字 (dt = 整块 T_b 而非 T_b/n_b) → τ_b = n_b·T_b,
 * 即经典 E2 陷阱 (基线 B0) 的可执行复现。分配点守卫 (3 处):
 *   gcode_parser.c  RTCP 直线 / 圆弧的 dt_per_seg, bspline_engine.c 批内均分。
 * 仅实验用: 默认 0; 程序运行中禁止切换 (SMC_ConfigG93Ablation 拒绝 is_running)。 */
int g_g93_f_inherit = 0;

/* ---- 论文1 B2 消融开关 (S3 planner-rate-limiting 战役, 2026-09-19) ----
 * g_g93_strict_off=1: 关闭 G93 强一致性豁免 (is_g93_strict 强制为 0) →
 *   下游 planner 对每段执行完整短板效应限幅 (常规 G94 路径) → 时间契约被
 *   轴硬限速覆盖, 即基线 B2 的可执行复现 (E3 机制实证案例)。
 * 仅实验用: 默认 0 (出厂 = Ours 强一致路径, 行为零变化)。
 * 程序运行中禁止切换 (SMC_ConfigG93StrictOff 拒绝 is_running)。 */
int g_g93_strict_off = 0;

/* ---- 论文1 H1 消融开关 (S10 框架消融战役, 2026-09-20) ----
 * g_g93_tip_basis=1: G93 的需求速率改按刀尖欧氏长度 L^P 反推 (旋转轴按等效
 *   半径折算的行程**不计入** dist_total) ⇒ parser 下发的 speed = L^P/T 而非
 *   L^M/T。执行侧不变 (G93 strict 段 v_const = dist/T 时间驱动), 但第三步.5
 *   可行性门的 req_v 被低估 m = L^M/L^P 倍 ⇒ 门在真实需求已越限时仍判可行,
 *   绑定轴实际跑到 m·v_ref 并突破硬限速。
 * 仅实验用: 默认 0 (出厂 = IV-A 物理基, 行为零变化)。
 * 程序运行中禁止切换 (SMC_ConfigG93TipBasis 拒绝 is_running)。 */
int g_g93_tip_basis = 0;

/* ---- 论文1 M1 替代设计: 事后修正 (2026-09-18) ----
 * g_g93_posthoc=1: 关闭 IV-D 的先验长度重标定 (L_act/L_prog 与弧长 sweep
 * ratio), 段按标称 T 执行; 段末按实测 v_act 累积"速度赤字"
 *   debt += (v_cmd − v_act),  v_cmd = L_prog/T,  v_act = L_act/τ
 * 并把赤字补偿到下一段: T_{b+1}^{eff} = L_prog_{b+1} / (v_cmd + debt)。
 * 这是"先测量再修正"的可执行复现 —— 用于验证聚合指标可被事后修正救回、
 * 而段内功率密度失配不可。分配点守卫: cutter_comp.c LINE 体
 * (cutter_emit_line_scaled) 与 ARC 体 (discretize_offset_arc)。
 * 仅实验用: 默认 0; 运行中禁止切换 (SMC_ConfigG93Posthoc 拒绝 is_running)。 */
int    g_g93_posthoc = 0;
double g_g93_posthoc_debt = 0.0;   /* mm/s, 累积速度赤字 */

void api_g93_posthoc_reset(void) { g_g93_posthoc_debt = 0.0; }

/* ---- 论文1 V2 仿真战役 (2026-09-18): IV-D 长度比重标定 关闭开关 ----
 * g_g93_ratio_off=1: Naive 基线 T'=T (不按 L_act/L_prog 重标定)。
 * 用于 S5 (E4 γ 扫描) 的 Naive vs Proposed 实测对照 —— Naive 下
 *   v_act/v_cmd = L_act/L_prog = γ  (E4 的解析预测),
 * Proposed (默认) 下 v_act/v_cmd ≡ 1。
 * 仅实验用: 默认 0 = 生产行为 (IV-D 重标定生效); 运行中禁止切换。 */
int g_g93_ratio_off = 0;

/* ---- 论文1 N22 (2026-09-17): enqueue 临界区耗时统计 ----
 * 计时范围 = api_push_trajectory_impl_inner 全体 (安全检查 + strict 剖面
 * 预计算 + SPSC 入队), 即论文 V-C "enqueue critical section" 的实测口径。
 * 写者: parser + bspline 线程 (双写者, 与 g_seg_id_counter 同前提);
 * 读者: RPC 线程。relaxed 原子 RMW — ARM-safe; max 用 CAS, 竞态丢一次
 * 更新对统计无害。单位: count 无量纲, 累计 ns。 */
static _Atomic uint64_t g_enq_count_all     = 0;
static _Atomic uint64_t g_enq_ns_all        = 0;
static _Atomic uint64_t g_enq_count_strict  = 0;
static _Atomic uint64_t g_enq_ns_strict     = 0;
static _Atomic uint64_t g_enq_ns_max_strict = 0;

// @Thread-Safety: RPC 线程调用; 与写者 relaxed 竞态, 清零瞬间最多丢一笔统计。
void api_enqueue_stats_reset(void)
{
    atomic_store_explicit(&g_enq_count_all, 0, memory_order_relaxed);
    atomic_store_explicit(&g_enq_ns_all, 0, memory_order_relaxed);
    atomic_store_explicit(&g_enq_count_strict, 0, memory_order_relaxed);
    atomic_store_explicit(&g_enq_ns_strict, 0, memory_order_relaxed);
    atomic_store_explicit(&g_enq_ns_max_strict, 0, memory_order_relaxed);
}

// @Thread-Safety: relaxed 快照读; mean 在读者侧由 count/ns 商出 (除零已护)。
void api_enqueue_stats_get(uint64_t *count_all, uint64_t *count_strict,
                           double *mean_us_all, double *mean_us_strict,
                           double *max_us_strict)
{
    uint64_t ca  = atomic_load_explicit(&g_enq_count_all, memory_order_relaxed);
    uint64_t na  = atomic_load_explicit(&g_enq_ns_all, memory_order_relaxed);
    uint64_t cs  = atomic_load_explicit(&g_enq_count_strict, memory_order_relaxed);
    uint64_t nss = atomic_load_explicit(&g_enq_ns_strict, memory_order_relaxed);
    uint64_t mx  = atomic_load_explicit(&g_enq_ns_max_strict, memory_order_relaxed);
    if (count_all)      *count_all = ca;
    if (count_strict)   *count_strict = cs;
    if (mean_us_all)    *mean_us_all = ca ? (double)na / (double)ca / 1000.0 : 0.0;
    if (mean_us_strict) *mean_us_strict = cs ? (double)nss / (double)cs / 1000.0 : 0.0;
    if (max_us_strict)  *max_us_strict = (double)mx / 1000.0;
}

// 前向声明: 静态实现函数 (原逻辑零改动), 计时包装器转调。
static int api_push_trajectory_impl_inner(double target_pos[AXIS_NUM],
                                          double speed_sec_mm, double acc_sec_mm,
                                          double dec_sec_mm, int is_g93_strict,
                                          double g93_dt_sec, int is_fillet,
                                          int is_rtcp_active, CoordSystem_t wcs,
                                          const double wcs_offset_snap[AXIS_NUM],
                                          int is_g93_slice);

// @Context: Non-RealTime Background Thread (parser + bspline 双写者)
// @Thread-Safety: 计数器 _Atomic relaxed (见上); 传参透传, 无新增共享状态。
// 论文1 N22: 同名计时包装器接管全部 7 个公开入队入口 — impl 本体零侵入。
static int api_push_trajectory_impl(double target_pos[AXIS_NUM],
                                    double speed_sec_mm, double acc_sec_mm,
                                    double dec_sec_mm, int is_g93_strict,
                                    double g93_dt_sec, int is_fillet,
                                    int is_rtcp_active, CoordSystem_t wcs,
                                    const double wcs_offset_snap[AXIS_NUM],
                                    int is_g93_slice)
{
    struct timespec ts0, ts1;
    int ret;

    clock_gettime(CLOCK_MONOTONIC, &ts0);
    ret = api_push_trajectory_impl_inner(target_pos, speed_sec_mm, acc_sec_mm,
                                         dec_sec_mm, is_g93_strict, g93_dt_sec,
                                         is_fillet, is_rtcp_active, wcs,
                                         wcs_offset_snap, is_g93_slice);
    clock_gettime(CLOCK_MONOTONIC, &ts1);

    uint64_t ns = (uint64_t)(ts1.tv_sec - ts0.tv_sec) * 1000000000u
                + (uint64_t)(ts1.tv_nsec - ts0.tv_nsec);
    atomic_fetch_add_explicit(&g_enq_count_all, 1, memory_order_relaxed);
    atomic_fetch_add_explicit(&g_enq_ns_all, ns, memory_order_relaxed);
    if (is_g93_strict && g93_dt_sec > 1e-9) {
        uint64_t prev = atomic_load_explicit(&g_enq_ns_max_strict,
                                             memory_order_relaxed);
        while (ns > prev &&
               !atomic_compare_exchange_weak_explicit(&g_enq_ns_max_strict,
                                                      &prev, ns,
                                                      memory_order_relaxed,
                                                      memory_order_relaxed)) {
            /* CAS 失败时 prev 已被刷新为当前最大, 继续重试 */
        }
        atomic_fetch_add_explicit(&g_enq_count_strict, 1, memory_order_relaxed);
        atomic_fetch_add_explicit(&g_enq_ns_strict, ns, memory_order_relaxed);
    }
    return ret;
}

// @Context: Non-RealTime Background Thread (parser / bspline 入队前调用)
// @Thread-Safety: 读 g_coord_mgr.work_offsets + g_state.local_offset — 仅在 parser 线程或 setup API 上下文调用。
// 把当前模态 WCS 对应的偏置向量从 work_offsets 拷出。G53 (idx<0) 输出全零。
// 设计目的: 让段在入队瞬间"冻结"此刻的偏置, RT 后续用此快照推导 UI 逻辑坐标,
// 不再受 parser 中途 `#5221=..` / G10 L2 改 work_offsets 的污染 (H-1)。
// P2': G54-G59 路径上叠加 g_state.local_offset (Fanuc G52 局部坐标系)。
//      G53 路径不叠加 (机械坐标天然 bypass WCS+G52)。
static inline void snapshot_wcs_offset(CoordSystem_t wcs, double out[AXIS_NUM])
{
    int idx = (wcs >= COORD_G54 && wcs <= COORD_G59) ? (wcs - 1) : -1;
    if(idx >= 0){
        // P5': G54.1 Pn 扩展 WCS 优先 (modal_ext_wcs_p 1-48)
        // 激活时覆盖 modal_wcs 路径, 否则走原 G54-G59 表
        if(g_state.modal_ext_wcs_p >= 1 && g_state.modal_ext_wcs_p <= 48){
            int ext_idx = g_state.modal_ext_wcs_p - 1;
            for(int i = 0; i < AXIS_NUM; i++)
                out[i] = g_coord_mgr.work_offsets_ext[ext_idx][i];
        } else {
            for(int i = 0; i < AXIS_NUM; i++) out[i] = g_coord_mgr.work_offsets[idx][i];
        }
        // P2': G52 局部坐标系叠加 (仅 G54-G59 路径)
        if(g_state.local_offset_active){
            for(int i = 0; i < AXIS_NUM; i++) out[i] += g_state.local_offset[i];
        }
        // P1 (2026-09-07) G68.2: 倾斜面原点并入总平移 (与 G52 同为父系平移, 可交换)。
        // RT 反推统一 p = Rᵀ·(g53 − active_offset), tilt=0 时退化现行减法。
        // 注: 标准推队路径恒传 g_state.modal_wcs (idx>=0), G53 段也走此分支保持
        //     logical 连续; 显式 COORD_G53 直调 (idx<0) 不叠 origin, 维持零基准。
        if(g_coord_mgr.tilt_active){
            for(int i = 0; i < AXIS_NUM; i++) out[i] += g_coord_mgr.tilt_origin[i];
        }
    }else{
        // G53 或未定义 WCS: 零基准, 不叠加 G52
        for(int i = 0; i < AXIS_NUM; i++) out[i] = 0.0;
    }
}

// @Context: Non-RealTime Background Thread (与 snapshot_wcs_offset 同上下文, 三处盖章点共用)
// @Thread-Safety: 读 g_coord_mgr.tilt_* (parser 单写者, 本函数与盖章同线程)。
// P1 G68.2: 段级倾斜面快照 (B1 教训: RT 反推每段一致, 勿读 parser 模态)。
// tilt 未激活时盖 0 + 单位阵, 保证 RT 退化路径确定。
static inline void stamp_tilt_snapshot(TrajectorySegment_t *seg)
{
    seg->is_tilt_active = g_coord_mgr.tilt_active ? 1 : 0;
    if (g_coord_mgr.tilt_active) {
        for (int i = 0; i < 9; i++) seg->wcs_rot_snap[i] = g_coord_mgr.tilt_rot[i];
    } else {
        for (int i = 0; i < 9; i++) seg->wcs_rot_snap[i] = 0.0;
        seg->wcs_rot_snap[0] = 1.0;   // [0][0]
        seg->wcs_rot_snap[4] = 1.0;   // [1][1]
        seg->wcs_rot_snap[8] = 1.0;   // [2][2]
    }
}

// @Context: Non-RealTime Background Thread (parser / 上层管理线程)
// @Thread-Safety: Lock-Free SPSC 队列 (假设生产者串行调用)
// 常规入队包装: 走完整的短板效应限幅路径。WCS 盖章取 parser 模态 g_state.modal_wcs,
// 偏置快照在入队瞬间从 work_offsets 冻结。
int api_push_trajectory(double target_pos[AXIS_NUM],
                         double speed_sec_mm, double acc_sec_mm, double dec_sec_mm)
{
    double snap[AXIS_NUM];
    snapshot_wcs_offset(g_state.modal_wcs, snap);
    return api_push_trajectory_impl(target_pos, speed_sec_mm,
                                     acc_sec_mm, dec_sec_mm, 0, 0.0, 0, 0,
                                     g_state.modal_wcs, snap, 0);
}

// @Context: Non-RealTime Background Thread (parser / bspline)
// @Thread-Safety: Lock-Free SPSC 队列 (假设生产者串行调用)
// G93 强一致性入队包装: 豁免短板限幅,预计算纯匀速,刚性守恒时间。
// 同时锁死几何拓扑 (is_fillet=1),禁止 Planner 对 G93 微段做 G64 拐角抹圆篡改。
int api_push_trajectory_g93(double target_pos[AXIS_NUM],
                             double speed_sec_mm, double acc_sec_mm,
                             double dec_sec_mm, double g93_dt_sec)
{
    double snap[AXIS_NUM];
    snapshot_wcs_offset(g_state.modal_wcs, snap);
    return api_push_trajectory_impl(target_pos, speed_sec_mm,
                                     acc_sec_mm, dec_sec_mm, 1, g93_dt_sec, 1, 0,
                                     g_state.modal_wcs, snap, 0);
}

// @Context: Non-RealTime Background Thread (parser, RTCP 打碎路径专用)
// @Thread-Safety: Lock-Free SPSC 队列 (假设生产者串行调用)
// F4 (2026-09-19): 与 api_push_trajectory_g93 完全相同, 仅多带 is_g93_slice=1,
//   供 axis_ctrl 识别"本段是 RTCP G93 时间切分产生的微段"。
//   可行性回退时据此前述恒速通过, 避免逐微段 0→v→0 造成的爬行 (S0 B4 实测 46.7x)。
//   详见 inc/axis_ctrl.h 中同名声明处的 @Why/@Fix/@Scope 说明。
int api_push_trajectory_g93_slice(double target_pos[AXIS_NUM],
                                   double speed_sec_mm, double acc_sec_mm,
                                   double dec_sec_mm, double g93_dt_sec)
{
    double snap[AXIS_NUM];
    snapshot_wcs_offset(g_state.modal_wcs, snap);
    return api_push_trajectory_impl(target_pos, speed_sec_mm,
                                     acc_sec_mm, dec_sec_mm, 1, g93_dt_sec, 1, 0,
                                     g_state.modal_wcs, snap, 1);
}

// @Context: Non-RealTime Background Thread (bspline)
// @Thread-Safety: Lock-Free SPSC 队列 (假设生产者串行调用)
// 免抹圆透传包装: is_fillet=1,planner_fillet_preprocess 跳过本段。
// bspline 线程须改用 api_push_trajectory_passthrough_wcs 显式传 WCS+快照,避免读 g_state。
int api_push_trajectory_passthrough(double target_pos[AXIS_NUM],
                                     double speed_sec_mm, double acc_sec_mm,
                                     double dec_sec_mm)
{
    double snap[AXIS_NUM];
    snapshot_wcs_offset(g_state.modal_wcs, snap);
    return api_push_trajectory_impl(target_pos, speed_sec_mm,
                                     acc_sec_mm, dec_sec_mm, 0, 0.0, 1, 0,
                                     g_state.modal_wcs, snap, 0);
}

// @Context: Non-RealTime Background Thread (bspline 专用)
// @Thread-Safety: Lock-Free SPSC 队列 (假设生产者串行调用)
// 显式 WCS+偏置快照透传: wcs/snap 均来自 DirtyPoint_t (脏点捕获时已冻结),
// 避免 bspline 线程跨线程读 parser 的 g_state.modal_wcs 与 g_coord_mgr.work_offsets。
int api_push_trajectory_passthrough_wcs(double target_pos[AXIS_NUM],
                                         double speed_sec_mm, double acc_sec_mm,
                                         double dec_sec_mm, CoordSystem_t wcs,
                                         const double wcs_offset_snap[AXIS_NUM])
{
    return api_push_trajectory_impl(target_pos, speed_sec_mm,
                                     acc_sec_mm, dec_sec_mm, 0, 0.0, 1, 0,
                                     wcs, wcs_offset_snap, 0);
}

// @Context: Non-RealTime Background Thread (bspline 专用)
// @Thread-Safety: Lock-Free SPSC 队列 (假设生产者串行调用)
// 显式 WCS+偏置快照的 G93 强一致性入队 (G93 + BSpline 复合路径)。
int api_push_trajectory_g93_wcs(double target_pos[AXIS_NUM],
                                   double speed_sec_mm, double acc_sec_mm,
                                   double dec_sec_mm,
                                   double g93_dt_sec, CoordSystem_t wcs,
                                   const double wcs_offset_snap[AXIS_NUM])
{
    return api_push_trajectory_impl(target_pos, speed_sec_mm,
                                     acc_sec_mm, dec_sec_mm, 1, g93_dt_sec, 1, 0,
                                     wcs, wcs_offset_snap, 0);
}

// @Context: Non-RealTime Background Thread (刀补引擎专用, parser_thread 调用)
// @Thread-Safety: Lock-Free SPSC 队列 (假设生产者串行调用)
// C3 (2026-07-27): 刀补输出统一入队, 透传 G93 强一致性上下文 + 强制 is_fillet=1.
//   - WCS+G52+ext WCS 快照在入队瞬间从 g_state 冻结 (parser_thread 单写者, 安全)
//   - is_fillet=1: 刀补输出禁抹圆, planner 反/正扫描加屏障
//   - is_rtcp_active=0: 刀补是 2D 路径, RTCP 直通
//   - is_g93_strict + g93_dt_sec: G93 模式下保时间绝对守恒, 否则常规 G94 路径
// 作为 CutterOutputCB 函数指针类型, 由 CutterComp_SetOutput 注册
int api_push_trajectory_cutter(double target_pos[AXIS_NUM],
                                double speed_sec_mm, double acc_sec_mm,
                                double dec_sec_mm,
                                int is_g93_strict, double g93_dt_sec)
{
    double snap[AXIS_NUM];
    snapshot_wcs_offset(g_state.modal_wcs, snap);
    return api_push_trajectory_impl(target_pos, speed_sec_mm,
                                     acc_sec_mm, dec_sec_mm,
                                     is_g93_strict, g93_dt_sec,
                                     1,  // is_fillet
                                     0,  // is_rtcp_active
                                     g_state.modal_wcs, snap, 0);
}

// @Context: Non-RealTime Background Thread (RTCP 路径专用)
// @Thread-Safety: queue_spinlock 互斥,与其他 push 函数共享。
// RTCP 包装器: 入队时设置 is_rtcp_active=1 元数据。
// 调用契约: target_pos 必须已是物理关节坐标 (apply_rtcp_to_pos 处理过)。
//   RT 线程消费时不做逆解,继续物理关节空间 S 曲线插补,保持 1ms 硬实时纯粹性。
int api_push_trajectory_rtcp(double target_pos[AXIS_NUM],
                              double speed_sec_mm, double acc_sec_mm,
                              double dec_sec_mm)
{
    double snap[AXIS_NUM];
    snapshot_wcs_offset(g_state.modal_wcs, snap);
    return api_push_trajectory_impl(target_pos, speed_sec_mm,
                                     acc_sec_mm, dec_sec_mm, 0, 0.0, 0, 1,
                                     g_state.modal_wcs, snap, 0);
}

// @Context: Non-RealTime Background Thread (parser / 上层管理线程)
// @Thread-Safety: Lock-Free SPSC 队列 (假设生产者串行调用)
// is_g93_strict=0: 常规路径,执行完整的短板效应限幅。
// is_g93_strict=1: G93 强一致性路径,豁免 max_speed/max_acc/max_dec/max_jerk
//                  短板限幅,并在 mutex 内预计算纯匀速 (T4=T_total),
//                  保证 1ms 线程解析时绝对遵守 g93_dt_sec 时间预算。
//                  调用者必须已按 phys_dist / g93_dt_sec 精确推算 speed_sec_mm。
// g93_dt_sec: G93 微段时间预算(秒),仅 is_g93_strict=1 时生效,否则忽略。
// is_fillet:    1=标记为免抹圆段,planner_fillet_preprocess 跳过本段。
// is_rtcp_active: 1=RTCP 路径产生的段 (target_pos 已是物理关节坐标),
//                 仅元数据,不参与插补决策。
// wcs: 本段所属工件坐标系索引 (G53..G59)。RT 线程消费段时据此更新
//      g_coord_mgr.current_coord,使 UI 显示/宏系统变量与物理运动严格同步。
//      parser 调用方传 g_state.modal_wcs; bspline 调用方传 DirtyPoint_t.wcs。
// wcs_offset_snap: 段入队瞬间 work_offsets[wcs-1] 的快照。RT 拷到 active_offset,
//                  用于 current_logical_pos 推导,隔离 parser 中途改 work_offsets 的污染。

// @Context: Non-RealTime Background Thread (parser, api_push_trajectory_impl 边界拦截内)
// @Safe: 4 次入队 (可阻塞于队列满等待) + 1 次 M 码入队 + printf。
// 断点续切重定位前导 (Phase 1, 2026-09-08):
//   从当前实际机床位置 (current_g53_pos, RT 每周期维护, 非 RT best-effort 读,
//   与 macro_eval #5061 同模式; 调用时 RT 必为 IDLE — 门控保证) 安全移动到
//   续切起点 target (边界 G00 的机械目标, G53):
//     0) M13 P<气压> 段 —— 激光模态物理恢复。api_push_mcode 快照 g_state 全部
//        laser pending 字段 (enable/shutter/power/freq/gas/pressure), RT 消费 M 段
//        时 laser_rt_apply_aux 整快照生效 (laser_ctrl.c), 单段即恢复完整模态;
//        放最前让气压在前导行程内建立。
//     1) Z 抬升至 SafeZ (g_safe_lift_cfg, 其余轴保持) — 速度 lift_speed
//     2) XY/AB 在 SafeZ 高度平移到 target 非 Z 分量 — 速度取参与轴 max_speed 最小值
//     3) Z 下降到 target 高度 (穿孔/切入高度) — 速度 lift_speed
//   软限位检查由后续 api_push_trajectory 内部 check_soft_limits 覆盖。
//   已知限制 (Phase 1): RTCP 模态下的 G00 若被微段展开, 前导只定位到首微段目标
//   (平面激光 G00 直达不受影响); 边界行本身不再入队 (由前导替代)。
static void emit_resume_prelude(const double target_pos[AXIS_NUM])
{
    double cur[AXIS_NUM];
    for (int i = 0; i < AXIS_NUM; i++) {
        cur[i] = g_coord_mgr.current_g53_pos[i];
    }

    int zi = g_safe_lift_cfg.z_axis_idx;
    double safe_z = g_safe_lift_cfg.safe_z_target_mm;
    double vz = g_safe_lift_cfg.lift_speed_mm_s;
    if (vz <= 1e-6) vz = 20.0;   // 配置兜底 (SMC_ConfigSafeLiftZ 默认 20)

    printf("[RESUME] 重定位前导: cur=(%.2f,%.2f,%.2f) -> target=(%.2f,%.2f,%.2f) SafeZ=%.2f\n",
           AXIS_NUM > 2 ? cur[0] : 0, AXIS_NUM > 2 ? cur[1] : 0, AXIS_NUM > 2 ? cur[2] : 0,
           AXIS_NUM > 2 ? target_pos[0] : 0, AXIS_NUM > 2 ? target_pos[1] : 0,
           AXIS_NUM > 2 ? target_pos[2] : 0, safe_z);

    // 0) 激光模态物理恢复 (气压段, 全量快照)
    api_push_mcode(13, 0.0, g_state.laser_gas_pressure_pending, 0.0, 0.0);

    // 1) Z 抬升至 SafeZ
    if (zi >= 0 && zi < AXIS_NUM && fabs(cur[zi] - safe_z) > 1e-6) {
        double t[AXIS_NUM];
        memcpy(t, cur, sizeof(t));
        t[zi] = safe_z;
        api_push_trajectory(t, vz, DEFAULT_ACC, DEFAULT_DEC);
        cur[zi] = safe_z;
    }

    // 2) XY/AB 安全高度平移 (非 Z 分量)
    double vxy = 0.0;
    int moving = 0;
    for (int i = 0; i < AXIS_NUM; i++) {
        if (i == zi) continue;
        if (fabs(target_pos[i] - cur[i]) > 1e-9) {
            vxy = (!moving || g_axis[i].max_speed < vxy) ? g_axis[i].max_speed : vxy;
            moving = 1;
        }
    }
    if (moving) {
        if (vxy <= 1e-6) vxy = 100.0;   // sim 无轴配置兜底
        double t[AXIS_NUM];
        memcpy(t, cur, sizeof(t));
        for (int i = 0; i < AXIS_NUM; i++) {
            if (i != zi) t[i] = target_pos[i];
        }
        api_push_trajectory(t, vxy, DEFAULT_ACC, DEFAULT_DEC);
        for (int i = 0; i < AXIS_NUM; i++) {
            if (i != zi) cur[i] = target_pos[i];
        }
    }

    // 3) Z 下降至目标高度
    if (zi >= 0 && zi < AXIS_NUM && fabs(target_pos[zi] - cur[zi]) > 1e-6) {
        api_push_trajectory(target_pos, vz, DEFAULT_ACC, DEFAULT_DEC);
    }
}

/* ---- G93 jerk-bounded 转移剖面 (论文1 IV-E, 2026-09-16) ----
 * 问题: 严格剖面 (IV-C) 在相邻不同 v_cmd 严格块边界产生瞬时速度阶跃。
 * 解: 约束驱动分段 S 曲线族内的闭式转移 — Lemma 1 (对称 ramp 面积 =
 * t(α+β)/2) + Theorem 1 (精确时间模式的巡航超速闭式解)。
 * 阶梯: ① exact (加速边界, 超速在激光安全侧) → ② debt (减速边界,
 * 巡航钉 v_c, 签名时长修正 |δ|≤ε_t) → ③ step (IV-C 退化, 现行为)。
 * 恒 F 链 u=w=v_c → 全走退化分支 → 对既有测试零回归。
 * 配置: RPC 0x007B (enable/ε_v/ε_t); 链状态: 上一严格块 v_cmd,
 * 非严格运动入队即断链; 程序启动时 api_g93_jerk_reset 清零。 */
int    g_g93_jerk_enable = 1;      /* 0=完全退化为 IV-C 行为 */
double g_g93_jerk_eps_v  = 5.0;    /* exact 模式瞬时超速上限 (% v_cmd) */
double g_g93_jerk_eps_t  = 2.0;    /* debt 模式时长修正上限 (% T) */
static double g_g93_last_vcmd = -1.0;   /* mm/ms; -1 = 无链 (静止起点) */

void api_g93_jerk_reset(void) { g_g93_last_vcmd = -1.0; }

// 三角加速度双-S 对称 ramp 的最小时长 (mm/ms 单位); 返回 -1 = 不可行
static double g93_t_ramp_min(double dv, double acc, double jerk)
{
    if (dv < 1e-12) return 0.0;
    if (acc <= 1e-12 || jerk <= 1e-12) return -1.0;
    double t_acc = 2.0 * dv / acc;             /* 峰值加速度约束: a=2dv/t */
    double t_jrk = 2.0 * sqrt(dv / jerk);      /* 峰值 jerk 约束: j=4dv/t² */
    return (t_jrk > t_acc) ? t_jrk : t_acc;
}

// 填充 7 相剖面 (T1..T7 = 累计边界), ramp = 对称三角加速度双-S。
// 守恒由构造保证: A_up + v_h·t_c + A_dn == dist (调用方传入的参数满足)。
static void g93_fill_phases(TrajectorySegment_t *seg,
                            double u, double v_h, double w,
                            double t_up, double t_cruise, double t_dn,
                            double dist)
{
    double du = v_h - u;                        /* 入口 ramp 速度增量 */
    double dw = v_h - w;                        /* 出口 ramp 速度减量 (w≤v_h) */
    double h_up = t_up / 2.0, h_dn = t_dn / 2.0;
    double j_up = (t_up > 1e-12) ? 4.0 * du / (t_up * t_up) : 0.0;
    double j_dn = (t_dn > 1e-12) ? -4.0 * dw / (t_dn * t_dn) : 0.0;
    double A_up = t_up * (u + v_h) / 2.0;
    double A_dn = t_dn * (v_h + w) / 2.0;

    /* 相位时长累计边界 */
    double T1 = h_up;
    double T2 = h_up;                            /* T2 段长 0 (三角加速度) */
    double T3 = t_up;
    double T4 = t_up + t_cruise;
    double T5 = T4 + h_dn;
    double T6 = T5;                              /* T6 段长 0 */
    double T7 = T4 + t_dn;

    seg->T1=T1; seg->T2=T2; seg->T3=T3; seg->T4=T4;
    seg->T5=T5; seg->T6=T6; seg->T7=T7;

    seg->v0 = u;
    seg->v1 = u + du / 2.0;   seg->v2 = seg->v1;
    seg->v3 = v_h;            seg->v4 = v_h;
    seg->v5 = v_h - dw / 2.0; seg->v6 = seg->v5;

    seg->s0 = 0.0;
    seg->s1 = u * h_up + du * t_up / 12.0;
    seg->s2 = seg->s1;
    seg->s3 = A_up;
    seg->s4 = A_up + v_h * t_cruise;
    seg->s5 = seg->s4 + v_h * h_dn - dw * t_dn / 12.0;
    seg->s6 = seg->s5;

    seg->j1 = j_up;
    seg->a2 = (t_up > 1e-12) ? 2.0 * du / t_up : 0.0;
    seg->j3 = -j_up;
    seg->j5 = j_dn;                              /* 减速: dw>0 → j5<0 */
    seg->a6 = (t_dn > 1e-12) ? -2.0 * dw / t_dn : 0.0;
    seg->j7 = -j_dn;

    seg->v_start = u;
    seg->v_end   = w;
    seg->v_max   = (v_h > w && v_h > u) ? v_h : ((u > w) ? u : w);
    (void)dist;   /* 末点 s7 = A_up+v_h·t_c+A_dn = dist 由守恒构造保证 */
}

static int api_push_trajectory_impl_inner(double target_pos[AXIS_NUM],
                                          double speed_sec_mm, double acc_sec_mm,
                                          double dec_sec_mm,
                                          int is_g93_strict, double g93_dt_sec,
                                          int is_fillet, int is_rtcp_active,
                                          CoordSystem_t wcs,
                                          const double wcs_offset_snap[AXIS_NUM],
                                          int is_g93_slice)
{
    if(atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire)==1) {
        printf("[SAFETY] 系统报警中，拒绝入队运动指令！\n");
        return -1;
    }
    /* 伺服门控 (2026-11-27 逐轴): 本段实际移动的轴必须都已 Operation enabled。
     * 段内不动他轴的指令 (单轴寸动等) 不因他轴故障被拒; 程序启动另在 SMC_RunLoadedProgram
     * 要求全轴就绪。就绪掩码由 RT 每 1ms 发布。 */
    {
        uint32_t need = 0;
        for (int j = 0; j < AXIS_NUM; j++) {
            if (target_pos[j] > plan_cursor[j] + 1e-9 || target_pos[j] < plan_cursor[j] - 1e-9)
                need |= (1u << j);
        }
        uint32_t cfg = atomic_load_explicit(&g_servo_config_mask, memory_order_acquire);
        uint32_t rdy = atomic_load_explicit(&g_servo_ready_mask, memory_order_acquire);
        if (cfg == 0 || (need & ~rdy) != 0) return -1;
    }
    if (overtravel_locked()) return -1;
    if(!check_soft_limits(target_pos)) return -1;

    if(speed_sec_mm <= 0.0) {
        printf("[SAFETY] 进给速度 %.3f mm/s 非正数，拒绝执行！\n", speed_sec_mm);
        return -1;
    }

    // ---- P0-b v2: LoadProgram preview 模式 ----
    // 不入 motion queue (RT 不消费, current_seg_id 保持), 仅推 PreviewStreamer + 更新统计。
    // 安全检查 (alarm/soft_limit/speed) 仍走完, 防止 preview 时把错误数据塞给 UI。
    // 跨线程读 program_mode: x86 int 读原子, 此处 plain read 与 is_running/is_paused 同模式。
    if (g_parser_ctrl.program_mode == PROGRAM_MODE_PREVIEW) {
        // 1. 计算粗略总距离 (UI 显示用, 不做 S 曲线完整规划)
        double pv_dist = 0.0;
        for (int i = 0; i < AXIS_NUM; i++) {
            double d = target_pos[i] - plan_cursor[i];
            pv_dist += d * d;
        }
        pv_dist = sqrt(pv_dist);   // parser 线程非 RT, sqrt OK

        // 2. 构造最小 preview_seg (仅 UI 可见字段, S 曲线参数全 0)
        TrajectorySegment_t pv_seg;
        memset(&pv_seg, 0, sizeof(pv_seg));
        pv_seg.cmd_type = CMD_TYPE_MOTION;
        for (int i = 0; i < AXIS_NUM; i++) {
            pv_seg.target_pos[i] = target_pos[i];
            pv_seg.dir_vec[i] = (pv_dist > 1e-9) ?
                                (target_pos[i] - plan_cursor[i]) / pv_dist : 0.0;
        }
        pv_seg.total_distance = pv_dist;
        pv_seg.v_max = speed_sec_mm;
        pv_seg.v_target = speed_sec_mm / 1000.0;   // mm/s → mm/ms (与正常路径一致)
        pv_seg.is_rtcp_active = is_rtcp_active ? 1 : 0;
        pv_seg.is_fillet = is_fillet ? 1 : 0;
        pv_seg.active_wcs = wcs;
        for (int i = 0; i < AXIS_NUM; i++) {
            pv_seg.wcs_offset_snap[i] = wcs_offset_snap[i];
        }
        stamp_tilt_snapshot(&pv_seg);   // P1 G68.2: preview 段与执行段同布局 (v4)
        pv_seg.seg_id = atomic_fetch_add_explicit(&g_seg_id_counter, 1,
                                                   memory_order_relaxed);
        pv_seg.line_no = g_current_line_no;
        pv_seg.motion_type = g_current_motion_type;
        pv_seg.seg_flags = g_state.laser_seg_flags;   // Laser B4: 引线/微连接段标记

        // 3. 推 PreviewStreamer (9529 client 收)
        PreviewStreamer_Push(&pv_seg);

        // 4. 更新 bbox (parser_thread_func 启动时 init ±1e18 哨兵, 首段必更新)
        for (int i = 0; i < AXIS_NUM; i++) {
            if (target_pos[i] < g_program_bbox_min[i]) g_program_bbox_min[i] = target_pos[i];
            if (target_pos[i] > g_program_bbox_max[i]) g_program_bbox_max[i] = target_pos[i];
        }

        // 5. 记录首/末段 seg_id (parser_thread_func 启动时 init UINT64_MAX 哨兵)
        if (g_program_first_seg_id == (uint64_t)-1) {
            g_program_first_seg_id = pv_seg.seg_id;
        }
        g_program_last_seg_id = pv_seg.seg_id;

        // 6. 更新 plan_cursor (parser 下一段 dist 计算依赖, 必须更新)
        for (int i = 0; i < AXIS_NUM; i++) {
            plan_cursor[i] = target_pos[i];
        }

        return 0;   // 不入 motion queue
    }

    // ---- 断点续切 Phase 1 (2026-09-08): SEARCH 重放校验模式 ----
    // SMC_ResumeSearch 触发: 快进重放到目标行, 不入队不推 9529。
    // 目标行首个运动推送时校验 G00 边界并冻结机械目标位姿:
    //   motion_mode==0 (模态/显式 G00) → result=1 (有效边界)
    //   其他 (G01/G02/G03)            → result=2 (非边界, ResumeSearch 返回 -3)
    // 行号比较用 g_current_line_no (物理行号, parse_gcode_line 每行入口刷新)。
    if (g_parser_ctrl.program_mode == PROGRAM_MODE_SEARCH) {
        if (g_current_line_no == g_parser_ctrl.resume_target_line &&
            atomic_load_explicit(&g_program_resume_result, memory_order_relaxed) == 0) {
            if (g_state.motion_mode == 0) {
                for (int i = 0; i < AXIS_NUM; i++) {
                    g_parser_ctrl.resume_target_pos[i] = target_pos[i];
                }
                atomic_store_explicit(&g_program_resume_result, 1, memory_order_release);
            } else {
                atomic_store_explicit(&g_program_resume_result, 2, memory_order_release);
            }
        }
        // 全部行 (含目标行自身/后续微段): 仅推进虚拟光标
        for (int i = 0; i < AXIS_NUM; i++) {
            plan_cursor[i] = target_pos[i];
        }
        return 0;
    }

    // ---- 断点续切 Phase 1: RUN 重放跳段 / 边界拦截 ----
    // SMC_ResumeStart 配置 resume_active=1 后, parser 从头重放:
    //   line < target : 已执行区间 — 仅推进 plan_cursor (G91 链/续切衔接依赖),
    //                   不入 motion queue 不推 9529 (UI 历史里已有这些段)
    //   line == target: 边界 G00 行 — 先重同步光标到实际机床位置 (跳段期间光标
    //                   走的是虚拟路径, 前导必须从实际位置规划), 再发重定位前导
    //                   (内含激光模态恢复), 本行自身不再入队 (前导已到达其目标)
    //   line > target : resume_active 已在前导时清零, 正常入队 (防御分支兜底:
    //                   边界行无运动推送时补发前导到 plan_cursor = 虚拟终点)
    if (g_parser_ctrl.program_mode == PROGRAM_MODE_RUN &&
        g_parser_ctrl.resume_active) {
        if (g_current_line_no < g_parser_ctrl.resume_target_line) {
            for (int i = 0; i < AXIS_NUM; i++) {
                plan_cursor[i] = target_pos[i];
            }
            return 0;
        }
        if (g_current_line_no == g_parser_ctrl.resume_target_line) {
            if (!g_parser_ctrl.resume_boundary_hit) {
                g_parser_ctrl.resume_boundary_hit = 1;
                g_parser_ctrl.resume_active = 0;   // 前导段走正常入队路径
                api_sync_planner_cursor();         // 虚拟光标 → 实际机床位置
                emit_resume_prelude(target_pos);
            }
            // 边界行多段推送 (RTCP 微段展开等): 后续段仅推进光标 (前导已定位)
            for (int i = 0; i < AXIS_NUM; i++) {
                plan_cursor[i] = target_pos[i];
            }
            return 0;
        }
        // line > target
        if (!g_parser_ctrl.resume_boundary_hit) {
            // 边界行未产生运动推送 (纯 modal 行): 补前导至虚拟终点
            g_parser_ctrl.resume_boundary_hit = 1;
            g_parser_ctrl.resume_active = 0;
            api_sync_planner_cursor();
            emit_resume_prelude(plan_cursor);
        } else {
            g_parser_ctrl.resume_active = 0;
        }
    }

    // ---- 第一步：计算原始偏差（mm 或 deg）----
    double delta_raw[AXIS_NUM];
    for(int i=0;i<AXIS_NUM;i++){
        delta_raw[i]=target_pos[i]-plan_cursor[i];
    }

    for(int i=0;i<AXIS_NUM;i++){
        if(fabs(delta_raw[i]) > 0.0001 && g_axis[i].max_speed <= 0.0) {
            printf("[SAFETY] %s 轴动力学未配置(max_speed=0)，拒绝执行运动指令！\n",
                   g_axis[i].axis_name);
            return -1;
        }
    }

    // ---- 第二步：统一量纲 → 等效毫米位移 ----
    double delta_mm[AXIS_NUM];
    for(int i=0;i<AXIS_NUM;i++){
        if(g_axis[i].axis_type == 1){
            if(g_axis[i].equivalent_radius <= 0.0) {
                printf("[SAFETY] %s 旋转轴等效半径未配置(%.2f)，拒绝执行！\n",
                       g_axis[i].axis_name, g_axis[i].equivalent_radius);
                return -1;
            }
            delta_mm[i] = delta_raw[i] * DEG_TO_RAD * g_axis[i].equivalent_radius;
        } else {
            delta_mm[i] = delta_raw[i];
        }
    }

    // ---- 第三步：空间合成距离（纯 mm）----
    double dist_sq = 0.0;
    for(int i=0;i<AXIS_NUM;i++){
        dist_sq += delta_mm[i] * delta_mm[i];
    }
    double dist = sqrt(dist_sq);
    if(dist < 1e-6) dist = 0.0;

    // 方向向量（预计算，mutex 内直接拷贝）
    double dir_vec[AXIS_NUM];
    for(int i=0;i<AXIS_NUM;i++){
        dir_vec[i] = (dist > 1e-6) ? delta_mm[i] / dist : 0.0;
    }

    // ---- 第三步.5：G93 强一致可行性预检 (S3 planner-rate-limiting 战役, 2026-09-19) ----
    // @Why: Ours/strict 仅当"所有轴需求速度 ≤ 硬上限"时才保持时间预算;
    //   否则该段时间契约真实不可行 (硬轴限速无法被时间契约覆盖) → 回退到
    //   常规限速 (绝不静默超过硬上限), 由上层标 feasible=0 留给 S4 处理。
    // @Match: 此处投影算法与下方短板上限环完全一致, 故得到的 r 与测量脚本
    //   按几何反推的 r = v_demand/v_limit 逐值相等 (speed-only 判定, 因
    //   strict 段恒为匀速, acc/dec/jerk 限幅本就被豁免, 不会绑定)。
    int g93_infeasible = 0;
    int strict_requested = (is_g93_strict && !g_g93_strict_off && g93_dt_sec > 1e-9);
    if (strict_requested) {
        double fr = 1.0;
        for (int i = 0; i < AXIS_NUM; i++) {
            if (fabs(delta_mm[i]) < 0.0001 || dist < 1e-6) continue;
            double axis_ratio_mm = fabs(delta_mm[i]) / dist;
            double req_v_mm = speed_sec_mm * axis_ratio_mm;
            double req_v;
            if (g_axis[i].axis_type == 1 && g_axis[i].equivalent_radius > 0.0) {
                req_v = req_v_mm / (DEG_TO_RAD * g_axis[i].equivalent_radius);
            } else {
                req_v = req_v_mm;
            }
            // 2026-09-19: 加相对容差 —— req_v == max_speed 语义上可行,
            //   无容差会让"是否越限"被 NC 文本量化的 1e-6 级舍入决定
            //   (详见 G93_FEAS_REL_EPS 处注释)。
            double lim_v = g_axis[i].max_speed * (1.0 + G93_FEAS_REL_EPS);
            if (g_axis[i].max_speed > 0.0 && req_v > lim_v) {
                double t = g_axis[i].max_speed / req_v;
                if (t < fr) fr = t;
            }
        }
        if (fr < 1.0) g93_infeasible = 1;
    }
    int eff_strict = strict_requested && !g93_infeasible ? 1 : 0;

    // ---- 第三步.6：F4 (2026-09-19) RTCP 时间切分微段的不可行回退策略 ----
    // @Why: RTCP 的 G93 直线在 parser 端已按 n = ceil(T*1000) 切成 ~1ms 的微段,
    //   **切分先于本可行性判定**。若此处判出不可行 (g93_infeasible=1), 常规
    //   回退会让每个 1ms 微段各自做一次 0 → v → 0 的 S 曲线规划; 1ms 内
    //   S_acc + S_dec >> S, planner 距离熔断把速度压到地板 ⇒ 宏观爬行。
    //   实测 S0 B4: τ/T = 46.69 (正常限速只应 5.33)。
    // @Fix: 该类微段改为**恒速通过** —— v_start = v_end = v_target, 且 v_target
    //   已在下方第四步按绑定轴 max_speed 封顶。整块累积时长 = dist/v_capped = T·r,
    //   峰值轴速恰为 max_speed, 绝不越限; 时间切分保留 ⇒ RTCP 几何保真不变。
    // @Scope: 仅 is_g93_slice (RTCP 打碎) 段。非 RTCP 的 G93 整块段 (S3/S4 的
    //   g93_nc_plain) 是单段, 回退即整块梯形, 本分支不触发, 行为逐位不变。
    int g93_capped = (is_g93_slice && strict_requested && g93_infeasible) ? 1 : 0;

    // ---- 第四步：短板效应限幅（纯配置量运算，无需 mutex）----
    // G93 强一致性模式 (eff_strict=1): 完全豁免,保证刚性时间。
    // 常规模式 (含 B2 消融 / strict 不可行回退): 按各轴 max_* 配置等比例压低,避免单轴超载。
    double final_speed_ratio = 1.0;
    double final_acc_ratio   = 1.0;
    double final_dec_ratio   = 1.0;
    double final_jerk_ratio  = 1.0;

    if(!eff_strict){
        for(int i = 0; i < AXIS_NUM; i++){
            if(fabs(delta_mm[i]) < 0.0001 || dist < 1e-6) continue;

            double axis_ratio_mm = fabs(delta_mm[i]) / dist;

            double req_v_mm = speed_sec_mm * axis_ratio_mm;
            double req_a_mm = acc_sec_mm   * axis_ratio_mm;
            double req_d_mm = dec_sec_mm   * axis_ratio_mm;
            double req_j_mm = DEFAULT_JERK * axis_ratio_mm;

            double req_v, req_a, req_d, req_j;
            if(g_axis[i].axis_type == 1 && g_axis[i].equivalent_radius > 0.0){
                double safe_r = fmax(g_axis[i].equivalent_radius, 1e-4);
                double conv = DEG_TO_RAD * safe_r;
                req_v = req_v_mm / conv;
                req_a = req_a_mm / conv;
                req_d = req_d_mm / conv;
                req_j = req_j_mm / conv;
            } else {
                req_v = req_v_mm;
                req_a = req_a_mm;
                req_d = req_d_mm;
                req_j = req_j_mm;
            }

            if(g_axis[i].max_speed > 0.0 && req_v > g_axis[i].max_speed){
                double r = g_axis[i].max_speed / req_v;
                if(r < final_speed_ratio) final_speed_ratio = r;
            }
            if(g_axis[i].max_acc > 0.0 && req_a > g_axis[i].max_acc){
                double r = g_axis[i].max_acc / req_a;
                if(r < final_acc_ratio) final_acc_ratio = r;
            }
            if(g_axis[i].max_dec > 0.0 && req_d > g_axis[i].max_dec){
                double r = g_axis[i].max_dec / req_d;
                if(r < final_dec_ratio) final_dec_ratio = r;
            }
            if(g_axis[i].max_jerk > 0.0 && req_j > g_axis[i].max_jerk){
                double r = g_axis[i].max_jerk / req_j;
                if(r < final_jerk_ratio) final_jerk_ratio = r;
            }
        }
    }

    speed_sec_mm *= final_speed_ratio;
    acc_sec_mm   *= final_acc_ratio;
    dec_sec_mm   *= final_dec_ratio;
    double jerk_sec_mm = DEFAULT_JERK * final_jerk_ratio;

    if(speed_sec_mm < 1e-6) speed_sec_mm = 1e-6;
    if(acc_sec_mm < 1e-6)   acc_sec_mm   = 1e-6;
    if(dec_sec_mm < 1e-6)   dec_sec_mm   = 1e-6;
    if(jerk_sec_mm < 1e-6)  jerk_sec_mm  = 1e-6;

    // === queue_spinlock 保护的入队临界区 ===
    // 后台线程互斥: parser/bspline/planner/watchdog 通过 queue_spinlock 串行化。
    // RT 线程【不取此锁】,仍保持 lock-free 消费 (优先级反转免疫)。
    //
    // 持锁/释放节奏:
    //   - 队列有空槽: 一次持锁完成 buffer 写入 + write_head 推进 (µs 级)
    //   - 队列满: 必须释放锁后再 sleep,否则会阻塞其他后台线程 (含 watchdog 兜底)
    int head, next_head;
    while (1) {
        // 自旋获取 spinlock (acquire): 与上一任持锁者 release 配对,看到所有 buffer 修改
        while (atomic_flag_test_and_set_explicit(&g_cmd_queue.queue_spinlock,
                                                 memory_order_acquire)) {
#if defined(__x86_64__) || defined(__i386__)
            __asm__ volatile("pause" ::: "memory");
#elif defined(__aarch64__)
            __asm__ volatile("yield" ::: "memory");
#endif
        }
        // 持锁后: read_tail 可见性由 spinlock acquire 保证,用 relaxed 读即可
        int tail = atomic_load_explicit(&g_cmd_queue.read_tail, memory_order_relaxed);
        head = atomic_load_explicit(&g_cmd_queue.write_head, memory_order_relaxed);
        next_head = (head + 1) % QUEUE_SIZE;
        if (next_head != tail) break;  // 有空槽,持锁继续

        // 队列满: 释放锁,sleep 1ms 让 RT 消费推进 read_tail
        atomic_flag_clear_explicit(&g_cmd_queue.queue_spinlock, memory_order_release);
        if (!dorun || atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire)==1) return -1;
        osal_usleep(1000);
    }

    // 写入 buffer[head]: relaxed 即可,可见性由 spinlock release + is_ready release 双重保证。
    TrajectorySegment_t *seg = &g_cmd_queue.buffer[head];
    atomic_store_explicit(&seg->is_ready, 0, memory_order_relaxed);
    seg->cmd_type = CMD_TYPE_MOTION;
    seg->is_fillet = is_fillet ? 1 : 0;
    // F4: g93_capped 段虽已丢失"严格时间契约", 仍走恒速剖面 (速度已封顶),
    //   故同样置 is_g93_strict=1 —— 使 planner 的全部 G93 豁免分支
    //   (planner.c:189/738/795/810/843/872) 生效, 前瞻扫描不得改写其 v_start/v_end,
    //   否则又会被压回 0→v→0 的爬行剖面。时间预算不再是 g93_dt_sec 而是 dist/v_capped。
    seg->is_g93_strict = g93_capped ? 1 : eff_strict;
    seg->is_rtcp_active = is_rtcp_active ? 1 : 0;
    // P2-A-4: G09/G61 精准停盖章
    // modal_exact_stop: G61 模态开启 (后续段都精准停)
    // exact_stop_this_block: G09 单次标志 (本段精准停, 消费一次)
    // 消费一次后清零, 防 G09 单独行无运动时泄漏到后续段 (Fanuc 语义保留为正常行为)
    seg->is_exact_stop = (g_state.modal_exact_stop || g_state.exact_stop_this_block) ? 1 : 0;
    g_state.exact_stop_this_block = 0;
    seg->active_wcs = wcs;   // 段内带内 WCS, RT 消费时同步 g_coord_mgr.current_coord
    for(int i = 0; i < AXIS_NUM; i++){
        seg->wcs_offset_snap[i] = wcs_offset_snap[i];  // H-1: 冻结入队瞬间的偏置向量
    }
    stamp_tilt_snapshot(seg);   // P1 G68.2: 段级倾斜面快照 (RT 反推用)
    seg->m_code = 0;
    seg->s_value = 0.0;
    seg->total_distance = dist;

    // Phase B1: 段级耦合配置快照 (运动段也需快照, RT sync_config 每段都调)
    // 注: 运动段的 aux_laser_enable/shutter/power_w/freq/gas 不填 (Phase A 设计, apply_aux
    //     只在 M 段调, 保持 g_laser_rt 模态). 但 coupling_mode 是配置同步, 必须填.
    seg->aux_laser_coupling_mode = atomic_load_explicit(&g_laser_cfg.coupling_mode,
                                                        memory_order_acquire);
    seg->aux_laser_v_thresh      = atomic_load_explicit(&g_laser_cfg.v_thresh_mm_s,
                                                        memory_order_acquire);
    // P1-5: 微连接系数段级快照 (微连接段是运动段, 必须在此快照)
    seg->aux_laser_mj_ratio      = atomic_load_explicit(&g_laser_cfg.mj_ratio,
                                                        memory_order_acquire);

    for(int i=0;i<AXIS_NUM;i++){
        seg->target_pos[i]=target_pos[i];
        seg->dir_vec[i] = dir_vec[i];
    }

    seg->v_target = speed_sec_mm / 1000.0;  // mm/s → mm/ms
    seg->acc = acc_sec_mm / 1000000.0;       // mm/s^2 → mm/ms^2
    seg->dec = dec_sec_mm / 1000000.0;
    seg->jerk = jerk_sec_mm / 1.0e9;          // mm/s^3 → mm/ms^3
    seg->v_start = 0.0;
    seg->v_end = 0.0;
    seg->v_max = seg->v_target;

    // 7段式 S 曲线绝对解析参数初始化（由 planner_recalculate 填充）
    seg->T1=0; seg->T2=0; seg->T3=0; seg->T4=0;
    seg->T5=0; seg->T6=0; seg->T7=0; seg->T_total=0;
    seg->v0=0; seg->v1=0; seg->v2=0; seg->v3=0;
    seg->v4=0; seg->v5=0; seg->v6=0;
    seg->s0=0; seg->s1=0; seg->s2=0; seg->s3=0;
    seg->s4=0; seg->s5=0; seg->s6=0;
    seg->j1=0; seg->a2=0; seg->j3=0;

    // ---- G93 强一致性预计算 (论文1 IV-C/IV-E) ----
    // IV-C 退化剖面: 纯匀速 (T4=T_total), 绝对遵守 g93_dt_sec 时间预算,
    // recompute_scurve_profile 检测到 is_g93_strict 后会跳过重算。
    // IV-E 转移剖面 (2026-09-16): 相邻严格块 v_cmd 变化时, 在同一预算内
    // 构造 jerk 受限的对称 ramp + 巡航剖面, 消除块间瞬时速度阶跃:
    //   加速边界 → exact 模式 (Theorem 1 超速巡航, 激光安全侧)
    //   减速边界 → debt  模式 (巡航钉 v_c, 签名时长修正 |δ|≤ε_t)
    //   不可行   → step 退化 (IV-C 现行为 = 阶梯地板)
    // 恒 F 链 u=w=v_c → ramp 时长为 0 → 逐字段退化为 IV-C, 零回归。
    if(g93_capped){
        // ---- F4: 不可行回退的 RTCP 微段 —— 恒速通过 (速度已按绑定轴封顶) ----
        // 时长不再是 g93_dt_sec (那是"可行时"的时间契约), 而是真实物理时长
        // dist / v_capped; 整块累积 = Σ(dist_i / v_c) = dist_block / v_capped = T·r。
        // 纯 T4 巡航, 无 T1-T3/T5-T7, 与 IV-C 退化剖面同构 (故 planner 全部豁免分支适用)。
        double v_c = seg->v_target;
        if(v_c < 1e-9) v_c = 1e-9;
        double T_ms = (v_c > 1e-9) ? (dist / v_c) : (g93_dt_sec * 1000.0);
        if(T_ms < 1e-9) T_ms = 1e-9;
        seg->T_total = T_ms;
        seg->T1 = 0.0; seg->T2 = 0.0; seg->T3 = 0.0;
        seg->T4 = T_ms; seg->T5 = T_ms; seg->T6 = T_ms; seg->T7 = T_ms;
        seg->v_target = v_c; seg->v_start = v_c;
        seg->v_end   = v_c;  seg->v_max   = v_c;
        seg->v0 = v_c; seg->v1 = v_c; seg->v2 = v_c; seg->v3 = v_c;
        seg->v4 = v_c; seg->v5 = v_c; seg->v6 = v_c;
        seg->s0 = 0.0; seg->s1 = 0.0; seg->s2 = 0.0; seg->s3 = 0.0;
        seg->s4 = dist; seg->s5 = dist; seg->s6 = dist;
        seg->j1 = 0.0; seg->a2 = 0.0; seg->j3 = 0.0;
        seg->j5 = 0.0; seg->a6 = 0.0; seg->j7 = 0.0;
        g_g93_last_vcmd = v_c;   /* 恒速段: 维持 IV-E 链状态 */
    } else if(seg->is_g93_strict){
        double T_total_ms = g93_dt_sec * 1000.0;
        double v_const = (T_total_ms > 1e-9) ? dist / T_total_ms : seg->v_target;
        if(v_const < 1e-9) v_const = 1e-9;
        double u = (g_g93_last_vcmd >= 0.0) ? g_g93_last_vcmd : 0.0;
        int mode = 2;   // 2=step (IV-C 退化)

        if (g_g93_jerk_enable && T_total_ms > 20.0 && dist > 1e-6
            && fabs(u - v_const) > 1e-9) {
            double tu_min = g93_t_ramp_min(fabs(v_const - u), seg->acc, seg->jerk);
            if (tu_min >= 0.0 && tu_min <= 0.5 * T_total_ms) {
                if (u < v_const) {
                    /* ---- exact 模式: (t_up,t_dn) 定点迭代 ≤3 轮 ---- */
                    double t_up = tu_min, t_dn = 0.0, v_h = v_const;
                    for (int it = 0; it < 3; it++) {
                        double denom = 2.0 * T_total_ms - t_up - t_dn;
                        /* w = v_const (边界规则: 出口交自身巡航) */
                        v_h = v_const + t_up * (v_const - u) / denom;
                        double tu2 = g93_t_ramp_min(fabs(v_h - u), seg->acc, seg->jerk);
                        double td2 = g93_t_ramp_min(fabs(v_h - v_const), seg->acc, seg->jerk);
                        if (tu2 < 0.0 || td2 < 0.0) { t_up = -1.0; break; }
                        int done = (fabs(tu2 - t_up) < 1e-6 && fabs(td2 - t_dn) < 1e-6);
                        t_up = tu2; t_dn = td2;
                        if (done) break;
                    }
                    if (t_up >= 0.0 && t_up + t_dn <= 0.5 * T_total_ms
                        && v_h <= v_const * (1.0 + g_g93_jerk_eps_v / 100.0)) {
                        g93_fill_phases(seg, u, v_h, v_const,
                                        t_up, T_total_ms - t_up - t_dn, t_dn, dist);
                        seg->T_total = T_total_ms;
                        seg->v_target = v_const;
                        mode = 0;
                    }
                }
                if (mode == 2) {
                    /* ---- debt 模式: 巡航钉 v_c, 入口 ramp, 签名时长修正 ----
                     * u < v_c: 时间债 (τ>T); u > v_c: 时间信用 (τ<T, 激光安全侧) */
                    double short_area = tu_min * (v_const - u) / 2.0;
                    double tau = T_total_ms + short_area / v_const;
                    if (fabs(tau - T_total_ms) <= g_g93_jerk_eps_t / 100.0 * T_total_ms
                        && tu_min <= 0.9 * T_total_ms) {
                        g93_fill_phases(seg, u, v_const, v_const,
                                        tu_min, tau - tu_min, 0.0, dist);
                        seg->T_total = tau;
                        seg->v_target = v_const;
                        mode = 1;
                    }
                }
            }
        }
        if (mode == 2) {
            /* IV-C 退化剖面 */
            seg->T_total = T_total_ms;
            seg->T1 = 0.0; seg->T2 = 0.0; seg->T3 = 0.0;
            seg->T4 = T_total_ms;
            seg->T5 = T_total_ms; seg->T6 = T_total_ms; seg->T7 = T_total_ms;
            seg->v_target = v_const; seg->v_start = v_const;
            seg->v_end = v_const;    seg->v_max = v_const;
            seg->v0 = v_const; seg->v1 = v_const; seg->v2 = v_const; seg->v3 = v_const;
            seg->v4 = v_const; seg->v5 = v_const; seg->v6 = v_const;
            seg->s0 = 0.0; seg->s1 = 0.0; seg->s2 = 0.0; seg->s3 = 0.0;
            seg->s4 = dist; seg->s5 = dist; seg->s6 = dist;
            seg->j1 = 0.0; seg->a2 = 0.0; seg->j3 = 0.0;
            seg->j5 = 0.0; seg->a6 = 0.0; seg->j7 = 0.0;
        }
        g_g93_last_vcmd = v_const;   /* 链状态: 下一严格块的入口速度 */
    } else {
        g_g93_last_vcmd = -1.0;      /* 非严格运动入队 → 断链 */
        seg->j5=0; seg->a6=0; seg->j7=0;   /* 初始化清零, planner 后填 */
    }

    for(int i=0;i<AXIS_NUM;i++){
        plan_cursor[i]=target_pos[i];
    }

    // ---- P0-b v1: 段元数据填充 + fork 副本到 PreviewStreamer ----
    // 必须在 write_head 推进之前完成, 保证 RT 消费者看到的 seg 字段完整
    // (RT 通过 is_ready + read_tail acquire 看到 seg_id/line_no/motion_type).
    // PreviewStreamer_Push 内部自旋锁 (2026-09-08 多生产者加固) + memcpy + atomic store,
    // 临界区极短, 不显著延长 queue_spinlock 持有时间.
    // 设计上 PreviewStreamer 是只读 fork 副本, 不影响 motion queue 行为.
    seg->seg_id = atomic_fetch_add_explicit(&g_seg_id_counter, 1, memory_order_relaxed);
    seg->line_no = g_current_line_no;
    seg->motion_type = g_current_motion_type;
    /* 论文1 S10 (2026-09-20): block 归属盖章 —— 未插桩路径得 uid=0, RT 忽略。
     * 必须在 PreviewStreamer_Push 之前完成 (fork 副本要带上完整元数据)。 */
    bt_stamp_segment(&seg->block_uid, &seg->block_seg_index, &seg->block_seg_count,
                     &seg->block_budget_cmd_ms, &seg->block_budget_sum_ms);
    seg->seg_flags = g_state.laser_seg_flags;   // Laser B4: 引线/微连接段标记
    PreviewStreamer_Push(seg);

    // relaxed 推进 write_head: 由 spinlock release 统一建立可见性。
    atomic_store_explicit(&g_cmd_queue.write_head, next_head, memory_order_relaxed);

    // 释放 spinlock (release): 建立 buffer 修改的 happens-before,
    // 下一任 acquire 持锁者 (planner/producer) 必定看到本段完整数据。
    atomic_flag_clear_explicit(&g_cmd_queue.queue_spinlock, memory_order_release);

    // 触发规划: planner 内部 try-lock 同一把 spinlock,
    // 失败立即返回 (生产者 push 不阻塞),由 watchdog 兜底。
    planner_recalculate(0);
    return 0;
}


// @Context: Non-RealTime Background Thread (parser / 上层管理线程)
// @Thread-Safety: Lock-Free SPSC 队列 (假设生产者串行调用)
int api_push_mcode(int m_code, double s_value, double p_value, double q_value, double r_value)
{
    if (overtravel_locked()) return -1;
    if(atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire)==1) {
        printf("[SAFETY] 系统报警中，拒绝入队M代码指令！\n");
        return -1;
    }
    if(!g_all_axis_op_ready) return -1;

    // ---- 断点续切 Phase 1 (2026-09-08): 跳段期间物理 M 码不重放 ----
    // SEARCH 全程 / RUN 的 line<target 区间: 模态已由 parser 更新 g_state,
    // 物理段不重放; 边界处的模态恢复由 emit_resume_prelude 的单条 M13 段
    // 全量快照承担 (laser_rt_apply_aux 对 M 段整快照生效)。
    // 注意: line==target 时 resume_active 已在轨迹边界拦截中清零 → 正常入队。
    if (g_parser_ctrl.program_mode == PROGRAM_MODE_SEARCH ||
        (g_parser_ctrl.program_mode == PROGRAM_MODE_RUN &&
         g_parser_ctrl.resume_active &&
         g_current_line_no < g_parser_ctrl.resume_target_line)) {
        return 0;
    }

    // === queue_spinlock 保护的入队临界区 (与 api_push_trajectory_impl 同模式) ===
    int head, next_head;
    while (1) {
        while (atomic_flag_test_and_set_explicit(&g_cmd_queue.queue_spinlock,
                                                 memory_order_acquire)) {
#if defined(__x86_64__) || defined(__i386__)
            __asm__ volatile("pause" ::: "memory");
#elif defined(__aarch64__)
            __asm__ volatile("yield" ::: "memory");
#endif
        }
        int tail = atomic_load_explicit(&g_cmd_queue.read_tail, memory_order_relaxed);
        head = atomic_load_explicit(&g_cmd_queue.write_head, memory_order_relaxed);
        next_head = (head + 1) % QUEUE_SIZE;
        if (next_head != tail) break;

        atomic_flag_clear_explicit(&g_cmd_queue.queue_spinlock, memory_order_release);
        if (!dorun || atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire)==1) return -1;
        osal_usleep(1000);
    }

    TrajectorySegment_t *seg = &g_cmd_queue.buffer[head];
    memset(seg, 0, sizeof(TrajectorySegment_t));

    seg->cmd_type      = CMD_TYPE_MCODE;
    seg->active_wcs    = g_state.modal_wcs;  // M 代码段也需携带 WCS: RT 消费 M 代码时同步翻 UI 坐标系
    {
        // H-1: M 代码段同样冻结偏置快照, RT 在 M 代码等待屏障期间推导 UI 逻辑坐标要用
        double snap[AXIS_NUM];
        snapshot_wcs_offset(g_state.modal_wcs, snap);
        for(int i = 0; i < AXIS_NUM; i++) seg->wcs_offset_snap[i] = snap[i];
    }
    seg->m_code        = m_code;
    seg->s_value       = s_value;
    seg->p_value       = p_value;
    seg->q_value       = q_value;
    seg->r_value       = r_value;
    atomic_store_explicit(&seg->is_ready, 0, memory_order_relaxed);
    seg->is_rtcp_active = 0;  // M 代码不属于 RTCP 运动路径
    seg->total_distance = 0.0;
    seg->v_target      = 0.0;
    seg->v_start       = 0.0;
    seg->v_end         = 0.0;
    seg->acc           = 0.0;
    seg->dec           = 0.0;
    seg->T1=0; seg->T2=0; seg->T3=0; seg->T4=0;
    seg->T5=0; seg->T6=0; seg->T7=0; seg->T_total=0;
    seg->v0=0; seg->v1=0; seg->v2=0; seg->v3=0;
    seg->v4=0; seg->v5=0; seg->v6=0;
    seg->s0=0; seg->s1=0; seg->s2=0; seg->s3=0;
    seg->s4=0; seg->s5=0; seg->s6=0;
    seg->j1=0; seg->a2=0; seg->j3=0;
    seg->j5=0; seg->a6=0; seg->j7=0;

    // ---- P1': 辅助状态机快照 (parser 端 g_state → seg, 供 RT 消费时同步镜像) ----
    seg->aux_spindle_mode = g_state.spindle_mode;
    seg->aux_spindle_rpm  = g_state.spindle_rpm;
    seg->aux_coolant      = g_state.coolant_state;
    seg->aux_tool_id      = g_state.current_tool_id;

    // ---- P0-Laser: 激光辅助状态机快照 (与 P1' 同链路) ----
    // M3/M5 联动 laser_enable (复用 spindle_mode); M62/M63 同步激光闸;
    // M67/M68 设置功率/频率; M10/M11/M12 选气体. 每段都拷 (含运动段),
    // 保证激光开/关与运动段 1ms 边界严格对齐.
    seg->aux_laser_enable  = (g_state.spindle_mode != 0) ? 1 : 0;
    seg->aux_laser_shutter = g_state.laser_shutter_pending;
    seg->aux_laser_power_w = g_state.laser_power_pending;
    seg->aux_laser_freq_hz = g_state.laser_freq_pending;
    seg->aux_gas_select    = g_state.gas_select;
    // P0-2: M13 辅助气压快照 (仅 M 段链路; 运动段保持模态, 与 power/freq 同语义)
    seg->aux_laser_gas_pressure = g_state.laser_gas_pressure_pending;
    // Phase B1: 段级耦合配置快照 (修复架构 BUG — 不再让 RT 读全局 g_laser_cfg)
    seg->aux_laser_coupling_mode = atomic_load_explicit(&g_laser_cfg.coupling_mode,
                                                        memory_order_acquire);
    seg->aux_laser_v_thresh      = atomic_load_explicit(&g_laser_cfg.v_thresh_mm_s,
                                                        memory_order_acquire);
    // P1-5: 微连接系数段级快照 (运动段才消费, 但 M 段也快照保持一致)
    seg->aux_laser_mj_ratio      = atomic_load_explicit(&g_laser_cfg.mj_ratio,
                                                        memory_order_acquire);
    stamp_tilt_snapshot(seg);   // P1 G68.2: M 段同样盖章 (RT 每段同步)

    // relaxed 推进 write_head: 由 spinlock release 建立可见性。
    atomic_store_explicit(&g_cmd_queue.write_head, next_head, memory_order_relaxed);
    atomic_flag_clear_explicit(&g_cmd_queue.queue_spinlock, memory_order_release);

    planner_recalculate(0);
    return 0;
}


int is_trajectory_finished(){
    // Acquire 读两侧游标: 与生产者 release 写、消费者 release 写配对,
    // 确保看到最新的队列状态 (避免 stale read 导致提前返回 1)。
    int head = atomic_load_explicit(&g_cmd_queue.write_head, memory_order_acquire);
    int tail = atomic_load_explicit(&g_cmd_queue.read_tail, memory_order_acquire);
    if(head==tail
       && g_interpolator.is_moving==0
       && g_interpolator.is_waiting_mcode==0){
        return 1;
    }
    return 0;
}

// @Context: Non-RealTime Background Thread (parser 文件解析结束调用)
// @Thread-Safety: Spin-Wait 获取 queue_spinlock 后直接调用内部核心逻辑。
//   区别于 planner_recalculate 的非阻塞 try-lock: 这里是 parser 生命周期
//   的最后一道防线，必须保证 flush 成功，否则最后一段永远得不到 is_ready=1。
// @Danger: 此处阻塞最坏约 µs 级 (持锁者的临界区为纯计算)，且 parser 线程
//          已无后续实时性要求，允许短暂阻塞。
void api_flush_planner(){
    int retries = 0;
    // Spin-Wait: 自旋直到成功获取 queue_spinlock。
    // 竞争者 (watchdog/BSpline) 持锁时间均在 µs 级，正常 1~3 次 PAUSE 即可拿到。
    while (atomic_flag_test_and_set_explicit(&g_cmd_queue.queue_spinlock,
                                             memory_order_acquire)) {
        retries++;
#if defined(__x86_64__) || defined(__i386__)
        __asm__ volatile("pause" ::: "memory");
#elif defined(__aarch64__)
        __asm__ volatile("yield" ::: "memory");
#endif
        // 防御: 10^6 次 PAUSE ≈ 50ms @ x86 (Skylake ~140 cycles/PAUSE @ 3GHz)。
        // 抢不到说明持锁者死锁/内核卡死/调度异常,放弃 flush 避免永久阻塞 parser。
        // 必须留 printf 痕迹: 这是"不该发生"的异常路径,静默 return 会掩盖真实故障。
        if (retries > 1000000) {
            printf("[FLUSH] WARN: queue_spinlock spin-wait 超时 (~50ms),"
                   "flush 放弃 - 持锁者可能死锁或调度异常\n");
            return;
        }
    }
    // 持锁成功，直接内联 planner_recalculate 的核心逻辑，
    // force_flush=1 保证全部残余段 is_ready 置 1。
    planner_recalculate_locked(1);
    atomic_flag_clear_explicit(&g_cmd_queue.queue_spinlock, memory_order_release);
}

void api_motion_pause(){
    g_interpolator.pause_request=1;
}

void api_motion_resume(){
    g_interpolator.pause_request=0;
}

// @Context: Non-RealTime Background Thread (上层管理线程调用)
// @Thread-Safety: 仅设置 alarm_reset_request 标志，由 RT 线程在 HOLD_PAUSED 安全点消化
// 安全条件：全部轴使能就绪 + 全部轴跟随误差归零
// 注意：不再检查队列和插补器状态（这两个检查曾导致死锁和竞态），
//       实际复位动作由 RT 线程在确认电机刹停(HOLD_PAUSED)后执行
//
// Hazard 2 修复 (飞车防护): 复位必须先联动中止 Parser, 并同步等待其退出,
// 再提交 RT 清队列请求。否则 parser 会继续基于报警前 cursor 推 target_pos 段,
// RT 清队列后新段继续入队 → dir_vec 撕裂物理位置 → 飞车。
int api_alarm_reset(void){
    if(atomic_load_explicit(&g_sys_alarm_state, memory_order_acquire)==0 && !overtravel_locked()){
        printf("[Alarm] 当前无报警，无需复位\n");
        return 0;
    }

    // 防重入：上一次请求尚未被 RT 线程消化，拒绝重复提交
    if(atomic_load_explicit(&g_interpolator.alarm_reset_request, memory_order_acquire)==1){
        printf("[Alarm] 上一次复位请求尚未被消化，请勿重复提交\n");
        return -2;
    }

    // ---- Hazard 2: 先联动中止 Parser ----
    // 必须在提交 RT 复位之前确保 parser 已停止 push 段, 否则清队列后仍有新段入队。
    if(g_parser_ctrl.is_running){
        g_parser_ctrl.abort_request = 1;
        printf("[Alarm] 联动中止 Parser, 等待解析线程退出...\n");
        // Spin-wait 上限 2s: parser 主循环每行检查 abort_request (gcode_parser.c:1161),
        // dwell 期间 10ms 轮询 (gcode_parser.c:1337/1344), 正常 <100ms 退出。
        for(int i = 0; i < 2000; i++){
            if(!g_parser_ctrl.is_running) break;
            osal_usleep(1000);
        }
        if(g_parser_ctrl.is_running){
            // 兜底: 超时仍未退出 (极端: parser 卡在阻塞系统调用), 强制继续复位。
            // RT 清队列仍会丢弃未消费段, 但若 parser 此后才推新段, 仍可能撕裂 —
            // 此处仅告警, 由上层决定是否进一步处置 (如 kill 线程)。
            printf("[Alarm] 警告: Parser 2s 内未退出, 强制继续复位 (注意残留段风险)\n");
        }
        // abort_request 复位由下次 SMC_RunGCodeFile 统一处理 (smc_api.c:403),
        // 不在此处清零 — 防 parser 在 exit 路径上误判。
    }

    // 提交复位请求，由 RT 线程在安全点(HOLD_PAUSED && op_ready)执行实际状态清理
    atomic_store_explicit(&g_interpolator.alarm_reset_request, 1, memory_order_release);

    printf("[Alarm] 复位请求已提交，等待 RT 线程在安全点确认...\n");
    return 0;
}

void axis_sys_init(void)
{
    // 0. 轴数据结构初始化
    memset(g_axis,0,sizeof(g_axis));
    for(int i=0;i<26;i++) g_axis_map[i]=-1; // 轴映射表全部置为未映射

    // 1. 插补器初始化 (零填充足够,无 atomic 字段需要单独初始化)
    memset(&g_interpolator,0,sizeof(Interpolator_t));

    // 2. Hybrid CommandQueue 初始化:
    //    - buffer 由生产者在使用槽位时自行初始化,无需清零
    //    - write_head / read_tail / queue_spinlock 必须显式原子初始化
    atomic_store_explicit(&g_cmd_queue.write_head, 0, memory_order_relaxed);
    atomic_store_explicit(&g_cmd_queue.read_tail,  0, memory_order_relaxed);
    atomic_flag_clear_explicit(&g_cmd_queue.queue_spinlock, memory_order_release);


    // 3. 规划器光标初始化
    for(int i=0;i<AXIS_NUM;i++){
        plan_cursor[i]=0.0;
    }

    // 4. 全局状态标志初始化
    g_all_axis_op_ready=0;
    g_all_axis_reach=0;

    for(int i=0;i<AXIS_NUM;i++){
        g_axis[i].pulse_per_unit=10000.0; // 默认10000脉冲/单位
        // 动力学安全默认值：防止未配置时零速死锁或无限速飞车
        g_axis[i].max_speed = 200.0;  // mm/s
        g_axis[i].max_acc   = 200.0;  // mm/s^2
        g_axis[i].max_dec   = 200.0;  // mm/s^2
        g_axis[i].max_jerk  = 5000.0; // mm/s^3
        // 旋转轴等效半径默认值：用户须通过 SMC_ConfigAxisDynamics 覆盖
        g_axis[i].equivalent_radius = 0.0; // 0.0 表示未配置，退化回原始行为
    }

    // 5.
    g_interpolator.virtual_time_ms=0.0;
    g_interpolator.time_scale=1.0;
    g_interpolator.hold_state=HOLD_NORMAL;
    g_interpolator.pause_request=0;

    printf("[系统初始化] 五轴控制系统已初始化，等待SOEM主站配置...\n");




}

/************************ 单轴SDO配置PP模式 ************************/
int axis_sdo_config_pp(int axis_idx)
{
    
    return axis_sdo_config_mode(axis_idx, CSP_MODE);
    
    
    /*if (axis_idx < 0 || axis_idx >= AXIS_NUM)
    {
        printf("[SDO错误] 轴索引越界！输入索引：%d，最大索引：%d\n", axis_idx, AXIS_NUM-1);
        return;
    }
    if (g_axis[axis_idx].is_error) return; // 故障轴跳过

    uint8 pp_mode = 0x01; // CiA402 PP模式=1
    int sz = sizeof(pp_mode);
    ecx_SDOwrite(&ctx, g_axis[axis_idx].slave_id, 0x6060, 0x00, FALSE, sz, &pp_mode, EC_TIMEOUTRXM);
    osal_usleep(200000);
    if (ecx_SDOwrite(&ctx, g_axis[axis_idx].slave_id, 0x6060, 0x00, FALSE, sz, &pp_mode, EC_TIMEOUTRXM) == 0)
    {
        printf("[SDO配置] %s PP模式配置成功(0x6060=1)\n", g_axis[axis_idx].axis_name);
    }
    else
    {
        printf("[SDO错误] %s PP模式配置失败！请检查从站ID和SAFE_OP状态\n", g_axis[axis_idx].axis_name);
        g_axis[axis_idx].is_error = 1;
        exit(-1); // 配置失败直接退出，
    }*/


}

int axis_sdo_config_mode(int axis_idx, uint8_t mode)
{
    if (g_sim_mode) return 0; // 仿真模式: 跳过真实 SDO 写入
    if (axis_idx < 0 || axis_idx >= AXIS_NUM)
    {
        printf("[SDO错误] 轴索引越界！输入索引：%d，最大索引：%d\n", axis_idx, AXIS_NUM-1);
        return -1;
    }
    if (g_axis[axis_idx].is_error) return 0;

    int sz = sizeof(mode);
    int fail = 0;
    // 1.写入CiA402模式值（0x6060）
    for(int s=0;s<g_axis[axis_idx].slave_count;s++){
        int wkc = ecx_SDOwrite(&ctx, g_axis[axis_idx].slave_ids[s], 0x6060, 0x00, FALSE, sz, &mode, EC_TIMEOUTRXM);
        /* 回读 0x6061 (Modes of operation display) 校验 (2026-11-27):
         * 驱动器未真正进 CSP 时, 后续 CSP 目标位置写入无效, 主站此前无从得知。 */
        uint8_t mode_rd = 0;
        int rsz = (int)sizeof(mode_rd);
        int wkc_rd = (wkc > 0)
            ? ecx_SDOread(&ctx, g_axis[axis_idx].slave_ids[s], 0x6061, 0x00, FALSE, &rsz, &mode_rd, EC_TIMEOUTRXM)
            : 0;
        if (wkc_rd <= 0 || rsz != (int)sizeof(mode_rd) || mode_rd != mode) {
            printf("[SDO错误] 站 %d (%s): 0x6060=%u 写入/回读 0x6061 校验失败 "
                   "(回读=%u, write wkc=%d, read wkc=%d) — 拒绝进 OP\n",
                   g_axis[axis_idx].slave_ids[s], g_axis[axis_idx].axis_name,
                   (unsigned)mode, (unsigned)mode_rd, wkc, wkc_rd);
            fail = 1;
        }
        osal_usleep(200000); 

        //sz=sizeof(g_axis[axis_idx].pp_target_pos);
        //ecx_SDOwrite(&ctx, g_axis[axis_idx].slave_id, 0x607A, 0x00, FALSE, sz, &g_axis[axis_idx].pp_target_pos, EC_TIMEOUTRXM);
        //osal_usleep(200000);
           // 2. 读回当前模式，验证是否配置成功
    }
    return fail ? -1 : 0;
}

// SDO读取函数（读取指定索引/子索引的值）
uint8_t axis_sdo_read_mode(int axis_idx)
{
    if (g_sim_mode) return CSP_MODE; // 仿真模式: 返回 CSP 模式
    uint8_t mode = 0;
    int sz = sizeof(mode);
    // 调用SOEM的SDO读函数（ecx_SDOread，与write逻辑对称）
    int wkc = ecx_SDOread(&ctx, g_axis[axis_idx].slave_id, 0x6060, 0x00, FALSE, &sz, &mode, EC_TIMEOUTRXM);
    
    // 即使wkc=0，也返回读取到的mode（可能有效）
    return mode;
}

/************************ PDO写（控制字+目标位置） ************************/
void axis_pdo_write(int slave_id, uint16 cw, int32 pos)
{
    // ---- 仿真模式: 转发到 sim_drive 推进状态机 + 一阶伺服 ----
    if (g_sim_mode) {
        int axis_idx, subidx;
        if (sim_drive_lookup_slave(slave_id, &axis_idx, &subidx) == 0) {
            uint64_t cyc = atomic_load_explicit(&g_sim_rt_cycle, memory_order_relaxed);
            sim_drive_step_axis(axis_idx, subidx, cw, pos, cyc);
            g_axis[axis_idx].sim_cmd_cw    = cw;
            g_axis[axis_idx].sim_target_pos = pos;
        }
        return;
    }

    // 越界检查
    if (slave_id <= 0 || slave_id > ctx.slavecount) return;

    // 空指针检查+故障置位
    uint8 *out = ctx.slavelist[slave_id].outputs;
    if (!out)
    {
        printf("[PDO错误] 从站 %d PDO输出缓冲区为空！\n", slave_id);
        return;
    }

    // 写入控制字（2字节，小端）
    out[PDO_CW_BYTE0] = cw & 0xFF;
    out[PDO_CW_BYTE1] = (cw >> 8) & 0xFF;

    // 写入目标位置（4字节，小端，台达B3-E标准）
    out[PDO_POS_BYTE0] = pos & 0xFF;
    out[PDO_POS_BYTE1] = (pos >> 8) & 0xFF;
    out[PDO_POS_BYTE2] = (pos >> 16) & 0xFF;
    out[PDO_POS_BYTE3] = (pos >> 24) & 0xFF;
}

/************************ 单轴PDO读（状态字） ************************/
uint16 axis_pdo_read_sw(int slave_id)
{
    // ---- 仿真模式: 查 sim_drive 内部 CiA402 状态 (含 SW_ERROR / SW_TARGET_REACH) ----
    if (g_sim_mode) {
        int axis_idx, subidx;
        if (sim_drive_lookup_slave(slave_id, &axis_idx, &subidx) == 0) {
            return sim_drive_get_sw(axis_idx, subidx);
        }
        return 0x0000;
    }

    // 1. 基础校验：索引越界/轴故障/从站ID无效
    if (slave_id <= 0 || slave_id > ctx.slavecount) return 0xFFFF;

    // 2. 取 PDO 输入缓冲区; 为空 (拓扑未就绪) 按"状态字无效"处理。
    //    本函数在硬 RT 线程调用: 不能 sleep 重试, 也不能解引用空指针 (0xFFFF 含故障位,
    //    状态机会按故障取证 → 上报, 而不是静默读到 0)。
    uint8 *in = ctx.slavelist[slave_id].inputs;
    if (!in) return 0xFFFF;

    // 3. 解析状态字（小端序：低字节在前，高字节在后）
    uint16 sw = (uint16)(in[PDO_SW_BYTE1] << 8 | in[PDO_SW_BYTE0]);
    return sw;
}

/************************ 状态位解析函数（上层调用） ************************/
// 判断某状态位是否为1
int axis_check_sw_bit(int axis_idx, uint16 bit_mask)
{
    uint16 sw = axis_pdo_read_sw(axis_idx);
    if (sw == 0xFFFF) return -1; // 读取失败
    return (sw & bit_mask) ? 1 : 0; // 1=位有效，0=位无效
}

// 打印状态字详细解析（调试用）
void axis_print_sw_detail(int axis_idx)
{
    uint16 sw = axis_pdo_read_sw(axis_idx);
    if (sw == 0xFFFF) {
        printf("[状态字解析] %s 读取失败！\n", g_axis[axis_idx].axis_name);
        return;
    }

    printf("[状态字解析] %s 完整值：0x%04X\n", g_axis[axis_idx].axis_name, sw);
    printf("  - 准备功能启动：%s\n", (sw & SW_READY_FUNC_START) ? "是" : "否");
    printf("  - 伺服准备完成：%s\n", (sw & SW_SERVO_READY) ? "是" : "否");
    printf("  - 伺服使能：%s\n", (sw & SW_SERVO_ENABLE) ? "是" : "否");
    printf("  - 异常信号：%s\n", (sw & SW_ERROR) ? "是" : "否");
    printf("  - 入力侧供电：%s\n", (sw & SW_MAIN_POWER_ON) ? "是" : "否");
    printf("  - 紧急停止：%s\n", (sw & SW_EMERGENCY_STOP) ? "是" : "否");
    printf("  - 警告信号：%s\n", (sw & SW_WARNING) ? "是" : "否");
    printf("  - 远程控制：%s\n", (sw & SW_REMOTE_CTRL) ? "是" : "否");
    printf("  - 目标到达：%s\n", (sw & SW_TARGET_REACH) ? "是" : "否");
}


/************************ 配置CSP模式所有参数 ************************/
void axis_config_csp_params(int axis_idx)
{
    if (g_sim_mode) return; // 仿真模式: 跳过真实 SDO 配置
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) return;
    
    int slave_id = g_axis[axis_idx].slave_id;
    printf("\n========== 配置 %s CSP参数（修正版） ==========\n", g_axis[axis_idx].axis_name);
    
    // 1. 最大轮廓速度 (0x607F) - 单位: pulse/s
    // 使用驱动器实际支持的值（从读回值看，60000是有效的）
    uint32_t profile_velocity = 60000;  // 60k pulse/s = 60 pulse/ms
    int wkc = ecx_SDOwrite(&ctx, slave_id, 0x607F, 0x00, FALSE, 4, &profile_velocity, EC_TIMEOUTRXM);
    osal_usleep(50000);
    
    // 读回验证
    uint32_t read_vel = 0;
    int sz = sizeof(read_vel);
    ecx_SDOread(&ctx, slave_id, 0x607F, 0x00, FALSE, &sz, &read_vel, EC_TIMEOUTRXM);
    printf("0x607F 最大轮廓速度: %d pulse/s\n", read_vel);
    
    for(int i=0;i<AXIS_NUM;i++){
        int32_t actual_pos = 0;
        sz = sizeof(actual_pos);
        ecx_SDOread(&ctx, g_axis[i].slave_id, 0x6064, 0x00, FALSE, &sz, &actual_pos, EC_TIMEOUTRXM);
        g_axis[i].target_pos=actual_pos;
    }
    /*// 2. 加速度 (0x6083) - 使用驱动器支持的值
    uint32_t acceleration = 10000;  // 从读回值看，19264附近是有效的
    ecx_SDOwrite(&ctx, slave_id, 0x6083, 0x00, FALSE, 4, &acceleration, EC_TIMEOUTRXM);
    osal_usleep(50000);
    
    uint32_t read_acc = 0;
    ecx_SDOread(&ctx, slave_id, 0x6083, 0x00, FALSE, &sz, &read_acc, EC_TIMEOUTRXM);
    printf("0x6083 加速度: %d pulse/s²\n", read_acc);
    
    // 3. 减速度 (0x6084) - 与加速度相同
    ecx_SDOwrite(&ctx, slave_id, 0x6084, 0x00, FALSE, 4, &acceleration, EC_TIMEOUTRXM);
    osal_usleep(50000);
    
    uint32_t read_dec = 0;
    ecx_SDOread(&ctx, slave_id, 0x6084, 0x00, FALSE, &sz, &read_dec, EC_TIMEOUTRXM);
    printf("0x6084 减速度: %d pulse/s²\n", read_dec);
     */ 
    // 4. 软件限位保持不变
    int32_t min_pos = -1000000;
    int32_t max_pos = 1000000;
    ecx_SDOwrite(&ctx, slave_id, 0x607D, 0x01, FALSE, 4, &min_pos, EC_TIMEOUTRXM);
    osal_usleep(30000);
    ecx_SDOwrite(&ctx, slave_id, 0x607D, 0x02, FALSE, 4, &max_pos, EC_TIMEOUTRXM);
    osal_usleep(30000);
    
    printf("========== %s CSP参数配置完成 ==========\n\n", g_axis[axis_idx].axis_name);
}


/************************ 读取CSP运行状态 ************************/
void axis_read_csp_status(int axis_idx)
{
    if (g_sim_mode) return; // 仿真模式: 无真实驱动器状态可读
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) return;
    
    int slave_id = g_axis[axis_idx].slave_id;
    
    // 1. 状态字
    uint16_t sw = axis_pdo_read_sw(axis_idx);
    
    // 2. 当前模式 (0x6061)
    uint8_t current_mode = 0;
    int sz = sizeof(current_mode);
    ecx_SDOread(&ctx, slave_id, 0x6061, 0x00, FALSE, &sz, &current_mode, EC_TIMEOUTRXM);
    
    // 3. 实际位置 (0x6064)
    int32_t actual_pos = 0;
    sz = sizeof(actual_pos);
    ecx_SDOread(&ctx, slave_id, 0x6064, 0x00, FALSE, &sz, &actual_pos, EC_TIMEOUTRXM);
    
    // 4. 跟随误差 (0x60F4)
    int32_t following_error = 0;
    sz = sizeof(following_error);
    ecx_SDOread(&ctx, slave_id, 0x60F4, 0x00, FALSE, &sz, &following_error, EC_TIMEOUTRXM);
    
    // 5. 速度实际值 (0x606C)
    int32_t actual_vel = 0;
    sz = sizeof(actual_vel);
    ecx_SDOread(&ctx, slave_id, 0x606C, 0x00, FALSE, &sz, &actual_vel, EC_TIMEOUTRXM);
    
    printf("\n========== %s 运行状态 ==========\n", g_axis[axis_idx].axis_name);
    printf("状态字: 0x%04X (bit3=%d, bit12=%d)\n", sw, (sw>>3)&1, (sw>>12)&1);
    printf("当前模式 (0x6061): %d %s\n", current_mode, 
           (current_mode == 8) ? "(CSP)" : "(其他)");
    printf("目标位置: %d\n", g_axis[axis_idx].target_pos);
    printf("实际位置 (0x6064): %d\n", actual_pos);
    printf("跟随误差 (0x60F4): %d\n", following_error);
    printf("实际速度 (0x606C): %d pulse/s\n", actual_vel);
    
    if(actual_pos != g_axis[axis_idx].target_pos) {
        printf("⚠️ 实际位置与目标位置不符！差值: %d\n", 
               g_axis[axis_idx].target_pos - actual_pos);
    }
    
    if(following_error > 1000) {
        printf("⚠️ 跟随误差过大！\n");
    }
    
    printf("=====================================\n");
}

void check_pdo_mapping(int axis_idx)
{
    if (g_sim_mode) { printf("[SIM] check_pdo_mapping: 仿真模式下跳过\n"); return; }
    int slave_id = g_axis[axis_idx].slave_id;
    
    printf("\n========== %s PDO映射检查 ==========\n", g_axis[axis_idx].axis_name);
    
    // 检查RxPDO分配 (0x1C12)
    uint8_t sub_count = 0;
    int sz = 1;
    ecx_SDOread(&ctx, slave_id, 0x1C12, 0x00, FALSE, &sz, &sub_count, EC_TIMEOUTRXM);
    printf("RxPDO分配 (0x1C12) 子索引数: %d\n", sub_count);
    
    for(int i = 1; i <= sub_count && i <= 10; i++) {
        uint16_t pdo_num = 0;
        sz = 2;
        ecx_SDOread(&ctx, slave_id, 0x1C12, i, FALSE, &sz, &pdo_num, EC_TIMEOUTRXM);
        printf("  RxPDO[%d] = 0x%04X\n", i, pdo_num);
        
        // 打印RxPDO详细映射
        if(pdo_num >= 0x1600 && pdo_num <= 0x1603) {
            uint8_t map_sub = 0;
            sz = 1;
            ecx_SDOread(&ctx, slave_id, pdo_num, 0x00, FALSE, &sz, &map_sub, EC_TIMEOUTRXM);
            printf("    RxPDO 0x%04X 映射对象数: %d\n", pdo_num, map_sub);
            
            for(int j = 1; j <= map_sub; j++) {
                uint32_t mapping = 0;
                sz = 4;
                ecx_SDOread(&ctx, slave_id, pdo_num, j, FALSE, &sz, &mapping, EC_TIMEOUTRXM);
                uint16_t index = (mapping >> 16) & 0xFFFF;
                uint8_t sub = (mapping >> 8) & 0xFF;
                uint8_t bits = mapping & 0xFF;
                printf("      0x%04X:%02X (%d bits)\n", index, sub, bits);
            }
        }
    }
    
    // 检查TxPDO分配 (0x1C13) - 关键修改：打印详细映射
    sz = 1;
    ecx_SDOread(&ctx, slave_id, 0x1C13, 0x00, FALSE, &sz, &sub_count, EC_TIMEOUTRXM);
    printf("\nTxPDO分配 (0x1C13) 子索引数: %d\n", sub_count);
    
    for(int i = 1; i <= sub_count && i <= 10; i++) {
        uint16_t pdo_num = 0;
        sz = 2;
        ecx_SDOread(&ctx, slave_id, 0x1C13, i, FALSE, &sz, &pdo_num, EC_TIMEOUTRXM);
        printf("  TxPDO[%d] = 0x%04X\n", i, pdo_num);
        
        // ========== 关键修改：打印TxPDO详细映射 ==========
        if(pdo_num >= 0x1A00 && pdo_num <= 0x1A03) {
            uint8_t map_sub = 0;
            sz = 1;
            ecx_SDOread(&ctx, slave_id, pdo_num, 0x00, FALSE, &sz, &map_sub, EC_TIMEOUTRXM);
            printf("    TxPDO 0x%04X 映射对象数: %d\n", pdo_num, map_sub);
            
            for(int j = 1; j <= map_sub; j++) {
                uint32_t mapping = 0;
                sz = 4;
                ecx_SDOread(&ctx, slave_id, pdo_num, j, FALSE, &sz, &mapping, EC_TIMEOUTRXM);
                uint16_t index = (mapping >> 16) & 0xFFFF;
                uint8_t sub = (mapping >> 8) & 0xFF;
                uint8_t bits = mapping & 0xFF;
                printf("      0x%04X:%02X (%d bits)\n", index, sub, bits);
                
                // 检查是否包含实际位置
                if(index == 0x6064) {
                    printf("      ✅ 包含实际位置 (0x6064)\n");
                }
            }
        }
    }
    
    printf("=====================================\n");
}

void read_error_history(int axis_idx)
{
    if (g_sim_mode) { printf("[SIM] read_error_history: 仿真模式下跳过\n"); return; }
    int slave_id = g_axis[axis_idx].slave_id;
    
    printf("\n========== %s 故障历史 ==========\n", g_axis[axis_idx].axis_name);
    
    // 读取故障码数量
    uint8_t err_count = 0;
    int sz = sizeof(err_count);
    ecx_SDOread(&ctx, slave_id, 0x1003, 0x00, FALSE, &sz, &err_count, EC_TIMEOUTRXM);
    printf("故障记录数: %d\n", err_count);
    
    // 读取每个故障码
    for(int i = 1; i <= err_count && i <= 8; i++) {
        uint32_t err_code = 0;
        sz = sizeof(err_code);
        ecx_SDOread(&ctx, slave_id, 0x1003, i, FALSE, &sz, &err_code, EC_TIMEOUTRXM);
        printf("故障[%d]: 0x%08X\n", i, err_code);
        
        // 常见故障码解释
        switch(err_code & 0xFFFF) {
            case 0x2310:
                printf("  位置跟随误差过大\n");
                break;
            case 0x2320:
                printf("  速度过快\n");
                break;
            case 0x5110:
                printf("  参数设置错误\n");
                break;
            case 0x7380:
                printf("  紧急停止\n");
                break;
            default:
                printf("  请查阅台达B3手册\n");
        }
    }
    
    // 清除故障历史（谨慎使用）
    // uint8_t clear = 0;
    // ecx_SDOwrite(&ctx, slave_id, 0x1003, 0x00, FALSE, 1, &clear, EC_TIMEOUTRXM);
    
    printf("====================================\n");
}

/*********************** 写控制字（使能过程用） ************************/
void axis_pdo_write_cw_only(int axis_idx, uint16 cw)
{
    // 越界检查
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) return;
    if (g_axis[axis_idx].is_error) return;

    uint8 *out = ctx.slavelist[g_axis[axis_idx].slave_id].outputs;
    if (!out)
    {
        g_axis[axis_idx].is_error = 1;
        printf("[PDO错误] %s PDO输出缓冲区为空！\n", g_axis[axis_idx].axis_name);
        return;
    }

    // 写入控制字
    out[PDO_CW_BYTE0] = cw & 0xFF;
    out[PDO_CW_BYTE1] = (cw >> 8) & 0xFF;
    
  
}

void diagnose_sync_failure(int axis_idx)
{
    if (g_sim_mode) { printf("[SIM] diagnose_sync_failure: 仿真模式下跳过\n"); return; }
    int slave_id = g_axis[axis_idx].slave_id;
    
    printf("\n========== %s 同步诊断 ==========\n", g_axis[axis_idx].axis_name);
    
    // 1. 检查DC同步状态 (0x1C32:08)
    uint16_t sync_error = 0;
    int sz = 2;
    ecx_SDOread(&ctx, slave_id, 0x1C32, 0x08, FALSE, &sz, &sync_error, EC_TIMEOUTRXM);
    printf("0x1C32:08 (同步错误) = 0x%04X\n", sync_error);
    
    // 2. 检查周期过小/过大计数
    uint32_t cycle_small = 0, cycle_large = 0;
    sz = 4;
    ecx_SDOread(&ctx, slave_id, 0x1C32, 0x0A, FALSE, &sz, &cycle_small, EC_TIMEOUTRXM);
    ecx_SDOread(&ctx, slave_id, 0x1C32, 0x0B, FALSE, &sz, &cycle_large, EC_TIMEOUTRXM);
    printf("周期过小计数: %d\n", cycle_small);
    printf("周期过大计数: %d\n", cycle_large);
    
    // 3. 检查当前同步模式 (0x1C32:01)
    uint16_t sync_mode = 0;
    sz = 2;
    ecx_SDOread(&ctx, slave_id, 0x1C32, 0x01, FALSE, &sz, &sync_mode, EC_TIMEOUTRXM);
    printf("当前同步模式: %d (2=DC模式)\n", sync_mode);
    
    // 4. 检查DC激活状态
    printf("DCactive: %d\n", ctx.slavelist[slave_id].DCactive);
    printf("DCcycle: %d ns\n", ctx.slavelist[slave_id].DCcycle);
    
    // 5. 读取警告码 (0x1003可能记录警告)
    uint8_t err_count = 0;
    sz = 1;
    ecx_SDOread(&ctx, slave_id, 0x1003, 0x00, FALSE, &sz, &err_count, EC_TIMEOUTRXM);
    printf("故障记录数: %d\n", err_count);
    for(int i = 1; i <= err_count; i++) {
        uint32_t err_code = 0;
        sz = 4;
        ecx_SDOread(&ctx, slave_id, 0x1003, i, FALSE, &sz, &err_code, EC_TIMEOUTRXM);
        printf("  故障[%d]: 0x%08X\n", i, err_code);
    }
    
    printf("====================================\n");
}



/************************ 从PDO读取实际位置 ************************/
int32 axis_pdo_read_pos(int slave_id)
{
    // ---- 仿真模式: 返回 sim_drive 一阶低通推算的实际位置 ----
    if (g_sim_mode) {
        int axis_idx, subidx;
        if (sim_drive_lookup_slave(slave_id, &axis_idx, &subidx) == 0) {
            return sim_drive_get_pos(axis_idx, subidx);
        }
        return 0;
    }

    if (slave_id <=0 || slave_id > ctx.slavecount) return 0;
    
    uint8 *in = ctx.slavelist[slave_id].inputs;
    if (!in) return 0;
    
    // TxPDO 0x1A01 映射：偏移0-1状态字，偏移2-5实际位置
    int32_t actual_pos = (int32_t)(
        in[2] | 
        (in[3] << 8) | 
        (in[4] << 16) | 
        (in[5] << 24)
    );
    
    return actual_pos;
}

/************************ 从PDO读取跟随误差 (0x60F4) ************************/
int32_t axis_pdo_read_follow_err(int slave_id)
{
    // ---- 仿真模式: 返回 sim_drive 的 (target - actual) ----
    if (g_sim_mode) {
        int axis_idx, subidx;
        if (sim_drive_lookup_slave(slave_id, &axis_idx, &subidx) == 0) {
            return sim_drive_get_follow_err(axis_idx, subidx);
        }
        return 0;
    }

    if (slave_id <=0 || slave_id > ctx.slavecount) return 0;

    uint8 *in = ctx.slavelist[slave_id].inputs;
    if (!in) return 0;

    int32_t follow_err = (int32_t)(
        in[PDO_FOLLOW_BYTE0] |
        (in[PDO_FOLLOW_BYTE1] << 8) |
        (in[PDO_FOLLOW_BYTE2] << 16) |
        (in[PDO_FOLLOW_BYTE3] << 24)
    );

    return follow_err;
}

/************************ 执行原点复归 (Homing) ************************/
// P0-1 工业级回零状态机 (重构 v2)
// @Context: Non-RealTime (parser_thread G28 路径 或 SMC_HomeAxis/HomeAll 异步路径)
// @Safe: 含 SDO 写 + osal_usleep 阻塞轮询, 严禁从 RT 调用
//
// 5 状态机 (g_interpolator.homing_state):
//   0=IDLE → 1=PENDING (RT cycle 头消费 pending_req)
//          → 2=RUNNING (axis_homing 入口设; 期间 RT 冻结 queue + 跳过该轴 CSP PDO 写)
//          → 3=DONE / 4=FAULT
//
// v1 仅 method 35 (软件法): 把当前位置标为零, 需 JOG 前置定位
// 双驱同步: 主从 motor 同时触发 CiA402 homing
// 错误恢复: FAULT 时单轴回滚 homing_shift + current_cmd_pos 到快照值 (v2: home_offset 常量不动)
//   (HomeAll 串行回滚由 axis_homing_multi 管理)
//
// sim_mode: 直接 state=DONE 不调 SDO (让状态机逻辑可验证)
void axis_homing(int axis_idx)
{
    // ① 边界检查
    if (axis_idx < 0 || axis_idx >= AXIS_NUM) {
        g_interpolator.homing_state = 4;
        return;
    }
    if (g_axis[axis_idx].slave_count < 1 || g_axis[axis_idx].slave_ids[0] <= 0) {
        printf("[Homing] %s 未配置从站\n", g_axis[axis_idx].axis_name);
        g_interpolator.homing_state = 4;
        return;
    }

    int source = g_interpolator.homing_source;
    HomingAxisCfg_t *cfg = &g_homing_cfg.axis[axis_idx];
    int timeout_ms = cfg->timeout_ms;
    /* v1.5 (2026-08-28): 运行方法以触发时拷贝为准 (multi 逐轴设置)。语义:
     *   35 = 回当前激活 WCS 逻辑零点的物理运动 (RT 运动块, 全程 CSP, 无 SDO;
     *        G54 偏置默认 0 时 = 上电锚定机械零点。原"当前位置标为零"语义
     *        已移至 SMC_SetOriginHere — WCS 偏置写入, 不再走回零状态机)
     *   1-19 = 真开关回零 (v2 预留: HM 模式 SDO + bit12, 即原实机路径) */
    int method     = g_interpolator.homing_method_in_use;

    printf("[Homing] %s 开始回零 (method=%d, timeout=%d ms)\n",
           g_axis[axis_idx].axis_name, method, timeout_ms);

    // ①.5 B2 (2026-07-23): 双驱龙门 pre-align (axis_homing 入口, state 已 == RUNNING)
    //   仅 slave_count==2 且 gantry_align_tol_pulse>0 时执行
    //   触发条件: |p_master - p_slave| > tol_pulse
    //
    //   算法 (主从对称对中到中点, 物理正确, 实机避免单边撞限位):
    //     p_center = (p_m + p_s) / 2
    //     设临时 homing_shift 让 master_target_pulse == slave_target_pulse == p_center
    //       master_target = logical + home_offset[0] + homing_shift[0] = p_center
    //       slave_target  = logical + home_offset[1] + homing_shift[1] = p_center
    //     其中 logical = current_cmd_pos * pulse_per_unit (Non-RT 当前位置)
    //     RT 周期写 PDO (理想路径), sim_drive/真伺服让 master/slave motor pos
    //     各自从 p_m/p_s 收敛到 p_center (各走 |delta|/2 距离, 对称)
    //     收敛后 method 35 锚定时 p_m_new ≈ p_s_new, homing_shift 锚定正确
    //
    //   注: 旧版 (homing_shift[1]=delta) 假设 home_offset 锚定时主从 pos 已有差,
    //       但 sim_drive_inject_gantry_offset 只改 pos 不改 home_offset, 假设不成立.
    //       对称对中算法不依赖该假设, sim 和实机都正确.
    //
    //   ⚠️ 架构限制 (v1.5 已解决 — 见下):
    //     旧版 ecat_core RUNNING 时 RT 跳过该轴 PDO 写 (CiA402 HM 接管设计),
    //     实机 homing_shift[0/1] 不经 PDO 下发 → master/slave 不收敛, 实机
    //     pre-align 不工作 (仅 sim 有 sim_drive_step_toward workaround)。
    //   v1.5 (2026-08-28): m35 改为 RT 运动块回零, 驱动器全程 CSP, RT 在
    //     RUNNING 期间【继续写该轴 PDO】(ecat_core PDO 豁免条件加 method!=35) —
    //     临时 homing_shift 实时下发, 实机 pre-align 随之生效 (原架构债消除)。
    //
    //   sim_mode 也走此路径 (验证 mock 不需要真实 SDO, 但需 sim_drive_step_toward 推进 pos)
    int slave_count_pre = g_axis[axis_idx].slave_count;
    if (slave_count_pre == 2 && cfg->gantry_align_tol_pulse > 0) {
        int sid_m = g_axis[axis_idx].slave_ids[0];
        int sid_s = g_axis[axis_idx].slave_ids[1];
        int32_t p_m = axis_pdo_read_pos(sid_m);
        int32_t p_s = axis_pdo_read_pos(sid_s);
        int32_t delta = p_m - p_s;
        int32_t abs_delta = (delta >= 0) ? delta : -delta;

        if (abs_delta > cfg->gantry_align_tol_pulse) {
            EventLogger_Push(SEVERITY_INFO, source, 0x000C, delta,
                             "gantry pre-align triggered");
            printf("[Homing] %s pre-align: delta=%d pulse > tol=%d, 对中...\n",
                   g_axis[axis_idx].axis_name, delta,
                   cfg->gantry_align_tol_pulse);

            // 算中点 pulse (int32 算术: p_m+p_s 各 ~1e7 量级, 安全)
            int32_t p_center = (p_m + p_s) / 2;

            // 算 logical_pulse (Non-RT current_cmd_pos → pulse)
            // 防御: pulse_per_unit <= 0 视为异常配置, 跳过 pre-align
            double ppu = g_axis[axis_idx].pulse_per_unit;
            if (!(ppu > 0.0)) {
                printf("[Homing] %s pre-align 跳过: pulse_per_unit=%.3f 非法\n",
                       g_axis[axis_idx].axis_name, ppu);
            } else {
                int32_t logical_pulse = (int32_t)(g_axis[axis_idx].current_cmd_pos * ppu);

                // 读 home_offset (首周期锚定后严格只读, Non-RT 安全)
                int32_t ho_m = g_axis[axis_idx].home_offset[0];
                int32_t ho_s = g_axis[axis_idx].home_offset[1];

                // 设临时 homing_shift (method 35 锚定会自动覆盖)
                int32_t shift_m = p_center - logical_pulse - ho_m;
                int32_t shift_s = p_center - logical_pulse - ho_s;
                g_axis[axis_idx].homing_shift[0] = shift_m;
                g_axis[axis_idx].homing_shift[1] = shift_s;
                __sync_synchronize();

                printf("[Homing] %s pre-align: p_m=%d p_s=%d p_center=%d "
                       "logical=%d ho_m=%d ho_s=%d shift_m=%d shift_s=%d\n",
                       g_axis[axis_idx].axis_name,
                       p_m, p_s, p_center, logical_pulse, ho_m, ho_s,
                       shift_m, shift_s);

                // 轮询等 RT 收敛 (与现有 homing bit12 轮询同模式)
                int align_timeout = cfg->gantry_align_timeout_ms / 100;
                int aligned = 0;
                while (align_timeout-- > 0) {
                    osal_usleep(100000);  // 100ms
                    // sim 模式: homing RUNNING 期间 RT 冻结该轴 PDO 写, 实际电机位置
                    // 不更新, 真实收敛轮询读不到. 这里手动按一阶模型把实际位置推向
                    // p_center, 模拟实机伺服在 homing 期间跟随命令的收敛 (固定健康速率
                    // 0.1/100ms, 与 ConfigSimDynamics 的 gap 衰减解耦). 这样 sim 下
                    // pre-align 成功路径可收敛到中点 (T3/T5), 而收敛慢于 timeout 时
                    // 仍走超时 FAULT 路径 (T4).
                    if (g_sim_mode) {
                        sim_drive_step_toward(axis_idx, 0, p_center, 0.1);
                        sim_drive_step_toward(axis_idx, 1, p_center, 0.1);
                    }
                    int32_t p_m_new = axis_pdo_read_pos(sid_m);
                    int32_t p_s_new = axis_pdo_read_pos(sid_s);
                    int32_t delta_new = p_m_new - p_s_new;
                    int32_t abs_delta_new = (delta_new >= 0) ? delta_new : -delta_new;
                    if (abs_delta_new <= cfg->gantry_align_tol_pulse) {
                        aligned = 1;
                        break;
                    }
                    // cancel 检测 (复用现有 homing_cancel_req)
                    if (atomic_load_explicit(&g_interpolator.homing_cancel_req,
                                              memory_order_acquire) != 0) {
                        printf("[Homing] %s pre-align 用户取消\n",
                               g_axis[axis_idx].axis_name);
                        g_axis[axis_idx].homing_shift[0] = 0;  // 回滚临时补偿
                        g_axis[axis_idx].homing_shift[1] = 0;
                        g_interpolator.homing_state = 4;
                        EventLogger_Push(SEVERITY_ALARM, source, 0x0008, axis_idx,
                                         "homing cancelled during pre-align");
                        return;
                    }
                }
                if (!aligned) {
                    printf("[Homing] %s pre-align 超时 (%d ms)\n",
                           g_axis[axis_idx].axis_name, cfg->gantry_align_timeout_ms);
                    EventLogger_Push(SEVERITY_ALARM, source, 0x000D, axis_idx,
                                     "gantry pre-align timeout");
                    // 与同函数其他 FAULT 路径 (用户取消 line1497 / 非sim fault line1604)
                    // 保持一致: FAULT(state=4) 必发 0x0008 homing FAULT.
                    EventLogger_Push(SEVERITY_ALARM, source, 0x0008, axis_idx,
                                     "homing fault (pre-align timeout)");
                    g_axis[axis_idx].homing_shift[0] = 0;  // 回滚临时补偿
                    g_axis[axis_idx].homing_shift[1] = 0;
                    g_interpolator.homing_state = 4;
                    atomic_store_explicit(&g_sys_alarm_state, 1, memory_order_release);
                    return;
                }
                printf("[Homing] %s pre-align 完成, 继续回零\n",
                       g_axis[axis_idx].axis_name);
            }
        }
    }

    // ② sim_mode: 跳过 ⑤⑥⑧ 的 SDO/CiA402/bit12 硬件段, 但保留 ⑨⑩⑪ 软件锚定。
    //    (2026-08-26 前此处直接 return → sim 回零"直接 DONE"但 homing_shift 不重锚、
    //    current_pos/plan_cursor 不清零, movecontrol 坐标不更新; method 35 锚定是
    //    纯数学 — 读反馈脉冲→设 shift→清零, 无硬件依赖, sim 下必须执行)
    const int hw_homing = !g_sim_mode;

    // ③ 单轴快照 (FAULT 时回滚). v2 (2026-07-20): home_offset 常量化后, 只需 snapshot
    //   homing_shift (home_offset 是安装时常量, 不会变).
    int32_t ho_snap[MAX_SLAVES_PER_AXIS];
    int slave_count = g_axis[axis_idx].slave_count;
    for (int s = 0; s < slave_count; s++) {
        ho_snap[s] = g_axis[axis_idx].homing_shift[s];
    }
    double ccp_snap = g_axis[axis_idx].current_cmd_pos;

    // ④ 设 state=RUNNING (RT 协同门已开, RT 跳过该轴 CSP PDO 写)
    //    FAULT(4) 不覆写: 防止任何调用路径在握手失败宣判 FAULT 后经本入口
    //    静默自愈 (kickoff timeout "报警但机床正常"矛盾的根治点;
    //    正常路径 state∈{0,1,2,3} 不受影响)
    if (g_interpolator.homing_state != 4) {
        g_interpolator.homing_state = 2;
    }
    __sync_synchronize();

    // ⑤⑥ v1.5: m35 = RT 运动块回零 (无 SDO);
    //         其余 (1-19 真开关回零, 预留) = 原实机 HM/SDO + bit12 轮询路径
    int fault = 0;

    if (method == 35) {
        /* m35 回零: RT 运动块推进 current_cmd_pos 朝机械零点 (ecat_core v1.5 块),
         * worker 只轮询收尾 — DONE(RT 置 3) / FAULT(4) / 取消 / 他轴报警 / 超时。
         * 不重锚 homing_shift (⑨ 跳过): 零点恒为上电锚定点, 回零不再"漂移"。 */
        EventLogger_Push(SEVERITY_INFO, source, 0x0006, 2,
                         "homing running (m35, RT motion to machine zero)");
        int t = timeout_ms / 100;
        while (t-- > 0) {
            osal_usleep(100000);
            if (atomic_load_explicit(&g_interpolator.homing_cancel_req,
                                     memory_order_acquire) != 0) {
                printf("[Homing] %s 用户取消\n", g_axis[axis_idx].axis_name);
                fault = 1;
                break;
            }
            if (g_interpolator.homing_state == 3) break;   /* RT DONE */
            if (g_interpolator.homing_state == 4) { fault = 1; break; }
            if (atomic_load_explicit(&g_sys_alarm_state,
                                     memory_order_acquire) != 0) {
                printf("[Homing] %s 系统报警中止\n", g_axis[axis_idx].axis_name);
                EventLogger_Push(SEVERITY_ALARM, source, 0x0008, axis_idx,
                                 "homing aborted by system alarm");
                fault = 1;
                break;
            }
        }
        if (t <= 0 && !fault && g_interpolator.homing_state != 3) {
            printf("[Homing] %s 超时 (%d ms)\n", g_axis[axis_idx].axis_name, timeout_ms);
            EventLogger_Push(SEVERITY_ALARM, source, 0x0007, axis_idx,
                             "homing timeout");
            fault = 1;
        }
    } else if (hw_homing) {
        // ⑤ 双驱循环触发 homing (CiA402 mode 6 + method + CW trigger)
        uint8_t homing_mode = 6;
        int8_t  homing_method = (int8_t)method;

        for (int s = 0; s < slave_count; s++) {
            int slave_id = g_axis[axis_idx].slave_ids[s];
            ecx_SDOwrite(&ctx, slave_id, 0x6060, 0x00, FALSE, 1, &homing_mode, EC_TIMEOUTRXM);
            osal_usleep(100000);  // 100ms
            ecx_SDOwrite(&ctx, slave_id, 0x6098, 0x00, FALSE, 1, &homing_method, EC_TIMEOUTRXM);
            osal_usleep(50000);   // 50ms
        }
        // 触发 homing (双驱同周期发 CW)
        axis_pdo_write_cw_only(axis_idx, 0x001F);  // bit4=START_HOME + 使能位
        ecx_send_processdata(&ctx);

        EventLogger_Push(SEVERITY_INFO, source, 0x0006, 2,
                         "homing running (SDO done, polling bit12)");
    } else {
        EventLogger_Push(SEVERITY_INFO, source, 0x0006, 2,
                         "homing running (sim, software anchor only)");
    }

    // ⑥ 轮询双驱 bit12 同步 + cancel 检测 + SW_ERROR (仅实机真开关回零 method 1-19)。
    //    排除 m35: CSP 模式下 bit12(homing attained) 无定义 — 依赖驱动器恰好回 1
    //    才不卡超时 (若回 0 会把 m35 的成功 DONE 翻成超时 FAULT + 回滚);
    //    m35 的完成/故障判定已由其轮询环 (state 3/4 + sys alarm) 全覆盖。
    //    sim 无 bit12, 轮询只会白等 timeout 后误判 FAULT, 同样排除。
    if (hw_homing && method != 35) {
        int timeout = timeout_ms / 100;
        while (timeout-- > 0) {
            osal_usleep(100000);
            // cancel 检测 (PENDING/DONE cancel 不进这里, 但 v1 简化也允许 RUNNING cancel)
            if (atomic_load_explicit(&g_interpolator.homing_cancel_req,
                                      memory_order_acquire) != 0) {
                printf("[Homing] %s 用户取消\n", g_axis[axis_idx].axis_name);
                fault = 1;
                break;
            }
            int all_done = 1;
            for (int s = 0; s < slave_count; s++) {
                int sid = g_axis[axis_idx].slave_ids[s];
                uint16_t sw = axis_pdo_read_sw(sid);
                if (!(sw & 0x1000)) {
                    all_done = 0;  // bit12 = homing attained
                }
                if (sw & 0x0008) {  // bit3 = SW_ERROR (CiA402 fault)
                    printf("[Homing] %s slave[%d] SW_ERROR (sw=0x%04X)\n",
                           g_axis[axis_idx].axis_name, s, sw);
                    fault = 1;
                    break;
                }
            }
            if (fault) break;
            if (all_done) break;
        }
        if (timeout <= 0 && !fault) {
            printf("[Homing] %s 超时 (%d ms)\n", g_axis[axis_idx].axis_name, timeout_ms);
            EventLogger_Push(SEVERITY_ALARM, source, 0x0007, axis_idx,
                             "homing timeout");
            fault = 1;
        }
    }

    // ⑦ FAULT 路径: 单轴回滚 + state=4. v2: 回滚 homing_shift (home_offset 不变).
    if (fault) {
        if (overtravel_enabled()) {
            /* Armed sessions support method 35 only. RT owns the mechanical
             * coordinates; a stale pre-home snapshot must never reach CSP. */
            g_interpolator.homing_state = 4;
            atomic_store(&g_sys_alarm_state, 1);
            EventLogger_Push(SEVERITY_ALARM, source, 0x0008, axis_idx, "homing aborted at current position");
            return;
        }
        for (int s = 0; s < slave_count; s++) {
            g_axis[axis_idx].homing_shift[s] = ho_snap[s];
        }
        g_axis[axis_idx].current_cmd_pos = ccp_snap;
        g_interpolator.current_pos[axis_idx] = ccp_snap;
        g_interpolator.homing_state = 4;
        EventLogger_Push(SEVERITY_ALARM, source, 0x0008, axis_idx,
                         "homing fault, single-axis rollback");
        atomic_store_explicit(&g_sys_alarm_state, 1, memory_order_release);
        printf("[Homing] %s FAULT, 已回滚单轴\n", g_axis[axis_idx].axis_name);
        return;
        // 注: HomeAll 模式下 axis_homing_multi 检测 state==4 后回滚前序已成功轴
    }

    // ⑧ 切回 CSP (双驱, 仅实机 HM 路径 — sim 与 m35 从未离开 CSP)
    if (hw_homing && method != 35) {
        uint8_t csp_mode = 8;
        for (int s = 0; s < slave_count; s++) {
            int slave_id = g_axis[axis_idx].slave_ids[s];
            ecx_SDOwrite(&ctx, slave_id, 0x6060, 0x00, FALSE, 1, &csp_mode, EC_TIMEOUTRXM);
            osal_usleep(100000);
        }
    }

    // ⑨ homing_shift 重新锚定 (v2, 2026-07-20): home_offset 严格常量化后,
    //   Non-RT 改 homing_shift (而非 home_offset). 数学等价:
    //     v1 PDO 输出 = 0 + home_offset(新值=cur_pulse) = cur_pulse
    //     v2 PDO 输出 = 0 + home_offset(不变) + (cur_pulse - home_offset) = cur_pulse
    //   v2 优势: home_offset 严格只读, RT/Non-RT race 消除 (CLAUDE.md 红线合规).
    //   与 ecat_core.c:317 首周期锚定不同 — 首周期是 home_offset 一次性写入 (常量定值),
    //   此处是 homing_shift 每次回零重写 (运行时变量).
    // v1.5 (2026-08-28): 仅未来真回零 method (1-19, HM 后) 重锚;
    //   m35 不重锚 — 原点由 WCS 定义 (默认上电位点), 回零是"回到原点"而非
    //   "重定义原点"。原"当前位置标为零"语义已移至 SMC_SetOriginHere (WCS 写入)。
    if (method != 35) {
        for (int s = 0; s < slave_count; s++) {
            int slave_id = g_axis[axis_idx].slave_ids[s];
            int32_t cur_pulse = axis_pdo_read_pos(slave_id);
            g_axis[axis_idx].homing_shift[s] = cur_pulse - g_axis[axis_idx].home_offset[s];
        }
    }

    // ⑩ 归位到回零目标 (m35: RT 运动块到达时已锁定 target, 此处幂等;
    //     G54 偏置 0 时 target=0 与旧行为一致)。current/plan_cursor/段簿记
    //     全部以机械空间 target 对齐 — 后续 MoveRelative/RemainingDistance 基准。
    //     (plan_cursor 残留旧值 = 2026-07-20 hotfix; target/start 残差 =
    //     2026-08-27 fix, 均并入此处)
    double home_target = g_interpolator.homing_target_pos;
    if (overtravel_locked()) return;
    if (!overtravel_enabled()) {
        g_axis[axis_idx].current_cmd_pos = home_target;
        g_interpolator.current_pos[axis_idx] = home_target;
    }
    __sync_synchronize();
    plan_cursor[axis_idx] = home_target;
    g_interpolator.target_pos[axis_idx] = home_target;
    g_interpolator.start_pos[axis_idx]  = home_target;

    // ⑪ state=DONE (m35: RT 运动块到达时已置 3 + done 事件, 不重复推)
    if (method != 35) {
        g_interpolator.homing_state = 3;
        EventLogger_Push(SEVERITY_INFO, source, 0x0006, 3, "homing done");
    }
    printf("[Homing] %s DONE (method=%d, pos reset to 0)\n",
           g_axis[axis_idx].axis_name, method);
}

// P0-1: 多轴串行回零 + all-or-nothing 回滚 (补强点 #2)
// @Context: Non-RealTime (parser_thread 或 SMC_HomeAll 触发路径)
// 调用方: G28 parser (SOURCE_PARSER), SMC_HomeAll/HomeOrder worker (SOURCE_MANUAL)
//
// v1.5 (2026-08-28): m35 目标 = 当前激活 WCS 逻辑零点 (G54 偏置默认 0 时
//   = 上电锚定机械零点)。逐轴刷新 method/target (axis_homing 以此为准)。
// 任一轴 FAULT → 回滚所有已成功轴 (homing_shift + current_cmd_pos) 到快照值 (v2: home_offset 常量不动)
// 返回: 0=全部成功, -1=有轴 FAULT (已回滚)
int axis_homing_multi(const int *axis_indices, int count, int source)
{
    if (overtravel_locked()) return -1;
    if (overtravel_enabled() && axis_indices) {
        for (int i = 0; i < count && i < AXIS_NUM; ++i)
            if (axis_indices[i] < 0 || axis_indices[i] >= AXIS_NUM || g_homing_cfg.axis[axis_indices[i]].method != 35) return -1;
    }
    if (axis_indices == NULL || count <= 0) return -1;

    // ① 快照所有目标轴 (rollback 用). v2: snapshot homing_shift (home_offset 是常量, 无需 snapshot).
    HomingRollbackEntry_t snaps[AXIS_NUM];
    for (int i = 0; i < count && i < AXIS_NUM; i++) {
        int idx = axis_indices[i];
        snaps[i].axis_idx = idx;
        snaps[i].slave_count_snapshot = g_axis[idx].slave_count;
        for (int s = 0; s < g_axis[idx].slave_count && s < MAX_SLAVES_PER_AXIS; s++) {
            snaps[i].homing_shift_snapshot[s] = g_axis[idx].homing_shift[s];
        }
        snaps[i].current_cmd_pos_snapshot = g_axis[idx].current_cmd_pos;
    }

    g_interpolator.homing_source = source;

    // ② 顺序回零 (Z → X → Y → B → C)
    for (int i = 0; i < count; i++) {
        int idx = axis_indices[i];
        if (overtravel_locked()) return -1;
        g_interpolator.homing_axis_idx = idx;
        /* v1.5: 逐轴刷新运行 method (axis_homing 以 homing_method_in_use 为准)
         * + 回零目标 = 当前激活 WCS 逻辑零点的 G53 投影 (G53: 0; G54..: work offset;
         * 偏置默认 0 → 与机械零点重合, 即上电锚定点)。homing 期间 parser 已停,
         * work_offsets 表稳定, Non-RT 读安全。 */
        g_interpolator.homing_method_in_use = g_homing_cfg.axis[idx].method;
        g_interpolator.homing_target_pos = 0.0;
        if (g_coord_mgr.current_coord != COORD_G53) {
            g_interpolator.homing_target_pos =
                g_coord_mgr.work_offsets[g_coord_mgr.current_coord - 1][idx];
        }

        // P0-1 fix: 每轴开始前把 state 重置回 IDLE, 让 RT 重新走 pending_req 消费 +
        //   PENDING(1)->RUNNING(2) 提升 (含 fresh 延迟一周期). 否则上一轴结束时
        //   state=DONE(3), RT cycle 头 "if homing_state==0" 不成立 -> pending_req
        //   被清但 state 不进 PENDING -> 下面 wait 超时 -> 每个后续轴 false FAULT
        //   (现象: g28 只真回首轴, 其余 state 卡 3 + axis_idx 乱跳).
        g_interpolator.homing_state = 0;
        __sync_synchronize();

        // 设 PENDING 让 RT 协同 (RT 检测后冻结 queue)
        atomic_store_explicit(&g_interpolator.homing_pending_req, 1,
                              memory_order_release);

        // 等 RT 把 state 推到 RUNNING(2) 或 DONE(3)。DONE 也是成功:
        // 零偏移回零 (轴已在原点, 如重复回零) 时 m35 运动块在 promote 后
        // 1 周期内 2→3, state==2 只存在约 1ms, 1ms 采样会漏采 → 假超时
        // (kickoff timeout 报警但机床"正常"的主触发器)。
        // RT 侧 mutex 拒绝 (JOG/SafeLift/报警复位悬挂) 时保留 pending_req
        // 逐周期重试, 2s 内互斥源消失即自然收敛; 仍超时 = 互斥源持续在位
        // 或 RT 异常。
        int kickoff_fault = 0;
        int wait_t = 2000;  // 2s 超时
        while (g_interpolator.homing_state != 2
               && g_interpolator.homing_state != 3
               && wait_t-- > 0) {
            osal_usleep(1000);
        }
        if (g_interpolator.homing_state != 2
            && g_interpolator.homing_state != 3) {
            /* 撤回握手 — 防止放弃后 RT 迟到消费 pending_req 造成无主
             * RUNNING (无人轮询收尾的运动块):
             * ① 静默期: 作废请求 + 等 ≥2 个 RT 周期, 在途消费落定
             * ② 按 state 分类: 2/3=迟到成功走正常路径; 1=卡 PENDING 用
             *    cancel 拉回 IDLE (RT 同周期序 cancel 先于 1→2 提升,
             *    fresh 机制保证提升前 PENDING 至少可见一周期, cancel 必赢);
             *    0=请求从未被消费, 干净放弃
             * ③ cancel 与提升的残余竞争若产生 2/3 → 仍按迟到成功处理
             *    (axis_homing 恢复监督), 不丢运动。 */
            atomic_store_explicit(&g_interpolator.homing_pending_req, 0,
                                  memory_order_release);
            osal_usleep(2000);  // 静默期: 2 RT cycles
            if (g_interpolator.homing_state == 1) {
                atomic_store_explicit(&g_interpolator.homing_cancel_req, 1,
                                      memory_order_release);
                int cw = 50;  // 50ms cancel 确认窗
                while (cw-- > 0
                       && atomic_load_explicit(&g_interpolator.homing_cancel_req,
                                               memory_order_acquire) != 0
                       && g_interpolator.homing_state == 1) {
                    osal_usleep(1000);
                }
                // 兜底自清: RT 异常未消费时不悬挂 (下次握手不被旧 cancel 吞)
                atomic_store_explicit(&g_interpolator.homing_cancel_req, 0,
                                      memory_order_release);
            }
            if (g_interpolator.homing_state != 2
                && g_interpolator.homing_state != 3) {
                /* 真故障: FAULT + 系统报警, 不再调 axis_homing。
                 * 原实现此处宣判 FAULT(4) 后仍无条件调 axis_homing, 其
                 * 入口 ④ 覆写 state=2 把 FAULT 静默抹掉 — 报警孤儿事件 +
                 * 机床"表现正常"的自愈矛盾根源。回滚由下方检测统一处理。 */
                g_interpolator.homing_state = 4;
                EventLogger_Push(SEVERITY_ALARM, source, 0x0008, idx,
                                 "homing RT kickoff timeout");
                atomic_store_explicit(&g_sys_alarm_state, 1,
                                      memory_order_release);
                printf("[Homing] %s RT kickoff 握手超时 (2s), FAULT\n",
                       g_axis[idx].axis_name);
                kickoff_fault = 1;
            }
        }

        // 握手已开 (或零偏移迟到完成) 才执行回零; kickoff FAULT 跳过
        if (g_interpolator.homing_state == 2
            || g_interpolator.homing_state == 3) {
            axis_homing(idx);
        }

        // ③ 任一轴 FAULT → 回滚所有已成功轴
        //    kickoff_fault 本地标志优先: FAULT 置 4 后到本检测之间的 EventLogger/
        //    printf 让出点理论上可被 RT alarm_reset 路径清回 0, 局部变量免竞争
        if (overtravel_locked()) return -1;
        if (kickoff_fault || g_interpolator.homing_state == 4) {
            if (overtravel_enabled()) return -1;
            printf("[Homing] HomeAll 第 %d 轴 (%s) FAULT, 触发全量回滚\n",
                   i, g_axis[idx].axis_name);
            for (int j = 0; j <= i && j < AXIS_NUM; j++) {
                int rb_idx = snaps[j].axis_idx;
                for (int s = 0; s < snaps[j].slave_count_snapshot; s++) {
                    // v2: 回滚 homing_shift (home_offset 是常量, 不需要回滚)
                    g_axis[rb_idx].homing_shift[s] = snaps[j].homing_shift_snapshot[s];
                }
                g_axis[rb_idx].current_cmd_pos = snaps[j].current_cmd_pos_snapshot;
                g_interpolator.current_pos[rb_idx] = snaps[j].current_cmd_pos_snapshot;
            }
            EventLogger_Push(SEVERITY_ALARM, source, 0x0008, idx,
                             "homing fault, rolled back all axes");
            atomic_store_explicit(&g_sys_alarm_state, 1, memory_order_release);
            // 把 homing_state 重置为 FAULT (axis_homing 内部已设)
            // 注: time_scale 由 alarm_reset (报警清除) 路径恢复, 此处 alarm 已置位.
            return -1;
        }

        // 该轴成功, 推进下一轴. 下一轮循环头会重置 state=0 让 RT 重新驱动.
    }

    // 全部成功: state 保持 DONE(3) 供 UI/RPC 查询; 但 RUNNING 期间 RT 已把
    //   time_scale 冻结为 0, 手动 HomeAll (无报警伴随) 不会经过 alarm_reset 恢复,
    //   若不在此恢复则机床后续 motion 永久冻结 (time_scale=0). 故显式恢复.
    //   (G28 parser 路径同理受益: 回零后续段能正常插补.)
    g_interpolator.time_scale = 1.0;
    // 2026-09-09: 回零直写 current_cmd_pos/homing_shift 后重同步 plan_cursor
    // (与 JogStop hotfix #2 同类 — 此前 Homing DONE 后增量指令用旧基准)。
    api_sync_planner_cursor();
    return 0;
}
