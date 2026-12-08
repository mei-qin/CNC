/* =====================================================================
 *  param_store.c —— 机床参数档案持久化 (P1+P2, 2026-08-28)
 *
 *  设计要点:
 *    1. 编译期默认档案 ps_default_profile() = 原 rpc_server.c g_hw_* 表
 *       的等价物 (前期实机开发测试值), 保证无文件时行为与改造前完全一致
 *       (零回归风险)。修复轮 P1-2 (2026-11-24) 起: 文件显式损坏/不可读
 *       不再回退默认继续运行, load 返回 -1 由调用方拒绝启动; 实机缺文件
 *       由 kernel_init_hw 拒绝启动, 默认档案只供 sim / 诊断工具自举。
 *    2. INI 解析为"默认值 + 文件覆盖"合并语义: 缺 key 保默认, 文件里
 *       显式 PS_TODO_* 哨兵维持 IBN 填空分级 (A 拒启动 / B 跳过警告)。数值 key 一律
 *       整串严格解析 (2026-12-07): 残缺 / 带尾巴 / 溢出 / nan / inf 按行号致命。
 *    3. notify 钩子按"影子旧值 vs 新值"判变化 — 相等则完全 no-op,
 *       boot 应用期 (file→SMC_Config*) 天然静默, 无需 in_boot 标志。
 *    4. 写入即存: 有变化的 notify → 审计 0x0003 + 原子落盘 (非 sim)。
 *
 *  @Context: 全部 Non-RealTime (boot / RPC handler / OPC UA server 线程)
 *  @Thread-Safety: g_ps_mutex 串行化影子读写与落盘。
 * ===================================================================== */

#include "param_store.h"
#include "event_logger.h"
#include "global_def.h"      /* g_sim_mode */
#include "limit_map.h"       /* Phase 1: LMIN_* 纯类型枚举 (无 SMC_ 调用, 无环形 include) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <errno.h>
#include <pthread.h>
#include <fcntl.h>
#include <unistd.h>
#include <stddef.h>         /* offsetof */

#define PS_LINE_BUF   256
#define PS_PATH_BUF   512

/* ---- 注释保留 (2026-12-07) ----
 * 档案是"写入即存 + 整份重写", 人工写的语义说明 (哪些值是开发测试值、哪些必须实测)
 * 一旦被覆盖就永久丢失。重写时把旧文件里"紧邻各 section 头之前的注释块"原样搬回,
 * 文件头注释同样保留。规则:
 *   · 第一个 section 之前的【第一块】注释 = 文件头 (替换自动生成的 3 行头)
 *   · 紧邻某个 section 头的那一块注释 = 该 section 的说明 (同名 section 复用)
 *   · section 之间的孤立注释块 (后面跟着空行又跟另一块) 只保留紧邻 header 的那块
 *   · key=value 之后的行内注释与文件末尾的注释不保留 (解析层无法可靠归位) */
static char *ps_trim(char *s);   /* 定义在下方, ps_cmt_load 需要 */

#define PS_CMT_SEC_MAX    20     /* 1 general + AXIS_NUM(8) + 11 全局节 */
#define PS_CMT_LINE_MAX   24     /* 每个 section 最多保留的注释行数 */
#define PS_CMT_TEXT_MAX   160    /* 单行最大长度 */
#define PS_CMT_NAME_MAX   32

typedef struct {
    char name[PS_CMT_NAME_MAX];
    int  n;
    char line[PS_CMT_LINE_MAX][PS_CMT_TEXT_MAX];
} PsCmtBlock;

typedef struct {
    PsCmtBlock header;                  /* 第一个 section 之前的首块注释 */
    PsCmtBlock sec[PS_CMT_SEC_MAX];     /* 各 section 的说明块 */
    int        n;
} PsComments;

static void ps_cmt_push(PsCmtBlock *b, const char *s)
{
    if (b->n >= PS_CMT_LINE_MAX) return;
    snprintf(b->line[b->n++], PS_CMT_TEXT_MAX, "%.*s", PS_CMT_TEXT_MAX - 1, s);
}

static void ps_cmt_load(PsComments *c, const char *path)
{
    memset(c, 0, sizeof(*c));
    FILE *fp = fopen(path, "r");
    if (!fp) return;
    char line[PS_LINE_BUF];
    char cur[PS_CMT_LINE_MAX][PS_CMT_TEXT_MAX];
    int  cur_n = 0, header_done = 0, seen_section = 0;
    while (fgets(line, sizeof(line), fp)) {
        char *s = ps_trim(line);
        if (*s == ';' || *s == '#') {
            if (cur_n < PS_CMT_LINE_MAX)
                snprintf(cur[cur_n++], PS_CMT_TEXT_MAX, "%.*s", PS_CMT_TEXT_MAX - 1, s);
            continue;
        }
        if (*s == '\0') {   /* 空行: 收束当前块 */
            if (cur_n && !seen_section && !header_done) {
                for (int i = 0; i < cur_n; ++i) ps_cmt_push(&c->header, cur[i]);
                header_done = 1;
            }
            cur_n = 0;      /* section 之间的孤立块丢弃, 只留紧邻 header 的那块 */
            continue;
        }
        if (*s == '[') {
            char *close = strchr(s, ']');
            if (!close) { cur_n = 0; continue; }
            *close = '\0';
            const char *name = ps_trim(s + 1);
            if (!seen_section && !header_done && cur_n) {   /* 无空行分隔的头注释 */
                for (int i = 0; i < cur_n; ++i) ps_cmt_push(&c->header, cur[i]);
                header_done = 1;
                cur_n = 0;
            }
            if (c->n < PS_CMT_SEC_MAX) {
                PsCmtBlock *b = &c->sec[c->n++];
                snprintf(b->name, sizeof(b->name), "%s", name);
                for (int i = 0; i < cur_n; ++i) ps_cmt_push(b, cur[i]);
            }
            seen_section = 1;
            cur_n = 0;
            continue;
        }
        cur_n = 0;          /* key=value: 其后的注释属于行内注释, 不保留 */
    }
    fclose(fp);
}

static void ps_cmt_emit(FILE *fp, const PsComments *c, const char *name)
{
    for (int i = 0; i < c->n; ++i) {
        if (strcmp(c->sec[i].name, name) != 0) continue;
        for (int k = 0; k < c->sec[i].n; ++k) fprintf(fp, "%s\n", c->sec[i].line[k]);
        return;
    }
}

/* ---- 全局状态 ---- */
static MachineProfile_t g_profile;          /* 影子档案 (mutex 保护) */
static pthread_mutex_t  g_ps_mutex = PTHREAD_MUTEX_INITIALIZER;
static int              g_ps_saved_sim_warn = 0;  /* sim 拒写只告警一次 */
static int              g_ps_io_failed = 0;       /* 最近一次落盘 I/O 失败 (mutex 保护) */

/* =====================================================================
 *  编译期默认档案 (原 rpc_server.c g_hw_* 表原值, 单一维护点)
 * ===================================================================== */
static void ps_default_profile(MachineProfile_t *p)
{
    memset(p, 0, sizeof(*p));

    p->axis_count = 5;
    strcpy(p->axis_order[0], "X");
    strcpy(p->axis_order[1], "Y");
    strcpy(p->axis_order[2], "Z");
    strcpy(p->axis_order[3], "C");
    strcpy(p->axis_order[4], "B");

    /* 房间号顺序 X,Y,Z,C,B — 与 kernel_init_hw 原始 apply 序列一致 */
    /* X: 单驱 slave 5 */
    p->ax[0].is_dual = 0;  p->ax[0].master_id = 5;  p->ax[0].slave_id = -1;
    p->ax[0].ppu = 10000.0;
    p->ax[0].dyn_type = 0; p->ax[0].max_speed = 50.0;
    p->ax[0].max_acc = 200.0; p->ax[0].max_dec = 200.0; p->ax[0].eq_radius = 0.0;
    p->ax[0].sl_enable = 0; p->ax[0].sl_neg = 0.0; p->ax[0].sl_pos = 0.0;
    p->ax[0].gs_tol_pulse = 0; p->ax[0].gs_max_err_pulse = 0; p->ax[0].gs_err_time_ms = 0;
    p->ax[0].hm_enable = 1; p->ax[0].hm_method = 35;
    p->ax[0].hm_direction = 1; p->ax[0].hm_timeout_ms = 10000; p->ax[0].hm_speed = 10.0;

    /* Y: 双驱龙门 slave 3+4 */
    p->ax[1].is_dual = 1;  p->ax[1].master_id = 3;  p->ax[1].slave_id = 4;
    p->ax[1].ppu = 10000.0;
    p->ax[1].dyn_type = 0; p->ax[1].max_speed = 50.0;
    p->ax[1].max_acc = 200.0; p->ax[1].max_dec = 200.0; p->ax[1].eq_radius = 0.0;
    p->ax[1].sl_enable = 0; p->ax[1].sl_neg = 0.0; p->ax[1].sl_pos = 0.0;
    p->ax[1].gs_tol_pulse = 1000; p->ax[1].gs_max_err_pulse = 8000;
    p->ax[1].gs_err_time_ms = 100;
    p->ax[1].hm_enable = 1; p->ax[1].hm_method = 35;
    p->ax[1].hm_direction = 1; p->ax[1].hm_timeout_ms = 10000; p->ax[1].hm_speed = 10.0;

    /* Z: 单驱 slave 6, 软限位 (-500,+200) */
    p->ax[2].is_dual = 0;  p->ax[2].master_id = 6;  p->ax[2].slave_id = -1;
    p->ax[2].ppu = 1000.0;
    p->ax[2].dyn_type = 0; p->ax[2].max_speed = 30.0;
    p->ax[2].max_acc = 100.0; p->ax[2].max_dec = 100.0; p->ax[2].eq_radius = 0.0;
    p->ax[2].sl_enable = 1; p->ax[2].sl_neg = -500.0; p->ax[2].sl_pos = 200.0;
    p->ax[2].gs_tol_pulse = 0; p->ax[2].gs_max_err_pulse = 0; p->ax[2].gs_err_time_ms = 0;
    p->ax[2].hm_enable = 1; p->ax[2].hm_method = 35;
    p->ax[2].hm_direction = 1; p->ax[2].hm_timeout_ms = 10000; p->ax[2].hm_speed = 10.0;

    /* C: 旋转, 等效半径 50mm */
    p->ax[3].is_dual = 0;  p->ax[3].master_id = 1;  p->ax[3].slave_id = -1;
    p->ax[3].ppu = 2777.7778;
    p->ax[3].dyn_type = 1; p->ax[3].max_speed = 18.0;
    p->ax[3].max_acc = 72.0; p->ax[3].max_dec = 72.0; p->ax[3].eq_radius = 50.0;
    p->ax[3].sl_enable = 1; p->ax[3].sl_neg = -730.0; p->ax[3].sl_pos = 730.0;
    p->ax[3].rot_wrap_enable = 1;
    p->ax[3].gs_tol_pulse = 0; p->ax[3].gs_max_err_pulse = 0; p->ax[3].gs_err_time_ms = 0;
    p->ax[3].hm_enable = 1; p->ax[3].hm_method = 35;
    p->ax[3].hm_direction = 1; p->ax[3].hm_timeout_ms = 10000; p->ax[3].hm_speed = 10.0;

    /* B: 旋转, 等效半径 80mm */
    p->ax[4].is_dual = 0;  p->ax[4].master_id = 2;  p->ax[4].slave_id = -1;
    p->ax[4].ppu = 2777.7778;
    p->ax[4].dyn_type = 1; p->ax[4].max_speed = 18.0;
    p->ax[4].max_acc = 72.0; p->ax[4].max_dec = 72.0; p->ax[4].eq_radius = 80.0;
    p->ax[4].sl_enable = 1; p->ax[4].sl_neg = -110.0; p->ax[4].sl_pos = 110.0;
    p->ax[4].rot_wrap_enable = 1;
    p->ax[4].gs_tol_pulse = 0; p->ax[4].gs_max_err_pulse = 0; p->ax[4].gs_err_time_ms = 0;
    p->ax[4].hm_enable = 1; p->ax[4].hm_method = 35;
    p->ax[4].hm_direction = 1; p->ax[4].hm_timeout_ms = 10000; p->ax[4].hm_speed = 10.0;

    /* 五轴运动学 (Head-Head 原值) */
    p->tool_len = 150.0;
    p->pivot_x = 0.0; p->pivot_y = 0.0; p->pivot_z = 200.0;
    p->singularity_rmax = 30.0;
    p->chain_order = 0;

    /* P0 安全默认 (2026-09-02): 旋转轴软限位 C±730°/B±110° + wrap 默认开。
     * 注意: cnc_test sim 与 rpc_server sim 默认初始化不走本档案, 两处硬编码
     * (main.c / rpc_server.c kernel_init) 需同步修改, 值以本表为单一权威。 */

    /* 规划器 (保守默认) */
    p->corner_tolerance = 0.05;
    p->max_centripetal_acc = 500.0;

    /* Z 安全抬升 */
    p->safe_z_mm = 50.0;
    p->lift_speed_mm_s = 20.0;
    /* auto_on_alarm 默认 0 (2026-08-28 实机禁用): 报警自动抬 Z 在寸动调机期
     * 反复误触发 (任一轴跟随误差即抬 Z, 且 DONE 态锁死全轴寸动)。
     * 机制保留: 档案改 1 重新启用; 手动抬升 (RPC 0x0057 / SMC_SafeLiftZ) 不受影响 */
    p->auto_on_alarm = 0;

    /* 回零全局 */
    strcpy(p->homing_order, "ZXYBC");
    p->auto_on_init = 0;

    /* 激光互锁规则表: 默认空 = 内核默认 6 路链 (laser_ctrl.c bit_di_* 固定映射) */
    p->laser_il_count = 0;

    /* 激光 I/O 端子 PDO 布局: 默认 EL 级 16-bit (EL1809/EL2809/EL4132 类) */
    p->laser_io_di_off = 0;  p->laser_io_di_bytes = 2;
    p->laser_io_do_off = 0;  p->laser_io_do_bytes = 2;
    p->laser_io_ao_off = 0;  p->laser_io_ao_stride = 2;

    /* 外围 AI: 默认未配置 (等端子; sim 下用 RPC 0x007D 注入验证链路) */
    p->periph_ai_slave = -1;
    p->periph_ai_off = 0;
    p->periph_ai_stride = 2;
    p->periph_ai_count = 0;
    for (int i = 0; i < PS_PERIPH_AI_MAX; i++) p->periph_ai_fs[i] = 0.0;

    /* EtherCAT 期望拓扑: 默认空表 = 不校验 (兼容现状, 实机配端子后填) */
    p->ecat_topo_count = 0;

    /* MPG 手轮 (2026-12-02): 虚拟注入默认使能, USB 驱动默认关 (M2 到货再开) */
    p->mpg_enable = 1;
    p->mpg_vel_mode = 0;
    p->mpg_accel_fraction = 0.5;
    p->mpg_scale_default_mm = 0.01;
    p->mpg_usb_enable = 0;

    /* 参考点 (2026-12-03): 默认上电锚定 + 未标定。必须显式写 — memset 的 0 会被
     * 当成"绝对式已标定且零位为 0"。 */
    for (int i = 0; i < AXIS_NUM; i++) {
        p->ax[i].ref_type = 0;
        p->ax[i].gs_enable_tol = -1;
        p->ax[i].ref_offset[0] = PS_TODO_I;
        p->ax[i].ref_offset[1] = PS_TODO_I;
    }
}

/* =====================================================================
 *  轴字段表 — INI 解析 / 档案写出 / 轴查找 共用的单一映射
 * ===================================================================== */
typedef struct {
    const char *key;
    size_t      offset;      /* offsetof(ProfileAxis_t, ...) */
    int         is_double;
} PsAxisField_t;

static const PsAxisField_t g_axis_fields[] = {
    {"is_dual",              offsetof(ProfileAxis_t, is_dual),         0},
    {"master_id",            offsetof(ProfileAxis_t, master_id),       0},
    {"slave_id",             offsetof(ProfileAxis_t, slave_id),        0},
    {"pulse_per_unit",       offsetof(ProfileAxis_t, ppu),             1},
    {"axis_type",            offsetof(ProfileAxis_t, dyn_type),        0},
    {"max_speed",            offsetof(ProfileAxis_t, max_speed),       1},
    {"max_acc",              offsetof(ProfileAxis_t, max_acc),         1},
    {"max_dec",              offsetof(ProfileAxis_t, max_dec),         1},
    {"eq_radius",            offsetof(ProfileAxis_t, eq_radius),       1},
    {"soft_limit_enable",    offsetof(ProfileAxis_t, sl_enable),       0},
    {"soft_limit_neg",       offsetof(ProfileAxis_t, sl_neg),          1},
    {"soft_limit_pos",       offsetof(ProfileAxis_t, sl_pos),          1},
    {"rot_wrap_enable",      offsetof(ProfileAxis_t, rot_wrap_enable), 0},
    {"gantry_tol_pulse",     offsetof(ProfileAxis_t, gs_tol_pulse),    0},
    {"gantry_enable_tol_pulse", offsetof(ProfileAxis_t, gs_enable_tol), 0},
    {"gantry_max_err_pulse", offsetof(ProfileAxis_t, gs_max_err_pulse),0},
    {"gantry_err_time_ms",   offsetof(ProfileAxis_t, gs_err_time_ms),  0},
    {"homing_enable",        offsetof(ProfileAxis_t, hm_enable),       0},
    {"homing_method",        offsetof(ProfileAxis_t, hm_method),       0},
    {"homing_direction",     offsetof(ProfileAxis_t, hm_direction),    0},
    {"homing_timeout_ms",    offsetof(ProfileAxis_t, hm_timeout_ms),   0},
    {"homing_speed",         offsetof(ProfileAxis_t, hm_speed),        1},
    {"ref_type",             offsetof(ProfileAxis_t, ref_type),        0},
    {"ref_offset_0",         offsetof(ProfileAxis_t, ref_offset[0]),   0},
    {"ref_offset_1",         offsetof(ProfileAxis_t, ref_offset[1]),   0},
};

/* 轴字母 → 档案下标 (axis_order 顺序); 找不到返回 -1 */
static int ps_find_axis(const MachineProfile_t *p, char letter)
{
    char c = (char)toupper((unsigned char)letter);
    for (int i = 0; i < p->axis_count && i < AXIS_NUM; i++) {
        if (toupper((unsigned char)p->axis_order[i][0]) == c) return i;
    }
    return -1;
}

/* 整串严格十进制整数解析 (修复轮 P2, 2026-11-24): strtol 带 errno + endptr
 * 全消费, 拒绝 "5abc"/"2.5"/空串/溢出。val 已过 ps_trim, 不容忍残余字符。
 * @return 0=成功写 *out; -1=非法 */
static int ps_parse_int_strict(const char *val, long *out)
{
    char *end = NULL;
    errno = 0;
    long v = strtol(val, &end, 10);
    if (end == val || errno == ERANGE || *end != '\0') return -1;
    *out = v;
    return 0;
}

/* 整串严格 int32: ps_parse_int_strict 基础上钳到 int32 范围。base 10 用于普通整数,
 * base 0 用于带 0x 前缀的位掩码。
 * @return 0=成功写 *out; -1=非法 */
static int ps_parse_i32_strict(const char *val, int base, int *out)
{
    char *end = NULL;
    errno = 0;
    long v = strtol(val, &end, base);
    if (end == val || errno == ERANGE || *end != '\0'
        || v < INT32_MIN || v > INT32_MAX) return -1;
    *out = (int)v;
    return 0;
}

/* 整串严格 double: 残缺 ("abc")、带尾巴 ("5abc")、溢出、nan、inf 一律拒绝。
 * 宽松 strtod 会把它们静默变成 0 或被截断的数, 再被当成真实限值使用。
 * @return 0=成功写 *out; -1=非法 */
static int ps_parse_double_strict(const char *val, double *out)
{
    char *end = NULL;
    errno = 0;
    double v = strtod(val, &end);
    if (end == val || errno == ERANGE || *end != '\0' || !isfinite(v)) return -1;
    *out = v;
    return 0;
}

/* 整串严格 uint32 (base 0, 支持 0x 前缀; 拒绝负号与溢出)。
 * @return 0=成功写 *out; -1=非法 */
static int ps_parse_u32_strict(const char *val, uint32_t *out)
{
    char *end = NULL;
    errno = 0;
    if (*val == '-') return -1;
    unsigned long v = strtoul(val, &end, 0);
    if (end == val || errno == ERANGE || *end != '\0' || v > UINT32_MAX) return -1;
    *out = (uint32_t)v;
    return 0;
}

/* 数值解析失败的统一提示 (行号 + 节/轴 + key + 原值) */
static int ps_bad_value(int lineno, const char *section, const char *key, const char *val)
{
    fprintf(stderr, "[param_store] line %d: invalid [%s] %s='%s'\n",
            lineno, section, key, val);
    return -1;
}

/* Phase 1 (2026-11-23): [limit_src] input 字段解析 (大小写不敏感)。
 * @return 0=成功写 *out (LimitInput_t 值); -1=非法 */
static int ps_limit_input_parse(const char *val, int *out)
{
    char buf[16];
    size_t n = strlen(val);
    if (n == 0 || n >= sizeof(buf)) return -1;
    for (size_t i = 0; i < n; i++) buf[i] = (char)tolower((unsigned char)val[i]);
    buf[n] = '\0';
    if      (strcmp(buf, "di1") == 0) *out = LMIN_DI1;
    else if (strcmp(buf, "di2") == 0) *out = LMIN_DI2;
    else if (strcmp(buf, "di3") == 0) *out = LMIN_DI3;
    else if (strcmp(buf, "di4") == 0) *out = LMIN_DI4;
    else if (strcmp(buf, "nl")  == 0) *out = LMIN_NL;
    else if (strcmp(buf, "pl")  == 0) *out = LMIN_PL;
    else if (strncmp(buf, "gl10_ch", 7) == 0) {
        const char *ch = buf + 7;
        if (!isdigit((unsigned char)ch[0]) || ch[0] == '0' ||
            (ch[1] && (!isdigit((unsigned char)ch[1]) || ch[2]))) return -1;
        int number = atoi(ch);
        if (number < 1 || number > 16) return -1;
        *out = LMIN_GL10_CH1 + number - 1;
    }
    else return -1;
    return 0;
}

/* 单行工具: 去首尾空白; 返回修剪后指针 */
static char *ps_trim(char *s)
{
    while (isspace((unsigned char)*s)) s++;
    char *end = s + strlen(s);
    while (end > s && isspace((unsigned char)end[-1])) *--end = '\0';
    return s;
}

/* =====================================================================
 *  INI 解析 (默认值 + 文件覆盖)
 * ===================================================================== */
static int ps_parse_axis_line(MachineProfile_t *p, char axis_letter,
                              const char *key, const char *val, int lineno)
{
    int ai = ps_find_axis(p, axis_letter);
    if (ai < 0) {
        printf("[param_store] 行 %d: 轴 '%c' 不在 axis_order 中, 拒绝\n",
               lineno, axis_letter);
        return -1;
    }
    for (size_t f = 0; f < sizeof(g_axis_fields) / sizeof(g_axis_fields[0]); f++) {
        if (strcmp(key, g_axis_fields[f].key) != 0) continue;
        void *field = (char *)&p->ax[ai] + g_axis_fields[f].offset;
        /* 轴参数一律整串严格解析。此前只有 ref_* / gantry_enable_tol_pulse 严格, 其余走
         * strtod/strtol 不查尾巴: "abc" 静默变 0 (soft_limit_neg=abc → 0.0 被接受),
         * "-5OO" 被截成 -5, "nan" 成为 NaN 并越过 "<= 0" 类校验。参考点数据尤其不能
         * 变成悬空轴或零偏置。 */
        if (g_axis_fields[f].is_double) {
            double d;
            if (ps_parse_double_strict(val, &d) != 0)
                return ps_bad_value(lineno, p->axis_order[ai], key, val);
            *(double *)field = d;
            return 0;
        }
        int v;
        if (ps_parse_i32_strict(val, 10, &v) != 0
            || (!strcmp(key, "gantry_enable_tol_pulse") && v < 0)
            || (!strcmp(key, "ref_type") && v != 0 && v != 1))
            return ps_bad_value(lineno, p->axis_order[ai], key, val);
        *(int *)field = v;
        return 0;
    }
    printf("[param_store] 行 %d: 未知轴参数 '%s.%s' (忽略)\n",
           lineno, p->axis_order[ai], key);
    return 0;   /* 未知轴 key 容忍 (前向兼容) */
}

/* 数值 key 的严格取值 (仅 ps_parse_global_line 使用): 解析失败 → 带行号致命; 成功 → 赋值 */
#define PS_GET_D(dst) do { if (!d_ok) return ps_bad_value(lineno, section, key, val); \
                            (dst) = dv; } while (0)
#define PS_GET_I(dst) do { if (!i_ok) return ps_bad_value(lineno, section, key, val); \
                            (dst) = iv; } while (0)

static int ps_parse_global_line(MachineProfile_t *p, const char *section,
                                const char *key, const char *val, int lineno)
{
    /* 各节数值 key 一律严格解析 (整串消费 / 无溢出 / double 须有限), 按 key 取对应类型;
     * 字符串值 ([homing] order) 与未知 key 不受影响。此前宽解析下 "abc" 静默变 0、
     * "50 ; note" 被截成 50、"nan" 成为 NaN。 */
    double dv = 0.0;
    int iv = 0;
    const int d_ok = (ps_parse_double_strict(val, &dv) == 0);
    const int i_ok = (ps_parse_i32_strict(val, 10, &iv) == 0);

    if (strcmp(section, "general") == 0) {
        /* version/axis_order 在 ps_parse_file 专门处理, 此处兜底忽略 */
        (void)key; (void)val;
        return 0;
    }
    if (strcmp(section, "kinematics") == 0) {
        if      (strcmp(key, "tool_len") == 0) PS_GET_D(p->tool_len);
        else if (strcmp(key, "pivot_x") == 0)  PS_GET_D(p->pivot_x);
        else if (strcmp(key, "pivot_y") == 0)  PS_GET_D(p->pivot_y);
        else if (strcmp(key, "pivot_z") == 0)  PS_GET_D(p->pivot_z);
        else if (strcmp(key, "singularity_rmax") == 0) PS_GET_D(p->singularity_rmax);
        else if (strcmp(key, "chain_order") == 0) PS_GET_I(p->chain_order);
        else { printf("[param_store] 行 %d: 未知 [kinematics] key '%s' (忽略)\n", lineno, key); }
        return 0;
    }
    if (strcmp(section, "planner") == 0) {
        if      (strcmp(key, "corner_tolerance") == 0)   PS_GET_D(p->corner_tolerance);
        else if (strcmp(key, "max_centripetal_acc") == 0) PS_GET_D(p->max_centripetal_acc);
        else { printf("[param_store] 行 %d: 未知 [planner] key '%s' (忽略)\n", lineno, key); }
        return 0;
    }
    if (strcmp(section, "safelift") == 0) {
        if      (strcmp(key, "safe_z_mm") == 0)        PS_GET_D(p->safe_z_mm);
        else if (strcmp(key, "lift_speed_mm_s") == 0)  PS_GET_D(p->lift_speed_mm_s);
        else if (strcmp(key, "auto_on_alarm") == 0)    PS_GET_I(p->auto_on_alarm);
        else { printf("[param_store] 行 %d: 未知 [safelift] key '%s' (忽略)\n", lineno, key); }
        return 0;
    }
    if (strcmp(section, "homing") == 0) {
        if      (strcmp(key, "order") == 0)        strncpy(p->homing_order, val, sizeof(p->homing_order) - 1);
        else if (strcmp(key, "auto_on_init") == 0) PS_GET_I(p->auto_on_init);
        else { printf("[param_store] 行 %d: 未知 [homing] key '%s' (忽略)\n", lineno, key); }
        return 0;
    }
    if (strcmp(section, "mpg") == 0) {
        /* MPG 手轮 (2026-12-02): 参数越界按安全方向钳制 (运动参数, 非安全链) */
        if      (strcmp(key, "enable") == 0)          PS_GET_I(p->mpg_enable);
        else if (strcmp(key, "vel_mode") == 0)        PS_GET_I(p->mpg_vel_mode);
        else if (strcmp(key, "accel_fraction") == 0)  PS_GET_D(p->mpg_accel_fraction);
        else if (strcmp(key, "scale_default_mm") == 0) PS_GET_D(p->mpg_scale_default_mm);
        else if (strcmp(key, "usb_enable") == 0)      PS_GET_I(p->mpg_usb_enable);
        else { printf("[param_store] 行 %d: 未知 [mpg] key '%s' (忽略)\n", lineno, key); }
        if (p->mpg_accel_fraction < 0.05) p->mpg_accel_fraction = 0.05;
        else if (p->mpg_accel_fraction > 1.0) p->mpg_accel_fraction = 1.0;
        if (!(p->mpg_scale_default_mm > 0.0)) p->mpg_scale_default_mm = 0.01;
        if (p->mpg_vel_mode != 0) p->mpg_vel_mode = 1;
        return 0;
    }
    if (strcmp(section, "laser_interlock") == 0) {
        /* P0-2 (2026-09-09): count=N + bit_i/mask_i 对 (i: 0..N-1)。
         * 安全参数越界不做静默降级: 返回 -1 → ps_parse_file 判致命 →
         * 整档案拒绝加载回退编译期默认 (默认 6 路链, 安全方向) */
        if (strcmp(key, "count") == 0) {
            if (!i_ok) return ps_bad_value(lineno, section, key, val);
            if (iv < 0 || iv > PS_LASER_IL_MAX) {
                printf("[param_store] 行 %d: laser_interlock count=%d 越界 (0..%d)\n",
                       lineno, iv, PS_LASER_IL_MAX);
                return -1;
            }
            p->laser_il_count = iv;
            return 0;
        }
        int idx = -1;
        if (strncmp(key, "bit_", 4) == 0) {
            if (sscanf(key + 4, "%d", &idx) != 1 || idx < 0 || idx >= PS_LASER_IL_MAX) {
                printf("[param_store] 行 %d: 非法 key '%s'\n", lineno, key);
                return -1;
            }
            if (!i_ok) return ps_bad_value(lineno, section, key, val);
            if (iv < 0 || iv > 15) {
                printf("[param_store] 行 %d: bit_%d=%d 越界 (0-15)\n", lineno, idx, iv);
                return -1;
            }
            p->laser_il_bit[idx] = iv;
            return 0;
        }
        if (strncmp(key, "mask_", 5) == 0) {
            if (sscanf(key + 5, "%d", &idx) != 1 || idx < 0 || idx >= PS_LASER_IL_MAX) {
                printf("[param_store] 行 %d: 非法 key '%s'\n", lineno, key);
                return -1;
            }
            int m;
            if (ps_parse_i32_strict(val, 0, &m) != 0)   /* 支持 0x 前缀 */
                return ps_bad_value(lineno, section, key, val);
            /* 应用侧按 uint16 截断后使用, 高于 bit15 的位必须在此拒绝 */
            if (m <= 0 || m > 0x7FFF) {
                printf("[param_store] 行 %d: mask_%d=0x%X 非法 (须 1..0x7FFF)\n",
                       lineno, idx, m);
                return -1;
            }
            p->laser_il_mask[idx] = m;
            return 0;
        }
        printf("[param_store] 行 %d: 未知 [laser_interlock] key '%s' (忽略)\n",
               lineno, key);
        return 0;
    }
    if (strcmp(section, "laser_io") == 0) {
        /* P0-4a (2026-09-10): PDO 布局 6 参数。安全方向同 laser_interlock:
         * 越界整档案拒绝 (防 8 点端子误配 2 字节 → IOmap 越界读邻站) */
        int v = i_ok ? iv : -1;   /* 非法值在下方越界判定前先按解析失败报出 */
        if      (strcmp(key, "di_byte_off") == 0) p->laser_io_di_off = v;
        else if (strcmp(key, "di_bytes") == 0)    p->laser_io_di_bytes = v;
        else if (strcmp(key, "do_byte_off") == 0) p->laser_io_do_off = v;
        else if (strcmp(key, "do_bytes") == 0)    p->laser_io_do_bytes = v;
        else if (strcmp(key, "ao_byte_off") == 0) p->laser_io_ao_off = v;
        else if (strcmp(key, "ao_stride") == 0)   p->laser_io_ao_stride = v;
        else {
            printf("[param_store] 行 %d: 未知 [laser_io] key '%s' (忽略)\n", lineno, key);
            return 0;
        }
        if (!i_ok) return ps_bad_value(lineno, section, key, val);
        if ((p->laser_io_di_off < 0 || p->laser_io_di_off > 63)
            || (p->laser_io_do_off < 0 || p->laser_io_do_off > 63)
            || (p->laser_io_ao_off < 0 || p->laser_io_ao_off > 63)
            || (p->laser_io_di_bytes != 1 && p->laser_io_di_bytes != 2)
            || (p->laser_io_do_bytes != 1 && p->laser_io_do_bytes != 2)
            || (p->laser_io_ao_stride != 2 && p->laser_io_ao_stride != 4)) {
            printf("[param_store] 行 %d: [laser_io] %s=%d 越界 (off 0-63, "
                   "bytes 1/2, stride 2/4)\n", lineno, key, v);
            return -1;
        }
        return 0;
    }
    if (strcmp(section, "periph_ai") == 0) {
        /* P1.5-1 (2026-09-14): AI 通道 4 参数 + 每通道满量程。
         * 越界整档案拒绝 (同 laser_io 语义)。 */
        int v = i_ok ? iv : -1;   /* 非法值在下方越界判定前先按解析失败报出 */
        if (strcmp(key, "slave") == 0)      p->periph_ai_slave = v;
        else if (strcmp(key, "byte_off") == 0) p->periph_ai_off = v;
        else if (strcmp(key, "stride") == 0)   p->periph_ai_stride = v;
        else if (strcmp(key, "count") == 0)    p->periph_ai_count = v;
        else if (strncmp(key, "fs_", 3) == 0) {
            int idx = -1;
            if (sscanf(key + 3, "%d", &idx) != 1
                || idx < 0 || idx >= PS_PERIPH_AI_MAX) {
                printf("[param_store] 行 %d: 非法 key '%s'\n", lineno, key);
                return -1;
            }
            if (!d_ok) return ps_bad_value(lineno, section, key, val);
            p->periph_ai_fs[idx] = dv;
            return 0;
        }
        else {
            printf("[param_store] 行 %d: 未知 [periph_ai] key '%s' (忽略)\n", lineno, key);
            return 0;
        }
        if (!i_ok) return ps_bad_value(lineno, section, key, val);
        if (p->periph_ai_slave < -1 || p->periph_ai_off < 0 || p->periph_ai_off > 63
            || (p->periph_ai_stride != 2 && p->periph_ai_stride != 4)
            || p->periph_ai_count < 0 || p->periph_ai_count > PS_PERIPH_AI_MAX) {
            printf("[param_store] 行 %d: [periph_ai] %s 越界 "
                   "(slave>=-1, off 0-63, stride 2/4, count 0-4)\n", lineno, key);
            return -1;
        }
        return 0;
    }
    if (strcmp(section, "ecat_topo") == 0) {
        /* P0-4a: 期望拓扑表 — count=N + vendor_i/product_i 对 (0x 前缀, 0=通配) */
        if (strcmp(key, "count") == 0) {
            if (!i_ok) return ps_bad_value(lineno, section, key, val);
            if (iv < 0 || iv > PS_ECAT_TOPO_MAX) {
                printf("[param_store] 行 %d: ecat_topo count=%d 越界 (0..%d)\n",
                       lineno, iv, PS_ECAT_TOPO_MAX);
                return -1;
            }
            p->ecat_topo_count = iv;
            return 0;
        }
        int idx = -1;
        if (strncmp(key, "vendor_", 7) == 0) {
            if (sscanf(key + 7, "%d", &idx) != 1 || idx < 0 || idx >= PS_ECAT_TOPO_MAX) {
                printf("[param_store] 行 %d: 非法 key '%s'\n", lineno, key);
                return -1;
            }
            uint32_t u;
            if (ps_parse_u32_strict(val, &u) != 0)
                return ps_bad_value(lineno, section, key, val);
            p->ecat_topo_vendor[idx] = u;
            return 0;
        }
        if (strncmp(key, "product_", 8) == 0) {
            if (sscanf(key + 8, "%d", &idx) != 1 || idx < 0 || idx >= PS_ECAT_TOPO_MAX) {
                printf("[param_store] 行 %d: 非法 key '%s'\n", lineno, key);
                return -1;
            }
            uint32_t u;
            if (ps_parse_u32_strict(val, &u) != 0)
                return ps_bad_value(lineno, section, key, val);
            p->ecat_topo_product[idx] = u;
            return 0;
        }
        printf("[param_store] 行 %d: 未知 [ecat_topo] key '%s' (忽略)\n",
               lineno, key);
        return 0;
    }
    if (strcmp(section, "limit_src") == 0) {
        /* Phase 1 (2026-11-23): 机械轴限位输入来源, 跨从站配置。
         * 键 = <轴字母>_<pos|neg>_<slave|input|level>, 如 y_pos_slave=5。
         * 轴字母内联 ps_find_axis 按当前 axis_order 绑下标 — 本节必须出现在
         * [general] axis_order 之后, 由 ps_parse_file 顺序守卫强制拒绝乱序
         * (修复轮 P1-1: 否则后到重排会让已写配置挂错轴)。
         * 显式不合法的站号/通道/极性 → 行号致命 (站号整串严格解析, 拒绝
         * "5abc"/"2.5"); 三元组缺项由 ps_parse_file 收尾检查兜底。
         * 站号解析期只验 1..PS_ECAT_TOPO_MAX — 运行期站不在拓扑 → 诊断
         * UNKNOWN (T12 口径: 有效配置+来源缺失 = 未知, 非配置错误)。 */
        if (strlen(key) < 7 || key[1] != '_') {
            printf("[param_store] 行 %d: 非法 [limit_src] key '%s' "
                   "(须 <轴>_<pos|neg>_<slave|input|level>)\n", lineno, key);
            return -1;
        }
        int axis = ps_find_axis(p, key[0]);
        if (axis < 0) {
            printf("[param_store] 行 %d: 轴 '%c' 不在 axis_order 中\n",
                   lineno, key[0]);
            return -1;
        }
        const char *rest = key + 2;
        int dir;
        if      (strncmp(rest, "pos_", 4) == 0) { dir = 0; rest += 4; }
        else if (strncmp(rest, "neg_", 4) == 0) { dir = 1; rest += 4; }
        else {
            printf("[param_store] 行 %d: 非法 [limit_src] key '%s' (方向须 pos/neg)\n",
                   lineno, key);
            return -1;
        }
        if (strcmp(rest, "stop_distance") == 0) {
            char *end;
            errno = 0;
            double budget = strtod(val, &end);
            if (errno || end == val || *end || !isfinite(budget) || budget <= 0) {
                printf("[param_store] line %d: invalid %s='%s'\n", lineno, key, val);
                return -1;
            }
            p->limit_stop_distance[axis][dir] = budget;
            return 0;
        }
        if (strcmp(rest, "slave") == 0) {
            long v;
            if (ps_parse_int_strict(val, &v) != 0 || v < 1 || v > PS_ECAT_TOPO_MAX) {
                printf("[param_store] 行 %d: %s='%s' 非法或越界 (须 1..%d 整数)\n",
                       lineno, key, val, PS_ECAT_TOPO_MAX);
                return -1;
            }
            p->limit_src_slave[axis][dir] = (int)v;
            p->limit_src_cfg[axis][dir] |= 0x1;   /* bit0: slave 已见 */
            return 0;
        }
        if (strcmp(rest, "input") == 0) {
            int v;
            if (ps_limit_input_parse(val, &v) != 0) {
                printf("[param_store] 行 %d: %s='%s' 非法 (di1..di4/nl/pl/gl10_ch1..gl10_ch16)\n",
                       lineno, key, val);
                return -1;
            }
            p->limit_src_input[axis][dir] = v;
            p->limit_src_cfg[axis][dir] |= 0x2;   /* bit1: input 已见 */
            return 0;
        }
        if (strcmp(rest, "level") == 0) {
            char buf[8];
            size_t n = strlen(val);
            if (n == 0 || n >= sizeof(buf)) {
                printf("[param_store] 行 %d: %s='%s' 非法 (high/low)\n", lineno, key, val);
                return -1;
            }
            for (size_t i = 0; i < n; i++) buf[i] = (char)tolower((unsigned char)val[i]);
            buf[n] = '\0';
            if      (strcmp(buf, "high") == 0) p->limit_src_level[axis][dir] = 1;
            else if (strcmp(buf, "low")  == 0) p->limit_src_level[axis][dir] = 0;
            else {
                printf("[param_store] 行 %d: %s='%s' 非法 (high/low)\n", lineno, key, val);
                return -1;
            }
            p->limit_src_cfg[axis][dir] |= 0x4;   /* bit2: level 已见 */
            return 0;
        }
        printf("[param_store] 行 %d: 未知 [limit_src] key '%s' (忽略)\n",
               lineno, key);
        return 0;
    }
    return -1;   /* 未知 section — 由调用方决定是否致命 */
}
#undef PS_GET_D
#undef PS_GET_I

/* @return 0=解析成功; -1=致命 (版本不符/未知轴/坏 axis_order) */
static int ps_parse_file(MachineProfile_t *p, FILE *fp)
{
    char line[PS_LINE_BUF];
    char section[32] = "";
    char cur_axis = '\0';
    int  lineno = 0;
    int  version_ok = 0;
    int  order_ok = 0;
    int  axis_dep_seen = 0;   /* 修复轮 P1-1: 已见 [axis.*]/[limit_src] (按下标写入) */
    int  homing_order_seen = 0;   /* [homing] order 是否已显式出现 */

    while (fgets(line, sizeof(line), fp)) {
        lineno++;
        char *s = ps_trim(line);
        if (*s == '\0' || *s == ';' || *s == '#') continue;

        if (*s == '[') {
            char *close = strchr(s, ']');
            if (!close) { printf("[param_store] 行 %d: 坏 section 头\n", lineno); return -1; }
            *close = '\0';
            strncpy(section, ps_trim(s + 1), sizeof(section) - 1);
            section[sizeof(section) - 1] = '\0';

            cur_axis = '\0';
            if (strncmp(section, "axis.", 5) == 0 && section[5] != '\0') {
                cur_axis = section[5];
                if (strlen(section) != 6) {   /* 仅接受单字母 [axis.X] */
                    printf("[param_store] 行 %d: 轴 section 必须单字母 '%s'\n", lineno, section);
                    return -1;
                }
                if (!order_ok) {   /* P1-1: 乱序 → 按默认序绑下标, 后到重排挂错轴 */
                    printf("[param_store] 行 %d: [axis.%c] 须在 [general] axis_order 之后 "
                           "(节顺序有歧义, 拒绝加载)\n", lineno, cur_axis);
                    return -1;
                }
                axis_dep_seen = 1;
                if (ps_find_axis(p, cur_axis) < 0) {
                    printf("[param_store] 行 %d: 轴 '%c' 不在 axis_order 中\n", lineno, cur_axis);
                    return -1;
                }
            }
            continue;
        }

        char *eq = strchr(s, '=');
        if (!eq) { printf("[param_store] 行 %d: 非 key=value 行\n", lineno); return -1; }
        *eq = '\0';
        char *key = ps_trim(s);
        char *val = ps_trim(eq + 1);
        if (*key == '\0') { printf("[param_store] 行 %d: 空 key\n", lineno); return -1; }

        if (strcmp(section, "general") == 0) {
            if (strcmp(key, "version") == 0) {
                version_ok = ((int)strtol(val, NULL, 10) == PS_PROFILE_VERSION);
            } else if (strcmp(key, "axis_order") == 0) {
                /* P1-1: 轴相关节已按下标写入后重排 → 已写配置挂错轴, 拒绝 */
                if (axis_dep_seen) {
                    printf("[param_store] 行 %d: axis_order 重排出现在 [axis.*]/[limit_src] 之后, "
                           "已写入配置将挂错轴, 拒绝加载\n", lineno);
                    return -1;
                }
                /* 解析逗号分隔轴序; 要求 1..AXIS_NUM 个不重复单字母 */
                int n = 0, dup = 0;
                char buf[64];
                strncpy(buf, val, sizeof(buf) - 1);
                buf[sizeof(buf) - 1] = '\0';
                for (char *tok = strtok(buf, ","); tok; tok = strtok(NULL, ",")) {
                    char *t = ps_trim(tok);
                    if (*t == '\0' || strlen(t) != 1 || n >= AXIS_NUM) { dup = 1; break; }
                    /* 二审 P2: 先归一化大写, 再判重+存储 — 否则 "X,x" 判重时
                     * 'x' 对不上已存的 'X', 双双入库成重复轴名 */
                    char c = (char)toupper((unsigned char)*t);
                    for (int i = 0; i < n; i++)
                        if (p->axis_order[i][0] == c) { dup = 1; break; }
                    if (dup) break;
                    p->axis_order[n][0] = c;
                    p->axis_order[n][1] = '\0';
                    n++;
                }
                if (dup || n < 1) {
                    printf("[param_store] 行 %d: 非法 axis_order '%s'\n", lineno, val);
                    return -1;
                }
                p->axis_count = n;
                order_ok = 1;
                /* 编译期默认回零顺序 "ZXYBC" 假定五轴。减轴档案若没有显式写 [homing] order,
                 * 默认顺序按已配置轴过滤 (3 轴 → "ZXY"), 否则顺序里的 B/C 不存在:
                 * 要么回零整组静默失效 (旧行为), 要么被一致性校验拒启。 */
                if (!homing_order_seen) {
                    char ho[sizeof(p->homing_order)];
                    int m = 0;
                    for (const char *k = "ZXYBC"; *k; k++)
                        for (int j = 0; j < n; j++)
                            if (p->axis_order[j][0] == *k && m < (int)sizeof(ho) - 1)
                                ho[m++] = *k;
                    memset(p->homing_order, 0, sizeof(p->homing_order));
                    memcpy(p->homing_order, ho, (size_t)m);
                }
            }
            continue;
        }

        if (strcmp(section, "homing") == 0 && strcmp(key, "order") == 0)
            homing_order_seen = 1;   /* 显式给出的回零顺序不随 axis_order 改写 */

        if (cur_axis != '\0') {
            if (ps_parse_axis_line(p, cur_axis, key, val, lineno) != 0) return -1;
        } else {
            if (strcmp(section, "limit_src") == 0) {   /* P1-1: 同 [axis.*] 顺序守卫 */
                if (!order_ok) {
                    printf("[param_store] 行 %d: [limit_src] 须在 [general] axis_order 之后 "
                           "(节顺序有歧义, 拒绝加载)\n", lineno);
                    return -1;
                }
                axis_dep_seen = 1;
            }
            if (ps_parse_global_line(p, section, key, val, lineno) != 0) {
                printf("[param_store] 行 %d: 未知 section '%s'\n", lineno, section);
                return -1;
            }
        }
    }

    /* 二审 P1 (2026-11-24): fgets 返回 NULL 除 EOF 外还有读错误 (ferror) —
     * 残缺前缀不得当完整档案接受, 读错误沿致命路径拒绝加载。 */
    if (ferror(fp)) {
        printf("[param_store] 行 %d 后读取失败 (%s), 拒绝加载\n",
               lineno, strerror(errno));
        return -1;
    }

    if (!version_ok) {
        printf("[param_store] 缺 version=%d 头或版本不符, 拒绝加载\n", PS_PROFILE_VERSION);
        return -1;
    }
    if (!order_ok) {
        printf("[param_store] 缺 axis_order, 拒绝加载\n");
        return -1;
    }
    /* Phase 1: [limit_src] 三元组完整性 — cfg 是字段掩码 (bit0 slave/bit1 input/
     * bit2 level), 非 0x7 = 配了但不齐。半配置静默接受会把"低有效+缺 level"
     * 误读成高有效, 必须致命并指明 轴×方向。 */
    for (int i = 0; i < p->axis_count && i < AXIS_NUM; i++) {
        for (int d = 0; d < 2; d++) {
            int m = p->limit_src_cfg[i][d];
            /* stop_distance 武装越程保护, 来源可以是 GL10 耦合器或伺服 0x60FD (di/nl/pl),
             * 但三元组必须完整; 来源站类型的校验在 overtravel_init (按轴拓扑)。 */
            if (p->limit_stop_distance[i][d] && m != 7) {
                printf("[param_store] stop_distance requires a complete limit source for %s %s\n",
                       p->axis_order[i], d ? "negative" : "positive");
                return -1;
            }
            if (m != 0 && m != 0x7) {
                printf("[param_store] [limit_src] %s_%s 配置不完整 (缺 %s%s%s), 拒绝加载\n",
                       p->axis_order[i], d == 0 ? "pos" : "neg",
                       (m & 0x1) ? "" : "slave ",
                       (m & 0x2) ? "" : "input ",
                       (m & 0x4) ? "" : "level");
                return -1;
            }
        }
    }
    return 0;
}

/* =====================================================================
 *  档案写出 (tmp + rename + fsync 原子)
 * ===================================================================== */
static void ps_write_axis_block(FILE *fp, const MachineProfile_t *p, int i)
{
    const ProfileAxis_t *a = &p->ax[i];
    fprintf(fp, "[axis.%s]\n", p->axis_order[i]);
    fprintf(fp, "is_dual=%d\n",              a->is_dual);
    fprintf(fp, "master_id=%d\n",            a->master_id);
    fprintf(fp, "slave_id=%d\n",             a->slave_id);
    fprintf(fp, "pulse_per_unit=%.6f\n",     a->ppu);
    fprintf(fp, "axis_type=%d\n",            a->dyn_type);
    fprintf(fp, "max_speed=%.6f\n",          a->max_speed);
    fprintf(fp, "max_acc=%.6f\n",            a->max_acc);
    fprintf(fp, "max_dec=%.6f\n",            a->max_dec);
    fprintf(fp, "eq_radius=%.6f\n",          a->eq_radius);
    fprintf(fp, "soft_limit_enable=%d\n",    a->sl_enable);
    fprintf(fp, "soft_limit_neg=%.6f\n",     a->sl_neg);
    fprintf(fp, "soft_limit_pos=%.6f\n",     a->sl_pos);
    fprintf(fp, "rot_wrap_enable=%d\n",      a->rot_wrap_enable);
    fprintf(fp, "gantry_tol_pulse=%d\n",     a->gs_tol_pulse);
    if(a->gs_enable_tol>=0)
        fprintf(fp,"gantry_enable_tol_pulse=%d\n",a->gs_enable_tol);
    fprintf(fp, "gantry_max_err_pulse=%d\n", a->gs_max_err_pulse);
    fprintf(fp, "gantry_err_time_ms=%d\n",   a->gs_err_time_ms);
    fprintf(fp, "homing_enable=%d\n",        a->hm_enable);
    fprintf(fp, "homing_method=%d\n",        a->hm_method);
    fprintf(fp, "homing_direction=%d\n",     a->hm_direction);
    fprintf(fp, "homing_timeout_ms=%d\n",    a->hm_timeout_ms);
    fprintf(fp, "homing_speed=%.6f\n",       a->hm_speed);
    fprintf(fp, "ref_type=%d\n",             a->ref_type);
    if (a->ref_offset[0] != PS_TODO_I)
        fprintf(fp, "ref_offset_0=%d\n",     a->ref_offset[0]);
    if (a->ref_offset[1] != PS_TODO_I)
        fprintf(fp, "ref_offset_1=%d\n",     a->ref_offset[1]);
    fprintf(fp, "\n");
}

/* @return 0=成功; -1=sim 拒绝; -2=I/O 失败 */
static int ps_write_file(const MachineProfile_t *p)
{
    if (g_sim_mode) {
        /* 防污染语义: sim 会话写【默认路径】会覆盖实机同目录档案 → 拒绝。
         * 显式 SMC_MACHINE_PROFILE 指向的档案 (测试/联调专用路径, 如 /tmp/xx)
         * 允许落盘 — 否则 sim 下保存链路 (写入即存/SaveProfile) 无法测试。 */
        const char *env = getenv("SMC_MACHINE_PROFILE");
        if (!env || env[0] == '\0') {
            if (!g_ps_saved_sim_warn) {
                printf("[param_store] sim 模式: 默认路径档案不落盘 "
                       "(防污染实机参数; 测试请设 SMC_MACHINE_PROFILE)\n");
                g_ps_saved_sim_warn = 1;
            }
            return -1;
        }
    }

    const char *path = param_store_path();
    char tmp[PS_PATH_BUF + 8];
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);

    /* 注释保留 (2026-12-07): 先把旧档案的注释块读进来, 写时原样搬回。
     * 调用方持 g_ps_mutex (ps_save_locked 是唯一出口), 故静态缓冲安全。 */
    static PsComments cmt;
    ps_cmt_load(&cmt, path);

    FILE *fp = fopen(tmp, "w");
    if (!fp) {
        printf("[param_store] 打开 %s 失败: %s\n", tmp, strerror(errno));
        return -2;
    }

    if (cmt.header.n > 0) {
        for (int i = 0; i < cmt.header.n; ++i) fprintf(fp, "%s\n", cmt.header.line[i]);
        fprintf(fp, "\n");
    } else {
        fprintf(fp, "; SMC machine profile v%d — 机床参数档案 (IBN)\n", PS_PROFILE_VERSION);
        fprintf(fp, "; rpc_server 自动生成/更新; 手工修改后重启进程生效\n");
        fprintf(fp, "; 备份/恢复 = 复制本文件\n\n");
    }

    ps_cmt_emit(fp, &cmt, "general");
    fprintf(fp, "[general]\n");
    fprintf(fp, "version=%d\n", PS_PROFILE_VERSION);
    fprintf(fp, "axis_order=");
    for (int i = 0; i < p->axis_count; i++)
        fprintf(fp, "%s%s", (i ? "," : ""), p->axis_order[i]);
    fprintf(fp, "\n\n");

    for (int i = 0; i < p->axis_count && i < AXIS_NUM; i++) {
        char sec[PS_CMT_NAME_MAX];
        snprintf(sec, sizeof(sec), "axis.%s", p->axis_order[i]);
        ps_cmt_emit(fp, &cmt, sec);
        ps_write_axis_block(fp, p, i);
    }

    ps_cmt_emit(fp, &cmt, "kinematics");
    fprintf(fp, "[kinematics]\n");
    fprintf(fp, "tool_len=%.6f\n", p->tool_len);
    fprintf(fp, "pivot_x=%.6f\n",  p->pivot_x);
    fprintf(fp, "pivot_y=%.6f\n",  p->pivot_y);
    fprintf(fp, "pivot_z=%.6f\n",  p->pivot_z);
    fprintf(fp, "singularity_rmax=%.6f\n", p->singularity_rmax);
    fprintf(fp, "chain_order=%d\n", p->chain_order);
    ps_cmt_emit(fp, &cmt, "planner");
    fprintf(fp, "\n[planner]\n");
    fprintf(fp, "corner_tolerance=%.6f\n",   p->corner_tolerance);
    fprintf(fp, "max_centripetal_acc=%.6f\n", p->max_centripetal_acc);
    ps_cmt_emit(fp, &cmt, "safelift");
    fprintf(fp, "\n[safelift]\n");
    fprintf(fp, "safe_z_mm=%.6f\n",      p->safe_z_mm);
    fprintf(fp, "lift_speed_mm_s=%.6f\n", p->lift_speed_mm_s);
    fprintf(fp, "auto_on_alarm=%d\n",    p->auto_on_alarm);
    ps_cmt_emit(fp, &cmt, "homing");
    fprintf(fp, "\n[homing]\n");
    fprintf(fp, "order=%s\n",        p->homing_order);
    fprintf(fp, "auto_on_init=%d\n", p->auto_on_init);

    /* P0-2 (2026-09-09): 激光互锁规则表 (count=0 不写 bit/mask 对) */
    ps_cmt_emit(fp, &cmt, "laser_interlock");
    fprintf(fp, "\n[laser_interlock]\n");
    fprintf(fp, "count=%d\n", p->laser_il_count);
    for (int i = 0; i < p->laser_il_count && i < PS_LASER_IL_MAX; i++) {
        fprintf(fp, "bit_%d=%d\n",  i, p->laser_il_bit[i]);
        fprintf(fp, "mask_%d=0x%04X\n", i, (unsigned)p->laser_il_mask[i]);
    }

    /* P0-4a (2026-09-10): 激光 I/O 端子 PDO 布局 */
    ps_cmt_emit(fp, &cmt, "laser_io");
    fprintf(fp, "\n[laser_io]\n");
    fprintf(fp, "di_byte_off=%d\n", p->laser_io_di_off);
    fprintf(fp, "di_bytes=%d\n",    p->laser_io_di_bytes);
    fprintf(fp, "do_byte_off=%d\n", p->laser_io_do_off);
    fprintf(fp, "do_bytes=%d\n",    p->laser_io_do_bytes);
    fprintf(fp, "ao_byte_off=%d\n", p->laser_io_ao_off);
    fprintf(fp, "ao_stride=%d\n",   p->laser_io_ao_stride);

    /* P1.5-1 (2026-09-14): 外围 AI 通道 */
    ps_cmt_emit(fp, &cmt, "periph_ai");
    fprintf(fp, "\n[periph_ai]\n");
    fprintf(fp, "slave=%d\n",    p->periph_ai_slave);
    fprintf(fp, "byte_off=%d\n", p->periph_ai_off);
    fprintf(fp, "stride=%d\n",   p->periph_ai_stride);
    fprintf(fp, "count=%d\n",    p->periph_ai_count);
    for (int i = 0; i < PS_PERIPH_AI_MAX; i++)
        fprintf(fp, "fs_%d=%.6f\n", i, p->periph_ai_fs[i]);

    /* P0-4a: EtherCAT 期望拓扑 (count=0 不写 vendor/product 对) */
    ps_cmt_emit(fp, &cmt, "ecat_topo");
    fprintf(fp, "\n[ecat_topo]\n");
    fprintf(fp, "count=%d\n", p->ecat_topo_count);
    for (int i = 0; i < p->ecat_topo_count && i < PS_ECAT_TOPO_MAX; i++) {
        fprintf(fp, "vendor_%d=0x%08X\n",  i, (unsigned)p->ecat_topo_vendor[i]);
        fprintf(fp, "product_%d=0x%08X\n", i, (unsigned)p->ecat_topo_product[i]);
    }

    /* Phase 1 (2026-11-23): 机械轴限位输入来源 (cfg!=0 才写, 三元组必齐) */
    ps_cmt_emit(fp, &cmt, "limit_src");
    fprintf(fp, "\n[limit_src]\n");
    for (int i = 0; i < p->axis_count && i < AXIS_NUM; i++) {
        for (int d = 0; d < 2; d++) {
            if (!p->limit_src_cfg[i][d]) continue;
            static const char *inp_names[] =
                { "", "di1", "di2", "di3", "di4", "nl", "pl" };
            fprintf(fp, "%s_%s_slave=%d\n", p->axis_order[i], d == 0 ? "pos" : "neg",
                    p->limit_src_slave[i][d]);
            if (p->limit_stop_distance[i][d] > 0)
                fprintf(fp, "%s_%s_stop_distance=%.17g\n", p->axis_order[i], d ? "neg" : "pos",
                        p->limit_stop_distance[i][d]);
            int input = p->limit_src_input[i][d];
            char channel[16];
            const char *name;
            if (limit_is_gl10(input)) {
                snprintf(channel, sizeof(channel), "gl10_ch%d", 1 + input - LMIN_GL10_CH1);
                name = channel;
            } else {
                name = inp_names[input];
            }
            fprintf(fp, "%s_%s_input=%s\n", p->axis_order[i], d == 0 ? "pos" : "neg",
                    name);
            fprintf(fp, "%s_%s_level=%s\n", p->axis_order[i], d == 0 ? "pos" : "neg",
                    p->limit_src_level[i][d] ? "high" : "low");
        }
    }

    /* MPG 手轮 (2026-12-02) */
    ps_cmt_emit(fp, &cmt, "mpg");
    fprintf(fp, "\n[mpg]\n");
    fprintf(fp, "enable=%d\n",           p->mpg_enable);
    fprintf(fp, "vel_mode=%d\n",         p->mpg_vel_mode);
    fprintf(fp, "accel_fraction=%.6f\n", p->mpg_accel_fraction);
    fprintf(fp, "scale_default_mm=%.6f\n", p->mpg_scale_default_mm);
    fprintf(fp, "usb_enable=%d\n",       p->mpg_usb_enable);
    fprintf(fp, "\n");

    if (ferror(fp) || fflush(fp) != 0 || fsync(fileno(fp)) != 0) {
        printf("[param_store] flush/fsync %s 失败\n", tmp);
        fclose(fp);
        unlink(tmp);
        return -2;
    }
    if (fclose(fp) != 0) { unlink(tmp); return -2; }

    /* 2026-12-07: 覆盖前留一份滚动备份, 改错可回滚 (param_store 是"写入即存、无历史",
     * 现场改错参数后没有别的退路)。只保留一份 .bak 避免长期运行堆积; 备份是 best-effort,
     * 失败不影响本次落盘 (旧文件在 rename 之前一直完好)。 */
    {
        FILE *old = fopen(path, "rb");
        if (old) {
            char bak[PS_PATH_BUF + 8];
            snprintf(bak, sizeof(bak), "%s.bak", path);
            FILE *bf = fopen(bak, "wb");
            if (bf) {
                char cp[4096];
                size_t n;
                int bad = 0;
                while ((n = fread(cp, 1, sizeof(cp), old)) > 0)
                    if (fwrite(cp, 1, n, bf) != n) { bad = 1; break; }
                if (fclose(bf) != 0) bad = 1;
                if (bad) printf("[param_store] 备份 %s 失败 (本次落盘继续)\n", bak);
            }
            fclose(old);
        }
    }

    if (rename(tmp, path) != 0) {
        printf("[param_store] rename %s→%s 失败: %s\n", tmp, path, strerror(errno));
        unlink(tmp);
        return -2;
    }
    /* 目录项持久化 (掉电安全 best-effort) */
    int dfd = open(".", O_RDONLY | O_DIRECTORY);
    if (dfd >= 0) { fsync(dfd); close(dfd); }
    return 0;
}

/* 所有落盘的唯一出口 (调用方持 g_ps_mutex): 记录最近一次 I/O 结果, 供
 * param_store_save_failed() 向配置调用方回话。sim 拒写 (-1) 是设计行为, 不算失败。
 * @return 0=成功; -1=sim 拒绝; -2=I/O 失败 */
static int ps_save_locked(const MachineProfile_t *p)
{
    int rc = ps_write_file(p);
    if (rc == 0) g_ps_io_failed = 0;
    else if (rc == -2) g_ps_io_failed = 1;
    return rc;
}

/* =====================================================================
 *  公开 API
 * ===================================================================== */
const char *param_store_path(void)
{
    const char *env = getenv("SMC_MACHINE_PROFILE");
    static char path[PS_PATH_BUF];
    if (env && env[0] != '\0') {
        strncpy(path, env, sizeof(path) - 1);
        path[sizeof(path) - 1] = '\0';
        return path;
    }
    return "machine_profile.ini";
}

int param_store_load(void)
{
    pthread_mutex_lock(&g_ps_mutex);
    ps_default_profile(&g_profile);

    const char *path = param_store_path();
    FILE *fp = fopen(path, "r");
    if (!fp) {
        if (errno != ENOENT) {   /* 存在但打不开 ≠ 首次上电, 同显式损坏拒启 */
            g_profile.loaded = 1;
            g_profile.dirty = 0;
            pthread_mutex_unlock(&g_ps_mutex);
            printf("[param_store] 档案无法打开 %s: %s, 拒绝启动\n", path, strerror(errno));
            EventLogger_Push(SEVERITY_FATAL, SOURCE_CONFIG, PS_EV_LOAD_FALLBACK, 2,
                             "profile unreadable, startup aborted");
            return -1;
        }
        g_profile.loaded = 1;
        g_profile.dirty = 0;
        pthread_mutex_unlock(&g_ps_mutex);
        printf("[param_store] 无档案文件 %s, 用编译期默认 (首次变更时自动生成)\n", path);
        EventLogger_Push(SEVERITY_WARN, SOURCE_CONFIG, PS_EV_LOAD_FALLBACK, 0,
                         "profile file missing, factory defaults in use");
        return 0;
    }

    /* 进入解析时 axis_order = 编译期默认序 (ps_default_profile), 由文件
     * [general] 覆盖; 顺序守卫保证 [axis.*]/[limit_src] 只在 axis_order
     * 之后按下标写入, 乱序/后到重排一律致命 (修复轮 P1-1)。 */
    if (ps_parse_file(&g_profile, fp) != 0) {
        fclose(fp);
        /* 修复轮 P1-2: 显式损坏不再回退默认继续启动 (防编译期默认静默上
         * 实机), 返回 -1 由调用方在 SMC_InitAndStart 前中止。复位仅为
         * 防御 (进程即将退出, 防半解析档案被 param_store_get 读走)。 */
        ps_default_profile(&g_profile);
        g_profile.loaded = 1;
        g_profile.dirty = 0;
        pthread_mutex_unlock(&g_ps_mutex);
        printf("[param_store] 档案解析失败, 拒绝启动 (防编译期默认静默上实机)!\n");
        EventLogger_Push(SEVERITY_FATAL, SOURCE_CONFIG, PS_EV_LOAD_FALLBACK, 1,
                         "profile parse failed, startup aborted");
        return -1;
    }
    fclose(fp);

    g_profile.loaded = 1;
    g_profile.dirty = 0;
    pthread_mutex_unlock(&g_ps_mutex);
    printf("[param_store] 档案已加载: %s (%d 轴)\n", path, g_profile.axis_count);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_LOAD_OK,
                     g_profile.axis_count, "machine profile loaded from file");
    return 0;
}

const MachineProfile_t *param_store_get(void)
{
    pthread_mutex_lock(&g_ps_mutex);
    if (!g_profile.loaded) ps_default_profile(&g_profile);   /* 未 load 的防御快照 */
    pthread_mutex_unlock(&g_ps_mutex);
    return &g_profile;
}

// @Context: Non-RealTime Background Thread, after mechanical axes have been configured.
int param_store_apply_limits(void)
{
    const MachineProfile_t *p = param_store_get();
    LimitSrcCfg_t table[AXIS_NUM][2] = {0};
    for (int i = 0; i < p->axis_count && i < AXIS_NUM; ++i) {
        for (int d = 0; d < 2; ++d) {
            if (!p->limit_src_cfg[i][d]) continue;
            int a = 0;
            while (a < AXIS_NUM && strcmp(g_axis[a].axis_name, p->axis_order[i]) != 0) ++a;
            if (a == AXIS_NUM) return -1;
            table[a][d] = (LimitSrcCfg_t){p->limit_src_slave[i][d], p->limit_src_input[i][d],
                        p->limit_src_level[i][d], 1, p->limit_stop_distance[i][d]};
        }
    }
    limit_map_set_runtime(&table);
    return 0;
}

int param_store_check(void)
{
    const MachineProfile_t *p = param_store_get();
    int fatal = 0;

    for (int i = 0; i < p->axis_count && i < AXIS_NUM; i++) {
        const ProfileAxis_t *a = &p->ax[i];
        /* A 级: 拓扑 / 当量 / 软限位 */
        if (a->master_id == PS_TODO_I
            || (a->is_dual == 1 && a->slave_id == PS_TODO_I)) {
            printf("[hw][A?] 拓扑未填: %s (master/slave 从站 ID)\n", p->axis_order[i]);
            fatal = 1;
        }
        if (!isfinite(a->ppu) || !(a->ppu > 0.0)) {
            printf("[hw][A?] 脉冲当量未填或非法: %s\n", p->axis_order[i]);
            fatal = 1;
        }
        if (a->sl_enable
            && (a->sl_neg == PS_TODO_D || a->sl_pos == PS_TODO_D)) {
            printf("[hw][A?] 软限位未填: %s\n", p->axis_order[i]);
            fatal = 1;
        }
        /* B 级: 绝对式轴没有软限位就无法做上电行程校验 → 上电后不建立参考 */
        if (a->ref_type == 1 && !a->sl_enable)
            printf("[hw][B?] 绝对式轴未启用软限位: %s (无法做上电校验, 不会建立参考)\n",
                   p->axis_order[i]);
        /* A 级: 轴动力学整组必填且合法 (判据同 SMC_ConfigAxisDynamics)。此前是 B 级
         * (未填只警告并跳过 apply): 轴带着系统默认 200mm/s 上电, 比档案值宽数倍;
         * 整组任一项非法被拒时同样如此, 轴类型还会退回线性。 */
        if (!isfinite(a->max_speed) || !isfinite(a->max_acc) || !isfinite(a->max_dec)
            || !isfinite(a->eq_radius)
            || !(a->max_speed > 0.0) || !(a->max_acc > 0.0) || !(a->max_dec > 0.0)
            || (a->dyn_type != 0 && a->dyn_type != 1)
            || (a->dyn_type == 1 && !(a->eq_radius > 0.0))) {
            printf("[hw][A?] 轴动力学未填或非法: %s "
                   "(axis_type/max_speed/max_acc/max_dec/eq_radius)\n", p->axis_order[i]);
            fatal = 1;
        }
    }
    if (p->safe_z_mm == PS_TODO_D) {
        printf("[hw][A?] SafeLiftZ 安全高度未填 (激光头防撞, 必填)\n");
        fatal = 1;
    }
    /* 四项须全部填写: 只填一部分时, 留下的哨兵会被当成 -999999mm 的真实偏置参与 RTCP 逆解 */
    if (p->tool_len == PS_TODO_D || p->pivot_x == PS_TODO_D
        || p->pivot_y == PS_TODO_D || p->pivot_z == PS_TODO_D)
        printf("[hw][B?] 五轴运动学未填齐 (tool_len/pivot_x/pivot_y/pivot_z 须全部填写; "
               "apply 跳过, RTCP 不可用)\n");

    /* A 级: 回零顺序一致性。SMC_ConfigHomingAllEx 会把顺序中尚未使能的轴按内置
     * 默认值 (m35 / 10mm/s / +1 / 10s) 强制使能, 所以顺序里出现未配置的轴
     * (整个回零静默失效) 或 homing_enable=0 的轴 (运行值与档案不符) 都必须拒绝。
     * 档案未显式给出顺序时, ps_parse_file 已按已配置轴过滤掉编译期默认里的多余轴。 */
    for (const char *c = p->homing_order; *c; c++) {
        int ai = ps_find_axis(p, *c);
        if (ai < 0) {
            printf("[hw][A?] 回零顺序含未配置的轴 '%c' ([homing] order)\n", *c);
            fatal = 1;
        } else if (!p->ax[ai].hm_enable) {
            printf("[hw][A?] 回零顺序中的轴未使能回零: %s (homing_enable=0)\n",
                   p->axis_order[ai]);
            fatal = 1;
        }
    }

    if (fatal) {
        fprintf(stderr, "[param_store] A 级参数未填或不合法, 拒绝启动 (防 sim 值上实机)\n");
        return -1;
    }
    printf("[param_store] 档案校验通过 (A 级已填满)\n");
    return 0;
}

int param_store_save(void)
{
    pthread_mutex_lock(&g_ps_mutex);
    int rc = ps_save_locked(&g_profile);
    if (rc == 0) {
        g_profile.dirty = 0;
        EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_SAVE, 0,
                         "machine profile saved");
    } else if (rc == -2) {
        EventLogger_Push(SEVERITY_ALARM, SOURCE_CONFIG, PS_EV_SAVE, -1,
                         "machine profile save FAILED");
    }
    pthread_mutex_unlock(&g_ps_mutex);
    return rc;
}

int param_store_dirty(void)
{
    pthread_mutex_lock(&g_ps_mutex);
    int d = g_profile.dirty;
    pthread_mutex_unlock(&g_ps_mutex);
    return d;
}

void param_store_mark_saved(void)
{
    pthread_mutex_lock(&g_ps_mutex);
    g_profile.dirty = 0;
    pthread_mutex_unlock(&g_ps_mutex);
}

// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
int param_store_save_failed(void)
{
    pthread_mutex_lock(&g_ps_mutex);
    int f = g_ps_io_failed;
    pthread_mutex_unlock(&g_ps_mutex);
    return f;
}

int param_store_set_axis_ppu(char axis_letter, double ppu)
{
    if (!isfinite(ppu) || !(ppu > 0.0)) return -4;
    pthread_mutex_lock(&g_ps_mutex);
    int ai = ps_find_axis(&g_profile, axis_letter);
    if (ai < 0) { pthread_mutex_unlock(&g_ps_mutex); return -1; }
    double old = g_profile.ax[ai].ppu;
    char name[8];
    strncpy(name, g_profile.axis_order[ai], sizeof(name) - 1);
    name[sizeof(name) - 1] = '\0';
    g_profile.ax[ai].ppu = ppu;
    g_profile.dirty = 1;
    int rc = ps_save_locked(&g_profile);
    if (rc == 0) g_profile.dirty = 0;
    pthread_mutex_unlock(&g_ps_mutex);

    if (rc == 0) {
        char msg[SMC_EVENT_MSG_LEN];
        snprintf(msg, sizeof(msg), "ppu %s: %.4f->%.4f (pending restart)",
                 name, old, ppu);
        EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE,
                         (int32_t)(ppu * 1000.0), msg);
    }
    return (rc == 0) ? 0 : rc;
}

/* =====================================================================
 *  notify 钩子族 — 影子旧值 vs 新值判变化
 * =====================================================================
 * 公共尾处理: changed!=0 → dirty + 审计 0x0003 + 写入即存 (非 sim)。
 * EventLogger_Push 在锁外调 (其内部无锁, 但保持与项目其他调用点一致的
 * "锁外推送" 习惯, 避免潜在重入)。唯一例外是 ps_commit_change 里的落盘失败
 * 告警: 它按持锁期间的 rc 判定, 而 EventLogger_Push 本身无锁, 安全。
 */
static int ps_commit_change(void)
{
    g_profile.dirty = 1;
    int rc = ps_save_locked(&g_profile);
    if (rc == 0) {
        g_profile.dirty = 0;
    } else if (rc == -2) {
        /* 运行值已改而档案没存上, 重启会回退 — 此前只有 stdout 一行, 无审计事件 */
        EventLogger_Push(SEVERITY_ALARM, SOURCE_CONFIG, PS_EV_SAVE, -1,
                         "profile write FAILED, change not persisted");
    }
    return rc;
}

void param_store_notify_topo(const char *axis_name, int is_dual, int master, int slave)
{
    pthread_mutex_lock(&g_ps_mutex);
    if (!g_profile.loaded) { pthread_mutex_unlock(&g_ps_mutex); return; }
    int ai = (axis_name && axis_name[0]) ? ps_find_axis(&g_profile, axis_name[0]) : -1;
    if (ai < 0) { pthread_mutex_unlock(&g_ps_mutex); return; }
    ProfileAxis_t *a = &g_profile.ax[ai];
    if (a->is_dual == is_dual && a->master_id == master && a->slave_id == slave) {
        pthread_mutex_unlock(&g_ps_mutex);
        return;   /* 无变化 (boot 应用期常态) */
    }
    char name[8];
    strncpy(name, g_profile.axis_order[ai], sizeof(name) - 1);
    name[sizeof(name) - 1] = '\0';
    int old_m = a->master_id, old_s = a->slave_id;
    a->is_dual = is_dual; a->master_id = master; a->slave_id = slave;
    ps_commit_change();
    pthread_mutex_unlock(&g_ps_mutex);

    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "topo %s: M%d/S%d -> M%d/S%d",
             name, old_m, old_s, master, slave);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE, master, msg);
}

void param_store_notify_ppu(char axis_letter, double new_ppu)
{
    pthread_mutex_lock(&g_ps_mutex);
    if (!g_profile.loaded) { pthread_mutex_unlock(&g_ps_mutex); return; }
    int ai = ps_find_axis(&g_profile, axis_letter);
    if (ai < 0) { pthread_mutex_unlock(&g_ps_mutex); return; }
    double old = g_profile.ax[ai].ppu;
    if (old == new_ppu) { pthread_mutex_unlock(&g_ps_mutex); return; }
    g_profile.ax[ai].ppu = new_ppu;
    char name[8];
    strncpy(name, g_profile.axis_order[ai], sizeof(name) - 1);
    name[sizeof(name) - 1] = '\0';
    ps_commit_change();
    pthread_mutex_unlock(&g_ps_mutex);

    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "ppu %s: %.4f -> %.4f", name, old, new_ppu);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE,
                     (int32_t)(new_ppu * 1000.0), msg);
}

void param_store_notify_dyn(char axis_letter, int type,
                            double v, double a, double d, double r)
{
    pthread_mutex_lock(&g_ps_mutex);
    if (!g_profile.loaded) { pthread_mutex_unlock(&g_ps_mutex); return; }
    int ai = ps_find_axis(&g_profile, axis_letter);
    if (ai < 0) { pthread_mutex_unlock(&g_ps_mutex); return; }
    ProfileAxis_t *ax = &g_profile.ax[ai];
    if (ax->dyn_type == type && ax->max_speed == v && ax->max_acc == a
        && ax->max_dec == d && ax->eq_radius == r) {
        pthread_mutex_unlock(&g_ps_mutex);
        return;
    }
    double old_v = ax->max_speed;
    ax->dyn_type = type; ax->max_speed = v; ax->max_acc = a;
    ax->max_dec = d; ax->eq_radius = r;
    char name[8];
    strncpy(name, g_profile.axis_order[ai], sizeof(name) - 1);
    name[sizeof(name) - 1] = '\0';
    ps_commit_change();
    pthread_mutex_unlock(&g_ps_mutex);

    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "dyn %s: v %.1f->%.1f (a=%.1f d=%.1f r=%.1f t=%d)",
             name, old_v, v, a, d, r, type);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE,
                     (int32_t)(v * 100.0), msg);
}

void param_store_notify_softlimit(char axis_letter, int en, double neg, double pos)
{
    pthread_mutex_lock(&g_ps_mutex);
    if (!g_profile.loaded) { pthread_mutex_unlock(&g_ps_mutex); return; }
    int ai = ps_find_axis(&g_profile, axis_letter);
    if (ai < 0) { pthread_mutex_unlock(&g_ps_mutex); return; }
    ProfileAxis_t *ax = &g_profile.ax[ai];
    if (ax->sl_enable == en && ax->sl_neg == neg && ax->sl_pos == pos) {
        pthread_mutex_unlock(&g_ps_mutex);
        return;
    }
    ax->sl_enable = en; ax->sl_neg = neg; ax->sl_pos = pos;
    char name[8];
    strncpy(name, g_profile.axis_order[ai], sizeof(name) - 1);
    name[sizeof(name) - 1] = '\0';
    ps_commit_change();
    pthread_mutex_unlock(&g_ps_mutex);

    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "softlimit %s: en=%d [%.1f, %.1f]", name, en, neg, pos);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE, en, msg);
}

void param_store_notify_gantry_sync(char axis_letter, int tol, int max, int time_ms)
{
    pthread_mutex_lock(&g_ps_mutex);
    if (!g_profile.loaded) { pthread_mutex_unlock(&g_ps_mutex); return; }
    int ai = ps_find_axis(&g_profile, axis_letter);
    if (ai < 0) { pthread_mutex_unlock(&g_ps_mutex); return; }
    ProfileAxis_t *ax = &g_profile.ax[ai];
    if (ax->gs_tol_pulse == tol && ax->gs_max_err_pulse == max
        && ax->gs_err_time_ms == time_ms) {
        pthread_mutex_unlock(&g_ps_mutex);
        return;
    }
    ax->gs_tol_pulse = tol; ax->gs_max_err_pulse = max; ax->gs_err_time_ms = time_ms;
    char name[8];
    strncpy(name, g_profile.axis_order[ai], sizeof(name) - 1);
    name[sizeof(name) - 1] = '\0';
    ps_commit_change();
    pthread_mutex_unlock(&g_ps_mutex);

    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "gantry_sync %s: tol=%d max=%d t=%dms",
             name, tol, max, time_ms);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE, tol, msg);
}

void param_store_notify_gantry_align(char axis_letter, int tol, int timeout_ms)
{
    /* align tol 由 apply 侧 ppu 折算派生, 不入档案 — 仅审计 */
    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "gantry_align %c: tol=%d t=%dms (not persisted)",
             (char)toupper((unsigned char)axis_letter), tol, timeout_ms);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE, tol, msg);
}

void param_store_notify_planner(double tol, double acc)
{
    pthread_mutex_lock(&g_ps_mutex);
    if (!g_profile.loaded) { pthread_mutex_unlock(&g_ps_mutex); return; }
    if (g_profile.corner_tolerance == tol && g_profile.max_centripetal_acc == acc) {
        pthread_mutex_unlock(&g_ps_mutex);
        return;
    }
    double old_t = g_profile.corner_tolerance;
    g_profile.corner_tolerance = tol;
    g_profile.max_centripetal_acc = acc;
    ps_commit_change();
    pthread_mutex_unlock(&g_ps_mutex);

    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "planner: tol %.4f->%.4f acc=%.1f", old_t, tol, acc);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE,
                     (int32_t)(tol * 10000.0), msg);
}

/* 2026-12-07: --init-profile 用 — 期望拓扑表 (bring-up 校验, 防 slave_id 按位置漂移)。
 * 与其余 notify 同款: 值未变则完全 no-op, 变了才落盘 + 审计。 */
void param_store_notify_ecat_topo(const uint32_t *vendor, const uint32_t *product, int count)
{
    if (count < 0) count = 0;
    if (count > PS_ECAT_TOPO_MAX) count = PS_ECAT_TOPO_MAX;
    if (count > 0 && (!vendor || !product)) return;

    pthread_mutex_lock(&g_ps_mutex);
    if (!g_profile.loaded) { pthread_mutex_unlock(&g_ps_mutex); return; }
    int changed = (g_profile.ecat_topo_count != count);
    for (int i = 0; i < count && !changed; i++) {
        if (g_profile.ecat_topo_vendor[i] != vendor[i]
            || g_profile.ecat_topo_product[i] != product[i]) changed = 1;
    }
    if (!changed) { pthread_mutex_unlock(&g_ps_mutex); return; }
    g_profile.ecat_topo_count = count;
    for (int i = 0; i < count; i++) {
        g_profile.ecat_topo_vendor[i]  = vendor[i];
        g_profile.ecat_topo_product[i] = product[i];
    }
    ps_commit_change();
    pthread_mutex_unlock(&g_ps_mutex);

    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "ecat_topo: %d stations", count);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE, count, msg);
}

void param_store_notify_kinematics(double tool, double px, double py, double pz)
{
    pthread_mutex_lock(&g_ps_mutex);
    if (!g_profile.loaded) { pthread_mutex_unlock(&g_ps_mutex); return; }
    if (g_profile.tool_len == tool && g_profile.pivot_x == px
        && g_profile.pivot_y == py && g_profile.pivot_z == pz) {
        pthread_mutex_unlock(&g_ps_mutex);
        return;
    }
    double old_tool = g_profile.tool_len;
    g_profile.tool_len = tool;
    g_profile.pivot_x = px; g_profile.pivot_y = py; g_profile.pivot_z = pz;
    ps_commit_change();
    pthread_mutex_unlock(&g_ps_mutex);

    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "kinematics: tool %.1f->%.1f pivot=(%.1f,%.1f,%.1f)",
             old_tool, tool, px, py, pz);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE,
                     (int32_t)(tool * 100.0), msg);
}

void param_store_notify_safelift(double safe_z, double speed, int auto_on)
{
    pthread_mutex_lock(&g_ps_mutex);
    if (!g_profile.loaded) { pthread_mutex_unlock(&g_ps_mutex); return; }
    if (g_profile.safe_z_mm == safe_z && g_profile.lift_speed_mm_s == speed
        && g_profile.auto_on_alarm == auto_on) {
        pthread_mutex_unlock(&g_ps_mutex);
        return;
    }
    double old_z = g_profile.safe_z_mm;
    g_profile.safe_z_mm = safe_z;
    g_profile.lift_speed_mm_s = speed;
    g_profile.auto_on_alarm = auto_on;
    ps_commit_change();
    pthread_mutex_unlock(&g_ps_mutex);

    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "safelift: z %.1f->%.1f v=%.1f auto=%d",
             old_z, safe_z, speed, auto_on);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE,
                     (int32_t)(safe_z * 100.0), msg);
}

void param_store_notify_homing(char axis_letter, int method, double search_speed,
                               int timeout, int dir)
{
    pthread_mutex_lock(&g_ps_mutex);
    if (!g_profile.loaded) { pthread_mutex_unlock(&g_ps_mutex); return; }
    int ai = ps_find_axis(&g_profile, axis_letter);
    if (ai < 0) { pthread_mutex_unlock(&g_ps_mutex); return; }
    ProfileAxis_t *ax = &g_profile.ax[ai];
    if (ax->hm_enable == 1 && ax->hm_method == method && ax->hm_speed == search_speed
        && ax->hm_timeout_ms == timeout && ax->hm_direction == dir) {
        pthread_mutex_unlock(&g_ps_mutex);
        return;
    }
    ax->hm_enable = 1; ax->hm_method = method;
    ax->hm_speed = search_speed;
    ax->hm_timeout_ms = timeout; ax->hm_direction = dir;
    char name[8];
    strncpy(name, g_profile.axis_order[ai], sizeof(name) - 1);
    name[sizeof(name) - 1] = '\0';
    ps_commit_change();
    pthread_mutex_unlock(&g_ps_mutex);

    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "homing %s: m=%d v=%.1f t=%dms dir=%d",
             name, method, search_speed, timeout, dir);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE, method, msg);
}

void param_store_notify_homing_all(const char *order, int auto_on_init)
{
    pthread_mutex_lock(&g_ps_mutex);
    if (!g_profile.loaded) { pthread_mutex_unlock(&g_ps_mutex); return; }
    if (strcmp(g_profile.homing_order, order) == 0
        && g_profile.auto_on_init == auto_on_init) {
        pthread_mutex_unlock(&g_ps_mutex);
        return;
    }
    char old_order[16];
    strncpy(old_order, g_profile.homing_order, sizeof(old_order) - 1);
    old_order[sizeof(old_order) - 1] = '\0';
    strncpy(g_profile.homing_order, order, sizeof(g_profile.homing_order) - 1);
    g_profile.homing_order[sizeof(g_profile.homing_order) - 1] = '\0';
    g_profile.auto_on_init = auto_on_init;
    ps_commit_change();
    pthread_mutex_unlock(&g_ps_mutex);

    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "homing_order: %s -> %s (auto=%d)",
             old_order, order, auto_on_init);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE, auto_on_init, msg);
}

/* MPG 手轮 (2026-12-02): SMC_MpgConfigure 钩子 — 写入即存 + 审计 */
void param_store_notify_mpg(int vel_mode, double accel_fraction)
{
    if (vel_mode != 0 && vel_mode != 1) vel_mode = 1;
    if (accel_fraction < 0.05) accel_fraction = 0.05;
    else if (accel_fraction > 1.0) accel_fraction = 1.0;

    pthread_mutex_lock(&g_ps_mutex);
    if (!g_profile.loaded) { pthread_mutex_unlock(&g_ps_mutex); return; }
    if (g_profile.mpg_vel_mode == vel_mode
        && g_profile.mpg_accel_fraction == accel_fraction) {
        pthread_mutex_unlock(&g_ps_mutex);
        return;
    }
    g_profile.mpg_vel_mode = vel_mode;
    g_profile.mpg_accel_fraction = accel_fraction;
    ps_commit_change();
    pthread_mutex_unlock(&g_ps_mutex);

    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "mpg: vel_mode=%d accel_fraction=%.2f",
             vel_mode, accel_fraction);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE, vel_mode, msg);
}

/* 参考点 (2026-12-03): SMC_SetReference 钩子 — 生效零位 (每从站) 写入即存 + 审计 */
int param_store_notify_reference(char axis_letter, int off0, int off1)
{
    pthread_mutex_lock(&g_ps_mutex);
    if (!g_profile.loaded) { pthread_mutex_unlock(&g_ps_mutex); return -3; }
    int ai = ps_find_axis(&g_profile, axis_letter);
    if (ai < 0) { pthread_mutex_unlock(&g_ps_mutex); return -3; }
    ProfileAxis_t *a = &g_profile.ax[ai];
    if (a->ref_offset[0] == off0 && a->ref_offset[1] == off1) {
        pthread_mutex_unlock(&g_ps_mutex);
        return 0;
    }
    char name[8];
    strncpy(name, g_profile.axis_order[ai], sizeof(name) - 1);
    name[sizeof(name) - 1] = '\0';
    int old0 = a->ref_offset[0], old1 = a->ref_offset[1];
    a->ref_offset[0] = off0;
    a->ref_offset[1] = off1;
    int rc = ps_commit_change();
    if (rc != 0) {
        a->ref_offset[0] = old0;
        a->ref_offset[1] = old1;
        pthread_mutex_unlock(&g_ps_mutex);
        return rc;
    }
    pthread_mutex_unlock(&g_ps_mutex);

    char msg[SMC_EVENT_MSG_LEN];
    snprintf(msg, sizeof(msg), "reference %s: offset %d/%d -> %d/%d",
             name, old0, old1, off0, off1);
    EventLogger_Push(SEVERITY_INFO, SOURCE_CONFIG, PS_EV_CHANGE, ai, msg);
    return rc;   /* 0=已存; -1=sim 拒绝 (影子已更新); -2=I/O 失败 */
}
