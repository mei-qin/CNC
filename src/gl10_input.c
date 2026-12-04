/* Inovance GL10-RTU-ECTA, ESI 2.3.0.0. All mailbox transactions are
 * initialization/commissioning work. No mailbox call runs in the RT loop. */
#include "gl10_input.h"
#include "param_store.h"
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define GL10_VENDOR  0x00100000u
#define GL10_PRODUCT 0x10f40910u
#define GL10_REV     0x01006000u
#define GL10_1600END 0x10f40210u

typedef struct {
    int station;
    const uint8_t *inputs;
    unsigned first_bit;
    unsigned input_pdo;
    unsigned object;      /* 输入对象基址 0x6000 + (slot-1)*0x100, SDO 交叉校验用 */
    int byte_layout;      /* 1 = 0x1A00 两字节布局, 0 = 0x1A04 位布局 */
} Gl10View;

// @Thread-Safety: startup owns views; recovery and RT only read them.
// An invalidation supersedes any in-flight validation or RT publication.
static Gl10View views[PS_ECAT_TOPO_MAX];
static atomic_int view_count;
static _Atomic unsigned long long bus_epoch, verified_epoch, sample_epoch;
static _Atomic unsigned long long samples[PS_ECAT_TOPO_MAX];
/* RT 线程私有 (仅 ecat_thread_rt 读写, 无并发): 本周期各 GL10 站的输入字与有效标志 */
static uint16_t rt_word[PS_ECAT_TOPO_MAX];
static uint8_t  rt_valid[PS_ECAT_TOPO_MAX];
_Static_assert(ATOMIC_LLONG_LOCK_FREE == 2, "GL10 RT samples require lock-free 64-bit stores");

int gl10_is_coupler(const ec_slavet *slave)
{
    return slave->eep_man == GL10_VENDOR && slave->eep_id == GL10_PRODUCT;
}

// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
static int upload(ecx_contextt *bus, int sid, unsigned idx, unsigned sub,
                  int width, unsigned *value)
{
    uint8_t bytes[4] = {0};
    int size = sizeof(bytes);
    if (ecx_SDOread(bus, sid, idx, sub, FALSE, &size, bytes, EC_TIMEOUTRXM) <= 0 ||
        size != width) {
        fprintf(stderr, "[GL10] station=%d SDO %04X:%02X unavailable or wrong width\n",
                sid, idx, sub);
        return -1;
    }
    *value = 0;
    for (int i = 0; i < width; ++i) *value |= (uint32_t)bytes[i] << (8*i);
    return 0;
}

// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
static int locate_module(ecx_contextt *bus, int sid)
{
    ec_slavet *slave = &bus->slavelist[sid];
    if (!gl10_is_coupler(slave) || slave->eep_rev != GL10_REV) {
        fprintf(stderr, "[GL10] station=%d unsupported identity %08X/%08X/%08X\n",
                sid, slave->eep_man, slave->eep_id, slave->eep_rev);
        return -1;
    }
    unsigned count, id;
    if (upload(bus, sid, 0xf050, 0, 1, &count) || count > 16) return -1;
    int slot = 0, matches = 0;
    for (unsigned i = 1; i <= count; ++i) {
        if (upload(bus, sid, 0xf050, i, 4, &id)) return -1;
        printf("[GL10] station=%d slot=%u module=%08X%s\n", sid, i, id,
               id == GL10_1600END ? " GL10-1600END" : "");
        if (id == GL10_1600END) { slot = i; ++matches; }
    }
    if (matches == 1) return slot;
    fprintf(stderr, "[GL10] station=%d expected one 1600END, found %d\n", sid, matches);
    return -1;
}

// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
static int resolve_view(ecx_contextt *bus, int sid, Gl10View *view)
{
    int slot = locate_module(bus, sid);
    if (slot < 1) return -1;
    ec_slavet *slave = &bus->slavelist[sid];
    unsigned assign_count, offset = 0, matches = 0, first = 0, input_pdo = 0;
    int byte_layout = 0;
    unsigned byte_pdo = 0x1a00 + (slot - 1) * 16;
    unsigned object = 0x6000 + (slot - 1) * 0x100;
    if (upload(bus, sid, 0x1c13, 0, 1, &assign_count)) return -1;
    for (unsigned a = 1; a <= assign_count; ++a) {
        unsigned pdo, count;
        if (upload(bus, sid, 0x1c13, a, 2, &pdo) || !pdo ||
            upload(bus, sid, pdo, 0, 1, &count)) return -1;
        printf("[GL10] station=%d SM3[%u]=%04X entries=%u first_bit=%u\n",
               sid, a, pdo, count, offset);
        int by_byte = pdo == byte_pdo;
        int target = by_byte || pdo == byte_pdo + 4;
        if (target) {
            if (++matches != 1 || count != (by_byte ? 2u : 16u)) return -1;
            first = offset;
            input_pdo = pdo;
            byte_layout = by_byte;
        }
        for (unsigned e = 1; e <= count; ++e) {
            unsigned entry;
            if (upload(bus, sid, pdo, e, 4, &entry)) return -1;
            unsigned width = entry & 255;
            if (!width || offset + width > slave->Ibits) return -1;
            /* 两种合法布局都挂在同一组对象上: 字节布局 0x1A00 = 0x6000:01..02
             * (各 8 bit), 位布局 0x1A04 = 0x6000:01..16 (各 1 bit)。索引恒为
             * object, 只有 subindex(e) 与位宽随布局变化。 */
            if (target && ((entry >> 16) != object ||
                ((entry >> 8) & 255) != e || width != (by_byte ? 8u : 1u))) {
                fprintf(stderr,
                        "[GL10] station=%d unexpected %04X:%02X=%08X (expect %04X:%02X/%u bit)\n",
                        sid, pdo, e, entry, object, e, by_byte ? 8u : 1u);
                return -1;
            }
            offset += width;
        }
    }
    if (!slave->inputs || offset != slave->Ibits || matches != 1 ||
        slave->Istartbit + first + 16 > slave->Ibytes * 8u) {
        fprintf(stderr, "[GL10] station=%d SM3 layout unavailable or inconsistent\n", sid);
        return -1;
    }
    *view = (Gl10View){sid, slave->inputs, slave->Istartbit + first, input_pdo,
                      object, byte_layout};
    printf("[GL10] station=%d slot=%d verified SM3 first_bit=%u input_bits=%u\n",
           sid, slot, first, offset);
    return 0;
}

// @Context: 1ms Hard-RT Thread (EtherCAT)
// @Danger: NO BLOCKING, NO MATH.H (sqrt/acos/pow), NO PRINTF, NO MALLOC.
static uint16_t word_at(const Gl10View *view)
{
    unsigned shift = view->first_bit % 8;
    const uint8_t *p = view->inputs + view->first_bit / 8;
    uint32_t bits = p[0] | ((uint32_t)p[1] << 8);
    if (shift) bits |= (uint32_t)p[2] << 16;
    return (uint16_t)(bits >> shift);
}

// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
int gl10_prepare_configured(ecx_contextt *bus)
{
    const LimitSrcCfg_t (*cfg)[2] = *limit_map_runtime();
    unsigned char seen[PS_ECAT_TOPO_MAX + 1] = {0};
    int count = 0;
    gl10_invalidate();
    uint64_t epoch = atomic_load_explicit(&bus_epoch, memory_order_acquire);
    for (int i = 0; i < PS_ECAT_TOPO_MAX; ++i)
        atomic_store_explicit(&samples[i], 0, memory_order_relaxed);
    for (int axis = 0; axis < AXIS_NUM; ++axis) {
        for (int dir = 0; dir < 2; ++dir) {
            const LimitSrcCfg_t *c = &cfg[axis][dir];
            if (!c->configured || !limit_is_gl10(c->input)) continue;
            int sid = c->slave;
            if (sid < 1 || sid > bus->slavecount || sid > PS_ECAT_TOPO_MAX) return -1;
            if (seen[sid]) continue;
            if (resolve_view(bus, sid, &views[count])) return -1;
            ++count;
            seen[sid] = 1;
        }
    }
    atomic_store_explicit(&view_count, count, memory_order_release);
    atomic_store_explicit(&verified_epoch, epoch, memory_order_release);
    return 0;
}

// @Thread-Safety: a reconfigured bus needs fresh commissioning before samples are trusted.
void gl10_invalidate(void)
{
    atomic_fetch_add_explicit(&bus_epoch, 1, memory_order_acq_rel);
}

int gl10_invalidated(void)
{
    return atomic_load_explicit(&view_count, memory_order_acquire) > 0 &&
           atomic_load_explicit(&verified_epoch, memory_order_acquire) !=
           atomic_load_explicit(&bus_epoch, memory_order_acquire);
}

// @Context: Non-RealTime Background Thread (after bus recovery or on a diagnostic retry)
// @Safe: SDO uploads, nanosleep and printf are allowed; no RT loop involvement.
// Every master-side bus fault invalidates the samples. Recovery re-checks each
// configured station and resumes publishing only if all of them still present the
// original input mapping. A coupler that just returned to OP may not have its
// mailbox ready yet, so the check is retried.
static int revalidate_stations(ecx_contextt *bus)
{
    int count = atomic_load_explicit(&view_count, memory_order_acquire);
    uint64_t epoch = atomic_load_explicit(&bus_epoch, memory_order_acquire);
    if (!count || atomic_load_explicit(&verified_epoch, memory_order_acquire) == epoch) return 0;
    for (int attempt = 0; attempt < 3; ++attempt) {
        int ok = 1;
        for (int i = 0; i < count && ok; ++i) {
            Gl10View fresh;
            int sid = views[i].station;
            unsigned vendor, product, revision;
            /* SOEM caches SII identity at discovery. Read the online device as well. */
            if (sid < 1 || sid > bus->slavecount ||
                upload(bus, sid, 0x1018, 1, 4, &vendor) ||
                upload(bus, sid, 0x1018, 2, 4, &product) ||
                upload(bus, sid, 0x1018, 3, 4, &revision) ||
                vendor != GL10_VENDOR || product != GL10_PRODUCT || revision != GL10_REV ||
                resolve_view(bus, sid, &fresh)) {
                ok = 0;
            } else if (fresh.inputs != views[i].inputs || fresh.first_bit != views[i].first_bit ||
                       fresh.input_pdo != views[i].input_pdo) {
                fprintf(stderr, "[GL10] station=%d SM3 layout changed after bus recovery (first_bit %u -> %u)\n",
                        sid, views[i].first_bit, fresh.first_bit);
                ok = 0;
            }
        }
        if (atomic_load_explicit(&bus_epoch, memory_order_acquire) != epoch) return -1;
        if (ok) {
            atomic_store_explicit(&verified_epoch, epoch, memory_order_release);
            return 0;
        }
        struct timespec ts = {0, 20 * 1000000};
        if (attempt < 2) nanosleep(&ts, NULL);
    }
    fprintf(stderr, "[GL10] re-check after bus recovery failed; inputs stay UNKNOWN\n");
    return -1;
}

// @Context: Non-RealTime Background Thread
// @Thread-Safety: serialize GL10 mailbox checks across concurrent reset callers.
int gl10_revalidate(ecx_contextt *bus)
{
    static atomic_flag checking = ATOMIC_FLAG_INIT;
    if (atomic_flag_test_and_set_explicit(&checking, memory_order_acquire)) return -1;
    int rc = revalidate_stations(bus);
    atomic_flag_clear_explicit(&checking, memory_order_release);
    return rc;
}

// @Context: 1ms Hard-RT Thread (EtherCAT)
// @Danger: NO BLOCKING, NO MATH.H (sqrt/acos/pow), NO PRINTF, NO MALLOC.
// valid 由调用方按本周期的总线状态给出 (坏帧容忍与总线故障锁存同口径)。
// RT 快照每周期先整体作废: 未核对 / 失效 / 坏帧都不得沿用上周期的副本。
void gl10_publish_cycle(int valid, uint64_t ms)
{
    int count = atomic_load_explicit(&view_count, memory_order_acquire);
    uint64_t epoch = atomic_load_explicit(&bus_epoch, memory_order_acquire);
    memset(rt_valid, 0, sizeof(rt_valid));
    if (!count || atomic_load_explicit(&verified_epoch, memory_order_acquire) != epoch) return;
    for (int i = 0; i < count; ++i) {
        int sid = views[i].station;
        uint16_t word = 0;
        if (valid) {
            word = word_at(&views[i]);
            rt_word[sid-1] = word;
            rt_valid[sid-1] = 1;
            atomic_store_explicit(&samples[sid-1], (ms << 16) | word, memory_order_release);
        } else {
            atomic_store_explicit(&samples[sid-1], 0, memory_order_release);
        }
    }
    atomic_store_explicit(&sample_epoch, epoch, memory_order_release);
}

// @Context: 1ms Hard-RT Thread (EtherCAT), 须在同周期 gl10_publish_cycle 之后调用
// @Danger: 仅拷贝, NO BLOCKING / NO MALLOC。本周期未发布有效样本的站 valid=0。
void gl10_rt_snapshot(LimitSample_t *out, int count)
{
    for (int i = 0; i < count && i < PS_ECAT_TOPO_MAX; ++i)
        out[i] = (LimitSample_t){rt_valid[i] ? rt_word[i] : 0, rt_valid[i]};
}

// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
void gl10_snapshot(LimitSample_t *out, int count)
{
    /* Read time after the samples so a sample on the next millisecond boundary
     * is not intermittently classified as a future sample. */
    uint64_t values[PS_ECAT_TOPO_MAX];
    uint64_t epoch = atomic_load_explicit(&sample_epoch, memory_order_acquire);
    for (int i = 0; i < count && i < PS_ECAT_TOPO_MAX; ++i)
        values[i] = atomic_load_explicit(&samples[i], memory_order_acquire);
    struct timespec now;
    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0 ||
        epoch != atomic_load_explicit(&bus_epoch, memory_order_acquire)) {
        for (int i = 0; i < count && i < PS_ECAT_TOPO_MAX; ++i) out[i] = (LimitSample_t){0};
        return;
    }
    uint64_t ms = (uint64_t)now.tv_sec * 1000 + now.tv_nsec / 1000000;
    for (int i = 0; i < count && i < PS_ECAT_TOPO_MAX; ++i) {
        uint64_t packed = values[i];
        uint64_t stamp = packed >> 16;
        out[i] = (LimitSample_t){packed & 0xffff, stamp && stamp <= ms && ms-stamp <= 20};
    }
}

// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
static void show_bindings(int sid, uint16_t word)
{
    const MachineProfile_t *p = param_store_get();
    LimitSrcCfg_t cfg[AXIS_NUM][2] = {0};
    LimitSample_t input[PS_ECAT_TOPO_MAX] = {0};
    input[sid-1] = (LimitSample_t){word, 1};
    for (int i = 0; i < p->axis_count && i < AXIS_NUM; ++i) {
        for (int d = 0; d < 2; ++d) {
            if (!p->limit_src_cfg[i][d] || !limit_is_gl10(p->limit_src_input[i][d])) continue;
            cfg[i][d] = (LimitSrcCfg_t){p->limit_src_slave[i][d], p->limit_src_input[i][d],
                                        p->limit_src_level[i][d], 1, 0};
            LimitDiag_t diag;
            if (!limit_map_eval(cfg, input, PS_ECAT_TOPO_MAX, i, d, &diag))
                printf(" %s%c=%s", p->axis_order[i], d ? '-' : '+',
                       diag.result == LM_RES_TRIGGERED ? "TRIGGERED" :
                       diag.result == LM_RES_NOT_TRIGGERED ? "clear" : "UNKNOWN");
        }
    }
}

// @Context: Non-RealTime Background Thread
// @Safe: Math functions, blocking, and I/O are allowed.
int gl10_probe(const char *ifname)
{
    static ecx_contextt bus; /* dedicated process; never starts CNC or RPC */
    /* One group with exactly one slave. SOEM stores Ibits and Obits as uint16,
     * plus one mailbox status byte. */
    static uint8_t iomap[2 * 8192 + 16];
    if (param_store_load()) return 1;
    if (!ecx_init(&bus, ifname)) {
        fprintf(stderr, "[GL10] Cannot open EtherCAT interface %s\n", ifname);
        return 1;
    }
    int rc = 1, sid = 0;
    if (ecx_config_init(&bus) <= 0) goto done;
    for (int i = 1; i <= bus.slavecount; ++i) {
        ec_slavet *s = &bus.slavelist[i];
        printf("station=%d vendor=%08X product=%08X revision=%08X %s\n",
               i, s->eep_man, s->eep_id, s->eep_rev, s->name);
        if (!gl10_is_coupler(s)) continue;
        if (sid) { fprintf(stderr, "[GL10] multiple couplers; station selection required\n"); goto done; }
        sid = i;
    }
    if (!sid || sid > PS_ECAT_TOPO_MAX) { fprintf(stderr, "[GL10] no addressable coupler\n"); goto done; }
    bus.slavelist[sid].group = 1;
    /* Only this group is mapped. Start it at zero: vendored SOEM indexes
     * its mailbox status byte by absolute logical address. */
    bus.grouplist[1].logstartaddr = 0;
    int mapped = ecx_config_map_group(&bus, iomap, 1);
    if (mapped <= 0 || (size_t)mapped > sizeof(iomap) ||
        ecx_statecheck(&bus, sid, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE) != EC_STATE_SAFE_OP ||
        bus.slavelist[sid].state != EC_STATE_SAFE_OP) goto done;
    Gl10View view;
    if (resolve_view(&bus, sid, &view)) goto done;
    ec_groupt *group = &bus.grouplist[1];
    if (group->inputs != view.inputs || group->Ibytes != bus.slavelist[sid].Ibytes ||
        !group->Ibytes || group->Ibytes > EC_MAXLRWDATA ||
        group->inputsWKC != 1) goto done;
    /* 输入映像的刷新时机: 生产路径 (ecat_core) 只在 OP 下把 GL10 样本标为有效
     * (gl10_publish_cycle 的 valid 依赖 inOP)。实测该耦合器停在 SAFE_OP 时
     * FMMU 命中 (WKC=1) 但 SM3 恒 0, 模块输入不刷新 —— 升 OP 后才拿到真实电平。
     * 安全性: 只有本从站与 group 都没有输出过程数据 (Obytes=0) 才升 OP,
     * 无输出 = 升 OP 不会驱动任何现场负载; 否则保持 SAFE_OP。 */
    if (!group->Obytes && !bus.slavelist[sid].Obytes) {
        ecx_FPWRw(&bus.port, bus.slavelist[sid].configadr, ECT_REG_ALCTL,
                  htoes(EC_STATE_OPERATIONAL), EC_TIMEOUTRET3);
        if (ecx_statecheck(&bus, sid, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE) == EC_STATE_OPERATIONAL &&
            bus.slavelist[sid].state == EC_STATE_OPERATIONAL) {
            printf("[GL10] station=%d no output PDO -> OP: module inputs refreshed\n", sid);
        } else {
            fprintf(stderr, "[GL10] station=%d OP request rejected, inputs may stay 0\n", sid);
        }
    } else {
        printf("[GL10] station=%d has output PDO -> stay SAFE_OP (inputs may read 0)\n", sid);
    }
    unsigned previous = 0;
    for (int i = 0; i < 1200; ++i) {
        /* LRD is input-only. No process-output datagram or servo controlword.
         * 状态下限放宽到 SAFE_OP: 升 OP 后 st == EC_STATE_OP 也算正常。 */
        int st = ecx_statecheck(&bus, sid, EC_STATE_SAFE_OP, EC_TIMEOUTRET);
        if (st < EC_STATE_SAFE_OP || bus.slavelist[sid].state < EC_STATE_SAFE_OP ||
            ecx_LRD(&bus.port, group->logstartaddr + group->Obytes, group->Ibytes,
                    group->inputs, EC_TIMEOUTRET) != 1) {
            fprintf(stderr, "[GL10] UNKNOWN: state below SAFE-OP or input frame lost\n");
            goto done;
        }
        unsigned word = word_at(&view);
        if (!i || word != previous || i % 100 == 0) {
            printf("station=%d raw=%04X changed=%04X", sid, word, i ? word ^ previous : 0);
            printf(" CH1..16=");
            for (int ch = 0; ch < 16; ++ch) putchar('0' + ((word >> ch) & 1u));
            for (int ch = 0; ch < 16; ++ch)
                if (i && ((word ^ previous) & (1u << ch)))
                    printf(" CH%d=%u", ch+1, (word >> ch)&1u);
            /* 字节布局可再用 SDO 读同一对象交叉校验: PDO 与 SDO 一致 → 读路径无误,
             * 两者同时为 0 → 现场侧/模块未刷新。 */
            if (view.byte_layout) {
                unsigned b0 = 0, b1 = 0;
                if (!upload(&bus, sid, view.object, 1, 1, &b0) &&
                    !upload(&bus, sid, view.object, 2, 1, &b1))
                    printf(" sdo=%02X/%02X", b0, b1);
            }
            show_bindings(sid, word);
            puts("");
            fflush(stdout);
        }
        previous = word;
        osal_usleep(50000);
    }
    rc = 0;
done:
    if (rc) fprintf(stderr, "[GL10] diagnostic incomplete; inputs UNKNOWN\n");
    ecx_close(&bus);
    return rc;
}
