/* Hardware overtravel: limit inputs -> synchronized stop -> motion lock -> reset -> retreat.
 * One state machine serves simulation and hardware; only the input adapter differs. */
#include "overtravel.h"
#include "global_def.h"
#include "sim_drive.h"
#include "axis_ctrl.h"
#include "gl10_input.h"
#include "event_logger.h"
#include "param_store.h"
#include <math.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    double origin[AXIS_NUM], step[AXIS_NUM], position[AXIS_NUM];
    int anchored, tick, stable_cycles, settle_wait;
    int32_t feedback[AXIS_NUM][MAX_SLAVES_PER_AXIS];
    unsigned active, unknown, trips, losses;
    double retreat_step;      /* units per cycle, accelerated the way JOG is */
} StopMotion;

/* RT alone owns motion. The input table and the per-axis stop rates are set before
 * RT starts. RPC and RT exchange only atomic requests and status. */
static StopMotion motion;
static unsigned protected_mask, gl10_stations, servo_stations;   /* station masks: bit = station-1 */
static int sim_adapter, ever_live, duration;      /* duration: RT-owned, set at the trip */
static double max_step[AXIS_NUM];
static double stop_cycles[AXIS_NUM];   /* cycles to stop from 1 unit/cycle at the axis max_dec */
static _Atomic unsigned int sim_words[PS_ECAT_TOPO_MAX];
static atomic_uint latched, retreat_allowed;
static atomic_int braking, retreat_command;
/* Reason code of the latest retreat attempt (OT_RETREAT_*), published to the HMI as
 * CNC.Overtravel.LastRetreatReason. Written only by overtravel_retreat_ex (non-RT). */
static atomic_int g_last_retreat_reason = OT_RETREAT_OK;
/* Console process only. RPC has its own stop command. Once expired a
 * delayed keyboard repeat must never restart the command. */
static atomic_int hold_ticks = -1;

// @Context: Non-RT console. Arm before requesting retreat, renew while held.
int overtravel_console_hold(int start)
{
    if(start) { atomic_store(&hold_ticks,150); return 1; }
    int left=atomic_load(&hold_ticks);
    while(left>0)
        if(atomic_compare_exchange_weak(&hold_ticks,&left,150)) return 1;
    return 0;
}
static atomic_uint alarm_state[AXIS_NUM][2];

// @Context: Non-RealTime Background Thread, one coherent record per direction.
unsigned overtravel_alarm_state(int axis, int dir)
{
    return atomic_load(&alarm_state[axis][dir]);
}

// @Context: 1ms Hard-RT Thread (EtherCAT)
// @Danger: no allocation or I/O. Only publish changes.
static void publish_alarm_state(void)
{
    unsigned allowed = atomic_load(&retreat_allowed);
    int retreat_ready = !motion.unknown && !atomic_load(&g_sys_alarm_state) && g_all_axis_op_ready;
    for (int a = 0; a < AXIS_NUM; ++a) {
        for (int d = 0; d < 2; ++d) {
            unsigned bit = 1u << (2*a + d);
            if (!(protected_mask & bit)) continue;
            unsigned state = (motion.trips & bit ? OT_TRIPPED : 0)
                           | (motion.losses & bit ? OT_LOST : 0)
                           | (motion.active & bit ? OT_ACTIVE : 0)
                           | (motion.unknown & bit ? OT_INVALID : 0)
                           | (overtravel_braking() ? OT_BRAKING : 0)
                           | (retreat_ready && allowed == bit && motion.active == bit ? OT_RETREAT : 0);
            if (atomic_load(&alarm_state[a][d]) != state) atomic_store(&alarm_state[a][d], state);
        }
    }
}

// @Context: 1ms Hard-RT Thread (EtherCAT)
// @Danger: one relaxed atomic load.
static inline int axis_enabled(int a)
{
    return (int)((atomic_load_explicit(&g_servo_ready_mask, memory_order_relaxed) >> a) & 1u);
}


int overtravel_enabled(void) { return protected_mask != 0; }
int overtravel_locked(void) { return atomic_load(&latched) != 0; }
int overtravel_braking(void) { return atomic_load(&braking); }
int overtravel_moving(void) { return overtravel_braking() || atomic_load(&retreat_command); }

// @Context: Non-RealTime Background Thread (SMC_InitAndStart, before the RT thread starts)
// @Safe: startup-only math and printing.
// simulation = 1: inputs are injected sim samples; 0: the GL10 run-time snapshot and
// the servo 0x60FD word. A stop is a linear deceleration that lasts as long as the
// slowest moving axis needs at its own max_dec (decided at the trip); stop_distance
// is only an upper bound on the worst case, i.e. a stop from max speed.
int overtravel_init(int simulation)
{
    const LimitSrcCfg_t (*cfg)[2] = *limit_map_runtime();
    protected_mask = gl10_stations = servo_stations = 0;
    sim_adapter = simulation;
    ever_live = 0;
    duration = 0;
    memset(&motion, 0, sizeof(motion));
    atomic_store(&latched, 0);
    atomic_store(&braking, 0);
    atomic_store(&retreat_allowed, 0);
    atomic_store(&retreat_command, 0);
    for (int s = 0; s < PS_ECAT_TOPO_MAX; ++s) atomic_store(&sim_words[s], 0);
    for (int a = 0; a < AXIS_NUM; ++a) {
        for (int d = 0; d < 2; ++d) atomic_store(&alarm_state[a][d], 0);
        max_step[a] = g_axis[a].max_speed * 0.001;
        for (int d = 0; d < 2; ++d) {
            const LimitSrcCfg_t *c = &cfg[a][d];
            if (!c->stop_distance) continue;
            /* A source station is a servo drive or a GL10 coupler, never both. */
            int servo = 0;
            for (int j = 0; j < AXIS_NUM; ++j)
                for (int k = 0; k < g_axis[j].slave_count; ++k)
                    if (c->slave == g_axis[j].slave_ids[k]) servo = 1;
            int gl10 = limit_is_gl10(c->input);
            if (!c->configured || !limit_map_bit((LimitInput_t)c->input) ||
                c->slave < 1 || c->slave > PS_ECAT_TOPO_MAX || servo == gl10 ||
                !g_axis[a].slave_count ||
                !isfinite(c->stop_distance) || c->stop_distance <= 0) {
                fprintf(stderr, "[overtravel] %s %s: limit source is incomplete, or station %d is not a %s\n",
                        g_axis[a].axis_name, d ? "negative" : "positive", c->slave,
                        gl10 ? "GL10 coupler" : "servo drive");
                return -1;
            }
            if (gl10) gl10_stations |= 1u << (c->slave-1);
            else servo_stations |= 1u << (c->slave-1);
            protected_mask |= 1u << (2*a + d);
        }
    }
    if (!protected_mask) return 0;

    /* Stopping from speed v at a linear deceleration max_dec takes v / max_dec.
     * The stop is not jerk limited on purpose: the planner's max_jerk is far too
     * gentle for an emergency and would dominate the stopping distance. */
    for (int a = 0; a < AXIS_NUM; ++a) {
        stop_cycles[a] = 0;
        if (!g_axis[a].slave_count) continue;
        double dec = g_axis[a].max_dec;
        if (!(max_step[a] > 0) || !isfinite(max_step[a]) || !(dec > 0) || !isfinite(dec)) {
            fprintf(stderr, "[overtravel] %s has no usable max_speed / max_dec\n", g_axis[a].axis_name);
            return -1;
        }
        stop_cycles[a] = 1e6 / dec;
    }

    /* trip() uses one duration, including axes without their own switches. */
    double group_ticks = 1;
    for (int a = 0; a < AXIS_NUM; ++a) {
        if (!g_axis[a].slave_count) continue;
        double ticks = ceil(max_step[a] * stop_cycles[a]);
        if (!(ticks >= 0 && ticks < INT_MAX)) {
            fprintf(stderr, "[overtravel] invalid stop duration for %s\n", g_axis[a].axis_name);
            return -1;
        }
        if (ticks > group_ticks) group_ticks = ticks;
    }

    /* stop_distance is an upper bound on the worst case: a stop from max speed,
     * plus the drive following-error allowance, plus the input detection latency. */
    for (int a = 0; a < AXIS_NUM; ++a) {
        for (int d = 0; d < 2; ++d) {
            if (!(protected_mask & (1u << (2*a + d)))) continue;
            double ppu = g_axis[a].pulse_per_unit;
            if (!(ppu > 0) || !isfinite(ppu)) {
                fprintf(stderr, "[overtravel] %s has no usable pulse_per_unit\n", g_axis[a].axis_name);
                return -1;
            }
            double travel = 0.5 * max_step[a] * group_ticks;
            double margin = (FOLLOW_ERR_MAX_PULSE + 1.0) / ppu;
            double latency = OT_DETECT_LATENCY_MS * max_step[a];
            if (!(travel + margin + latency <= cfg[a][d].stop_distance)) {
                fprintf(stderr, "[overtravel] %s %s: brake needs %.3f (travel %.3f + margin %.3f + latency %.3f) but stop_distance is %.3f\n",
                        g_axis[a].axis_name, d ? "negative" : "positive",
                        travel + margin + latency, travel, margin, latency, cfg[a][d].stop_distance);
                return -1;
            }
        }
    }
    printf("[overtravel] stop: synchronized linear deceleration at max_dec, protected directions=0x%X, inputs=%s\n",
           protected_mask, sim_adapter ? "simulation" : "GL10 + servo 0x60FD");
    for (int a = 0; a < AXIS_NUM; ++a)
        if (g_axis[a].slave_count)
            printf("[overtravel]   %s worst-case stop %.0f ms, travel %.3f\n",
                   g_axis[a].axis_name, group_ticks,
                   0.5 * max_step[a] * group_ticks);
    return 0;
}

// @Thread-Safety: one atomic word contains validity and all sixteen DI bits.
int overtravel_sim_input(int sid, int valid, uint32_t word)
{
    if (sid < 1 || sid > PS_ECAT_TOPO_MAX || !(gl10_stations & (1u << (sid-1)))) return -1;
    atomic_store(&sim_words[sid-1], (valid ? 0x10000u : 0) | (word & 0xffffu));
    return 0;
}

void overtravel_sim_snapshot(LimitSample_t *out, int count)
{
    for (int i = 0; i < count && i < PS_ECAT_TOPO_MAX; ++i) {
        unsigned w = atomic_load(&sim_words[i]);
        out[i] = (LimitSample_t){w & 0xffffu, (w >> 16) != 0};
    }
}

// @Context: 1ms Hard-RT Thread (EtherCAT)
// @Danger: NO BLOCKING, NO MATH.H, NO PRINTF, NO MALLOC.
static void trip(unsigned cause)
{
    unsigned old = atomic_fetch_or(&latched, cause);
    atomic_store(&retreat_allowed, 0);
    atomic_store(&retreat_command, 0);
    atomic_store(&g_sys_alarm_state, 1);
    g_parser_ctrl.abort_request = 1;
    g_interpolator.alarm_reset_request = 0;
    atomic_store(&g_interpolator.jog_active_req, 0);
    g_interpolator.jog_axis_idx = -1;
    /* MPG: 立即丢弃追目标规划器状态 — 位置控制权由本模块制动/回退接管,
     * 禁止 MPG 规划器再写 current_cmd_pos (与 JOG 清理同款, RT 内幂等)。 */
    g_interpolator.mpg_active        = 0;
    g_interpolator.mpg_axis_idx      = -1;
    g_interpolator.mpg_vel_n         = 0;
    g_interpolator.mpg_gate_latched  = 0;
    g_interpolator.mpg_clamp_latched = 0;
    if (g_interpolator.homing_state == 1 || g_interpolator.homing_state == 2)
        g_interpolator.homing_state = 4;
    atomic_store(&g_interpolator.homing_pending_req, 0);
    atomic_store(&g_interpolator.safe_lift_pending_req, 0);
    g_interpolator.safe_lift_state = 0;
    g_interpolator.is_moving = 0;
    g_interpolator.pause_request = 1;
    g_interpolator.hold_state = HOLD_PAUSED;
    g_interpolator.time_scale = 0;
    if (!old) {
        motion.tick = 0;
        motion.stable_cycles = 0;
        motion.settle_wait = 0;
        motion.retreat_step = 0;
        /* Common stop time: the longest time any moving axis needs at its own
         * max_dec. Every axis then stops together and none steeper than that. */
        int moving = 0;
        double cycles = 0;
        for (int a = 0; a < AXIS_NUM; ++a) {
            motion.origin[a] = motion.position[a];
            double v = motion.step[a];
            if (v < 0) v = -v;
            if (v > 0) {
                moving = 1;
                double t = v * stop_cycles[a];
                if (t > cycles) cycles = t;
            }
        }
        if (moving) {
            int ticks = (int)cycles;
            if (ticks < cycles) ++ticks;      /* ceil without libm */
            duration = ticks < 1 ? 1 : ticks;
        }
        atomic_store(&braking, moving);
    }
}

// @Context: 1ms Hard-RT Thread (EtherCAT), cycle head after the process data frame
// @Danger: NO BLOCKING, NO MATH.H, NO PRINTF, NO MALLOC.
// bus_live: this cycle's process data is trusted. The caller derives it with the
// same tolerance as the bus fault latch, so one lost frame does not read as a
// lost limit switch while the fault itself still locks the motion.
void overtravel_rt_inputs(int bus_live)
{
    if (!protected_mask) return;
    LimitSample_t sample[PS_ECAT_TOPO_MAX];
    memset(sample, 0, sizeof(sample));
    if (sim_adapter) {
        overtravel_sim_snapshot(sample, PS_ECAT_TOPO_MAX);
    } else {
        /* Before the first live frame no PDO has been exchanged, so no axis can move. */
        if (!bus_live && !ever_live) return;
        if (bus_live) ever_live = 1;
        gl10_rt_snapshot(sample, PS_ECAT_TOPO_MAX);
    }
    for (int s = 0; s < PS_ECAT_TOPO_MAX; ++s) {
        if (!(servo_stations & (1u << s))) continue;
        uint32_t w;
        int v = 0;
        if ((sim_adapter || bus_live) && axis_pdo_read_limit_input(s+1, &w, &v) == 0)
            sample[s] = (LimitSample_t){w, v};
    }
    const LimitSrcCfg_t (*cfg)[2] = *limit_map_runtime();
    unsigned active = 0, unknown = 0;
    for (int a = 0; a < AXIS_NUM; ++a) {
        for (int d = 0; d < 2; ++d) {
            unsigned bit = 1u << (2*a+d);
            if (!(protected_mask & bit)) continue;
            LimitDiag_t diag;
            if (limit_map_eval(cfg, sample, PS_ECAT_TOPO_MAX, a, d, &diag) ||
                diag.result == LM_RES_UNKNOWN) unknown |= bit;
            else if (diag.result == LM_RES_TRIGGERED) active |= bit;
        }
    }
    unsigned added = (active & ~motion.active) | (unknown & ~motion.unknown);
    motion.active = active;
    motion.unknown = unknown;
    if (added) {
        motion.trips |= active;
        motion.losses |= unknown;
        trip(added);
        if (added & active) EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x0060,
                             added & active, "hardware overtravel (axis/direction mask)");
        if (added & unknown) EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x0061,
                             added & unknown, "overtravel input unavailable (axis/direction mask)");
    }
}

// @Context: 1ms Hard-RT Thread (EtherCAT)
// @Danger: comparisons only. Outside the soft range only motion that stays outside is refused.
static int retreat_within_soft_limit(int axis, double next)
{
    if (!axis_sl_active(&g_axis[axis])) return 1;
    double lo = axis_lower(&g_axis[axis]), hi = axis_upper(&g_axis[axis]);
    if (next >= lo && next <= hi) return 1;
    double cur = motion.position[axis];
    if (cur > hi) return next < cur;
    if (cur < lo) return next > cur;
    return 0;
}

// @Context: 1ms Hard-RT Thread (EtherCAT), after every motion generator of the cycle
// @Danger: NO BLOCKING, NO MATH.H, NO PRINTF, NO MALLOC.
void overtravel_rt_output(void)
{
    if (!protected_mask) return;
    if (!motion.anchored) {
        /* The envelope guard measures g_interpolator.current_pos: anchor from it. */
        for (int a = 0; a < AXIS_NUM; ++a) motion.position[a] = g_interpolator.current_pos[a];
        motion.anchored = 1;
    }
    if (!overtravel_locked()) {
        /* Reject any oversized candidate BEFORE it becomes the next CSP setpoint.
         * This also covers overrides and non-planner motion generators. */
        for (int a = 0; a < AXIS_NUM; ++a) {
            double step = g_interpolator.current_pos[a] - motion.position[a];
            if (!(step <= max_step[a]+1e-10 && step >= -max_step[a]-1e-10)) {
                trip(protected_mask);
                EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x0062, a, "overtravel braking speed envelope exceeded");
                break;
            }
        }
    }
    if (!overtravel_locked()) {
        for (int a = 0; a < AXIS_NUM; ++a) {
            motion.step[a] = g_interpolator.current_pos[a] - motion.position[a];
            motion.position[a] = g_interpolator.current_pos[a];
        }
        return;
    }
    if (overtravel_braking()) {
        if (motion.tick < duration) ++motion.tick;
        double t = motion.tick / (double)duration;
        /* Linear deceleration: velocity 1-t, so the integral over T is T*(t-t^2/2)
         * and the travel is half the speed times the duration. */
        double travel = duration * (t - 0.5*t*t);
        for (int a = 0; a < AXIS_NUM; ++a) {
            /* An axis without its enable takes no part in the brake. It follows the
             * servo state machine's feedback anchor and drops its remaining travel,
             * so re-enabling it cannot jump towards a stale end point. */
            if (!axis_enabled(a)) {
                motion.origin[a] = motion.position[a] = g_axis[a].current_cmd_pos;
                motion.step[a] = 0;
            } else {
                motion.position[a] = motion.origin[a] + motion.step[a]*travel;
            }
        }
        if (motion.tick >= duration) {
            int stable = 1;
            for (int a = 0; a < AXIS_NUM; ++a) {
                for (int k = 0; k < g_axis[a].slave_count; ++k) {
                    int32_t pos = axis_pdo_read_pos(g_axis[a].slave_ids[k]);
                    int64_t diff = (int64_t)pos - motion.feedback[a][k];
                    if (diff > OT_SETTLE_TOL_PULSE || diff < -OT_SETTLE_TOL_PULSE) stable = 0;
                    motion.feedback[a][k] = pos;
                }
            }
            motion.stable_cycles = stable ? motion.stable_cycles + 1 : 0;
            /* Encoder noise must not keep the lock in the braking state forever. */
            if (motion.stable_cycles >= OT_SETTLE_STABLE_MS || ++motion.settle_wait >= OT_SETTLE_TIMEOUT_MS)
                atomic_store(&braking, 0);
        }
    } else {
        int cmd = atomic_load(&retreat_command);
        if(cmd && atomic_load(&hold_ticks)>=0 && atomic_fetch_sub(&hold_ticks,1)<=1){
            atomic_store(&hold_ticks,0);
            atomic_store(&retreat_command,0);
            cmd=0;
        }
        unsigned allowed = atomic_load(&retreat_allowed) & motion.active;
        if (cmd && !motion.unknown && !atomic_load(&g_sys_alarm_state) && g_all_axis_op_ready) {
            unsigned request = cmd > 0 ? cmd : -cmd;
            int axis = (request & 7u) - 1;
            int valid = axis >= 0 && axis < AXIS_NUM;
            unsigned from = valid ? 1u << (2*axis + (cmd > 0)) : 0;
            if (valid && allowed == from && motion.active == from) {
                /* Held request: retreat as long as the switch stays active. The step
                 * ramps like JOG so the drive never sees a velocity step. */
                double target = (request >> 3)*1e-9; /* microunits/s to units/cycle */
                double accel = g_axis[axis].max_acc / 1000000.0;
                double cur = motion.retreat_step;
                cur = (target - cur > accel) ? cur + accel : target;
                motion.retreat_step = cur;
                double next = motion.position[axis] + (cmd > 0 ? cur : -cur);
                if (retreat_within_soft_limit(axis, next)) motion.position[axis] = next;
            } else atomic_store(&retreat_command, 0);
        } else atomic_store(&retreat_command, 0);
        if (!atomic_load(&retreat_command)) motion.retreat_step = 0;
        for (int a = 0; a < AXIS_NUM; ++a)
            if (!axis_enabled(a)) motion.position[a] = g_axis[a].current_cmd_pos;
    }
    for (int a = 0; a < AXIS_NUM; ++a) {
        g_interpolator.current_pos[a] = motion.position[a];
        g_axis[a].current_cmd_pos = motion.position[a];
    }
    publish_alarm_state();
}

// @Context: 1ms Hard-RT Thread (EtherCAT), after the servo state machine has re-anchored
// a re-enabled axis to its actual position (case 3, cia_step_delay == 1).
// @Danger: assignments only. That anchor moves the command to the feedback position.
// Unlocked, it must re-anchor the envelope guard or it reports a false 0x0062; locked,
// the axis keeps the feedback position instead of a stale brake end point.
void overtravel_rt_reanchor(int axis)
{
    if (!protected_mask || axis < 0 || axis >= AXIS_NUM) return;
    if (overtravel_locked()) {
        motion.origin[axis] = motion.position[axis] = g_axis[axis].current_cmd_pos;
        motion.step[axis] = 0;
    } else if (!g_interpolator.is_moving) {
        motion.position[axis] = g_interpolator.current_pos[axis];
    }
}

// @Context: 1ms Hard-RT Thread (EtherCAT), after the normal alarm reset succeeds.
void overtravel_rt_reset(void)
{
    if (!protected_mask) return;
    if (!overtravel_locked()) {
        /* The alarm reset just re-synced the command to the drive position. */
        motion.anchored = 0;
        return;
    }
    if (overtravel_braking()) return;
    atomic_store(&retreat_command, 0);
    atomic_store(&retreat_allowed, motion.unknown ? 0 : motion.active);
    if (!motion.active && !motion.unknown) {
        memset(motion.step, 0, sizeof(motion.step));
        motion.anchored = 0;
        g_interpolator.pause_request = 0;
        motion.trips = motion.losses = 0;
        publish_alarm_state();
        atomic_store(&latched, 0);
    }
}

// @Context: Non-RealTime Background Thread
// @Thread-Safety: the retreat request is one atomic word, rechecked by RT every cycle.
int overtravel_retreat_ex(int axis, int direction, double speed, int *reason)
{
    int why = OT_RETREAT_OK;
    if (axis < 0 || axis >= AXIS_NUM) { why = OT_RETREAT_BAD_AXIS; goto reject; }
    if (direction != -1 && direction != 1) { why = OT_RETREAT_BAD_DIR; goto reject; }
    if (axis_needs_reference(&g_axis[axis])) { why = OT_RETREAT_NEED_REFERENCE; goto reject; }
    if (!overtravel_locked()) { why = OT_RETREAT_NOT_LOCKED; goto reject; }
    if (!g_all_axis_op_ready) { why = OT_RETREAT_SERVO_NOT_READY; goto reject; }
    unsigned from = 1u << (2*axis + (direction > 0));
    /* RT publishes the per-direction state: only the limit that is still active
     * may be retreated from. Once the switch is released the operator resets instead. */
    if (!(overtravel_alarm_state(axis, direction > 0) & OT_ACTIVE)) {
        why = OT_RETREAT_SWITCH_RELEASED; goto reject;
    }
    if (atomic_load(&retreat_allowed) != from) { why = OT_RETREAT_NOT_ALLOWED; goto reject; }
    if (atomic_load(&g_sys_alarm_state)) { why = OT_RETREAT_SYS_ALARM; goto reject; }
    if (overtravel_braking()) { why = OT_RETREAT_BRAKING; goto reject; }
    if (!(speed > 0) || !isfinite(speed)) { why = OT_RETREAT_BAD_SPEED; goto reject; }
    double rate = g_axis[axis].max_speed*OT_RETREAT_FRAC;
    if (rate > OT_RETREAT_RATE_CAP) rate = OT_RETREAT_RATE_CAP;
    if (speed < rate) rate = speed;
    int micros = (int)(rate*1e6);
    if (!micros) { why = OT_RETREAT_BAD_SPEED; goto reject; }
    int idle = 0;
    int request = direction*((micros << 3) | (axis+1));
    if (atomic_compare_exchange_strong(&retreat_command, &idle, request)) {
        atomic_store(&g_last_retreat_reason, OT_RETREAT_OK);
        if (reason) *reason = OT_RETREAT_OK;
        return 0;
    }
    /* 幂等续期 (2026-12-04): 同一轴/方向/速度的重复请求 = 心跳, 不改命令字, 视为成功。
     * 上位机 (OPC UA CNC.Overtravel.Retreat) 周期性重发以维持 hold_ticks, 失联即由 RT
     * 在 150 周期后自动撤销。参数不同的并发请求仍拒绝, 不会篡改正在进行的退限。 */
    if (atomic_load(&retreat_command) == request) {
        atomic_store(&g_last_retreat_reason, OT_RETREAT_OK);
        if (reason) *reason = OT_RETREAT_OK;
        return 0;
    }
    why = OT_RETREAT_CONFLICT;

reject:
    atomic_store(&g_last_retreat_reason, why);
    if (reason) *reason = why;
    return -1;
}

int overtravel_retreat(int axis, int direction, double speed)
{
    return overtravel_retreat_ex(axis, direction, speed, NULL);
}

int overtravel_last_retreat_reason(void)
{
    return atomic_load(&g_last_retreat_reason);
}

void overtravel_stop_retreat(void) { atomic_store(&retreat_command, 0); }
