/* GL10 overtravel commissioning, exercised by the normal CNC simulation loop. */
#include "overtravel.h"
#include "global_def.h"
#include "sim_drive.h"
#include "event_logger.h"
#include "param_store.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    double origin[AXIS_NUM], step[AXIS_NUM], position[AXIS_NUM];
    int anchored, tick, stable_cycles;
    int32_t feedback[AXIS_NUM][MAX_SLAVES_PER_AXIS];
    unsigned active, unknown;
} StopMotion;

/* RT alone owns motion. The input table and duration are set before RT starts.
 * RPC and RT exchange only atomic requests and status. */
static StopMotion motion;
static unsigned protected_mask, sim_stations;
static double duration, max_step[AXIS_NUM];
static _Atomic unsigned int sim_words[PS_ECAT_TOPO_MAX];
static atomic_uint latched, retreat_allowed;
static atomic_int braking, retreat_command;
static int retreat_cycles;

int overtravel_enabled(void) { return protected_mask != 0; }
int overtravel_locked(void) { return atomic_load(&latched) != 0; }
int overtravel_braking(void) { return atomic_load(&braking); }
int overtravel_moving(void) { return overtravel_braking() || atomic_load(&retreat_command); }

// @Context: Non-RealTime Background Thread
// @Safe: startup before any PDO exchange.
int overtravel_init(int simulation)
{
    const LimitSrcCfg_t (*cfg)[2] = *limit_map_runtime();
    protected_mask = sim_stations = 0;
    duration = 0;
    memset(&motion, 0, sizeof(motion));
    atomic_store(&latched, 0);
    atomic_store(&braking, 0);
    atomic_store(&retreat_allowed, 0);
    atomic_store(&retreat_command, 0);
    retreat_cycles = 0;
    for (int s = 0; s < PS_ECAT_TOPO_MAX; ++s) atomic_store(&sim_words[s], 0);
    for (int a = 0; a < AXIS_NUM; ++a) {
        max_step[a] = g_axis[a].max_speed * 0.001;
        for (int d = 0; d < 2; ++d) {
            const LimitSrcCfg_t *c = &cfg[a][d];
            if (!c->stop_distance) continue;
            if (!simulation || !c->configured || !limit_is_gl10(c->input) ||
                c->slave < 1 || c->slave > PS_ECAT_TOPO_MAX || !g_axis[a].slave_count ||
                !isfinite(c->stop_distance) || c->stop_distance <= 0 ||
                !isfinite(max_step[a]) || max_step[a] <= 0) {
                fprintf(stderr, "[overtravel] invalid source or real interface requested with simulation stop_distance\n");
                return -1;
            }
            for (int j = 0; j < AXIS_NUM; ++j)
                for (int k = 0; k < g_axis[j].slave_count; ++k)
                    if (c->slave == g_axis[j].slave_ids[k]) {
                        fprintf(stderr, "[overtravel] simulated GL10 overlaps a servo station\n");
                        return -1;
                    }
            /* Integral of the braking velocity envelope is V*T/2. Round the
             * duration down to whole 1 ms samples to stay within the budget. */
            if (!(g_axis[a].pulse_per_unit > 0) || !isfinite(g_axis[a].pulse_per_unit)) return -1;
            /* Leave the configured drive following-error allowance plus one
             * quantization pulse between the command endpoint and the budget. */
            double margin = (FOLLOW_ERR_MAX_PULSE + 1.0) / g_axis[a].pulse_per_unit;
            double ticks = floor(2 * (c->stop_distance - margin) / max_step[a]);
            if (!isfinite(ticks) || ticks < 1 || ticks > 2147483646) return -1;
            if (!protected_mask || ticks < duration) duration = ticks;
            protected_mask |= 1u << (2*a + d);
            sim_stations |= 1u << (c->slave-1);
        }
    }
    if (!protected_mask) return 0;
    double seconds = duration * 0.001;
    for (int a = 0; a < AXIS_NUM; ++a) {
        if (!g_axis[a].slave_count) continue;
        double v = g_axis[a].max_speed;
        if (!isfinite(v) || v <= 0 || !(g_axis[a].max_dec >= 1.5*v/seconds) ||
            !(g_axis[a].max_jerk >= 6*v/(seconds*seconds))) {
            fprintf(stderr, "[overtravel] %s dynamics cannot meet requested group stopping distance\n",
                    g_axis[a].axis_name);
            return -1;
        }
    }
    printf("[overtravel] simulation group brake: %.0f cycles, protected directions=0x%X\n",
           duration, protected_mask);
    return 0;
}

// @Thread-Safety: one atomic word contains validity and all sixteen DI bits.
int overtravel_sim_input(int sid, int valid, uint32_t word)
{
    if (sid < 1 || sid > PS_ECAT_TOPO_MAX || !(sim_stations & (1u << (sid-1)))) return -1;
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
        int moving = 0;
        for (int a = 0; a < AXIS_NUM; ++a) {
            motion.origin[a] = motion.position[a];
            if (motion.step[a] != 0) moving = 1;
        }
        atomic_store(&braking, moving);
    }
}

// @Context: 1ms Hard-RT Thread (EtherCAT)
// @Danger: NO BLOCKING, NO MATH.H, NO PRINTF, NO MALLOC.
void overtravel_rt_inputs(void)
{
    if (!protected_mask) return;
    LimitSample_t sample[PS_ECAT_TOPO_MAX];
    overtravel_sim_snapshot(sample, PS_ECAT_TOPO_MAX);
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
        trip(added);
        if (added & active) EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x0060,
                             added & active, "hardware overtravel (axis/direction mask)");
        if (added & unknown) EventLogger_Push(SEVERITY_ALARM, SOURCE_DRIVE, 0x0061,
                             added & unknown, "overtravel input unavailable (axis/direction mask)");
    }
}

// @Context: 1ms Hard-RT Thread (EtherCAT)
// @Danger: NO BLOCKING, NO MATH.H, NO PRINTF, NO MALLOC.
void overtravel_rt_output(void)
{
    if (!protected_mask) return;
    if (!motion.anchored) {
        for (int a = 0; a < AXIS_NUM; ++a) motion.position[a] = g_axis[a].current_cmd_pos;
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
        double t = motion.tick / duration;
        /* Integral of 1-3t^2+2t^3, common to every mechanical axis. */
        double travel = duration * t * (1 - t*t + 0.5*t*t*t);
        for (int a = 0; a < AXIS_NUM; ++a)
            motion.position[a] = motion.origin[a] + motion.step[a]*travel;
        if (motion.tick >= duration) {
            int stable = 1;
            for (int a = 0; a < AXIS_NUM; ++a) {
                for (int k = 0; k < g_axis[a].slave_count; ++k) {
                    int32_t pos = sim_drive_get_pos(a, k);
                    if (pos != motion.feedback[a][k]) stable = 0;
                    motion.feedback[a][k] = pos;
                }
            }
            motion.stable_cycles = stable ? motion.stable_cycles + 1 : 0;
            if (motion.stable_cycles >= 5) atomic_store(&braking, 0);
        }
    } else {
        int cmd = atomic_load(&retreat_command);
        unsigned allowed = atomic_load(&retreat_allowed) & motion.active;
        if (cmd && !motion.unknown && !atomic_load(&g_sys_alarm_state) && g_all_axis_op_ready) {
            unsigned request = cmd > 0 ? cmd : -cmd;
            int axis = (request & 7u) - 1;
            unsigned from = 1u << (2*axis + (cmd > 0));
            if (allowed == from && motion.active == from && ++retreat_cycles <= 100) {
                double step = (request >> 3)*1e-9; /* microunits/s to units/cycle */
                double next = motion.position[axis] + (cmd > 0 ? step : -step);
                if (!g_axis[axis].enable_soft_limit ||
                    (next >= g_axis[axis].soft_limit_neg && next <= g_axis[axis].soft_limit_pos))
                    motion.position[axis] = next;
            } else atomic_store(&retreat_command, 0);
        } else atomic_store(&retreat_command, 0);
        if (!atomic_load(&retreat_command)) retreat_cycles = 0;
    }
    for (int a = 0; a < AXIS_NUM; ++a) {
        g_interpolator.current_pos[a] = motion.position[a];
        g_axis[a].current_cmd_pos = motion.position[a];
    }
}

// @Context: 1ms Hard-RT Thread (EtherCAT), after the normal alarm reset succeeds.
void overtravel_rt_reset(void)
{
    if (!overtravel_locked() || overtravel_braking()) return;
    atomic_store(&retreat_command, 0);
    atomic_store(&retreat_allowed, motion.unknown ? 0 : motion.active);
    if (!motion.active && !motion.unknown) {
        memset(motion.step, 0, sizeof(motion.step));
        motion.anchored = 0;
        g_interpolator.pause_request = 0;
        atomic_store(&latched, 0);
    }
}

// @Context: Non-RealTime Background Thread
// @Thread-Safety: bounded retreat request, rechecked by RT every cycle.
int overtravel_retreat(int axis, int direction, double speed)
{
    unsigned from = 1u << (2*axis + (direction > 0));
    if (atomic_load(&retreat_allowed) != from || atomic_load(&g_sys_alarm_state) ||
        overtravel_braking() || !(speed > 0) || !isfinite(speed)) return -1;
    double rate = g_axis[axis].max_speed*0.05;
    if (rate > 1.0) rate = 1.0;
    if (speed < rate) rate = speed;
    int micros = (int)(rate*1e6);
    if (!micros) return -1;
    int idle = 0;
    int request = direction*((micros << 3) | (axis+1));
    return atomic_compare_exchange_strong(&retreat_command, &idle, request) ? 0 : -1;
}

void overtravel_stop_retreat(void) { atomic_store(&retreat_command, 0); }
