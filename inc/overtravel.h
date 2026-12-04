#ifndef OVERTRAVEL_H
#define OVERTRAVEL_H
#include "limit_map.h"

/* Hardware overtravel: limit inputs -> synchronized stop -> motion lock -> reset -> retreat.
 * One state machine serves simulation and hardware; only the input adapter differs.
 * Positions/distances are mechanical axis units. Configuration is immutable
 * between startup and shutdown: the stop check is derived from it. */

/* Published per direction by RT for the OPC UA alarm list. Cause bits survive
 * input release until the same reset that actually releases the motion lock. */
enum { OT_TRIPPED = 1, OT_LOST = 2, OT_ACTIVE = 4, OT_INVALID = 8,
       OT_BRAKING = 16, OT_RETREAT = 32 };

/* Stop check and retreat parameters (axis units). */
#define OT_DETECT_LATENCY_MS   5      /* the switch is seen late by: DI filter + frame + cycle */
#define OT_SETTLE_TOL_PULSE    32     /* feedback jitter that still counts as standstill */
#define OT_SETTLE_STABLE_MS    5      /* consecutive still cycles after the profile ends */
#define OT_SETTLE_TIMEOUT_MS   500    /* stop waiting for standstill after this */
#define OT_RETREAT_FRAC        0.05   /* retreat rate <= max_speed * fraction ... */
#define OT_RETREAT_RATE_CAP    10.0   /* ... and <= this absolute rate */

unsigned overtravel_alarm_state(int axis, int dir);
int overtravel_init(int simulation);
int overtravel_enabled(void);
int overtravel_locked(void);
int overtravel_braking(void);
int overtravel_moving(void);
int overtravel_sim_input(int sid, int valid, uint32_t word);
void overtravel_sim_snapshot(LimitSample_t *out, int count);
void overtravel_rt_inputs(int bus_live);
void overtravel_rt_output(void);
void overtravel_rt_reanchor(int axis);
void overtravel_rt_reset(void);
int overtravel_retreat(int axis, int direction, double speed);
int overtravel_console_hold(int start);
void overtravel_stop_retreat(void);
#endif
