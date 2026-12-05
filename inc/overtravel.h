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

/* Retreat rejection reasons (2026-12-05): the HMI needs an actionable hint, not just
 * "controller refused". 0 = accepted (including the idempotent heartbeat renewal);
 * otherwise the FIRST condition that failed, in the order the checks are evaluated. */
enum {
    OT_RETREAT_OK              = 0,
    OT_RETREAT_BAD_AXIS        = 1,  /* axis index out of range */
    OT_RETREAT_BAD_DIR         = 2,  /* direction must be +1 / -1 */
    OT_RETREAT_NEED_REFERENCE  = 3,  /* axis has no reference yet */
    OT_RETREAT_NOT_LOCKED      = 4,  /* not in overtravel lock */
    OT_RETREAT_SERVO_NOT_READY = 5,  /* some configured axis is not servo-ready */
    OT_RETREAT_SWITCH_RELEASED = 6,  /* switch already released -> reset instead */
    OT_RETREAT_NOT_ALLOWED     = 7,  /* retreat not armed (run System.Reset first) */
    OT_RETREAT_SYS_ALARM       = 8,  /* system alarm still set */
    OT_RETREAT_BRAKING         = 9,  /* still braking */
    OT_RETREAT_BAD_SPEED       = 10, /* speed invalid (<=0, non-finite, or rounds to 0) */
    OT_RETREAT_CONFLICT        = 11  /* a different retreat request is already running */
};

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
/* Same contract, plus the rejection reason (may be NULL). Returns 0 on accept, -1 on
 * reject; *reason is always written when non-NULL. */
int overtravel_retreat_ex(int axis, int direction, double speed, int *reason);
/* Reason code of the most recent overtravel_retreat[_ex] call (OT_RETREAT_*).
 * Published as CNC.Overtravel.LastRetreatReason for the HMI. */
int overtravel_last_retreat_reason(void);
int overtravel_console_hold(int start);
void overtravel_stop_retreat(void);
#endif
