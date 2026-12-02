#ifndef OVERTRAVEL_H
#define OVERTRAVEL_H
#include "limit_map.h"

/* Simulation commissioning. Positions/distances are mechanical axis units.
 * Configuration is immutable between startup and shutdown. */
int overtravel_init(int simulation);
int overtravel_enabled(void);
int overtravel_locked(void);
int overtravel_braking(void);
int overtravel_moving(void);
int overtravel_sim_input(int sid, int valid, uint32_t word);
void overtravel_sim_snapshot(LimitSample_t *out, int count);
void overtravel_rt_inputs(void);
void overtravel_rt_output(void);
void overtravel_rt_reset(void);
int overtravel_retreat(int axis, int direction, double speed);
void overtravel_stop_retreat(void);
#endif
