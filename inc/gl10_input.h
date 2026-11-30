#ifndef GL10_INPUT_H
#define GL10_INPUT_H

#include "soem/soem.h"
#include "limit_map.h"

/* Commissioning for the GL10-RTU-ECTA with one GL10-1600END per coupler.
 * Discovery checks the attached module and the actual SM3 assignment. */
int gl10_probe(const char *ifname);
int gl10_is_coupler(const ec_slavet *slave);
int gl10_prepare_configured(ecx_contextt *bus);
void gl10_invalidate(void);
/* After bus recovery: re-check every configured station and resume publishing
 * only if all of them still present the verified layout. */
int gl10_revalidate(ecx_contextt *bus);
/* 1 = a GL10 station is configured and its samples are currently untrusted. */
int gl10_invalidated(void);
void gl10_publish_cycle(int valid, uint64_t monotonic_ms);
void gl10_snapshot(LimitSample_t *samples, int count);

#endif
