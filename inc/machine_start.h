#pragma once
/* @Context: Non-RT startup, once before accepting commands. Starts servo control. */
/* Optional console approval runs after profile validation, before servo startup. */
int kernel_init_hw(const char *iface, int (*approve)(void));
