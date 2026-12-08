#pragma once
/* @Context: Non-RT startup, once before accepting commands. Starts servo control. */
/* Optional console approval runs after profile validation, before servo startup. */
int kernel_init_hw(const char *iface, int (*approve)(void));

/* 2026-12-07: 实机档案自助初始化 (--init-profile)。
 * 只枚举总线 (不使能伺服 / 不进 OP / 不起 RT), 把编译期默认 + 实测拓扑写成档案。
 * 解决死锁: 实机缺档案 → kernel_init_hw 拒启 → param_store 的"首次变更自动生成"
 * 永远触发不了。刻意不猜 轴↔站 映射 / PPU / 软限位 / [limit_src] —— 猜错会撞机。
 * @Context: Non-RealTime (独立工具进程, 不起 RT 线程)
 * @return 0=已落盘; 1=失败 (网卡打不开 / 枚举失败 / 无从站 / 档案损坏) */
int profile_init(const char *iface);
