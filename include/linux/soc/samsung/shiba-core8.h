/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_SAMSUNG_SHIBA_CORE8_H
#define __LINUX_SOC_SAMSUNG_SHIBA_CORE8_H

#include <linux/types.h>

#ifdef CONFIG_SHIBA_RAM_CORE8_TEST
struct cpumask;

struct shiba_core8_call {
	bool issued, direct;
	u32 pending;
};

bool shiba_core8_psci_ready(void);
int shiba_core8_psci_enter(struct shiba_core8_call *call);
bool shiba_core8_idle(void);
s64 shiba_core8_deadline(bool handed, int *owner);
int shiba_core8_timer_irq(void);
void shiba_core8_broadcast(const struct cpumask *mask);
int shiba_core8_run(void);
#endif

#endif /* __LINUX_SOC_SAMSUNG_SHIBA_CORE8_H */
