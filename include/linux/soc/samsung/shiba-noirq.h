/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_SAMSUNG_SHIBA_NOIRQ_H
#define __LINUX_SOC_SAMSUNG_SHIBA_NOIRQ_H

#include <linux/types.h>

int shiba_tcpm_quiesce(bool hold);
int shiba_dpm_irqs(bool masked);

#ifdef CONFIG_SHIBA_PHOSH_IDLE_LOOP_TEST
struct shiba_idle_report {
	unsigned int fired_us, returned_us;
	bool entered, fallback;
};

int shiba_dpm_idle_wait(struct shiba_idle_report *report);
#endif

#endif
