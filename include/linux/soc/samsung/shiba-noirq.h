/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_SAMSUNG_SHIBA_NOIRQ_H
#define __LINUX_SOC_SAMSUNG_SHIBA_NOIRQ_H

#include <linux/types.h>

int shiba_tcpm_quiesce(bool hold);
int shiba_dpm_irqs(bool masked);

#endif
