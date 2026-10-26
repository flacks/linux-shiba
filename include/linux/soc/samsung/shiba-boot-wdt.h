/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_SAMSUNG_SHIBA_BOOT_WDT_H
#define __LINUX_SOC_SAMSUNG_SHIBA_BOOT_WDT_H

#include <linux/types.h>

/* RAM stop-feeding cutoff after a verified feed, not hardware expiry. */
u64 shiba_boot_wdt_deadline_ns(void);

#endif
