/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_SAMSUNG_SHIBA_H
#define __LINUX_SOC_SAMSUNG_SHIBA_H

#include <linux/types.h>

#ifdef CONFIG_SHIBA_HSI0_CLOCK_SNAPSHOT
int shiba_hsi0_clock_snapshot(void __iomem *top);
#else
static inline int shiba_hsi0_clock_snapshot(void __iomem *top)
{
	return 0;
}
#endif

#ifdef CONFIG_SHIBA_HSI2C11_ADAPTER
bool shiba_hsi2c11_adapter_ready(void);
#else
static inline bool shiba_hsi2c11_adapter_ready(void)
{
	return false;
}
#endif

#ifdef CONFIG_SHIBA_SPI_ADAPTER
bool shiba_spi20_adapter_ready(void);
#else
static inline bool shiba_spi20_adapter_ready(void)
{
	return false;
}
#endif


#endif
