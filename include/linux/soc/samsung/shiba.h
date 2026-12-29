/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_SAMSUNG_SHIBA_H
#define __LINUX_SOC_SAMSUNG_SHIBA_H

#include <linux/errno.h>
#include <linux/stddef.h>
#include <linux/types.h>

#ifdef CONFIG_SHIBA_RAM_KEY_WAKE
int shiba_ram_key_set_wake(unsigned int irq, bool on);
void shiba_ram_key_edge(unsigned int irq);
bool shiba_ram_key_resume(void);
#endif

#if defined(CONFIG_SHIBA_RAM_ACPM_READ) || defined(CONFIG_SHIBA_RAM_ACPM_MFD)
bool shiba_ram_acpm_ready(unsigned int step);
#endif

#ifdef CONFIG_SHIBA_RAM_TOUCH_PROVIDER
struct platform_device;
int shiba_ram_acpm_provider_probe(struct platform_device *pdev);
#endif

#ifdef CONFIG_SHIBA_RAM_TOUCH_POWER
bool shiba_ram_touch_update(unsigned int reg, unsigned int mask, unsigned int val);
#endif

#ifdef CONFIG_SHIBA_RAM_TOUCH_RELEASE
bool shiba_ram_touch_drive(int value);
#endif

#ifdef CONFIG_SHIBA_RAM_TOUCH_IDENTITY
struct spi_message;
bool shiba_ram_spi_message(struct spi_message *msg);
#endif

#ifdef CONFIG_SHIBA_RAM_TOUCH_INPUT
struct gpio_desc;
struct regulator;
bool shiba_ram_input_probe_ready(void);
bool shiba_ram_input_avdd_off(struct regulator *avdd);
int shiba_ram_input_begin(struct regulator *avdd, struct gpio_desc *reset, bool on);
void shiba_ram_input_abort(struct regulator *avdd, struct gpio_desc *reset);
int shiba_ram_input_check(struct regulator *avdd, struct gpio_desc *reset, bool on);
bool shiba_ram_input_ready(unsigned int step, bool on);
#endif

#ifdef CONFIG_SHIBA_RAM_WLAN_INTERLEAVE
bool shiba_ram_wakes_ready(unsigned int expected, bool preparing);
#elif defined(CONFIG_SHIBA_RAM_WLAN_RESTART)
bool shiba_ram_wakes_ready(void);
#endif

#ifdef CONFIG_SHIBA_RAM_USB_MANAGED
struct tcpm_port;
bool shiba_tcpm_sink_idle(struct tcpm_port *port);
#endif

#ifdef CONFIG_SHIBA_RAM_S2IDLE_TEST
bool shiba_ram_s2idle_active(void);
#else
static inline bool shiba_ram_s2idle_active(void)
{
	return false;
}
#endif

#ifdef CONFIG_SHIBA_STOCK_SIMPLEFB
void shiba_reserve_scanout(void);
bool shiba_scanout_matches(u32 address);
int shiba_register_scanout(void);
#endif

#ifdef CONFIG_SHIBA_RAM_DISPLAY
bool shiba_ram_scanout_ready(void);
int shiba_ram_display_blank(void);
int shiba_ram_display_restore(void);
#endif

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

struct device;
struct shiba_spi20_clock_trace;

#ifdef CONFIG_SHIBA_WLAN_PCIE_SNAPSHOT
struct shiba_wlan_top {
	u32 noc_mux, noc_div, noc_gate;
	u32 pcie_mux, pcie_div, pcie_gate;
};

int shiba_wlan_top_sample(struct shiba_wlan_top *sample);
#endif

#ifdef CONFIG_SHIBA_WLAN_PHY_TEST
struct gpio_desc;
struct gpio_desc *shiba_clkreq_claim(struct device *port, struct gpio_desc *perst,
				     struct gpio_desc *enable);
int shiba_clkreq_check(struct gpio_desc *clkreq, bool active);
int shiba_clkreq_switch(struct gpio_desc *clkreq, bool active);
#endif

struct shiba_spi20_top_snapshot {
	u32 mux, div, gate;
	u32 pll_con3, pll_con8;
	u32 oscillator;
};

#if defined(CONFIG_SHIBA_INHERITED_CLOCKS) && defined(CONFIG_SHIBA_SPI_ADAPTER)
int shiba_spi20_top_sample(struct shiba_spi20_top_snapshot *snapshot);
#else
static inline int shiba_spi20_top_sample(struct shiba_spi20_top_snapshot *snapshot)
{
	return -ENODEV;
}
#endif

enum shiba_spi20_clock_phase {
	SHIBA_SPI20_CLOCK_BEFORE,
	SHIBA_SPI20_CLOCK_START,
	SHIBA_SPI20_CLOCK_END,
};

#ifdef CONFIG_SHIBA_SPI_ADAPTER
struct shiba_spi20_clock_trace *shiba_spi20_clock_init(struct device *dev,
						      resource_size_t spi_base);
int shiba_spi20_clock_prepare(struct shiba_spi20_clock_trace *trace, struct device *dev);
int shiba_spi20_clock_restore(struct shiba_spi20_clock_trace *trace, struct device *dev);
void shiba_spi20_clock_sample(struct shiba_spi20_clock_trace *trace,
			      enum shiba_spi20_clock_phase phase);
void shiba_spi20_clock_report(struct shiba_spi20_clock_trace *trace,
			      struct device *dev, u32 mode, unsigned int len);
#else
static inline struct shiba_spi20_clock_trace *
shiba_spi20_clock_init(struct device *dev, resource_size_t spi_base)
{
	return NULL;
}

static inline int shiba_spi20_clock_prepare(struct shiba_spi20_clock_trace *trace,
					    struct device *dev)
{
	return -ENODEV;
}

static inline int shiba_spi20_clock_restore(struct shiba_spi20_clock_trace *trace,
					    struct device *dev)
{
	return 0;
}

static inline void shiba_spi20_clock_sample(struct shiba_spi20_clock_trace *trace,
					   enum shiba_spi20_clock_phase phase)
{
}

static inline void shiba_spi20_clock_report(struct shiba_spi20_clock_trace *trace,
					   struct device *dev, u32 mode, unsigned int len)
{
}
#endif

#endif
