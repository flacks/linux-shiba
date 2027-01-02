/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_SAMSUNG_SHIBA_NOIRQ_H
#define __LINUX_SOC_SAMSUNG_SHIBA_NOIRQ_H

#include <linux/types.h>

int shiba_tcpm_quiesce(bool hold);
int shiba_dpm_irqs(bool masked);

#ifdef CONFIG_SHIBA_PHOSH_WIFI_UNPLUGGED_TEST
struct tcpm_port;
bool shiba_tcpm_unplugged_idle(struct tcpm_port *port);
#endif

#ifdef CONFIG_SHIBA_PHOSH_IDLE_LOOP_TEST
#ifdef CONFIG_SHIBA_PHOSH_TICK_TEST
#define SHIBA_TICK_CPUS 9
int shiba_arch_timer_counts(unsigned int *counts);
#endif
#ifdef CONFIG_SHIBA_PHOSH_DOMAIN_TEST
int shiba_pmu_domains(void);
#endif
#ifdef CONFIG_SHIBA_PHOSH_CORE_TEST
int shiba_pmu_core_status(u16 *first, u16 *second);
void shiba_core_observe(void);
#endif
#ifdef CONFIG_SHIBA_PHOSH_WFI_TEST
bool shiba_wfi_enter(void);
void shiba_wfi_exit(void);
void shiba_wfi_mark(bool enter);
#endif
#ifdef CONFIG_SHIBA_PHOSH_RATE_TEST
struct device;
enum shiba_rate_phase {
	SHIBA_RATE_BEFORE,
	SHIBA_RATE_ENTRY,
	SHIBA_RATE_TIMER,
	SHIBA_RATE_EXIT,
	SHIBA_RATE_AFTER,
	SHIBA_RATE_PHASES,
};

void shiba_rate_mark(enum shiba_rate_phase phase);
void shiba_rate_top(struct device *dev, void __iomem *base);
void shiba_rate_sram(struct device *dev, void __iomem *base);
#endif
#if defined(CONFIG_SHIBA_PHOSH_GPU_METER_TEST) || defined(CONFIG_SHIBA_PHOSH_MAIN_METER_TEST)
struct shiba_rail_sample {
	u64 elapsed_us;
	u32 count;
#ifdef CONFIG_SHIBA_PHOSH_MAIN_METER_TEST
	u64 mif, cpucl0, vdd_int, cpucl0_m;
#else
	u64 g3d, l2, aoc;
#endif
};

int shiba_rail_meter_start(void);
int shiba_rail_meter_stop(struct shiba_rail_sample *sample);
#endif
#ifdef CONFIG_SHIBA_PHOSH_MAIN_METER_TEST
struct platform_device;
void shiba_main_meter_attach(struct platform_device *pdev);
void shiba_main_meter_shutdown(struct platform_device *pdev);
#endif

struct shiba_idle_report {
	unsigned int fired_us, returned_us;
	bool entered, fallback;
#ifdef CONFIG_SHIBA_PHOSH_TICK_TEST
	bool tickless;
	unsigned int timer_irqs[SHIBA_TICK_CPUS];
#endif
#ifdef CONFIG_SHIBA_PHOSH_DOMAIN_TEST
	int domains_entry, domains_timer, domains_exit;
#endif
};

int shiba_dpm_idle_wait(struct shiba_idle_report *report);
#endif

#ifdef CONFIG_SHIBA_PHOSH_POWER_WAKE_TEST
#ifdef CONFIG_SHIBA_PHOSH_METER_LONG_TEST
int shiba_cl0_before_thaw(void);
/* The 18 s timer can round up by 512 ticks at 250 Hz. */
#define SHIBA_PHOSH_POWER_WAIT_MS 18000
#define SHIBA_PHOSH_POWER_MARGIN_MS 2500
#else
#define SHIBA_PHOSH_POWER_MARGIN_MS 500
#ifdef CONFIG_SHIBA_PHOSH_METER_TEST
#define SHIBA_PHOSH_POWER_WAIT_MS 10000
#else
#define SHIBA_PHOSH_POWER_WAIT_MS 7000
#endif
#endif
#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
bool shiba_phosh_power_requested(void);
#endif
int shiba_dpm_power_arm(void);
int shiba_dpm_power_disarm(void);
bool shiba_dpm_power_entered(void);
int shiba_dpm_power_wait(unsigned int irq, struct shiba_idle_report *report);
#endif

#endif
