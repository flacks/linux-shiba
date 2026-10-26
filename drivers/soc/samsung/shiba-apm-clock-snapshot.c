// SPDX-License-Identifier: GPL-2.0-only
/*
 * Bounded CMU_APM control observation for Shiba mailbox clock bring-up.
 * Layout: Google soc/gs 057ab18a9cc0e318538b419eafc565a7fbe1d320.
 * The stock AP clock driver accesses this CMU through CAL's physical map,
 * not through its CMU_TOP DT resource. These are configuration observations,
 * not clock rates, power holds, coherent firmware state or a clock provider.
 */
#define pr_fmt(fmt) "shiba-apm-snapshot: " fmt

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/string.h>
#include <linux/timekeeping.h>

#define SHIBA_CMU_APM	0x15400000
#define SHIBA_CMU_SIZE	0x8000

static const u32 shiba_apm_offsets[] = {
	0x0800,	/* controller power-management and automatic clock-gating policy */
	0x1000,	/* FUNC mux: OSCCLK, FUNCSRC, PAD, OSCCLK */
	0x1004,	/* FUNCSRC mux: nominal PLL_ALV /2, /4, /16, /8 inputs */
	0x1808,	/* NOC divider, ratio field plus one */
	0x20d4,	/* FUNC gate */
	0x211c,	/* MAILBOX_APM_AP PCLK gate */
	0x30c8,	/* MAILBOX_APM_AP QCH control */
};

static int __init shiba_apm_dt_resource(const char *path, const char *compatible,
					resource_size_t start, resource_size_t size)
{
	struct device_node *np = of_find_node_by_path(path);
	struct resource res;
	int ret = -EINVAL;

	if (!np)
		return -ENODEV;
	if (!of_device_is_available(np) ||
	    !of_device_is_compatible(np, compatible))
		goto put;
	ret = of_address_to_resource(np, 0, &res);
	if (ret)
		goto put;
	if (resource_type(&res) != IORESOURCE_MEM ||
	    res.start != start || resource_size(&res) != size)
		ret = -EINVAL;
put:
	of_node_put(np);
	return ret;
}

static int __init shiba_apm_snapshot_init(void)
{
	u32 values[2][ARRAY_SIZE(shiba_apm_offsets)];
	u64 uptime_ms[2];
	void __iomem *base;
	unsigned int sample, i;
	bool changed;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	ret = shiba_apm_dt_resource("/clock-controller@26040000",
				    "samsung,zuma-clock", 0x26040000,
				    SHIBA_CMU_SIZE);
	if (!ret)
		ret = shiba_apm_dt_resource("/acpm_ipc", "google,gs-acpm-ipc",
					    0x15110000, 0x1000);
	if (ret) {
		pr_warn("stock resource identity unavailable: %d; no CMU mapped\n", ret);
		return ret;
	}
	if (!request_mem_region(SHIBA_CMU_APM, SHIBA_CMU_SIZE, "shiba-apm-snapshot"))
		return -EBUSY;
	base = ioremap(SHIBA_CMU_APM, SHIBA_CMU_SIZE);
	if (!base) {
		ret = -ENOMEM;
		goto release;
	}
	for (sample = 0; sample < 2; sample++) {
		if (sample)
			msleep(100);
		uptime_ms[sample] = ktime_to_ms(ktime_get_boottime());
		for (i = 0; i < ARRAY_SIZE(shiba_apm_offsets); i++)
			values[sample][i] = readl(base + shiba_apm_offsets[i]);
	}
	iounmap(base);
	release_mem_region(SHIBA_CMU_APM, SHIBA_CMU_SIZE);
	/* Keep serial-console latency outside both observations and the claim. */
	for (sample = 0; sample < 2; sample++) {
		pr_info("sample=%u uptime_ms=%llu registers=7\n", sample, uptime_ms[sample]);
		for (i = 0; i < ARRAY_SIZE(shiba_apm_offsets); i++)
			pr_info("sample=%u offset=%04x value=%08x\n",
				sample, shiba_apm_offsets[i], values[sample][i]);
	}
	changed = memcmp(values[0], values[1], sizeof(values[0])) != 0;
	pr_info("complete samples=2 changed=%u; configuration observation only\n", changed);
	return changed ? -EAGAIN : 0;
release:
	release_mem_region(SHIBA_CMU_APM, SHIBA_CMU_SIZE);
	return ret;
}
late_initcall(shiba_apm_snapshot_init);
