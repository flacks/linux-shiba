// SPDX-License-Identifier: GPL-2.0-only
/*
 * Temporary read-only observation of the clocks feeding Shiba HSI2C11.
 *
 * The stock clock provider is not supported yet. Capture the inherited PLL,
 * mux, divider and gate state before implementing clock ownership. No clock
 * is registered, enabled, disabled or reprogrammed by this diagnostic.
 *
 * Register allowlist: Google soc/gs 057ab18a9cc0e318538b419eafc565a7fbe1d320,
 * drivers/soc/google/cal-if/zuma/cmucal-sfr.c and cmucal-node.c. These are
 * configuration/status registers, not interrupt-clear or FIFO registers.
 */

#define pr_fmt(fmt) "shiba-cmu-snapshot: " fmt

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/timekeeping.h>

#define SHIBA_CMU_SIZE	0x8000
#define SHIBA_CMU_TOP	0x26040000
#define SHIBA_CMU_PERIC1	0x10c00000

static const unsigned int shiba_top_offsets[] __initconst = {
	0x014c, 0x0160,	/* SHARED0 PLL CON3/CON8 */
	0x01cc, 0x01e0,	/* SHARED2 PLL CON3/CON8 */
	0x020c, 0x0220,	/* SHARED3 PLL CON3/CON8 */
	0x024c, 0x0260,	/* SPARE PLL CON3/CON8 */
	0x10f4, 0x10f8,	/* PERIC1 IP/NOC source muxes */
	0x18ec, 0x18f0,	/* PERIC1 IP/NOC dividers */
	0x2118, 0x211c,	/* PERIC1 IP/NOC output gates */
};

static const unsigned int shiba_peric1_offsets[] __initconst = {
	0x0610, 0x0614,	/* NOC user mux CON0/CON1 */
	0x0640, 0x0644,	/* USI11 user mux CON0/CON1 */
	0x1810,		/* USI11 divider */
	0x2048, 0x204c,	/* USI11 IPCLK/PCLK gates */
	0x2094,		/* USI11 reset synchronizer clock gate */
	0x3040,		/* USI11 Q-channel control */
};

struct shiba_cmu_snapshot_region {
	const char *name;
	resource_size_t address;
	const unsigned int *offsets;
	unsigned int count;
	void __iomem *base;
};

static int __init shiba_cmu_snapshot_dt_gate(void)
{
	struct device_node *np;
	struct resource res;
	int ret = -EINVAL;

	np = of_find_node_by_path("/clock-controller@26040000");
	if (!np)
		return -ENODEV;
	if (!of_device_is_available(np) ||
	    !of_device_is_compatible(np, "samsung,zuma-clock"))
		goto put_node;
	ret = of_address_to_resource(np, 0, &res);
	if (ret)
		goto put_node;
	if (resource_type(&res) != IORESOURCE_MEM ||
	    res.start != SHIBA_CMU_TOP || resource_size(&res) != SHIBA_CMU_SIZE)
		ret = -EINVAL;
put_node:
	of_node_put(np);
	return ret;
}

static int __init shiba_peric1_clock_snapshot_init(void)
{
	struct shiba_cmu_snapshot_region regions[] = {
		{ "top", SHIBA_CMU_TOP, shiba_top_offsets,
		  ARRAY_SIZE(shiba_top_offsets), NULL },
		{ "peric1", SHIBA_CMU_PERIC1, shiba_peric1_offsets,
		  ARRAY_SIZE(shiba_peric1_offsets), NULL },
	};
	u32 values[ARRAY_SIZE(regions)][ARRAY_SIZE(shiba_top_offsets)];
	unsigned int i, j, sample;
	u64 uptime_ms;
	int ret;

	BUILD_BUG_ON(ARRAY_SIZE(shiba_peric1_offsets) >
		     ARRAY_SIZE(shiba_top_offsets));
	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	ret = shiba_cmu_snapshot_dt_gate();
	if (ret) {
		pr_warn("DT gate failed: %d; no clock reads\n", ret);
		return ret;
	}

	/* PERIC1 has no separate clock node in this stock DT; its base is fixed. */
	for (i = 0; i < ARRAY_SIZE(regions); i++) {
		if (!request_mem_region(regions[i].address, SHIBA_CMU_SIZE,
					"shiba-cmu-snapshot")) {
			ret = -EBUSY;
			goto unmap;
		}
		regions[i].base = ioremap(regions[i].address, SHIBA_CMU_SIZE);
		if (!regions[i].base) {
			release_mem_region(regions[i].address, SHIBA_CMU_SIZE);
			ret = -ENOMEM;
			goto unmap;
		}
	}

	/* Read both reserved regions before printing; snapshots are not atomic. */
	for (sample = 0; sample < 2; sample++) {
		if (sample)
			msleep(100);
		uptime_ms = ktime_to_ms(ktime_get_boottime());
		for (i = 0; i < ARRAY_SIZE(regions); i++)
			for (j = 0; j < regions[i].count; j++)
				values[i][j] = readl(regions[i].base +
						    regions[i].offsets[j]);
		for (i = 0; i < ARRAY_SIZE(regions); i++)
			for (j = 0; j < regions[i].count; j++)
				pr_info("sample=%u uptime_ms=%llu block=%s offset=%04x value=%08x\n",
					sample, uptime_ms, regions[i].name,
					regions[i].offsets[j], values[i][j]);
	}
	pr_info("complete; 2 samples, 23 registers; no clock or USI writes\n");

unmap:
	for (i = 0; i < ARRAY_SIZE(regions); i++) {
		if (regions[i].base) {
			iounmap(regions[i].base);
			release_mem_region(regions[i].address, SHIBA_CMU_SIZE);
		}
	}
	if (ret)
		pr_warn("resource gate failed: %d; no clock reads\n", ret);
	return ret;
}
device_initcall(shiba_peric1_clock_snapshot_init);
