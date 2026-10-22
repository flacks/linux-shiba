// SPDX-License-Identifier: GPL-2.0-only
/*
 * Inherited Shiba HSI2C11/USI-v2 state before taking controller ownership.
 * Register layout: Google soc/gs 057ab18a9cc0e318538b419eafc565a7fbe1d320,
 * drivers/i2c/busses/i2c-exynos5.c and the stock USI syscon phandle/offset.
 * No FIFO data reads, register writes, clock enabling or DT changes.
 */

#define pr_fmt(fmt) "shiba-hsi2c-snapshot: " fmt

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/timekeeping.h>

#define SHIBA_HSI2C11_BASE	0x10cb0000
#define SHIBA_SYSREG_BASE	0x10c21000
#define SHIBA_REGION_SIZE	0x1000

static const unsigned int shiba_hsi2c_offsets[] __initconst = {
	0x00, 0x20, 0x24, 0x30,	/* CTL, INT_ENABLE/STATUS, FIFO_STATUS */
	0x40, 0x44, 0x48, 0x50,	/* CONF, AUTO_CONF, TIMEOUT, TRANS_STATUS */
	0x60, 0x64, 0x68,		/* TIMING_FS1/2/3 */
	0xc4, 0xc8,		/* USI_CON, USI_OPTION */
};

static const unsigned int shiba_sysreg_offsets[] __initconst = { 0x0c };

struct shiba_hsi2c_region {
	const char *name;
	resource_size_t address;
	const unsigned int *offsets;
	unsigned int count;
	void __iomem *base;
};

static int __init shiba_hsi2c_resource(struct device_node *np,
				       resource_size_t address)
{
	struct resource res;
	int ret;

	ret = of_address_to_resource(np, 0, &res);
	if (ret)
		return ret;
	if (resource_type(&res) != IORESOURCE_MEM || res.start != address ||
	    resource_size(&res) != SHIBA_REGION_SIZE)
		return -EINVAL;
	return 0;
}

static int __init shiba_hsi2c_dt_gate(struct device_node *np)
{
	static const char * const overlaps[] = {
		"/spi@10CB0000", "/serial@10CB0000",
	};
	struct device_node *other;
	u32 offset;
	unsigned int i;
	int ret;

	if (!of_device_is_available(np) ||
	    !of_device_is_compatible(np, "samsung,exynos5-hsi2c") ||
	    !of_property_read_bool(np, "samsung,usi-i2c-v2"))
		return -EINVAL;
	ret = shiba_hsi2c_resource(np, SHIBA_HSI2C11_BASE);
	if (ret)
		return ret;
	ret = of_property_read_u32(np, "samsung,usi-offset", &offset);
	if (ret || offset != 0x0c)
		return -EINVAL;
	other = of_parse_phandle(np, "samsung,usi-phandle", 0);
	if (!other)
		return -ENODEV;
	ret = of_device_is_available(other) && of_device_is_compatible(other, "syscon") ?
		shiba_hsi2c_resource(other, SHIBA_SYSREG_BASE) : -EINVAL;
	of_node_put(other);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(overlaps); i++) {
		other = of_find_node_by_path(overlaps[i]);
		if (!other)
			return -ENODEV;
		ret = of_device_is_available(other) ? -EBUSY : 0;
		of_node_put(other);
		if (ret)
			return ret;
	}
	return 0;
}

static int __init shiba_hsi2c11_snapshot_init(void)
{
	static const char * const names[] = { "ipclk_hsi2c", "gate_hsi2c_clk" };
	static const char * const providers[] = { "shiba-usi11-ipclk", "shiba-usi11-pclk" };
	struct shiba_hsi2c_region regions[] = {
		{ "hsi2c", SHIBA_HSI2C11_BASE, shiba_hsi2c_offsets,
		  ARRAY_SIZE(shiba_hsi2c_offsets), NULL },
		{ "sysreg", SHIBA_SYSREG_BASE, shiba_sysreg_offsets,
		  ARRAY_SIZE(shiba_sysreg_offsets), NULL },
	};
	u32 values[ARRAY_SIZE(regions)][ARRAY_SIZE(shiba_hsi2c_offsets)];
	struct clk *clocks[2] = {};
	struct device_node *np;
	unsigned int i, j, sample;
	u64 uptime_ms;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	np = of_find_node_by_path("/hsi2c@10CB0000");
	if (!np)
		return -ENODEV;
	ret = shiba_hsi2c_dt_gate(np);
	if (ret)
		goto cleanup;
	for (i = 0; i < ARRAY_SIZE(clocks); i++) {
		clocks[i] = of_clk_get_by_name(np, names[i]);
		if (IS_ERR(clocks[i])) {
			ret = PTR_ERR(clocks[i]);
			clocks[i] = NULL;
			goto cleanup;
		}
		/* Only the qualified read-only provider may supply this diagnostic. */
		if (strcmp(__clk_get_name(clocks[i]), providers[i])) {
			ret = -EINVAL;
			goto cleanup;
		}
	}
	for (i = 0; i < ARRAY_SIZE(regions); i++) {
		if (!request_mem_region(regions[i].address, SHIBA_REGION_SIZE,
					"shiba-hsi2c-snapshot")) {
			ret = -EBUSY;
			goto cleanup;
		}
		regions[i].base = ioremap(regions[i].address, SHIBA_REGION_SIZE);
		if (!regions[i].base) {
			release_mem_region(regions[i].address, SHIBA_REGION_SIZE);
			ret = -ENOMEM;
			goto cleanup;
		}
	}
	for (sample = 0; sample < 2; sample++) {
		if (sample)
			msleep(100);
		/* These callbacks validate inherited gates; they do not enable clocks. */
		if (clk_get_rate(clocks[0]) != 399360000 ||
		    clk_get_rate(clocks[1]) != 66624000) {
			ret = -EAGAIN;
			goto cleanup;
		}
		uptime_ms = ktime_to_ms(ktime_get_boottime());
		for (i = 0; i < ARRAY_SIZE(regions); i++)
			for (j = 0; j < regions[i].count; j++)
				values[i][j] = readl(regions[i].base + regions[i].offsets[j]);
		for (i = 0; i < ARRAY_SIZE(regions); i++)
			for (j = 0; j < regions[i].count; j++)
				pr_info("sample=%u uptime_ms=%llu block=%s offset=%04x value=%08x\n",
					sample, uptime_ms, regions[i].name,
					regions[i].offsets[j], values[i][j]);
	}
	pr_info("complete; 2 samples, 14 registers; no clock, USI or I2C writes\n");
cleanup:
	for (i = 0; i < ARRAY_SIZE(regions); i++) {
		if (regions[i].base) {
			iounmap(regions[i].base);
			release_mem_region(regions[i].address, SHIBA_REGION_SIZE);
		}
	}
	for (i = 0; i < ARRAY_SIZE(clocks); i++)
		clk_put(clocks[i]);
	of_node_put(np);
	if (ret)
		pr_warn("gate failed: %d; snapshot incomplete\n", ret);
	return ret;
}
late_initcall(shiba_hsi2c11_snapshot_init);
