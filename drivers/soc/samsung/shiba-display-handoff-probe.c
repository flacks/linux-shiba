// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only Shiba display handoff probe.
 *
 * The bootloader leaves the panel pipeline running. Record the scanout
 * address, geometry, format and trigger state inherited by Linux without
 * changing the display or reserving its framebuffer.
 */

#define pr_fmt(fmt) "shiba-display-probe: " fmt

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/timekeeping.h>

#define SHIBA_DPP0_BASE		0x19900000
#define SHIBA_DECON0_BASE	0x19470000
#define SHIBA_DPP0_SIZE		0x1000
#define SHIBA_DECON0_SIZE	0x6000

static const unsigned int shiba_dpp_offsets[] __initconst = {
	0x18, 0x40, 0x44, 0x48,
};

static const unsigned int shiba_decon_offsets[] __initconst = {
	0x20, 0x30,
};

struct shiba_display_region {
	const char *name;
	resource_size_t address;
	resource_size_t size;
	const unsigned int *offsets;
	unsigned int count;
	void __iomem *base;
};

static int __init shiba_display_resource(struct device_node *np,
					 const struct shiba_display_region *region)
{
	struct resource res;
	int ret;

	ret = of_address_to_resource(np, 0, &res);
	if (ret)
		return ret;
	if (resource_type(&res) != IORESOURCE_MEM || res.start != region->address ||
	    resource_size(&res) != region->size)
		return -EINVAL;
	return 0;
}

static int __init shiba_display_handoff_probe_init(void)
{
	struct shiba_display_region regions[] = {
		{ "dpp0", SHIBA_DPP0_BASE, SHIBA_DPP0_SIZE, shiba_dpp_offsets,
		  ARRAY_SIZE(shiba_dpp_offsets), NULL },
		{ "decon0", SHIBA_DECON0_BASE, SHIBA_DECON0_SIZE, shiba_decon_offsets,
		  ARRAY_SIZE(shiba_decon_offsets), NULL },
	};
	static const char * const paths[] = {
		"/drmdpp@19900000", "/drmdecon@19470000",
	};
	u32 values[ARRAY_SIZE(regions)][ARRAY_SIZE(shiba_dpp_offsets)];
	struct device_node *nodes[ARRAY_SIZE(regions)] = {};
	unsigned int i, j, sample;
	u64 uptime_ms;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	for (i = 0; i < ARRAY_SIZE(regions); i++) {
		nodes[i] = of_find_node_by_path(paths[i]);
		if (!nodes[i]) {
			ret = -ENODEV;
			goto cleanup;
		}
		ret = shiba_display_resource(nodes[i], &regions[i]);
		if (ret)
			goto cleanup;
	}
	for (i = 0; i < ARRAY_SIZE(regions); i++) {
		if (!request_mem_region(regions[i].address, regions[i].size,
					"shiba-display-probe")) {
			ret = -EBUSY;
			goto cleanup;
		}
		regions[i].base = ioremap(regions[i].address, regions[i].size);
		if (!regions[i].base) {
			release_mem_region(regions[i].address, regions[i].size);
			ret = -ENOMEM;
			goto cleanup;
		}
	}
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
	pr_info("complete; 2 samples, 6 registers; no display writes\n");
	ret = 0;
cleanup:
	for (i = 0; i < ARRAY_SIZE(regions); i++) {
		if (regions[i].base) {
			iounmap(regions[i].base);
			release_mem_region(regions[i].address, regions[i].size);
		}
	}
	for (i = 0; i < ARRAY_SIZE(nodes); i++)
		of_node_put(nodes[i]);
	if (ret)
		pr_warn("probe failed: %d; snapshot incomplete\n", ret);
	return ret;
}
late_initcall(shiba_display_handoff_probe_init);
