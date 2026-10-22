// SPDX-License-Identifier: GPL-2.0-only
/*
 * Temporary, read-only observation of Shiba's inherited boot watchdogs.
 *
 * The normal watchdog driver cannot bind until the Zuma provider and binding
 * differences are resolved. Observe the firmware state before deciding how to
 * hand it over. This is not a watchdog driver and never writes registers.
 *
 * Register offsets and read semantics are from Google's s3c2410_wdt.c at
 * google-modules/soc/gs commit 057ab18a9cc0e318538b419eafc565a7fbe1d320.
 * In particular, do not read the write-only interrupt-clear register at 0x0c.
 */

#define pr_fmt(fmt) "shiba-wdt-snapshot: " fmt

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/timekeeping.h>

#define SHIBA_WTCON	0x00
#define SHIBA_WTDAT	0x04
#define SHIBA_WTCNT	0x08
#define SHIBA_WTMINCNT	0x10
#define SHIBA_WDT_SIZE	0x100

struct shiba_wdt_snapshot_target {
	const char *compatible;
	resource_size_t address;
	void __iomem *base;
};

static int __init shiba_wdt_snapshot_map(struct shiba_wdt_snapshot_target *target)
{
	struct device_node *np;
	struct resource res;
	int ret;

	np = of_find_compatible_node(NULL, NULL, target->compatible);
	if (!np)
		return -ENODEV;
	if (!of_device_is_available(np)) {
		ret = -ENODEV;
		goto put_node;
	}

	ret = of_address_to_resource(np, 0, &res);
	if (ret)
		goto put_node;
	if (resource_type(&res) != IORESOURCE_MEM ||
	    res.start != target->address || resource_size(&res) != SHIBA_WDT_SIZE) {
		ret = -EINVAL;
		goto put_node;
	}
	if (!request_mem_region(res.start, resource_size(&res),
				"shiba-wdt-snapshot")) {
		ret = -EBUSY;
		goto put_node;
	}

	target->base = ioremap(res.start, resource_size(&res));
	if (!target->base) {
		release_mem_region(res.start, resource_size(&res));
		ret = -ENOMEM;
	}

put_node:
	of_node_put(np);
	return ret;
}

static void __init shiba_wdt_snapshot_read(void __iomem *base,
					   unsigned int cluster, unsigned int sample)
{
	u64 uptime_ms = ktime_to_ms(ktime_get_boottime());
	u32 control = readl(base + SHIBA_WTCON);
	u32 reload = readl(base + SHIBA_WTDAT);
	u32 count = readl(base + SHIBA_WTCNT);
	u32 window = readl(base + SHIBA_WTMINCNT);

	pr_info("cl%u sample=%u uptime_ms=%llu wtcon=%08x wtdat=%08x wtcnt=%08x wtmincnt=%08x\n",
		cluster, sample, uptime_ms, control, reload, count, window);
}

static int __init shiba_boot_wdt_diagnostics_init(void)
{
	struct shiba_wdt_snapshot_target targets[] = {
		{ .compatible = "google,zuma-cl0-wdt", .address = 0x10060000 },
		{ .compatible = "google,zuma-cl1-wdt", .address = 0x10070000 },
	};
	unsigned int i, sample;
	int ret = 0;

	/* This diagnostic intentionally targets only the measured stock Shiba DT. */
	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;

	/* Validate and reserve both regions before issuing any MMIO reads. */
	for (i = 0; i < ARRAY_SIZE(targets); i++) {
		ret = shiba_wdt_snapshot_map(&targets[i]);
		if (ret) {
			pr_warn("cl%u resource gate failed: %d; no snapshots taken\n",
				i, ret);
			goto unmap;
		}
	}

	for (sample = 0; sample < 2; sample++) {
		if (sample)
			msleep(100);
		for (i = 0; i < ARRAY_SIZE(targets); i++)
			shiba_wdt_snapshot_read(targets[i].base, i, sample);
	}
	pr_info("complete; no watchdog, PMU or clock writes performed\n");

unmap:
	for (i = 0; i < ARRAY_SIZE(targets); i++) {
		if (targets[i].base) {
			iounmap(targets[i].base);
			release_mem_region(targets[i].address, SHIBA_WDT_SIZE);
		}
	}
	return ret;
}
device_initcall(shiba_boot_wdt_diagnostics_init);
