// SPDX-License-Identifier: GPL-2.0-only
/* Translate the saved Shiba CL0 topology before OF platform population. */
#define pr_fmt(fmt) "shiba-watchdog-core: " fmt

#include <linux/init.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>

static struct of_changeset shiba_watchdog_changes;
static bool shiba_watchdog_cleanup_pending __initdata;

static int __init shiba_watchdog_resource(struct device_node *np,
					 u32 start, u32 size)
{
	struct resource r;

	if (of_property_count_u32_elems(np, "reg") != 3 ||
	    of_address_to_resource(np, 0, &r) ||
	    resource_type(&r) != IORESOURCE_MEM || r.start != start ||
	    resource_size(&r) != size)
		return -EINVAL;
	return 0;
}

static int __init shiba_watchdog_gate(struct device_node *wdt,
				     struct device_node *cl1,
				     struct device_node *clock,
				     struct device_node *pmu)
{
	struct device_node *nodes[] = { wdt, cl1, clock, pmu }, *np;
	struct of_phandle_args irq = {};
	u32 v, cells[4];
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(nodes); i++)
		if (!nodes[i] || nodes[i]->parent != of_root ||
		    !of_device_is_available(nodes[i]) ||
		    of_node_check_flag(nodes[i], OF_POPULATED))
			return -EINVAL;
	/* Without the USB handoff the RAM image still sees the stock PMU. */
	if (IS_ENABLED(CONFIG_SHIBA_RAM_S2IDLE_TEST) &&
	    !IS_ENABLED(CONFIG_SHIBA_USB_HANDOFF)) {
		if (!of_device_is_compatible(pmu, "samsung,gs101-pmu"))
			return -EINVAL;
	} else if (!of_device_is_compatible(pmu, "google,zuma-pmu") ||
		   of_device_is_compatible(pmu, "syscon")) {
		return -EINVAL;
	}
	if (!clock->phandle || !pmu->phandle ||
	    !of_device_is_compatible(wdt, "google,zuma-cl0-wdt") ||
	    !of_device_is_compatible(cl1, "google,zuma-cl1-wdt") ||
	    !of_device_is_compatible(clock, "samsung,zuma-clock") ||
	    of_property_read_u32(of_root, "#address-cells", &v) || v != 2 ||
	    of_property_read_u32(of_root, "#size-cells", &v) || v != 1 ||
	    of_property_read_u32(clock, "#clock-cells", &v) || v != 1 ||
	    shiba_watchdog_resource(wdt, 0x10060000, 0x100) ||
	    shiba_watchdog_resource(cl1, 0x10070000, 0x100) ||
	    shiba_watchdog_resource(clock, 0x26040000, 0x8000) ||
	    shiba_watchdog_resource(pmu, 0x15460000, 0x10000) ||
	    of_property_read_u32(wdt, "index", &v) || v ||
	    of_property_read_u32(cl1, "index", &v) || v != 1 ||
	    of_property_read_u32(wdt, "timeout-sec", &v) || v != 30 ||
	    of_property_read_u32(wdt, "samsung,syscon-phandle", &v) || v != pmu->phandle ||
	    of_property_read_bool(wdt, "samsung,cluster-index") ||
	    !of_property_read_bool(wdt, "enable-cl0-fiq") ||
	    of_property_read_bool(wdt, "use_multistage_wdt") ||
	    !of_property_read_bool(cl1, "use_multistage_wdt") ||
	    of_property_count_strings(wdt, "clock-names") != 2 ||
	    of_property_match_string(wdt, "clock-names", "rate_watchdog") != 0 ||
	    of_property_match_string(wdt, "clock-names", "gate_watchdog") != 1 ||
	    of_property_count_u32_elems(wdt, "clocks") != 4 ||
	    of_property_read_u32_array(wdt, "clocks", cells, 4) ||
	    cells[0] != clock->phandle || cells[1] != 1 ||
	    cells[2] != clock->phandle || cells[3] != 1253)
		return -EINVAL;
	ret = of_irq_parse_one(wdt, 0, &irq);
	if (ret)
		return ret;
	ret = !of_device_is_compatible(irq.np, "arm,gic-v3") ||
	      irq.args_count != 4 || irq.args[0] || irq.args[1] != 767 ||
	      irq.args[2] != 4 || irq.args[3] ? -EINVAL : 0;
	of_node_put(irq.np);
	if (ret)
		return ret;
	for_each_of_allnodes(np) {
		struct resource r;

		if (np == wdt || !of_device_is_available(np))
			continue;
		for (i = 0; !of_address_to_resource(np, i, &r); i++) {
			if (r.start <= 0x100600ff && r.end >= 0x10060000) {
				of_node_put(np);
				return -EBUSY;
			}
		}
	}
	return 0;
}

static int __init shiba_watchdog_remove(struct device_node *np, const char *name)
{
	struct property *p = of_find_property(np, name, NULL);

	return p ? of_changeset_remove_property(&shiba_watchdog_changes, np, p) : -EINVAL;
}

static int __init shiba_watchdog_core_init(void)
{
	static const char * const names[] = { "watchdog", "watchdog_src" };
	struct of_changeset *cs = &shiba_watchdog_changes;
	struct device_node *wdt, *cl1, *clock, *pmu;
	u32 clocks[4];
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	wdt = of_find_node_by_path("/watchdog_cl0@10060000");
	cl1 = of_find_node_by_path("/watchdog_cl1@10070000");
	clock = of_find_node_by_path("/clock-controller@26040000");
	pmu = of_find_node_by_path("/system-controller@15460000");
	ret = shiba_watchdog_gate(wdt, cl1, clock, pmu);
	if (ret)
		goto out;
	clocks[0] = clock->phandle;
	clocks[1] = 1253;
	clocks[2] = clock->phandle;
	clocks[3] = 1;
	of_changeset_init(cs);
	ret = of_changeset_update_prop_string(cs, wdt, "compatible", "google,zuma-wdt");
	if (!ret && IS_ENABLED(CONFIG_SHIBA_RAM_S2IDLE_TEST) &&
	    !IS_ENABLED(CONFIG_SHIBA_USB_HANDOFF))
		ret = of_changeset_update_prop_string(cs, pmu, "compatible", "google,zuma-pmu");
	if (!ret)
		ret = shiba_watchdog_remove(wdt, "clock-names");
	if (!ret)
		ret = of_changeset_add_prop_string_array(cs, wdt, "clock-names", names, 2);
	if (!ret)
		ret = shiba_watchdog_remove(wdt, "clocks");
	if (!ret)
		ret = of_changeset_add_prop_u32_array(cs, wdt, "clocks", clocks, 4);
	if (!ret)
		ret = shiba_watchdog_remove(wdt, "index");
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, wdt, "samsung,cluster-index", 0);
	if (!ret)
		ret = shiba_watchdog_remove(wdt, "enable-cl0-fiq");
	if (!ret)
		ret = shiba_watchdog_remove(wdt, "timeout-sec");
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, wdt, "timeout-sec", 60);
	if (ret) {
		shiba_watchdog_cleanup_pending = true;
		goto out;
	}
	/* Before driver_init() installs notifiers or platform population occurs. */
	ret = of_changeset_apply(cs);
	if (ret)
		panic("shiba-watchdog-core: DT apply failed: %d", ret);
	pr_info("CL0 topology installed; bus/source tuples transposed; CL1 unchanged; reset-only, no FIQ/multistage\n");
out:
	of_node_put(pmu);
	of_node_put(clock);
	of_node_put(cl1);
	of_node_put(wdt);
	if (ret)
		pr_err("topology refused: %d; inherited firmware timer remains authoritative\n", ret);
	return ret;
}
early_initcall(shiba_watchdog_core_init);

static int __init shiba_watchdog_core_cleanup(void)
{
	if (shiba_watchdog_cleanup_pending) {
		of_changeset_destroy(&shiba_watchdog_changes);
		shiba_watchdog_cleanup_pending = false;
	}
	return 0;
}
arch_initcall(shiba_watchdog_core_cleanup);
