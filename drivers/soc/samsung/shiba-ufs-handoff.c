// SPDX-License-Identifier: GPL-2.0-only
/* Read-only UFS topology on the bootloader-fixed Shiba tree; RAM changes only. */
#define pr_fmt(fmt) "shiba-ufs-handoff: " fmt

#include <linux/err.h>
#include <linux/init.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>

static struct of_changeset shiba_ufs_changes;
static bool shiba_ufs_cleanup_pending __initdata;

struct shiba_ufs_nodes {
	struct device_node *old, *pmu, *gic, *sysreg, *vcc;
	struct device_node *hsi2, *peric0, *gpp0, *rst, *ref;
};

static int __init shiba_ufs_resource(struct device_node *np, int index,
				     u32 start, u32 size)
{
	struct resource r;

	if (of_address_to_resource(np, index, &r) ||
	    resource_type(&r) != IORESOURCE_MEM || r.start != start ||
	    resource_size(&r) != size)
		return -EINVAL;
	return 0;
}

static int __init shiba_ufs_gate(const struct shiba_ufs_nodes *n)
{
	static const u32 addresses[] = {
		0x13200000, 0x13201100, 0x13280000,
		0x132a0000, 0x13204000, 0x13208000,
	};
	static const u32 sizes[] = { 0x200, 0x2000, 0x8000, 0xa014, 0x4000, 0x804 };
	struct device_node *nodes[] = {
		n->old, n->pmu, n->gic, n->sysreg, n->vcc,
		n->hsi2, n->peric0, n->gpp0, n->rst, n->ref,
	};
	const char *s;
	u32 v, cells[4];
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(nodes); i++)
		if (!nodes[i] || !nodes[i]->phandle ||
		    !of_device_is_available(nodes[i]) ||
		    (nodes[i] != n->gic && of_node_check_flag(nodes[i], OF_POPULATED)))
			return -EINVAL;
	if (!of_device_is_compatible(n->old, "samsung,exynos-ufs") ||
	    !of_device_is_compatible(n->pmu, "google,zuma-pmu") ||
	    of_device_is_compatible(n->pmu, "syscon") ||
	    !of_device_is_compatible(n->gic, "arm,gic-v3") ||
	    !of_device_is_compatible(n->sysreg, "google,zuma-sysreg-ufs") ||
	    !of_device_is_compatible(n->sysreg, "syscon") ||
	    !of_device_is_compatible(n->vcc, "regulator-fixed") ||
	    !of_device_is_compatible(n->hsi2, "google,zuma-pinctrl") ||
	    !of_device_is_compatible(n->peric0, "google,zuma-pinctrl") ||
	    n->old->parent != of_root || n->gpp0->parent != n->peric0 ||
	    n->rst->parent != n->hsi2 || n->ref->parent != n->hsi2)
		return -EINVAL;
	if (of_property_read_u32(of_root, "#address-cells", &v) || v != 2 ||
	    of_property_read_u32(of_root, "#size-cells", &v) || v != 1 ||
	    of_property_read_u32(n->gic, "#interrupt-cells", &v) || v != 4 ||
	    of_property_count_u32_elems(n->old, "reg") != 18 ||
	    shiba_ufs_resource(n->pmu, 0, 0x15460000, 0x10000) ||
	    shiba_ufs_resource(n->sysreg, 0, 0x13020000, 0x1000) ||
	    shiba_ufs_resource(n->hsi2, 0, 0x13060000, 0x1000) ||
	    shiba_ufs_resource(n->peric0, 0, 0x10840000, 0x1000))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(addresses); i++)
		if (shiba_ufs_resource(n->old, i, addresses[i], sizes[i]))
			return -EINVAL;
	if (of_property_count_u32_elems(n->old, "interrupts") != 4 ||
	    of_property_read_u32_array(n->old, "interrupts", cells, 4) ||
	    cells[0] || cells[1] != 466 || cells[2] != 4 || cells[3] ||
	    of_property_count_u32_elems(n->old, "pinctrl-0") != 2 ||
	    of_property_read_u32_array(n->old, "pinctrl-0", cells, 2) ||
	    cells[0] != n->rst->phandle || cells[1] != n->ref->phandle ||
	    of_property_read_u32(n->old, "vcc-supply", &v) || v != n->vcc->phandle ||
	    !of_property_read_bool(n->old, "dma-coherent") ||
	    of_property_read_string(n->vcc, "regulator-name", &s) || strcmp(s, "ufs-vcc") ||
	    of_property_count_u32_elems(n->vcc, "gpio") != 3 ||
	    of_property_read_u32_array(n->vcc, "gpio", cells, 3) ||
	    cells[0] != n->gpp0->phandle || cells[1] != 1 || cells[2] ||
	    !of_property_read_bool(n->vcc, "enable-active-high"))
		return -EINVAL;
	for (i = 0; i < 2; i++) {
		struct device_node *pin = i ? n->ref : n->rst;

		if (of_property_read_string(pin, "samsung,pins", &s) ||
		    strcmp(s, i ? "gph5-0" : "gph5-1") ||
		    of_property_read_u32(pin, "samsung,pin-function", &v) || v != 2)
			return -EINVAL;
	}
	return 0;
}

/* ATTACH caches phandles: install them while a node is still detached. */
static int __init shiba_ufs_phandle(struct device_node *np, u32 handle)
{
	struct property *p;
	__be32 value = cpu_to_be32(handle);
	int ret;

	p = kzalloc_obj(*p);
	if (!p)
		return -ENOMEM;
	p->name = kstrdup("phandle", GFP_KERNEL);
	p->value = kmemdup(&value, sizeof(value), GFP_KERNEL);
	p->length = sizeof(value);
	if (!p->name || !p->value) {
		ret = -ENOMEM;
		goto free;
	}
	ret = of_add_property(np, p);
	if (!ret)
		return 0;
free:
	kfree(p->value);
	kfree(p->name);
	kfree(p);
	return ret;
}

static int __init shiba_ufs_clock(struct device_node *bus, const char *path,
				  const char *name, u32 handle, u32 rate)
{
	struct of_changeset *cs = &shiba_ufs_changes;
	struct device_node *np;
	int ret;

	np = of_changeset_create_node(cs, bus, path);
	if (!np)
		return -ENOMEM;
	ret = shiba_ufs_phandle(np, handle);
	if (!ret)
		ret = of_changeset_add_prop_string(cs, np, "compatible", "fixed-clock");
	if (!ret)
		ret = of_changeset_add_prop_string(cs, np, "clock-output-names", name);
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, np, "#clock-cells", 0);
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, np, "clock-frequency", rate);
	of_node_put(np);
	return ret;
}

static int __init shiba_ufs_add(const struct shiba_ufs_nodes *n, u32 first)
{
	static const char * const names[] = { "hci", "vs_hci", "unipro", "ufsp" };
	static const char * const clocks[] = {
		"core_clk", "sclk_unipro_main", "fmp", "aclk", "pclk", "sysreg",
	};
	const u32 clock_handles[] = { first + 1, first, first + 1,
				      first + 1, first + 1, first + 1 };
	const u32 host_regs[] = {
		0, 0x13200000, 0x200, 0, 0x13201100, 0x2000,
		0, 0x13280000, 0x8000, 0, 0x132a0000, 0xa014,
	};
	struct of_changeset *cs = &shiba_ufs_changes;
	struct device_node *bus = NULL, *phy = NULL, *host = NULL;
	int ret = -ENOMEM;

	bus = of_changeset_create_node(cs, of_root, "/shiba-ufs-handoff");
	if (!bus)
		goto out;
	ret = of_changeset_add_prop_string(cs, bus, "compatible", "simple-bus");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, bus, "#address-cells", 2);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, bus, "#size-cells", 1);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_bool(cs, bus, "ranges");
	if (ret)
		goto out;
	/* Nominal firmware rates, not CMU ownership or measured gate support. */
	ret = shiba_ufs_clock(bus, "/shiba-ufs-handoff/clock-unipro",
			     "shiba-ufs-nominal-unipro", first, 178000000);
	if (ret)
		goto out;
	ret = shiba_ufs_clock(bus, "/shiba-ufs-handoff/clock-core",
			     "shiba-ufs-nominal-core", first + 1, 267000000);
	if (ret)
		goto out;
	ret = shiba_ufs_clock(bus, "/shiba-ufs-handoff/clock-ref",
			     "shiba-ufs-nominal-ref", first + 2, 38400000);
	if (ret)
		goto out;
	phy = of_changeset_create_node(cs, bus, "/shiba-ufs-handoff/phy@13204000");
	if (!phy) {
		ret = -ENOMEM;
		goto out;
	}
	ret = shiba_ufs_phandle(phy, first + 3);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, phy, "compatible", "google,zumapro-ufs-phy");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, phy, "reg",
					      (u32[]){ 0, 0x13204000, 0x4000 }, 3);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, phy, "reg-names", "phy-pma");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, phy, "#phy-cells", 0);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, phy, "samsung,pmu-syscon", n->pmu->phandle);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, phy, "clocks", first + 2);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, phy, "clock-names", "ref_clk");
	if (ret)
		goto out;
	host = of_changeset_create_node(cs, bus, "/shiba-ufs-handoff/ufs@13200000");
	if (!host) {
		ret = -ENOMEM;
		goto out;
	}
	ret = of_changeset_add_prop_string(cs, host, "compatible", "google,zumapro-ufs");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, host, "reg", host_regs, ARRAY_SIZE(host_regs));
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string_array(cs, host, "reg-names", names, ARRAY_SIZE(names));
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, host, "interrupt-parent", n->gic->phandle);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, host, "interrupts", (u32[]){ 0, 466, 4, 0 }, 4);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, host, "clocks",
					      clock_handles, ARRAY_SIZE(clock_handles));
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string_array(cs, host, "clock-names",
						 clocks, ARRAY_SIZE(clocks));
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, host, "freq-table-hz", (u32[12]) { 0 }, 12);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_bool(cs, host, "dma-coherent");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, host, "phys", first + 3);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, host, "phy-names", "ufs-phy");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, host, "pinctrl-0",
					      (u32[]){ n->rst->phandle, n->ref->phandle }, 2);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, host, "pinctrl-names", "default");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, host, "vcc-supply", n->vcc->phandle);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, host, "samsung,sysreg",
					      (u32[]){ n->sysreg->phandle, 0x710 }, 2);
	if (ret)
		goto out;
out:
	of_node_put(host);
	of_node_put(phy);
	of_node_put(bus);
	return ret;
}

static int __init shiba_ufs_handoff_init(void)
{
	struct shiba_ufs_nodes n;
	struct device_node *np;
	u32 max_handle = 0;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	np = of_find_node_by_path("/shiba-ufs-handoff");
	if (np)
		panic("shiba-ufs-handoff: pre-existing experiment subtree: %pOF", np);
	n.old = of_find_node_by_path("/ufs@13200000");
	n.pmu = of_find_node_by_path("/system-controller@15460000");
	n.gic = of_find_node_by_path("/interrupt-controller@10400000");
	n.sysreg = of_find_node_by_path("/sysreg_ufs@13020000");
	n.vcc = of_find_node_by_path("/fixedregulator@0");
	n.hsi2 = of_find_node_by_path("/pinctrl@13060000");
	n.peric0 = of_find_node_by_path("/pinctrl@10840000");
	n.gpp0 = of_find_node_by_path("/pinctrl@10840000/gpp0");
	n.rst = of_find_node_by_path("/pinctrl@13060000/ufs-rst-n");
	n.ref = of_find_node_by_path("/pinctrl@13060000/ufs-refclk-out");
	ret = shiba_ufs_gate(&n);
	if (ret)
		panic("shiba-ufs-handoff: unsafe stock topology: %d", ret);
	for_each_of_allnodes(np) {
		struct resource r;
		unsigned int i;

		max_handle = max(max_handle, np->phandle);
		if (!of_device_is_available(np) || np == n.old)
			continue;
		/* Enabling fixed.c must not switch an unrelated GPIO supply. */
		if (np != n.vcc && of_device_is_compatible(np, "regulator-fixed") &&
		    (of_find_property(np, "gpio", NULL) ||
		     of_find_property(np, "gpios", NULL) ||
		     of_find_property(np, "enable-gpios", NULL))) {
			panic("shiba-ufs-handoff: unrelated GPIO fixed regulator: %pOF", np);
		}
		for (i = 0; !of_address_to_resource(np, i, &r); i++)
			if ((r.start <= 0x132001ff && r.end >= 0x13200000) ||
			    (r.start <= 0x132030ff && r.end >= 0x13201100) ||
			    (r.start <= 0x13207fff && r.end >= 0x13204000) ||
			    (r.start <= 0x13287fff && r.end >= 0x13280000) ||
			    (r.start <= 0x132aa013 && r.end >= 0x132a0000)) {
				panic("shiba-ufs-handoff: conflicting UFS resource: %pOF", np);
			}
	}
	if (max_handle > U32_MAX - 5) {
		ret = -EOVERFLOW;
		goto out;
	}
	of_changeset_init(&shiba_ufs_changes);
	if (of_find_property(n.old, "status", NULL))
		ret = of_changeset_update_prop_string(&shiba_ufs_changes, n.old,
						      "status", "disabled");
	else
		ret = of_changeset_add_prop_string(&shiba_ufs_changes, n.old,
						   "status", "disabled");
	/* Avoid fixed.c's initial output-low request and keep VCC enabled. */
	if (!ret && IS_ENABLED(CONFIG_SHIBA_RAM_UFS_TEST)) {
		if (of_find_property(n.vcc, "gpios", NULL) ||
		    of_find_property(n.vcc, "gpio-open-drain", NULL))
			panic("shiba-ufs-handoff: unexpected VCC configuration");
		ret = of_changeset_add_prop_bool(&shiba_ufs_changes, n.vcc, "regulator-boot-on");
		if (!ret)
			ret = of_changeset_add_prop_bool(&shiba_ufs_changes, n.vcc,
							 "regulator-always-on");
	}
	if (!ret)
		ret = shiba_ufs_add(&n, max_handle + 1);
	if (ret) {
		shiba_ufs_cleanup_pending = true;
		goto out;
	}
	ret = of_changeset_apply(&shiba_ufs_changes);
	if (ret)
		panic("shiba-ufs-handoff: DT apply failed: %d", ret);
	pr_info("installed; %s; inherited clocks nominal178/267/38.4MHz; stock VCC and pins\n",
		IS_ENABLED(CONFIG_SHIBA_UFS_PREFIX_WRITE_TEST) ?
		"block RO; bounded raw boot_a prefix test" :
		IS_ENABLED(CONFIG_SHIBA_UFS_GPT_TEST) ?
		"block RO; original GPT grant required" : "SCSI data read-only");
	goto out;
out:
	of_node_put(n.ref);
	of_node_put(n.rst);
	of_node_put(n.gpp0);
	of_node_put(n.peric0);
	of_node_put(n.hsi2);
	of_node_put(n.vcc);
	of_node_put(n.sysreg);
	of_node_put(n.gic);
	of_node_put(n.pmu);
	of_node_put(n.old);
	if (ret)
		pr_err("refused: %d; no mainline UFS host enabled\n", ret);
	return ret;
}

/*
 * Link order places this after the early PMU fixup.  Complete the changeset
 * before driver_init registers the OF notifier: a core initcall creates only
 * the bus, then normal population skips its already-created device and children.
 */
early_initcall(shiba_ufs_handoff_init);

static int __init shiba_ufs_handoff_cleanup(void)
{
	if (shiba_ufs_cleanup_pending) {
		of_changeset_destroy(&shiba_ufs_changes);
		shiba_ufs_cleanup_pending = false;
	}
	return 0;
}
arch_initcall(shiba_ufs_handoff_cleanup);
