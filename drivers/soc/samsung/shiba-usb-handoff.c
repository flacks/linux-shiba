// SPDX-License-Identifier: GPL-2.0-only
/* Opt-in RAM-only USB topology for the bootloader-fixed stock Shiba tree. */
#define pr_fmt(fmt) "shiba-usb-handoff: " fmt

#include <linux/init.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>

static struct of_changeset shiba_usb_changes;
static bool shiba_usb_cleanup_pending __initdata;

static int __init shiba_usb_resource(struct device_node *np, int index,
				     u32 start, u32 size)
{
	struct resource r;

	if (of_address_to_resource(np, index, &r) ||
	    resource_type(&r) != IORESOURCE_MEM || r.start != start ||
	    resource_size(&r) != size)
		return -EINVAL;
	return 0;
}

static int __init shiba_usb_gate(struct device_node *old,
				 struct device_node *child,
				struct device_node *phy,
				struct device_node *pmu,
				struct device_node *gic)
{
	static const u32 addresses[] = {
		0x11100000, 0x11110000, 0x11120000,
		0x11130000, 0x11140000, 0x11210000,
	};
	static const u32 sizes[] = { 0x200, 0x200, 0x200, 0x800, 0x800, 0x10000 };
	u32 v, irq[4];
	unsigned int i;

	if (!old || !child || !phy || !pmu || !gic ||
	    child->parent != old || !pmu->phandle || !gic->phandle ||
	    !of_device_is_available(old) || !of_device_is_available(child) ||
	    !of_device_is_available(phy) || !of_device_is_available(pmu) ||
	    !of_device_is_available(gic) ||
	    !of_device_is_compatible(old, "samsung,exynos9-dwusb") ||
	    !of_device_is_compatible(child, "synopsys,dwc3") ||
	    !of_device_is_compatible(phy, "samsung,exynos-usbdrd-phy") ||
	    !of_device_is_compatible(pmu, "samsung,gs101-pmu") ||
	    !of_device_is_compatible(gic, "arm,gic-v3") ||
	    of_node_check_flag(old, OF_POPULATED) ||
	    of_node_check_flag(child, OF_POPULATED) ||
	    of_node_check_flag(phy, OF_POPULATED) ||
	    of_node_check_flag(pmu, OF_POPULATED))
		return -EINVAL;
	if (of_property_read_u32(of_root, "#address-cells", &v) || v != 2 ||
	    of_property_read_u32(of_root, "#size-cells", &v) || v != 1 ||
	    of_property_read_u32(gic, "#interrupt-cells", &v) || v != 4 ||
	    of_property_count_u32_elems(old, "reg") != 3 ||
	    of_property_count_u32_elems(child, "reg") != 3 ||
	    of_property_count_u32_elems(phy, "reg") != 18 ||
	    of_property_count_u32_elems(pmu, "reg") != 3 ||
	    shiba_usb_resource(old, 0, 0x11210000, 0x10000) ||
	    shiba_usb_resource(child, 0, 0x11210000, 0x10000) ||
	    shiba_usb_resource(pmu, 0, 0x15460000, 0x10000) ||
	    shiba_usb_resource(gic, 0, 0x10400000, 0x10000) ||
	    of_property_read_u32(phy, "phy_ref_clock", &v) || v != 19200000)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(addresses); i++)
		if (shiba_usb_resource(phy, i, addresses[i], sizes[i]))
			return -EINVAL;
	for (i = 0; i < 2; i++) {
		struct device_node *np = i ? child : old;

		if (of_property_count_u32_elems(np, "interrupts") != 4 ||
		    of_property_read_u32_array(np, "interrupts", irq, 4) ||
		    irq[0] || irq[1] != 402 || irq[2] != 4 || irq[3])
			return -EINVAL;
	}
	return 0;
}

static int __init shiba_usb_disable(struct device_node *np)
{
	if (of_find_property(np, "status", NULL))
		return of_changeset_update_prop_string(&shiba_usb_changes, np,
						       "status", "disabled");
	return of_changeset_add_prop_string(&shiba_usb_changes, np,
					    "status", "disabled");
}

/*
 * ATTACH caches np->phandle before queued ADD_PROPERTY entries run. Install
 * this property on the detached node now; it is not yet visible in the tree.
 */
static int __init shiba_usb_phandle(struct device_node *np, u32 handle)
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

#define SHIBA_USB_NODE "/shiba-usb-handoff/usb@11210000"

static int __init shiba_usb_endpoint(struct of_changeset *cs, struct device_node *parent,
				     const char *port_name, const char *endpoint_name,
				     u32 handle, u32 remote)
{
	struct device_node *port __free(device_node) = of_changeset_create_node(cs, parent, port_name);
	struct device_node *endpoint __free(device_node) = NULL;
	int ret;

	if (!port)
		return -ENOMEM;
	endpoint = of_changeset_create_node(cs, port, endpoint_name);
	if (!endpoint)
		return -ENOMEM;
	ret = shiba_usb_phandle(endpoint, handle);
	if (ret)
		return ret;
	return of_changeset_add_prop_u32(cs, endpoint, "remote-endpoint", remote);
}

static int __init shiba_usb_connector(struct of_changeset *cs, struct device_node *usb, u32 first)
{
	struct device_node *connector __free(device_node) = NULL;
	int ret;

	ret = of_changeset_add_prop_bool(cs, usb, "usb-role-switch");
	if (ret)
		return ret;
	connector = of_changeset_create_node(cs, usb, SHIBA_USB_NODE "/connector");
	if (!connector)
		return -ENOMEM;
	ret = of_changeset_add_prop_string(cs, connector, "compatible", "usb-c-connector");
	if (ret)
		return ret;
	ret = of_changeset_add_prop_string(cs, connector, "power-role", "sink");
	if (ret)
		return ret;
	ret = of_changeset_add_prop_string(cs, connector, "data-role", "device");
	if (ret)
		return ret;
	ret = of_changeset_add_prop_string(cs, connector, "typec-power-opmode", "default");
	if (ret)
		return ret;
	ret = of_changeset_add_prop_bool(cs, connector, "pd-disable");
	if (ret)
		return ret;
	ret = shiba_usb_endpoint(cs, usb, SHIBA_USB_NODE "/port",
				 SHIBA_USB_NODE "/port/endpoint", first, first + 1);
	if (ret)
		return ret;
	return shiba_usb_endpoint(cs, connector, SHIBA_USB_NODE "/connector/port",
				  SHIBA_USB_NODE "/connector/port/endpoint", first + 1, first);
}

static int __init shiba_usb_add(struct device_node *pmu,
				struct device_node *gic, u32 first)
{
	static const char * const hs_clocks[] = { "ref", "bus", "ctrl" };
	static const char * const role_compat[] = { "google,shiba-dwc3-handoff", "snps,dwc3" };
	bool tcpm_role = IS_ENABLED(CONFIG_SHIBA_USB_RECONNECT);
	struct of_changeset *cs = &shiba_usb_changes;
	struct device_node *bus = NULL, *clock = NULL, *hs = NULL;
	struct device_node *link = NULL, *usb = NULL;
	const u32 hs_clk[] = { first, first, first };
	const u32 irq[] = { 0, 402, 4, 0 };
	const u32 usb_phy[] = { first + 2, 0 };
	int ret = -ENOMEM;

	bus = of_changeset_create_node(cs, of_root, "/shiba-usb-handoff");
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
	clock = of_changeset_create_node(cs, bus, "/shiba-usb-handoff/clock");
	if (!clock) {
		ret = -ENOMEM;
		goto out;
	}
	ret = shiba_usb_phandle(clock, first);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, clock, "compatible", "fixed-clock");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, clock, "#clock-cells", 0);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, clock, "clock-frequency", 19200000);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, clock, "clock-output-names",
					   "shiba-usb-nominal-ref");
	if (ret)
		goto out;
	hs = of_changeset_create_node(cs, bus, "/shiba-usb-handoff/phy@11110000");
	if (!hs) {
		ret = -ENOMEM;
		goto out;
	}
	ret = shiba_usb_phandle(hs, first + 1);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, hs, "compatible",
					   "samsung,exynos2200-eusb2-phy");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, hs, "reg",
					      (u32[]){ 0, 0x11110000, 0x200 }, 3);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, hs, "#phy-cells", 0);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, hs, "clocks", hs_clk, 3);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string_array(cs, hs, "clock-names", hs_clocks, 3);
	if (ret)
		goto out;
	link = of_changeset_create_node(cs, bus, "/shiba-usb-handoff/phy@11100000");
	if (!link) {
		ret = -ENOMEM;
		goto out;
	}
	ret = shiba_usb_phandle(link, first + 2);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, link, "compatible",
					   "google,zuma-usb32drd-phy");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, link, "reg",
					      (u32[]){ 0, 0x11100000, 0x200 }, 3);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, link, "#phy-cells", 1);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, link, "clocks", first);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, link, "clock-names", "phy");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, link, "phys", first + 1);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, link, "phy-names", "hs");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, link, "samsung,pmu-syscon", pmu->phandle);
	if (ret)
		goto out;
	usb = of_changeset_create_node(cs, bus, "/shiba-usb-handoff/usb@11210000");
	if (!usb) {
		ret = -ENOMEM;
		goto out;
	}
	if (tcpm_role)
		ret = of_changeset_add_prop_string_array(cs, usb, "compatible", role_compat,
							 ARRAY_SIZE(role_compat));
	else
		ret = of_changeset_add_prop_string(cs, usb, "compatible", "snps,dwc3");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, usb, "reg",
					      (u32[]){ 0, 0x11210000, 0x10000 }, 3);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, usb, "interrupt-parent", gic->phandle);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, usb, "interrupts", irq, 4);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, usb, "phys", usb_phy, 2);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, usb, "phy-names", "usb2-phy");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, usb, "dr_mode", "peripheral");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, usb, "maximum-speed", "high-speed");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_bool(cs, usb, "snps,dis_u2_susphy_quirk");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_bool(cs, usb, "snps,dis_u3_susphy_quirk");
	if (!ret && tcpm_role)
		ret = shiba_usb_connector(cs, usb, first + 3);
out:
	of_node_put(usb);
	of_node_put(link);
	of_node_put(hs);
	of_node_put(clock);
	of_node_put(bus);
	return ret;
}

/*
 * The v4 bootloader supplies /pixel-reboot, not a syscon-reboot-mode
 * child. Reuse the PMU regmap registered by exynos-pmu before it populates
 * its children. Only translate the known command word on this board.
 */
static int __init shiba_bootloader_mode(struct device_node *pmu)
{
	struct of_changeset *cs = &shiba_usb_changes;
	struct device_node *stock __free(device_node) = of_find_node_by_path("/pixel-reboot");
	struct device_node *other __free(device_node) = NULL;
	struct device_node *mode __free(device_node) = NULL;
	u32 handle, offset;
	int ret;

	if (!stock || !of_device_is_available(stock) ||
	    !of_device_is_compatible(stock, "google,pixel-reboot") ||
	    of_node_check_flag(stock, OF_POPULATED) ||
	    of_property_count_u32_elems(stock, "syscon") != 1 ||
	    of_property_read_u32(stock, "syscon", &handle) ||
	    handle != pmu->phandle ||
	    of_property_count_u32_elems(stock, "reboot-cmd-offset") != 1 ||
	    of_property_read_u32(stock, "reboot-cmd-offset", &offset) ||
	    offset != 0x810)
		return -EINVAL;

	other = of_find_compatible_node(NULL, NULL, "syscon-reboot-mode");
	if (other || of_get_child_count(pmu))
		return -EEXIST;

	ret = shiba_usb_disable(stock);
	if (ret)
		return ret;
	mode = of_changeset_create_node(cs, pmu, "/system-controller@15460000/reboot-mode");
	if (!mode)
		return -ENOMEM;
	ret = of_changeset_add_prop_string(cs, mode, "compatible", "syscon-reboot-mode");
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, mode, "offset", offset);
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, mode, "mask", U32_MAX);
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, mode, "mode-bootloader", 0xfc);
	return ret;
}

static int __init shiba_usb_handoff_init(void)
{
	struct device_node *old, *child, *phy, *pmu, *gic, *np;
	u32 max_handle = 0;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	np = of_find_node_by_path("/shiba-usb-handoff");
	if (np) {
		of_node_put(np);
		return -EEXIST;
	}
	old = of_find_node_by_path("/usb@11210000");
	child = of_find_node_by_path("/usb@11210000/dwc3");
	phy = of_find_node_by_path("/phy@11100000");
	pmu = of_find_node_by_path("/system-controller@15460000");
	gic = of_find_node_by_path("/interrupt-controller@10400000");
	ret = shiba_usb_gate(old, child, phy, pmu, gic);
	if (ret)
		goto out;
	for_each_of_allnodes(np) {
		struct resource r;
		unsigned int i;

		if (np->phandle > max_handle)
			max_handle = np->phandle;
		if (np == old || np == child || np == phy ||
		    !of_device_is_available(np))
			continue;
		for (i = 0; !of_address_to_resource(np, i, &r); i++) {
			if ((r.start <= 0x111001ff && r.end >= 0x11100000) ||
			    (r.start <= 0x111101ff && r.end >= 0x11110000) ||
			    (r.start <= 0x1121ffff && r.end >= 0x11210000)) {
				of_node_put(np);
				ret = -EBUSY;
				goto out;
			}
		}
	}
	if (max_handle > U32_MAX - 6) {
		ret = -EOVERFLOW;
		goto out;
	}
	of_changeset_init(&shiba_usb_changes);
	ret = shiba_usb_disable(child);
	if (!ret)
		ret = shiba_usb_disable(old);
	if (!ret)
		ret = shiba_usb_disable(phy);
	/* No generic syscon fallback: it could register a raw-MMIO regmap. */
	if (!ret)
		ret = of_changeset_update_prop_string(&shiba_usb_changes, pmu,
						      "compatible", "google,zuma-pmu");
	if (!ret)
		ret = shiba_usb_add(pmu, gic, max_handle + 1);
	if (!ret && IS_ENABLED(CONFIG_SHIBA_BOOTLOADER_REBOOT))
		ret = shiba_bootloader_mode(pmu);
	if (ret) {
		shiba_usb_cleanup_pending = true;
		goto out;
	}
	/* Before driver_init(), OF notifiers and platform population. */
	ret = of_changeset_apply(&shiba_usb_changes);
	if (ret)
		panic("shiba-usb-handoff: DT apply failed: %d", ret);
	pr_info("topology installed; inherited rails/repeater/HSI0 clocks; nominal ref=19200000; peripheral high-speed only\n");
out:
	of_node_put(gic);
	of_node_put(pmu);
	of_node_put(phy);
	of_node_put(child);
	of_node_put(old);
	if (ret)
		pr_err("topology refused: %d; USB experiment not enabled\n", ret);
	return ret;
}
early_initcall(shiba_usb_handoff_init);

static int __init shiba_usb_handoff_cleanup(void)
{
	if (shiba_usb_cleanup_pending) {
		of_changeset_destroy(&shiba_usb_changes);
		shiba_usb_cleanup_pending = false;
	}
	return 0;
}
arch_initcall(shiba_usb_handoff_cleanup);
