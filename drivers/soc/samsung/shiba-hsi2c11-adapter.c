// SPDX-License-Identifier: GPL-2.0-only
/* RAM-only adaptation of the bootloader-fixed stock Shiba DT for USI11. */
#define pr_fmt(fmt) "shiba-hsi2c-adapter: " fmt

#include <linux/init.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/soc/samsung/shiba.h>
#include <dt-bindings/soc/samsung,exynos-usi.h>

/* Retained for the boot lifetime: never revert a live controller topology. */
static struct of_changeset shiba_adapter_changes;
static bool shiba_adapter_ready __ro_after_init;
static bool shiba_adapter_cleanup_pending __initdata;

bool shiba_hsi2c11_adapter_ready(void)
{
	return shiba_adapter_ready;
}

static int __init shiba_resource(struct device_node *np, u32 start, u32 size)
{
	struct resource res;

	if (of_address_to_resource(np, 0, &res) ||
	    resource_type(&res) != IORESOURCE_MEM ||
	    res.start != start || resource_size(&res) != size)
		return -EINVAL;
	return 0;
}

static int __init shiba_stock_gate(struct device_node *old,
				   struct device_node *sysreg,
				   struct device_node *clock,
				   struct device_node *pins)
{
	static const char * const overlaps[] = { "/spi@10CB0000", "/serial@10CB0000" };
	static const char * const names[] = { "ipclk_hsi2c", "gate_hsi2c_clk" };
	static const u32 ids[] = { 0x585, 0x57c };
	static const u32 addresses[] = { 0x25, 0x57, 0x69, 0x36, 0x66, 0x3e };
	struct device_node *node;
	struct of_phandle_args args;
	u32 value, irq[4], seen = 0;
	unsigned int i, j;
	int ret;

	if (!old || !sysreg || !clock || !pins ||
	    !of_device_is_available(old) ||
	    !of_device_is_compatible(old, "samsung,exynos5-hsi2c") ||
	    !of_property_read_bool(old, "samsung,usi-i2c-v2") ||
	    shiba_resource(old, 0x10cb0000, 0x1000) ||
	    !of_device_is_available(sysreg) ||
	    !of_device_is_compatible(sysreg, "syscon") ||
	    shiba_resource(sysreg, 0x10c21000, 0x1000) ||
	    !of_device_is_available(clock) ||
	    !of_device_is_compatible(clock, "samsung,zuma-clock") ||
	    shiba_resource(clock, 0x26040000, 0x8000) ||
	    !of_device_is_available(pins->parent) ||
	    !of_device_is_compatible(pins->parent, "google,zuma-pinctrl") ||
	    shiba_resource(pins->parent, 0x10c40000, 0x1000) ||
	    of_node_check_flag(old, OF_POPULATED))
		return -EINVAL;
	if (of_property_read_u32(old, "samsung,usi-offset", &value) || value != 0xc ||
	    of_property_read_u32(old, "clock-frequency", &value) || value != 400000 ||
	    of_property_count_u32_elems(old, "interrupts") != 4 ||
	    of_property_read_u32_array(old, "interrupts", irq, 4) ||
	    irq[0] || irq[1] != 659 || irq[2] != 4 || irq[3] ||
	    of_property_count_u32_elems(old, "pinctrl-0") != 1 ||
	    of_property_count_strings(pins, "samsung,pins") != 2 ||
	    of_property_match_string(pins, "samsung,pins", "gpp21-0") != 0 ||
	    of_property_match_string(pins, "samsung,pins", "gpp21-1") != 1 ||
	    of_property_read_u32(pins, "samsung,pin-function", &value) || value != 2 ||
	    of_property_read_u32(pins, "samsung,pin-pud", &value) || value != 3 ||
	    of_property_read_u32(pins, "samsung,pin-drv", &value) || value != 0 ||
	    of_property_read_u32(pins, "samsung,pin-con-pdn", &value) || value != 3 ||
	    of_property_read_u32(pins, "samsung,pin-pud-pdn", &value) || value != 0 ||
	    of_find_property(pins, "samsung,pin-val", NULL))
		return -EINVAL;
	if (of_property_count_strings(old, "clock-names") != 2)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		if (of_property_match_string(old, "clock-names", names[i]) != i)
			return -EINVAL;
		ret = of_parse_phandle_with_args(old, "clocks", "#clock-cells", i, &args);
		if (ret)
			return ret;
		ret = args.np == clock && args.args_count == 1 && args.args[0] == ids[i] ?
			0 : -EINVAL;
		of_node_put(args.np);
		if (ret)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(overlaps); i++) {
		node = of_find_node_by_path(overlaps[i]);
		ret = node && !of_device_is_available(node) ? 0 : -EBUSY;
		of_node_put(node);
		if (ret)
			return ret;
	}
	for_each_child_of_node(old, node) {
		if (of_property_read_u32(node, "reg", &value))
			goto bad_child;
		for (j = 0; j < ARRAY_SIZE(addresses); j++)
			if (addresses[j] == value)
				break;
		if (j == ARRAY_SIZE(addresses) || (seen & BIT(j)))
			goto bad_child;
		seen |= BIT(j);
	}
	return seen == GENMASK(5, 0) ? 0 : -EINVAL;
bad_child:
	of_node_put(node);
	return -EINVAL;
}

static int __init shiba_disable_node(struct device_node *np)
{
	if (of_find_property(np, "status", NULL))
		return of_changeset_update_prop_string(&shiba_adapter_changes, np,
						       "status", "disabled");
	return of_changeset_add_prop_string(&shiba_adapter_changes, np,
					    "status", "disabled");
}

static int __init shiba_add_usi(struct device_node *root,
				struct device_node *sysreg,
				struct device_node *clock,
				struct device_node *pins,
				struct device_node *gic)
{
	static const char * const usi_names[] = { "pclk", "ipclk" };
	static const char * const i2c_names[] = { "hsi2c", "hsi2c_pclk" };
	const u32 usi_reg[] = { 0, 0x10cb00c0, 0x20 };
	const u32 i2c_reg[] = { 0, 0x10cb0000, 0xc0 };
	const u32 usi_clocks[] = { clock->phandle, 0x57c, clock->phandle, 0x585 };
	const u32 i2c_clocks[] = { clock->phandle, 0x585, clock->phandle, 0x57c };
	const u32 sysreg_args[] = { sysreg->phandle, 0xc };
	const u32 irq[] = { 0, 659, 4, 0 };
	struct of_changeset *cs = &shiba_adapter_changes;
	struct device_node *usi, *i2c;
	int ret;

	usi = of_changeset_create_node(cs, root, "usi@10cb00c0");
	if (!usi)
		return -ENOMEM;
	i2c = of_changeset_create_node(cs, usi, "i2c@10cb0000");
	if (!i2c) {
		of_node_put(usi);
		return -ENOMEM;
	}

	ret = of_changeset_add_prop_string(cs, usi, "compatible", "google,zuma-usi");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, usi, "reg", usi_reg, ARRAY_SIZE(usi_reg));
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, usi, "#address-cells", 2);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, usi, "#size-cells", 1);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_bool(cs, usi, "ranges");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, usi, "samsung,sysreg", sysreg_args,
					      ARRAY_SIZE(sysreg_args));
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, usi, "samsung,mode", USI_MODE_I2C);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, usi, "clocks", usi_clocks,
					      ARRAY_SIZE(usi_clocks));
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string_array(cs, usi, "clock-names", usi_names, 2);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string(cs, i2c, "compatible", "google,zuma-hsi2c");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, i2c, "reg", i2c_reg, ARRAY_SIZE(i2c_reg));
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, i2c, "#address-cells", 1);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, i2c, "#size-cells", 0);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, i2c, "clock-frequency", 400000);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, i2c, "interrupt-parent", gic->phandle);
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, i2c, "interrupts", irq, ARRAY_SIZE(irq));
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32_array(cs, i2c, "clocks", i2c_clocks,
					      ARRAY_SIZE(i2c_clocks));
	if (ret)
		goto out;
	ret = of_changeset_add_prop_string_array(cs, i2c, "clock-names", i2c_names, 2);
	if (ret)
		goto out;
	/* Retain the bootloader's pad setup in the restricted RAM test. */
	if (IS_ENABLED(CONFIG_SHIBA_RAM_USB_TCPM))
		goto out;
	ret = of_changeset_add_prop_string(cs, i2c, "pinctrl-names", "default");
	if (ret)
		goto out;
	ret = of_changeset_add_prop_u32(cs, i2c, "pinctrl-0", pins->phandle);
	if (ret)
		goto out;
out:
	/* The changeset entries own references, including on construction failure. */
	of_node_put(i2c);
	of_node_put(usi);
	return ret;
}

static int __init shiba_hsi2c11_adapter_init(void)
{
	struct device_node *old, *sysreg, *clock, *pins, *node;
	struct of_phandle_args irq = {};
	u32 cells;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	if (of_property_read_u32(of_root, "#address-cells", &cells) || cells != 2 ||
	    of_property_read_u32(of_root, "#size-cells", &cells) || cells != 1)
		return -EINVAL;
	node = of_find_node_by_path("/usi@10cb00c0");
	if (node) {
		of_node_put(node);
		return -EEXIST;
	}
	old = of_find_node_by_path("/hsi2c@10CB0000");
	sysreg = of_parse_phandle(old, "samsung,usi-phandle", 0);
	clock = of_find_node_by_path("/clock-controller@26040000");
	pins = of_parse_phandle(old, "pinctrl-0", 0);
	ret = shiba_stock_gate(old, sysreg, clock, pins);
	if (ret)
		goto out;
	ret = of_irq_parse_one(old, 0, &irq);
	if (ret) {
		/* A failed parse may leave np set without an owned reference. */
		irq.np = NULL;
		goto out;
	}
	if (!of_device_is_available(irq.np) ||
	    !of_device_is_compatible(irq.np, "arm,gic-v3") ||
	    shiba_resource(irq.np, 0x10400000, 0x10000) ||
	    !irq.np->phandle || irq.args_count != 4 || irq.args[0] ||
	    irq.args[1] != 659 || irq.args[2] != 4 || irq.args[3]) {
		ret = -EINVAL;
		goto out;
	}
	of_changeset_init(&shiba_adapter_changes);
	/* Explicitly disable every old client, then the overlapping flat adapter. */
	for_each_child_of_node(old, node) {
		ret = shiba_disable_node(node);
		if (ret) {
			of_node_put(node);
			goto destroy;
		}
	}
	ret = shiba_disable_node(old);
	if (ret)
		goto destroy;
	ret = shiba_add_usi(of_root, sysreg, clock, pins, irq.np);
	if (ret)
		goto destroy;
	/*
	 * Before driver_init(), OF notifiers, and platform device population.
	 * Apply errors can leave notifier side effects or an uncertain tree;
	 * stop this RAM boot rather than attempt a speculative live rollback.
	 */
	ret = of_changeset_apply(&shiba_adapter_changes);
	if (ret)
		panic("shiba-hsi2c-adapter: DT apply failed: %d", ret);
	shiba_adapter_ready = true;
	pr_info("USI11 topology installed; six stock clients disabled; new bus has no clients\n");
	goto out;
destroy:
	/* destroy() waits on a device-link workqueue created by driver_init(). */
	shiba_adapter_cleanup_pending = true;
out:
	of_node_put(irq.np);
	of_node_put(pins);
	of_node_put(clock);
	of_node_put(sysreg);
	of_node_put(old);
	if (ret)
		pr_err("topology gate failed: %d; adapter not enabled\n", ret);
	return ret;
}
early_initcall(shiba_hsi2c11_adapter_init);

static int __init shiba_hsi2c11_adapter_cleanup(void)
{
	if (shiba_adapter_cleanup_pending)
		of_changeset_destroy(&shiba_adapter_changes);
	return 0;
}
arch_initcall(shiba_hsi2c11_adapter_cleanup);
