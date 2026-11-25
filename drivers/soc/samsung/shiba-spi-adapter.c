// SPDX-License-Identifier: GPL-2.0-only
/*
 * Zuma USI2_HSI0 SPI topology for the Shiba touch controller.
 *
 * The bootloader-fixed tree keeps spi@111D0000 disabled behind a flat USI
 * consumer. Split it into a bounded USI parent (0x111d0000/0x1000) and an
 * SPI child (0x111d0000/0xc0), disable the stock node, and leave the bus
 * without children: the touchscreen is a later, separately reviewed step.
 * No SPI FIFO access, no register writes outside the USI mode, no clock
 * rate change and no client binding.
 */

#define pr_fmt(fmt) "shiba-spi-adapter: " fmt

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/ioport.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#define SHIBA_SPI20_BASE	0x111d0000
#define SHIBA_SPI20_USI_SIZE	0x1000
#define SHIBA_SPI20_CHILD_SIZE	0xc0
#define SHIBA_SPI20_USI_OFFSET	0x101c
#define SHIBA_SPI20_IRQ		408
/* GPN0-0 carries the touch IRQ; it is an EINTW bank in the signed tree. */
#define SHIBA_TOUCH_IRQ_PHANDLE	0x2bf
#define SHIBA_TOUCH_IRQ_PIN	0

static struct of_changeset shiba_spi_changes;
static bool shiba_spi_ready;

bool shiba_spi20_adapter_ready(void)
{
	return shiba_spi_ready;
}

static int __init shiba_spi_resource(struct device_node *np,
				    resource_size_t address,
				    resource_size_t size)
{
	struct resource res;
	int ret;

	ret = of_address_to_resource(np, 0, &res);
	if (ret)
		return ret;
	if (resource_type(&res) != IORESOURCE_MEM || res.start != address ||
	    resource_size(&res) != size)
		return -EINVAL;
	return 0;
}

static bool __init prop_cells(struct device_node *np, u32 expected)
{
	u32 cells;

	return !of_property_read_u32(np, "#clock-cells", &cells) &&
	       cells == expected;
}

static int __init shiba_spi_update_status(struct device_node *np,
					 const char *status)
{
	if (of_find_property(np, "status", NULL))
		return of_changeset_update_prop_string(&shiba_spi_changes, np,
						      "status", status);
	return of_changeset_add_prop_string(&shiba_spi_changes, np, "status",
					   status);
}

static int __init shiba_spi_add_usi(struct device_node *root,
				    struct device_node *sysreg,
				    struct device_node *clock, u32 irq_spi)
{
	static const char * const usi_names[] = { "pclk", "ipclk" };
	/* spi-s3c64xx looks these up by name: "spi" then "spi_busclk<src_clk_nr>". */
	static const char * const spi_names[] = { "spi", "spi_busclk0" };
	const u32 usi_reg[] = { 0, SHIBA_SPI20_BASE + 0xc0, 0x20 };
	const u32 spi_reg[] = { 0, SHIBA_SPI20_BASE, SHIBA_SPI20_CHILD_SIZE };
	const u32 usi_clocks[] = { clock->phandle, 0x57c, clock->phandle, 0x585 };
	const u32 spi_clocks[] = { clock->phandle, 0x238, clock->phandle, 0x233 };
	const u32 sysreg_args[] = { sysreg->phandle, SHIBA_SPI20_USI_OFFSET };
	const u32 irq[] = { 0, irq_spi, 4, 0 };
	struct of_changeset *cs = &shiba_spi_changes;
	struct device_node *usi, *spi, *touch;
	int ret;

	usi = of_changeset_create_node(cs, root, "usi@111d00c0");
	if (!usi)
		return -ENOMEM;
	spi = of_changeset_create_node(cs, usi, "spi@111d0000");
	if (!spi) {
		of_node_put(usi);
		return -ENOMEM;
	}
	ret = of_changeset_add_prop_string(cs, usi, "compatible", "google,zuma-usi");
	if (!ret)
		ret = of_changeset_add_prop_u32_array(cs, usi, "reg", usi_reg, ARRAY_SIZE(usi_reg));
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, usi, "#address-cells", 2);
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, usi, "#size-cells", 1);
	if (!ret)
		ret = of_changeset_add_prop_bool(cs, usi, "ranges");
	if (!ret)
		ret = of_changeset_add_prop_u32_array(cs, usi, "samsung,sysreg",
						      sysreg_args, ARRAY_SIZE(sysreg_args));
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, usi, "samsung,mode", 2);
	if (!ret)
		ret = of_changeset_add_prop_bool(cs, usi, "samsung,usi2-hsi0");
	if (!ret)
		ret = of_changeset_add_prop_u32_array(cs, usi, "clocks", usi_clocks,
						      ARRAY_SIZE(usi_clocks));
	if (!ret)
		ret = of_changeset_add_prop_string_array(cs, usi, "clock-names",
							usi_names, 2);
	if (!ret)
		ret = of_changeset_add_prop_string(cs, spi, "compatible", "google,zuma-spi");
	if (!ret)
		ret = of_changeset_add_prop_u32_array(cs, spi, "reg", spi_reg, ARRAY_SIZE(spi_reg));
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, spi, "#address-cells", 1);
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, spi, "#size-cells", 0);
	if (!ret)
		ret = of_changeset_add_prop_u32_array(cs, spi, "clocks", spi_clocks,
						      ARRAY_SIZE(spi_clocks));
	if (!ret)
		ret = of_changeset_add_prop_string_array(cs, spi, "clock-names", spi_names, 2);
	if (!ret)
		ret = of_changeset_add_prop_u32_array(cs, spi, "interrupts", irq, ARRAY_SIZE(irq));
	/*
	 * One read-only identification child. It names only the IRQ pin so the
	 * probe driver never touches the shared reset line or the touch rails.
	 */
	if (!ret)
		touch = of_changeset_create_node(cs, spi, "touch@0");
	else
		touch = NULL;
	if (!ret && !touch)
		ret = -ENOMEM;
	if (!ret)
		ret = of_changeset_add_prop_string(cs, touch, "compatible", "shiba,touch-probe");
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, touch, "reg", 0);
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, touch, "spi-max-frequency", 1000000);
	if (!ret)
		ret = of_changeset_add_prop_u32_array(cs, touch, "irq-gpios",
						     (const u32[]){ SHIBA_TOUCH_IRQ_PHANDLE,
								    SHIBA_TOUCH_IRQ_PIN }, 2);
	if (touch)
		of_node_put(touch);
	/* The changeset entries own references, including on construction failure. */
	of_node_put(spi);
	of_node_put(usi);
	return ret;
}

static int __init shiba_spi20_adapter_init(void)
{
	struct device_node *root, *old, *sysreg, *clock, *found;
	struct of_phandle_args irq = {};
	u32 cells, offset, irq_spi;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	root = of_find_node_by_path("/");
	if (!root)
		return -ENODEV;
	if (of_property_read_u32(root, "#address-cells", &cells) || cells != 2 ||
	    of_property_read_u32(root, "#size-cells", &cells) || cells != 1) {
		ret = -EINVAL;
		goto put_root;
	}
	found = of_find_node_by_path("/usi@111d00c0");
	if (found) {
		of_node_put(found);
		ret = -EEXIST;
		goto put_root;
	}
	old = of_find_node_by_path("/spi@111D0000");
	if (!old) {
		ret = -ENODEV;
		goto put_root;
	}
	if (!of_device_is_compatible(old, "samsung,exynos-spi") ||
	    !of_device_is_available(old) ||
	    shiba_spi_resource(old, SHIBA_SPI20_BASE, SHIBA_SPI20_USI_SIZE) ||
	    of_property_read_u32(old, "samsung,usi-offset", &offset) ||
	    offset != SHIBA_SPI20_USI_OFFSET) {
		ret = -EINVAL;
		goto put_old;
	}
	sysreg = of_parse_phandle(old, "samsung,usi-phandle", 0);
	if (!sysreg || !of_device_is_available(sysreg) ||
	    !of_device_is_compatible(sysreg, "syscon")) {
		ret = -ENODEV;
		goto put_sysreg;
	}
	clock = of_find_node_by_path("/clock-controller@26040000");
	if (!clock || !of_device_is_available(clock) ||
	    !of_device_is_compatible(clock, "samsung,zuma-clock") ||
	    !prop_cells(clock, 1)) {
		ret = -ENODEV;
		goto put_irq;
	}
	ret = of_irq_parse_one(old, 0, &irq);
	if (ret)
		goto put_irq;
	if (!of_device_is_available(irq.np) ||
	    !of_device_is_compatible(irq.np, "arm,gic-v3") ||
	    irq.args_count != 4 || irq.args[0] ||
	    irq.args[1] != SHIBA_SPI20_IRQ || irq.args[2] != 4 || irq.args[3]) {
		ret = -EINVAL;
		goto put_irq;
	}
	irq_spi = irq.args[1];
	of_changeset_init(&shiba_spi_changes);
	ret = shiba_spi_update_status(old, "disabled");
	if (ret)
		goto destroy;
	ret = shiba_spi_add_usi(root, sysreg, clock, irq_spi);
	if (ret)
		goto destroy;
	/* A failed apply leaves an uncertain tree: stop this RAM boot. */
	ret = of_changeset_apply(&shiba_spi_changes);
	if (ret)
		panic("shiba-spi-adapter: DT apply failed: %d", ret);
	shiba_spi_ready = true;
	pr_info("USI2_HSI0 topology installed; SPI20 has no children\n");
	ret = 0;
	goto put_irq;
destroy:
	of_changeset_destroy(&shiba_spi_changes);
put_irq:
	of_node_put(irq.np);
	of_node_put(clock);
put_sysreg:
	of_node_put(sysreg);
put_old:
	of_node_put(old);
put_root:
	of_node_put(root);
	if (ret)
		pr_err("topology gate failed: %d; SPI adapter not enabled\n", ret);
	return ret;
}
early_initcall(shiba_spi20_adapter_init);
