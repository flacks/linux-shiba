// SPDX-License-Identifier: GPL-2.0-only
/*
 * Zuma USI2_HSI0 SPI topology for the Shiba touch controller.
 *
 * Split the stock spi@111D0000 node into a bounded USI parent and SPI
 * child. Preserve the inherited SPI20 pad mux and use the signed Goodix
 * node's supply and GPIO wiring for the Goodix touchscreen.
 */

#define pr_fmt(fmt) "shiba-spi-adapter: " fmt

#include <dt-bindings/gpio/gpio.h>
#include <linux/init.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/ioport.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/samsung/shiba.h>

#define SHIBA_SPI20_BASE	0x111d0000
#define SHIBA_SPI20_USI_SIZE	0x1000
#define SHIBA_SPI20_CHILD_SIZE	0xc0
#define SHIBA_SPI20_USI_OFFSET	0x101c
#define SHIBA_SPI20_IRQ		408
/* GPN0-0 carries the touch IRQ and GPP21-2 carries reset. */
#define SHIBA_TOUCH_IRQ_PIN	0
#define SHIBA_TOUCH_RESET_PIN	2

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

static int __init shiba_spi_add_touch_cs(struct of_changeset *cs,
					struct device_node *touch,
					struct device_node *stock,
					bool required)
{
	struct device_node *data __free(device_node) = of_get_child_by_name(stock, "controller-data");
	struct device_node *active __free(device_node) = NULL;
	u32 mode, delay;

	/* SPI20 uses the signed zero-delay manual CS sequence. */
	if (!data || of_property_read_u32(data, "samsung,spi-chip-select-mode", &mode) || mode)
		return required ? -EINVAL : 0;
	if (of_find_property(data, "cs-clock-delay", NULL) &&
	    (of_property_read_u32(data, "cs-clock-delay", &delay) || delay))
		return required ? -EINVAL : 0;

	active = of_changeset_create_node(cs, touch, "controller-data");
	if (!active)
		return -ENOMEM;
	return of_changeset_add_prop_u32(cs, active, "samsung,spi-chip-select-mode", mode);
}

static int __init shiba_spi_add_touch_input(struct of_changeset *cs,
					   struct device_node *touch,
					   struct device_node *stock,
					   const u32 irq[3])
{
	struct device_node *bank __free(device_node) = of_find_node_by_phandle(irq[0]);
	/* The signed bank uses three cells. The IRQ domain consumes the first two. */
	const u32 spec[] = { irq[0], irq[1], IRQ_TYPE_EDGE_FALLING, 0 };
	u32 irq_type, cells, max_x, max_y;
	int ret;

	if (!of_node_name_eq(bank, "gpn0") ||
	    !of_property_read_bool(bank, "interrupt-controller") ||
	    of_property_read_u32(bank, "#interrupt-cells", &cells) || cells != 3 ||
	    of_property_read_u32(stock, "goodix,irq-flags", &irq_type) ||
	    irq_type != IRQ_TYPE_EDGE_FALLING ||
	    of_property_read_u32(stock, "goodix,panel-max-x", &max_x) ||
	    of_property_read_u32(stock, "goodix,panel-max-y", &max_y) ||
	    !max_x || max_x > U16_MAX || !max_y || max_y > U16_MAX)
		return -EINVAL;

	ret = of_changeset_add_prop_u32_array(cs, touch, "interrupts-extended",
					     spec, ARRAY_SIZE(spec));
	/* Vendor maxima are inclusive, while the generic binding takes sizes. */
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, touch, "touchscreen-size-x", max_x + 1);
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, touch, "touchscreen-size-y", max_y + 1);
	return ret;
}

static int __init shiba_spi_add_touch(struct of_changeset *cs,
				     struct device_node *spi, struct device_node *old)
{
	const bool input = IS_ENABLED(CONFIG_TOUCHSCREEN_GOODIX_BERLIN_SPI);
	struct device_node *stock __free(device_node) =
		of_get_compatible_child(old, "goodix,brl-d");
	struct device_node *vdd __free(device_node) = NULL;
	struct device_node *avdd __free(device_node) = NULL;
	struct device_node *touch __free(device_node) = NULL;
	u32 reset[3], irq[3], reg, rate = 1000000;
	int ret;

	if (!of_device_is_available(stock) ||
	    of_property_read_u32(stock, "reg", &reg) || reg)
		return -EINVAL;

	vdd = of_parse_phandle(stock, "vdd-supply", 0);
	avdd = of_parse_phandle(stock, "avdd-supply", 0);
	if (!of_device_is_available(vdd) || !of_node_name_eq(vdd, "LDO25M") ||
	    !of_device_is_available(avdd) || !of_node_name_eq(avdd, "LDO4M"))
		return -EINVAL;

	if (of_property_read_u32_array(stock, "goodix,reset-gpio", reset, ARRAY_SIZE(reset)) ||
	    of_property_read_u32_array(stock, "goodix,irq-gpio", irq, ARRAY_SIZE(irq)) ||
	    !reset[0] || reset[1] != SHIBA_TOUCH_RESET_PIN ||
	    !irq[0] || irq[1] != SHIBA_TOUCH_IRQ_PIN)
		return -EINVAL;

	/* The qualified divider gives a fixed 6.24 MHz on the actual wire path. */
	if (input && (of_property_read_u32(stock, "spi-max-frequency", &rate) ||
		      rate < 6240000))
		return -EINVAL;

	/* The vendor driver drives raw levels: low asserts reset. */
	reset[2] = GPIO_ACTIVE_LOW;
	touch = of_changeset_create_node(cs, spi, input ? "touchscreen@0" : "touch@0");
	if (!touch)
		return -ENOMEM;

	ret = of_changeset_add_prop_string(cs, touch, "compatible",
					  input ? "goodix,gt9916" : "shiba,touch-probe");
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, touch, "reg", reg);
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, touch, "spi-max-frequency", rate);
	if (!ret)
		ret = of_changeset_add_prop_u32_array(cs, touch, "reset-gpios",
						     reset, ARRAY_SIZE(reset));
	if (!ret) {
		if (input)
			ret = shiba_spi_add_touch_input(cs, touch, stock, irq);
		else
			ret = of_changeset_add_prop_u32_array(cs, touch, "irq-gpios",
							     irq, ARRAY_SIZE(irq));
	}
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, touch, input ? "vddio-supply" : "vdd-supply",
					      vdd->phandle);
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, touch, "avdd-supply", avdd->phandle);
	if (!ret)
		ret = shiba_spi_add_touch_cs(cs, touch, stock, input);
	return ret;
}

#ifdef CONFIG_SHIBA_RAM_TOUCH_IRQ
static int __init shiba_spi_add_tap_irq(struct of_changeset *cs, struct device_node *node,
					struct device_node *stock)
{
	struct device_node *bank __free(device_node) =
		of_find_node_by_path("/pinctrl@15060000/gpn0");
	u32 irq[4], cells, flags;

	if (!of_device_is_available(bank) || !bank->phandle ||
	    !of_property_present(bank, "interrupt-controller") ||
	    !of_property_present(bank, "interrupts") ||
	    of_property_read_u32(bank, "#interrupt-cells", &cells) || cells != 3 ||
	    of_property_count_u32_elems(stock, "goodix,irq-gpio") != 3 ||
	    of_property_read_u32_array(stock, "goodix,irq-gpio", irq, 3) ||
	    irq[0] != bank->phandle || irq[1] != SHIBA_TOUCH_IRQ_PIN || irq[2] ||
	    of_property_count_u32_elems(stock, "goodix,irq-flags") != 1 ||
	    of_property_read_u32(stock, "goodix,irq-flags", &flags) ||
	    flags != IRQ_TYPE_EDGE_FALLING)
		return -EINVAL;
#ifdef CONFIG_SHIBA_RAM_TOUCH_INPUT
	return shiba_spi_add_touch_input(cs, node, stock, irq);
#else
	irq[2] = flags;
	irq[3] = 0;
	return of_changeset_add_prop_u32_array(cs, node, "interrupts-extended",
					       irq, ARRAY_SIZE(irq));
#endif
}
#endif

#ifdef CONFIG_SHIBA_RAM_TOUCH_CONSUMER
/* Keep the same reset, supply and IRQ checks for both RAM SPI drivers. */
static int __init shiba_spi_add_consumer(struct of_changeset *cs,
					 struct device_node *root, struct device_node *old,
					 struct device_node *spi)
{
	struct device_node *node __free(device_node) =
		of_get_child_by_name(root, "shiba-ram-consumer");
	struct device_node *stock __free(device_node) =
		of_get_compatible_child(old, "goodix,brl-d");
	struct device_node *bank __free(device_node) =
		of_find_node_by_path("/pinctrl@10C40000/gpp21");
	struct device_node *rails __free(device_node) =
		of_find_node_by_path("/acpm_mfd_bus@15500000/s2mpg14mfd@0/regulators");
	struct device_node *vddio __free(device_node) = NULL;
	struct device_node *avdd __free(device_node) = NULL;
	u32 reset[3], cells, reg;
#ifdef CONFIG_SHIBA_RAM_TOUCH_IDENTITY
	u32 rate;
#endif
	int ret;

	if (node || !of_device_is_available(stock) ||
	    of_property_count_u32_elems(stock, "reg") != 1 ||
	    of_property_read_u32(stock, "reg", &reg) || reg ||
	    !of_device_is_available(bank) || !of_property_present(bank, "gpio-controller") ||
	    of_property_read_u32(bank, "#gpio-cells", &cells) || cells != 2 ||
	    of_property_present(stock, "goodix,reset-gpios") ||
	    of_property_count_u32_elems(stock, "goodix,reset-gpio") != ARRAY_SIZE(reset) ||
	    of_property_read_u32_array(stock, "goodix,reset-gpio", reset, ARRAY_SIZE(reset)) ||
	    !reset[0] || reset[0] != bank->phandle || reset[1] != SHIBA_TOUCH_RESET_PIN ||
	    reset[2])
		return -EINVAL;
	if (!of_device_is_available(rails) ||
	    of_property_count_u32_elems(stock, "vdd-supply") != 1 ||
	    of_property_count_u32_elems(stock, "avdd-supply") != 1)
		return -EINVAL;
	vddio = of_parse_phandle(stock, "vdd-supply", 0);
	avdd = of_parse_phandle(stock, "avdd-supply", 0);
	if (!of_device_is_available(vddio) || vddio->parent != rails ||
	    !of_node_name_eq(vddio, "LDO25M") ||
	    !of_device_is_available(avdd) || avdd->parent != rails ||
	    !of_node_name_eq(avdd, "LDO4M"))
		return -EINVAL;

#ifdef CONFIG_SHIBA_RAM_TOUCH_IDENTITY
	if (of_property_count_u32_elems(stock, "spi-max-frequency") != 1 ||
	    of_property_read_u32(stock, "spi-max-frequency", &rate) || rate < 6240000)
		return -EINVAL;
	node = of_changeset_create_node(cs, spi, "touch@0");
#else
	(void)spi;
	node = of_changeset_create_node(cs, root, "shiba-ram-consumer");
#endif
	if (!node)
		return -ENOMEM;
	reset[2] = GPIO_ACTIVE_LOW;
#ifdef CONFIG_SHIBA_RAM_TOUCH_INPUT
	ret = of_changeset_add_prop_string(cs, node, "compatible", "goodix,gt9916");
#else
	ret = of_changeset_add_prop_string(cs, node, "compatible", "google,shiba-ram-consumer");
#endif
	if (!ret)
		ret = of_changeset_add_prop_u32_array(cs, node, "reset-gpios",
						     reset, ARRAY_SIZE(reset));
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, node, "avdd-supply", avdd->phandle);
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, node, "vddio-supply", vddio->phandle);
#ifdef CONFIG_SHIBA_RAM_TOUCH_IDENTITY
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, node, "reg", 0);
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, node, "spi-max-frequency", 6240000);
	if (!ret)
		ret = shiba_spi_add_touch_cs(cs, node, stock, true);
#ifdef CONFIG_SHIBA_RAM_TOUCH_IRQ
	if (!ret)
		ret = shiba_spi_add_tap_irq(cs, node, stock);
#endif
#endif
	return ret;
}
#endif

static int __init shiba_spi_add_usi(struct device_node *root,
				    struct device_node *old,
				    struct device_node *sysreg,
				    struct device_node *clock, u32 irq_spi)
{
	static const char * const usi_names[] = { "pclk", "ipclk" };
	/* spi-s3c64xx looks these up by name: "spi" then "spi_busclk<src_clk_nr>". */
	static const char * const spi_names[] = { "spi", "spi_busclk0" };
	const u32 usi_reg[] = { 0, SHIBA_SPI20_BASE + 0xc0, 0x20 };
	const u32 spi_reg[] = { 0, SHIBA_SPI20_BASE, SHIBA_SPI20_CHILD_SIZE };
	const u32 usi_clocks[] = { clock->phandle, 0x57c, clock->phandle, 0x585 };
#ifdef CONFIG_SHIBA_RAM_TOUCH_IDENTITY
	/* Rate selection uses spi_busclk0. Give it IPCLK, not the APB clock. */
	const u32 spi_clocks[] = { clock->phandle, 0x233, clock->phandle, 0x238 };
#else
	const u32 spi_clocks[] = { clock->phandle, 0x238, clock->phandle, 0x233 };
#endif
	const u32 sysreg_args[] = { sysreg->phandle, SHIBA_SPI20_USI_OFFSET };
	const u32 irq[] = { 0, irq_spi, 4, 0 };
	struct of_changeset *cs = &shiba_spi_changes;
	struct device_node *usi, *spi;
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
	/* The signed SPI20 node leaves pinctrl empty. SPI11's group uses reset. */
	if (!ret && !IS_ENABLED(CONFIG_SHIBA_RAM_SPI_HOST) &&
	    (IS_ENABLED(CONFIG_TOUCHSCREEN_GOODIX_BERLIN_SPI) ||
	     IS_ENABLED(CONFIG_SHIBA_TOUCH_PROBE)))
		ret = shiba_spi_add_touch(cs, spi, old);
#ifdef CONFIG_SHIBA_RAM_TOUCH_CONSUMER
	if (!ret)
		ret = shiba_spi_add_consumer(cs, root, old, spi);
#endif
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
	ret = shiba_spi_add_usi(root, old, sysreg, clock, irq_spi);
	if (ret)
		goto destroy;
	/* A failed apply leaves an uncertain tree: stop this RAM boot. */
	ret = of_changeset_apply(&shiba_spi_changes);
	if (ret)
		panic("shiba-spi-adapter: DT apply failed: %d", ret);
	shiba_spi_ready = true;
	pr_info("USI2_HSI0 topology installed with inherited SPI20 pad mux\n");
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
