// SPDX-License-Identifier: GPL-2.0-only
/*
 * Shiba USB2 retained-handoff clocks. Not a complete Zuma CMU or power driver.
 * Route fields stay inherited; real input clocks and the domain stay held.
 * Register layout: Google soc/gs 057ab18a9cc0e318538b419eafc565a7fbe1d320.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "clk-shiba-hsi0-state.h"

static const u32 shiba_hsi0_gate_offsets[] = {
	0x2000, 0x204c, 0x2080, /* CMU PCLK, ALT, NOC reset synchronizer */
	0x20a4, 0x20a0, 0x20b8, /* USBLINK, SUBCTL, eUSB control */
	0x20d8, 0x2004, 0x2090, /* eUSB APB, PHY APB, eUSB reset synchronizer */
	0x20dc, 0x20e4,         /* PHY reference and suspend */
};

struct shiba_hsi0;

struct shiba_hsi0_clock {
	struct clk_hw hw;
	struct shiba_hsi0 *cmu;
	const struct clk_hw *parent;
	unsigned int index;
};

struct shiba_hsi0 {
	struct device *dev;
	void __iomem *base;
	struct regmap *pmu;
	struct clk_bulk_data inputs[2];
	unsigned long input_rate[2];
	unsigned int rates_held;
	bool inputs_on;
	unsigned int gates_changed;
	bool ready;
	bool failed;
	struct shiba_hsi0_clock_state original;
	struct shiba_hsi0_clock_state frozen;
	struct shiba_hsi0_clock clocks[SHIBA_HSI0_USB2_CLOCK_COUNT];
};

static int shiba_hsi0_power(struct shiba_hsi0 *cmu, u32 power[2])
{
	int ret;

	ret = regmap_read(cmu->pmu, 0x2a80, &power[0]);
	if (ret)
		return ret;
	ret = regmap_read(cmu->pmu, 0x2a84, &power[1]);
	if (ret)
		return ret;
	if (!(power[0] & BIT(0)) || !(power[1] & BIT(0)))
		return -EHOSTDOWN;
	return 0;
}

static void shiba_hsi0_read(struct shiba_hsi0 *cmu, struct shiba_hsi0_clock_state *s)
{
	static const u32 qch[] = { 0x3000, 0x30a8, 0x30b8, 0x30bc, 0x30c0 };
	unsigned int i;

	s->pll[0] = readl(cmu->base + 0x10c);
	s->pll[1] = readl(cmu->base + 0x120);
	s->mux_alt = readl(cmu->base + 0x600);
	s->mux_noc = readl(cmu->base + 0x1000);
	s->mux_ref = readl(cmu->base + 0x1004);
	s->div_usb = readl(cmu->base + 0x1804);
	s->div_eusb = readl(cmu->base + 0x180c);
	for (i = 0; i < ARRAY_SIZE(qch); i++)
		s->qch[i] = readl(cmu->base + qch[i]);
	for (i = 0; i < ARRAY_SIZE(shiba_hsi0_gate_offsets); i++)
		s->gate[i] = readl(cmu->base + shiba_hsi0_gate_offsets[i]);
}

static int shiba_hsi0_sample(struct shiba_hsi0 *cmu, struct shiba_hsi0_clock_state *s)
{
	struct shiba_hsi0_clock_state before = {};

	shiba_hsi0_read(cmu, &before);
	shiba_hsi0_read(cmu, s);
	return memcmp(&before, s, sizeof(before)) ? -EAGAIN : 0;
}

/* Called with the normal bound-lifetime domain/input holds, including atomically. */
static int shiba_hsi0_check(struct shiba_hsi0 *cmu)
{
	struct shiba_hsi0_clock_state state = {};
	int ret;

	if (!READ_ONCE(cmu->ready))
		return -ENODEV;
	if (READ_ONCE(cmu->failed))
		return -EUCLEAN;
	ret = shiba_hsi0_sample(cmu, &state);
	if (!ret && memcmp(&state, &cmu->frozen, sizeof(state)))
		ret = -EUCLEAN;
	if (ret)
		WRITE_ONCE(cmu->failed, true);
	return ret;
}

static int shiba_hsi0_prepare(struct clk_hw *hw)
{
	struct shiba_hsi0_clock *clock = container_of(hw, struct shiba_hsi0_clock, hw);
	struct shiba_hsi0 *cmu = clock->cmu;
	u32 before[2], after[2];
	int ret;

	if (!READ_ONCE(cmu->ready))
		return -ENODEV;
	if (READ_ONCE(cmu->failed))
		return -EUCLEAN;
	ret = shiba_hsi0_power(cmu, before);
	if (!ret)
		ret = shiba_hsi0_check(cmu);
	if (!ret)
		ret = shiba_hsi0_power(cmu, after);
	if (!ret && memcmp(before, after, sizeof(before)))
		ret = -EAGAIN;
	if (ret)
		WRITE_ONCE(cmu->failed, true);
	return ret;
}

static int shiba_hsi0_enable(struct clk_hw *hw)
{
	struct shiba_hsi0_clock *clock = container_of(hw, struct shiba_hsi0_clock, hw);

	return shiba_hsi0_check(clock->cmu);
}

static int shiba_hsi0_is_enabled(struct clk_hw *hw)
{
	return !shiba_hsi0_enable(hw);
}

static unsigned long shiba_hsi0_recalc(struct clk_hw *hw, unsigned long parent_rate)
{
	struct shiba_hsi0_clock *clock = container_of(hw, struct shiba_hsi0_clock, hw);
	struct shiba_hsi0 *cmu = clock->cmu;
	unsigned long rates[SHIBA_HSI0_USB2_CLOCK_COUNT];
	unsigned int parent = clock->index != SHIBA_HSI0_USB2_REF;

	if (shiba_hsi0_check(cmu))
		return 0;
	if (parent_rate != cmu->input_rate[parent] ||
	    shiba_hsi0_clock_rates(&cmu->frozen, cmu->input_rate[0],
				   cmu->input_rate[1], rates)) {
		WRITE_ONCE(cmu->failed, true);
		return 0;
	}
	return rates[clock->index];
}

static const struct clk_ops shiba_hsi0_ops = {
	.prepare = shiba_hsi0_prepare,
	.enable = shiba_hsi0_enable,
	.is_enabled = shiba_hsi0_is_enabled,
	.recalc_rate = shiba_hsi0_recalc,
	/* Consumer disable/unprepare leave the provider's manual holds intact. */
};

static int shiba_hsi0_gate_write(struct shiba_hsi0 *cmu, unsigned int index, u32 value)
{
	void __iomem *reg = cmu->base + shiba_hsi0_gate_offsets[index];
	u32 old = readl(reg);

	writel((old & ~SHIBA_HSI0_GATE_MASK) | (value & SHIBA_HSI0_GATE_MASK), reg);
	return (readl(reg) & SHIBA_HSI0_GATE_MASK) ==
		(value & SHIBA_HSI0_GATE_MASK) ? 0 : -EIO;
}

/* Devres removes the OF provider and unregisters its clocks before this action. */
static void shiba_hsi0_release(void *data)
{
	struct shiba_hsi0 *cmu = data;
	u32 power[2];
	int ret = 0, error;

	WRITE_ONCE(cmu->ready, false);
	if (cmu->gates_changed) {
		ret = shiba_hsi0_power(cmu, power);
		if (!ret)
			while (cmu->gates_changed) {
				unsigned int i = --cmu->gates_changed;

				error = shiba_hsi0_gate_write(cmu, i, cmu->original.gate[i]);
				if (!ret)
					ret = error;
			}
	}
	if (ret)
		dev_err(cmu->dev, "final gate restoration failed: %d; state unresolved\n", ret);
	if (cmu->inputs_on)
		clk_bulk_disable_unprepare(ARRAY_SIZE(cmu->inputs), cmu->inputs);
	while (cmu->rates_held)
		clk_rate_exclusive_put(cmu->inputs[--cmu->rates_held].clk);
	pm_runtime_put_noidle(cmu->dev);
}

static struct regmap *shiba_hsi0_get_pmu(struct device_node *node)
{
	static const char * const rejected[] = {
		"clocks", "resets", "hwlocks", "reg-io-width",
		"big-endian", "little-endian", "native-endian",
	};
	struct device_node *np;
	struct resource res;
	struct regmap *map = ERR_PTR(-EINVAL);
	unsigned int i;

	np = of_parse_phandle(node, "samsung,pmu-syscon", 0);
	if (!np)
		return map;
	if (!of_device_is_compatible(np, "syscon") ||
	    of_address_to_resource(np, 0, &res) ||
	    res.start != 0x15460000 || resource_size(&res) != 0x10000 ||
	    !of_address_to_resource(np, 1, &res))
		goto out;
	/* Syscon creation must not acquire clocks, resets or hardware locks. */
	for (i = 0; i < ARRAY_SIZE(rejected); i++)
		if (of_property_present(np, rejected[i]))
			goto out;
	map = syscon_node_to_regmap(np);
out:
	of_node_put(np);
	return map;
}

static int shiba_hsi0_probe(struct platform_device *pdev)
{
	static const char * const names[] = { "usb2-ref", "usb2-link", "eusb-apb", "bus" };
	struct device *dev = &pdev->dev;
	struct shiba_hsi0_clock_state after = {};
	struct clk_hw_onecell_data *one;
	struct shiba_hsi0 *cmu;
	struct resource *res;
	unsigned long rates[SHIBA_HSI0_USB2_CLOCK_COUNT];
	u32 cells, power_before[2], power_after[2];
	unsigned int i;
	int ret;

	if (!dev->of_node ||
	    of_property_read_u32(dev->of_node, "#clock-cells", &cells) || cells != 1 ||
	    of_count_phandle_with_args(dev->of_node, "power-domains", "#power-domain-cells") != 1 ||
	    of_count_phandle_with_args(dev->of_node, "clocks", "#clock-cells") != 2 ||
	    of_count_phandle_with_args(dev->of_node, "samsung,pmu-syscon", NULL) != 1 ||
	    of_property_count_strings(dev->of_node, "clock-names") != 2 ||
	    of_property_match_string(dev->of_node, "clock-names", "oscclk") != 0 ||
	    of_property_match_string(dev->of_node, "clock-names", "alt") != 1)
		return -EINVAL;
	if (!dev->pm_domain)
		return -EPROBE_DEFER;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x11000000 || resource_size(res) != 0x8000 ||
	    platform_get_resource(pdev, IORESOURCE_MEM, 1))
		return -EINVAL;
	cmu = devm_kzalloc(dev, sizeof(*cmu), GFP_KERNEL);
	if (!cmu)
		return -ENOMEM;
	cmu->dev = dev;
	cmu->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cmu->base))
		return PTR_ERR(cmu->base);
	cmu->pmu = shiba_hsi0_get_pmu(dev->of_node);
	if (IS_ERR(cmu->pmu))
		return PTR_ERR(cmu->pmu);
	cmu->inputs[0].id = "oscclk";
	cmu->inputs[1].id = "alt";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(cmu->inputs), cmu->inputs);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(cmu->inputs); i++)
		if (IS_ERR_OR_NULL(cmu->inputs[i].clk) || !__clk_get_hw(cmu->inputs[i].clk))
			return -ENODEV;
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	ret = devm_add_action_or_reset(dev, shiba_hsi0_release, cmu);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(cmu->inputs); i++) {
		ret = clk_rate_exclusive_get(cmu->inputs[i].clk);
		if (ret)
			return ret;
		cmu->rates_held++;
	}
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(cmu->inputs), cmu->inputs);
	if (ret)
		return ret;
	cmu->inputs_on = true;
	for (i = 0; i < ARRAY_SIZE(cmu->inputs); i++) {
		cmu->input_rate[i] = clk_get_rate(cmu->inputs[i].clk);
		if (!cmu->input_rate[i])
			return -EINVAL;
	}
	ret = shiba_hsi0_power(cmu, power_before);
	if (ret)
		return ret;
	ret = shiba_hsi0_sample(cmu, &cmu->original);
	if (ret)
		return ret;
	ret = shiba_hsi0_power(cmu, power_after);
	if (ret)
		return ret;
	if (memcmp(power_before, power_after, sizeof(power_before)))
		return -EAGAIN;
	ret = shiba_hsi0_clock_rates(&cmu->original, cmu->input_rate[0], cmu->input_rate[1], rates);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(shiba_hsi0_gate_offsets); i++) {
		/* A failed write may already have reached hardware. */
		cmu->gates_changed = i + 1;
		ret = shiba_hsi0_gate_write(cmu, i, SHIBA_HSI0_GATE_HELD);
		if (ret)
			return ret;
	}
	ret = shiba_hsi0_sample(cmu, &after);
	if (ret)
		return ret;
	if (memcmp(&cmu->original, &after, offsetof(struct shiba_hsi0_clock_state, gate)))
		return -EAGAIN;
	for (i = 0; i < ARRAY_SIZE(shiba_hsi0_gate_offsets); i++)
		if (after.gate[i] != ((cmu->original.gate[i] & ~SHIBA_HSI0_GATE_MASK) |
				      SHIBA_HSI0_GATE_HELD))
			return -EAGAIN;
	cmu->frozen = after;
	WRITE_ONCE(cmu->ready, true);
	one = devm_kzalloc(dev, struct_size(one, hws, SHIBA_HSI0_USB2_CLOCK_COUNT), GFP_KERNEL);
	if (!one)
		return -ENOMEM;
	one->num = SHIBA_HSI0_USB2_CLOCK_COUNT;
	for (i = 0; i < ARRAY_SIZE(cmu->clocks); i++) {
		struct shiba_hsi0_clock *clock = &cmu->clocks[i];
		struct clk_init_data init = {};

		clock->cmu = cmu;
		clock->index = i;
		clock->parent = __clk_get_hw(cmu->inputs[i != SHIBA_HSI0_USB2_REF].clk);
		init.name = devm_kasprintf(dev, GFP_KERNEL, "%s-%s", dev_name(dev), names[i]);
		if (!init.name)
			return -ENOMEM;
		init.ops = &shiba_hsi0_ops;
		init.parent_hws = &clock->parent;
		init.num_parents = 1;
		init.flags = CLK_GET_RATE_NOCACHE | CLK_IGNORE_UNUSED;
		clock->hw.init = &init;
		ret = devm_clk_hw_register(dev, &clock->hw);
		if (ret)
			return ret;
		one->hws[i] = &clock->hw;
	}
	/* Registration can call recalc and observe a newly invalid snapshot. */
	ret = shiba_hsi0_prepare(&cmu->clocks[0].hw);
	if (ret)
		return ret;
	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, one);
}

static int shiba_hsi0_runtime_suspend(struct device *dev)
{
	return -EBUSY;
}

static const struct of_device_id shiba_hsi0_match[] = {
	{ .compatible = "google,shiba-hsi0-usb2-clocks" },
	{ }
};
MODULE_DEVICE_TABLE(of, shiba_hsi0_match);

static const struct dev_pm_ops shiba_hsi0_pm_ops = {
	.runtime_suspend = shiba_hsi0_runtime_suspend,
};

static struct platform_driver shiba_hsi0_driver = {
	.probe = shiba_hsi0_probe,
	.driver = {
		.name = "shiba-hsi0-usb2-clocks",
		.of_match_table = shiba_hsi0_match,
		.pm = &shiba_hsi0_pm_ops,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(shiba_hsi0_driver);

MODULE_DESCRIPTION("Shiba retained HSI0 USB2 clocks with real parent inputs");
MODULE_LICENSE("GPL");
