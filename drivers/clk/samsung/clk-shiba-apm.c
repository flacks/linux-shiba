// SPDX-License-Identifier: GPL-2.0-only
/*
 * Retain the observed Shiba APM mailbox path with real input/domain holds.
 * Layout: Google soc/gs 057ab18a9cc0e318538b419eafc565a7fbe1d320.
 * This is not a complete Zuma CMU, firmware-ownership or power-domain driver.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

#define SHIBA_APM_GATE_MASK (BIT(20) | BIT(21) | BIT(28))
#define SHIBA_APM_GATE_HELD (BIT(20) | BIT(21))

/* Controller, FUNC/FUNCSRC, NOC, FUNC gate, mailbox gate, mailbox QCH. */
static const u32 shiba_apm_offsets[] = {
	0x0800, 0x1000, 0x1004, 0x1808, 0x20d4, 0x211c, 0x30c8,
};

struct shiba_apm {
	struct device *dev;
	void __iomem *base;
	struct clk *input;
	const struct clk_hw *parent;
	struct clk_hw hw;
	unsigned long rate;
	bool rate_held;
	bool input_on;
	bool ready;
	bool failed;
	unsigned int gates_changed;
	u32 original[ARRAY_SIZE(shiba_apm_offsets)];
	u32 frozen[ARRAY_SIZE(shiba_apm_offsets)];
};

static void shiba_apm_read(struct shiba_apm *cmu, u32 *state)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(shiba_apm_offsets); i++)
		state[i] = readl(cmu->base + shiba_apm_offsets[i]);
}

static int shiba_apm_sample(struct shiba_apm *cmu, u32 *state)
{
	u32 before[ARRAY_SIZE(shiba_apm_offsets)];

	shiba_apm_read(cmu, before);
	shiba_apm_read(cmu, state);
	return memcmp(before, state, sizeof(before)) ? -EAGAIN : 0;
}

static int shiba_apm_supported(const u32 *state)
{
	unsigned int i;

	if ((state[0] & (BIT(28) | BIT(29))) != (BIT(28) | BIT(29)) ||
	    state[1] != 1 || state[2] || state[3] || state[6] != 2)
		return -EINVAL;
	for (i = 4; i <= 5; i++)
		if (!(state[i] & BIT(21)) ||
		    (!(state[i] & BIT(20)) && (state[i] & BIT(28))))
			return -EINVAL;
	return 0;
}

/* The retained real domain and input, not this observation, permit access. */
static int shiba_apm_check(struct shiba_apm *cmu)
{
	u32 state[ARRAY_SIZE(shiba_apm_offsets)];
	int ret;

	if (!READ_ONCE(cmu->ready))
		return -ENODEV;
	if (READ_ONCE(cmu->failed))
		return -EUCLEAN;
	ret = shiba_apm_sample(cmu, state);
	if (!ret && memcmp(state, cmu->frozen, sizeof(state)))
		ret = -EUCLEAN;
	if (ret)
		WRITE_ONCE(cmu->failed, true);
	return ret;
}

static int shiba_apm_prepare(struct clk_hw *hw)
{
	struct shiba_apm *cmu = container_of(hw, struct shiba_apm, hw);

	if (!READ_ONCE(cmu->ready))
		return -ENODEV;
	if (READ_ONCE(cmu->failed))
		return -EUCLEAN;
	if (clk_get_rate(cmu->input) != cmu->rate) {
		WRITE_ONCE(cmu->failed, true);
		return -EUCLEAN;
	}
	return shiba_apm_check(cmu);
}

static int shiba_apm_enable(struct clk_hw *hw)
{
	return shiba_apm_check(container_of(hw, struct shiba_apm, hw));
}

static int shiba_apm_is_enabled(struct clk_hw *hw)
{
	return !shiba_apm_enable(hw);
}

static unsigned long shiba_apm_recalc(struct clk_hw *hw, unsigned long parent_rate)
{
	struct shiba_apm *cmu = container_of(hw, struct shiba_apm, hw);

	if (parent_rate != cmu->rate) {
		WRITE_ONCE(cmu->failed, true);
		return 0;
	}
	if (shiba_apm_check(cmu))
		return 0;
	/* Supported FUNC/FUNCSRC selection and NOC /1 retain this real parent. */
	return parent_rate;
}

static const struct clk_ops shiba_apm_ops = {
	.prepare = shiba_apm_prepare,
	.enable = shiba_apm_enable,
	.is_enabled = shiba_apm_is_enabled,
	.recalc_rate = shiba_apm_recalc,
	/* Consumer disable/unprepare leave bound-lifetime holds intact. */
};

static int shiba_apm_gate_write(struct shiba_apm *cmu, unsigned int i, u32 value)
{
	void __iomem *reg = cmu->base + shiba_apm_offsets[4 + i];
	u32 old = readl(reg);

	writel((old & ~SHIBA_APM_GATE_MASK) | (value & SHIBA_APM_GATE_MASK), reg);
	return (readl(reg) & SHIBA_APM_GATE_MASK) ==
		(value & SHIBA_APM_GATE_MASK) ? 0 : -EIO;
}

/* Devres unregisters the OF provider and clock first, while dependencies stay held. */
static void shiba_apm_release(void *data)
{
	struct shiba_apm *cmu = data;
	int ret = 0, error;

	WRITE_ONCE(cmu->ready, false);
	while (cmu->gates_changed) {
		unsigned int i = --cmu->gates_changed;

		error = shiba_apm_gate_write(cmu, i, cmu->original[4 + i]);
		if (!ret)
			ret = error;
	}
	if (ret)
		dev_err(cmu->dev, "final APM gate restoration failed: %d; state unresolved\n", ret);
	if (cmu->input_on)
		clk_disable_unprepare(cmu->input);
	if (cmu->rate_held)
		clk_rate_exclusive_put(cmu->input);
	pm_runtime_put_noidle(cmu->dev);
}

static int shiba_apm_probe(struct platform_device *pdev)
{
	static const char * const rejected[] = {
		"assigned-clocks", "assigned-clock-parents", "assigned-clock-rates",
		"resets",
	};
	struct device *dev = &pdev->dev;
	struct shiba_apm *cmu;
	struct resource *res;
	struct clk_init_data init = {};
	u32 state[ARRAY_SIZE(shiba_apm_offsets)], cells;
	unsigned int i;
	int ret;

	if (!dev->of_node ||
	    of_property_read_u32(dev->of_node, "#clock-cells", &cells) || cells ||
	    of_count_phandle_with_args(dev->of_node, "clocks", "#clock-cells") != 1 ||
	    of_count_phandle_with_args(dev->of_node, "power-domains", "#power-domain-cells") != 1 ||
	    of_property_count_strings(dev->of_node, "clock-names") != 1 ||
	    of_property_match_string(dev->of_node, "clock-names", "pll-alv-div2") != 0)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(rejected); i++)
		if (of_property_present(dev->of_node, rejected[i]))
			return -EINVAL;
	if (!dev->pm_domain)
		return -EPROBE_DEFER;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x15400000 || resource_size(res) != 0x8000 ||
	    platform_get_resource(pdev, IORESOURCE_MEM, 1))
		return -EINVAL;
	cmu = devm_kzalloc(dev, sizeof(*cmu), GFP_KERNEL);
	if (!cmu)
		return -ENOMEM;
	cmu->dev = dev;
	cmu->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cmu->base))
		return PTR_ERR(cmu->base);
	cmu->input = devm_clk_get(dev, "pll-alv-div2");
	if (IS_ERR(cmu->input))
		return PTR_ERR(cmu->input);
	if (!cmu->input || !__clk_get_hw(cmu->input))
		return -ENODEV;
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	ret = devm_add_action_or_reset(dev, shiba_apm_release, cmu);
	if (ret)
		return ret;
	ret = clk_rate_exclusive_get(cmu->input);
	if (ret)
		return ret;
	cmu->rate_held = true;
	ret = clk_prepare_enable(cmu->input);
	if (ret)
		return ret;
	cmu->input_on = true;
	cmu->rate = clk_get_rate(cmu->input);
	if (!cmu->rate)
		return -EINVAL;
	ret = shiba_apm_sample(cmu, cmu->original);
	if (ret)
		return ret;
	ret = shiba_apm_supported(cmu->original);
	if (ret)
		return ret;
	memcpy(cmu->frozen, cmu->original, sizeof(cmu->frozen));
	for (i = 0; i < 2; i++) {
		/* Journal before submission: failed readback may follow a real write. */
		cmu->gates_changed = i + 1;
		ret = shiba_apm_gate_write(cmu, i, SHIBA_APM_GATE_HELD);
		if (ret)
			return ret;
		cmu->frozen[4 + i] = (cmu->original[4 + i] & ~SHIBA_APM_GATE_MASK) |
				      SHIBA_APM_GATE_HELD;
	}
	ret = shiba_apm_sample(cmu, state);
	if (ret)
		return ret;
	if (memcmp(state, cmu->frozen, sizeof(state)))
		return -EAGAIN;
	WRITE_ONCE(cmu->ready, true);
	cmu->parent = __clk_get_hw(cmu->input);
	init.name = devm_kasprintf(dev, GFP_KERNEL, "%s-mailbox-pclk", dev_name(dev));
	if (!init.name)
		return -ENOMEM;
	init.ops = &shiba_apm_ops;
	init.parent_hws = &cmu->parent;
	init.num_parents = 1;
	init.flags = CLK_GET_RATE_NOCACHE | CLK_IGNORE_UNUSED;
	cmu->hw.init = &init;
	ret = devm_clk_hw_register(dev, &cmu->hw);
	if (ret)
		return ret;
	/* Registration may call recalc and observe a changed handoff. */
	ret = shiba_apm_prepare(&cmu->hw);
	if (ret)
		return ret;
	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &cmu->hw);
}

static int shiba_apm_runtime_suspend(struct device *dev)
{
	return -EBUSY;
}

static const struct of_device_id shiba_apm_match[] = {
	{ .compatible = "google,shiba-apm-mailbox-clock" },
	{ }
};
MODULE_DEVICE_TABLE(of, shiba_apm_match);

static const struct dev_pm_ops shiba_apm_pm_ops = {
	.runtime_suspend = shiba_apm_runtime_suspend,
};

static struct platform_driver shiba_apm_driver = {
	.probe = shiba_apm_probe,
	.driver = {
		.name = "shiba-apm-mailbox-clock",
		.of_match_table = shiba_apm_match,
		.pm = &shiba_apm_pm_ops,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(shiba_apm_driver);

MODULE_DESCRIPTION("Shiba retained APM mailbox clock with real input and domain");
MODULE_LICENSE("GPL");
