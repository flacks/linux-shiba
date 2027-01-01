// SPDX-License-Identifier: GPL-2.0-only
/*
 * Shiba bootstrap: describe firmware-owned USI11/CL0 clocks without changes.
 *
 * Google soc/gs 057ab18a9cc0e318538b419eafc565a7fbe1d320 supplies the register
 * layout and FRD_4312_RPLL integer formula. Probe08 qualified the existing
 * TOP/PERIC1 reads; the new TOP/MISC watchdog chain is source-derived only.
 * This is not a complete Zuma CMU driver: no parent/rate/gate or PM writes.
 * Unsupported inherited states are refused, rather than repaired here.
 */

#include <linux/soc/samsung/shiba.h>
#ifdef CONFIG_SHIBA_PHOSH_RATE_TEST
#include <linux/soc/samsung/shiba-noirq.h>
#endif
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include "clk-shiba-peric1-state.h"
#include "clk-shiba-wdt-state.h"

#define SHIBA_CMU_TOP	0x26040000
#define SHIBA_CMU_PERIC1	0x10c00000
#define SHIBA_CMU_MISC	0x10010000
#define SHIBA_CMU_SIZE	0x8000
#define SHIBA_USI11_IPCLK	0x585
#define SHIBA_USI11_PCLK	0x57c
/* USI2_HSI0 (SPI20) uses the same inherited TOP/MISC sources. */
#define SHIBA_USI2_IPCLK	0x238
#define SHIBA_USI2_PCLK		0x233
#define SHIBA_OSCCLK	1
#define SHIBA_WDT_CL0_PCLK 1253

struct shiba_peric1;

struct shiba_inherited_clk {
	struct clk_hw hw;
	struct shiba_peric1 *cmu;
	unsigned int path;
};

struct shiba_peric1 {
	void __iomem *top;
	void __iomem *peric1;
	void __iomem *misc;
	unsigned long oscillator;
	struct shiba_inherited_clk clocks[2];
	struct shiba_inherited_clk wdt_clocks[2];
};

static const u32 shiba_pll_offsets[] = { 0x14c, 0x1cc, 0x20c, 0x24c };

static void shiba_read_state(struct shiba_peric1 *cmu,
			     struct shiba_peric1_state *s)
{
	static const u32 user_offsets[] = { 0x640, 0x610 };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(shiba_pll_offsets); i++) {
		s->pll[i][0] = readl(cmu->top + shiba_pll_offsets[i]);
		s->pll[i][1] = readl(cmu->top + shiba_pll_offsets[i] + 0x14);
	}
	for (i = 0; i < 2; i++) {
		s->mux[i] = readl(cmu->top + 0x10f4 + i * 4);
		s->div[i] = readl(cmu->top + 0x18ec + i * 4);
		s->gate[i] = readl(cmu->top + 0x2118 + i * 4);
		s->user[i][0] = readl(cmu->peric1 + user_offsets[i]);
		s->user[i][1] = readl(cmu->peric1 + user_offsets[i] + 4);
		s->usi_gate[i] = readl(cmu->peric1 + 0x2048 + i * 4);
	}
	s->usi_div = readl(cmu->peric1 + 0x1810);
	s->usi_gate[2] = readl(cmu->peric1 + 0x2094);
	s->qch = readl(cmu->peric1 + 0x3040);
}

static int shiba_inherited_rate(struct shiba_inherited_clk *clock,
				unsigned long *rate)
{
	struct shiba_peric1_state before = {}, after = {};

	/* A changed snapshot must not become a plausible cached clock rate. */
	shiba_read_state(clock->cmu, &before);
	shiba_read_state(clock->cmu, &after);
	if (memcmp(&before, &after, sizeof(before)))
		return -EAGAIN;
	return shiba_peric1_rate(&after, clock->path,
				clock->cmu->oscillator, rate);
}

static int shiba_clock_check(struct clk_hw *hw)
{
	struct shiba_inherited_clk *clock =
		container_of(hw, struct shiba_inherited_clk, hw);
	unsigned long rate;

	return shiba_inherited_rate(clock, &rate);
}

static int shiba_clock_is_enabled(struct clk_hw *hw)
{
	return !shiba_clock_check(hw);
}

static unsigned long shiba_clock_recalc(struct clk_hw *hw,
				      unsigned long parent_rate)
{
	struct shiba_inherited_clk *clock =
		container_of(hw, struct shiba_inherited_clk, hw);
	unsigned long rate;

	if (shiba_inherited_rate(clock, &rate))
		return 0;
	return rate;
}

/* Enabling checks the inherited supply; disabling never gates shared clocks. */
static const struct clk_ops shiba_clock_ops = {
	.prepare = shiba_clock_check,
	.enable = shiba_clock_check,
	.is_enabled = shiba_clock_is_enabled,
	.recalc_rate = shiba_clock_recalc,
};

static void shiba_wdt_read_state(struct shiba_peric1 *cmu,
				 struct shiba_wdt_clock_state *s)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(shiba_pll_offsets); i++) {
		s->pll[i][0] = readl(cmu->top + shiba_pll_offsets[i]);
		s->pll[i][1] = readl(cmu->top + shiba_pll_offsets[i] + 0x14);
	}
	s->top_mux = readl(cmu->top + 0x10d0);
	s->top_div = readl(cmu->top + 0x18c4);
	s->top_gate = readl(cmu->top + 0x20f4);
	s->user[0] = readl(cmu->misc + 0x600);
	s->user[1] = readl(cmu->misc + 0x604);
	s->div = readl(cmu->misc + 0x1808);
	s->gate = readl(cmu->misc + 0x2164);
	s->qch = readl(cmu->misc + 0x3110);
}

static int shiba_wdt_inherited_rate(struct shiba_inherited_clk *clock,
				    unsigned long *rate,
				    struct shiba_wdt_clock_state *snapshot)
{
	struct shiba_wdt_clock_state before = {}, after = {};

	shiba_wdt_read_state(clock->cmu, &before);
	shiba_wdt_read_state(clock->cmu, &after);
	if (snapshot)
		*snapshot = after;
	if (memcmp(&before, &after, sizeof(before)))
		return -EAGAIN;
	return shiba_wdt_clock_rate(&after, clock->path,
				    clock->cmu->oscillator, rate);
}

static int shiba_wdt_clock_check(struct clk_hw *hw)
{
	struct shiba_inherited_clk *clock =
		container_of(hw, struct shiba_inherited_clk, hw);
	unsigned long rate;

	return shiba_wdt_inherited_rate(clock, &rate, NULL);
}

static int shiba_wdt_clock_is_enabled(struct clk_hw *hw)
{
	return !shiba_wdt_clock_check(hw);
}

static unsigned long shiba_wdt_clock_recalc(struct clk_hw *hw,
					  unsigned long parent_rate)
{
	struct shiba_inherited_clk *clock =
		container_of(hw, struct shiba_inherited_clk, hw);
	unsigned long rate;

	if (shiba_wdt_inherited_rate(clock, &rate, NULL))
		return 0;
	return rate;
}

static const struct clk_ops shiba_wdt_clock_ops = {
	.prepare = shiba_wdt_clock_check,
	.enable = shiba_wdt_clock_check,
	.is_enabled = shiba_wdt_clock_is_enabled,
	.recalc_rate = shiba_wdt_clock_recalc,
};

static struct clk_hw *shiba_clock_get(struct of_phandle_args *args, void *data)
{
	struct shiba_peric1 *cmu = data;

	if (args->args_count != 1)
		return ERR_PTR(-EINVAL);
	switch (args->args[0]) {
	case SHIBA_USI11_IPCLK:
		if (IS_ENABLED(CONFIG_SHIBA_PERIC1_INHERITED_CLOCKS))
			return &cmu->clocks[SHIBA_IPCLK].hw;
		break;
	case SHIBA_USI11_PCLK:
		if (IS_ENABLED(CONFIG_SHIBA_PERIC1_INHERITED_CLOCKS))
			return &cmu->clocks[SHIBA_PCLK].hw;
		break;
	case SHIBA_USI2_IPCLK:
		if (IS_ENABLED(CONFIG_SHIBA_PERIC1_INHERITED_CLOCKS))
			return &cmu->clocks[SHIBA_IPCLK].hw;
		break;
	case SHIBA_USI2_PCLK:
		if (IS_ENABLED(CONFIG_SHIBA_PERIC1_INHERITED_CLOCKS))
			return &cmu->clocks[SHIBA_PCLK].hw;
		break;
	case SHIBA_OSCCLK:
		if (IS_ENABLED(CONFIG_SHIBA_WDT_CORE_HANDOFF))
			return &cmu->wdt_clocks[SHIBA_WDT_SOURCE].hw;
		break;
	case SHIBA_WDT_CL0_PCLK:
		if (IS_ENABLED(CONFIG_SHIBA_WDT_CORE_HANDOFF))
			return &cmu->wdt_clocks[SHIBA_WDT_BUS].hw;
		break;
	}
	return ERR_PTR(-ENOENT);
}

static const char * const shiba_stock_clock_names[] = {
	"ipclk_hsi2c", "gate_hsi2c_clk",
};

static const char * const shiba_adapter_clock_names[] = {
	"hsi2c", "hsi2c_pclk",
};

static int shiba_adapter_topology_gate(struct device_node *consumer)
{
	struct device_node *old, *child;
	struct resource res;
	unsigned int count = 0;
	int ret = -EINVAL;

	if (!of_device_is_compatible(consumer, "google,zuma-hsi2c") ||
	    of_get_child_count(consumer) ||
	    !of_device_is_available(consumer->parent) ||
	    !of_device_is_compatible(consumer->parent, "google,zuma-usi") ||
	    of_address_to_resource(consumer->parent, 0, &res) ||
	    res.start != 0x10cb00c0 || resource_size(&res) != 0x20)
		return -EINVAL;
	old = of_find_node_by_path("/hsi2c@10CB0000");
	if (!old || of_device_is_available(old))
		goto out;
	for_each_child_of_node(old, child) {
		count++;
		if (of_device_is_available(child)) {
			of_node_put(child);
			goto out;
		}
	}
	if (count == 6)
		ret = 0;
out:
	of_node_put(old);
	return ret;
}

/* Never supply aliases that could activate the stock Exynos5 hardware model. */
static int shiba_consumer_gate(struct device_node *consumer,
			       struct device_node *provider)
{
	bool adapter = IS_ENABLED(CONFIG_SHIBA_HSI2C11_ADAPTER);
	const char * const *names = adapter ? shiba_adapter_clock_names :
		shiba_stock_clock_names;
	static const u32 ids[] = { SHIBA_USI11_IPCLK, SHIBA_USI11_PCLK };
	struct of_phandle_args args;
	struct resource res;
	unsigned int i;
	int index, ret;

	if (!of_device_is_available(consumer))
		return -EINVAL;
	if (adapter) {
		if (!shiba_hsi2c11_adapter_ready())
			return -ENODEV;
		ret = shiba_adapter_topology_gate(consumer);
		if (ret)
			return ret;
	} else if (!of_device_is_compatible(consumer, "samsung,exynos5-hsi2c") ||
		   !of_property_read_bool(consumer, "samsung,usi-i2c-v2") ||
		   of_property_match_string(consumer, "clock-names", "hsi2c") >= 0 ||
		   of_property_match_string(consumer, "clock-names", "hsi2c_pclk") >= 0) {
		return -EINVAL;
	}
	ret = of_address_to_resource(consumer, 0, &res);
	if (ret)
		return ret;
	if (resource_type(&res) != IORESOURCE_MEM || res.start != 0x10cb0000 ||
	    resource_size(&res) != (adapter ? 0xc0 : 0x1000))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(ids); i++) {
		index = of_property_match_string(consumer, "clock-names", names[i]);
		if (index < 0)
			return index;
		ret = of_parse_phandle_with_args(consumer, "clocks", "#clock-cells",
						 index, &args);
		if (ret)
			return ret;
		ret = args.np == provider && args.args_count == 1 &&
		      args.args[0] == ids[i] ? 0 : -EINVAL;
		of_node_put(args.np);
		if (ret)
			return ret;
	}
	return 0;
}

static const char * const shiba_wdt_clock_names[] = {
	"watchdog_src", "watchdog",
};

static int shiba_wdt_consumer_gate(struct device_node *consumer,
				   struct device_node *provider)
{
	static const u32 ids[] = { SHIBA_OSCCLK, SHIBA_WDT_CL0_PCLK };
	struct of_phandle_args args;
	struct resource res;
	u32 index;
	unsigned int i;
	int pos, ret;

	if (!of_device_is_available(consumer) ||
	    !of_device_is_compatible(consumer, "google,zuma-wdt") ||
	    of_property_read_u32(consumer, "samsung,cluster-index", &index) || index ||
	    of_property_count_strings(consumer, "clock-names") != 2 ||
	    of_address_to_resource(consumer, 0, &res) ||
	    resource_type(&res) != IORESOURCE_MEM || res.start != 0x10060000 ||
	    resource_size(&res) != 0x100)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(ids); i++) {
		pos = of_property_match_string(consumer, "clock-names",
					       shiba_wdt_clock_names[i]);
		if (pos < 0)
			return pos;
		ret = of_parse_phandle_with_args(consumer, "clocks", "#clock-cells",
						 pos, &args);
		if (ret)
			return ret;
		ret = args.np == provider && args.args_count == 1 &&
		      args.args[0] == ids[i] ? 0 : -EINVAL;
		of_node_put(args.np);
		if (ret)
			return ret;
	}
	return 0;
}

static int shiba_peric1_probe(struct platform_device *pdev)
{
	static const char * const names[] = { "shiba-usi11-ipclk", "shiba-usi11-pclk" };
	static const char * const wdt_names[] = { "shiba-cl0-source", "shiba-cl0-pclk" };
	const char * const *consumer_names = IS_ENABLED(CONFIG_SHIBA_HSI2C11_ADAPTER) ?
		shiba_adapter_clock_names : shiba_stock_clock_names;
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct device_node *osc, *consumer = NULL, *wdt_consumer = NULL;
	struct resource peric1 = DEFINE_RES_MEM(SHIBA_CMU_PERIC1, SHIBA_CMU_SIZE);
	struct resource misc = DEFINE_RES_MEM(SHIBA_CMU_MISC, SHIBA_CMU_SIZE);
	struct resource *res;
	struct shiba_peric1 *cmu;
	unsigned long rates[2];
	unsigned long wdt_rates[2];
	u32 oscillator;
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return -ENODEV;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != SHIBA_CMU_TOP || resource_size(res) != SHIBA_CMU_SIZE)
		return -EINVAL;
	osc = of_find_node_by_path("/ext_24_5m");
	if (!osc)
		return -ENODEV;
	ret = of_property_read_u32(osc, "clock-frequency", &oscillator);
	if (!of_device_is_available(osc) || !of_device_is_compatible(osc, "fixed-clock"))
		ret = -EINVAL;
	of_node_put(osc);
	if (ret || oscillator != SHIBA_OSC_RATE)
		return -EINVAL;
	if (IS_ENABLED(CONFIG_SHIBA_PERIC1_INHERITED_CLOCKS)) {
		consumer = of_find_node_by_path(IS_ENABLED(CONFIG_SHIBA_HSI2C11_ADAPTER) ?
			"/usi@10cb00c0/i2c@10cb0000" : "/hsi2c@10CB0000");
		if (!consumer)
			return -ENODEV;
		ret = shiba_consumer_gate(consumer, np);
		if (ret)
			goto put_consumer;
	}
	if (IS_ENABLED(CONFIG_SHIBA_WDT_CORE_HANDOFF)) {
		wdt_consumer = of_find_node_by_path("/watchdog_cl0@10060000");
		if (!wdt_consumer) {
			ret = -ENODEV;
			goto put_consumer;
		}
		ret = shiba_wdt_consumer_gate(wdt_consumer, np);
		if (ret)
			goto put_consumer;
	}
	cmu = devm_kzalloc(dev, sizeof(*cmu), GFP_KERNEL);
	if (!cmu) {
		ret = -ENOMEM;
		goto put_consumer;
	}
	cmu->oscillator = oscillator;
	cmu->top = devm_ioremap_resource(dev, res);
	if (IS_ERR(cmu->top)) {
		ret = PTR_ERR(cmu->top);
		goto put_consumer;
	}
	if (IS_ENABLED(CONFIG_SHIBA_PERIC1_INHERITED_CLOCKS)) {
		cmu->peric1 = devm_ioremap_resource(dev, &peric1);
		if (IS_ERR(cmu->peric1)) {
			ret = PTR_ERR(cmu->peric1);
			goto put_consumer;
		}
	}
	for (i = 0; consumer && i < ARRAY_SIZE(cmu->clocks); i++) {
		struct clk_init_data init = {
			.name = names[i],
			.ops = &shiba_clock_ops,
			.flags = CLK_GET_RATE_NOCACHE | CLK_IGNORE_UNUSED,
		};

		cmu->clocks[i].cmu = cmu;
		cmu->clocks[i].path = i;
		cmu->clocks[i].hw.init = &init;
		ret = shiba_inherited_rate(&cmu->clocks[i], &rates[i]);
		if (ret)
			goto put_consumer;
		ret = devm_clk_hw_register(dev, &cmu->clocks[i].hw);
		if (ret)
			goto put_consumer;
	}
	if (IS_ENABLED(CONFIG_SHIBA_WDT_CORE_HANDOFF)) {
		cmu->misc = devm_ioremap_resource(dev, &misc);
		if (IS_ERR(cmu->misc)) {
			ret = PTR_ERR(cmu->misc);
			goto put_consumer;
		}
	}
	for (i = 0; wdt_consumer && i < ARRAY_SIZE(cmu->wdt_clocks); i++) {
		struct shiba_wdt_clock_state snapshot = {};
		struct clk_init_data init = {
			.name = wdt_names[i],
			.ops = &shiba_wdt_clock_ops,
			.flags = CLK_GET_RATE_NOCACHE | CLK_IGNORE_UNUSED,
		};

		cmu->wdt_clocks[i].cmu = cmu;
		cmu->wdt_clocks[i].path = i;
		cmu->wdt_clocks[i].hw.init = &init;
		ret = shiba_wdt_inherited_rate(&cmu->wdt_clocks[i], &wdt_rates[i], &snapshot);
		if (ret) {
			u32 parent = snapshot.top_mux & 3;

			/* Latest sample, not a claim of coherence after -EAGAIN. */
			dev_err(dev, "CL0 clock eligibility failed: path=%u err=%d after-snapshot top_mux=%08x top_div=%08x top_gate=%08x user=%08x/%08x div=%08x pclk=%08x qch=%08x pll=%u:%08x/%08x\n",
				i, ret, snapshot.top_mux, snapshot.top_div, snapshot.top_gate,
				snapshot.user[0], snapshot.user[1], snapshot.div,
				snapshot.gate, snapshot.qch, parent,
				snapshot.pll[parent][0], snapshot.pll[parent][1]);
			goto put_consumer;
		}
		ret = devm_clk_hw_register(dev, &cmu->wdt_clocks[i].hw);
		if (ret)
			goto put_consumer;
	}
	ret = devm_of_clk_add_hw_provider(dev, shiba_clock_get, cmu);
	if (ret)
		goto put_consumer;
	/* Exercise the selected phandle/name lookup and CCF prepare/enable path. */
	for (i = 0; consumer && i < ARRAY_SIZE(cmu->clocks); i++) {
		struct clk *clock = of_clk_get_by_name(consumer, consumer_names[i]);

		if (IS_ERR(clock)) {
			ret = PTR_ERR(clock);
			goto put_consumer;
		}
		ret = clk_prepare_enable(clock);
		if (!ret) {
			if (clk_get_rate(clock) != rates[i])
				ret = -EAGAIN;
			clk_disable_unprepare(clock);
		}
		clk_put(clock);
		if (ret)
			goto put_consumer;
	}
	for (i = 0; wdt_consumer && i < ARRAY_SIZE(cmu->wdt_clocks); i++) {
		struct clk *clock = of_clk_get_by_name(wdt_consumer, shiba_wdt_clock_names[i]);

		if (IS_ERR(clock)) {
			ret = PTR_ERR(clock);
			goto put_consumer;
		}
		ret = clk_prepare_enable(clock);
		if (!ret) {
			if (clk_get_rate(clock) != wdt_rates[i])
				ret = -EAGAIN;
			clk_disable_unprepare(clock);
		}
		clk_put(clock);
		if (ret)
			goto put_consumer;
	}
	if (consumer) {
		dev_info(dev, "inherited USI11 clocks: ipclk=%lu pclk=%lu; lookup/enable passed; no clock writes\n",
			 rates[SHIBA_IPCLK], rates[SHIBA_PCLK]);
		if (shiba_hsi0_clock_snapshot(cmu->top))
			dev_warn(dev, "HSI0 snapshot unavailable; inherited USI11 clocks retained\n");
	}
	if (wdt_consumer)
		dev_info(dev, "inherited CL0 clocks: source=%lu pclk=%lu; lookup/enable passed; no clock writes\n",
			 wdt_rates[SHIBA_WDT_SOURCE], wdt_rates[SHIBA_WDT_BUS]);
	if (IS_ENABLED(CONFIG_SHIBA_SPI_ADAPTER) || IS_ENABLED(CONFIG_SHIBA_WLAN_PCIE_SNAPSHOT))
		platform_set_drvdata(pdev, cmu);
#ifdef CONFIG_SHIBA_PHOSH_RATE_TEST
	shiba_rate_top(dev, cmu->top);
#endif
put_consumer:
	of_node_put(wdt_consumer);
	of_node_put(consumer);
	return ret;
}

static const struct of_device_id shiba_peric1_match[] = {
	{ .compatible = "samsung,zuma-clock" },
	{}
};

static struct platform_driver shiba_peric1_driver = {
	.probe = shiba_peric1_probe,
	.driver = {
		.name = "shiba-peric1-inherited",
		.of_match_table = shiba_peric1_match,
	},
};

#ifdef CONFIG_SHIBA_WLAN_PCIE_SNAPSHOT
/* Sample both HSI2 parents through the existing CMU_TOP mapping. */
int shiba_wlan_top_sample(struct shiba_wlan_top *sample)
{
	struct device_node *np __free(device_node) =
		of_find_node_by_path("/clock-controller@26040000");
	struct device *dev __free(put_device) = NULL;
	struct shiba_peric1 *cmu;
	int ret = -ENODEV;

	if (!np)
		return -ENODEV;
	dev = bus_find_device_by_of_node(&platform_bus_type, np);
	if (!dev)
		return -ENODEV;
	if (!device_trylock(dev))
		return -EAGAIN;
	cmu = dev_get_drvdata(dev);
	if (dev->driver == &shiba_peric1_driver.driver && cmu) {
		sample->noc_mux = readl(cmu->top + 0x10b0);
		sample->noc_div = readl(cmu->top + 0x18a8);
		sample->noc_gate = readl(cmu->top + 0x20d8);
		sample->pcie_mux = readl(cmu->top + 0x10b4);
		sample->pcie_div = readl(cmu->top + 0x18ac);
		sample->pcie_gate = readl(cmu->top + 0x20dc);
		ret = 0;
	}
	device_unlock(dev);
	return ret;
}
#endif

#ifdef CONFIG_SHIBA_SPI_ADAPTER
static void shiba_read_spi20_top(struct shiba_peric1 *cmu,
				struct shiba_spi20_top_snapshot *snapshot)
{
	u32 pll;

	snapshot->mux = readl(cmu->top + 0x1098);
	snapshot->div = readl(cmu->top + 0x1890);
	snapshot->gate = readl(cmu->top + 0x20c0);
	pll = shiba_pll_offsets[snapshot->mux & 3];
	snapshot->pll_con3 = readl(cmu->top + pll);
	snapshot->pll_con8 = readl(cmu->top + pll + 0x14);
	snapshot->oscillator = cmu->oscillator;
}

int shiba_spi20_top_sample(struct shiba_spi20_top_snapshot *snapshot)
{
	struct shiba_spi20_top_snapshot before;
	struct shiba_peric1 *cmu;
	struct platform_device *pdev;
	struct device_node *node;
	int ret = -ENODEV;

	node = of_find_node_by_path("/clock-controller@26040000");
	if (!node)
		return -ENODEV;
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return -ENODEV;

	/* Pin the existing mapping against unbind without waiting in the SPI path. */
	if (!device_trylock(&pdev->dev)) {
		ret = -EAGAIN;
		goto put_provider;
	}
	cmu = platform_get_drvdata(pdev);
	if (pdev->dev.driver == &shiba_peric1_driver.driver && cmu) {
		shiba_read_spi20_top(cmu, &before);
		shiba_read_spi20_top(cmu, snapshot);
		ret = memcmp(&before, snapshot, sizeof(before)) ? -EAGAIN : 0;
	}
	device_unlock(&pdev->dev);
put_provider:
	put_device(&pdev->dev);
	return ret;
}
#endif

builtin_platform_driver(shiba_peric1_driver);
