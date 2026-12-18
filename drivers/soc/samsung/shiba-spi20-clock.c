// SPDX-License-Identifier: GPL-2.0-only
/* SPI20 clock trace and local divider trial using the Zuma CAL layout. */

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/samsung/exynos-pmu.h>
#include <linux/soc/samsung/shiba.h>

#define SHIBA_SPI20_BASE	0x111d0000
#define SHIBA_CMU_HSI0		0x11000000
#define SHIBA_HSI0_STATUS	0x2a84
#define SHIBA_USI2_DIV		0x181c
#define SHIBA_USI2_DIV_BUSY	BIT(16)
#define SHIBA_USI2_DIV_RATIO	GENMASK(3, 0)
#define SHIBA_USI2_DIV_TEST	15

struct shiba_spi20_clock_snapshot {
	u32 power_before, power_after;
	u32 qch, ipclk, pclk, gate, reset_gate;
	u32 mux, div, peri_user, noc_mux, noc_user, alt_user;
	struct shiba_spi20_top_snapshot top;
	int top_ret;
	int ret;
};

struct shiba_spi20_clock_trace {
	void __iomem *cmu;
	struct regmap *pmu;
	struct shiba_spi20_clock_snapshot samples[SHIBA_SPI20_CLOCK_END + 1];
	bool divider_pending_restore;
	bool divider_reported;
};

static bool shiba_spi20_resource_matches(struct device_node *np, resource_size_t base,
					resource_size_t size)
{
	struct resource res;

	return !of_address_to_resource(np, 0, &res) &&
	       resource_type(&res) == IORESOURCE_MEM && res.start == base &&
	       resource_size(&res) == size;
}

struct shiba_spi20_clock_trace *shiba_spi20_clock_init(struct device *dev,
						      resource_size_t spi_base)
{
	struct device_node *stock __free(device_node) = NULL;
	struct device_node *domain __free(device_node) = NULL;
	struct device_node *pmu __free(device_node) = NULL;
	struct resource cmu = DEFINE_RES_MEM_NAMED(SHIBA_CMU_HSI0, SZ_32K, "shiba-spi20-clock");
	struct shiba_spi20_clock_trace *trace;
	struct regmap *map;
	u32 cmu_id;

	if (spi_base != SHIBA_SPI20_BASE || !of_machine_is_compatible("google,ZUMA SHIBA"))
		return ERR_PTR(-ENODEV);
	stock = of_find_node_by_path("/spi@111D0000");
	if (!stock)
		return ERR_PTR(-ENODEV);
	domain = of_parse_phandle(stock, "power-domains", 0);
	if (!of_device_is_available(domain) ||
	    !of_device_is_compatible(domain, "samsung,exynos-pd") ||
	    !shiba_spi20_resource_matches(domain, 0x15462a80, 0x20) ||
	    of_property_read_u32(domain, "cmu_id", &cmu_id) || cmu_id != SHIBA_CMU_HSI0)
		return ERR_PTR(-EINVAL);

	pmu = of_find_node_by_path("/system-controller@15460000");
	if (!of_device_is_available(pmu) || !of_device_is_compatible(pmu, "google,zuma-pmu") ||
	    of_device_is_compatible(pmu, "syscon") ||
	    !shiba_spi20_resource_matches(pmu, 0x15460000, SZ_64K))
		return ERR_PTR(-ENODEV);
	map = exynos_get_pmu_regmap_by_phandle(pmu, NULL);
	if (IS_ERR(map))
		return ERR_CAST(map);

	trace = devm_kzalloc(dev, sizeof(*trace), GFP_KERNEL);
	if (!trace)
		return ERR_PTR(-ENOMEM);
	trace->cmu = devm_ioremap_resource(dev, &cmu);
	if (IS_ERR(trace->cmu))
		return ERR_CAST(trace->cmu);
	trace->pmu = map;
	return trace;
}

void shiba_spi20_clock_sample(struct shiba_spi20_clock_trace *trace,
			      enum shiba_spi20_clock_phase phase)
{
	struct shiba_spi20_clock_snapshot *s;
	void __iomem *cmu;

	if (!trace)
		return;
	s = &trace->samples[phase];
	cmu = trace->cmu;
	*s = (struct shiba_spi20_clock_snapshot){};
	s->ret = regmap_read(trace->pmu, SHIBA_HSI0_STATUS, &s->power_before);
	if (s->ret)
		return;
	if (!(s->power_before & BIT(0))) {
		s->ret = -EHOSTDOWN;
		return;
	}

	/* Read the Q-channel and port gates first while the datapath is active. */
	s->qch = readl(cmu + 0x30cc);
	s->ipclk = readl(cmu + 0x20fc);
	s->pclk = readl(cmu + 0x2100);
	s->gate = readl(cmu + 0x2120);
	s->reset_gate = readl(cmu + 0x20bc);
	s->mux = readl(cmu + 0x101c);
	s->div = readl(cmu + SHIBA_USI2_DIV);
	s->peri_user = readl(cmu + 0x0680);
	s->noc_mux = readl(cmu + 0x1000);
	s->noc_user = readl(cmu + 0x0620);
	s->alt_user = readl(cmu + 0x0600);
	s->top_ret = shiba_spi20_top_sample(&s->top);

	/* The status reads can detect an observed transition. */
	s->ret = regmap_read(trace->pmu, SHIBA_HSI0_STATUS, &s->power_after);
	if (!s->ret && s->power_before != s->power_after)
		s->ret = -EAGAIN;
}

static bool shiba_spi20_divider_baseline(const struct shiba_spi20_clock_snapshot *s)
{
	const struct shiba_spi20_top_snapshot *top = &s->top;

	/* Trial 33 qualified SHARED2/2 as the 399.36 MHz USI2 input. */
	return s->mux == 0 && s->peri_user == BIT(4) &&
	       !(s->div & (SHIBA_USI2_DIV_BUSY | SHIBA_USI2_DIV_RATIO)) &&
	       top->mux == 1 && top->div == 0 && top->gate == BIT(21) &&
	       top->pll_con3 == 0xa0820400 && top->pll_con8 == 0 &&
	       top->oscillator == 24576000;
}

static int shiba_spi20_write_divider(void __iomem *reg, u32 *value, u32 ratio)
{
	int ret;

	writel((*value & ~SHIBA_USI2_DIV_RATIO) | ratio, reg);
	ret = readl_poll_timeout_atomic(reg, *value, !(*value & SHIBA_USI2_DIV_BUSY), 1, 100);
	if (ret)
		return ret;
	return (*value & SHIBA_USI2_DIV_RATIO) == ratio ? 0 : -EIO;
}

int shiba_spi20_clock_restore(struct shiba_spi20_clock_trace *trace, struct device *dev)
{
	void __iomem *reg;
	u32 power, value, ratio;
	int ret;

	if (!trace || !trace->divider_pending_restore)
		return 0;
	ret = regmap_read(trace->pmu, SHIBA_HSI0_STATUS, &power);
	if (ret)
		return ret;
	if (!(power & BIT(0)))
		return -EHOSTDOWN;

	reg = trace->cmu + SHIBA_USI2_DIV;
	ret = readl_poll_timeout_atomic(reg, value, !(value & SHIBA_USI2_DIV_BUSY), 1, 100);
	if (ret)
		return ret;
	ratio = value & SHIBA_USI2_DIV_RATIO;
	if (ratio && ratio != SHIBA_USI2_DIV_TEST)
		return -EUCLEAN;
	if (ratio == SHIBA_USI2_DIV_TEST) {
		ret = shiba_spi20_write_divider(reg, &value, 0);
		if (ret)
			return ret;
	}

	trace->divider_pending_restore = false;
	if (!trace->divider_reported || IS_ENABLED(CONFIG_SHIBA_TOUCH_PROBE))
		dev_info(dev, "Shiba SPI20 divider restored reg=%08x\n", value);
	trace->divider_reported = true;
	return 0;
}

int shiba_spi20_clock_prepare(struct shiba_spi20_clock_trace *trace, struct device *dev)
{
	struct shiba_spi20_clock_snapshot *s;
	void __iomem *reg;
	u32 value;
	int ret;

	if (!trace)
		return -ENODEV;
	ret = shiba_spi20_clock_restore(trace, dev);
	if (ret)
		return ret;

	shiba_spi20_clock_sample(trace, SHIBA_SPI20_CLOCK_BEFORE);
	s = &trace->samples[SHIBA_SPI20_CLOCK_BEFORE];
	if (s->ret)
		return s->ret;
	if (s->top_ret)
		return s->top_ret;
	if (!shiba_spi20_divider_baseline(s)) {
		dev_err(dev, "Shiba SPI20 divider baseline mismatch: mux=%08x user=%08x div=%08x TOP=%08x/%08x/%08x PLL=%08x/%08x\n",
			s->mux, s->peri_user, s->div, s->top.mux, s->top.div, s->top.gate,
			s->top.pll_con3, s->top.pll_con8);
		return -EOPNOTSUPP;
	}

	reg = trace->cmu + SHIBA_USI2_DIV;
	value = readl(reg);
	if (value != s->div)
		return -EAGAIN;
	trace->divider_pending_restore = true;
	ret = shiba_spi20_write_divider(reg, &value, SHIBA_USI2_DIV_TEST);
	if (ret) {
		int restore = shiba_spi20_clock_restore(trace, dev);

		if (restore)
			dev_err(dev, "Shiba SPI20 divider rollback failed: %d\n", restore);
		return ret;
	}

	if (!trace->divider_reported || IS_ENABLED(CONFIG_SHIBA_TOUCH_PROBE))
		dev_info(dev, "Shiba SPI20 divider active reg=%08x ipclk=24960000 sck=6240000\n", value);
	return 0;
}

void shiba_spi20_clock_report(struct shiba_spi20_clock_trace *trace,
			      struct device *dev, u32 mode, unsigned int len)
{
	static const char * const phases[] = { "before", "start", "end" };
	unsigned int i;

	if (!trace)
		return;
	for (i = 0; i < ARRAY_SIZE(phases); i++) {
		const struct shiba_spi20_clock_snapshot *s = &trace->samples[i];

		if (s->ret) {
			dev_warn(dev, "Shiba SPI20 clocks mode=%#x len=%u phase=%s error=%d power=%08x->%08x\n",
				 mode, len, phases[i], s->ret, s->power_before, s->power_after);
			continue;
		}
		dev_info(dev, "Shiba SPI20 clocks mode=%#x len=%u phase=%s power=%08x->%08x qch=%08x ipclk=%08x pclk=%08x gate=%08x reset_gate=%08x mux=%08x div=%08x peri_user=%08x noc_mux=%08x noc_user=%08x alt_user=%08x\n",
			 mode, len, phases[i], s->power_before, s->power_after,
			 s->qch, s->ipclk, s->pclk, s->gate, s->reset_gate, s->mux,
			 s->div, s->peri_user, s->noc_mux, s->noc_user, s->alt_user);
		if (s->top_ret) {
			dev_warn(dev, "Shiba SPI20 TOP mode=%#x len=%u phase=%s error=%d\n",
				 mode, len, phases[i], s->top_ret);
			continue;
		}
		dev_info(dev, "Shiba SPI20 TOP mode=%#x len=%u phase=%s mux=%08x div=%08x gate=%08x pll_con3=%08x pll_con8=%08x oscillator=%u\n",
			 mode, len, phases[i], s->top.mux, s->top.div, s->top.gate,
			 s->top.pll_con3, s->top.pll_con8, s->top.oscillator);
	}
}
