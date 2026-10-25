// SPDX-License-Identifier: GPL-2.0-only
/* Zuma minor0 Synopsys eUSB2 PHY. BLKCON and DWC3 have separate owners. */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#define ZUMA_EUSB_RST		0x00
#define ZUMA_EUSB_PHY_RESET	GENMASK(1, 0)
#define ZUMA_EUSB_UTMI_RESET	GENMASK(5, 4)
#define ZUMA_EUSB_COMMON		0x04
#define ZUMA_EUSB_ENABLE		BIT(0)
#define ZUMA_EUSB_FSEL		GENMASK(6, 4)
#define ZUMA_EUSB_REPEATER	BIT(10)
#define ZUMA_EUSB_PLL0		0x08
#define ZUMA_EUSB_FB_DIV		GENMASK(19, 8)
#define ZUMA_EUSB_PLL1		0x0c
#define ZUMA_EUSB_REF_DIV		GENMASK(11, 8)
#define ZUMA_EUSB_TX		0x14
#define ZUMA_EUSB_FSLS_VREF	GENMASK(2, 1)
#define ZUMA_EUSB_TEST		0x20
#define ZUMA_EUSB_IDDQ		BIT(6)
#define ZUMA_UTMI_PHY_CONTROL	0x3eb0
#define ZUMA_UTMI_ISOLATION_BYPASS BIT(0)

struct zuma_eusb2_rate {
	unsigned long rate;
	u32 fsel;
	u32 fb_div;
	u32 ref_div;
};

static const struct zuma_eusb2_rate zuma_eusb2_rates[] = {
	{ 19200000, 0, 368, 0 },
	{ 20000000, 1, 352, 0 },
	{ 24000000, 2, 288, 0 },
	{ 26000000, 3, 263, 0 },
	{ 48000000, 2, 288, 1 },
};

struct zuma_eusb2 {
	struct device *dev;
	void __iomem *base;
	struct regmap *pmu;
	struct clk_bulk_data clks[2];
	struct phy *repeater;
	struct mutex lock; /* Serializes callbacks and forced removal. */
	bool clocks_on;
	bool rate_held;
	bool repeater_initialized;
	bool hw_started;
	bool ready;
	bool removing;
};

/* The domain owner must preserve this inherited isolation prerequisite. */
static int zuma_eusb2_check_isolation(struct zuma_eusb2 *zuma)
{
	unsigned int value;
	int ret;

	ret = regmap_read(zuma->pmu, ZUMA_UTMI_PHY_CONTROL, &value);
	if (ret)
		return ret;

	return value & ZUMA_UTMI_ISOLATION_BYPASS ? 0 : -EACCES;
}

static int zuma_eusb2_update(struct zuma_eusb2 *zuma, u32 offset, u32 mask, u32 value)
{
	u32 reg = readl(zuma->base + offset);

	writel((reg & ~mask) | (value & mask), zuma->base + offset);
	reg = readl(zuma->base + offset);

	return (reg & mask) == (value & mask) ? 0 : -EIO;
}

static int zuma_eusb2_start(struct zuma_eusb2 *zuma, const struct zuma_eusb2_rate *rate)
{
	int ret;

	ret = zuma_eusb2_update(zuma, ZUMA_EUSB_RST,
				ZUMA_EUSB_PHY_RESET | ZUMA_EUSB_UTMI_RESET,
				ZUMA_EUSB_PHY_RESET | ZUMA_EUSB_UTMI_RESET);
	if (ret)
		return ret;
	ret = zuma_eusb2_update(zuma, ZUMA_EUSB_COMMON,
				ZUMA_EUSB_REPEATER | ZUMA_EUSB_FSEL,
				ZUMA_EUSB_REPEATER | FIELD_PREP(ZUMA_EUSB_FSEL, rate->fsel));
	if (ret)
		return ret;
	/* Minor0 keeps the inherited PLL bias and all other analog fields. */
	ret = zuma_eusb2_update(zuma, ZUMA_EUSB_PLL0, ZUMA_EUSB_FB_DIV,
				FIELD_PREP(ZUMA_EUSB_FB_DIV, rate->fb_div));
	if (ret)
		return ret;
	ret = zuma_eusb2_update(zuma, ZUMA_EUSB_PLL1, ZUMA_EUSB_REF_DIV,
				FIELD_PREP(ZUMA_EUSB_REF_DIV, rate->ref_div));
	if (ret)
		return ret;
	ret = zuma_eusb2_update(zuma, ZUMA_EUSB_TX, ZUMA_EUSB_FSLS_VREF, 0);
	if (ret)
		return ret;
	ret = zuma_eusb2_update(zuma, ZUMA_EUSB_TEST, ZUMA_EUSB_IDDQ, 0);
	if (ret)
		return ret;
	ret = zuma_eusb2_update(zuma, ZUMA_EUSB_COMMON, ZUMA_EUSB_ENABLE, 0);
	if (ret)
		return ret;
	usleep_range(10, 20);
	ret = zuma_eusb2_update(zuma, ZUMA_EUSB_RST, BIT(0), 0);
	if (ret)
		return ret;
	usleep_range(10, 20);
	ret = zuma_eusb2_update(zuma, ZUMA_EUSB_COMMON, ZUMA_EUSB_ENABLE,
				ZUMA_EUSB_ENABLE);
	if (ret)
		return ret;
	usleep_range(1000, 1100);
	usleep_range(28, 40);
	usleep_range(2500, 2600);

	return zuma_eusb2_update(zuma, ZUMA_EUSB_RST, ZUMA_EUSB_UTMI_RESET, 0);
}

/* The controller must stop using UTMI before exit. Keep dependencies on error. */
static int zuma_eusb2_cleanup(struct zuma_eusb2 *zuma)
{
	int ret;

	zuma->ready = false;
	if (zuma->hw_started) {
		ret = zuma_eusb2_check_isolation(zuma);
		if (ret)
			return ret;
		usleep_range(2500, 2600);
		ret = zuma_eusb2_update(zuma, ZUMA_EUSB_COMMON, ZUMA_EUSB_ENABLE, 0);
		if (ret)
			return ret;
		ret = zuma_eusb2_update(zuma, ZUMA_EUSB_RST,
					ZUMA_EUSB_PHY_RESET | ZUMA_EUSB_UTMI_RESET,
					ZUMA_EUSB_PHY_RESET | ZUMA_EUSB_UTMI_RESET);
		if (ret)
			return ret;
		ret = zuma_eusb2_update(zuma, ZUMA_EUSB_TEST, ZUMA_EUSB_IDDQ, ZUMA_EUSB_IDDQ);
		if (ret)
			return ret;
		zuma->hw_started = false;
	}
	if (zuma->repeater_initialized) {
		ret = phy_exit(zuma->repeater);
		if (ret)
			return ret;
		zuma->repeater_initialized = false;
	}
	if (zuma->clocks_on) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(zuma->clks), zuma->clks);
		zuma->clocks_on = false;
	}
	if (zuma->rate_held) {
		clk_rate_exclusive_put(zuma->clks[0].clk);
		zuma->rate_held = false;
	}

	return 0;
}

static int zuma_eusb2_init(struct phy *phy)
{
	struct zuma_eusb2 *zuma = phy_get_drvdata(phy);
	const struct zuma_eusb2_rate *rate = NULL;
	unsigned long frequency;
	unsigned int i;
	int ret, cleanup_ret;

	mutex_lock(&zuma->lock);
	if (zuma->removing) {
		ret = -ENODEV;
		goto out;
	}
	ret = zuma_eusb2_cleanup(zuma);
	if (ret)
		goto out;
	ret = clk_rate_exclusive_get(zuma->clks[0].clk);
	if (ret)
		goto out;
	zuma->rate_held = true;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(zuma->clks), zuma->clks);
	if (ret)
		goto cleanup;
	zuma->clocks_on = true;
	frequency = clk_get_rate(zuma->clks[0].clk);
	for (i = 0; i < ARRAY_SIZE(zuma_eusb2_rates); i++)
		if (zuma_eusb2_rates[i].rate == frequency)
			rate = &zuma_eusb2_rates[i];
	if (!rate) {
		ret = -EINVAL;
		goto cleanup;
	}
	ret = zuma_eusb2_check_isolation(zuma);
	if (ret)
		goto cleanup;
	ret = phy_init(zuma->repeater);
	if (ret)
		goto cleanup;
	zuma->repeater_initialized = true;
	zuma->hw_started = true;
	ret = zuma_eusb2_start(zuma, rate);
	if (ret)
		goto cleanup;
	zuma->ready = true;
	goto out;

cleanup:
	cleanup_ret = zuma_eusb2_cleanup(zuma);
	if (cleanup_ret)
		dev_err(zuma->dev, "init failed: %d; cleanup failed: %d\n", ret, cleanup_ret);
out:
	mutex_unlock(&zuma->lock);
	return ret;
}

static int zuma_eusb2_exit(struct phy *phy)
{
	struct zuma_eusb2 *zuma = phy_get_drvdata(phy);
	int ret;

	mutex_lock(&zuma->lock);
	ret = zuma_eusb2_cleanup(zuma);
	mutex_unlock(&zuma->lock);

	return ret;
}

static int zuma_eusb2_power_on(struct phy *phy)
{
	struct zuma_eusb2 *zuma = phy_get_drvdata(phy);
	int ret;

	/* Consumers can ignore failed exit, then skip init via its retained count. */
	mutex_lock(&zuma->lock);
	ret = zuma->ready && !zuma->removing ? 0 : -EUCLEAN;
	if (!ret) {
		ret = zuma_eusb2_check_isolation(zuma);
		if (ret)
			zuma->ready = false;
	}
	mutex_unlock(&zuma->lock);

	return ret;
}

static int zuma_eusb2_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	return mode == PHY_MODE_USB_DEVICE && !submode ? 0 : -EOPNOTSUPP;
}

static const struct phy_ops zuma_eusb2_ops = {
	.init = zuma_eusb2_init,
	.exit = zuma_eusb2_exit,
	.power_on = zuma_eusb2_power_on,
	.set_mode = zuma_eusb2_set_mode,
	.owner = THIS_MODULE,
};

static void zuma_eusb2_put_domain(void *data)
{
	pm_runtime_put_noidle(data);
}

static int zuma_eusb2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct zuma_eusb2 *zuma;
	struct resource *res;
	struct phy *phy;
	unsigned int i;
	int ret;

	if (!dev->of_node || !of_property_read_bool(dev->of_node, "power-domains"))
		return -EINVAL;
	if (!dev->pm_domain)
		return -EPROBE_DEFER;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x11110000 || resource_size(res) != 0x200 ||
	    platform_get_resource(pdev, IORESOURCE_MEM, 1))
		return -EINVAL;
	zuma = devm_kzalloc(dev, sizeof(*zuma), GFP_KERNEL);
	if (!zuma)
		return -ENOMEM;
	zuma->dev = dev;
	mutex_init(&zuma->lock);
	zuma->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(zuma->base))
		return PTR_ERR(zuma->base);
	zuma->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(zuma->pmu))
		return dev_err_probe(dev, PTR_ERR(zuma->pmu), "failed to get PMU\n");
	zuma->clks[0].id = "ref";
	zuma->clks[1].id = "bus";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(zuma->clks), zuma->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");
	for (i = 0; i < ARRAY_SIZE(zuma->clks); i++)
		if (IS_ERR_OR_NULL(zuma->clks[i].clk))
			return -ENODEV;
	zuma->repeater = devm_of_phy_get(dev, dev->of_node, "repeater");
	if (IS_ERR_OR_NULL(zuma->repeater))
		return dev_err_probe(dev, zuma->repeater ? PTR_ERR(zuma->repeater) : -ENODEV,
				     "failed to get required repeater\n");
	/* Platform core attaches genpd; retain real power until forced detach. */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	ret = devm_add_action_or_reset(dev, zuma_eusb2_put_domain, dev);
	if (ret)
		return ret;
	phy = devm_phy_create(dev, NULL, &zuma_eusb2_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	phy_set_drvdata(phy, zuma);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	if (IS_ERR(provider))
		return PTR_ERR(provider);
	platform_set_drvdata(pdev, zuma);

	return 0;
}

static void zuma_eusb2_remove(struct platform_device *pdev)
{
	struct zuma_eusb2 *zuma = platform_get_drvdata(pdev);
	int ret;

	mutex_lock(&zuma->lock);
	zuma->removing = true;
	ret = zuma_eusb2_cleanup(zuma);
	if (ret)
		dev_err(zuma->dev,
			"forced removal cleanup failed: %d; resources unresolved\n", ret);
	mutex_unlock(&zuma->lock);
}

static const struct of_device_id zuma_eusb2_match[] = {
	{ .compatible = "google,zuma-eusb2-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, zuma_eusb2_match);

static struct platform_driver zuma_eusb2_driver = {
	.probe = zuma_eusb2_probe,
	.remove = zuma_eusb2_remove,
	.driver = {
		.name = "zuma-eusb2-phy",
		.of_match_table = zuma_eusb2_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(zuma_eusb2_driver);

MODULE_DESCRIPTION("Zuma minor0 eUSB2 PHY with checked inherited isolation");
MODULE_LICENSE("GPL");
