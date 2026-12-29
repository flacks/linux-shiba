// SPDX-License-Identifier: GPL-2.0-only
/* Samsung S2MPG14 regulators for Shiba USB and touch. */

#include <linux/bitops.h>
#include <linux/mfd/samsung/core.h>
#include <linux/mfd/samsung/s2mpg14.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <linux/soc/samsung/shiba.h>

static const struct regulator_ops s2mpg14_ldo_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
};

#define S2MPG14_LDO(_id, _name, _min, _step, _reg, _mask, _count, _ereg, _emask) \
[_id] = { \
	.name = _name, \
	.id = _id, \
	.ops = &s2mpg14_ldo_ops, \
	.type = REGULATOR_VOLTAGE, \
	.owner = THIS_MODULE, \
	.min_uV = _min, \
	.uV_step = _step, \
	.n_voltages = _count, \
	.vsel_reg = _reg, \
	.vsel_mask = _mask, \
	.enable_reg = _ereg, \
	.enable_mask = _emask, \
	.enable_time = 128, \
}

/*
 * enable_val remains zero: enable selects normal mode (the full mask), while
 * is_enabled accepts any programmed nonzero mode. This does not measure the
 * physical output when an external control signal owns the rail.
 */
static const struct regulator_desc s2mpg14_regulators[] = {
	S2MPG14_LDO(S2MPG14_LDO8M, "ldo8m", 300000, 12500, S2MPG14_PMIC_L8CTRL, GENMASK(6, 0), 128,
		    S2MPG14_PMIC_LDO_CTRL1, GENMASK(1, 0)),
	S2MPG14_LDO(S2MPG14_LDO9M, "ldo9m", 725000, 12500, S2MPG14_PMIC_L9CTRL, GENMASK(5, 0), 64,
		    S2MPG14_PMIC_L9CTRL, GENMASK(7, 6)),
	S2MPG14_LDO(S2MPG14_LDO19M, "ldo19m", 1800000, 25000, S2MPG14_PMIC_L19CTRL, GENMASK(5, 0), 64,
		    S2MPG14_PMIC_L19CTRL, GENMASK(7, 6)),
	/* Touch rails: VLDO4M avdd, VLDO25M vdd (vendor voltage groups 5 and 4). */
	S2MPG14_LDO(S2MPG14_LDO4M, "ldo4m", 1800000, 25000, S2MPG14_PMIC_L4CTRL, GENMASK(5, 0), 64,
		    S2MPG14_PMIC_L4CTRL, GENMASK(7, 6)),
	S2MPG14_LDO(S2MPG14_LDO25M, "ldo25m", 700000, 25000, S2MPG14_PMIC_L25CTRL, GENMASK(5, 0), 64,
		    S2MPG14_PMIC_L25CTRL, GENMASK(7, 6)),
};

static void s2mpg14_regulator_node_put(void *data)
{
	of_node_put(data);
}

#ifdef CONFIG_SHIBA_RAM_TOUCH_PROVIDER
/* Validate both constraints before the core can act on either supply. */
static bool shiba_ram_supply(const struct regulator_config *config, int uv)
{
	const struct regulation_constraints *c;

	if (!config->init_data)
		return false;
	c = &config->init_data->constraints;
	return c->min_uV == uv && c->max_uV == uv && !c->boot_on && !c->always_on;
}
#endif

static int s2mpg14_regulator_probe(struct platform_device *pdev)
{
	struct regulator_config config[ARRAY_SIZE(s2mpg14_regulators)] = {};
	struct device *dev = &pdev->dev;
	struct sec_pmic_dev *pmic = dev_get_drvdata(dev->parent);
	struct device_node *regulators __free(device_node) = NULL;
	const struct regulator_desc *desc;
	struct regulator_dev *rdev;
	unsigned int count = 0, i;
	bool stock;
	int index, ret;

	if (!pmic || pmic->device_type != S2MPG14 || !pmic->regmap_pmic)
		return -ENODEV;

	regulators = of_get_child_by_name(dev->parent->of_node, "regulators");
	if (!of_device_is_available(regulators))
		return -ENODEV;

	stock = of_device_is_compatible(dev->parent->of_node, "samsung,s2mpg14mfd");
	/* Parse the supported node set before registration can apply constraints. */
	for_each_available_child_of_node_scoped(regulators, child) {
		index = s2mpg14_regulator_id_from_node(child, stock);
		if (index < 0 || of_property_present(child, "regulator-compatible"))
			return dev_err_probe(dev, -EINVAL, "Unsupported regulator %pOFn\n", child);
		if (config[index].init_data)
			return dev_err_probe(dev, -EINVAL, "Duplicate regulator %pOFn\n", child);

		desc = &s2mpg14_regulators[index];
		config[index].init_data = of_get_regulator_init_data(dev, child, desc);
		if (!config[index].init_data)
			return dev_err_probe(dev, -EINVAL, "Invalid regulator %pOFn\n", child);
		config[index].dev = dev->parent;
		config[index].regmap = pmic->regmap_pmic;
		config[index].of_node = of_node_get(child);
		ret = devm_add_action_or_reset(dev, s2mpg14_regulator_node_put,
					       config[index].of_node);
		if (ret)
			return ret;
		count++;
	}
	if (!count)
		return -ENODEV;
#ifdef CONFIG_SHIBA_RAM_TOUCH_PROVIDER
	if (!stock || count != 2 || !shiba_ram_supply(&config[S2MPG14_LDO4M], 3300000) ||
	    !shiba_ram_supply(&config[S2MPG14_LDO25M], 1800000))
		return -EINVAL;
#endif

	/* Register exactly the parsed set, retaining nodes until devres teardown. */
	for (i = 0; i < ARRAY_SIZE(config); i++) {
		if (!config[i].of_node)
			continue;
		rdev = devm_regulator_register(dev, &s2mpg14_regulators[i], &config[i]);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev), "Failed to register %pOFn\n",
					     config[i].of_node);
#ifdef CONFIG_SHIBA_RAM_TOUCH_PROVIDER
		pr_info("shiba-ram-acpm: registered %pOFn\n", config[i].of_node);
#endif
	}

#ifdef CONFIG_SHIBA_RAM_TOUCH_PROVIDER
	return shiba_ram_acpm_provider_probe(pdev);
#else
	return 0;
#endif
}

static const struct platform_device_id s2mpg14_regulator_id[] = {
	{ "s2mpg14-regulator" },
	{ }
};
MODULE_DEVICE_TABLE(platform, s2mpg14_regulator_id);

static struct platform_driver s2mpg14_regulator_driver = {
	.driver.name = "s2mpg14-regulator",
#ifdef CONFIG_SHIBA_RAM_TOUCH_PROVIDER
	.driver.suppress_bind_attrs = true,
#endif
	.probe = s2mpg14_regulator_probe,
	.id_table = s2mpg14_regulator_id,
};
module_platform_driver(s2mpg14_regulator_driver);

MODULE_DESCRIPTION("Samsung S2MPG14 LDO regulator driver");
MODULE_LICENSE("GPL");
