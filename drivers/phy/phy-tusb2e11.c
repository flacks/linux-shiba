// SPDX-License-Identifier: GPL-2.0-only
/* TI TUSB2E11 B0/B1 eUSB2 repeater. No board-specific tuning or role policy. */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define TUSB2E11_REV_ID		0xb0
#define TUSB2E11_GLOBAL_CONFIG	0xb2
#define TUSB2E11_SOFT_RST		BIT(7)
#define TUSB2E11_DISABLE_P1	BIT(6)
#define TUSB2E11_GPIO2_CONFIG	(BIT(4) | BIT(3))
#define TUSB2E11_READY_US		3000

enum tusb2e11_supply_state {
	TUSB2E11_SUPPLY_OFF,
	TUSB2E11_SUPPLY_ON,
	TUSB2E11_SUPPLY_UNCERTAIN,
};

struct tusb2e11 {
	struct device *dev;
	struct regmap *regmap;
	struct regulator *supplies[2];
	enum tusb2e11_supply_state supply_state[2];
	struct gpio_desc *reset;
	struct mutex lock; /* Serializes PHY callbacks and forced removal. */
	bool reset_output;
	bool port_maybe_enabled;
	bool power_fault;
	bool removing;
};

/* Never replay the write-one reset trigger or sampled reserved bits. */
static int tusb2e11_set_disabled(struct tusb2e11 *tusb, bool disabled)
{
	unsigned int value, expected;
	int ret;

	ret = regmap_read(tusb->regmap, TUSB2E11_GLOBAL_CONFIG, &value);
	if (ret)
		return ret;
	if (value & TUSB2E11_SOFT_RST)
		return -EBUSY;

	expected = value & TUSB2E11_GPIO2_CONFIG;
	if (disabled)
		expected |= TUSB2E11_DISABLE_P1;
	ret = regmap_write(tusb->regmap, TUSB2E11_GLOBAL_CONFIG, expected);
	if (ret)
		return ret;
	ret = regmap_read(tusb->regmap, TUSB2E11_GLOBAL_CONFIG, &value);
	if (ret)
		return ret;
	if ((value & (TUSB2E11_SOFT_RST | TUSB2E11_DISABLE_P1 |
		      TUSB2E11_GPIO2_CONFIG)) != expected)
		return -EIO;

	return 0;
}

static int tusb2e11_release_supplies(struct tusb2e11 *tusb)
{
	int i, ret;

	for (i = ARRAY_SIZE(tusb->supplies) - 1; i >= 0; i--) {
		if (tusb->supply_state[i] != TUSB2E11_SUPPLY_ON)
			continue;
		ret = regulator_disable(tusb->supplies[i]);
		if (ret) {
			/* The core may already have consumed our reference. */
			tusb->supply_state[i] = TUSB2E11_SUPPLY_UNCERTAIN;
			tusb->power_fault = true;
			dev_err(tusb->dev, "supply %d disable failed: %d; power ownership uncertain\n",
				i, ret);
			return ret;
		}
		tusb->supply_state[i] = TUSB2E11_SUPPLY_OFF;
	}

	return 0;
}

/* Caller must stop the link first: DISABLE_P1 may wait for disconnect. */
static int tusb2e11_cleanup(struct tusb2e11 *tusb)
{
	int ret;

	if (tusb->power_fault)
		return -EUCLEAN;
	if (tusb->port_maybe_enabled) {
		ret = tusb2e11_set_disabled(tusb, true);
		if (ret)
			return ret;
		tusb->port_maybe_enabled = false;
	}
	if (tusb->reset_output) {
		ret = gpiod_set_value_cansleep(tusb->reset, 1);
		if (ret)
			return ret;
	}

	return tusb2e11_release_supplies(tusb);
}

static int tusb2e11_init(struct phy *phy)
{
	struct tusb2e11 *tusb = phy_get_drvdata(phy);
	unsigned int revision;
	unsigned int i;
	int ret, cleanup_ret;

	mutex_lock(&tusb->lock);
	if (tusb->removing) {
		ret = -ENODEV;
		goto out;
	}
	/* Failed init does not get phy_exit(); recover known retained state. */
	ret = tusb2e11_cleanup(tusb);
	if (ret)
		goto out;
	if (tusb->reset) {
		ret = gpiod_direction_output(tusb->reset, 1);
		if (ret)
			goto out;
		tusb->reset_output = true;
	}
	for (i = 0; i < ARRAY_SIZE(tusb->supplies); i++) {
		ret = regulator_enable(tusb->supplies[i]);
		if (ret) {
			/* No successful local reference; upstream rollback can fail. */
			cleanup_ret = tusb2e11_release_supplies(tusb);
			tusb->power_fault = true;
			dev_err(tusb->dev, "supply %u enable failed: %d (cleanup %d); power state uncertain\n",
				i, ret, cleanup_ret);
			goto out;
		}
		tusb->supply_state[i] = TUSB2E11_SUPPLY_ON;
	}
	if (tusb->reset_output) {
		/* RESETB must remain asserted at least 10 us while powered. */
		usleep_range(10, 20);
		ret = gpiod_set_value_cansleep(tusb->reset, 0);
		if (ret)
			goto cleanup;
	}
	/* Later of valid supplies and RESETB deassertion, datasheet t(RH_READY). */
	usleep_range(TUSB2E11_READY_US, TUSB2E11_READY_US + 500);
	ret = regmap_read(tusb->regmap, TUSB2E11_REV_ID, &revision);
	if (ret)
		goto cleanup;
	if (revision != 0x02 && revision != 0x03) {
		ret = -ENODEV;
		goto cleanup;
	}
	/* An error from the following write need not mean it was rejected. */
	tusb->port_maybe_enabled = true;
	ret = tusb2e11_set_disabled(tusb, false);
	if (ret)
		goto cleanup;
	goto out;

cleanup:
	cleanup_ret = tusb2e11_cleanup(tusb);
	if (cleanup_ret)
		dev_err(tusb->dev, "init failed: %d; cleanup failed: %d\n", ret, cleanup_ret);
out:
	mutex_unlock(&tusb->lock);
	return ret;
}

static int tusb2e11_exit(struct phy *phy)
{
	struct tusb2e11 *tusb = phy_get_drvdata(phy);
	int ret;

	mutex_lock(&tusb->lock);
	ret = tusb2e11_cleanup(tusb);
	mutex_unlock(&tusb->lock);

	/* On failure the PHY core keeps init_count; caller must resolve exit. */
	return ret;
}

static const struct phy_ops tusb2e11_ops = {
	.init = tusb2e11_init,
	.exit = tusb2e11_exit,
	.owner = THIS_MODULE,
};

static bool tusb2e11_readable_reg(struct device *dev, unsigned int reg)
{
	return reg == TUSB2E11_REV_ID || reg == TUSB2E11_GLOBAL_CONFIG;
}

static bool tusb2e11_writeable_reg(struct device *dev, unsigned int reg)
{
	return reg == TUSB2E11_GLOBAL_CONFIG;
}

static const struct regmap_config tusb2e11_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = TUSB2E11_GLOBAL_CONFIG,
	.readable_reg = tusb2e11_readable_reg,
	.writeable_reg = tusb2e11_writeable_reg,
	.cache_type = REGCACHE_NONE,
};

static int tusb2e11_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct phy_provider *provider;
	struct device_node *supply;
	struct tusb2e11 *tusb;
	struct phy *phy;
	unsigned int i;
	static const char * const names[] = { "vdd1v8", "vdd3v3" };
	static const char * const properties[] = { "vdd1v8-supply", "vdd3v3-supply" };

	tusb = devm_kzalloc(dev, sizeof(*tusb), GFP_KERNEL);
	if (!tusb)
		return -ENOMEM;
	tusb->dev = dev;
	mutex_init(&tusb->lock);
	/* Explicit real supply references prevent regulator dummy fallback. */
	for (i = 0; i < ARRAY_SIZE(tusb->supplies); i++) {
		supply = of_parse_phandle(dev->of_node, properties[i], 0);
		if (!supply)
			return dev_err_probe(dev, -EINVAL, "missing %s\n", properties[i]);
		of_node_put(supply);
		tusb->supplies[i] = devm_regulator_get(dev, names[i]);
		if (IS_ERR(tusb->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(tusb->supplies[i]),
					     "failed to get %s\n", names[i]);
	}
	tusb->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(tusb->reset))
		return dev_err_probe(dev, PTR_ERR(tusb->reset), "failed to get reset\n");
	tusb->regmap = devm_regmap_init_i2c(client, &tusb2e11_regmap_config);
	if (IS_ERR(tusb->regmap))
		return dev_err_probe(dev, PTR_ERR(tusb->regmap), "failed to create regmap\n");
	phy = devm_phy_create(dev, NULL, &tusb2e11_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "failed to create PHY\n");
	phy_set_drvdata(phy, tusb);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	if (IS_ERR(provider))
		return dev_err_probe(dev, PTR_ERR(provider), "failed to register provider\n");
	i2c_set_clientdata(client, tusb);

	return 0;
}

static void tusb2e11_remove(struct i2c_client *client)
{
	struct tusb2e11 *tusb = i2c_get_clientdata(client);
	int ret, reset_ret;

	mutex_lock(&tusb->lock);
	tusb->removing = true;
	ret = tusb2e11_cleanup(tusb);
	if (ret && tusb->reset_output) {
		/* Best effort on forced removal, not an exit-error recovery claim. */
		reset_ret = gpiod_set_value_cansleep(tusb->reset, 1);
		if (!reset_ret) {
			usleep_range(10, 20);
			tusb->port_maybe_enabled = false;
			if (!tusb->power_fault)
				ret = tusb2e11_release_supplies(tusb);
		} else {
			dev_err(tusb->dev, "reset during removal failed: %d\n", reset_ret);
		}
	}
	if (ret)
		dev_err(tusb->dev,
			"removal cleanup failed: %d; unresolved power/reference state\n", ret);
	mutex_unlock(&tusb->lock);
}

static const struct of_device_id tusb2e11_of_match[] = {
	{ .compatible = "ti,tusb2e11" },
	{ }
};
MODULE_DEVICE_TABLE(of, tusb2e11_of_match);

static struct i2c_driver tusb2e11_driver = {
	.driver = {
		.name = "tusb2e11",
		.of_match_table = tusb2e11_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = tusb2e11_probe,
	.remove = tusb2e11_remove,
};
module_i2c_driver(tusb2e11_driver);

MODULE_DESCRIPTION("TI TUSB2E11 eUSB2 repeater PHY driver");
MODULE_LICENSE("GPL");
