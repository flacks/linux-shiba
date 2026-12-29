// SPDX-License-Identifier: GPL-2.0-only
/* Read the Goodix resources without changing reset or enabling either supply. */
#define pr_fmt(fmt) "shiba-ram-consumer: " fmt

#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/samsung/shiba.h>

struct shiba_ram_consumer {
	struct regulator *avdd;
	struct regulator *vddio;
	struct gpio_desc *reset;
	unsigned int step;
	int raw;
	bool failed;
};

#ifdef CONFIG_SHIBA_RAM_TOUCH_RESET
static int shiba_ram_check_reset(struct shiba_ram_consumer *test, int raw)
{
	unsigned int step = test->step;
	int before, after;

	if (raw)
		return -EIO;
	before = gpiod_get_direction(test->reset);
	if (before != 0 && (step || before != 1))
		return -EIO;
	/* Logical assertion drives active-low reset to the sampled level. */
	if (!step && (!shiba_ram_acpm_ready(step) ||
		      gpiod_direction_output(test->reset, 1)))
		return -EIO;
	if (!shiba_ram_acpm_ready(step))
		return -EIO;
	after = gpiod_get_direction(test->reset);
	if (after || !shiba_ram_acpm_ready(step) ||
	    gpiod_get_raw_value_cansleep(test->reset) != 0 ||
	    !shiba_ram_acpm_ready(step))
		return -EIO;
	pr_info("reset step=%u before=%d after=0 raw=0\n", step, before);
	return 0;
}
#endif

static ssize_t shiba_ram_consumer_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct shiba_ram_consumer *test = dev_get_drvdata(dev);
	unsigned int step = test->step;
	int raw, avdd, vddio;

	/* Only the single-threaded RAM init can consume each checkpoint. */
	if (test->failed || !shiba_ram_acpm_ready(step))
		return -EPERM;
	test->failed = true;
	raw = gpiod_get_raw_value_cansleep(test->reset);
	if ((raw != 0 && raw != 1) || (step && raw != test->raw))
		return -EIO;
	if (!shiba_ram_acpm_ready(step) || regulator_is_enabled(test->avdd) ||
	    !shiba_ram_acpm_ready(step) || regulator_is_enabled(test->vddio) ||
	    !shiba_ram_acpm_ready(step))
		return -EIO;
	avdd = regulator_get_voltage(test->avdd);
	if (avdd != 3300000 || !shiba_ram_acpm_ready(step))
		return -EIO;
	vddio = regulator_get_voltage(test->vddio);
	if (vddio != 1800000 || !shiba_ram_acpm_ready(step))
		return -EIO;
#ifdef CONFIG_SHIBA_RAM_TOUCH_RESET
	if (shiba_ram_check_reset(test, raw))
		return -EIO;
#endif

	pr_info("step=%u reset_raw=%d avdd_uv=%d vddio_uv=%d enabled=0\n",
		step, raw, avdd, vddio);
	test->raw = raw;
	test->step++;
	test->failed = false;
#ifdef CONFIG_SHIBA_RAM_TOUCH_RESET
	return sysfs_emit(buf, "output-low\n");
#else
	return sysfs_emit(buf, "match\n");
#endif
}
static DEVICE_ATTR_RO(shiba_ram_consumer);

static struct attribute *shiba_ram_consumer_attrs[] = {
	&dev_attr_shiba_ram_consumer.attr,
	NULL,
};
ATTRIBUTE_GROUPS(shiba_ram_consumer);

static int shiba_ram_consumer_probe(struct platform_device *pdev)
{
	struct device_node *node __free(device_node) =
		of_find_node_by_path("/shiba-ram-consumer");
	struct device *dev = &pdev->dev;
	struct shiba_ram_consumer *test;

	if (!of_machine_is_compatible("google,ZUMA SHIBA") ||
	    !shiba_spi20_adapter_ready() || !node || node != dev->of_node)
		return -ENODEV;
	test = devm_kzalloc(dev, sizeof(*test), GFP_KERNEL);
	if (!test)
		return -ENOMEM;
	/* Both handles are mandatory. Do not accept a dummy regulator. */
	test->avdd = devm_regulator_get_optional(dev, "avdd");
	if (IS_ERR(test->avdd))
		return PTR_ERR(test->avdd);
	test->vddio = devm_regulator_get_optional(dev, "vddio");
	if (IS_ERR(test->vddio))
		return PTR_ERR(test->vddio);
	test->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(test->reset))
		return PTR_ERR(test->reset);
	if (!gpiod_is_active_low(test->reset))
		return -EINVAL;
	platform_set_drvdata(pdev, test);
	pr_info("acquired GPP21-2 active-low AVDD VDDIO\n");
	return 0;
}

static const struct of_device_id shiba_ram_consumer_match[] = {
	{ .compatible = "google,shiba-ram-consumer" },
	{}
};

static struct platform_driver shiba_ram_consumer_driver = {
	.probe = shiba_ram_consumer_probe,
	.driver = {
		.name = "shiba-ram-consumer",
		.of_match_table = shiba_ram_consumer_match,
		.dev_groups = shiba_ram_consumer_groups,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(shiba_ram_consumer_driver);
