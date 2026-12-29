// SPDX-License-Identifier: GPL-2.0-only
/* Fixed S2MPG14 register checks in the isolated Shiba timer test. */
#include <linux/device.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/mfd/samsung/core.h>
#include <linux/mfd/samsung/s2mpg14.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/soc/samsung/shiba.h>

struct shiba_ram_acpm {
#ifdef CONFIG_SHIBA_RAM_ACPM_MFD
	struct regmap *common;
#ifdef CONFIG_SHIBA_RAM_TOUCH_RAILS
	struct regmap *pmic;
	unsigned int ldo4;
	unsigned int ldo25;
#endif
#else
	struct acpm_handle *handle;
#endif
	unsigned int step;
	bool failed;
};

#ifdef CONFIG_SHIBA_RAM_TOUCH_RAILS
/* Bits 7:6 select the mode and 5:0 select the voltage on both supplies. */
static noinline int shiba_ram_touch_rails(struct shiba_ram_acpm *test)
{
	unsigned int ldo4, ldo25;
	int ret;

	if (!shiba_ram_acpm_ready(test->step))
		return -EBUSY;
	ret = regmap_read(test->pmic, S2MPG14_PMIC_L4CTRL, &ldo4);
	if (ret)
		return ret;
	if (!shiba_ram_acpm_ready(test->step))
		return -EBUSY;
	ret = regmap_read(test->pmic, S2MPG14_PMIC_L25CTRL, &ldo25);
	if (ret)
		return ret;
	if (!shiba_ram_acpm_ready(test->step))
		return -EBUSY;

	pr_info("shiba-ram-acpm: touch step=%u ldo4=0x%02x ldo25=0x%02x\n",
		test->step, ldo4, ldo25);
#ifdef CONFIG_SHIBA_RAM_TOUCH_INPUT
	if (ldo4 != 0xfc || ldo25 != 0xec || !shiba_ram_input_ready(test->step, true))
		return -EIO;
#endif
	if (ldo4 > 0xff || ldo25 > 0xff)
		return -EIO;
	if (!test->step) {
		test->ldo4 = ldo4;
		test->ldo25 = ldo25;
	} else if (test->ldo4 != ldo4 || test->ldo25 != ldo25) {
		return -EIO;
	}
	return 0;
}
#endif

static ssize_t shiba_ram_acpm_id_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct shiba_ram_acpm *test = dev_get_drvdata(dev);
#ifdef CONFIG_SHIBA_RAM_ACPM_MFD
	unsigned int id = 0;
#else
	struct acpm_handle *handle = test->handle;
	u8 id = 0;
#endif
	int ret;

	if (test->failed)
		return -EIO;
#ifdef CONFIG_SHIBA_RAM_TOUCH_INPUT
	if (test->step == 3) {
		unsigned int ldo4, ldo25;

		/* One final readback after unbinding the input driver. */
		test->failed = true;
		if (!shiba_ram_acpm_ready(2) || !shiba_ram_input_ready(2, false) ||
		    regmap_read(test->pmic, S2MPG14_PMIC_L4CTRL, &ldo4) || ldo4 != 0x3c ||
		    !shiba_ram_acpm_ready(2) ||
		    regmap_read(test->pmic, S2MPG14_PMIC_L25CTRL, &ldo25) || ldo25 != 0x2c ||
		    !shiba_ram_acpm_ready(2))
			return -EIO;
		return sysfs_emit(buf, "off\n");
	}
#endif
	if (!shiba_ram_acpm_ready(test->step))
		return -EBUSY;

	/* IPC2, common bank, Speedy channel 0. Never retry a failed request. */
#ifdef CONFIG_SHIBA_RAM_ACPM_MFD
	ret = regmap_read(test->common, S2MPG14_COMMON_CHIPID, &id);
#else
	ret = handle->ops->pmic.read_reg(handle, 2, 0, S2MPG14_COMMON_CHIPID, 0, &id);
#endif
	if (ret || id != 0x03) {
		test->failed = true;
		return ret ?: -ENODEV;
	}
#ifdef CONFIG_SHIBA_RAM_TOUCH_RAILS
	ret = shiba_ram_touch_rails(test);
	if (ret) {
		test->failed = true;
		return ret;
	}
	test->step++;
	return sysfs_emit(buf, "match rails\n");
#else
	test->step++;
	return sysfs_emit(buf, "match\n");
#endif
}
static DEVICE_ATTR_RO(shiba_ram_acpm_id);

static struct attribute *shiba_ram_acpm_attrs[] = {
	&dev_attr_shiba_ram_acpm_id.attr,
	NULL,
};
ATTRIBUTE_GROUPS(shiba_ram_acpm);

#ifdef CONFIG_SHIBA_RAM_TOUCH_PROVIDER
int shiba_ram_acpm_provider_probe(struct platform_device *pdev)
#else
static int shiba_ram_acpm_probe(struct platform_device *pdev)
#endif
{
	struct device_node *bus __free(device_node) =
		of_find_node_by_path("/acpm_mfd_bus@15500000");
	struct device_node *pmic __free(device_node) = NULL;
	struct device_node *ipc __free(device_node) = NULL;
	struct device *dev = &pdev->dev;
#ifdef CONFIG_SHIBA_RAM_ACPM_MFD
	struct sec_pmic_dev *parent;
#endif
	struct shiba_ram_acpm *test;
	u32 reg;

	/* Bind only the main ACPM bus. The second bus has a different PMIC. */
	if (!of_machine_is_compatible("google,ZUMA SHIBA") || !bus)
		return -ENODEV;

	pmic = of_get_next_available_child(bus, NULL);
	if (!pmic || !of_device_is_compatible(pmic, "samsung,s2mpg14mfd") ||
	    of_property_read_u32(pmic, "reg", &reg) || reg != 0x1f)
		return -ENODEV;

	ipc = of_find_node_by_path("/acpm_ipc");
	if (!of_device_is_available(ipc) || !of_device_is_compatible(ipc, "google,gs-acpm-ipc") ||
	    of_property_present(ipc, "mboxes"))
		return -ENODEV;

#ifdef CONFIG_SHIBA_RAM_ACPM_MFD
	if (!dev->parent || dev->parent->of_node != pmic)
		return -ENODEV;
	parent = dev_get_drvdata(dev->parent);
	if (!parent || parent->device_type != S2MPG14 || parent->irq)
		return -ENODEV;
#else
	if (dev->of_node != bus)
		return -ENODEV;
#endif

	test = devm_kzalloc(dev, sizeof(*test), GFP_KERNEL);
	if (!test)
		return -ENOMEM;
#ifdef CONFIG_SHIBA_RAM_ACPM_MFD
	test->common = dev_get_regmap(dev->parent, "common");
	if (!test->common)
		return -ENODEV;
#ifdef CONFIG_SHIBA_RAM_TOUCH_RAILS
	test->pmic = parent->regmap_pmic;
	if (!test->pmic || test->pmic == test->common)
		return -ENODEV;
#endif
	pr_info("shiba-ram-acpm: S2MPG14 common map ready\n");
#else
	test->handle = devm_acpm_get_by_node(dev, ipc);
	if (IS_ERR(test->handle))
		return dev_err_probe(dev, PTR_ERR(test->handle), "ACPM unavailable\n");
#endif
	platform_set_drvdata(pdev, test);
#ifdef CONFIG_SHIBA_RAM_TOUCH_PROVIDER
	return devm_device_add_group(dev, shiba_ram_acpm_groups[0]);
#else
	return 0;
#endif
}

#ifndef CONFIG_SHIBA_RAM_TOUCH_PROVIDER
#ifndef CONFIG_SHIBA_RAM_ACPM_MFD
static const struct of_device_id shiba_ram_acpm_match[] = {
	{ .compatible = "google,i2c-acpm" },
	{}
};
#endif

static struct platform_driver shiba_ram_acpm_driver = {
	.probe = shiba_ram_acpm_probe,
	.driver = {
#ifdef CONFIG_SHIBA_RAM_ACPM_MFD
		.name = "s2mpg14-regulator",
#else
		.name = "shiba-ram-acpm",
		.of_match_table = shiba_ram_acpm_match,
#endif
		.dev_groups = shiba_ram_acpm_groups,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(shiba_ram_acpm_driver);
#endif
