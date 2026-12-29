// SPDX-License-Identifier: GPL-2.0-only
/* Fixed S2MPG14 identity checks in the isolated Shiba timer test. */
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
#else
	struct acpm_handle *handle;
#endif
	unsigned int step;
	bool failed;
};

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

	if (!shiba_ram_acpm_ready(test->step))
		return -EBUSY;
	if (test->failed)
		return -EIO;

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
	test->step++;
	return sysfs_emit(buf, "match\n");
}
static DEVICE_ATTR_RO(shiba_ram_acpm_id);

static struct attribute *shiba_ram_acpm_attrs[] = {
	&dev_attr_shiba_ram_acpm_id.attr,
	NULL,
};
ATTRIBUTE_GROUPS(shiba_ram_acpm);

static int shiba_ram_acpm_probe(struct platform_device *pdev)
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
	pr_info("shiba-ram-acpm: S2MPG14 common map ready\n");
#else
	test->handle = devm_acpm_get_by_node(dev, ipc);
	if (IS_ERR(test->handle))
		return dev_err_probe(dev, PTR_ERR(test->handle), "ACPM unavailable\n");
#endif
	platform_set_drvdata(pdev, test);
	return 0;
}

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
