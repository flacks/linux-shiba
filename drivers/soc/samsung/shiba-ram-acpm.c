// SPDX-License-Identifier: GPL-2.0-only
/* Fixed S2MPG14 identity checks in the isolated Shiba timer test. */
#include <linux/device.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/mfd/samsung/s2mpg14.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/samsung/shiba.h>

struct shiba_ram_acpm {
	struct acpm_handle *handle;
	unsigned int step;
	bool failed;
};

static ssize_t shiba_ram_acpm_id_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct shiba_ram_acpm *test = dev_get_drvdata(dev);
	struct acpm_handle *handle = test->handle;
	u8 id = 0;
	int ret;

	if (!shiba_ram_acpm_ready(test->step))
		return -EBUSY;
	if (test->failed)
		return -EIO;

	/* IPC2, common bank, Speedy channel 0. Never retry a failed request. */
	ret = handle->ops->pmic.read_reg(handle, 2, 0, S2MPG14_COMMON_CHIPID, 0, &id);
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
	struct shiba_ram_acpm *test;
	u32 reg;

	/* Bind only the main ACPM bus. The second bus has a different PMIC. */
	if (!of_machine_is_compatible("google,ZUMA SHIBA") || !bus || dev->of_node != bus)
		return -ENODEV;

	pmic = of_get_next_available_child(bus, NULL);
	if (!pmic || !of_device_is_compatible(pmic, "samsung,s2mpg14mfd") ||
	    of_property_read_u32(pmic, "reg", &reg) || reg != 0x1f)
		return -ENODEV;

	ipc = of_find_node_by_path("/acpm_ipc");
	if (!of_device_is_available(ipc) || !of_device_is_compatible(ipc, "google,gs-acpm-ipc") ||
	    of_property_present(ipc, "mboxes"))
		return -ENODEV;

	test = devm_kzalloc(dev, sizeof(*test), GFP_KERNEL);
	if (!test)
		return -ENOMEM;
	test->handle = devm_acpm_get_by_node(dev, ipc);
	if (IS_ERR(test->handle))
		return dev_err_probe(dev, PTR_ERR(test->handle), "ACPM unavailable\n");
	platform_set_drvdata(pdev, test);
	return 0;
}

static const struct of_device_id shiba_ram_acpm_match[] = {
	{ .compatible = "google,i2c-acpm" },
	{}
};

static struct platform_driver shiba_ram_acpm_driver = {
	.probe = shiba_ram_acpm_probe,
	.driver = {
		.name = "shiba-ram-acpm",
		.of_match_table = shiba_ram_acpm_match,
		.dev_groups = shiba_ram_acpm_groups,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(shiba_ram_acpm_driver);
