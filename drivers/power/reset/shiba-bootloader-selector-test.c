// SPDX-License-Identifier: GPL-2.0-only
/* Fixed, opt-in SYSIP_DAT0 qualification; never requests a restart. */
#include <linux/capability.h>
#include <linux/init.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/soc/samsung/exynos-pmu.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#include "shiba-bootloader-selector-core.h"

#define SHIBA_SELECTOR_PARENT "/system-controller@15460000"
#define SHIBA_SELECTOR_CHILD SHIBA_SELECTOR_PARENT "/reboot-mode"
#define SHIBA_SELECTOR_COMPAT "google,shiba-bootloader-selector-test"
#define SHIBA_SELECTOR_OFFSET 0x0810

struct shiba_selector_test {
	struct regmap *map;
	struct shiba_selector_io io;
	struct notifier_block reboot;
};

/* Built-in, once per kernel lifetime, including failed probe and removal. */
static DEFINE_MUTEX(shiba_selector_lock);
static struct shiba_selector_state shiba_selector_state;
static bool shiba_selector_claimed;

static int __init shiba_selector_setup(char *unused)
{
	/* Consume the option without trusting the generic parser's aliases. */
	return 1;
}
__setup("shiba_selector_test", shiba_selector_setup);

static int shiba_selector_reg_read(void *context, unsigned int *value)
{
	struct shiba_selector_test *test = context;

	return regmap_read(test->map, SHIBA_SELECTOR_OFFSET, value);
}

static int shiba_selector_reg_write(void *context, unsigned int value)
{
	struct shiba_selector_test *test = context;

	if (value != 0 && value != SHIBA_SELECTOR_BOOTLOADER)
		return -EINVAL;
	return regmap_update_bits(test->map, SHIBA_SELECTOR_OFFSET, U32_MAX, value);
}

static bool shiba_selector_exact_string(struct device_node *np,
				      const char *name, const char *value)
{
	const char *actual;
	int length;

	actual = of_get_property(np, name, &length);
	return actual && length == strlen(value) + 1 &&
	       !memcmp(actual, value, length);
}

static bool shiba_selector_exact_cell(struct device_node *np,
				    const char *name, u32 expected)
{
	const __be32 *actual;
	int length;

	actual = of_get_property(np, name, &length);
	return actual && length == sizeof(*actual) &&
	       be32_to_cpup(actual) == expected;
}

static bool shiba_selector_exact_path(struct device_node *np, const char *path)
{
	struct device_node *expected;
	bool matches;

	/* full_name is a leaf name; resolve the fixed absolute object instead. */
	expected = of_find_node_by_path(path);
	matches = np && np == expected;
	of_node_put(expected);
	return matches;
}

static int shiba_selector_identity(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct device_node *parent = pdev->dev.parent ?
		pdev->dev.parent->of_node : NULL;
	struct resource resource, extra;
	struct property *property;

	/* The live guard is shared with the qualified USB/secure-PMU handoff. */
	if (!shiba_selector_cmdline_allowed(saved_command_line,
					  (size_t)saved_command_line_len + 1) ||
	    !of_machine_is_compatible("google,ZUMA SHIBA") ||
	    !np || !parent || np->parent != parent ||
	    !shiba_selector_exact_path(np, SHIBA_SELECTOR_CHILD) ||
	    !shiba_selector_exact_path(parent, SHIBA_SELECTOR_PARENT) ||
	    !shiba_selector_exact_string(np, "compatible", SHIBA_SELECTOR_COMPAT) ||
	    !shiba_selector_exact_string(parent, "compatible", "google,zuma-pmu") ||
	    !of_device_is_available(np) || !of_device_is_available(parent) ||
	    of_get_child_count(np) ||
	    of_address_to_resource(parent, 0, &resource) ||
	    resource.start != 0x15460000 || resource_size(&resource) != 0x10000 ||
	    !of_address_to_resource(parent, 1, &extra) ||
	    !shiba_selector_exact_cell(np, "offset", SHIBA_SELECTOR_OFFSET) ||
	    !shiba_selector_exact_cell(np, "mask", U32_MAX) ||
	    !shiba_selector_exact_cell(np, "mode-bootloader", SHIBA_SELECTOR_BOOTLOADER))
		return -ENODEV;

	for_each_property_of_node(np, property)
		if (!strncmp(property->name, "mode-", 5) &&
		    strcmp(property->name, "mode-bootloader"))
			return -EINVAL;
	return 0;
}

static ssize_t control_store(struct device *dev, struct device_attribute *attr,
			     const char *buffer, size_t count)
{
	struct shiba_selector_test *test = dev_get_drvdata(dev);
	enum shiba_selector_command command;
	int ret;

	if (!capable(CAP_SYS_BOOT))
		return -EPERM;
	ret = shiba_selector_parse(buffer, count, &command);
	if (ret)
		return ret;
	mutex_lock(&shiba_selector_lock);
	if (system_state != SYSTEM_RUNNING)
		ret = -ESHUTDOWN;
	else
		ret = shiba_selector_run(&shiba_selector_state, &test->io, command);
	mutex_unlock(&shiba_selector_lock);
	if (ret)
		return ret;
	return count;
}
static DEVICE_ATTR_WO(control);

static ssize_t value_show(struct device *dev, struct device_attribute *attr,
			  char *buffer)
{
	struct shiba_selector_test *test = dev_get_drvdata(dev);
	unsigned int value;
	int ret;

	if (!capable(CAP_SYS_BOOT))
		return -EPERM;
	mutex_lock(&shiba_selector_lock);
	if (system_state != SYSTEM_RUNNING)
		ret = -ESHUTDOWN;
	else
		ret = shiba_selector_read(&shiba_selector_state, &test->io, &value);
	mutex_unlock(&shiba_selector_lock);
	return ret ? ret : sysfs_emit(buffer, "0x%08x\n", value);
}
static DEVICE_ATTR(value, 0400, value_show, NULL);

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buffer)
{
	struct shiba_selector_state *state = &shiba_selector_state;
	ssize_t count;

	if (!capable(CAP_SYS_BOOT))
		return -EPERM;
	mutex_lock(&shiba_selector_lock);
	/* Cached observations only; this attribute performs no register access. */
	count = sysfs_emit(buffer,
		"arm_attempted=%u arm_write_admitted=%u clear_attempted=%u sealed=%u last_read_valid=%u last_value=0x%08x last_error=%d\n",
		state->arm_attempted, state->may_have_written,
		state->clear_attempted, state->sealed, state->last_read_valid,
		state->last_value, state->last_error);
	mutex_unlock(&shiba_selector_lock);
	return count;
}
static DEVICE_ATTR(status, 0400, status_show, NULL);

static struct attribute *shiba_selector_attributes[] = {
	&dev_attr_control.attr,
	&dev_attr_value.attr,
	&dev_attr_status.attr,
	NULL,
};

static const struct attribute_group shiba_selector_group = {
	.name = "selector_test",
	.attrs = shiba_selector_attributes,
};

static void shiba_selector_stop(void *unused)
{
	mutex_lock(&shiba_selector_lock);
	shiba_selector_seal(&shiba_selector_state);
	mutex_unlock(&shiba_selector_lock);
}

static int shiba_selector_reboot(struct notifier_block *block,
				 unsigned long action, void *command)
{
	shiba_selector_stop(NULL);
	return NOTIFY_DONE;
}

static int shiba_selector_probe(struct platform_device *pdev)
{
	struct shiba_selector_test *test;
	int ret;

	ret = shiba_selector_identity(pdev);
	if (ret)
		return ret;
	test = devm_kzalloc(&pdev->dev, sizeof(*test), GFP_KERNEL);
	if (!test)
		return -ENOMEM;
	/* Never create a fallback MMIO syscon or select the first PMU globally. */
	test->map = exynos_get_pmu_regmap_by_phandle(pdev->dev.parent->of_node, NULL);
	if (IS_ERR(test->map))
		return dev_err_probe(&pdev->dev, PTR_ERR(test->map), "Secure PMU unavailable\n");
	test->io.read = shiba_selector_reg_read;
	test->io.write = shiba_selector_reg_write;
	test->io.context = test;
	test->reboot.notifier_call = shiba_selector_reboot;
	test->reboot.priority = INT_MAX;
	platform_set_drvdata(pdev, test);

	mutex_lock(&shiba_selector_lock);
	if (shiba_selector_claimed || shiba_selector_state.sealed)
		ret = -EBUSY;
	else
		shiba_selector_claimed = true;
	mutex_unlock(&shiba_selector_lock);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(&pdev->dev, shiba_selector_stop, NULL);
	if (ret)
		return ret;
	ret = devm_register_reboot_notifier(&pdev->dev, &test->reboot);
	if (ret)
		return ret;
	/* Probe and teardown never read, write, adopt or clear the selector. */
	return devm_device_add_group(&pdev->dev, &shiba_selector_group);
}

static void shiba_selector_remove(struct platform_device *pdev)
{
	shiba_selector_stop(NULL);
}

static const struct of_device_id shiba_selector_of_match[] = {
	{ .compatible = SHIBA_SELECTOR_COMPAT },
	{ }
};

static struct platform_driver shiba_selector_driver = {
	.probe = shiba_selector_probe,
	.remove = shiba_selector_remove,
	.shutdown = shiba_selector_remove,
	.driver = {
		.name = "shiba-bootloader-selector-test",
		.of_match_table = shiba_selector_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(shiba_selector_driver);

MODULE_DESCRIPTION("Fixed Shiba bootloader selector qualification");
MODULE_LICENSE("GPL");
