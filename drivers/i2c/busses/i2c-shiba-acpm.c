// SPDX-License-Identifier: GPL-2.0-only
/*
 * Shiba ACPM MFD bus: the container for the S2MPG14 PMIC.
 *
 * The signed Zuma tree describes acpm_mfd_bus@15500000 as "google,i2c-acpm"
 * with the PMIC as its child. ACPM traffic goes through the ACPM protocol
 * handle that the PMIC driver looks up from this node, not through I2C
 * transfers, so the node only has to expose its children as platform
 * devices.
 *
 * The regulators-only PMIC profile owns no IRQ, wakeup or system-power
 * resources and rejects nodes that declare them. Rather than silently
 * weakening that guard, remove exactly those properties from the PMIC child
 * here, the same way the watchdog adapter removes properties from its node,
 * and say so in the log.
 *
 * The signed Shiba tree also declares the full set of PMIC rails. Limit
 * the live tree to the rails backed by a Linux regulator descriptor before
 * creating the PMIC platform device.
 */

#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/mfd/samsung/s2mpg14.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

static const char * const shiba_acpm_pmic_unowned[] = {
	"interrupts", "interrupt-parent", "interrupts-extended",
	"wakeup-source", "system-power-controller",
};

static int shiba_acpm_filter_rails(struct device *dev, struct of_changeset *cs,
				 struct device_node *pmic)
{
	struct device_node *regulators __free(device_node) =
		of_get_child_by_name(pmic, "regulators");
	int ret;

	if (!of_device_is_available(regulators))
		return 0;

	for_each_available_child_of_node_scoped(regulators, rail) {
#ifdef CONFIG_SHIBA_RAM_TOUCH_PROVIDER
		int id = s2mpg14_regulator_id_from_node(rail, true);

		if (id == S2MPG14_LDO4M || id == S2MPG14_LDO25M)
#else
		if (s2mpg14_regulator_id_from_node(rail, true) >= 0)
#endif
			continue;

		dev_info(dev, "disabling unsupported regulator %pOF\n", rail);
		if (of_property_present(rail, "status"))
			ret = of_changeset_update_prop_string(cs, rail, "status", "disabled");
		else
			ret = of_changeset_add_prop_string(cs, rail, "status", "disabled");
		if (ret)
			return ret;
	}

	return 0;
}

#ifdef CONFIG_SHIBA_RAM_ACPM_MFD
/* The isolated reader owns no interrupt pins. Keep the boot mux intact. */
static int shiba_ram_skip_smpl_warn(struct device *dev, struct of_changeset *cs,
				    struct device_node *pmic)
{
	struct device_node *pins __free(device_node) = of_parse_phandle(pmic, "pinctrl-0", 0);
	struct property *state = of_find_property(pmic, "pinctrl-0", NULL);
	struct property *names = of_find_property(pmic, "pinctrl-names", NULL);
	int ret;

	if (!state || !names || !pins || state->length != sizeof(__be32) ||
	    of_find_property(pmic, "pinctrl-1", NULL) ||
	    of_property_count_strings(pmic, "pinctrl-names") != 1 ||
	    of_property_match_string(pmic, "pinctrl-names", "default") != 0 ||
	    !of_node_name_eq(pins, "smpl-warn") ||
	    of_property_count_strings(pins, "samsung,pins") != 1 ||
	    of_property_match_string(pins, "samsung,pins", "gpa9-4") != 0)
		return -EINVAL;

	ret = of_changeset_remove_property(cs, pmic, state);
	if (!ret)
		ret = of_changeset_remove_property(cs, pmic, names);
	if (!ret)
		dev_info(dev, "preserving gpa9-4 SMPL_WARN pin\n");
	return ret;
}
#endif

static void shiba_acpm_revert_changes(void *data)
{
	struct of_changeset *cs = data;
	int ret;

	ret = of_changeset_revert(cs);
	if (ret)
		pr_warn("Shiba ACPM: failed to revert PMIC changeset: %d\n", ret);
	of_changeset_destroy(cs);
}

static int shiba_acpm_mfd_probe(struct platform_device *pdev)
{
	struct device_node *pmic __free(device_node) = NULL;
	struct device_node *acpm_np;
	struct of_changeset *cs;
	struct acpm_handle *acpm;
	int ret;

	/* The ACPM device is a sibling, so locate it by compatible. */
	acpm_np = of_find_compatible_node(NULL, NULL, "google,gs-acpm-ipc");
	if (!acpm_np)
		acpm_np = of_find_compatible_node(NULL, NULL, "google,gs101-acpm-ipc");
	if (!acpm_np)
		return dev_err_probe(&pdev->dev, -EPROBE_DEFER, "no ACPM node\n");
	acpm = devm_acpm_get_by_node(&pdev->dev, acpm_np);
	of_node_put(acpm_np);
	if (IS_ERR(acpm))
		return dev_err_probe(&pdev->dev, PTR_ERR(acpm), "failed to get acpm\n");
	platform_set_drvdata(pdev, acpm);

	pmic = of_get_next_available_child(pdev->dev.of_node, NULL);
	if (!pmic)
		return devm_of_platform_populate(&pdev->dev);

	cs = devm_kzalloc(&pdev->dev, sizeof(*cs), GFP_KERNEL);
	if (!cs)
		return -ENOMEM;
	of_changeset_init(cs);
	ret = 0;
	for (unsigned int i = 0; !ret && i < ARRAY_SIZE(shiba_acpm_pmic_unowned); i++) {
		struct property *prop = of_find_property(pmic, shiba_acpm_pmic_unowned[i], NULL);

		if (!prop)
			continue;
		dev_info(&pdev->dev, "removing unowned %s from %pOF\n",
			 shiba_acpm_pmic_unowned[i], pmic);
		ret = of_changeset_remove_property(cs, pmic, prop);
	}
	if (!ret && of_machine_is_compatible("google,ZUMA SHIBA") &&
	    of_device_is_compatible(pmic, "samsung,s2mpg14mfd")) {
		ret = shiba_acpm_filter_rails(&pdev->dev, cs, pmic);
#ifdef CONFIG_SHIBA_RAM_ACPM_MFD
		if (!ret)
			ret = shiba_ram_skip_smpl_warn(&pdev->dev, cs, pmic);
#endif
	}
	if (!ret)
		ret = of_changeset_apply(cs);
	if (ret) {
		of_changeset_destroy(cs);
		return dev_err_probe(&pdev->dev, ret, "failed to prepare PMIC device tree\n");
	}

	/* Depopulate children before restoring their original properties. */
	ret = devm_add_action_or_reset(&pdev->dev, shiba_acpm_revert_changes, cs);
	if (ret)
		return ret;

	return devm_of_platform_populate(&pdev->dev);
}

static const struct of_device_id shiba_acpm_mfd_match[] = {
	{ .compatible = "google,i2c-acpm" },
	{ }
};
MODULE_DEVICE_TABLE(of, shiba_acpm_mfd_match);

static struct platform_driver shiba_acpm_mfd_driver = {
	.probe = shiba_acpm_mfd_probe,
	.driver = {
		.name = "i2c-acpm",
		.of_match_table = shiba_acpm_mfd_match,
	},
};
module_platform_driver(shiba_acpm_mfd_driver);

MODULE_DESCRIPTION("Shiba ACPM MFD bus container");
MODULE_LICENSE("GPL");
