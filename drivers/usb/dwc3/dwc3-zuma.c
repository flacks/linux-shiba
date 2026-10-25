// SPDX-License-Identifier: GPL-2.0-only
/* Zuma BLKCON and fixed USB2 peripheral glue. PHY registers have another owner. */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/usb/gadget.h>
#include <linux/usb/of.h>
#include <linux/usb/otg.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>
#include "glue.h"

#define ZUMA_LINKCTRL		0x04
#define ZUMA_FILTER_BYPASS	GENMASK(7, 4)
#define ZUMA_FORCE_QACT		BIT(8)
#define ZUMA_DISABLE_QACT		GENMASK(12, 9)
#define ZUMA_FORCE_PIPE		GENMASK(18, 16)
#define ZUMA_PIPE_IDLE		(BIT(18) | BIT(16))
#define ZUMA_LINK_CLKRST		0x0c
#define ZUMA_LINK_RESET		BIT(0)
#define ZUMA_LINK_PIPE_CLOCK	BIT(1)
#define ZUMA_UTMI_CTRL		0x10
#define ZUMA_VBUS_HIGH		GENMASK(1, 0)
#define ZUMA_HSP_MISC		0x114
#define ZUMA_RES_TUNE_MUX		GENMASK(1, 0)
#define ZUMA_CAL_INPUTS		GENMASK(7, 4)

struct dwc3_zuma {
	struct dwc3 dwc;
	void __iomem *blkcon;
	struct clk_bulk_data clks[3];
	struct device_node *vbus_source;
	struct notifier_block psy_nb;
	struct usb_role_switch *role_sw;
	struct work_struct reconcile;
	struct mutex state_lock; /* Never held across UDC operations or teardown. */
	enum usb_role requested_role;
	int vbus;
	bool stopping;
	bool failed;
	bool enabled; /* Reconcile worker only; not proof of physical connection. */
};

static int zuma_blkcon_update(struct dwc3_zuma *zuma, u32 offset, u32 mask, u32 value)
{
	u32 reg = readl(zuma->blkcon + offset);

	writel((reg & ~mask) | (value & mask), zuma->blkcon + offset);
	reg = readl(zuma->blkcon + offset);

	return (reg & mask) == (value & mask) ? 0 : -EIO;
}

static int zuma_blkcon_stop(struct dwc3_zuma *zuma)
{
	int ret, reset_ret;

	ret = zuma_blkcon_update(zuma, ZUMA_UTMI_CTRL, ZUMA_VBUS_HIGH, 0);
	reset_ret = zuma_blkcon_update(zuma, ZUMA_LINK_CLKRST,
				       ZUMA_LINK_RESET, ZUMA_LINK_RESET);
	return ret ? ret : reset_ret;
}

static int zuma_blkcon_init(struct dwc3_zuma *zuma)
{
	int ret;

	/* Removing force-high is not force-low; the UDC starts with VBUS absent. */
	ret = zuma_blkcon_update(zuma, ZUMA_UTMI_CTRL, ZUMA_VBUS_HIGH, 0);
	if (ret)
		return ret;
	udelay(500);
	ret = zuma_blkcon_update(zuma, ZUMA_LINKCTRL,
				 ZUMA_DISABLE_QACT | ZUMA_FORCE_QACT, ZUMA_DISABLE_QACT);
	if (ret)
		return ret;
	udelay(500);
	ret = zuma_blkcon_update(zuma, ZUMA_LINKCTRL,
				 ZUMA_FILTER_BYPASS | ZUMA_FORCE_QACT,
				 ZUMA_FILTER_BYPASS | ZUMA_FORCE_QACT);
	if (ret)
		return ret;
	ret = zuma_blkcon_update(zuma, ZUMA_LINK_CLKRST,
				 ZUMA_LINK_RESET, ZUMA_LINK_RESET);
	if (ret)
		return ret;
	udelay(10);
	/* Pinned USB2-only fallback; route calibration while the link is reset. */
	ret = zuma_blkcon_update(zuma, ZUMA_LINKCTRL, ZUMA_FORCE_PIPE, ZUMA_PIPE_IDLE);
	if (ret)
		return ret;
	ret = zuma_blkcon_update(zuma, ZUMA_LINK_CLKRST, ZUMA_LINK_PIPE_CLOCK, 0);
	if (ret)
		return ret;
	ret = zuma_blkcon_update(zuma, ZUMA_HSP_MISC, ZUMA_RES_TUNE_MUX | ZUMA_CAL_INPUTS,
				 FIELD_PREP(ZUMA_RES_TUNE_MUX, 2) | BIT(4));
	if (ret)
		return ret;
	return zuma_blkcon_update(zuma, ZUMA_LINK_CLKRST, ZUMA_LINK_RESET, 0);
}

static void dwc3_zuma_reconcile(struct work_struct *work)
{
	struct dwc3_zuma *zuma = container_of(work, struct dwc3_zuma, reconcile);
	bool permit;
	int ret, stop_ret, mask_ret;

	mutex_lock(&zuma->state_lock);
	if (zuma->stopping || zuma->failed) {
		mutex_unlock(&zuma->state_lock);
		return;
	}
	permit = zuma->requested_role == USB_ROLE_DEVICE && zuma->vbus == 1;
	mutex_unlock(&zuma->state_lock);
	if (permit == zuma->enabled)
		return;
	if (permit) {
		ret = zuma_blkcon_update(zuma, ZUMA_UTMI_CTRL, ZUMA_VBUS_HIGH, ZUMA_VBUS_HIGH);
		if (!ret)
			ret = usb_udc_vbus_handler_sync(zuma->dwc.gadget, true);
	} else {
		ret = usb_udc_vbus_handler_sync(zuma->dwc.gadget, false);
		mask_ret = zuma_blkcon_update(zuma, ZUMA_UTMI_CTRL, ZUMA_VBUS_HIGH, 0);
		if (!ret)
			ret = mask_ret;
	}
	if (!ret) {
		zuma->enabled = permit;
		return;
	}

	mutex_lock(&zuma->state_lock);
	zuma->failed = true;
	mutex_unlock(&zuma->state_lock);
	stop_ret = usb_udc_vbus_handler_sync(zuma->dwc.gadget, false);
	mask_ret = zuma_blkcon_update(zuma, ZUMA_UTMI_CTRL, ZUMA_VBUS_HIGH, 0);
	zuma->enabled = false;
	dev_err(zuma->dwc.dev, "connection failed: %d; stop: %d; mask: %d\n",
		ret, stop_ret, mask_ret);
}

static int dwc3_zuma_role_set(struct usb_role_switch *sw, enum usb_role role)
{
	struct dwc3_zuma *zuma = usb_role_switch_get_drvdata(sw);
	int ret = 0;

	mutex_lock(&zuma->state_lock);
	if (zuma->stopping) {
		ret = -ENODEV;
		goto out;
	}
	if (role != USB_ROLE_NONE && role != USB_ROLE_DEVICE) {
		role = USB_ROLE_NONE;
		ret = -EOPNOTSUPP;
	}
	zuma->requested_role = role;
	schedule_work(&zuma->reconcile);
out:
	mutex_unlock(&zuma->state_lock);
	return ret;
}

static enum usb_role dwc3_zuma_role_get(struct usb_role_switch *sw)
{
	struct dwc3_zuma *zuma = usb_role_switch_get_drvdata(sw);
	enum usb_role role;

	mutex_lock(&zuma->state_lock);
	role = zuma->stopping || zuma->failed ? USB_ROLE_NONE : zuma->requested_role;
	mutex_unlock(&zuma->state_lock);
	return role;
}

static int dwc3_zuma_psy_changed(struct notifier_block *nb, unsigned long event, void *data)
{
	struct dwc3_zuma *zuma = container_of(nb, struct dwc3_zuma, psy_nb);
	struct power_supply *psy = data;
	union power_supply_propval value;
	int ret;

	if (event != PSY_EVENT_PROP_CHANGED || !psy->dev.parent ||
	    dev_fwnode(psy->dev.parent) != of_fwnode_handle(zuma->vbus_source))
		return NOTIFY_DONE;
	/* Read only within the supplier's live blocking notification, never retain it. */
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_PRESENT, &value);
	mutex_lock(&zuma->state_lock);
	if (!zuma->stopping) {
		zuma->vbus = ret ? ret : value.intval == 1 ? 1 : value.intval == 0 ? 0 : -EINVAL;
		schedule_work(&zuma->reconcile);
	}
	mutex_unlock(&zuma->state_lock);
	return NOTIFY_OK;
}

static void dwc3_zuma_put_node(void *data)
{
	of_node_put(data);
}

static int dwc3_zuma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dwc3_probe_data core = { .properties = DWC3_DEFAULT_PROPERTIES };
	struct usb_role_switch_desc role = { };
	struct dwc3_zuma *zuma;
	struct resource *res, *blkcon;
	unsigned int i;
	int ret, cleanup_ret;

	if (!dev->of_node || !of_property_read_bool(dev->of_node, "power-domains") ||
	    !device_property_read_bool(dev, "usb-role-switch") ||
	    !device_property_read_bool(dev, "snps,usb2-gadget-lpm-disable") ||
	    !device_property_read_bool(dev, "snps,dis_u2_susphy_quirk") ||
	    !device_property_read_bool(dev, "snps,dis_enblslpm_quirk") ||
	    device_property_read_bool(dev, "extcon") ||
	    device_property_read_bool(dev, "usb-phy") ||
	    device_property_read_bool(dev, "usb-psy-name") ||
	    device_property_read_bool(dev, "resets") ||
	    usb_get_dr_mode(dev) != USB_DR_MODE_PERIPHERAL ||
	    usb_get_maximum_speed(dev) != USB_SPEED_HIGH ||
	    of_count_phandle_with_args(dev->of_node, "google,vbus-source", NULL) != 1 ||
	    of_count_phandle_with_args(dev->of_node, "phys", "#phy-cells") != 1 ||
	    of_property_count_strings(dev->of_node, "phy-names") != 1 ||
	    of_property_match_string(dev->of_node, "phy-names", "usb2-phy") != 0)
		return -EINVAL;
	if (!dev->pm_domain)
		return -EPROBE_DEFER;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dwc3");
	blkcon = platform_get_resource_byname(pdev, IORESOURCE_MEM, "blkcon");
	if (!res || res->start != 0x11210000 || resource_size(res) != 0x10000 ||
	    !blkcon || blkcon->start != 0x11100000 || resource_size(blkcon) != 0x200 ||
	    platform_get_resource(pdev, IORESOURCE_MEM, 2))
		return -EINVAL;
	zuma = devm_kzalloc(dev, sizeof(*zuma), GFP_KERNEL);
	if (!zuma)
		return -ENOMEM;
	zuma->dwc.dev = dev;
	zuma->vbus = -ENODATA;
	mutex_init(&zuma->state_lock);
	INIT_WORK(&zuma->reconcile, dwc3_zuma_reconcile);
	zuma->vbus_source = of_parse_phandle(dev->of_node, "google,vbus-source", 0);
	if (!zuma->vbus_source)
		return -EINVAL;
	ret = devm_add_action_or_reset(dev, dwc3_zuma_put_node, zuma->vbus_source);
	if (ret)
		return ret;
	zuma->blkcon = devm_ioremap_resource(dev, blkcon);
	if (IS_ERR(zuma->blkcon))
		return PTR_ERR(zuma->blkcon);
	zuma->clks[0].id = "ref";
	zuma->clks[1].id = "link";
	zuma->clks[2].id = "bus";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(zuma->clks), zuma->clks);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(zuma->clks); i++)
		if (IS_ERR_OR_NULL(zuma->clks[i].clk))
			return -ENODEV;
	ret = clk_rate_exclusive_get(zuma->clks[0].clk);
	if (ret)
		return ret;
	/* Platform core attached/powered genpd; core_probe owns runtime PM setup. */
	pm_runtime_get_noresume(dev);
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(zuma->clks), zuma->clks);
	if (ret)
		goto put_pm;
	ret = zuma_blkcon_init(zuma);
	if (ret)
		goto stop_link;
	core.dwc = &zuma->dwc;
	core.res = res;
	core.ignore_clocks_and_resets = true;
	core.properties.gadget_fail_closed = true;
	/* Core uses the actual reference for timing and owns an additional ref. */
	zuma->dwc.ref_clk = zuma->clks[0].clk;
	ret = dwc3_core_probe(&core);
	if (ret)
		goto stop_link;
	zuma->psy_nb.notifier_call = dwc3_zuma_psy_changed;
	ret = power_supply_reg_notifier(&zuma->psy_nb);
	if (ret)
		goto remove_core;
	role.fwnode = dev_fwnode(dev);
	role.driver_data = zuma;
	role.set = dwc3_zuma_role_set;
	role.get = dwc3_zuma_role_get;
	/* No userspace override. A TCPC data grant remains authoritative. */
	zuma->role_sw = usb_role_switch_register(dev, &role);
	if (IS_ERR(zuma->role_sw)) {
		ret = PTR_ERR(zuma->role_sw);
		goto unreg_notifier;
	}
	return 0;

unreg_notifier:
	mutex_lock(&zuma->state_lock);
	zuma->stopping = true;
	mutex_unlock(&zuma->state_lock);
	power_supply_unreg_notifier(&zuma->psy_nb);
	cancel_work_sync(&zuma->reconcile);
remove_core:
	dwc3_core_remove(&zuma->dwc);
stop_link:
	cleanup_ret = zuma_blkcon_stop(zuma);
	if (cleanup_ret)
		dev_err(dev, "probe failed: %d; link cleanup failed: %d\n", ret, cleanup_ret);
	dev_set_drvdata(dev, NULL);
	clk_bulk_disable_unprepare(ARRAY_SIZE(zuma->clks), zuma->clks);
put_pm:
	pm_runtime_put_noidle(dev);
	clk_rate_exclusive_put(zuma->clks[0].clk);
	return ret;
}

static void dwc3_zuma_remove(struct platform_device *pdev)
{
	struct dwc3 *dwc = platform_get_drvdata(pdev);
	struct dwc3_zuma *zuma = container_of(dwc, struct dwc3_zuma, dwc);
	int ret, mask_ret;

	mutex_lock(&zuma->state_lock);
	zuma->stopping = true;
	mutex_unlock(&zuma->state_lock);
	usb_role_switch_unregister(zuma->role_sw);
	power_supply_unreg_notifier(&zuma->psy_nb);
	cancel_work_sync(&zuma->reconcile);
	ret = usb_udc_vbus_handler_sync(dwc->gadget, false);
	dwc3_core_remove(dwc);
	mask_ret = zuma_blkcon_stop(zuma);
	if (ret || mask_ret)
		dev_err(&pdev->dev, "forced removal stop: %d; link: %d; state unresolved\n",
			ret, mask_ret);
	clk_bulk_disable_unprepare(ARRAY_SIZE(zuma->clks), zuma->clks);
	clk_rate_exclusive_put(zuma->clks[0].clk);
	pm_runtime_put_noidle(&pdev->dev);
}

static int dwc3_zuma_runtime_suspend(struct device *dev)
{
	return -EBUSY;
}

static const struct of_device_id dwc3_zuma_match[] = {
	{ .compatible = "google,zuma-dwc3-usb2" },
	{ }
};
MODULE_DEVICE_TABLE(of, dwc3_zuma_match);

static const struct dev_pm_ops dwc3_zuma_pm_ops = {
	.runtime_suspend = dwc3_zuma_runtime_suspend,
};

static struct platform_driver dwc3_zuma_driver = {
	.probe = dwc3_zuma_probe,
	.remove = dwc3_zuma_remove,
	.driver = {
		.name = "zuma-dwc3-usb2",
		.of_match_table = dwc3_zuma_match,
		.pm = &dwc3_zuma_pm_ops,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(dwc3_zuma_driver);

MODULE_DESCRIPTION("Zuma USB2 peripheral glue with independent VBUS and data grants");
MODULE_LICENSE("GPL");
