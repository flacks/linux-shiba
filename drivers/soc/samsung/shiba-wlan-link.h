/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_WLAN_LINK_H
#define SHIBA_WLAN_LINK_H

/*
 * Channel 1 has a single cold start. Bit 10 can remain set even after
 * a successful stop. The platform driver owns this object and serializes
 * both calls, outside the PCI rescan and configuration locks.
 */
struct shiba_wlan_link {
	struct shiba_phy_io regs;
	struct shiba_phy_pll_trace trace;
	struct device *port;
	struct device *ufs;
	u32 gates[4];
	int stop_error;
	bool attempted;
	bool radio;
	bool settled;
	bool mux;
	bool mapped;
	bool bypass;
	bool exit;
	bool eq;
	bool release;
	bool routed;
};

/* The inherited HSI2 clocks also serve the boot disk. Pin only an
 * already-active supplier and drop its device lock before touching GPIOs.
 */
static int shiba_link_get_ufs(struct shiba_wlan_link *link)
{
	struct device *ufs __free(put_device) =
		shiba_wlan_device("/shiba-ufs-handoff/ufs@13200000", "google,zumapro-ufs");
	int ret = -EBUSY;

	if (!ufs)
		return -ENODEV;
	if (!device_trylock(ufs))
		return -EBUSY;
	if (ufs->driver && !strcmp(ufs->driver->name, "exynos-ufshc"))
		ret = pm_runtime_get_if_active(ufs);
	device_unlock(ufs);
	if (ret <= 0)
		return ret ?: -EAGAIN;
	link->ufs = no_free_ptr(ufs);
	return 0;
}

/* Keep the mappings together so they can be released before the final
 * idle clock and ELBI check, which briefly reserves ELBI itself.
 */
static int shiba_link_map(struct platform_device *pdev, struct shiba_phy_io *regs)
{
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "soc");
	if (!res || res->start != 0x13130000 || resource_size(res) != 0x5000)
		return -ENODEV;
	regs->soc = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(regs->soc))
		return PTR_ERR(regs->soc);
	regs->soc += 0x4000;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "udbg");
	if (!res || res->start != 0x13150000 || resource_size(res) != 0xd000)
		return -ENODEV;
	regs->udbg = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(regs->udbg))
		return PTR_ERR(regs->udbg);
	regs->udbg += 0xc700;
	regs->phy = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(regs->phy))
		return PTR_ERR(regs->phy);
	regs->elbi = devm_platform_ioremap_resource_byname(pdev, "elbi");
	if (IS_ERR(regs->elbi))
		return PTR_ERR(regs->elbi);
	regs->pcs = devm_platform_ioremap_resource_byname(pdev, "pcs");
	if (IS_ERR(regs->pcs))
		return PTR_ERR(regs->pcs);
	regs->bridge = devm_platform_ioremap_resource_byname(pdev, "dbi");
	if (IS_ERR(regs->bridge))
		return PTR_ERR(regs->bridge);
	regs->dbi_cap = regs->bridge + PCI_CAPABILITY_LIST;
	regs->dbi_eq = regs->bridge + SHIBA_GEN3_RELATED_OFF;
	regs->outbound = regs->bridge + SHIBA_ATU_OUTBOUND;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "config");
	regs->cfg = devm_pci_remap_cfg_resource(&pdev->dev, res);
	return PTR_ERR_OR_ZERO(regs->cfg);
}

static int shiba_link_power(struct shiba_wlan_link *link)
{
	struct shiba_phy_io *regs = &link->regs;
	struct device *port = link->port;
	struct device_node *np = port->of_node;
	struct shiba_wlan_clocks clocks;
	struct shiba_wlan_elbi elbi;
	u32 val;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA") ||
	    !shiba_cell(np, "perst-delay-us", 15000) ||
	    !shiba_cell(np, "ep-device-type", 1) ||
	    of_property_present(np, "customized-de-emphasis") ||
	    of_property_present(np, "de-emphasis-value") ||
	    !shiba_wlan_gpio_layout(np))
		return -ENODEV;
	ret = shiba_wlan_check(to_platform_device(port), &val);
	if (ret)
		return ret;
	if (val != SHIBA_PHY_ISOLATED)
		return -EBUSY;
	regs->map = exynos_get_pmu_regmap_by_phandle(np, "samsung,syscon-phandle");
	if (IS_ERR(regs->map))
		return PTR_ERR(regs->map);
	ret = shiba_power_idle(port);
	if (ret)
		return ret;
	regs->enable = gpiod_get(port, "pcie,wlan", GPIOD_ASIS);
	if (IS_ERR(regs->enable))
		return PTR_ERR(regs->enable);
	regs->perst = gpiod_get(port, NULL, GPIOD_ASIS);
	if (IS_ERR(regs->perst))
		return PTR_ERR(regs->perst);
	ret = shiba_wlan_low(regs->enable, GPIO_LINE_DIRECTION_IN);
	if (!ret)
		ret = shiba_wlan_low(regs->perst, GPIO_LINE_DIRECTION_IN);
	if (ret)
		return ret;
	regs->clkreq = shiba_clkreq_claim(port, regs->perst, regs->enable);
	if (IS_ERR(regs->clkreq))
		return PTR_ERR(regs->clkreq);
	ret = shiba_clkreq_input(regs->clkreq, 1);
	if (ret)
		return ret;
	link->radio = true;
	ret = shiba_radio_start(regs->map, regs->perst, regs->enable, &link->settled);
	if (!ret)
		ret = shiba_clkreq_start(regs->map, regs->perst, regs->enable,
					 regs->clkreq, &link->mux);
	if (!ret)
		ret = shiba_wlan_clock_pair(port, &clocks, &elbi, true);
	if (ret)
		return ret;
	if (elbi.exit_mode)
		return -EBUSY;
	if (!devres_open_group(port, regs, GFP_KERNEL))
		return -ENOMEM;
	link->mapped = true;
	ret = shiba_link_map(to_platform_device(port), regs);
	devres_close_group(port, regs);
	return ret;
}

/* Two matching cold samples before the shared PLL and PMA sequence. */
static int shiba_link_calibrate(struct shiba_wlan_link *link)
{
	struct shiba_phy_pll_trace *t = &link->trace;
	struct shiba_phy_io *regs = &link->regs;
	struct shiba_pll_sample first, running;
	u32 active, cap, eq, levels[3];
	int ret, i;

	ret = shiba_power_check(regs->map, regs->perst, regs->enable, true, false, NULL);
	if (!ret)
		ret = shiba_phy_pins(regs);
	if (ret)
		return ret;
	link->bypass = true;
	ret = regmap_update_bits(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1,
				 ZUMA_PCIE_PHY_BYPASS, ZUMA_PCIE_PHY_BYPASS);
	if (ret)
		return ret;
	for (i = 0; i < 2; i++) {
		struct shiba_pll_sample sample;

		udelay(10);
		ret = regmap_read(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &active);
		if (ret || active != SHIBA_PHY_ACTIVE)
			return ret ?: -EIO;
		ret = shiba_pll_read(regs->soc, regs->udbg, &sample);
		if (ret)
			return ret;
		if (!shiba_pll_idle(&sample) || (i && memcmp(&first, &sample, sizeof(first))))
			return -EBUSY;
		first = sample;
		ret = shiba_dbi_cap_read(regs, &cap);
		if (!ret)
			ret = shiba_dbi_eq_read(regs, cap, &eq);
		if (ret)
			return ret;
		if ((i && t->dbi_cap != cap) || eq != SHIBA_GEN3_IDLE)
			return -EAGAIN;
		t->dbi_cap = cap;
	}
	ret = shiba_phy_active(regs);
	if (!ret)
		ret = shiba_pll_read(regs->soc, regs->udbg, &running);
	if (ret || !shiba_pll_idle(&running))
		return ret ?: -EAGAIN;
	t->input = link->gates;
	t->keep_calibrated = true;
	ret = shiba_pll_cycle(regs, &first, &running, t, levels, SHIBA_WLAN_SEQUENCE);
	if (ret)
		return ret;
	return t->calibrated && t->gate_pending ? 0 : -EIO;
}

static int shiba_link_train(struct shiba_wlan_link *link)
{
	struct shiba_phy_pll_trace *t = &link->trace;
	struct shiba_phy_io *regs = &link->regs;
	int ret;

	regs->release_test = true;
	regs->mode_test = true;
	regs->linkdown_test = true;
	regs->pending_test = true;
	regs->qch_test = true;
	regs->mnak_test = true;
	regs->state_test = true;
	regs->train_test = true;
	regs->route_test = true;
	regs->header_test = true;
	regs->inventory_test = true;
	regs->caps_test = true;
	regs->pcie_ctl_test = true;

	ret = shiba_l1_start(regs, t, &link->exit);
	if (!ret)
		ret = shiba_eq_cycle_start(regs, t, true, &link->eq);
	if (!ret && t->eq_changed != SHIBA_GEN3_TARGET)
		ret = -EIO;
	if (!ret)
		ret = shiba_release_cycle_start(regs, t, &link->release);
	if (!ret && (regs->state_error || !t->train.started || t->train.last != SHIBA_TRAIN_L0))
		ret = -EIO;
	if (!ret)
		ret = shiba_cfg_access(regs, &t->train, true);
	link->routed = !ret;
	return ret;
}

/* A lost guard forbids further PHY programming. PERST, isolation and
 * radio cleanup still run. Do not clear the retained PMU bit.
 */
static int shiba_link_quiesce(struct shiba_wlan_link *link)
{
	struct shiba_phy_pll_trace *t = &link->trace;
	struct shiba_phy_io *regs = &link->regs;
	int ret = 0, err;

	if (link->routed) {
		if (regs->decode_pending || regs->bridge_decode)
			ret = -EBUSY;
		else
			ret = shiba_cfg_check(regs, true, true);
		if (!ret)
			ret = shiba_cfg_restore(regs, shiba_cfg_order, ARRAY_SIZE(shiba_cfg_order));
		if (ret)
			regs->uncertain = true;
		link->routed = false;
	}
	if (link->release)
		ret = shiba_release_stop(regs, t, ret);
	if (regs->uncertain)
		return ret ?: -EIO;
	if (link->eq) {
		err = shiba_eq_restore(regs, t);
		ret = ret ?: err;
	}
	if (link->exit)
		ret = shiba_l1_stop(regs, true, ret);
	err = shiba_hold_release(regs);
	if (!err)
		err = shiba_hold_check(regs, false, SHIBA_L2_BASE, 0, &t->reverted);
	ret = ret ?: err;
	err = shiba_pma_shutdown(regs, t, true);
	if (err != -EHOSTDOWN || !t->down_clocks_restored)
		return ret ?: err ?: -EIO;
	t->gate_pending = false;
	return ret;
}

/* The PCI owner must close memory decoding and release its windows first. */
static int shiba_wlan_link_stop(struct shiba_wlan_link *link)
{
	struct shiba_phy_io *regs = &link->regs;
	struct device *port = link->port;
	int ret = 0, err;

	if (!port)
		return link->stop_error;
	if (link->trace.calibrated)
		ret = shiba_link_quiesce(link);
	if (link->bypass) {
		err = shiba_phy_restore(regs->map, SHIBA_PHY_ISOLATED | regs->retained);
		ret = ret ?: err;
	}
	if (link->mapped)
		devres_release_group(port, regs);
	if (link->mux) {
		if (!ret)
			ret = shiba_power_check(regs->map, regs->perst, regs->enable, true,
						regs->retained, NULL);
		if (!ret)
			ret = shiba_clkreq_check(regs->clkreq, true);
		if (!ret)
			ret = shiba_power_idle(port);
		ret = shiba_clkreq_stop(regs->clkreq, ret);
	}
	if (link->radio)
		ret = shiba_radio_stop(port, regs->map, regs->perst, regs->enable,
				       regs->clkreq, link->settled, regs->retained, NULL, ret);
	if (!IS_ERR_OR_NULL(regs->clkreq))
		gpiochip_free_own_desc(regs->clkreq);
	if (!IS_ERR_OR_NULL(regs->perst))
		gpiod_put(regs->perst);
	if (!IS_ERR_OR_NULL(regs->enable))
		gpiod_put(regs->enable);
	pm_runtime_put_noidle(link->ufs);
	put_device(link->ufs);
	link->ufs = NULL;
	link->port = NULL;
	link->stop_error = ret;
	return ret;
}

static int shiba_wlan_link_start(struct platform_device *pdev, struct shiba_wlan_link *link)
{
	int ret, err;

	if (link->attempted)
		return -EALREADY;
	link->attempted = true;
	ret = shiba_link_get_ufs(link);
	if (ret)
		return ret;
	link->port = &pdev->dev;
	link->regs.retain_test = true;
	ret = shiba_link_power(link);
	if (!ret)
		ret = shiba_link_calibrate(link);
	if (!ret)
		ret = shiba_link_train(link);
	if (!ret)
		return 0;
	err = shiba_wlan_link_stop(link);
	if (err)
		dev_err(&pdev->dev, "link failure %d, rollback failed %d\n", ret, err);
	return ret;
}

#endif /* SHIBA_WLAN_LINK_H */
