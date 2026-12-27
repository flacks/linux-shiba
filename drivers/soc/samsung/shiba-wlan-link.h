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
	if (val != (SHIBA_PHY_ISOLATED | regs->retained))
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
	ret = shiba_radio_start(regs->map, regs->perst, regs->enable, &link->settled,
				regs->retained);
	if (!ret)
		ret = shiba_clkreq_start(regs->map, regs->perst, regs->enable,
					 regs->clkreq, &link->mux, regs->retained);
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

#if defined(CONFIG_SHIBA_RAM_WLAN_RESTART) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
/* After the first shutdown, lifting isolation alone leaves the PHY down.
 * Only read SOC and UDBG here. Require two equal samples with reset low.
 */
static int shiba_restart_pair(const struct shiba_phy_io *regs, u32 level, u32 *word)
{
	struct shiba_pll_sample check;
	u32 state;
	int i, ret;

	for (i = 0; i < 2; i++) {
		udelay(10);
		ret = shiba_phy_pins(regs);
		if (!ret)
			ret = regmap_read(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &state);
		if (ret)
			return ret;
		if (regs->retained != BIT(10) ||
		    (state != (SHIBA_PMA_DOWN_BYPASS | BIT(10)) &&
		     state != (SHIBA_PHY_ACTIVE | BIT(10))) ||
		    (i && state != *word))
			return -EIO;
		*word = state;
		ret = shiba_pll_read(regs->soc, regs->udbg, &check);
		if (ret || !shiba_pll_gated(&check) || check.level != level)
			return ret ?: -EBUSY;
	}
	return 0;
}

/* Roll back a partial start only while the source is still the oscillator.
 * Never read PHY or DBI here, including after a PLL lock timeout.
 */
static int shiba_restart_clocks(struct shiba_phy_io *regs, struct shiba_pll_sample *check,
				bool restoring)
{
	u32 state;
	int ret;

	ret = shiba_phy_pins(regs);
	if (!ret)
		ret = regmap_read(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &state);
	if (ret || regs->retained != BIT(10) ||
	    (state != (SHIBA_PMA_DOWN_BYPASS | BIT(10)) &&
	     (!restoring || state != (SHIBA_PHY_ACTIVE | BIT(10)))))
		return ret ?: -EIO;
	ret = shiba_pll_read(regs->soc, regs->udbg, check);
	if (ret || check->source != SHIBA_SOURCE_TCXO ||
	    (check->control & ~SHIBA_PLL_INIT) != SHIBA_PLL_CTRL_GATED)
		return ret ?: -EIO;
	return 0;
}

static int shiba_restart_restore(struct shiba_phy_io *regs)
{
	struct shiba_pll_sample check;
	u32 word;
	int ret, i, err = 0;

	ret = shiba_restart_clocks(regs, &check, true);
	if (ret)
		return ret;
	for (i = 0; check.level == SHIBA_LEVEL_ON && i < 2; i++) {
		writel(SHIBA_LEVEL_OSC, regs->soc);
		ret = shiba_restart_clocks(regs, &check, true);
		if (ret)
			return ret;
		if (i)
			err = -EAGAIN;
	}
	if (check.control & SHIBA_PLL_INIT) {
		if (check.level != SHIBA_LEVEL_OSC)
			return -EIO;
		check.control = SHIBA_PLL_CTRL_GATED;
		check.status = 0;
		ret = shiba_pll_stop(regs->soc, regs->udbg, &check);
		if (ret && ret != -EAGAIN)
			return ret;
		err = err ?: ret;
	}
	for (i = 0; check.level == SHIBA_LEVEL_OSC && i < 2; i++) {
		ret = shiba_restart_pair(regs, SHIBA_LEVEL_OSC, &word);
		if (ret)
			return ret;
		writel(0, regs->soc);
		check.level = readl(regs->soc);
		if (i)
			err = -EAGAIN;
	}
	return shiba_restart_pair(regs, 0, &word) ?: err;
}

/* Reverse channel 1's own PMA power-down. With reset held and the
 * external PLL locked, only these write-only steps may precede 0x401.
 * Never touch channel 0 or change the PMU retention request.
 */
static int shiba_restart_wake(struct shiba_phy_io *regs)
{
	struct shiba_pll_sample check;
	u32 state;
	int i, ret;

	for (i = 0; i < 2; i++) {
		udelay(10);
		ret = shiba_restart_clocks(regs, &check, false);
		if (ret || check.level != SHIBA_LEVEL_ON ||
		    !(check.control & SHIBA_PLL_INIT) || !(check.status & SHIBA_PLL_LOCK))
			return ret ?: -EAGAIN;
		ret = regmap_read(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &state);
		if (ret || state != (SHIBA_PMA_DOWN_BYPASS | BIT(10)))
			return ret ?: -EIO;
	}

	writel(0, regs->phy + 0x00c);
	writel(0x55, regs->phy + 0x928);
	writel(2, regs->phy + 0x580);
	writel(0, regs->phy + 0x208);
	writel(0, regs->phy + 0x1044);
	writel(0, regs->phy + 0x1048);
	writel(0, regs->phy + 0x104c);
	writel(0, regs->phy + 0x1050);
	writel(0, regs->phy + 0x185c);
	udelay(10);
	return 0;
}

static int shiba_restart_calibrate(struct shiba_wlan_link *link)
{
	struct shiba_phy_pll_trace *t = &link->trace;
	struct shiba_phy_io *regs = &link->regs;
	struct shiba_pll_sample before = {
		.control = SHIBA_PLL_CTRL_GATED,
		.level = SHIBA_LEVEL_ON,
		.source = SHIBA_SOURCE_TCXO,
	};
	struct shiba_pll_sample running = {};
	u32 state, cap, eq;
	int ret, err, i;

	ret = shiba_restart_pair(regs, 0, &state);
	if (ret || state != (SHIBA_PMA_DOWN_BYPASS | BIT(10)))
		return ret ?: -EAGAIN;
	dev_info(link->port, "restart isolated bypass=%x\n", state);
	writel(SHIBA_LEVEL_ON, regs->soc);
	ret = shiba_restart_pair(regs, SHIBA_LEVEL_ON, &state);
	if (ret || state != (SHIBA_PMA_DOWN_BYPASS | BIT(10))) {
		ret = ret ?: -EAGAIN;
		goto restore;
	}
	dev_info(link->port, "restart level pmu=%x\n", state);
	ret = shiba_pll_enable(regs, &before, &running);
	if (ret)
		goto restore;

	ret = shiba_restart_wake(regs);
	if (ret)
		goto restore;
	dev_info(link->port, "restart PMA wake requested\n");

	/* No PHY reads or controller accesses until both samples pass. */
	for (i = 0; i < 2; i++) {
		udelay(10);
		ret = shiba_phy_pins(regs);
		if (!ret)
			ret = regmap_read(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &state);
		if (ret)
			goto restore;
		dev_info(link->port, "restart PMU sample=%d value=%x\n", i, state);
		if (state != (SHIBA_PHY_ACTIVE | BIT(10))) {
			ret = -EHOSTDOWN;
			goto restore;
		}
	}
	t->input = link->gates;
	ret = shiba_phy_pll_pair(regs, &running, &t->locked, &t->input[1]);
	if (ret || t->locked != shiba_precal_pll(regs) || t->input[1] != SHIBA_INPUT_CLOSED) {
		dev_err(link->port, "restart PHY check=%d lock=%x gate=%x\n",
			ret, t->locked, t->input[1]);
		ret = ret ?: -EBUSY;
		goto restore;
	}
	for (i = 0; i < 2; i++) {
		ret = shiba_phy_active(regs);
		if (!ret)
			ret = shiba_dbi_cap_read(regs, &cap);
		if (!ret)
			ret = shiba_dbi_eq_read(regs, cap, &eq);
		if (ret || (i && t->dbi_cap != cap) || eq != SHIBA_GEN3_IDLE) {
			dev_err(link->port, "restart controller sample=%d error=%d\n", i, ret);
			ret = ret ?: -EAGAIN;
			goto restore;
		}
		t->dbi_cap = cap;
	}
	t->keep_calibrated = true;
	ret = shiba_gate_cycle(regs, &running, t, SHIBA_WLAN_SEQUENCE);
	dev_info(link->port, "restart PLL before=%x open=%x selected=%x reset=%x calibrated=%u\n",
		 t->locked, t->open, t->selected, t->released, t->calibrated);
	if (t->gate_pending || t->down_clocks_restored) {
		if (ret)
			return ret;
		return t->calibrated && t->gate_pending ? 0 : -EIO;
	}
restore:
	err = shiba_restart_restore(regs);
	if (err)
		dev_err(link->port, "restart clock restore failed (%d)\n", err);
	return err ?: ret ?: -EIO;
}
#endif

/* Two matching cold samples before the shared PLL and PMA sequence. */
static int shiba_link_calibrate(struct shiba_wlan_link *link)
{
	struct shiba_phy_pll_trace *t = &link->trace;
	struct shiba_phy_io *regs = &link->regs;
	struct shiba_pll_sample first, running;
	u32 active, cap, eq, levels[3];
	int ret, i;

	ret = shiba_power_check(regs->map, regs->perst, regs->enable, true,
				regs->retained, NULL);
	if (!ret)
		ret = shiba_phy_pins(regs);
	if (ret)
		return ret;
	link->bypass = true;
	ret = regmap_update_bits(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1,
				 ZUMA_PCIE_PHY_BYPASS, ZUMA_PCIE_PHY_BYPASS);
	if (ret)
		return ret;
#if defined(CONFIG_SHIBA_RAM_WLAN_RESTART) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (regs->retained)
		return shiba_restart_calibrate(link);
#endif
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

static int shiba_link_failure(const char *stage, int err)
{
#if defined(CONFIG_SHIBA_RAM_WLAN_STATION) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	pr_err("station link stop failed stage=%s error=%d\n", stage, err);
#else
	(void)stage;
#endif
	return err;
}

/* A lost guard forbids further PHY programming. PERST, isolation and
 * radio cleanup still run. Do not clear the retained PMU bit.
 */
static int shiba_link_quiesce(struct shiba_wlan_link *link)
{
	struct shiba_phy_pll_trace *t = &link->trace;
	struct shiba_phy_io *regs = &link->regs;
	const char *stage = "cfg-check";
	int ret = 0, err;

	if (link->routed) {
		if (regs->decode_pending || regs->bridge_decode)
			ret = -EBUSY;
		else
			ret = shiba_cfg_check(regs, true, true);
		if (!ret) {
			stage = "cfg-restore";
			ret = shiba_cfg_restore(regs, shiba_cfg_order, ARRAY_SIZE(shiba_cfg_order));
		}
		if (ret)
			regs->uncertain = true;
		link->routed = false;
	}
	if (!ret)
		stage = "release";
	if (link->release)
		ret = shiba_release_stop(regs, t, ret);
	if (regs->uncertain)
		return shiba_link_failure(stage, ret ?: -EIO);
	if (!ret)
		stage = "eq";
	if (link->eq) {
		err = shiba_eq_restore(regs, t);
		ret = ret ?: err;
	}
	if (!ret)
		stage = "l1";
	if (link->exit)
		ret = shiba_l1_stop(regs, true, ret);
	if (!ret)
		stage = "hold";
	err = shiba_hold_release(regs);
	if (!err)
		err = shiba_hold_check(regs, false, SHIBA_L2_BASE, 0, &t->reverted);
	ret = ret ?: err;
	if (!ret)
		stage = "pma";
	err = shiba_pma_shutdown(regs, t, true);
	if (err != -EHOSTDOWN || !t->down_clocks_restored)
		return shiba_link_failure(stage, ret ?: err ?: -EIO);
	t->gate_pending = false;
	return ret ? shiba_link_failure(stage, ret) : 0;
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
		if (err)
			shiba_link_failure("phy", err);
		ret = ret ?: err;
	}
	if (link->mapped)
		devres_release_group(port, regs);
	if (link->mux) {
		if (!ret) {
			ret = shiba_power_check(regs->map, regs->perst, regs->enable, true,
						regs->retained, NULL);
			if (ret)
				shiba_link_failure("power-check", ret);
		}
		if (!ret) {
			ret = shiba_clkreq_check(regs->clkreq, true);
			if (ret)
				shiba_link_failure("clkreq-check", ret);
		}
		if (!ret) {
			ret = shiba_power_idle(port);
			if (ret)
				shiba_link_failure("power-idle", ret);
		}
		err = shiba_clkreq_stop(regs->clkreq, ret);
		if (err && !ret)
			shiba_link_failure("clkreq", err);
		ret = err;
	}
	if (link->radio) {
		err = shiba_radio_stop(port, regs->map, regs->perst, regs->enable,
				       regs->clkreq, link->settled, regs->retained, NULL, ret);
		if (err && !ret)
			shiba_link_failure("radio", err);
		ret = err;
	}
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
	if (ret)
		dev_err(&pdev->dev, "link power failed (%d)\n", ret);
	else {
		ret = shiba_link_calibrate(link);
		if (ret)
			dev_err(&pdev->dev, "link calibration failed (%d)\n", ret);
		else
			ret = shiba_link_train(link);
	}
	if (!ret)
		return 0;
	err = shiba_wlan_link_stop(link);
	if (err)
		dev_err(&pdev->dev, "link failure %d, rollback failed %d\n", ret, err);
	return ret;
}

#endif /* SHIBA_WLAN_LINK_H */
