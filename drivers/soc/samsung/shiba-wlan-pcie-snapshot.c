// SPDX-License-Identifier: GPL-2.0-only
/* Shiba WLAN handoff observations and opt-in reset and PHY tests. */
#define pr_fmt(fmt) "shiba-wlan-pcie: " fmt

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/samsung/exynos-pmu.h>
#include <linux/soc/samsung/exynos-regs-pmu.h>
#include <linux/soc/samsung/shiba.h>

#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
#include "shiba-wlan-claim.h"
#include "shiba-wlan-root-scan.h"
#endif

#define ZUMA_PCIE_PHY_BYPASS	BIT(0)

static bool shiba_cell(struct device_node *np, const char *key, u32 want)
{
	u32 value;

	return of_property_count_u32_elems(np, key) == 1 &&
	       !of_property_read_u32(np, key, &value) && value == want;
}

static bool shiba_wlan_port(struct device_node *np)
{
	struct device_node *wlan __free(device_node) = of_get_child_by_name(np, "wlan");

	return of_device_is_available(np) && of_node_is_type(np, "pci") &&
	       of_device_is_compatible(np, "samsung,exynos-pcie-rc") &&
	       shiba_cell(np, "ch-num", 1) && shiba_cell(np, "ip-ver", 0x986500) &&
	       shiba_cell(np, "num-lanes", 1) && shiba_cell(np, "max-link-speed", 3) &&
	       shiba_cell(np, "pmu-offset", ZUMA_PHY_CTRL_PCIE_GEN3A_1) &&
	       wlan && of_device_is_available(wlan) &&
	       of_device_is_compatible(wlan, "android,bcmdhd_wlan") &&
	       shiba_cell(wlan, "ch-num", 1);
}

struct shiba_wlan_block {
	const char *name;
	resource_size_t base;
	resource_size_t size;
};

static bool shiba_wlan_resources(struct platform_device *pdev)
{
	static const struct shiba_wlan_block blocks[] = {
		{ "elbi",   0x13120000, 0x2000 },
		{ "pcs",    0x13140000, 0x5000 },
		{ "phy",    0x13160000, 0x3000 },
		{ "dbi",    0x13400000, 0x381000 },
		{ "config", 0x60ffe000, 0x2000 },
	};
	struct device_node *np = pdev->dev.of_node;
	struct of_pci_range_parser parser;
	struct of_pci_range mem;
	struct resource *res;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(blocks); i++) {
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, blocks[i].name);
		if (!res || res->start != blocks[i].base || resource_size(res) != blocks[i].size)
			return false;
	}

	/* One identity-mapped MEM window, separate from the config aperture. */
	return of_property_count_u32_elems(np, "ranges") == 7 &&
	       !of_pci_range_parser_init(&parser, np) && of_range_count(&parser) == 1 &&
	       of_pci_range_parser_one(&parser, &mem) && (mem.flags & IORESOURCE_MEM) &&
	       mem.cpu_addr == 0x60000000 && mem.pci_addr == mem.cpu_addr &&
	       mem.size == 0xff0000;
}

/* Diagnostic callers hold the port lock and reject bound devices.
 * A bound host may recheck its own resources before powering the PHY.
 */
static int shiba_wlan_check(struct platform_device *pdev, unsigned int *val)
{
	struct device_node *np = pdev->dev.of_node;
	struct device_node *pmu __free(device_node) =
		of_parse_phandle(np, "samsung,syscon-phandle", 0);
	struct resource res;
	struct regmap *map;

	if (!shiba_wlan_port(np) || !shiba_wlan_resources(pdev))
		return -EINVAL;
	if (!pmu || !of_device_is_compatible(pmu, "google,zuma-pmu") ||
	    !of_device_is_available(pmu) || of_address_to_resource(pmu, 0, &res) ||
	    res.start != 0x15460000 || resource_size(&res) != 0x10000)
		return -ENODEV;

	/* Require the secure regmap registered by exynos-pmu. */
	map = exynos_get_pmu_regmap_by_phandle(pmu, NULL);
	if (IS_ERR(map))
		return PTR_ERR(map);
	return regmap_read(map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, val);
}

static int __init shiba_wlan_snapshot(struct platform_device *pdev)
{
	unsigned int val;
	int ret;

	guard(device)(&pdev->dev);
	if (pdev->dev.driver)
		return -EBUSY;
	ret = shiba_wlan_check(pdev, &val);
	if (ret)
		return ret;

	pr_info("channel 1 resources verified, PHY isolation %s\n",
		val & ZUMA_PCIE_PHY_BYPASS ? "bypassed" : "enabled");
	return 0;
}

static const struct file_operations shiba_wlan_clocks_fops;
static const struct file_operations shiba_wlan_elbi_fops;
static const struct file_operations shiba_wlan_perst_fops;
#ifdef CONFIG_SHIBA_WLAN_PHY_TEST
static const struct file_operations shiba_wlan_setup_fops;
static const struct file_operations shiba_wlan_phy_fops;
static const struct file_operations shiba_wlan_pll_fops;
static const struct file_operations shiba_wlan_state_fops;
static const struct file_operations shiba_wlan_level_fops;
static const struct file_operations shiba_wlan_joint_fops;
static const struct file_operations shiba_wlan_input_fops;
static const struct file_operations shiba_wlan_gate_fops;
static const struct file_operations shiba_wlan_source_fops;
static const struct file_operations shiba_wlan_reset_fops;
static const struct file_operations shiba_wlan_down_fops;
static const struct file_operations shiba_wlan_cal_fops;
static const struct file_operations shiba_wlan_l2_fops;
static const struct file_operations shiba_wlan_exit_fops;
static const struct file_operations shiba_wlan_gating_fops;
static const struct file_operations shiba_wlan_cap_fops;
static const struct file_operations shiba_wlan_eq_fops;
static const struct file_operations shiba_wlan_cal_eq_fops;
static const struct file_operations shiba_wlan_eq_cycle_fops;
static const struct file_operations shiba_wlan_hold_fops;
static const struct file_operations shiba_wlan_sequence_fops;
static const struct file_operations shiba_wlan_power_fops;
static const struct file_operations shiba_wlan_clkreq_fops;
static const struct file_operations shiba_wlan_powered_fops;
static const struct file_operations shiba_wlan_powered_reset_fops;
static const struct file_operations shiba_wlan_powered_cal_fops;
static const struct file_operations shiba_wlan_powered_sequence_fops;
#ifdef CONFIG_SHIBA_WLAN_RETAIN_TEST
static const struct file_operations shiba_wlan_retain_fops;
#endif
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
static const struct file_operations shiba_wlan_release_fops;
static const struct file_operations shiba_wlan_mode_fops;
static const struct file_operations shiba_wlan_linkdown_fops;
static const struct file_operations shiba_wlan_pending_fops;
static const struct file_operations shiba_wlan_qch_fops;
static const struct file_operations shiba_wlan_mnak_fops;
static const struct file_operations shiba_wlan_root_port_fops;
static const struct file_operations shiba_wlan_port_cal_fops;
static const struct file_operations shiba_wlan_bridge_fops;
static const struct file_operations shiba_wlan_atu_stage_fops;
static const struct file_operations shiba_wlan_atu_toggle_fops;
static const struct file_operations shiba_wlan_bridge_mem_fops;
static const struct file_operations shiba_wlan_bridge_size_fops;
static const struct file_operations shiba_wlan_bridge_serr_fops;
static const struct file_operations shiba_wlan_bridge_rrs_fops;
static const struct file_operations shiba_wlan_bridge_intx_fops;
static const struct file_operations shiba_wlan_root_setup_fops;
static const struct file_operations shiba_wlan_root_scan_fops;
static const struct file_operations shiba_wlan_ep_scan_fops;
static const struct file_operations shiba_wlan_live_scan_fops;
static const struct file_operations shiba_wlan_claim_fops;
static const struct file_operations shiba_wlan_match_fops;
static const struct file_operations shiba_wlan_owned_layout_fops;
static const struct file_operations shiba_wlan_owned_decode_fops;
static const struct file_operations shiba_wlan_owned_chipid_fops;
static const struct file_operations shiba_wlan_live_config_fops;
static const struct file_operations shiba_wlan_port_timing_fops;
static const struct file_operations shiba_wlan_link_state_fops;
static const struct file_operations shiba_wlan_train_fops;
static const struct file_operations shiba_wlan_route_fops;
static const struct file_operations shiba_wlan_id_fops;
static const struct file_operations shiba_wlan_header_fops;
static const struct file_operations shiba_wlan_inventory_fops;
static const struct file_operations shiba_wlan_caps_fops;
static const struct file_operations shiba_wlan_rom_fops;
static const struct file_operations shiba_wlan_rom_size_fops;
static const struct file_operations shiba_wlan_extcfg_fops;
static const struct file_operations shiba_wlan_extcaps_fops;
static const struct file_operations shiba_wlan_l1ss_fops;
static const struct file_operations shiba_wlan_pcie_ctl_fops;
static const struct file_operations shiba_wlan_rcb_fops;
static const struct file_operations shiba_wlan_ep_intx_fops;
static const struct file_operations shiba_wlan_common_clock_fops;
static const struct file_operations shiba_wlan_retrain_fops;
static const struct file_operations shiba_wlan_pci_read_fops;
static const struct file_operations shiba_wlan_pci_ext_fops;
static const struct file_operations shiba_wlan_pci_vc_fops;
static const struct file_operations shiba_wlan_pme_fops;
static const struct file_operations shiba_wlan_selector_fops;
static const struct file_operations shiba_wlan_page_fops;
static const struct file_operations shiba_wlan_chipid_fops;
static const struct file_operations shiba_wlan_erom_fops;
static const struct file_operations shiba_wlan_oobr_fops;
static const struct file_operations shiba_wlan_coreinfo_fops;
static const struct file_operations shiba_wlan_erom1_fops;
static const struct file_operations shiba_wlan_erom2_fops;
static const struct file_operations shiba_wlan_erom2_cores_fops;
static const struct file_operations shiba_wlan_oobr_cores_fops;
static const struct file_operations shiba_wlan_bars_fops;
static const struct file_operations shiba_wlan_assign_fops;
static const struct file_operations shiba_wlan_layout_fops;
static const struct file_operations shiba_wlan_decode_fops;
static const struct file_operations shiba_wlan_windows_fops;
#endif
#endif

static int __init __maybe_unused shiba_wlan_init(void)
{
	struct device_node *np __free(device_node) = of_find_node_by_path("/pcie@13120000");
	struct platform_device *pdev;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA") || !np)
		return 0;
	pdev = of_find_device_by_node(np);
	if (!pdev)
		return -ENODEV;
	ret = shiba_wlan_snapshot(pdev);
	put_device(&pdev->dev);
	if (ret) {
		pr_warn("snapshot unavailable: %pe\n", ERR_PTR(ret));
	} else {
		debugfs_create_file("shiba-wlan-clocks", 0400, NULL, NULL,
				    &shiba_wlan_clocks_fops);
		debugfs_create_file("shiba-wlan-elbi", 0400, NULL, NULL,
				    &shiba_wlan_elbi_fops);
		debugfs_create_file("shiba-wlan-perst", 0200, NULL, NULL,
				    &shiba_wlan_perst_fops);
#ifdef CONFIG_SHIBA_WLAN_PHY_TEST
		debugfs_create_file("shiba-wlan-setup", 0400, NULL, NULL,
				    &shiba_wlan_setup_fops);
		debugfs_create_file("shiba-wlan-phy", 0200, NULL, NULL,
				    &shiba_wlan_phy_fops);
		debugfs_create_file("shiba-wlan-pll", 0200, NULL, NULL,
				    &shiba_wlan_pll_fops);
		debugfs_create_file("shiba-wlan-phy-state", 0200, NULL, NULL,
				    &shiba_wlan_state_fops);
		debugfs_create_file("shiba-wlan-level", 0200, NULL, NULL,
				    &shiba_wlan_level_fops);
		debugfs_create_file("shiba-wlan-level-pll", 0200, NULL, NULL,
				    &shiba_wlan_joint_fops);
		debugfs_create_file("shiba-wlan-input", 0200, NULL, NULL,
				    &shiba_wlan_input_fops);
		debugfs_create_file("shiba-wlan-gate", 0200, NULL, NULL,
				    &shiba_wlan_gate_fops);
		debugfs_create_file("shiba-wlan-source", 0200, NULL, NULL,
				    &shiba_wlan_source_fops);
		debugfs_create_file("shiba-wlan-reset", 0200, NULL, NULL,
				    &shiba_wlan_reset_fops);
		debugfs_create_file("shiba-wlan-pma-down", 0200, NULL, NULL,
				    &shiba_wlan_down_fops);
		debugfs_create_file("shiba-wlan-pma-cal", 0200, NULL, NULL,
				    &shiba_wlan_cal_fops);
		debugfs_create_file("shiba-wlan-pma-l2", 0200, NULL, NULL,
				    &shiba_wlan_l2_fops);
		debugfs_create_file("shiba-wlan-pma-exit", 0200, NULL, NULL,
				    &shiba_wlan_exit_fops);
		debugfs_create_file("shiba-wlan-pma-gating", 0200, NULL, NULL,
				    &shiba_wlan_gating_fops);
		debugfs_create_file("shiba-wlan-dbi-cap", 0200, NULL, NULL,
				    &shiba_wlan_cap_fops);
		debugfs_create_file("shiba-wlan-dbi-eq", 0200, NULL, NULL,
				    &shiba_wlan_eq_fops);
		debugfs_create_file("shiba-wlan-pma-eq", 0200, NULL, NULL,
				    &shiba_wlan_cal_eq_fops);
		debugfs_create_file("shiba-wlan-pma-eq-cycle", 0200, NULL, NULL,
				    &shiba_wlan_eq_cycle_fops);
		debugfs_create_file("shiba-wlan-pma-l2-hold", 0200, NULL, NULL,
				    &shiba_wlan_hold_fops);
		debugfs_create_file("shiba-wlan-pma-sequence", 0200, NULL, NULL,
				    &shiba_wlan_sequence_fops);
		debugfs_create_file("shiba-wlan-power", 0200, NULL, NULL,
				    &shiba_wlan_power_fops);
		debugfs_create_file("shiba-wlan-clkreq", 0200, NULL, NULL,
				    &shiba_wlan_clkreq_fops);
		debugfs_create_file("shiba-wlan-powered-source", 0200, NULL, NULL,
				    &shiba_wlan_powered_fops);
		debugfs_create_file("shiba-wlan-powered-reset", 0200, NULL, NULL,
				    &shiba_wlan_powered_reset_fops);
		debugfs_create_file("shiba-wlan-powered-cal", 0200, NULL, NULL,
				    &shiba_wlan_powered_cal_fops);
		debugfs_create_file("shiba-wlan-powered-sequence", 0200, NULL, NULL,
				    &shiba_wlan_powered_sequence_fops);
#ifdef CONFIG_SHIBA_WLAN_RETAIN_TEST
		debugfs_create_file("shiba-wlan-retain", 0200, NULL, NULL,
				    &shiba_wlan_retain_fops);
#endif
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
		debugfs_create_file("shiba-wlan-release", 0200, NULL, NULL,
				    &shiba_wlan_release_fops);
		debugfs_create_file("shiba-wlan-mode", 0200, NULL, NULL,
				    &shiba_wlan_mode_fops);
		debugfs_create_file("shiba-wlan-linkdown", 0200, NULL, NULL,
				    &shiba_wlan_linkdown_fops);
		debugfs_create_file("shiba-wlan-pending", 0200, NULL, NULL,
				    &shiba_wlan_pending_fops);
		debugfs_create_file("shiba-wlan-qch", 0200, NULL, NULL,
				    &shiba_wlan_qch_fops);
		debugfs_create_file("shiba-wlan-mnak", 0200, NULL, NULL,
				    &shiba_wlan_mnak_fops);
		debugfs_create_file("shiba-wlan-root-port", 0200, NULL, NULL,
				    &shiba_wlan_root_port_fops);
		debugfs_create_file("shiba-wlan-port-cal", 0200, NULL, NULL,
				    &shiba_wlan_port_cal_fops);
		debugfs_create_file("shiba-wlan-bridge", 0200, NULL, NULL,
				    &shiba_wlan_bridge_fops);
		debugfs_create_file("shiba-wlan-atu-stage", 0200, NULL, NULL,
				    &shiba_wlan_atu_stage_fops);
		debugfs_create_file("shiba-wlan-atu-toggle", 0200, NULL, NULL,
				    &shiba_wlan_atu_toggle_fops);
		debugfs_create_file("shiba-wlan-bridge-mem", 0200, NULL, NULL,
				    &shiba_wlan_bridge_mem_fops);
		debugfs_create_file("shiba-wlan-bridge-size", 0200, NULL, NULL,
				    &shiba_wlan_bridge_size_fops);
		debugfs_create_file("shiba-wlan-bridge-serr", 0200, NULL, NULL,
				    &shiba_wlan_bridge_serr_fops);
		debugfs_create_file("shiba-wlan-bridge-rrs", 0200, NULL, NULL,
				    &shiba_wlan_bridge_rrs_fops);
		debugfs_create_file("shiba-wlan-bridge-intx", 0200, NULL, NULL,
				    &shiba_wlan_bridge_intx_fops);
		debugfs_create_file("shiba-wlan-root-setup", 0200, NULL, NULL,
				    &shiba_wlan_root_setup_fops);
		debugfs_create_file("shiba-wlan-root-scan", 0200, NULL, NULL,
				    &shiba_wlan_root_scan_fops);
		debugfs_create_file("shiba-wlan-ep-scan", 0200, NULL, NULL,
				    &shiba_wlan_ep_scan_fops);
		debugfs_create_file("shiba-wlan-live-scan", 0200, NULL, NULL,
				    &shiba_wlan_live_scan_fops);
		debugfs_create_file("shiba-wlan-claim", 0200, NULL, NULL,
				    &shiba_wlan_claim_fops);
		debugfs_create_file("shiba-wlan-match", 0200, NULL, NULL,
				    &shiba_wlan_match_fops);
		debugfs_create_file("shiba-wlan-owned-layout", 0200, NULL, NULL,
				    &shiba_wlan_owned_layout_fops);
		debugfs_create_file("shiba-wlan-owned-decode", 0200, NULL, NULL,
				    &shiba_wlan_owned_decode_fops);
		debugfs_create_file("shiba-wlan-owned-chipid", 0200, NULL, NULL,
				    &shiba_wlan_owned_chipid_fops);
		debugfs_create_file("shiba-wlan-live-config", 0200, NULL, NULL,
				    &shiba_wlan_live_config_fops);
		debugfs_create_file("shiba-wlan-port-timing", 0200, NULL, NULL,
				    &shiba_wlan_port_timing_fops);
		debugfs_create_file("shiba-wlan-link-state", 0200, NULL, NULL,
				    &shiba_wlan_link_state_fops);
		debugfs_create_file("shiba-wlan-train", 0200, NULL, NULL,
				    &shiba_wlan_train_fops);
		debugfs_create_file("shiba-wlan-route", 0200, NULL, NULL,
				    &shiba_wlan_route_fops);
		debugfs_create_file("shiba-wlan-id", 0200, NULL, NULL,
				    &shiba_wlan_id_fops);
		debugfs_create_file("shiba-wlan-header", 0200, NULL, NULL,
				    &shiba_wlan_header_fops);
		debugfs_create_file("shiba-wlan-inventory", 0200, NULL, NULL,
				    &shiba_wlan_inventory_fops);
		debugfs_create_file("shiba-wlan-caps", 0200, NULL, NULL,
				    &shiba_wlan_caps_fops);
		debugfs_create_file("shiba-wlan-rom", 0200, NULL, NULL,
				    &shiba_wlan_rom_fops);
		debugfs_create_file("shiba-wlan-rom-size", 0200, NULL, NULL,
				    &shiba_wlan_rom_size_fops);
		debugfs_create_file("shiba-wlan-extcfg", 0200, NULL, NULL,
				    &shiba_wlan_extcfg_fops);
		debugfs_create_file("shiba-wlan-extcaps", 0200, NULL, NULL,
				    &shiba_wlan_extcaps_fops);
		debugfs_create_file("shiba-wlan-l1ss", 0200, NULL, NULL,
				    &shiba_wlan_l1ss_fops);
		debugfs_create_file("shiba-wlan-pcie-ctl", 0200, NULL, NULL,
				    &shiba_wlan_pcie_ctl_fops);
		debugfs_create_file("shiba-wlan-rcb", 0200, NULL, NULL,
				    &shiba_wlan_rcb_fops);
		debugfs_create_file("shiba-wlan-ep-intx", 0200, NULL, NULL,
				    &shiba_wlan_ep_intx_fops);
		debugfs_create_file("shiba-wlan-common-clock", 0200, NULL, NULL,
				    &shiba_wlan_common_clock_fops);
		debugfs_create_file("shiba-wlan-retrain", 0200, NULL, NULL,
				    &shiba_wlan_retrain_fops);
		debugfs_create_file("shiba-wlan-pci-read", 0200, NULL, NULL,
				    &shiba_wlan_pci_read_fops);
		debugfs_create_file("shiba-wlan-pci-ext", 0200, NULL, NULL,
				    &shiba_wlan_pci_ext_fops);
		debugfs_create_file("shiba-wlan-pci-vc", 0200, NULL, NULL,
				    &shiba_wlan_pci_vc_fops);
		debugfs_create_file("shiba-wlan-pme", 0200, NULL, NULL,
				    &shiba_wlan_pme_fops);
		debugfs_create_file("shiba-wlan-selector", 0200, NULL, NULL,
				    &shiba_wlan_selector_fops);
		debugfs_create_file("shiba-wlan-page", 0200, NULL, NULL,
				    &shiba_wlan_page_fops);
		debugfs_create_file("shiba-wlan-chipid", 0200, NULL, NULL,
				    &shiba_wlan_chipid_fops);
		debugfs_create_file("shiba-wlan-erom", 0200, NULL, NULL,
				    &shiba_wlan_erom_fops);
		debugfs_create_file("shiba-wlan-oobr", 0200, NULL, NULL,
				    &shiba_wlan_oobr_fops);
		debugfs_create_file("shiba-wlan-coreinfo", 0200, NULL, NULL,
				    &shiba_wlan_coreinfo_fops);
		debugfs_create_file("shiba-wlan-erom1", 0200, NULL, NULL,
				    &shiba_wlan_erom1_fops);
		debugfs_create_file("shiba-wlan-erom2", 0200, NULL, NULL,
				    &shiba_wlan_erom2_fops);
		debugfs_create_file("shiba-wlan-erom2-cores", 0200, NULL, NULL,
				    &shiba_wlan_erom2_cores_fops);
		debugfs_create_file("shiba-wlan-oobr-cores", 0200, NULL, NULL,
				    &shiba_wlan_oobr_cores_fops);
		debugfs_create_file("shiba-wlan-bars", 0200, NULL, NULL,
				    &shiba_wlan_bars_fops);
		debugfs_create_file("shiba-wlan-assign", 0200, NULL, NULL,
				    &shiba_wlan_assign_fops);
		debugfs_create_file("shiba-wlan-layout", 0200, NULL, NULL,
				    &shiba_wlan_layout_fops);
		debugfs_create_file("shiba-wlan-decode", 0200, NULL, NULL,
				    &shiba_wlan_decode_fops);
		debugfs_create_file("shiba-wlan-windows", 0200, NULL, NULL,
				    &shiba_wlan_windows_fops);
#endif
#endif
	}
	return ret;
}
#ifndef CONFIG_SHIBA_WLAN_HOST
late_initcall(shiba_wlan_init);
#endif

/*
 * Zuma cmucal-sfr.c (soc/gs 057ab18a9cc0). HSI2 also serves UFS.
 * No SYSREG access. Keep controller reads separate from clock snapshots.
 * RSTNSYNC gates describe clocks to synchronizers, not reset line levels.
 */
#define SHIBA_CMU_HSI2		0x13000000
#define SHIBA_HSI2_WINDOW	0x4000

static const struct {
	const char *name;
	u16 offset;
	u32 expected;
} shiba_hsi2_regs[] = {
	{ "noc_user", 0x610, 0x10 },
	{ "pcie_user", 0x620, 0x10 },
	{ "nocp_div", 0x1800, 1 },
	{ "ref", 0x201c, BIT(21) },
	{ "pma_apb", 0x2020, BIT(21) },
	{ "dbi", 0x2088, BIT(21) },
	{ "master", 0x208c, BIT(21) },
	{ "slave", 0x2090, BIT(21) },
	{ "apb", 0x2094, BIT(21) },
	{ "pcs_apb", 0x209c, BIT(21) },
	{ "rstsync_nocp", 0x20d4, BIT(21) },
	{ "rstsync_noc", 0x20d8, BIT(21) },
	{ "rstsync_osc", 0x20dc, BIT(21) },
	{ "qch_ref", 0x3000, 2 },
	{ "qch_apb", 0x3058, 2 },
	{ "qch_axi", 0x3060, 2 },
	{ "qch_pcs", 0x306c, 2 },
	{ "qch_pma", 0x3070, 2 },
	{ "udbg_apb", 0x2098, BIT(21) },
	{ "qch_dbg", 0x3068, 2 },
	{ "qch_udbg", 0x3074, 2 },
};

struct shiba_wlan_clocks {
	struct shiba_wlan_top top;
	u32 local[ARRAY_SIZE(shiba_hsi2_regs)];
};

static int shiba_wlan_clock_read(void __iomem *base, struct shiba_wlan_clocks *s)
{
	unsigned int i;
	int ret;

	ret = shiba_wlan_top_sample(&s->top);
	if (ret)
		return ret;
	if ((s->top.noc_mux | s->top.noc_div | s->top.pcie_mux | s->top.pcie_div) & BIT(16))
		return -EAGAIN;
	for (i = 0; i < ARRAY_SIZE(shiba_hsi2_regs); i++)
		s->local[i] = readl(base + shiba_hsi2_regs[i].offset);
	if ((s->local[0] | s->local[1] | s->local[2]) & BIT(16))
		return -EAGAIN;
	return 0;
}

/* Channel 1 controls in the first ELBI APB page on Zuma. */
#define SHIBA_APP_LTSSM_ENABLE		0x054
#define SHIBA_APP_XFER_PENDING		0x074
#define SHIBA_DEVICE_TYPE		0x080
#define SHIBA_RDLH_LINKUP		0x2c8
#define SHIBA_PM_DSTATE			0x2e8
#define SHIBA_LINKDOWN_RST_CTRL_SEL	0x3a0
#define SHIBA_SOFT_RESET		0x3a4
#define SHIBA_QCH_SEL			0x3a8
#define SHIBA_EXIT_MODE			0x3bc
#define SHIBA_SLV_PEND_SEL_NAK		0x3d8
#define SHIBA_MSTR_PEND_SEL_NAK		0x474

struct shiba_wlan_elbi {
	u32 ltssm_enable;
	u32 linkdown_reset;
	u32 soft_reset;
	u32 device_type;
	u32 slv_pend_sel_nak;
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
	u32 exit_mode;
#endif
};

static bool shiba_wlan_clocks_match(const struct shiba_wlan_clocks *s)
{
	const struct shiba_wlan_top *top = &s->top;
	unsigned int i;

	/* Exact handoff measured on Shiba, including the Q-channel controls. */
	if (top->noc_mux || top->noc_div != 1 || top->noc_gate != BIT(21) ||
	    top->pcie_mux || top->pcie_div || top->pcie_gate != BIT(21))
		return false;
	for (i = 0; i < ARRAY_SIZE(shiba_hsi2_regs); i++)
		if (s->local[i] != shiba_hsi2_regs[i].expected)
			return false;
	return true;
}

static int shiba_wlan_elbi_read(void __iomem *base, struct shiba_wlan_elbi *s, bool setup)
{
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
	s->exit_mode = 0;
#endif
	s->device_type = 0;
	s->slv_pend_sel_nak = 0;
	s->ltssm_enable = readl(base + SHIBA_APP_LTSSM_ENABLE);
	if (s->ltssm_enable)
		return -EBUSY;
	s->linkdown_reset = readl(base + SHIBA_LINKDOWN_RST_CTRL_SEL);
	if (s->linkdown_reset == ~0U)
		return -EIO;
	s->soft_reset = readl(base + SHIBA_SOFT_RESET);
	if (s->soft_reset == ~0U)
		return -EIO;
	if (!setup)
		return 0;

	/* Restrict the extra reads to the measured idle controller state. */
	if (s->linkdown_reset || s->soft_reset != 0xf)
		return -EBUSY;
	s->device_type = readl(base + SHIBA_DEVICE_TYPE);
	if (s->device_type == ~0U)
		return -EIO;
	s->slv_pend_sel_nak = readl(base + SHIBA_SLV_PEND_SEL_NAK);
	return s->slv_pend_sel_nak == ~0U ? -EIO : 0;
}

#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
/* Check the mode on a fresh boot without powering the endpoint. */
static int shiba_wlan_idle_mode(void __iomem *base, struct shiba_wlan_elbi *s)
{
	u32 first;

	if (s->device_type != 4 || s->slv_pend_sel_nak)
		return -EBUSY;
	first = readl(base + SHIBA_EXIT_MODE);
	if (first == ~0U)
		return -EIO;
	s->exit_mode = readl(base + SHIBA_EXIT_MODE);
	if (s->exit_mode == ~0U)
		return -EIO;
	return first == s->exit_mode ? 0 : -EAGAIN;
}
#endif

static int shiba_wlan_elbi_pair(struct platform_device *pdev, struct shiba_wlan_elbi *s,
				bool setup)
{
	struct device_node *np = pdev->dev.of_node;
	struct shiba_wlan_elbi first;
	unsigned int before, after;
	struct resource *res;
	void __iomem *base;
	int ret;

	if (!shiba_cell(np, "pcie-clk-num", 0) || !shiba_cell(np, "phy-clk-num", 0) ||
	    of_property_present(np, "clocks") || of_property_present(np, "power-domains"))
		return -ENODEV;
	ret = shiba_wlan_check(pdev, &before);
	if (ret)
		return ret;
	if (before & ZUMA_PCIE_PHY_BYPASS)
		return -EBUSY;

	/* shiba_wlan_check verified the named channel 1 resource and size. */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "elbi");
	if (!res)
		return -ENODEV;
	if (!request_mem_region(res->start, resource_size(res), "shiba-wlan-elbi"))
		return -EBUSY;
	base = ioremap(res->start, resource_size(res));
	ret = -ENOMEM;
	if (base) {
		ret = shiba_wlan_elbi_read(base, &first, setup);
		if (!ret)
			ret = shiba_wlan_elbi_read(base, s, setup);
		if (!ret && memcmp(&first, s, sizeof(first)))
			ret = -EAGAIN;
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
		if (!ret && setup)
			ret = shiba_wlan_idle_mode(base, s);
#endif
		iounmap(base);
	}
	release_mem_region(res->start, resource_size(res));
	if (ret)
		return ret;
	ret = shiba_wlan_check(pdev, &after);
	if (ret)
		return ret;
	return before == after ? 0 : -EAGAIN;
}

static int shiba_wlan_clock_pair(struct device *port, struct shiba_wlan_clocks *sample,
				 struct shiba_wlan_elbi *elbi, bool setup)
{
	struct shiba_wlan_clocks first;
	void __iomem *base;
	int ret = -ENOMEM;

	if (!request_mem_region(SHIBA_CMU_HSI2, SHIBA_HSI2_WINDOW, "shiba-wlan-clocks"))
		return -EBUSY;
	base = ioremap(SHIBA_CMU_HSI2, SHIBA_HSI2_WINDOW);
	if (base) {
		ret = shiba_wlan_clock_read(base, &first);
		if (!ret)
			ret = shiba_wlan_clock_read(base, sample);
		if (!ret && memcmp(&first, sample, sizeof(first)))
			ret = -EAGAIN;
		if (!ret && elbi) {
			if (!shiba_wlan_clocks_match(sample))
				ret = -EAGAIN;
			else
				ret = shiba_wlan_elbi_pair(to_platform_device(port), elbi, setup);
			if (!ret)
				ret = shiba_wlan_clock_read(base, sample);
			if (!ret && !shiba_wlan_clocks_match(sample))
				ret = -EAGAIN;
		}
		iounmap(base);
	}
	release_mem_region(SHIBA_CMU_HSI2, SHIBA_HSI2_WINDOW);
	return ret;
}

static bool shiba_wlan_gpio(struct device_node *np, const char *property,
			    struct device_node *bank, u32 line)
{
	u32 cells[3];

	return of_property_count_u32_elems(np, property) == ARRAY_SIZE(cells) &&
	       !of_property_read_u32_array(np, property, cells, ARRAY_SIZE(cells)) &&
	       cells[0] == bank->phandle && cells[1] == line && cells[2] == 1;
}

static bool shiba_wlan_gpio_layout(struct device_node *np)
{
	struct device_node *bank __free(device_node) =
		of_find_node_by_path("/pinctrl@13040000/gph3");
	struct device_node *wlan __free(device_node) = of_get_child_by_name(np, "wlan");

	return bank && bank->phandle && wlan && shiba_cell(bank, "#gpio-cells", 2) &&
	       of_property_present(bank, "gpio-controller") &&
	       !of_property_present(np, "pcie,wlan-gpios") &&
	       shiba_wlan_gpio(np, "gpios", bank, 0) &&
	       shiba_wlan_gpio(np, "pcie,wlan-gpio", bank, 4) &&
	       shiba_wlan_gpio(wlan, "wl_reg_on", bank, 4);
}

static int shiba_wlan_low(struct gpio_desc *pin, int direction)
{
	int ret = gpiod_get_direction(pin);

	if (ret < 0)
		return ret;
	if (ret != direction)
		return -EBUSY;
	ret = gpiod_get_raw_value_cansleep(pin);
	if (ret < 0)
		return ret;
	return ret ? -EBUSY : 0;
}

enum shiba_wlan_action {
	SHIBA_WLAN_OBSERVE,
	SHIBA_WLAN_PERST,
	SHIBA_WLAN_PHY,
	SHIBA_WLAN_PLL,
	SHIBA_WLAN_PHY_STATE,
	SHIBA_WLAN_LEVEL,
	SHIBA_WLAN_JOINT,
	SHIBA_WLAN_INPUT,
	SHIBA_WLAN_GATE,
	SHIBA_WLAN_SOURCE,
	SHIBA_WLAN_RESET,
	SHIBA_WLAN_DOWN,
	SHIBA_WLAN_CAL,
	SHIBA_WLAN_L2,
	SHIBA_WLAN_EXIT,
	SHIBA_WLAN_GATING,
	SHIBA_WLAN_DBI_CAP,
	SHIBA_WLAN_DBI_EQ,
	SHIBA_WLAN_ROOT_PORT,
	SHIBA_WLAN_PORT_CAL,
	SHIBA_WLAN_BRIDGE,
	SHIBA_WLAN_ATU_STAGE,
	SHIBA_WLAN_ATU_TOGGLE,
	SHIBA_WLAN_BRIDGE_MEM,
	SHIBA_WLAN_BRIDGE_SIZE,
	SHIBA_WLAN_BRIDGE_SERR,
	SHIBA_WLAN_BRIDGE_RRS,
	SHIBA_WLAN_BRIDGE_INTX,
	SHIBA_WLAN_ROOT_SETUP,
	SHIBA_WLAN_ROOT_SCAN,
	SHIBA_WLAN_EP_SCAN,
	SHIBA_WLAN_LIVE_SCAN,
	SHIBA_WLAN_CLAIM,
	SHIBA_WLAN_MATCH,
	SHIBA_WLAN_OWNED_LAYOUT,
	SHIBA_WLAN_OWNED_DECODE,
	SHIBA_WLAN_OWNED_CHIPID,
	SHIBA_WLAN_LIVE_CONFIG,
	SHIBA_WLAN_PORT_TIMING,
	SHIBA_WLAN_LINK_STATE,
	SHIBA_WLAN_TRAIN,
	SHIBA_WLAN_ROUTE,
	SHIBA_WLAN_ID,
	SHIBA_WLAN_HEADER,
	SHIBA_WLAN_INVENTORY,
	SHIBA_WLAN_CAPS,
	SHIBA_WLAN_ROM,
	SHIBA_WLAN_ROM_SIZE,
	SHIBA_WLAN_EXTCFG,
	SHIBA_WLAN_EXTCAPS,
	SHIBA_WLAN_L1SS,
	SHIBA_WLAN_PCIE_CTL,
	SHIBA_WLAN_RCB,
	SHIBA_WLAN_EP_INTX,
	SHIBA_WLAN_COMMON_CLOCK,
	SHIBA_WLAN_RETRAIN,
	SHIBA_WLAN_PCI_READ,
	SHIBA_WLAN_PCI_EXT,
	SHIBA_WLAN_PCI_VC,
	SHIBA_WLAN_PME,
	SHIBA_WLAN_SELECTOR,
	SHIBA_WLAN_PAGE,
	SHIBA_WLAN_CHIPID,
	SHIBA_WLAN_EROM,
	SHIBA_WLAN_OOBR,
	SHIBA_WLAN_COREINFO,
	SHIBA_WLAN_EROM1,
	SHIBA_WLAN_EROM2,
	SHIBA_WLAN_EROM2_CORES,
	SHIBA_WLAN_OOBR_CORES,
	SHIBA_WLAN_BARS,
	SHIBA_WLAN_ASSIGN,
	SHIBA_WLAN_LAYOUT,
	SHIBA_WLAN_DECODE,
	SHIBA_WLAN_WINDOWS,
	SHIBA_WLAN_CAL_EQ,
	SHIBA_WLAN_EQ_CYCLE,
	SHIBA_WLAN_L2_HOLD,
	SHIBA_WLAN_SEQUENCE,
	SHIBA_WLAN_POWER,
	SHIBA_WLAN_CLKREQ,
	SHIBA_WLAN_POWERED_SOURCE,
	SHIBA_WLAN_POWERED_RESET,
	SHIBA_WLAN_POWERED_CAL,
	SHIBA_WLAN_POWERED_SEQUENCE,
	SHIBA_WLAN_RETAIN,
	SHIBA_WLAN_RELEASE,
	SHIBA_WLAN_MODE,
	SHIBA_WLAN_LINKDOWN,
	SHIBA_WLAN_PENDING,
	SHIBA_WLAN_QCH,
	SHIBA_WLAN_MNAK,
	SHIBA_WLAN_SETUP,
};

#ifdef CONFIG_SHIBA_WLAN_PHY_TEST
static bool shiba_wlan_retains(enum shiba_wlan_action action)
{
	return action == SHIBA_WLAN_RETAIN || action == SHIBA_WLAN_RELEASE ||
	       action == SHIBA_WLAN_MODE || action == SHIBA_WLAN_LINKDOWN ||
	       action == SHIBA_WLAN_PENDING || action == SHIBA_WLAN_QCH ||
	       action == SHIBA_WLAN_MNAK || action == SHIBA_WLAN_LINK_STATE ||
	       action == SHIBA_WLAN_TRAIN || action == SHIBA_WLAN_ROUTE ||
	       action == SHIBA_WLAN_ID || action == SHIBA_WLAN_HEADER ||
	       action == SHIBA_WLAN_INVENTORY || action == SHIBA_WLAN_CAPS ||
	       action == SHIBA_WLAN_ROM || action == SHIBA_WLAN_ROM_SIZE ||
	       action == SHIBA_WLAN_EXTCFG || action == SHIBA_WLAN_EXTCAPS ||
	       action == SHIBA_WLAN_PCIE_CTL || action == SHIBA_WLAN_PCI_READ ||
	       action == SHIBA_WLAN_EP_SCAN || action == SHIBA_WLAN_LIVE_SCAN ||
	       action == SHIBA_WLAN_CLAIM || action == SHIBA_WLAN_MATCH ||
	       action == SHIBA_WLAN_OWNED_LAYOUT || action == SHIBA_WLAN_OWNED_DECODE ||
	       action == SHIBA_WLAN_OWNED_CHIPID || action == SHIBA_WLAN_LIVE_CONFIG ||
	       action == SHIBA_WLAN_PCI_EXT || action == SHIBA_WLAN_PCI_VC ||
	       action == SHIBA_WLAN_SELECTOR || action == SHIBA_WLAN_PAGE ||
	       action == SHIBA_WLAN_CHIPID || action == SHIBA_WLAN_EROM ||
	       action == SHIBA_WLAN_RCB || action == SHIBA_WLAN_OOBR ||
	       action == SHIBA_WLAN_COREINFO || action == SHIBA_WLAN_PME ||
	       action == SHIBA_WLAN_EROM1 || action == SHIBA_WLAN_EP_INTX ||
	       action == SHIBA_WLAN_EROM2 || action == SHIBA_WLAN_COMMON_CLOCK ||
	       action == SHIBA_WLAN_RETRAIN || action == SHIBA_WLAN_L1SS ||
	       action == SHIBA_WLAN_EROM2_CORES ||
	       action == SHIBA_WLAN_OOBR_CORES ||
	       action == SHIBA_WLAN_BARS || action == SHIBA_WLAN_ASSIGN ||
	       action == SHIBA_WLAN_LAYOUT || action == SHIBA_WLAN_DECODE ||
	       action == SHIBA_WLAN_WINDOWS;
}

/* Measured with a bit-0-only RMW on Shiba. Never write bits 7:6. */
#define SHIBA_PHY_ISOLATED	0xc0
#define SHIBA_PHY_ACTIVE	0x01
#define SHIBA_PLL_CTRL_GATED	0x00010140U
#define SHIBA_PLL_INIT		BIT(0)
#define SHIBA_PLL_LOCK		BIT(2)
#define SHIBA_PHY_PLL_STATUS	0xa80
#define SHIBA_UDBG_GATING	(0xc800 - 0xc700)
#define SHIBA_LEVEL_ON		0x15U
#define SHIBA_LEVEL_OSC		0x14U
#define SHIBA_PHY_INPUT		0x32c
/* Bit 2 reads high even though both stock writes leave it clear. */
#define SHIBA_INPUT_CLOSED	0x04U
#define SHIBA_INPUT_OPEN	0x07U
#define SHIBA_SOURCE_TCXO	0x07U
#define SHIBA_SOURCE_MID	0x03U
#define SHIBA_SOURCE_PLL	0x33U
#define SHIBA_GEN3_RELATED_OFF	0x890
#define SHIBA_GEN3_IDLE		0x2001U
#define SHIBA_BAR0_BASE		0x60400000U
#define SHIBA_EROM1_ENTRIES	35U
#define SHIBA_EROM2_START	0x118U
#define SHIBA_EROM2_END		0x27cU
#define SHIBA_EROM2_WORDS	((SHIBA_EROM2_END - SHIBA_EROM2_START) / 4U)
#define SHIBA_EROM2_LAST_IFACE	0x430U
#define SHIBA_EROM2_CORES_END	0x43cU
#define SHIBA_EROM2_CORES_WORDS	((SHIBA_EROM2_CORES_END - SHIBA_EROM2_END) / 4U)
#define SHIBA_OOBR_ENTRIES	11U
#define SHIBA_OOBR_OFFSET(n)	(0x140U + (n) * 0x80U)
#define SHIBA_OOBR_LAST		(SHIBA_OOBR_OFFSET(SHIBA_OOBR_ENTRIES - 1) + 4U)
#define SHIBA_EROM_PTR		0xfcU
#define SHIBA_BAR0_SIZE		0x10000U
#define SHIBA_GEN3_TARGET	0x12000U
#define SHIBA_GEN3_CHANGE	(SHIBA_GEN3_IDLE ^ SHIBA_GEN3_TARGET)

struct shiba_pll_sample {
	u32 control;
	u32 status;
	u32 level;
	u32 source;
};

struct shiba_phy_io {
	void __iomem *pcs;
	void __iomem *elbi;
	void __iomem *soc;
	void __iomem *udbg;
	void __iomem *dbi_cap;
	void __iomem *bridge;
	void __iomem *outbound;
	void __iomem *cfg;
	void __iomem *dbi_eq;
	void __iomem *phy;
	struct regmap *map;
	struct gpio_desc *perst;
	struct gpio_desc *enable;
	struct gpio_desc *clkreq;
	bool gating_test;
	bool retain_test;
	bool release_test;
	bool mode_test;
	bool linkdown_test;
	bool pending_test;
	bool qch_test;
	bool mnak_test;
	bool state_test;
	bool train_test;
	bool route_test;
	bool header_test;
	bool inventory_test;
	bool caps_test;
	bool rom_test;
	bool rom_size_test;
	bool extcfg_test;
	bool extcaps_test;
	bool l1ss_test;
	bool pcie_ctl_test;
	bool pci_ext_test;
	bool pci_vc_test;
	bool ep_scan_test;
	bool live_scan_test;
	bool claim_test;
	bool match_test;
	bool owned_layout_test;
	bool owned_decode_test;
	bool owned_chipid_test;
	bool live_config_test;
	struct shiba_train_trace *match_trace;
	bool rcb_test;
	bool ep_intx_test;
	bool common_clock_test;
	bool retrain_test;
	bool retrain_lbms;
	bool retrain_gen3;
	bool pme_test;
	struct shiba_pci_probe *pci;
	bool selector_test;
	bool page_test;
	bool chipid_test;
	bool erom_test;
	bool oobr_test;
	bool coreinfo_test;
	bool erom1_test;
	bool erom2_test;
	bool erom2_cores_test;
	bool oobr_cores_test;
	void __iomem *bar0;
	u32 chipid;
	u32 erom2;
	u32 bar0_page;
	u32 oobr_cap;
	u32 coreinfo[SHIBA_EROM1_ENTRIES][2];
	u32 erom2_words[SHIBA_EROM2_CORES_WORDS];
	u32 erom2_rejected;
	bool erom2_compare;
	bool bars_test;
	bool assign_test;
	bool layout_test;
	bool decode_test;
	bool decode_pending;
	bool bridge_decode;
	bool windows_test;
	bool train_stopped;
	u32 stopped_state;
	int state_error;
	unsigned int ltssm_checks;
	bool uncertain;
	u32 retained;
};

struct shiba_pma_settings {
	u32 l2_gate;
	u32 dbi_exit;
};

#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
/* ELBI offsets in the order used by the stock driver after PERST. */
static const u32 shiba_release_offsets[] = {
	SHIBA_EXIT_MODE, SHIBA_LINKDOWN_RST_CTRL_SEL, SHIBA_APP_XFER_PENDING,
	SHIBA_QCH_SEL, SHIBA_MSTR_PEND_SEL_NAK,
};

/* Keep the observations out of the setup words used to authorize rollback. */
enum {
	SHIBA_STATE_D = ARRAY_SIZE(shiba_release_offsets),
	SHIBA_STATE_LTSSM,
	SHIBA_RELEASE_WORDS,
};
#endif

#define SHIBA_PM_CAP		0x40
#define SHIBA_EXP_CAP		0x70
#define SHIBA_AUX_CLOCK		0xb40
#define SHIBA_L1_TIMING		0xb44
#define SHIBA_PORT_LINK		0x710
#define SHIBA_WIDTH_SPEED	0x80c

static const u32 shiba_port_offsets[] = {
	SHIBA_PM_CAP, SHIBA_EXP_CAP, SHIBA_PM_CAP + PCI_PM_CTRL,
	SHIBA_EXP_CAP + PCI_EXP_LNKCAP, SHIBA_EXP_CAP + PCI_EXP_DEVCTL2,
	SHIBA_EXP_CAP + PCI_EXP_LNKCTL2, 0x8bc, SHIBA_AUX_CLOCK, SHIBA_L1_TIMING,
	SHIBA_PORT_LINK, SHIBA_WIDTH_SPEED,
};

/* Fixed Type 1 fields and the three outbound controls used by Zuma. */
#define SHIBA_ATU_OUTBOUND	0x300000
#define SHIBA_ATU_LAST_CTRL	0x404
#define SHIBA_ATU_LAST_TARGET	0x418

static const u32 shiba_bridge_offsets[] = {
	PCI_COMMAND, PCI_CLASS_REVISION, PCI_CACHE_LINE_SIZE,
	PCI_BASE_ADDRESS_0, PCI_BASE_ADDRESS_1, PCI_PRIMARY_BUS, PCI_IO_BASE,
	PCI_MEMORY_BASE, PCI_PREF_MEMORY_BASE, PCI_PREF_BASE_UPPER32,
	PCI_PREF_LIMIT_UPPER32, PCI_IO_BASE_UPPER16, PCI_ROM_ADDRESS1,
	PCI_INTERRUPT_LINE, SHIBA_ATU_OUTBOUND + 4, SHIBA_ATU_OUTBOUND + 0x204,
	SHIBA_ATU_OUTBOUND + SHIBA_ATU_LAST_CTRL,
};

struct shiba_route {
	u32 link;
	u32 atu[7];
	u32 mem[4];
	u32 windows[2][7];
	bool endpoint_decode;
};

struct shiba_train_trace {
	struct shiba_route route;
	u32 header[12];
	u32 caps[12];
	u32 selector[2];
	u32 rom[2];
	u32 rom_mask;
	u32 extcfg[2];
	u32 extcaps[16];
	unsigned int nr_extcaps;
	u32 root_ext[16];
	unsigned int nr_root_ext;
	u32 root_l1ss;
	u32 l1ss[2][3];
	u32 pcie_caps[3];
	u32 pcie_ctl[3];
	u32 rcb_link[2];
	u32 retrain_polls;
	bool retrain_lt;
	u32 masks[6];
	unsigned int nr_caps;
	bool started;
	u32 polls;
	u32 last;
	u32 changes;
	u32 path[4];
	u32 stop_checks;
	u32 stop_first;
	u32 stop_last;
	u32 stop_transitions;
	u32 stop_quiet;
};

#define SHIBA_ROOT_MASKS	5

struct shiba_phy_pll_trace {
	struct shiba_train_trace train;
	u32 cal_bridge[ARRAY_SIZE(shiba_bridge_offsets)];
	u32 cal_port[ARRAY_SIZE(shiba_port_offsets)];
	struct shiba_pma_settings before_reset;
	struct shiba_pma_settings before_cal;
	struct shiba_pma_settings after_cal;
	struct shiba_pma_settings changed;
	struct shiba_pma_settings held;
	struct shiba_pma_settings reverted;
	u32 gating[4];
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
	u32 root_masks[SHIBA_ROOT_MASKS];
	u16 serr[3];
	u32 link_before[SHIBA_RELEASE_WORDS];
	u32 link_high[SHIBA_RELEASE_WORDS];
	u32 link_low[SHIBA_RELEASE_WORDS];
	u32 link_changed[SHIBA_RELEASE_WORDS];
	u32 link_selected[SHIBA_RELEASE_WORDS];
	u32 link_pending[SHIBA_RELEASE_WORDS];
	u32 link_qch[SHIBA_RELEASE_WORDS];
	u32 link_mnak[SHIBA_RELEASE_WORDS];
	u32 link_mreset[SHIBA_RELEASE_WORDS];
	u32 link_qreset[SHIBA_RELEASE_WORDS];
	u32 link_held[SHIBA_RELEASE_WORDS];
	u32 link_reset[SHIBA_RELEASE_WORDS];
	u32 link_restored[SHIBA_RELEASE_WORDS];
	bool mode_attempted;
	bool mode_clear;
	bool linkdown_attempted;
	bool linkdown_clear;
	bool pending_attempted;
	bool pending_clear;
	bool qch_attempted;
	bool qch_restore;
	bool mnak_attempted;
	bool mnak_clear;
	int changed_status;
	int selected_status;
	int pending_status;
	int qch_status;
	int mnak_status;
	int mreset_status;
	int qreset_status;
	int held_status;
	int reset_status;
	int low_status;
	int restored_status;
#endif
	bool release_done;
	u32 dbi_cap;
	u32 eq_open;
	u32 eq_closed;
	u32 eq_changed;
	u32 eq_restored;
	struct shiba_pll_sample down_clocks;
	u32 before;
	u32 locked;
	u32 osc;
	u32 after;
	u32 *input;
	u32 open;
	u32 selected;
	u32 released;
	u32 restored;
	u32 pll;
	u32 cdr;
	u32 offset_done;
	bool oscillator;
	bool keep_calibrated;
	bool calibrated;
	bool gate_pending;
	bool down_clocks_restored;
	bool poll_timeout;
};

static bool shiba_cal_eq_test(enum shiba_wlan_action action)
{
	return action == SHIBA_WLAN_CAL_EQ || action == SHIBA_WLAN_EQ_CYCLE ||
	       action == SHIBA_WLAN_SEQUENCE;
}

static bool shiba_atu_test(enum shiba_wlan_action action)
{
	return action == SHIBA_WLAN_ATU_STAGE || action == SHIBA_WLAN_ATU_TOGGLE;
}

static bool shiba_window_test(enum shiba_wlan_action action)
{
	return action == SHIBA_WLAN_BRIDGE_MEM || action == SHIBA_WLAN_BRIDGE_SIZE ||
	       action == SHIBA_WLAN_BRIDGE_SERR || action == SHIBA_WLAN_BRIDGE_RRS ||
	       action == SHIBA_WLAN_BRIDGE_INTX || action == SHIBA_WLAN_ROOT_SETUP ||
	       action == SHIBA_WLAN_ROOT_SCAN || shiba_atu_test(action);
}

static bool shiba_bridge_test(enum shiba_wlan_action action)
{
	return action == SHIBA_WLAN_BRIDGE || shiba_window_test(action);
}

static bool shiba_port_cal_test(enum shiba_wlan_action action)
{
	return action == SHIBA_WLAN_PORT_CAL || action == SHIBA_WLAN_PORT_TIMING ||
	       shiba_bridge_test(action);
}

static bool shiba_cal_test(enum shiba_wlan_action action)
{
	return action == SHIBA_WLAN_CAL || shiba_port_cal_test(action) ||
	       action == SHIBA_WLAN_L2 ||
	       action == SHIBA_WLAN_EXIT || action == SHIBA_WLAN_GATING ||
	       action == SHIBA_WLAN_L2_HOLD || shiba_cal_eq_test(action);
}

static bool shiba_pma_test(enum shiba_wlan_action action)
{
	return action == SHIBA_WLAN_DOWN || shiba_cal_test(action);
}

static bool shiba_reset_test(enum shiba_wlan_action action)
{
	return action == SHIBA_WLAN_RESET || shiba_pma_test(action);
}

static bool shiba_gate_test(enum shiba_wlan_action action)
{
	return action == SHIBA_WLAN_GATE || action == SHIBA_WLAN_SOURCE ||
	       shiba_reset_test(action);
}

struct shiba_phy_state {
	u32 reg_000c;
	u32 reg_0204;
	u32 reg_0208;
	u32 reg_0580;
	u32 pll_status;
};

static bool shiba_pll_gated(const struct shiba_pll_sample *s)
{
	return s->control == SHIBA_PLL_CTRL_GATED && !s->status && s->source == SHIBA_SOURCE_TCXO;
}

static bool shiba_pll_idle(const struct shiba_pll_sample *s)
{
	return shiba_pll_gated(s) && !s->level;
}

static int shiba_phy_read_state(void __iomem *phy, struct shiba_phy_state *s)
{
	/* Channel 1 registers also read by Zuma's PHY dump. */
	s->reg_000c = readl(phy + 0x00c);
	s->reg_0204 = readl(phy + 0x204);
	s->reg_0208 = readl(phy + 0x208);
	s->reg_0580 = readl(phy + 0x580);
	if (s->reg_000c == ~0U || s->reg_0204 == ~0U ||
	    s->reg_0208 == ~0U || s->reg_0580 == ~0U)
		return -EIO;

	/* Bit 0 is the internal lock indication, separate from UDBG's PLL. */
	s->pll_status = readl(phy + SHIBA_PHY_PLL_STATUS);
	if (s->pll_status == ~0U)
		return -EIO;
	return 0;
}

static int shiba_pll_read(void __iomem *soc, void __iomem *udbg,
			  struct shiba_pll_sample *sample)
{
	/* Zuma channel 1 UDBG + 0xc700/0xc734 and SOC + 0x4000/0x4004. */
	sample->control = readl(udbg);
	sample->status = readl(udbg + 0x34);
	sample->level = readl(soc);
	sample->source = readl(soc + 4);
	if (sample->control == ~0U || sample->status == ~0U ||
	    sample->level == ~0U || sample->source == ~0U)
		return -EIO;
	return 0;
}

static int shiba_pll_wait(void __iomem *udbg, bool locked, u32 *status)
{
	int ret;

	/* Same 100 ms limit as the Zuma channel 1 lock check. */
	ret = readl_poll_timeout(udbg + 0x34, *status,
				 *status == ~0U || !!(*status & SHIBA_PLL_LOCK) == locked,
				 10, 100000);
	return *status == ~0U ? -EIO : ret;
}

static int shiba_pll_stop(void __iomem *soc, void __iomem *udbg,
			  const struct shiba_pll_sample *before)
{
	struct shiba_pll_sample after;
	u32 control, status;
	bool retry, invalid;
	int ret;

	/* Undo only the gate request. Flush the write before waiting for unlock. */
	control = readl(udbg);
	invalid = control == ~0U;
	writel(invalid ? before->control : control & ~SHIBA_PLL_INIT, udbg);
	control = readl(udbg);
	udelay(10);
	retry = control & SHIBA_PLL_INIT;
	if (retry) {
		/* One last clear if we couldn't verify that the gate closed. */
		if (control == ~0U)
			control = before->control;
		writel(control & ~SHIBA_PLL_INIT, udbg);
		control = readl(udbg);
		udelay(10);
	}
	ret = shiba_pll_wait(udbg, false, &status);
	if (!ret)
		ret = shiba_pll_read(soc, udbg, &after);
	if (ret)
		return ret;
	if (control != before->control || memcmp(before, &after, sizeof(after)))
		return -EIO;
	return invalid || retry ? -EAGAIN : 0;
}

static int shiba_wlan_high(struct gpio_desc *enable)
{
	int ret = gpiod_get_direction(enable);

	if (ret != GPIO_LINE_DIRECTION_OUT)
		return ret < 0 ? ret : -EBUSY;
	ret = gpiod_get_raw_value_cansleep(enable);
	if (ret < 0)
		return ret;
	return ret == 1 ? 0 : -EIO;
}

static int shiba_phy_enable(const struct shiba_phy_io *regs)
{
	int ret;

	if (!regs->clkreq)
		return shiba_wlan_low(regs->enable, GPIO_LINE_DIRECTION_IN);
	ret = shiba_wlan_high(regs->enable);
	if (!ret)
		ret = shiba_clkreq_check(regs->clkreq, true);
	return ret;
}

static int shiba_phy_pins(const struct shiba_phy_io *regs)
{
	int ret = shiba_wlan_low(regs->perst, GPIO_LINE_DIRECTION_OUT);

	return ret ? ret : shiba_phy_enable(regs);
}

static int shiba_phy_active(const struct shiba_phy_io *regs)
{
	unsigned int active;
	int ret;

	ret = shiba_phy_pins(regs);
	if (!ret)
		ret = regmap_read(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &active);
	if (ret)
		return ret;
	return active == (SHIBA_PHY_ACTIVE | regs->retained) ? 0 : -EIO;
}

/* The caller verified the external PLL and both selectors before this pair. */
static int shiba_phy_pll_pair(const struct shiba_phy_io *regs,
			      const struct shiba_pll_sample *expected, u32 *word, u32 *input)
{
	struct shiba_pll_sample check;
	u32 sample[2], gate[2];
	int i, ret;

	for (i = 0; i < 2; i++) {
		if (i)
			usleep_range(10, 20);
		ret = shiba_phy_active(regs);
		if (ret)
			return ret;

		if (input) {
			gate[i] = readl(regs->phy + SHIBA_PHY_INPUT);
			if (gate[i] == ~0U)
				return -EIO;
		}
		sample[i] = readl(regs->phy + SHIBA_PHY_PLL_STATUS);
		if (sample[i] == ~0U)
			return -EIO;
		ret = shiba_pll_read(regs->soc, regs->udbg, &check);
		if (ret)
			return ret;
		/* Other UDBG status bits can change while the external PLL runs. */
		if (check.control != expected->control || check.level != expected->level ||
		    check.source != expected->source ||
		    ((check.status ^ expected->status) & SHIBA_PLL_LOCK) ||
		    (!(expected->control & SHIBA_PLL_INIT) && !shiba_pll_idle(&check))) {
#ifdef CONFIG_SHIBA_RAM_WLAN_RESTART
			pr_err("PLL sample=%d control=%x/%x level=%x/%x source=%x/%x lock=%x/%x\n",
			       i, check.control, expected->control, check.level, expected->level,
			       check.source, expected->source, !!(check.status & SHIBA_PLL_LOCK),
			       !!(expected->status & SHIBA_PLL_LOCK));
#endif
			return -EAGAIN;
		}
	}
	if (sample[0] != sample[1]) {
#ifdef CONFIG_SHIBA_RAM_WLAN_RESTART
		pr_err("PHY PLL split source=%x status=%x/%x\n",
		       expected->source, sample[0], sample[1]);
#endif
		return -EAGAIN;
	}
	if (input) {
		if (gate[0] != gate[1]) {
#ifdef CONFIG_SHIBA_RAM_WLAN_RESTART
			pr_err("PHY input split source=%x gate=%x/%x\n",
			       expected->source, gate[0], gate[1]);
#endif
			return -EAGAIN;
		}
		*input = gate[0];
	}
	*word = sample[0];
	return 0;
}

static int shiba_pll_enable(const struct shiba_phy_io *regs,
			    const struct shiba_pll_sample *before,
			    struct shiba_pll_sample *running)
{
	void __iomem *udbg = regs->udbg;
	u32 control, status = 0;
	int ret;

	/* Zuma phy_all_pwrdn_clear sets bit 0 and waits 100 us. Bit 1 is clear. */
	writel(before->control | SHIBA_PLL_INIT, udbg);
	control = readl(udbg);
	udelay(100);
	ret = -EIO;
	if (control == (before->control | SHIBA_PLL_INIT))
		ret = shiba_pll_wait(udbg, true, &status);
	if (!ret) {
		udelay(10);
		ret = shiba_pll_read(regs->soc, udbg, running);
		if (!ret && (running->control != control || !(running->status & SHIBA_PLL_LOCK) ||
			     running->level != before->level || running->source != before->source))
			ret = -EAGAIN;
	}

	if (ret)
		pr_err("PLL error=%d gate=%08x lock=%08x repeat=%08x\n",
		       ret, control, status, running->status);
	return ret;
}

static int shiba_pll_start(const struct shiba_phy_io *regs,
			   const struct shiba_pll_sample *before,
			   struct shiba_pll_sample *running, struct shiba_phy_pll_trace *trace)
{
	int ret = shiba_pll_enable(regs, before, running);

	if (!ret)
		ret = shiba_phy_pll_pair(regs, running, &trace->locked,
					 trace->input ? &trace->input[1] : NULL);
	return ret;
}

/* Only the channel 1 level clock changes. Keep the external PLL gated. */
static int shiba_level_pair(const struct shiba_phy_io *regs, u32 level, u32 *word)
{
	struct shiba_pll_sample check;
	int i, ret;

	for (i = 0; i < 2; i++) {
		if (i)
			usleep_range(10, 20);
		ret = shiba_phy_active(regs);
		if (ret)
			return ret;
		ret = shiba_pll_read(regs->soc, regs->udbg, &check);
		if (ret)
			return ret;
		if (check.level != level || !shiba_pll_gated(&check))
			return -EAGAIN;
	}
	*word = check.level;
	return 0;
}

/* Cleanup must still run if a pin check failed, but needs a live SOC window. */
static bool shiba_phy_accessible(const struct shiba_phy_io *regs)
{
	unsigned int active;

	return !regmap_read(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &active) &&
	       active == (SHIBA_PHY_ACTIVE | regs->retained);
}

static int shiba_level_restore(const struct shiba_phy_io *regs, u32 *word)
{
	u32 value;
	int i;

	/* The initial word was zero. Undo only the bits we could have set. */
	for (i = 0; i < 2; i++) {
		if (!shiba_phy_accessible(regs))
			continue;
		value = readl(regs->soc);
		if (value == ~0U)
			continue;
		if (value & SHIBA_LEVEL_ON)
			writel(value & ~SHIBA_LEVEL_ON, regs->soc);
		if (!shiba_level_pair(regs, 0, word))
			return i ? -EAGAIN : 0;
	}
	pr_err("channel 1 level clock restore unconfirmed\n");
	return -EIO;
}

static int shiba_level_cycle(const struct shiba_phy_io *regs,
			     const struct shiba_pll_sample *before, u32 levels[3])
{
	u32 initial;
	int ret, restore;

	if (!shiba_pll_idle(before))
		return -EBUSY;
	ret = shiba_level_pair(regs, 0, &initial);
	if (ret)
		return ret;

	/* Zuma starts with 0x15 and clears bits 1:0 on shutdown. */
	writel(SHIBA_LEVEL_ON, regs->soc);
	ret = shiba_level_pair(regs, SHIBA_LEVEL_ON, &levels[0]);
	if (!ret) {
		writel(SHIBA_LEVEL_OSC, regs->soc);
		ret = shiba_level_pair(regs, SHIBA_LEVEL_OSC, &levels[1]);
	}
	/*
	 * Stock shutdown leaves 0x14 selected. Restore the original word
	 * even if the first write could not be verified.
	 */
	restore = shiba_level_restore(regs, &levels[2]);
	return restore ? restore : ret;
}

/* Switch the level clock back to the oscillator before closing the PLL gate. */
static int shiba_level_shutdown(const struct shiba_phy_io *regs, u32 *word)
{
	int i;

	for (i = 0; i < 2; i++) {
		if (!shiba_phy_accessible(regs))
			continue;
		if (readl(regs->soc) != SHIBA_LEVEL_ON)
			continue;
		writel(SHIBA_LEVEL_OSC, regs->soc);
		*word = readl(regs->soc);
		if (*word == SHIBA_LEVEL_OSC)
			return i ? -EAGAIN : 0;
	}
	return -EIO;
}

static bool shiba_gate_idle(const struct shiba_phy_io *regs)
{
	return shiba_phy_accessible(regs) &&
	       readl(regs->phy + SHIBA_PHY_INPUT) == SHIBA_INPUT_CLOSED &&
	       readl(regs->soc + 4) == SHIBA_SOURCE_TCXO;
}

/*
 * Stock leaves the external source selected on shutdown. Reverse only
 * our own steps, while the PLL is still running, before closing the gate.
 */
static bool shiba_gate_restore(const struct shiba_phy_io *regs, bool switched)
{
	u32 source;

	if (!shiba_phy_accessible(regs))
		return false;
	source = readl(regs->soc + 4);
	if (switched && source == SHIBA_SOURCE_PLL) {
		writel(SHIBA_SOURCE_MID, regs->soc + 4);
		source = readl(regs->soc + 4);
	}
	if (switched && source == SHIBA_SOURCE_MID) {
		writel(SHIBA_SOURCE_TCXO, regs->soc + 4);
		source = readl(regs->soc + 4);
	}
	if (source != SHIBA_SOURCE_TCXO)
		return false;

	/* Write the stock command, never the sampled word with bit 2 set. */
	writel(0, regs->phy + SHIBA_PHY_INPUT);
	return shiba_gate_idle(regs);
}

/* Check the five measured ELBI words with the external PLL running. */
static int shiba_reset_check(const struct shiba_phy_io *regs)
{
	struct shiba_wlan_elbi s;
	int i, ret;

	for (i = 0; i < 2; i++) {
		ret = shiba_phy_active(regs);
		if (ret)
			return ret;
		ret = shiba_wlan_elbi_read(regs->elbi, &s, true);
		if (ret)
			return ret;
		if (s.device_type != 4 || s.slv_pend_sel_nak)
			return -EBUSY;
	}
	return 0;
}

/* UDBG starts at 0xc700. Only the calibration test maps ELBI through 0x1078. */
static int shiba_pma_settings_pair(const struct shiba_phy_io *regs,
				   struct shiba_pma_settings *settings)
{
	struct shiba_pma_settings s;
	int i, ret;

	for (i = 0; i < 2; i++) {
		if (i)
			usleep_range(10, 20);
		ret = shiba_phy_active(regs);
		if (ret)
			return ret;
		s.l2_gate = readl(regs->udbg + 0x10);
		if (s.l2_gate == ~0U)
			return -EIO;
		if (i && s.l2_gate != settings->l2_gate)
			return -EAGAIN;

		ret = shiba_phy_active(regs);
		if (ret)
			return ret;
		s.dbi_exit = readl(regs->elbi + 0x1078);
		if (s.dbi_exit == ~0U)
			return -EIO;
		if (i && s.dbi_exit != settings->dbi_exit)
			return -EAGAIN;
		*settings = s;
	}
	return 0;
}

/* Channel 1 writes 0x421 after requesting PMU bit 10. Observe only. */
static int shiba_gating_pair(const struct shiba_phy_io *regs, u32 *word)
{
	u32 first, second;
	int ret;

	ret = shiba_phy_active(regs);
	if (ret)
		return ret;
	first = readl(regs->udbg + SHIBA_UDBG_GATING);
	if (first == ~0U)
		return -EIO;
	usleep_range(10, 20);
	ret = shiba_phy_active(regs);
	if (ret)
		return ret;
	second = readl(regs->udbg + SHIBA_UDBG_GATING);
	if (second == ~0U)
		return -EIO;
	if (second != first)
		return -EAGAIN;
	*word = first;
	return 0;
}

/* The previously calibrated PHY relocks on the channel 1 wake writes. */
static u32 shiba_precal_pll(const struct shiba_phy_io *regs)
{
#if defined(CONFIG_SHIBA_RAM_WLAN_RESTART) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (regs->retained == BIT(10))
		return 3;
#else
	(void)regs;
#endif
	return 0;
}

static int shiba_controller_reset(const struct shiba_phy_io *regs,
				  const struct shiba_pll_sample *selected,
				  struct shiba_phy_pll_trace *trace)
{
	u32 expected = shiba_precal_pll(regs);
	u32 gate, released;
	int ret;

	if (trace->open != expected || trace->selected != expected)
		return -EBUSY;
	ret = shiba_reset_check(regs);
	if (ret)
		return ret;
	if (regs->pcs) {
		ret = shiba_pma_settings_pair(regs, &trace->before_reset);
		if (!ret && regs->gating_test)
			ret = shiba_gating_pair(regs, &trace->gating[0]);
		if (ret)
			return ret;
	}
	ret = shiba_phy_pll_pair(regs, selected, &trace->selected, &gate);
	if (ret)
		return ret;
	if (gate != SHIBA_INPUT_OPEN || trace->selected != expected)
		return -EBUSY;

	/* Zuma channel 1 power reset. Do not read ELBI during assertion. */
	writel(0x0f, regs->elbi + SHIBA_SOFT_RESET);
	writel(0x0d, regs->elbi + SHIBA_SOFT_RESET);
	udelay(10);
	writel(0x0f, regs->elbi + SHIBA_SOFT_RESET);
	udelay(10);
	released = readl(regs->elbi + SHIBA_SOFT_RESET);
	if (released == 0x0d) {
		/* Only retry release, and still fail the trial. */
		writel(0x0f, regs->elbi + SHIBA_SOFT_RESET);
		udelay(10);
		released = readl(regs->elbi + SHIBA_SOFT_RESET);
		if (released == 0x0f)
			return -EAGAIN;
	}
	if (released != 0x0f) {
		pr_err("controller reset release unconfirmed: %08x\n", released);
		return -EIO;
	}
	ret = shiba_reset_check(regs);
	if (ret)
		return ret;
	ret = shiba_phy_pll_pair(regs, selected, &trace->released, &gate);
	if (ret)
		return ret;
	return gate == SHIBA_INPUT_OPEN && trace->released == expected ? 0 : -EIO;
}

#include "shiba-wlan-pma.h"

static int shiba_cal_eq_pair(const struct shiba_phy_io *regs, bool open,
			     u32 expected_cap, u32 *word);
static int shiba_cal_port_pair(const struct shiba_phy_io *regs,
			       const struct shiba_phy_pll_trace *t, u32 *words, u32 *bridge);
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
static int shiba_atu_stage(struct shiba_phy_io *regs, bool toggle);
static int shiba_bridge_mem(struct shiba_phy_io *regs);
static int shiba_size_check(struct shiba_phy_io *regs, u32 *header);
static int shiba_bridge_size(struct shiba_phy_io *regs, u32 *header, u32 *masks, bool setup);
static int shiba_bridge_serr(struct shiba_phy_io *regs, u32 *header, u16 *serr, bool setup);
static int shiba_bridge_rrs(struct shiba_phy_io *regs, u32 *header, bool setup);
static int shiba_bridge_intx(struct shiba_phy_io *regs, u32 *header);
#endif
static int shiba_timing_cycle(const struct shiba_phy_io *regs,
			      const struct shiba_phy_pll_trace *t);
static int shiba_eq_cycle(struct shiba_phy_io *regs,
			  struct shiba_phy_pll_trace *t, bool held);

static int shiba_hold_start(const struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t,
			    bool *pending)
{
	if (!shiba_pma_baseline(&t->before_reset) || !shiba_pma_baseline(&t->before_cal) ||
	    !shiba_pma_baseline(&t->after_cal) || (regs->dbi_eq && t->eq_open != SHIBA_GEN3_IDLE))
		return -EBUSY;
	return shiba_hold_apply(regs, true, pending, &t->changed);
}

#ifdef CONFIG_SHIBA_WLAN_RETAIN_TEST
/* Require the stock word on both sides of the request. Never write UDBG 0xc800. */
static int shiba_retain_gating(const struct shiba_phy_io *regs, u32 *word)
{
	int ret = shiba_gating_pair(regs, word);

	if (ret)
		return ret;
	if (*word != 0x421) {
		pr_err("unexpected UDBG c800=%08x retained=%x\n", *word, regs->retained);
		return -EIO;
	}
	return 0;
}

/* Only a known active word permits further PHY or controller accesses. */
static bool shiba_retain_pair(struct shiba_phy_io *regs)
{
	unsigned int a = ~0U, b = ~0U;
	int first, second;

	first = regmap_read(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &a);
	usleep_range(10, 20);
	second = regmap_read(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &b);
	if (first || second || a != b ||
	    (a != SHIBA_PHY_ACTIVE && a != (SHIBA_PHY_ACTIVE | BIT(10)))) {
		pr_err("PMU bit 10 samples=%08x/%08x errors=%d/%d\n", a, b, first, second);
		return false;
	}
	regs->retained = a & BIT(10);
	return true;
}

static int shiba_phy_retain(struct shiba_phy_io *regs)
{
	int ret;

	ret = shiba_phy_active(regs);
	if (ret)
		return ret;

	/* One request. Even a reported error may leave bit 10 set. */
	if (!regs->retained)
		ret = regmap_update_bits(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1,
					 BIT(10), BIT(10));
	if (!shiba_retain_pair(regs)) {
		/* A fresh pair can authorize rollback only. */
		regs->uncertain = !shiba_retain_pair(regs);
		return -EIO;
	}
	if (ret || !regs->retained) {
		pr_err("PMU bit 10 request=%d retained=%x\n", ret, regs->retained);
		return ret ?: -EIO;
	}
	return 0;
}
#endif

static int shiba_l1_start(struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t,
			  bool *pending)
{
	int ret;

	ret = shiba_hold_apply(regs, false, pending, &t->held);
#ifdef CONFIG_SHIBA_WLAN_RETAIN_TEST
	if (!ret && regs->retain_test) {
		ret = shiba_retain_gating(regs, &t->gating[0]);
		if (!ret)
			ret = shiba_phy_retain(regs);
		if (regs->uncertain)
			return ret;
		if (!ret)
			ret = shiba_retain_gating(regs, &t->gating[1]);
	}
#endif
	if (!ret)
		ret = shiba_cal_eq_pair(regs, false, t->dbi_cap, &t->eq_closed);
	return ret;
}

static int shiba_l1_stop(struct shiba_phy_io *regs, bool pending, int ret)
{
	struct shiba_pma_settings s;
	int restore;

	if (regs->uncertain)
		return ret;
	if (!ret)
		ret = shiba_hold_check(regs, false, SHIBA_L2_HELD, 1, &s);
	if (!pending)
		return ret;

	restore = shiba_pma_revert(regs, regs->elbi + 0x1078, 1, 0);
	if (restore)
		return restore;
	restore = shiba_hold_check(regs, false, SHIBA_L2_HELD, 0, &s);
	return restore ?: ret;
}

/* Unwind Gen3, then L1 exit, before the caller releases L2 gating. */
static int shiba_hold_sequence(struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t)
{
	bool pending = false;
	int ret = shiba_l1_start(regs, t, &pending);

	if (!ret)
		ret = shiba_eq_cycle(regs, t, true);
	return shiba_l1_stop(regs, pending, ret);
}

static int shiba_select_pll(const struct shiba_phy_io *regs, struct shiba_pll_sample *check,
			    struct shiba_phy_pll_trace *trace, u32 *gate)
{
	int ret;

	writel(SHIBA_SOURCE_MID, regs->soc + 4);
	if (readl(regs->soc + 4) != SHIBA_SOURCE_MID)
		return -EIO;
	writel(SHIBA_SOURCE_PLL, regs->soc + 4);
#ifdef CONFIG_SHIBA_RAM_WLAN_RESTART
	/*
	 * The retained PHY already reports lock before switching from TCXO.
	 * Flush the selector write and allow one sampling interval before
	 * testing the new source. Still require two matching observations.
	 */
	if (regs->retained == BIT(10)) {
		u32 source = readl(regs->soc + 4);

		if (source != SHIBA_SOURCE_PLL) {
			pr_err("restart PLL selector readback=%x\n", source);
			return -EIO;
		}
		udelay(10);
	}
#endif
	check->source = SHIBA_SOURCE_PLL;
	ret = shiba_phy_pll_pair(regs, check, &trace->selected, gate);
	if (!ret && *gate != SHIBA_INPUT_OPEN)
		ret = -EIO;
	return ret;
}

static int shiba_gate_cycle(struct shiba_phy_io *regs,
			    const struct shiba_pll_sample *running,
			    struct shiba_phy_pll_trace *trace, enum shiba_wlan_action action)
{
	struct shiba_pll_sample check = *running;
	bool l2_pending = false;
	bool switched = false;
	bool pma = false;
	u32 gate;
	int ret, sample = 0;

	/* A failed readback cannot tell us whether the write took effect. */
	trace->gate_pending = true;
	writel(3, regs->phy + SHIBA_PHY_INPUT);
	ret = shiba_phy_pll_pair(regs, running, &trace->open, &gate);
	if (!ret && gate != SHIBA_INPUT_OPEN)
		ret = -EIO;
	if (!ret && action != SHIBA_WLAN_GATE) {
		switched = true;
		ret = shiba_select_pll(regs, &check, trace, &gate);
#ifdef CONFIG_SHIBA_RAM_WLAN_RESTART
		if (ret)
			pr_err("PLL source selection failed (%d)\n", ret);
#endif
	}

	if (!ret && shiba_reset_test(action))
		ret = shiba_controller_reset(regs, &check, trace);
	if (!ret && regs->pcs)
		ret = shiba_pma_settings_pair(regs, &trace->before_cal);
	if (!ret && regs->gating_test)
		ret = shiba_gating_pair(regs, &trace->gating[1]);
	if (!ret && shiba_pma_test(action)) {
		/* A second power-up preserves the calibrated 0x0204 value. */
		ret = shiba_pma_state(regs, false, !!regs->retained);
		pma = !ret;
		if (pma && regs->pcs) {
			ret = shiba_pma_calibrate(regs, trace);
			/* A failed observation must not suppress clock cleanup. */
			if (!ret)
				sample = shiba_pma_settings_pair(regs, &trace->after_cal);
			if (!ret && !sample && regs->gating_test)
				sample = shiba_gating_pair(regs, &trace->gating[2]);
			if (!ret && !sample && action == SHIBA_WLAN_L2)
				sample = shiba_pma_setting_cycle(regs, trace, true);
			if (!ret && !sample && shiba_cal_eq_test(action))
				sample = shiba_cal_eq_pair(regs, true, trace->dbi_cap,
							   &trace->eq_open);
			if (!ret && !sample && (action == SHIBA_WLAN_L2_HOLD ||
						action == SHIBA_WLAN_SEQUENCE))
				sample = shiba_hold_start(regs, trace, &l2_pending);
		}
	}

	/* Restore the source and close the input while the PHY is still live. */
	if (!shiba_gate_restore(regs, switched)) {
#ifdef CONFIG_SHIBA_RAM_WLAN_RESTART
		pr_err("PHY gate restore retry, previous result=%d\n", ret);
#endif
		if (!shiba_gate_restore(regs, switched)) {
			if (l2_pending && shiba_hold_release(regs))
				pr_err("L2 gating restore unconfirmed\n");
			if (pma && regs->pcs && shiba_pma_restore_nak(regs))
				pr_err("PMA pending control restore unconfirmed\n");
			goto unconfirmed;
		}
		ret = -EAGAIN;
	}
	if (pma && !ret && !sample && action == SHIBA_WLAN_EXIT)
		sample = shiba_pma_setting_cycle(regs, trace, false);
	if (pma && !ret && !sample && shiba_port_cal_test(action))
		sample = shiba_cal_port_pair(regs, trace, trace->cal_port, trace->cal_bridge);
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
	if (pma && !ret && !sample && shiba_atu_test(action))
		sample = shiba_atu_stage(regs, action == SHIBA_WLAN_ATU_TOGGLE);
	if (pma && !ret && !sample && action == SHIBA_WLAN_BRIDGE_MEM)
		sample = shiba_bridge_mem(regs);
	if (pma && !ret && !sample && action == SHIBA_WLAN_BRIDGE_SIZE)
		sample = shiba_bridge_size(regs, trace->cal_bridge, trace->root_masks, false);
	if (pma && !ret && !sample && action == SHIBA_WLAN_BRIDGE_SERR)
		sample = shiba_bridge_serr(regs, trace->cal_bridge, trace->serr, false);
	if (pma && !ret && !sample && (action == SHIBA_WLAN_BRIDGE_RRS ||
				       action == SHIBA_WLAN_ROOT_SETUP))
		sample = shiba_bridge_rrs(regs, trace->cal_bridge, action == SHIBA_WLAN_ROOT_SETUP);
	if (pma && !ret && !sample && action == SHIBA_WLAN_BRIDGE_INTX)
		sample = shiba_bridge_intx(regs, trace->cal_bridge);
	if (pma && !ret && !sample && action == SHIBA_WLAN_ROOT_SCAN) {
		sample = shiba_size_check(regs, trace->cal_bridge);
		if (!sample)
			sample = shiba_root_snapshot(regs->bridge);
		if (!sample)
			sample = shiba_size_check(regs, trace->cal_bridge);
	}
#endif
	if (pma && !ret && !sample && action == SHIBA_WLAN_PORT_TIMING)
		sample = shiba_timing_cycle(regs, trace);
	if (pma && !ret && !sample && regs->gating_test)
		sample = shiba_gating_pair(regs, &trace->gating[3]);
	/* The platform host takes over after calibration and input closure.
	 * It owns L2 gating and the running PLL until shutdown.
	 */
	if (trace->keep_calibrated && !ret && !sample && pma && l2_pending &&
	    action == SHIBA_WLAN_SEQUENCE) {
		trace->calibrated = true;
		return 0;
	}
	if (l2_pending) {
		int restore;

		if (!ret && !sample && action == SHIBA_WLAN_SEQUENCE)
			sample = shiba_hold_sequence(regs, trace);
		else if (!ret && !sample)
			sample = shiba_hold_check(regs, false, SHIBA_L2_HELD, 0, &trace->held);

		if (regs->uncertain)
			return -EIO;
		restore = shiba_hold_release(regs);
		if (!restore && !ret)
			restore = shiba_hold_check(regs, false, SHIBA_L2_BASE, 0, &trace->reverted);
		if (restore) {
			pr_err("PMA L2 cleanup error=%d sample=%d\n", restore, sample);
			sample = restore;
		}
	} else if (pma && !ret && !sample && shiba_cal_eq_test(action)) {
		sample = shiba_cal_eq_pair(regs, false, trace->dbi_cap, &trace->eq_closed);
	}
	if (pma && !ret && !sample && action == SHIBA_WLAN_EQ_CYCLE)
		sample = shiba_eq_cycle(regs, trace, false);
	if (pma) {
		/* A lock timeout still needs clock cleanup. Keep the poll error. */
		bool clear = !ret || (ret == -ETIMEDOUT && trace->poll_timeout);
		int shutdown = shiba_pma_shutdown(regs, trace, clear);

		/* Clock cleanup completed without reopening the powered-down PHY. */
		if (shutdown == -EHOSTDOWN && trace->down_clocks_restored) {
			trace->gate_pending = false;
			if (ret)
				pr_err("PMA pll=%x cdr=%x offset=%x calibration=%d clocks=restored\n",
				       trace->pll, trace->cdr, trace->offset_done, ret);
			return ret ?: sample;
		}
		if (ret || shutdown)
			pr_err("PMA pll=%x cdr=%x offset=%x calibration=%d shutdown=%d\n",
			       trace->pll, trace->cdr, trace->offset_done, ret, shutdown);
		/* Leave only the PMU isolation restore and GPIO cleanup. */
		if (shutdown == -EHOSTDOWN)
			return shutdown;
		if (shutdown)
			ret = shutdown;
	}
	if (!ret) {
		check = *running;
		if (trace->oscillator)
			check.level = SHIBA_LEVEL_OSC;
		ret = shiba_phy_pll_pair(regs, &check, &trace->restored, &gate);
		if (!ret && gate != SHIBA_INPUT_CLOSED) {
			if (pma)
				pr_err("PMA input after power-down=%08x\n", gate);
			ret = -EIO;
		}
		if (ret && !shiba_gate_idle(regs))
			goto unconfirmed;
	}
	trace->gate_pending = false;
	return ret ?: sample;

unconfirmed:
	pr_err("PHY input restore unconfirmed, skipping clock shutdown\n");
	return -EIO;
}

static int shiba_pll_cycle(struct shiba_phy_io *regs,
			   const struct shiba_pll_sample *before,
			   struct shiba_pll_sample *running, struct shiba_phy_pll_trace *trace,
			   u32 *levels, enum shiba_wlan_action action)
{
	struct shiba_pll_sample expected = *before;
	bool gate = shiba_gate_test(action);
	bool cycled = false;
	int ret, shutdown = 0, stop, restore;

	if (!shiba_pll_idle(before))
		return -EBUSY;
	ret = shiba_phy_pll_pair(regs, before, &trace->before, trace->input);
	if (ret)
		return ret;
	if (trace->before || readl(regs->udbg) != before->control)
		return -EBUSY;
	if (gate && trace->input[0] != SHIBA_INPUT_CLOSED)
		return -EBUSY;

	if (levels) {
		writel(SHIBA_LEVEL_ON, regs->soc);
		ret = shiba_level_pair(regs, SHIBA_LEVEL_ON, &levels[0]);
		if (ret)
			goto restore_level;
		expected.level = levels[0];
	}

	/* Even a failed readback may have started the PLL. */
	ret = shiba_pll_start(regs, &expected, running, trace);
	if (!ret && gate && (trace->locked || trace->input[1] != SHIBA_INPUT_CLOSED))
		ret = -EBUSY;
	if (!ret && gate) {
		ret = shiba_gate_cycle(regs, running, trace, action);
		if (trace->gate_pending || trace->down_clocks_restored)
			return ret;
		cycled = true;
	}
	if (levels) {
		if (trace->oscillator)
			levels[1] = SHIBA_LEVEL_OSC;
		else
			shutdown = shiba_level_shutdown(regs, &levels[1]);
		if (!ret && !shutdown) {
			struct shiba_pll_sample osc = *running;

			osc.level = levels[1];
			ret = shiba_phy_pll_pair(regs, &osc, &trace->osc,
						 trace->input ? &trace->input[2] : NULL);
			if (!ret && gate && trace->input[2] != SHIBA_INPUT_CLOSED)
				ret = -EIO;
		}
		/* A level switch can take effect even on a readback error. */
		if (cycled && (ret || shutdown) && !shiba_gate_idle(regs)) {
			pr_err("PHY input changed at level shutdown, skipping PLL stop\n");
			return -EIO;
		}
		expected.level = SHIBA_LEVEL_OSC;
		if (!shiba_phy_accessible(regs)) {
			ret = -EIO;
			if (!shiba_phy_accessible(regs)) {
				pr_err("PLL stop unconfirmed, level restore skipped after PHY access loss\n");
				return -EIO;
			}
		}
	}
	stop = shiba_pll_stop(regs->soc, regs->udbg, &expected);
	if (stop || shutdown) {
		pr_err("PLL stop=%d level shutdown=%d\n", stop, shutdown);
		ret = stop ? stop : shutdown;
	}
restore_level:
	if (levels) {
		restore = shiba_level_restore(regs, &levels[2]);
		if (restore)
			return restore;
	}
	if (ret)
		return ret;
	ret = shiba_phy_pll_pair(regs, before, &trace->after,
				 trace->input ? &trace->input[3] : NULL);
	if (!ret && trace->after != trace->before)
		return -EAGAIN;
	if (!ret && shiba_reset_test(action) && (trace->restored || trace->osc))
		return -EAGAIN;
	if (!ret && regs->clkreq &&
	    (trace->open || trace->selected || trace->restored || trace->osc))
		return -EAGAIN;
	if (!ret && gate && trace->input[3] != SHIBA_INPUT_CLOSED)
		return -EIO;
	return ret;
}

static int shiba_phy_restore(struct regmap *map, unsigned int before)
{
	unsigned int val;
	int ret, err;

	/* A failed set operation can still have reached the hardware. */
	ret = regmap_read(map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &val);
	if (!ret && !(val & ZUMA_PCIE_PHY_BYPASS))
		return val == before ? 0 : -EIO;

	ret = regmap_update_bits(map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, ZUMA_PCIE_PHY_BYPASS, 0);
	err = regmap_read(map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &val);
	if (err || (val & ZUMA_PCIE_PHY_BYPASS)) {
		/* One final clear if the first could not be verified. */
		regmap_update_bits(map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, ZUMA_PCIE_PHY_BYPASS, 0);
		err = regmap_read(map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &val);
		if (err || (val & ZUMA_PCIE_PHY_BYPASS)) {
			pr_err("channel 1 isolation restore unconfirmed\n");
			return -EIO;
		}
		return -EAGAIN;
	}
	return val == before ? ret : -EIO;
}

/* Like the stock capability table builder, read a dword. Never follow the pointer. */
static int shiba_dbi_cap_read(const struct shiba_phy_io *regs, u32 *word)
{
	int ret;

	ret = shiba_phy_active(regs);
	if (ret)
		return ret;
	*word = readl(regs->dbi_cap);
	if (*word == ~0U)
		return -EIO;
	if ((*word & 0xff) < PCI_STD_HEADER_SIZEOF || (*word & 3))
		return -EINVAL;
	return 0;
}

/* The endpoint stays in reset. Never select a viewport or probe a BAR size. */
static int shiba_bridge_read(const struct shiba_phy_io *regs, u32 *words, bool verify)
{
	unsigned int i;
	int ret;

	if (!regs->outbound || !words)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(shiba_bridge_offsets); i++) {
		u32 offset = shiba_bridge_offsets[i];
		u32 val;

		ret = shiba_phy_active(regs);
		if (ret)
			return ret;
		if (offset >= SHIBA_ATU_OUTBOUND)
			val = readl(regs->outbound + (offset - SHIBA_ATU_OUTBOUND));
		else
			val = readl(regs->bridge + offset);
		if (val == ~0U)
			return -EIO;
		if (offset == PCI_CACHE_LINE_SIZE &&
		    ((val >> 16) & PCI_HEADER_TYPE_MASK) != PCI_HEADER_TYPE_BRIDGE)
			return -ENODEV;
		if (verify && words[i] != val)
			return -EAGAIN;
		words[i] = val;
	}
	return 0;
}

/* Local DBI only. Check the fixed headers before reading capability fields. */
static int shiba_port_read(const struct shiba_phy_io *regs, u32 cap, u32 *words,
			   bool verify, bool lanes, u32 *bridge)
{
	unsigned int i;
	u32 after;
	int ret;

	if ((cap & 0xff) != SHIBA_PM_CAP)
		return -EAGAIN;
	for (i = 0; i < ARRAY_SIZE(shiba_port_offsets); i++) {
		u32 offset = shiba_port_offsets[i];
		u32 val;

		if (!lanes && (offset == SHIBA_PORT_LINK || offset == SHIBA_WIDTH_SPEED))
			continue;
		ret = shiba_phy_active(regs);
		if (ret)
			return ret;
		val = readl(regs->dbi_cap + (offset - PCI_CAPABILITY_LIST));
		if (val == ~0U)
			return -EIO;
		if (offset == SHIBA_PM_CAP && (val & 0xff) != PCI_CAP_ID_PM)
			return -ENODEV;
		if (offset == SHIBA_EXP_CAP &&
		    ((val & 0xff) != PCI_CAP_ID_EXP ||
		     ((val >> 16) & PCI_EXP_FLAGS_VERS) != 2 ||
		     ((val >> 16) & PCI_EXP_FLAGS_TYPE) != (PCI_EXP_TYPE_ROOT_PORT << 4)))
			return -ENODEV;
		if (verify && words[i] != val)
			return -EAGAIN;
		words[i] = val;
	}
	if (regs->bridge) {
		ret = shiba_bridge_read(regs, bridge, verify);
		if (ret)
			return ret;
	}
	ret = shiba_dbi_cap_read(regs, &after);
	if (ret)
		return ret;
	return cap == after ? 0 : -EAGAIN;
}

/* Sample after reset and calibration with the PHY input closed, before shutdown. */
static int shiba_cal_port_pair(const struct shiba_phy_io *regs,
			       const struct shiba_phy_pll_trace *t, u32 *words, u32 *bridge)
{
	u32 cap;
	int i, ret;

	if (!shiba_pma_baseline(&t->before_reset) || !shiba_pma_baseline(&t->before_cal) ||
	    !shiba_pma_baseline(&t->after_cal))
		return -EBUSY;
	for (i = 0; i < 2; i++) {
		if (i)
			usleep_range(10, 20);
		ret = shiba_pma_setting_check(regs, false);
		if (ret)
			return ret;
		ret = shiba_dbi_cap_read(regs, &cap);
		if (ret)
			return ret;
		if (cap != t->dbi_cap)
			return -EAGAIN;
		ret = shiba_port_read(regs, cap, words, i != 0, true, bridge);
		if (ret)
			return ret;
	}
	return shiba_pma_setting_check(regs, false);
}

#define SHIBA_AUX_IDLE		0x4c
#define SHIBA_L1_IDLE		0xd2
#define SHIBA_AUX_26MHZ		0x1a
#define SHIBA_L1_STOCK		0xea

/* Measured on Shiba in both phases, in shiba_port_offsets order. */
static const u32 shiba_timing_base[ARRAY_SIZE(shiba_port_offsets)] = {
	0xc9c35001, 0x00420010, 8, 0x00736813, 0, 0x00010003, 0,
	SHIBA_AUX_IDLE, SHIBA_L1_IDLE, 0x00010120, 0x000001f0,
};

/* Check the peer timing word, write override and all other fields in both passes. */
static int shiba_timing_read(const struct shiba_phy_io *regs,
			     const struct shiba_phy_pll_trace *t, bool l1, u32 *word)
{
	u32 live[ARRAY_SIZE(shiba_port_offsets)];
	unsigned int i;
	int ret;

	ret = shiba_cal_port_pair(regs, t, live, NULL);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(live); i++) {
		u32 offset = shiba_port_offsets[i];
		u32 expected = shiba_timing_base[i];

		if (offset == (l1 ? SHIBA_L1_TIMING : SHIBA_AUX_CLOCK)) {
			*word = live[i];
			continue;
		}
		if (l1 && offset == SHIBA_AUX_CLOCK)
			expected = SHIBA_AUX_26MHZ;
		if (live[i] != expected)
			return -EBUSY;
	}
	return 0;
}

/* Only the two dedicated timing registers. Never enable DBI write override. */
static int shiba_timing_write(const struct shiba_phy_io *regs, bool l1, u32 value)
{
	u32 offset = l1 ? SHIBA_L1_TIMING : SHIBA_AUX_CLOCK;
	int ret;

	ret = shiba_phy_active(regs);
	if (ret)
		return ret;
	if (readl(regs->elbi + SHIBA_APP_LTSSM_ENABLE))
		return -EBUSY;
	writel(value, regs->dbi_cap + (offset - PCI_CAPABILITY_LIST));
	return 0;
}

/* A bad readback can follow a successful write. Requalify before each undo. */
static int shiba_timing_restore(const struct shiba_phy_io *regs,
				const struct shiba_phy_pll_trace *t, bool l1)
{
	u32 original = l1 ? SHIBA_L1_IDLE : SHIBA_AUX_IDLE;
	u32 target = l1 ? SHIBA_L1_STOCK : SHIBA_AUX_26MHZ;
	u32 live = ~0U;
	int i, ret;

	for (i = 0; i < 2; i++) {
		if (shiba_timing_read(regs, t, l1, &live))
			continue;
		if ((live ^ original) & ~(target ^ original))
			break;
		if (live == original)
			return -EAGAIN;
		ret = i || live != target ? -EAGAIN : 0;
		if (shiba_timing_write(regs, l1, original))
			continue;
		if (!shiba_timing_read(regs, t, l1, &live) && live == original)
			return ret;
	}
	pr_err("DBI timing %04x restore unconfirmed, last=%08x\n",
	       l1 ? SHIBA_L1_TIMING : SHIBA_AUX_CLOCK, live);
	return -EIO;
}

static int shiba_timing_cycle(const struct shiba_phy_io *regs,
			      const struct shiba_phy_pll_trace *t)
{
	u32 aux = ~0U, l1 = ~0U;
	int ret, undo_l1 = 0, undo_aux;

	if (memcmp(t->cal_port, shiba_timing_base, sizeof(t->cal_port)))
		return -EBUSY;
	ret = shiba_timing_write(regs, false, SHIBA_AUX_26MHZ);
	if (ret)
		return ret;
	ret = shiba_timing_read(regs, t, false, &aux);
	if (!ret && aux != SHIBA_AUX_26MHZ)
		ret = -EIO;
	if (!ret) {
		ret = shiba_timing_write(regs, true, SHIBA_L1_STOCK);
		if (!ret) {
			ret = shiba_timing_read(regs, t, true, &l1);
			if (!ret && l1 != SHIBA_L1_STOCK)
				ret = -EIO;
			undo_l1 = shiba_timing_restore(regs, t, true);
		}
	}
	/* This fresh pair also requires L1 to be back at its original value. */
	undo_aux = shiba_timing_restore(regs, t, false);
	if (ret || undo_l1 || undo_aux)
		pr_err("DBI timing 0b40=%08x 0b44=%08x error=%d undo=%d/%d\n",
		       aux, l1, ret, undo_l1, undo_aux);
	return undo_l1 ?: undo_aux ?: ret;
}

static void shiba_bridge_report(const char *phase, const u32 *w)
{
	pr_info("DBI %s bridge 0004=%08x 0008=%08x 000c=%08x 0010=%08x 0014=%08x samples=2\n",
		phase, w[0], w[1], w[2], w[3], w[4]);
	pr_info("DBI %s windows 0018=%08x 001c=%08x 0020=%08x 0024=%08x 0028=%08x 002c=%08x\n",
		phase, w[5], w[6], w[7], w[8], w[9], w[10]);
	pr_info("DBI %s control 0030=%08x 0038=%08x 003c=%08x\n", phase, w[11], w[12], w[13]);
	pr_info("DBI %s outbound 300004=%08x 300204=%08x 300404=%08x\n",
		phase, w[14], w[15], w[16]);
}

static void shiba_port_report(const char *phase, const u32 *port, bool lanes)
{
	pr_info("DBI %s headers 0040=%08x 0070=%08x 0034=40 samples=2\n",
		phase, port[0], port[1]);
	pr_info("DBI %s link 0044=%08x 007c=%08x 0098=%08x 00a0=%08x\n",
		phase, port[2], port[3], port[4], port[5]);
	pr_info("DBI %s timing 08bc=%08x 0b40=%08x 0b44=%08x\n",
		phase, port[6], port[7], port[8]);
	if (lanes)
		pr_info("DBI %s lanes 0710=%08x 080c=%08x\n", phase, port[9], port[10]);
}

/* Bracket the fixed Gen3 register with the known Shiba DBI response. */
static int shiba_dbi_eq_read(const struct shiba_phy_io *regs, u32 cap, u32 *word)
{
	u32 after;
	int ret;

	if ((cap & 0xff) != 0x40)
		return -EAGAIN;
	ret = shiba_phy_active(regs);
	if (ret)
		return ret;
	*word = readl(regs->dbi_eq);
	if (*word == ~0U)
		return -EIO;
	ret = shiba_dbi_cap_read(regs, &after);
	if (ret)
		return ret;
	return cap == after ? 0 : -EAGAIN;
}

/* Reuse the two calibrated clock and input states checked by the L2/L1 tests. */
static int shiba_cal_eq_pair(const struct shiba_phy_io *regs, bool open,
			     u32 expected_cap, u32 *word)
{
	u32 cap, eq[2];
	int i, ret;

	for (i = 0; i < 2; i++) {
		if (i)
			usleep_range(10, 20);
		ret = shiba_pma_setting_check(regs, open);
		if (ret)
			return ret;
		ret = shiba_dbi_cap_read(regs, &cap);
		if (ret)
			return ret;
		if (cap != expected_cap)
			return -EAGAIN;
		ret = shiba_dbi_eq_read(regs, cap, &eq[i]);
		if (ret)
			return ret;
	}
	ret = shiba_pma_setting_check(regs, open);
	if (ret)
		return ret;
	if (eq[0] != eq[1])
		return -EAGAIN;
	*word = eq[0];
	return 0;
}

/*
 * Recheck the live word even if the first readback failed. Either changed
 * bit may have latched alone. Never overwrite an unrelated change.
 */
static int shiba_eq_restore(const struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t)
{
	u32 live;
	int i, ret;

	for (i = 0; i < 2; i++) {
		if (shiba_cal_eq_pair(regs, false, t->dbi_cap, &live))
			continue;
		if ((live ^ SHIBA_GEN3_IDLE) & ~SHIBA_GEN3_CHANGE)
			break;
		ret = i || live != t->eq_changed ? -EAGAIN : 0;
		if (live == SHIBA_GEN3_IDLE) {
			t->eq_restored = live;
			return ret;
		}
		if (shiba_phy_active(regs))
			continue;
		writel(SHIBA_GEN3_IDLE, regs->dbi_eq);
		if (!shiba_cal_eq_pair(regs, false, t->dbi_cap, &t->eq_restored) &&
		    t->eq_restored == SHIBA_GEN3_IDLE)
			return ret;
	}
	return -EIO;
}

#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
/* Guard each group of ELBI reads, including while PERST is high. */
static int shiba_release_active(struct shiba_phy_io *regs, bool high)
{
	unsigned int active;
	int ret;

	if (!high) {
		ret = shiba_phy_active(regs);
	} else {
		ret = shiba_wlan_high(regs->perst);
		if (!ret)
			ret = shiba_phy_enable(regs);
		if (!ret)
			ret = regmap_read(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &active);
		if (!ret && active != (SHIBA_PHY_ACTIVE | BIT(10)))
			ret = -EIO;
	}
	return ret;
}

static int shiba_release_check(struct shiba_phy_io *regs, bool high)
{
	int ret = shiba_release_active(regs, high);

	if (ret)
		return ret;
	if (readl(regs->elbi + SHIBA_APP_LTSSM_ENABLE)) {
		regs->uncertain = true;
		pr_err("LTSSM disable unconfirmed at PERST=%d\n", high);
		return -EBUSY;
	}
	regs->ltssm_checks++;
	return 0;
}

#define SHIBA_PRE_DETECT_QUIET	0x05
#define SHIBA_TRAIN_L0		0x11
#define SHIBA_TRAIN_POLLS	4800
#define SHIBA_TRAIN_NS		100000000ULL

static bool shiba_bridge_matches(struct shiba_phy_io *regs, u32 buses, u32 cfg, u32 mem)
{
	u32 command = 0x00100000;

	if (regs->bridge_decode) {
		if (!regs->decode_pending || cfg != BIT(31) || mem != BIT(31))
			return false;
		command |= PCI_COMMAND_MEMORY;
	}
	return readl(regs->bridge + PCI_COMMAND) == command &&
	       readl(regs->bridge + PCI_CACHE_LINE_SIZE) == 0x00010000 &&
	       readl(regs->bridge + PCI_PRIMARY_BUS) == buses &&
	       readl(regs->bridge + PCI_INTERRUPT_LINE) == 0x1ff &&
	       readl(regs->outbound + 4) == cfg && readl(regs->outbound + 0x204) == mem &&
	       !readl(regs->outbound + SHIBA_ATU_LAST_CTRL);
}

/* Initial samples require both regions off. Only a test of region 1
 * supplies an enabled region 1 in the expected register image.
 */
static int shiba_windows_sample(struct shiba_phy_io *regs, struct shiba_route *route,
				bool verify)
{
	unsigned int i, j;
	u32 word;

	for (i = 0; i < ARRAY_SIZE(route->mem); i++) {
		word = readl(regs->bridge + PCI_MEMORY_BASE + i * sizeof(u32));
		if (word == ~0U)
			return -EIO;
		if (verify && word != route->mem[i])
			return -EAGAIN;
		route->mem[i] = word;
	}
	for (j = 0; j < ARRAY_SIZE(route->windows); j++) {
		void __iomem *base = regs->outbound + (j + 1) * 0x200;

		for (i = 0; i < ARRAY_SIZE(route->windows[j]); i++) {
			word = readl(base + i * sizeof(u32));
			if (word == ~0U || (i == 1 && word && (!verify || j || word != BIT(31))))
				return -EIO;
			if (verify && word != route->windows[j][i])
				return -EAGAIN;
			route->windows[j][i] = word;
		}
	}
	return 0;
}

static void shiba_windows_report(const struct shiba_route *route)
{
	const u32 *m = route->mem;
	unsigned int i;

	pr_info("Route memory=%08x pref=%08x upper=%08x/%08x reset=2 released=2 link=2\n",
		m[0], m[1], m[2], m[3]);
	for (i = 0; i < ARRAY_SIZE(route->windows); i++) {
		const u32 *a = route->windows[i];

		pr_info("Route ATU%u ctrl=%08x/%08x base=%08x/%08x limit=%08x target=%08x/%08x\n",
			i + 1, a[0], a[1], a[2], a[3], a[4], a[5], a[6]);
	}
}

/* Check the reset and released bridge against the isolated calibration run.
 * Require D0, Detect.Quiet, a clear command word and no configured buses.
 * Never touch the endpoint or program a translation window.
 */
static int shiba_train_ready(struct shiba_phy_io *regs, bool high, struct shiba_route *route)
{
	int pass, ret;

	if (!regs->bridge || !regs->outbound)
		return -EINVAL;
	for (pass = 0; pass < 2; pass++) {
		if (pass)
			usleep_range(10, 20);
		ret = shiba_release_check(regs, high);
		if (ret)
			return ret;
		if (!shiba_bridge_matches(regs, 0, 0, 0) ||
		    (readl(regs->elbi + SHIBA_PM_DSTATE) & 3) ||
		    (readl(regs->elbi + SHIBA_RDLH_LINKUP) & 0x3f))
			return -EBUSY;
		if (regs->windows_test) {
			ret = shiba_windows_sample(regs, route, high || pass);
			if (ret)
				return ret;
		}
	}
	return shiba_release_check(regs, high);
}

static int shiba_link_active(struct shiba_phy_io *regs, u32 buses, u32 control, u32 mem)
{
	int ret = shiba_release_active(regs, true);

	if (ret)
		return ret;
	if (readl(regs->elbi + SHIBA_APP_LTSSM_ENABLE) != 1 ||
	    (readl(regs->elbi + SHIBA_PM_DSTATE) & 3) ||
	    (readl(regs->elbi + SHIBA_RDLH_LINKUP) & 0x3f) != SHIBA_TRAIN_L0 ||
	    readl(regs->elbi + SHIBA_APP_XFER_PENDING) != 1 ||
	    !shiba_bridge_matches(regs, buses, control, mem))
		return -EBUSY;
	return 0;
}

static int shiba_route_sample(struct shiba_phy_io *regs, struct shiba_route *route)
{
	int pass, ret;
	unsigned int i;

	/* Allow speed negotiation to settle before reading Link Status. */
	usleep_range(100000, 101000);
	for (pass = 0; pass < 2; pass++) {
		u32 link, speed;

		if (pass)
			usleep_range(10, 20);
		ret = shiba_link_active(regs, 0, 0, 0);
		if (ret)
			return ret;
		link = readl(regs->bridge + SHIBA_EXP_CAP + PCI_EXP_LNKCTL);
		speed = (link >> 16) & PCI_EXP_LNKSTA_CLS;
		if (!speed || speed > 3 || ((link >> 16) & PCI_EXP_LNKSTA_NLW) != 0x10 ||
		    ((link >> 16) & PCI_EXP_LNKSTA_LT))
			return -EBUSY;
		if (pass && link != route->link)
			return -EAGAIN;
		route->link = link;
		for (i = 0; i < ARRAY_SIZE(route->atu); i++) {
			u32 word = readl(regs->outbound + sizeof(u32) * i);

			if (word == ~0U || (i == 1 && word))
				return -EIO;
			if (pass && word != route->atu[i])
				return -EAGAIN;
			route->atu[i] = word;
		}
		if (regs->windows_test) {
			ret = shiba_windows_sample(regs, route, true);
			if (ret)
				return ret;
		}
		ret = shiba_link_active(regs, 0, 0, 0);
		if (ret)
			return ret;
	}
	return 0;
}

/* The measured idle viewport and the five region 0 writes in stock order.
 * Keep both upper words zero and narrow the limit to one function page.
 * Assign only bus 1 and never change the command word.
 */
#define SHIBA_CFG_BASE		0x60ffe000
#define SHIBA_CFG_BUSES		0x00010100
#define SHIBA_CFG_TARGET	0x01000000
#define SHIBA_CFG_LINK		0x30110000
#define SHIBA_CFG_GEN3		0x70130000
#define SHIBA_CFG_TYPE		4

static const u32 shiba_cfg_idle[] = { 0, 0, 0, 0, 0xfff, 0, 0 };
static const u32 shiba_cfg_live[] = {
	SHIBA_CFG_TYPE, BIT(31), SHIBA_CFG_BASE, 0,
	SHIBA_CFG_BASE + 0xfff, SHIBA_CFG_TARGET, 0,
};

#define SHIBA_BRIDGE_MEMORY	0x60506000

static int shiba_cfg_guard(struct shiba_phy_io *regs, bool routed, bool enabled, u32 mem);
static int shiba_assign_check(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			      unsigned int count, bool *idle, struct shiba_route *layout);

/* Under PERST require training and both peer regions off. The layout
 * and decode actions require L0, CFG0 routed, the expected commands
 * at the corresponding checks and DBI override disabled.
 */
static int shiba_atu_guard(struct shiba_phy_io *regs, u32 control)
{
	int ret;

	if (regs->layout_test) {
		ret = shiba_cfg_guard(regs, true, true, control);
		if (ret)
			return ret;
		return readl(regs->bridge + 0x8bc) ? -EBUSY : 0;
	}
	ret = shiba_pma_setting_check(regs, false);
	if (ret)
		return ret;
	if (readl(regs->elbi + SHIBA_APP_LTSSM_ENABLE) ||
	    !shiba_bridge_matches(regs, 0, 0, control))
		return -EBUSY;
	return 0;
}

static int shiba_atu_check(struct shiba_phy_io *regs, struct shiba_route *expected)
{
	const u32 *cfg = regs->layout_test ? shiba_cfg_live : shiba_cfg_idle;
	u32 control = expected->windows[0][1];
	unsigned int i;
	int ret = shiba_atu_guard(regs, control);

	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(shiba_cfg_idle); i++) {
		if (readl(regs->outbound + i * sizeof(u32)) != cfg[i])
			return -EIO;
	}
	ret = shiba_windows_sample(regs, expected, true);
	return ret ?: shiba_atu_guard(regs, control);
}

/* Check all three regions twice, including the exact control word. */
static int shiba_atu_pair(struct shiba_phy_io *regs, struct shiba_route *expected)
{
	int ret = shiba_atu_check(regs, expected);

	if (ret)
		return ret;
	usleep_range(10, 20);
	return shiba_atu_check(regs, expected);
}

/* Enable translation with the Type 1 command still clear. */
static int shiba_atu_enable(struct shiba_phy_io *regs, struct shiba_route *expected)
{
	void __iomem *ctrl = regs->outbound + 0x204;
	int i;

	expected->windows[0][1] = BIT(31);
	writel(BIT(31), ctrl);
	for (i = 0; i < 5; i++) {
		u32 word = readl(ctrl);

		if (word == BIT(31))
			return shiba_atu_pair(regs, expected);
		if (word)
			return -EIO;
		usleep_range(10, 20);
	}
	return -ETIMEDOUT;
}

/* Cancel even an enable that timed out. Never mask unknown control bits
 * or depend on the address words matching in order to stop translation.
 */
static int shiba_atu_disable(struct shiba_phy_io *regs, struct shiba_route *expected)
{
	void __iomem *ctrl = regs->outbound + 0x204;
	u32 word;
	int ret = regs->layout_test ? shiba_release_active(regs, true) :
		  shiba_pma_setting_check(regs, false);

	if (ret)
		return ret;
	word = readl(ctrl);
	if (word && word != BIT(31))
		return -EBUSY;
	writel(0, ctrl);
	if (readl(ctrl))
		return -EIO;
	expected->windows[0][1] = 0;
	return shiba_atu_pair(regs, expected);
}

/* A failed write or readback can leave either value. Do not overwrite
 * an unrelated value or retarget a live viewport during cleanup.
 */
static int shiba_atu_undo(struct shiba_phy_io *regs, void __iomem *addr, u32 target, u32 idle)
{
	u32 word;
	int ret = shiba_atu_guard(regs, 0);

	if (ret)
		return ret;
	word = readl(addr);
	if (word == idle)
		return 0;
	if (word != target)
		return -EBUSY;
	writel(idle, addr);
	return readl(addr) == idle ? 0 : -EIO;
}

static const struct shiba_route shiba_route_idle = {
	.mem = { 0, 0x00010001 },
	.windows = { { [4] = 0xfff }, { [4] = 0xfff } },
};

static int shiba_decode_cycle(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			      struct shiba_route *layout);

/* Program addresses only with region 1 disabled. Compare the full
 * low/upper pairs, both peers and the bridge after each step.
 */
static int shiba_atu_program(struct shiba_phy_io *regs, bool toggle,
			     const struct shiba_train_trace *t)
{
	static const u32 order[] = { 2, 4, 5 };
	static const u32 values[] = { 0x60000000, 0x605fffff, 0x60000000 };
	struct shiba_route expected = shiba_route_idle;
	void __iomem *base = regs->outbound + 0x200;
	unsigned int count = 0;
	int ret, restore = 0;

	static_assert(ARRAY_SIZE(order) == ARRAY_SIZE(values));
	if (t)
		expected.mem[0] = SHIBA_BRIDGE_MEMORY;
	ret = shiba_atu_pair(regs, &expected);
	if (ret)
		return ret;
	while (!ret && count < ARRAY_SIZE(order)) {
		u32 i = order[count], value = values[count];

		count++;
		expected.windows[0][i] = value;
		writel(value, base + i * sizeof(u32));
		ret = shiba_atu_check(regs, &expected);
	}
	if (!ret) {
		usleep_range(10, 20);
		ret = shiba_atu_check(regs, &expected);
	}

	if (!ret && toggle) {
		ret = shiba_atu_enable(regs, &expected);
		if (!ret && t)
			ret = shiba_assign_check(regs, t, ARRAY_SIZE(t->masks) / 2, NULL,
						 &expected);
		if (!ret && regs->decode_test)
			ret = shiba_decode_cycle(regs, t, &expected);
		restore = shiba_atu_disable(regs, &expected);
		if (restore) {
			ret = ret ?: restore;
			restore = shiba_atu_disable(regs, &expected);
			if (restore) {
				pr_err("ATU1 disable or staged check failed: %d\n", restore);
				return ret;
			}
		}
		if (regs->decode_pending)
			return ret;
	}
	while (count) {
		u32 i = order[--count], idle = shiba_cfg_idle[i];
		void __iomem *addr = base + i * sizeof(u32);

		restore = shiba_atu_undo(regs, addr, values[count], idle);
		if (restore) {
			ret = ret ?: restore;
			restore = shiba_atu_undo(regs, addr, values[count], idle);
			if (restore)
				break;
		}
		expected.windows[0][i] = idle;
	}
	if (!restore)
		restore = shiba_atu_pair(regs, &expected);
	if (restore)
		pr_err("ATU1 restore unconfirmed error=%d\n", restore);
	return ret ?: restore;
}

static int shiba_atu_stage(struct shiba_phy_io *regs, bool toggle)
{
	if (regs->clkreq || regs->cfg || regs->retained || regs->layout_test)
		return -EINVAL;
	return shiba_atu_program(regs, toggle, NULL);
}

/* The Type 1 memory window is writable without DBI read-only override.
 * Require the original override word on both sides of each sample pair.
 */
static int shiba_bridge_mem_pair(struct shiba_phy_io *regs, u32 value)
{
	struct shiba_route expected = shiba_route_idle;
	int ret;

	expected.mem[0] = value;
	if (readl(regs->bridge + 0x8bc))
		return -EBUSY;
	ret = shiba_atu_pair(regs, &expected);
	if (ret)
		return ret;
	return readl(regs->bridge + 0x8bc) ? -EBUSY : 0;
}

/* pci_setup_bridge_mmio() encoding for 0x60000000 through 0x605fffff.
 * Only the live layout test nests the ATU cycle inside this window.
 */
static int shiba_bridge_window(struct shiba_phy_io *regs, const struct shiba_train_trace *t)
{
	void __iomem *addr = regs->bridge + PCI_MEMORY_BASE;
	const u32 target = SHIBA_BRIDGE_MEMORY;
	int i, ret, restore;

	if (t && (!regs->layout_test || !regs->clkreq || !regs->cfg || regs->retained != BIT(10)))
		return -EINVAL;
	ret = shiba_bridge_mem_pair(regs, 0);
	if (ret)
		return ret;
	writel(target, addr);
	ret = shiba_bridge_mem_pair(regs, target);
	if (!ret && t)
		ret = shiba_atu_program(regs, true, t);
	if (regs->decode_pending)
		return ret;

	/* A failed read can hide a completed write. Recheck before each
	 * undo, including when the first read suggested an idle window.
	 */
	for (i = 0; i < 2; i++) {
		restore = shiba_atu_undo(regs, addr, target, 0);
		if (!restore)
			restore = shiba_bridge_mem_pair(regs, 0);
		if (!restore)
			return ret;
		ret = ret ?: restore;
	}
	pr_err("Bridge memory restore unconfirmed error=%d\n", restore);
	return ret;
}

static int shiba_bridge_mem(struct shiba_phy_io *regs)
{
	if (regs->clkreq || regs->cfg || regs->retained || regs->layout_test)
		return -EINVAL;
	return shiba_bridge_window(regs, NULL);
}

/* Match both captured headers before touching the local Type 1 registers. */
static const u32 shiba_size_idle[ARRAY_SIZE(shiba_bridge_offsets)] = {
	0x00100000, 1, 0x00010000, 4, 0, 0, 0, 0, 0x00010001, 0, 0, 0, 0, 0x1ff,
};

static int shiba_size_check(struct shiba_phy_io *regs, u32 *header)
{
	int ret = shiba_bridge_mem_pair(regs, 0);

	if (!ret)
		ret = shiba_bridge_read(regs, header, true);
	return ret ?: shiba_atu_guard(regs, 0);
}

/* Match pci_read_bases() and pci_read_bridge_windows(). Keep the write,
 * sample and immediate restore together. PCI_IO_BASE shares a dword with
 * Secondary Status, so only the low half may be written.
 */
static int shiba_size_field(struct shiba_phy_io *regs, u32 offset, u32 probe, u32 *mask)
{
	void __iomem *addr = regs->bridge + offset;
	bool io = offset == PCI_IO_BASE;
	u32 saved = offset == PCI_BASE_ADDRESS_0 ? PCI_BASE_ADDRESS_MEM_TYPE_64 : 0;
	u32 first, second, restored;
	int ret;

	if (readl(addr) != saved)
		return -EBUSY;
	if (io) {
		writew(probe, addr);
		first = readw(addr);
		second = readw(addr);
		writew(saved, addr);
	} else {
		writel(probe, addr);
		first = readl(addr);
		second = readl(addr);
		writel(saved, addr);
	}
	restored = readl(addr);
	if (restored != saved) {
		/* Retry a dropped restore only for our own stable probe value. */
		ret = shiba_atu_guard(regs, 0);
		if (!ret && first == second && restored == first &&
		    !readl(regs->bridge + 0x8bc) && readl(addr) == first) {
			if (io)
				writew(saved, addr);
			else
				writel(saved, addr);
			if (readl(addr) == saved)
				return -EAGAIN;
		}
		pr_err("DBI size %04x restore unconfirmed\n", offset);
		return -EIO;
	}
	if (first != second)
		return -EAGAIN;
	*mask = first;
	return 0;
}

static bool shiba_size_valid(const u32 *masks, unsigned int index)
{
	u32 value = masks[index];

	switch (index) {
	case 0:
		if ((value & 0xf) != PCI_BASE_ADDRESS_MEM_TYPE_64)
			return false;
		value &= PCI_BASE_ADDRESS_MEM_MASK;
		return !(~value & (~value + 1));
	case 2:
		return !(value & ~PCI_ROM_ADDRESS_MASK) && !(~value & (~value + 1));
	case 3:
		return !value || value == 0xe0f0;
	case 1:
	case 4:
		/* The upper address dword can implement fewer than 32 bits. */
		return !(value & (value + 1));
	default:
		return false;
	}
}

/* Verify both halfwords and their shared dword. Never access Root Status. */
static bool shiba_rrs_matches(struct shiba_phy_io *regs, u16 ctl)
{
	void __iomem *exp = regs->bridge + SHIBA_EXP_CAP;

	return readw(exp + PCI_EXP_RTCAP) == PCI_EXP_RTCAP_RRS_SV &&
	       readw(exp + PCI_EXP_RTCTL) == ctl &&
	       readl(exp + PCI_EXP_RTCTL) == ((PCI_EXP_RTCAP_RRS_SV << 16) | ctl);
}

/* Linux requests 0x8008 at PMCSR to disable PME and clear its status.
 * PME is already disabled on this root. Check that premise twice and
 * never write this register, even if no event appears to be pending.
 */
static bool shiba_root_pm_idle(struct shiba_phy_io *regs)
{
	void __iomem *pm = regs->bridge + SHIBA_PM_CAP;
	unsigned int pass;

	for (pass = 0; pass < 2; pass++) {
		if (readl(pm) != 0xc9c35001 || readw(pm + PCI_PM_PMC) != 0xc9c3 ||
		    readw(pm + PCI_PM_CTRL) != PCI_PM_CTRL_NO_SOFT_RESET)
			return false;
	}
	return true;
}

static int shiba_bridge_size(struct shiba_phy_io *regs, u32 *header, u32 *masks, bool setup)
{
	static const struct {
		u32 offset;
		u32 probe;
	} fields[] = {
		{ PCI_BASE_ADDRESS_0, ~0U }, { PCI_BASE_ADDRESS_1, ~0U },
		{ PCI_ROM_ADDRESS1, PCI_ROM_ADDRESS_MASK }, { PCI_IO_BASE, 0xe0f0 },
		{ PCI_PREF_BASE_UPPER32, ~0U },
	};
	static const u32 measured[] = { 0xfff00004, ~0U, 0xffff0000, 0xe0f0, ~0U };
	unsigned int i;
	int ret;

	static_assert(ARRAY_SIZE(measured) == SHIBA_ROOT_MASKS);
	static_assert(ARRAY_SIZE(fields) == SHIBA_ROOT_MASKS);
	if (regs->clkreq || regs->cfg || regs->retained || regs->layout_test ||
	    memcmp(header, shiba_size_idle, sizeof(shiba_size_idle)))
		return -EBUSY;
	ret = shiba_size_check(regs, header);
	for (i = 0; !ret && i < ARRAY_SIZE(fields); i++) {
		if (setup && !shiba_rrs_matches(regs, PCI_EXP_RTCTL_RRS_SVE))
			return -EAGAIN;
		ret = shiba_size_field(regs, fields[i].offset, fields[i].probe, &masks[i]);
		if (ret)
			return ret;
		ret = shiba_size_check(regs, header);
		if (!ret && (!shiba_size_valid(masks, i) ||
			     (setup && masks[i] != measured[i]))) {
			pr_err("DBI size %04x unexpected mask %08x\n", fields[i].offset, masks[i]);
			return -EIO;
		}
	}
	return ret;
}

/* The usual ATU guard requires Bridge Control to be zero. Only retry a
 * dropped restore if the entire Type 1 snapshot still matches our change.
 */
static bool shiba_serr_held(struct shiba_phy_io *regs)
{
	u32 expected[ARRAY_SIZE(shiba_bridge_offsets)];
	unsigned int i;

	memcpy(expected, shiba_size_idle, sizeof(expected));
	for (i = 0; i < ARRAY_SIZE(expected); i++) {
		if (shiba_bridge_offsets[i] == PCI_INTERRUPT_LINE)
			expected[i] |= PCI_BRIDGE_CTL_SERR << 16;
	}
	return !shiba_pma_setting_check(regs, false) &&
	       !shiba_bridge_read(regs, expected, true) &&
	       !readl(regs->elbi + SHIBA_APP_LTSSM_ENABLE) &&
	       !readl(regs->bridge + 0x8bc) &&
	       readw(regs->bridge + PCI_BRIDGE_CONTROL) == PCI_BRIDGE_CTL_SERR;
}

/* Match pci_configure_serr() with the radio off and PERST asserted.
 * Only access the upper halfword for writes. Never request a bus reset.
 */
static int shiba_bridge_serr(struct shiba_phy_io *regs, u32 *header, u16 *serr, bool setup)
{
	void __iomem *addr = regs->bridge + PCI_BRIDGE_CONTROL;
	u32 shared;
	u16 second;
	int ret;

	if (regs->clkreq || regs->cfg || regs->retained || regs->layout_test ||
	    memcmp(header, shiba_size_idle, sizeof(shiba_size_idle)))
		return -EBUSY;
	ret = shiba_size_check(regs, header);
	if (ret)
		return ret;
	serr[0] = readw(addr);
	if (serr[0])
		return -EBUSY;
	writew(PCI_BRIDGE_CTL_SERR, addr);
	serr[1] = readw(addr);
	shared = readl(regs->bridge + PCI_INTERRUPT_LINE);
	second = readw(addr);
	if (setup) {
		if (!shiba_rrs_matches(regs, PCI_EXP_RTCTL_RRS_SVE) ||
		    !shiba_root_pm_idle(regs))
			ret = -EAGAIN;
		if (!shiba_serr_held(regs)) {
			if (!shiba_serr_held(regs))
				return -EIO;
			ret = -EAGAIN;
		}
	}
	writew(0, addr);
	serr[2] = readw(addr);
	if (serr[2]) {
		if (serr[1] == PCI_BRIDGE_CTL_SERR && second == serr[1] &&
		    serr[2] == serr[1] && shared == 0x000201ff && shiba_serr_held(regs)) {
			writew(0, addr);
			if (!readw(addr) && !shiba_size_check(regs, header))
				return -EAGAIN;
		}
		pr_err("DBI SERR restore unconfirmed\n");
		return -EIO;
	}
	ret = ret ?: shiba_size_check(regs, header);
	if (ret)
		return ret;
	if (serr[1] != PCI_BRIDGE_CTL_SERR || second != serr[1] || shared != 0x000201ff)
		return -EIO;
	return 0;
}

static int shiba_root_body(struct shiba_phy_io *regs, u32 *header);

/* Reproduce the root port write from pci_enable_rrs_sv() under PERST.
 * Only restore our own value. If a restore was dropped, repeat the
 * complete idle checks before allowing one more attempt.
 */
static int shiba_bridge_rrs(struct shiba_phy_io *regs, u32 *header, bool setup)
{
	void __iomem *addr = regs->bridge + SHIBA_EXP_CAP + PCI_EXP_RTCTL;
	u16 enable = PCI_EXP_RTCTL_RRS_SVE;
	int ret;

	if (regs->clkreq || regs->cfg || regs->retained || regs->layout_test ||
	    memcmp(header, shiba_size_idle, sizeof(shiba_size_idle)))
		return -EBUSY;
	ret = shiba_size_check(regs, header);
	if (ret)
		return ret;
	if (readl(regs->bridge + SHIBA_EXP_CAP) != 0x00420010 ||
	    !shiba_rrs_matches(regs, 0) || (setup && !shiba_root_pm_idle(regs)))
		return -EBUSY;

	writew(enable, addr);
	if (!shiba_rrs_matches(regs, enable)) {
		ret = -EIO;
		if (!shiba_rrs_matches(regs, enable))
			goto unconfirmed;
	}
	if (setup && !ret) {
		ret = shiba_root_body(regs, header);
		/* A failed nested probe may have changed another field. */
		if (shiba_size_check(regs, header) || !shiba_rrs_matches(regs, enable)) {
			if (shiba_size_check(regs, header) || !shiba_rrs_matches(regs, enable))
				goto unconfirmed;
			ret = ret ?: -EAGAIN;
		}
	}
	writew(0, addr);
	if (!shiba_rrs_matches(regs, 0)) {
		if (shiba_size_check(regs, header) || !shiba_rrs_matches(regs, enable))
			goto unconfirmed;
		writew(0, addr);
		if (!shiba_rrs_matches(regs, 0))
			goto unconfirmed;
		ret = -EAGAIN;
	}
	if (setup && !shiba_root_pm_idle(regs))
		return -EAGAIN;
	return shiba_size_check(regs, header) ?: ret;

unconfirmed:
	pr_err("DBI RRS change or restore unconfirmed\n");
	return -EIO;
}

/* Only Command may change. The adjacent Status contains W1C bits. */
static bool shiba_intx_matches(struct shiba_phy_io *regs, u16 command)
{
	return readw(regs->bridge + PCI_STATUS) == PCI_STATUS_CAP_LIST &&
	       readw(regs->bridge + PCI_COMMAND) == command &&
	       readl(regs->bridge + PCI_COMMAND) == ((PCI_STATUS_CAP_LIST << 16) | command);
}

/* The idle guard expects Command zero. Before retrying a dropped
 * restore, allow only our INTx change in the saved Type 1 header.
 */
static bool shiba_intx_held(struct shiba_phy_io *regs)
{
	u32 expected[ARRAY_SIZE(shiba_bridge_offsets)];

	memcpy(expected, shiba_size_idle, sizeof(expected));
	expected[0] |= PCI_COMMAND_INTX_DISABLE;
	return shiba_bridge_offsets[0] == PCI_COMMAND &&
	       !shiba_pma_setting_check(regs, false) &&
	       !shiba_bridge_read(regs, expected, true) &&
	       !readl(regs->elbi + SHIBA_APP_LTSSM_ENABLE) &&
	       !readl(regs->bridge + 0x8bc) &&
	       shiba_intx_matches(regs, PCI_COMMAND_INTX_DISABLE);
}

/* Exercise pci_intx_mask_broken() on the root port under PERST. */
static int shiba_bridge_intx(struct shiba_phy_io *regs, u32 *header)
{
	void __iomem *addr = regs->bridge + PCI_COMMAND;
	int ret;

	if (regs->clkreq || regs->cfg || regs->retained || regs->layout_test ||
	    memcmp(header, shiba_size_idle, sizeof(shiba_size_idle)))
		return -EBUSY;
	ret = shiba_size_check(regs, header);
	if (ret)
		return ret;
	if (!shiba_intx_matches(regs, 0))
		return -EBUSY;

	writew(PCI_COMMAND_INTX_DISABLE, addr);
	if (!shiba_intx_matches(regs, PCI_COMMAND_INTX_DISABLE)) {
		ret = -EIO;
		if (!shiba_intx_held(regs))
			goto unconfirmed;
	}
	writew(0, addr);
	if (!shiba_intx_matches(regs, 0)) {
		if (!shiba_intx_held(regs))
			goto unconfirmed;
		writew(0, addr);
		if (!shiba_intx_matches(regs, 0))
			goto unconfirmed;
		ret = -EAGAIN;
	}
	return shiba_size_check(regs, header) ?: ret;

unconfirmed:
	pr_err("DBI INTx change or restore unconfirmed\n");
	return -EIO;
}

/* Reproduce the measured root scan order with RRS visibility held.
 * No PCI device is registered and no downstream access is possible.
 */
static int shiba_root_body(struct shiba_phy_io *regs, u32 *header)
{
	u32 masks[SHIBA_ROOT_MASKS];
	u16 serr[3];
	int ret;

	ret = shiba_bridge_intx(regs, header);
	if (!ret)
		ret = shiba_bridge_size(regs, header, masks, true);
	if (ret)
		return ret;
	if (!shiba_rrs_matches(regs, PCI_EXP_RTCTL_RRS_SVE) || !shiba_root_pm_idle(regs))
		return -EAGAIN;
	return shiba_bridge_serr(regs, header, serr, true);
}

/* Before retraining use the original Gen1 profile. Only the retrain
 * action can observe the sticky bandwidth indication or a speed change.
 */
static u32 shiba_cfg_root_link(const struct shiba_phy_io *regs)
{
	if (!regs->retrain_test || !regs->retrain_lbms)
		return SHIBA_CFG_LINK;
	if (regs->retrain_gen3)
		return SHIBA_CFG_GEN3;
	return SHIBA_CFG_LINK | (PCI_EXP_LNKSTA_LBMS << 16);
}

static int shiba_cfg_guard_link(struct shiba_phy_io *regs, bool routed, bool enabled,
				u32 mem, bool common)
{
	u32 link = shiba_cfg_root_link(regs) | (common ? PCI_EXP_LNKCTL_CCC : 0);
	int ret = shiba_link_active(regs, routed ? SHIBA_CFG_BUSES : 0, enabled ? BIT(31) : 0, mem);

	if (ret)
		return ret;
	if (readl(regs->bridge + SHIBA_EXP_CAP + PCI_EXP_LNKCTL) != link)
		return -EBUSY;
	return 0;
}

static int shiba_cfg_guard(struct shiba_phy_io *regs, bool routed, bool enabled, u32 mem)
{
	return shiba_cfg_guard_link(regs, routed, enabled, mem, false);
}

static int shiba_cfg_check_link(struct shiba_phy_io *regs, bool live, bool enabled, bool common)
{
	const u32 *expected = live ? shiba_cfg_live : shiba_cfg_idle;
	unsigned int i;
	int ret = shiba_cfg_guard_link(regs, live, enabled, 0, common);

	if (ret)
		return ret;
	if (readl(regs->bridge + PCI_PRIMARY_BUS) != (live ? SHIBA_CFG_BUSES : 0))
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(shiba_cfg_idle); i++) {
		u32 want = (i == 1 && !enabled) ? 0 : expected[i];

		if (readl(regs->outbound + i * sizeof(u32)) != want)
			return -EIO;
	}
	return shiba_cfg_guard_link(regs, live, enabled, 0, common);
}

static int shiba_cfg_check(struct shiba_phy_io *regs, bool live, bool enabled)
{
	return shiba_cfg_check_link(regs, live, enabled, false);
}

static const u32 shiba_cfg_order[] = { 2, 4, 5, 0, 1 };

/* Roll back even the last attempted write. Disable the window first.
 * If that cannot be confirmed, do not retarget a live viewport.
 */
static int shiba_cfg_restore(struct shiba_phy_io *regs, const u32 *order, unsigned int count)
{
	int ret;

	while (count) {
		u32 i = order[--count];
		void __iomem *addr = regs->outbound + i * sizeof(u32);

		ret = shiba_release_active(regs, true);
		if (ret)
			return ret;
		if (i != 1 && readl(regs->outbound + 4))
			return -EBUSY;
		writel(shiba_cfg_idle[i], addr);
		if (readl(addr) != shiba_cfg_idle[i])
			return -EIO;
	}
	ret = shiba_release_active(regs, true);
	if (ret)
		return ret;
	if (readl(regs->outbound + 4))
		return -EBUSY;
	writel(0, regs->bridge + PCI_PRIMARY_BUS);
	if (readl(regs->bridge + PCI_PRIMARY_BUS))
		return -EIO;
	return shiba_cfg_check(regs, false, false);
}

/* Require the observed Wi-Fi ID and class, with no decoding or DMA. */
static bool shiba_header_valid(u32 offset, u32 word)
{
	switch (offset) {
	case PCI_VENDOR_ID:
		return word == 0x444414e4;
	case PCI_COMMAND:
		return !(word & (PCI_COMMAND_IO | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER));
	case PCI_CLASS_REVISION:
		return (word >> 8) == 0x028000;
	case PCI_CACHE_LINE_SIZE:
		return ((word >> 16) & 0xff) == PCI_HEADER_TYPE_NORMAL;
	default:
		return false;
	}
}

/* Require the previously observed reset header before reading any BAR. */
static bool shiba_inventory_valid(u32 offset, u32 word)
{
	switch (offset) {
	case PCI_COMMAND:
		return word == (PCI_STATUS_CAP_LIST << 16);
	case PCI_CLASS_REVISION:
		return word == 0x02800003;
	case PCI_CACHE_LINE_SIZE:
		return !word;
	case PCI_BASE_ADDRESS_0 ... PCI_BASE_ADDRESS_5:
	case PCI_SUBSYSTEM_VENDOR_ID:
		/* Raw values only. The caller already rejects all ones. */
		return true;
	case PCI_CAPABILITY_LIST:
		return word >= PCI_STD_HEADER_SIZEOF && word <= 0xfc && !(word & 3);
	default:
		return shiba_header_valid(offset, word);
	}
}

struct shiba_pci_field {
	u16 where;
	u8 size;
	u32 value;
};

struct shiba_pci_walk {
	struct pci_bus *bus;
	const struct shiba_pci_field *next;
	unsigned int left;
	bool failed;
	bool vc_sample;
};

/* The measured endpoint VC occupies [0x160, 0x1b0). Count complete
 * resource records, including VC0, before following the count.
 */
#define SHIBA_VC_BASE	0x160
#define SHIBA_VC_FIRST	(SHIBA_VC_BASE + PCI_VC_RES_CAP)
#define SHIBA_VC_COUNT	((0x1b0 - SHIBA_VC_FIRST) / PCI_CAP_VC_PER_VC_SIZEOF)

/* Private buses for the one-shot test. Never register or scan them.
 * The caller owns the live CFG0 route and checks it outside the PCI
 * config lock after each direct read or bounded PCI core lookup.
 */
struct shiba_pci_probe {
	struct pci_bus bus[2];
	struct pci_dev presence;
	struct shiba_pci_walk *walk;
	u8 found[2][4];
	u32 root[12];
	u32 class_rev;
	u32 bridge_control;
	u32 raw_after;
	u32 pmcsr[2][2];
	u32 pme_after[2][2];
	u32 irq_cap[2];
	u32 root_ext;
	u16 root_ctl[2];
	u16 root_cap[2];
	u32 vc_port[2];
	u32 vc_res[SHIBA_VC_COUNT];
	bool class_view;
};

static bool shiba_vc_offset(int where)
{
	if (where == SHIBA_VC_BASE + PCI_VC_PORT_CAP1 ||
	    where == SHIBA_VC_BASE + PCI_VC_PORT_CAP2)
		return true;
	return where >= SHIBA_VC_FIRST &&
	       where < SHIBA_VC_FIRST + SHIBA_VC_COUNT * PCI_CAP_VC_PER_VC_SIZEOF &&
	       !((where - SHIBA_VC_FIRST) % PCI_CAP_VC_PER_VC_SIZEOF);
}

static void __iomem *shiba_pci_map(struct pci_bus *bus, unsigned int devfn, int where)
{
	struct shiba_phy_io *regs = bus->sysdata;
	void __iomem *base;

	if (devfn || where < 0 || !regs || !regs->pci || bus->number > 1 ||
	    bus != &regs->pci->bus[bus->number])
		return NULL;
	if (where >= PCI_CFG_SPACE_SIZE) {
		struct shiba_pci_walk *walk = regs->pci->walk;

		/* Only bounded walks can go beyond the size probe. */
		if ((where & 3) || where > (bus->number ? 0x300 : 0x170) ||
		    (where > PCI_CFG_SPACE_SIZE && !regs->pci_ext_test))
			return NULL;
		if (!walk || walk->bus != bus || walk->failed || !walk->left ||
		    walk->next->where != where || walk->next->size != sizeof(u32))
			return NULL;
		if (walk->vc_sample && (!regs->pci_vc_test || bus->number != 1 ||
					!shiba_vc_offset(where)))
			return NULL;
	}
	base = bus->number ? regs->cfg : regs->bridge;
	return base ? base + where : NULL;
}

/* PCI capability searches can ignore read errors. Refuse all subsequent
 * accesses after a fault, even if a lookup returns the expected zero.
 * Only check MMIO under the config lock. GPIO and regmap checks can sleep.
 */
static int shiba_pci_walk_read(struct shiba_pci_walk *walk, struct pci_bus *bus,
			       unsigned int devfn, int where, int size, u32 *value)
{
	struct shiba_phy_io *regs = bus->sysdata;

	if (walk->failed || walk->bus != bus || devfn || !walk->left ||
	    where != walk->next->where || size != walk->next->size ||
	    (readl(regs->elbi + SHIBA_RDLH_LINKUP) & 0x3f) != SHIBA_TRAIN_L0 ||
	    pci_generic_config_read(bus, devfn, where, size, value) ||
	    (walk->vc_sample ? *value == ~0U : *value != walk->next->value)) {
		walk->failed = true;
		return PCIBIOS_DEVICE_NOT_FOUND;
	}
	walk->next++;
	walk->left--;
	return PCIBIOS_SUCCESSFUL;
}

static int shiba_pci_read(struct pci_bus *bus, unsigned int devfn, int where,
			  int size, u32 *value)
{
	struct shiba_phy_io *regs = bus->sysdata;
	u32 class = PCI_CLASS_BRIDGE_PCI_NORMAL << 8;
	int ret;

	if (regs && regs->pci && regs->pci->walk)
		return shiba_pci_walk_read(regs->pci->walk, bus, devfn, where, size, value);
	if ((size != 1 && size != 2 && size != 4) || where < 0 ||
	    where > PCI_CFG_SPACE_SIZE - size || (where & (size - 1)))
		return PCIBIOS_BAD_REGISTER_NUMBER;
	ret = pci_generic_config_read(bus, devfn, where, size, value);
	if (ret || bus->number || (where & ~3) != PCI_CLASS_REVISION ||
	    !regs->pci->class_view)
		return ret;

	/* Only the verified Type 1 port has this view. Refuse changes to
	 * the raw class or revision even on a partial read.
	 */
	if (*value != (where == PCI_REVISION_ID ? 1 : 0))
		return PCIBIOS_DEVICE_NOT_FOUND;
	*value |= (class >> (8 * (where & 3))) & (~0U >> (32 - 8 * size));
	return PCIBIOS_SUCCESSFUL;
}

static int shiba_pci_no_write(struct pci_bus *bus, unsigned int devfn, int where,
			      int size, u32 value)
{
	struct shiba_phy_io *regs = bus->sysdata;

	if (regs && regs->pci && regs->pci->walk)
		regs->pci->walk->failed = true;
	return PCIBIOS_SET_FAILED;
}

static struct pci_ops shiba_pci_ops = {
	.map_bus = shiba_pci_map,
	.read = shiba_pci_read,
	.write = shiba_pci_no_write,
};

static int shiba_pci_load(struct pci_bus *bus, int where, int size, u32 *value)
{
	u16 half = 0;
	u8 byte = 0;
	int ret;

	switch (size) {
	case 1:
		ret = pci_bus_read_config_byte(bus, 0, where, &byte);
		*value = byte;
		break;
	case 2:
		ret = pci_bus_read_config_word(bus, 0, where, &half);
		*value = half;
		break;
	case 4:
		ret = pci_bus_read_config_dword(bus, 0, where, value);
		break;
	default:
		return -EINVAL;
	}
	return ret ? -EIO : 0;
}

/* The check after one configuration read also guards the next read. */
static int shiba_cfg_readback(struct shiba_phy_io *regs, u32 offset, u32 *word,
			      struct shiba_route *layout)
{
	int ret;

	if (regs->pci) {
		ret = shiba_pci_load(&regs->pci->bus[1], offset, 4, word);
		if (ret)
			return ret;
	} else {
		*word = readl(regs->cfg + offset);
	}
	ret = layout ? shiba_atu_check(regs, layout) : shiba_cfg_check(regs, true, true);
	if (ret)
		return ret;
	if (*word == ~0U)
		return -ENODEV;
#ifdef CONFIG_SHIBA_WLAN_CLIENT
	if (offset == PCI_COMMAND && regs == shiba_live_io)
		*word = shiba_ep_command_status(*word);
#endif
	return 0;
}

static int shiba_cfg_word(struct shiba_phy_io *regs, u32 offset, u32 *word)
{
	return shiba_cfg_readback(regs, offset, word, NULL);
}

static u32 shiba_cap_next(u32 word)
{
	return (word >> 8) & 0xff;
}

static const u32 shiba_known_caps[] = { 0xfe035801, 0x008a6805, 0x0038ac09, 0x00020010 };

/* Conventional list only. Compare before using the next pointer on pass two. */
static int shiba_cfg_caps(struct shiba_phy_io *regs, struct shiba_train_trace *t,
			  unsigned int pass)
{
	bool seen[PCI_CFG_SPACE_SIZE / 4] = {};
	unsigned int i = 0;
	u32 pos = t->header[11];

	while (pos) {
		u32 word, id;
		int ret;

		if (pos < PCI_STD_HEADER_SIZEOF || pos >= PCI_CFG_SPACE_SIZE || (pos & 3))
			return -EINVAL;
		if (seen[pos / 4] || i == ARRAY_SIZE(t->caps))
			return -ELOOP;
		seen[pos / 4] = true;
		ret = shiba_cfg_word(regs, pos, &word);
		if (ret)
			return ret;
		id = word & 0xff;
		if (!id || id == 0xff)
			return -ENODEV;
		/* Never follow an unexpected pointer into the vendor registers. */
		if ((regs->selector_test || regs->rom_test || regs->extcfg_test ||
		     regs->extcaps_test || regs->pcie_ctl_test) &&
		    (i >= ARRAY_SIZE(shiba_known_caps) || word != shiba_known_caps[i]))
			return -EBUSY;
		if (pass && (i >= t->nr_caps || t->caps[i] != word))
			return -EAGAIN;
		t->caps[i++] = word;
		pos = shiba_cap_next(word);
	}
	if (pass && t->nr_caps != i)
		return -EAGAIN;
	t->nr_caps = i;
	return 0;
}

/* Do not size BARs or write the endpoint. */
static int shiba_cfg_read(struct shiba_phy_io *regs, struct shiba_train_trace *t)
{
	static const u32 offsets[] = {
		PCI_VENDOR_ID, PCI_COMMAND, PCI_CLASS_REVISION, PCI_CACHE_LINE_SIZE,
		PCI_BASE_ADDRESS_0, PCI_BASE_ADDRESS_1, PCI_BASE_ADDRESS_2,
		PCI_BASE_ADDRESS_3, PCI_BASE_ADDRESS_4, PCI_BASE_ADDRESS_5,
		PCI_SUBSYSTEM_VENDOR_ID, PCI_CAPABILITY_LIST,
	};
	static const u32 reset[] = {
		0x444414e4, 0x00100000, 0x02800003, 0,
		4, 0, 4, 0, 0xc, 0, 0x439814e4, 0x48,
	};
	unsigned int count = regs->inventory_test ? ARRAY_SIZE(offsets) : 4;
	unsigned int i, pass;
	int ret;

	static_assert(ARRAY_SIZE(offsets) == ARRAY_SIZE(t->header));
	static_assert(ARRAY_SIZE(reset) == ARRAY_SIZE(offsets));
	ret = shiba_cfg_check(regs, true, true);
	if (ret)
		return ret;
	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < count; i++) {
			bool valid;
			u32 word;

			ret = shiba_cfg_word(regs, offsets[i], &word);
			if (ret)
				return ret;
			if (!regs->header_test) {
				if (!(word & 0xffff) || (word & 0xffff) == 0xffff ||
				    word == 0xffff0001)
					return -ENODEV;
				t->header[0] = word;
				return 0;
			}
			if (pass && t->header[i] != word)
				return -EAGAIN;
			valid = regs->inventory_test ? shiba_inventory_valid(offsets[i], word) :
						       shiba_header_valid(offsets[i], word);
			if (!valid || (regs->caps_test && word != reset[i])) {
				pr_err("CFG0 unexpected offset=%02x word=%08x\n", offsets[i], word);
				return -EBUSY;
			}
			t->header[i] = word;
		}
		if (regs->caps_test) {
			ret = shiba_cfg_caps(regs, t, pass);
			if (ret)
				return ret;
		}
	}
	return 0;
}

/* Require the measured chain in addition to both exact reset inventories. */
static bool shiba_cfg_known(const struct shiba_train_trace *t)
{
	return t->nr_caps == ARRAY_SIZE(shiba_known_caps) &&
	       !memcmp(t->caps, shiba_known_caps, sizeof(shiba_known_caps));
}

/* Use the same byte and word lanes as the PCI core. Guard every read. */
static int shiba_cfg_lane(struct shiba_phy_io *regs, u32 offset, bool byte, u32 expected)
{
	u32 value;
	int ret;

	if (regs->pci) {
		ret = shiba_pci_load(&regs->pci->bus[1], offset, byte ? 1 : 2, &value);
		if (ret)
			return ret;
	} else if (byte) {
		value = readb(regs->cfg + offset);
	} else {
		value = readw(regs->cfg + offset);
	}
	ret = shiba_cfg_check(regs, true, true);
	if (ret)
		return ret;
	return value == expected ? 0 : -EIO;
}

/* The measured chain puts the endpoint PCIe v2 capability at 0xac.
 * Compare the controls independently of the adjacent status bits.
 */
static int shiba_cfg_pcie_ctl(struct shiba_phy_io *regs, struct shiba_train_trace *t)
{
	static const u32 caps[] = { PCI_EXP_DEVCAP, PCI_EXP_LNKCAP, PCI_EXP_DEVCAP2 };
	static const u32 controls[] = { PCI_EXP_DEVCTL, PCI_EXP_LNKCTL, PCI_EXP_DEVCTL2 };
	unsigned int pass, i;
	u32 pos, word;
	int ret;

	static_assert(ARRAY_SIZE(caps) == ARRAY_SIZE(t->pcie_caps));
	static_assert(ARRAY_SIZE(controls) == ARRAY_SIZE(t->pcie_ctl));
	static_assert(ARRAY_SIZE(caps) == ARRAY_SIZE(controls));
	if (!shiba_cfg_known(t))
		return -EBUSY;
	pos = shiba_cap_next(t->caps[2]);
	for (pass = 0; pass <= 2; pass++) {
		ret = shiba_cfg_word(regs, PCI_COMMAND, &word);
		if (ret)
			return ret;
		if (word != t->header[1])
			return -EBUSY;
		if (pass == 2)
			break;
		ret = shiba_cfg_lane(regs, PCI_STATUS, false, word >> 16);
		if (ret)
			return ret;
		ret = shiba_cfg_lane(regs, PCI_INTERRUPT_PIN, true, 1);
		if (ret)
			return ret;
		ret = shiba_cfg_lane(regs, PCI_INTERRUPT_LINE, true, 0);
		if (ret)
			return ret;
		for (i = 0; i < ARRAY_SIZE(caps); i++) {
			ret = shiba_cfg_word(regs, pos + caps[i], &word);
			if (ret)
				return ret;
			if (pass && word != t->pcie_caps[i])
				return -EAGAIN;
			t->pcie_caps[i] = word;
			ret = shiba_cfg_word(regs, pos + controls[i], &word);
			if (ret)
				return ret;
			if ((regs->rcb_test || regs->ep_intx_test || regs->common_clock_test) &&
			    controls[i] == PCI_EXP_LNKCTL) {
				/* Require Gen1 x1, no training and a clear control
				 * word. All six Link Status samples must agree.
				 */
				if ((word & 0x0bffffff) != 0x00110000)
					return -EBUSY;
				if (t->rcb_link[0] && t->rcb_link[0] != word)
					return -EAGAIN;
				t->rcb_link[0] = word;
			}
			word &= 0xffff;
			if (word == 0xffff || (pass && word != t->pcie_ctl[i]))
				return -EIO;
			ret = shiba_cfg_lane(regs, pos + controls[i], false, word);
			if (ret)
				return ret;
			t->pcie_ctl[i] = word;
		}
	}
	return 0;
}

static int shiba_pci_checked_read(struct shiba_phy_io *regs, int where, int size,
				   u32 expected, u32 *value)
{
	int ret, check;

	ret = shiba_pci_load(&regs->pci->bus[0], where, size, value);
	check = shiba_cfg_check(regs, true, true);
	if (ret || check)
		return ret ?: check;
	return *value == expected ? 0 : -EAGAIN;
}

/* Exercise the class view at every aligned width, then verify the raw
 * class again. No global PCI fixup or DBI write override is involved.
 */
static int shiba_pci_class_test(struct shiba_phy_io *regs)
{
	static const struct {
		u8 where;
		u8 size;
		u32 expected;
	} fields[] = {
		{ PCI_CLASS_REVISION, 4, 0x06040001 },
		{ PCI_REVISION_ID, 2, 1 }, { PCI_CLASS_DEVICE, 2, 0x0604 },
		{ PCI_REVISION_ID, 1, 1 }, { PCI_CLASS_PROG, 1, 0 },
		{ PCI_CLASS_DEVICE, 1, 4 }, { PCI_CLASS_DEVICE + 1, 1, 6 },
	};
	struct shiba_pci_probe *pci = regs->pci;
	unsigned int pass, i;
	u32 value;
	int ret;

	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < ARRAY_SIZE(fields); i++) {
			pci->class_view = true;
			ret = shiba_pci_checked_read(regs, fields[i].where, fields[i].size,
						     fields[i].expected, &value);
			pci->class_view = false;
			if (ret)
				return ret;
			if (!i)
				pci->class_rev = value;
		}
		ret = shiba_pci_checked_read(regs, PCI_BRIDGE_CONTROL, 2, 0,
					     &pci->bridge_control);
		if (ret)
			return ret;
	}
	ret = shiba_pci_checked_read(regs, PCI_CLASS_REVISION, 4, pci->root[2],
				     &pci->raw_after);
	if (ret)
		return ret;
	return shiba_pci_checked_read(regs, PCI_COMMAND, 4, pci->root[0], &value);
}

#define SHIBA_EP_PM_CAP	0x48

/* Check the fixed PM capability and its 16-bit PMC lane before
 * sampling PMCSR. Neither access includes the adjacent data byte.
 */
static int shiba_pci_pm_sample(struct shiba_phy_io *regs, unsigned int bus, u32 *sample)
{
	u8 pos = bus ? SHIBA_EP_PM_CAP : SHIBA_PM_CAP;
	u32 cap = bus ? shiba_known_caps[0] : 0xc9c35001;
	const struct {
		u8 where;
		u8 size;
		u32 expected;
	} fields[] = {
		{ PCI_COMMAND, 4, 0x00100000 },
		{ pos, 4, cap },
		{ pos + PCI_PM_PMC, 2, cap >> 16 },
		{ pos + PCI_PM_CTRL, 2, 0 },
		{ PCI_COMMAND, 4, 0x00100000 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(fields); i++) {
		u32 value;
		int ret, check;

		ret = shiba_pci_load(&regs->pci->bus[bus], fields[i].where,
				     fields[i].size, &value);
		check = shiba_cfg_check(regs, true, true);
		if (ret || check)
			return ret ?: check;
		if (fields[i].where == pos + PCI_PM_CTRL) {
			if (value == 0xffff)
				return -ENODEV;
			*sample = value;
		} else if (value != fields[i].expected) {
			return -EBUSY;
		}
	}
	return 0;
}

/* Report stable samples even if PME_Status is set. Never clear it. */
static int shiba_pci_pmcsr(struct shiba_phy_io *regs)
{
	struct shiba_pci_probe *pci = regs->pci;
	unsigned int pass, i;
	int ret;

	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < ARRAY_SIZE(pci->bus); i++) {
			ret = shiba_pci_pm_sample(regs, i, &pci->pmcsr[i][pass]);
			if (ret)
				return ret;
			if (pass && pci->pmcsr[i][0] != pci->pmcsr[i][1])
				return -EAGAIN;
		}
	}
	return 0;
}

/* Keep the private PCI ops read-only. Toggle only PME_Enable in the
 * measured D0 profile through CFG0. Never acknowledge PME_Status, even
 * if it rises after the last sample. Restore the enable in that case
 * and flag the event. On a bad route or unexpected controls, stop and
 * let the caller tear down the window and assert PERST without retrying.
 */
static int shiba_cfg_pme(struct shiba_phy_io *regs)
{
	struct shiba_pci_probe *pci = regs->pci;
	static const u16 target[] = { 0x4008, 0x4108 };
	unsigned int i, bus;
	bool pending = false;
	int ret;

	if (!pci || !regs->pcie_ctl_test)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(pci->pmcsr[0]); i++)
		if (pci->pmcsr[0][i] != 0x0008 || pci->pmcsr[1][i] != 0x4108)
			return -EBUSY;

	for (i = 0; i < ARRAY_SIZE(target); i++) {
		writew(target[i], regs->cfg + SHIBA_EP_PM_CAP + PCI_PM_CTRL);
		ret = shiba_cfg_check(regs, true, true);
		if (ret)
			goto fail;
		for (bus = 0; bus < ARRAY_SIZE(pci->bus); bus++) {
			u32 *value = &pci->pme_after[bus][i];

			ret = shiba_pci_pm_sample(regs, bus, value);
			if (ret)
				goto fail;
			if (*value & PCI_PM_CTRL_PME_STATUS)
				pending = true;
			if ((*value & ~PCI_PM_CTRL_PME_STATUS) != (bus ? target[i] : 0x0008)) {
				ret = -EIO;
				goto fail;
			}
		}
	}
	if (!pending)
		return 0;
	ret = -EAGAIN;
fail:
	pr_err("CFG0 PME writes=%u root=%04x/%04x ep=%04x/%04x error=%d\n",
	       i < ARRAY_SIZE(target) ? i + 1 : i, pci->pme_after[0][0], pci->pme_after[0][1],
	       pci->pme_after[1][0], pci->pme_after[1][1], ret);
	return ret;
}

/* Read only the expected conventional headers. The root PM entry
 * points at 0x50. Check its type and link before reading the control
 * halfword separately. Never follow a new pointer or read MSI addresses.
 */
static int shiba_pci_irq_sample(struct shiba_phy_io *regs, unsigned int bus,
				unsigned int pass)
{
	struct shiba_pci_probe *pci = regs->pci;
	u8 pos = bus ? 0x58 : 0x50;
	u32 *cap = &pci->irq_cap[bus];
	const struct {
		u8 where;
		u8 size;
		u32 expected;
	} fields[] = {
		{ PCI_COMMAND, 4, 0x00100000 },
		{ PCI_STATUS, 2, PCI_STATUS_CAP_LIST },
		{ PCI_CAPABILITY_LIST, 1, bus ? SHIBA_EP_PM_CAP : SHIBA_PM_CAP },
		{ bus ? SHIBA_EP_PM_CAP : SHIBA_PM_CAP, 2, bus ? 0x5801 : 0x5001 },
		{ pos, 4, 0 },
		{ pos, 2, 0 },
		{ pos + PCI_MSI_FLAGS, 2, 0 },
		{ 0x68, 2, 0xac09 },
		{ bus ? 0xac : SHIBA_EXP_CAP, 2, PCI_CAP_ID_EXP },
		{ PCI_COMMAND, 4, 0x00100000 },
	};
	unsigned int i;

	static_assert(PCI_MSIX_FLAGS == PCI_MSI_FLAGS);
	for (i = 0; i < ARRAY_SIZE(fields); i++) {
		u8 where = fields[i].where;
		u32 value, expected = fields[i].expected;
		int ret, check;

		if (!bus && where == 0x68)
			continue;
		ret = shiba_pci_load(&pci->bus[bus], where, fields[i].size, &value);
		check = shiba_cfg_check(regs, true, true);
		if (ret || check)
			return ret ?: check;
		if (where == pos && fields[i].size == 4) {
			u8 id = value & PCI_CAP_ID_MASK;

			if ((value >> 16) == 0xffff)
				return -ENODEV;
			if (bus && value != shiba_known_caps[1])
				return -EBUSY;
			if (!bus && (shiba_cap_next(value) != SHIBA_EXP_CAP ||
				     (id != PCI_CAP_ID_MSI && id != PCI_CAP_ID_MSIX))) {
				pr_err("PCI root unexpected cap 50=%08x\n", value);
				return -EBUSY;
			}
			if (pass && value != *cap)
				return -EAGAIN;
			*cap = value;
			continue;
		}
		if (where == pos)
			expected = *cap & 0xffff;
		if (where == pos + PCI_MSI_FLAGS)
			expected = *cap >> 16;
		if (value != expected)
			return -EAGAIN;
	}
	return 0;
}

static int shiba_pci_irq_caps(struct shiba_phy_io *regs)
{
	unsigned int pass, bus;
	int ret;

	for (pass = 0; pass < 2; pass++) {
		for (bus = 0; bus < ARRAY_SIZE(regs->pci->bus); bus++) {
			ret = shiba_pci_irq_sample(regs, bus, pass);
			if (ret)
				return ret;
		}
	}
	return 0;
}

/* Exercise Linux's presence and capability helpers without pci_device_add().
 * The private, zeroed function is used only by pci_device_is_present(),
 * which checks function zero with no wait for a retry indication.
 */
static int shiba_pci_discover(struct shiba_phy_io *regs, unsigned int n)
{
	static const u8 ids[] = {
		PCI_CAP_ID_PM, PCI_CAP_ID_MSI, PCI_CAP_ID_EXP, PCI_CAP_ID_MSIX,
	};
	struct shiba_pci_probe *pci = regs->pci;
	struct pci_bus *bus = &pci->bus[n];
	bool msix = (pci->irq_cap[n] & PCI_CAP_ID_MASK) == PCI_CAP_ID_MSIX;
	u8 pm = n ? SHIBA_EP_PM_CAP : SHIBA_PM_CAP;
	u8 irq = n ? 0x58 : 0x50;
	u8 exp = n ? 0xac : SHIBA_EXP_CAP;
	const u8 want[] = { pm, msix ? 0 : irq, exp, msix ? irq : 0 };
	const struct shiba_pci_field vendor = {
		PCI_VENDOR_ID, 4, n ? 0x444414e4 : 0xa5a5144d,
	};
	const struct shiba_pci_field path[] = {
		{ PCI_HEADER_TYPE, 1, n ? PCI_HEADER_TYPE_NORMAL : PCI_HEADER_TYPE_BRIDGE },
		{ PCI_STATUS, 2, PCI_STATUS_CAP_LIST },
		{ PCI_CAPABILITY_LIST, 1, pm },
		{ pm, 2, n ? 0x5801 : 0x5001 },
		{ irq, 2, pci->irq_cap[n] & 0xffff },
		{ n ? 0x68 : exp, 2, n ? 0xac09 : PCI_CAP_ID_EXP },
		{ exp, 2, PCI_CAP_ID_EXP },
	};
	struct shiba_pci_walk walk = { .bus = bus, .next = &vendor, .left = 1 };
	unsigned int i;
	bool present;
	int ret;

	static_assert(ARRAY_SIZE(ids) == ARRAY_SIZE(pci->found[0]));
	pci->presence.bus = bus;
	pci->presence.error_state = pci_channel_io_normal;
	pci->walk = &walk;
	present = pci_device_is_present(&pci->presence);
	pci->walk = NULL;
	ret = shiba_cfg_check(regs, true, true);
	if (ret || !present || walk.failed || walk.left)
		return ret ?: -ENODEV;

	for (i = 0; i < ARRAY_SIZE(ids); i++) {
		walk.next = path;
		walk.left = want[i] == pm ? 4 : want[i] == irq ? 5 : 6 + n;
		pci->walk = &walk;
		pci->found[n][i] = pci_bus_find_capability(bus, 0, ids[i]);
		pci->walk = NULL;
		ret = shiba_cfg_check(regs, true, true);
		if (ret || walk.failed || walk.left || pci->found[n][i] != want[i])
			return ret ?: -EIO;
	}
	return 0;
}

/* With PCI quirks enabled Linux checks for a mirrored vendor ID after
 * the first extended read. A failed alias check can still yield 4 KiB.
 * Require all three reads, including the second header, to succeed.
 */
static int shiba_pci_size(struct shiba_phy_io *regs, unsigned int n)
{
	struct shiba_pci_probe *pci = regs->pci;
	u32 header = n ? 0x13c10001 : pci->root_ext;
	const struct shiba_pci_field path[] = {
		{ PCI_CFG_SPACE_SIZE, 4, header },
		{ PCI_VENDOR_ID, 4, n ? 0x444414e4 : pci->root[1] },
		{ PCI_CFG_SPACE_SIZE, 4, header },
	};
	struct shiba_pci_walk walk = {
		.bus = &pci->bus[n], .next = path, .left = ARRAY_SIZE(path),
	};
	struct pci_dev *dev = &pci->presence;
	int size, ret;

	dev->bus = walk.bus;
	dev->pcie_cap = pci->found[n][2];
	pci->walk = &walk;
	size = pci_cfg_space_size(dev);
	pci->walk = NULL;
	ret = shiba_cfg_check(regs, true, true);
	if (ret || walk.failed || walk.left || size != PCI_CFG_SPACE_EXP_SIZE)
		return ret ?: -EIO;
	return 0;
}

/* Replay the measured header paths through the PCI core. A missing
 * capability must consume its entire list without any read failure.
 * The DSN header at 0x13c is followed by 0x150, skipping its payload.
 */
static int shiba_pci_extended(struct shiba_phy_io *regs, unsigned int n)
{
	static const struct shiba_pci_field root[] = {
		{ 0x100, 4, 0x14820001 }, { 0x148, 4, 0x16010019 },
		{ 0x160, 4, 0x1701001e }, { 0x170, 4, 0x00010025 },
	};
	static const struct shiba_pci_field ep[] = {
		{ 0x100, 4, 0x13c10001 }, { 0x13c, 4, 0x15010003 },
		{ 0x150, 4, 0x16010004 }, { 0x160, 4, 0x1b010002 },
		{ 0x1b0, 4, 0x22010018 }, { 0x220, 4, 0x24010015 },
		{ 0x240, 4, 0x3001001e }, { 0x300, 4, 0x00010019 },
	};
	static const u16 ids[] = {
		PCI_EXT_CAP_ID_L1SS, PCI_EXT_CAP_ID_REBAR, PCI_EXT_CAP_ID_DLF,
	};
	struct shiba_pci_probe *pci = regs->pci;
	struct pci_dev *dev = &pci->presence;
	const struct shiba_pci_field *path = n ? ep : root;
	unsigned int count = n ? ARRAY_SIZE(ep) : ARRAY_SIZE(root);
	struct shiba_pci_walk walk = { .bus = &pci->bus[n] };
	unsigned int i;

	dev->bus = walk.bus;
	dev->pcie_cap = pci->found[n][2];
	dev->cfg_size = PCI_CFG_SPACE_EXP_SIZE;
	for (i = 0; i < ARRAY_SIZE(ids); i++) {
		u16 want = 0, pos;
		int ret;

		walk.next = path;
		walk.left = 0;
		while (walk.left < count) {
			const struct shiba_pci_field *field = &path[walk.left++];

			if (PCI_EXT_CAP_ID(field->value) == ids[i]) {
				want = field->where;
				break;
			}
		}
		pci->walk = &walk;
		pos = pci_find_ext_capability(dev, ids[i]);
		pci->walk = NULL;
		ret = shiba_cfg_check(regs, true, true);
		if (ret || walk.failed || walk.left || pos != want)
			return ret ?: -EIO;
	}
	return 0;
}

/* Sample one endpoint capability dword twice. Check the route outside
 * the PCI lock after each read, before using any returned count.
 */
static int shiba_pci_vc_pair(struct shiba_phy_io *regs, u16 where, u32 *sample)
{
	struct shiba_pci_probe *pci = regs->pci;
	const struct shiba_pci_field field = { .where = where, .size = 4 };
	struct shiba_pci_walk walk = { .bus = &pci->bus[1], .vc_sample = true };
	unsigned int pass;

	for (pass = 0; pass < 2; pass++) {
		int ret, check;
		u32 value;

		walk.next = &field;
		walk.left = 1;
		pci->walk = &walk;
		ret = pci_bus_read_config_dword(walk.bus, 0, where, &value);
		pci->walk = NULL;
		check = shiba_cfg_check(regs, true, true);
		if (ret || check || walk.failed || walk.left)
			return check ?: -EIO;
		if (pass && *sample != value)
			return -EAGAIN;
		*sample = value;
	}
	return 0;
}

/* Match the reads used for save-buffer sizing only. Never follow table
 * offsets or access control and status fields.
 */
static int shiba_pci_vc(struct shiba_phy_io *regs)
{
	struct shiba_pci_probe *pci = regs->pci;
	unsigned int extra, low, i;
	int ret;

	ret = shiba_pci_vc_pair(regs, SHIBA_VC_BASE + PCI_VC_PORT_CAP1, &pci->vc_port[0]);
	if (ret)
		return ret;
	extra = FIELD_GET(PCI_VC_CAP1_EVCC, pci->vc_port[0]);
	low = FIELD_GET(PCI_VC_CAP1_LPEVCC, pci->vc_port[0]);
	if (low > extra || extra >= ARRAY_SIZE(pci->vc_res))
		return -EINVAL;
	if (low) {
		ret = shiba_pci_vc_pair(regs, SHIBA_VC_BASE + PCI_VC_PORT_CAP2,
					&pci->vc_port[1]);
		if (ret)
			return ret;
	}
	for (i = 0; i <= extra; i++) {
		u16 pos = SHIBA_VC_FIRST + i * PCI_CAP_VC_PER_VC_SIZEOF;

		ret = shiba_pci_vc_pair(regs, pos, &pci->vc_res[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static int shiba_pci_sizes(struct shiba_phy_io *regs)
{
	struct shiba_pci_probe *pci = regs->pci;
	u32 header, next;
	int ret;

	/* The DBI mapping already covers this offset. Accept an empty
	 * extended list or a valid first header. Never follow its link.
	 */
	header = readl(regs->bridge + PCI_CFG_SPACE_SIZE);
	ret = shiba_cfg_check(regs, true, true);
	if (ret)
		return ret;
	next = header >> 20;
	if (header == pci->root[1] || PCI_EXT_CAP_ID(header) == 0xffff ||
	    (header && (!PCI_EXT_CAP_ID(header) || !PCI_EXT_CAP_VER(header))) ||
	    (next && (next <= PCI_CFG_SPACE_SIZE || (next & 3)))) {
		pr_err("PCI root rejected 100=%08x\n", header);
		return -ENODEV;
	}
	pci->root_ext = header;
	ret = shiba_pci_size(regs, 0);
	return ret ?: shiba_pci_size(regs, 1);
}

/* Sample the words used by pci_enable_rrs_sv() without changing Root
 * Control. Bracket each pair with the two Command words, including
 * INTx Disable. Never include either adjacent Status register.
 */
static int shiba_pci_retry_controls(struct shiba_phy_io *regs)
{
	struct shiba_pci_probe *pci = regs->pci;
	const struct {
		u8 bus;
		u8 where;
		u16 *samples;
	} fields[] = {
		{ 0, PCI_COMMAND, NULL },
		{ 1, PCI_COMMAND, NULL },
		{ 0, SHIBA_EXP_CAP + PCI_EXP_RTCAP, pci->root_cap },
		{ 0, SHIBA_EXP_CAP + PCI_EXP_RTCTL, pci->root_ctl },
		{ 1, PCI_COMMAND, NULL },
		{ 0, PCI_COMMAND, NULL },
	};
	unsigned int pass, i;

	for (pass = 0; pass < ARRAY_SIZE(pci->root_ctl); pass++) {
		for (i = 0; i < ARRAY_SIZE(fields); i++) {
			struct pci_bus *bus = &pci->bus[fields[i].bus];
			u16 *samples = fields[i].samples;
			u16 value;
			int ret, check;

			ret = pci_bus_read_config_word(bus, 0, fields[i].where, &value);
			check = shiba_cfg_check(regs, true, true);
			if (ret || check)
				return check ?: -EIO;
			if (value == 0xffff)
				return -ENODEV;
			if (!samples) {
				if (value)
					return -EBUSY;
				continue;
			}
			if (pass && samples[0] != value)
				return -EAGAIN;
			samples[pass] = value;
		}
	}
	return 0;
}

/* Read the root port on the same link, without touching status halves
 * next to the Device Control and Link Control registers.
 */
static int shiba_pci_root(struct shiba_phy_io *regs)
{
	static const struct {
		u8 where;
		u8 size;
	} fields[] = {
		{ PCI_COMMAND, 4 }, { PCI_VENDOR_ID, 4 }, { PCI_CLASS_REVISION, 4 },
		{ PCI_HEADER_TYPE, 1 }, { PCI_CAPABILITY_LIST, 1 }, { SHIBA_EXP_CAP, 4 },
		{ SHIBA_EXP_CAP + PCI_EXP_DEVCAP, 4 }, { SHIBA_EXP_CAP + PCI_EXP_DEVCTL, 2 },
		{ SHIBA_EXP_CAP + PCI_EXP_LNKCAP, 4 }, { SHIBA_EXP_CAP + PCI_EXP_LNKCTL, 2 },
		{ SHIBA_EXP_CAP + PCI_EXP_DEVCAP2, 4 }, { SHIBA_EXP_CAP + PCI_EXP_DEVCTL2, 2 },
	};
	u32 *root = regs->pci->root;
	unsigned int n;

	static_assert(ARRAY_SIZE(fields) == ARRAY_SIZE(regs->pci->root));
	for (n = 0; n <= 2 * ARRAY_SIZE(fields); n++) {
		unsigned int i = n % ARRAY_SIZE(fields);
		int size = fields[i].size;
		u32 value;
		int ret;

		ret = shiba_pci_load(&regs->pci->bus[0], fields[i].where, size, &value);
		if (ret)
			return ret;
		ret = shiba_cfg_check(regs, true, true);
		if (ret)
			return ret;
		if (value == (~0U >> (32 - 8 * size)))
			return -ENODEV;
		if ((!i && value != 0x00100000) ||
		    (i == 1 && value != 0xa5a5144d) ||
		    (i == 2 && value != 1) || (i == 3 && value != PCI_HEADER_TYPE_BRIDGE) ||
		    (i == 4 && value != SHIBA_PM_CAP) || (i == 5 && value != 0x00420010) ||
		    (i == 9 && value != (SHIBA_CFG_LINK & 0xffff)))
			return -EBUSY;
		if (n >= ARRAY_SIZE(fields) && root[i] != value)
			return -EAGAIN;
		root[i] = value;
	}
	return shiba_pci_class_test(regs);
}

/* Compare the full header before following its link on pass two.
 * Use the raw pointer so a misaligned link cannot be rounded down.
 * Only accept a forward list rooted at the measured AER header.
 */
static int shiba_cfg_extcaps(struct shiba_phy_io *regs, struct shiba_train_trace *t)
{
	static const u32 ep_ext[] = {
		0x13c10001, 0x15010003, 0x16010004, 0x1b010002,
		0x22010018, 0x24010015, 0x3001001e, 0x00010019,
	};
	unsigned int pass;
	u32 word;
	int ret;

	if (!shiba_cfg_known(t))
		return -EBUSY;
	for (pass = 0; pass <= 2; pass++) {
		u32 pos = PCI_CFG_SPACE_SIZE, min_pos = pos;
		unsigned int i = 0;

		ret = shiba_cfg_word(regs, PCI_COMMAND, &word);
		if (ret)
			return ret;
		if (word != t->header[1])
			return -EBUSY;
		if (pass == 2)
			break;
		ret = shiba_cfg_word(regs, PCI_VENDOR_ID, &word);
		if (ret)
			return ret;
		if (word != t->header[0])
			return -ENODEV;
		while (pos) {
			if (pos < min_pos || pos >= PCI_CFG_SPACE_EXP_SIZE || (pos & 3))
				return -EINVAL;
			if (i == ARRAY_SIZE(t->extcaps))
				return -ELOOP;
			ret = shiba_cfg_word(regs, pos, &word);
			if (ret)
				return ret;
			if (regs->l1ss_test && (i >= ARRAY_SIZE(ep_ext) || word != ep_ext[i]))
				return -EBUSY;
			if (!i && word != 0x13c10001)
				return -EBUSY;
			if (!word || word == t->header[0] || PCI_EXT_CAP_ID(word) == 0xffff)
				return -ENODEV;
			if (pass && (i >= t->nr_extcaps || word != t->extcaps[i]))
				return -EAGAIN;
			t->extcaps[i++] = word;
			min_pos = pos + sizeof(word);
			if (PCI_EXT_CAP_ID(word) == PCI_EXT_CAP_ID_DSN)
				min_pos = pos + PCI_EXT_CAP_DSN_SIZEOF;
			pos = word >> 20;
		}
		if (pass && i != t->nr_extcaps)
			return -EAGAIN;
		t->nr_extcaps = i;
	}
	return 0;
}

/* Stay below the DesignWare port logic, even for a malformed next pointer. */
static int shiba_root_ext_word(struct shiba_phy_io *regs, u32 pos, u32 *word)
{
	int ret;

	if (pos < PCI_CFG_SPACE_SIZE || pos >= 0x700 || (pos & 3))
		return -EINVAL;
	*word = readl(regs->bridge + pos);
	ret = shiba_cfg_check(regs, true, true);
	if (ret)
		return ret;
	return *word == ~0U ? -ENODEV : 0;
}

static int shiba_root_extcaps(struct shiba_phy_io *regs, struct shiba_train_trace *t)
{
	unsigned int pass;

	for (pass = 0; pass < 2; pass++) {
		u32 pos = PCI_CFG_SPACE_SIZE, l1ss = 0;
		unsigned int i = 0;

		while (pos) {
			u32 word, next, size = sizeof(word);
			int ret;

			if (i == ARRAY_SIZE(t->root_ext))
				return -ELOOP;
			ret = shiba_root_ext_word(regs, pos, &word);
			if (ret)
				return ret;
			if ((!i && word != 0x14820001) || word == 0xa5a5144d ||
			    !PCI_EXT_CAP_VER(word) || !PCI_EXT_CAP_ID(word) ||
			    PCI_EXT_CAP_ID(word) == 0xffff)
				return -ENODEV;
			if (pass && (i >= t->nr_root_ext || word != t->root_ext[i]))
				return -EAGAIN;
			t->root_ext[i++] = word;
			if (PCI_EXT_CAP_ID(word) == PCI_EXT_CAP_ID_DSN)
				size = PCI_EXT_CAP_DSN_SIZEOF;
			if (PCI_EXT_CAP_ID(word) == PCI_EXT_CAP_ID_L1SS) {
				if (l1ss || PCI_EXT_CAP_VER(word) > 2 || pos > 0x6f0)
					return -EINVAL;
				l1ss = pos;
				size = PCI_L1SS_CTL2 + sizeof(word);
			}
			next = word >> 20;
			if (next && next < pos + size)
				return -EINVAL;
			pos = next;
		}
		if (pass && i != t->nr_root_ext)
			return -EAGAIN;
		t->nr_root_ext = i;
		t->root_l1ss = l1ss;
	}
	return 0;
}

/* The exact endpoint list above fixes its L1 PM Substates offset at 0x240. */
static int shiba_cfg_l1ss(struct shiba_phy_io *regs, struct shiba_train_trace *t)
{
	static const u32 offsets[] = { PCI_L1SS_CAP, PCI_L1SS_CTL1, PCI_L1SS_CTL2 };
	unsigned int pass, ep, i;
	u32 word;
	int ret;

	ret = shiba_root_extcaps(regs, t);
	if (ret)
		return ret;
	for (pass = 0; pass <= 2; pass++) {
		ret = shiba_cfg_word(regs, PCI_COMMAND, &word);
		if (ret)
			return ret;
		if (word != t->header[1])
			return -EBUSY;
		if (pass == 2)
			break;
		for (ep = 0; ep < 2; ep++) {
			u32 pos = ep ? 0x240 : t->root_l1ss;

			if (!pos)
				continue;
			for (i = 0; i < ARRAY_SIZE(offsets); i++) {
				u32 addr = pos + offsets[i];

				if (ep)
					ret = shiba_cfg_word(regs, addr, &word);
				else
					ret = shiba_root_ext_word(regs, addr, &word);
				if (ret)
					return ret;
				if (pass && word != t->l1ss[ep][i])
					return -EAGAIN;
				t->l1ss[ep][i] = word;
			}
		}
	}
	return 0;
}

/* The fixed capability chain places Link Control at 0xbc. */
#define SHIBA_EP_LINK	(0xac + PCI_EXP_LNKCTL)

static int shiba_rcb_check(struct shiba_phy_io *regs, struct shiba_train_trace *t)
{
	static const u32 caps[] = { 0x10008f82, 0x0046f813, 0x0009081f };
	static const u32 ctl[] = { 0x2c10, 0, 0 };
	int ret;

	if (!shiba_cfg_known(t) || memcmp(t->pcie_caps, caps, sizeof(caps)) ||
	    memcmp(t->pcie_ctl, ctl, sizeof(ctl)))
		return -EBUSY;
	ret = shiba_cfg_word(regs, SHIBA_EP_LINK, &t->rcb_link[1]);
	if (ret)
		return ret;
	if (t->rcb_link[0] != t->rcb_link[1])
		return -EAGAIN;
	return shiba_cfg_lane(regs, SHIBA_EP_LINK, false, 0);
}

/* shiba_cfg_check() requires 30110000 at the root port. Match its
 * 64-byte RCB even though this writes the existing value. Never write
 * the adjacent Link Status or retry a failed transaction.
 */
static int shiba_cfg_rcb(struct shiba_phy_io *regs, struct shiba_train_trace *t)
{
	int ret;

	if (regs->pci || !regs->inventory_test || !regs->caps_test || !regs->pcie_ctl_test)
		return -EINVAL;
	ret = shiba_rcb_check(regs, t);
	if (ret)
		return ret;
	writew(0, regs->cfg + SHIBA_EP_LINK);
	/* Recheck the live route before repeating both inventories. */
	ret = shiba_cfg_read(regs, t);
	if (!ret)
		ret = shiba_cfg_pcie_ctl(regs, t);
	if (ret)
		return ret;
	return shiba_rcb_check(regs, t);
}

/* Bracket each Command write with the exact Command and Status words.
 * shiba_cfg_check() also requires the root Command to remain zero.
 */
static int shiba_cfg_intx_sample(struct shiba_phy_io *regs, u16 command)
{
	u32 word;
	int ret;

	ret = shiba_cfg_lane(regs, PCI_STATUS, false, PCI_STATUS_CAP_LIST);
	if (!ret)
		ret = shiba_cfg_lane(regs, PCI_COMMAND, false, command);
	if (!ret)
		ret = shiba_cfg_word(regs, PCI_COMMAND, &word);
	if (ret)
		return ret;
	return word == ((PCI_STATUS_CAP_LIST << 16) | command) ? 0 : -EIO;
}

/* Match pci_intx_mask_broken() with an exact reset profile in L0.
 * Do not repeat CFG0 writes after a fault. The caller will close the
 * route and assert PERST even when a readback fails.
 */
static int shiba_cfg_intx(struct shiba_phy_io *regs, struct shiba_train_trace *t)
{
	static const u16 mask[] = { PCI_COMMAND_INTX_DISABLE, 0 };
	unsigned int i;
	int ret;

	if (regs->pci || regs->rcb_test || !regs->inventory_test ||
	    !regs->caps_test || !regs->pcie_ctl_test)
		return -EINVAL;
	ret = shiba_rcb_check(regs, t);
	if (!ret)
		ret = shiba_cfg_intx_sample(regs, 0);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(mask); i++) {
		writew(mask[i], regs->cfg + PCI_COMMAND);
		ret = shiba_cfg_check(regs, true, true);
		if (!ret)
			ret = shiba_cfg_intx_sample(regs, mask[i]);
		if (ret) {
			pr_err("CFG0 INTx writes=%u error=%d\n", i + 1, ret);
			return ret;
		}
	}
	return shiba_rcb_check(regs, t);
}

/* Check both Link Control and Status dwords with the expected root
 * clock bit at each step. No generic config path accepts this change.
 */
static int shiba_ccc_sample(struct shiba_phy_io *regs, bool root, bool ep)
{
	u32 link = regs->retrain_gen3 ? 0x10130000 : 0x10110000;
	u32 word;
	int ret;

	if (ep)
		link |= PCI_EXP_LNKCTL_CCC;
	ret = shiba_cfg_check_link(regs, true, true, root);
	if (ret)
		return ret;
	word = readl(regs->cfg + PCI_COMMAND);
	ret = shiba_cfg_check_link(regs, true, true, root);
	if (ret || word != (PCI_STATUS_CAP_LIST << 16))
		return ret ?: -EBUSY;
	word = readl(regs->cfg + SHIBA_EP_LINK);
	ret = shiba_cfg_check_link(regs, true, true, root);
	if (ret)
		return ret;
	if (word != link) {
		if (regs->retrain_test)
			pr_err("CFG0 retrain link=%08x expected=%08x\n", word, link);
		return -EIO;
	}
	return 0;
}

/* Only local registers are accessible until the link returns to L0.
 * A clear LT on the first read can also mean the request was dropped.
 * Require training or a new LBMS, then recheck after the same settling
 * interval as the initial route. Never acknowledge Link Status here.
 */
static int shiba_retrain(struct shiba_phy_io *regs, struct shiba_train_trace *t)
{
	void __iomem *root = regs->bridge + SHIBA_EXP_CAP + PCI_EXP_LNKCTL;
	u32 want = SHIBA_CFG_LINK | PCI_EXP_LNKCTL_CCC;
	u64 start = ktime_get_ns();
	u32 link = 0, state = 0;
	int ret;

	writew(PCI_EXP_LNKCTL_CCC | PCI_EXP_LNKCTL_RL, root);
	do {
		link = readl(root);
		state = readl(regs->elbi + SHIBA_RDLH_LINKUP);
		t->retrain_polls++;
		ret = shiba_release_active(regs, true);
		if (ret)
			break;
		ret = -EIO;
		if (state == ~0U || (link >> 16) == 0xffff ||
		    ((u16)link & ~PCI_EXP_LNKCTL_RL) != PCI_EXP_LNKCTL_CCC ||
		    readl(regs->elbi + SHIBA_APP_LTSSM_ENABLE) != 1 ||
		    (readl(regs->elbi + SHIBA_PM_DSTATE) & 3) ||
		    !shiba_bridge_matches(regs, SHIBA_CFG_BUSES, BIT(31), 0))
			break;
		if (link & (PCI_EXP_LNKSTA_LT << 16))
			t->retrain_lt = true;
		if (link & (PCI_EXP_LNKSTA_LBMS << 16)) {
			regs->retrain_lbms = true;
			want |= PCI_EXP_LNKSTA_LBMS << 16;
		}
		ret = -ETIMEDOUT;
		if (ktime_get_ns() - start >= SHIBA_TRAIN_NS)
			break;
		if ((t->retrain_lt || regs->retrain_lbms) && (state & 0x3f) == SHIBA_TRAIN_L0 &&
		    (link == want || link == (SHIBA_CFG_GEN3 | PCI_EXP_LNKCTL_CCC))) {
			regs->retrain_gen3 = link == (SHIBA_CFG_GEN3 | PCI_EXP_LNKCTL_CCC);
			usleep_range(100000, 101000);
			/* The caller revalidates the route before either CFG0 read. */
			return 0;
		}
		usleep_range(10, 20);
	} while (t->retrain_polls < SHIBA_TRAIN_POLLS);
	pr_err("DBI retrain error=%d polls=%u link=%08x state=%08x lt=%u lbms=%u\n",
	       ret, t->retrain_polls, link, state, t->retrain_lt, regs->retrain_lbms);
	return ret;
}

/* Mirror the endpoint-first order of pcie_aspm_configure_common_clock().
 * Check every pair. Only the separate retrain action requests training.
 */
static int shiba_cfg_common_clock(struct shiba_phy_io *regs, struct shiba_train_trace *t)
{
	void __iomem *root = regs->bridge + SHIBA_EXP_CAP + PCI_EXP_LNKCTL;
	void __iomem *ep = regs->cfg + SHIBA_EP_LINK;
	int ret;

	if (regs->pci || regs->rcb_test || regs->ep_intx_test ||
	    !regs->inventory_test || !regs->caps_test || !regs->pcie_ctl_test ||
	    t->rcb_link[0] != 0x10110000)
		return -EBUSY;
	ret = shiba_rcb_check(regs, t);
	if (ret)
		return ret;
	ret = shiba_ccc_sample(regs, false, false);
	if (ret)
		return ret;

	writew(PCI_EXP_LNKCTL_CCC, ep);
	ret = shiba_ccc_sample(regs, false, true);
	if (ret)
		return ret;
	writew(PCI_EXP_LNKCTL_CCC, root);
	ret = shiba_ccc_sample(regs, true, true);
	if (!ret && regs->retrain_test) {
		ret = shiba_retrain(regs, t);
		if (!ret)
			ret = shiba_ccc_sample(regs, true, true);
	}
	if (!ret) {
		writew(0, ep);
		ret = shiba_ccc_sample(regs, true, false);
	}
	if (!ret) {
		writew(0, root);
		ret = shiba_ccc_sample(regs, false, false);
	}
	/* No more endpoint accesses on failure. PERST resets the chip.
	 * Undo a confirmed local change only on a freshly checked route.
	 * Propagate the error even if the local restore succeeds.
	 */
	if (ret && !shiba_cfg_check_link(regs, true, true, true)) {
		writew(0, root);
		if (shiba_cfg_check(regs, true, true))
			pr_err("DBI common clock restore unconfirmed\n");
	}
	return ret;
}

#define SHIBA_BAR0_WIN		0x80
#define SHIBA_BAR0_RESET	0x18001000
#define SHIBA_CHIPCOMMON	0x18000000
#define SHIBA_NCI_EROM2		0x18007118U
#define SHIBA_NCI_OOBR		0x18006000U
#define SHIBA_NCI_EROM1		0x18007000U
#define SHIBA_NCI_ROUTER_CAP	0x17b5214bU
#define SHIBA_NCI_COUNT_MASK	0x1fU
#define SHIBA_SPROM_RESET	0x00080080

/*
 * Bracket each fixed CFG0 pair with command checks. For extended
 * configuration, compare the first dword against the device ID to
 * catch a mirrored header. Never follow an extended capability pointer.
 */
static int shiba_cfg_pair(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			  u32 *values)
{
	u32 offsets[] = { SHIBA_BAR0_WIN, 0x88 };
	unsigned int pass, i;
	u32 word;
	int ret;

	static_assert(ARRAY_SIZE(offsets) == ARRAY_SIZE(t->selector));
	static_assert(ARRAY_SIZE(offsets) == ARRAY_SIZE(t->rom));
	static_assert(ARRAY_SIZE(offsets) == ARRAY_SIZE(t->extcfg));
	if (regs->rom_test) {
		offsets[0] = PCI_ROM_ADDRESS;
		offsets[1] = PCI_INTERRUPT_LINE;
	} else if (regs->extcfg_test) {
		offsets[0] = PCI_VENDOR_ID;
		offsets[1] = PCI_CFG_SPACE_SIZE;
	}
	if (!shiba_cfg_known(t))
		return -EBUSY;
	for (pass = 0; pass <= 2; pass++) {
		ret = shiba_cfg_word(regs, PCI_COMMAND, &word);
		if (ret)
			return ret;
		if (word != t->header[1])
			return -EBUSY;
		if (pass == 2)
			break;
		for (i = 0; i < ARRAY_SIZE(offsets); i++) {
			ret = shiba_cfg_word(regs, offsets[i], &word);
			if (ret)
				return ret;
			if (regs->rom_test) {
				if (offsets[i] == PCI_ROM_ADDRESS && (word & ~PCI_ROM_ADDRESS_MASK))
					return -EBUSY;
				if (offsets[i] == PCI_INTERRUPT_LINE && ((word >> 8) & 0xff) > 4)
					return -EINVAL;
			}
			if (regs->extcfg_test) {
				if (offsets[i] == PCI_VENDOR_ID && word != t->header[0])
					return -ENODEV;
				if (offsets[i] == PCI_CFG_SPACE_SIZE && word == t->header[0])
					return -EBUSY;
			}
			if (pass && word != values[i])
				return -EAGAIN;
			values[i] = word;
		}
	}
	return 0;
}

/* A failed read can leave either page selected. Re-establish the route
 * and endpoint identity before considering another selector write.
 */
static int shiba_page_recheck(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			      u32 *values)
{
	u32 word;
	int ret = shiba_cfg_check(regs, true, true);

	if (ret)
		return ret;
	ret = shiba_cfg_word(regs, PCI_VENDOR_ID, &word);
	if (ret)
		return ret;
	if (word != t->header[0])
		return -ENODEV;
	return shiba_cfg_pair(regs, t, values);
}

static int shiba_cfg_assign(struct shiba_phy_io *regs, const struct shiba_train_trace *t);

/* Switch pages only while both commands and all BARs are clear.
 * Never overwrite an unfamiliar page.
 */
static int shiba_cfg_page(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			  u32 page)
{
	void __iomem *addr = regs->cfg + SHIBA_BAR0_WIN;
	u32 values[ARRAY_SIZE(t->selector)];
	int ret, undo, attempt;

	if (t->selector[0] != SHIBA_BAR0_RESET || t->selector[1] != SHIBA_SPROM_RESET)
		return -EBUSY;
	if (page != SHIBA_CHIPCOMMON) {
		if (page != SHIBA_NCI_OOBR && page != SHIBA_NCI_EROM1)
			return -EINVAL;
		if (page == SHIBA_NCI_EROM1 &&
		    (!regs->coreinfo_test || regs->oobr_cap != SHIBA_NCI_ROUTER_CAP))
			return -ENODEV;
		if (!regs->oobr_test || regs->chipid != 0x60034398 ||
		    regs->erom2 != SHIBA_NCI_EROM2)
			return -ENODEV;
		ret = shiba_page_recheck(regs, t, values);
		if (ret || memcmp(values, t->selector, sizeof(values)))
			return ret ?: -EBUSY;
	}
	regs->bar0_page = page;
	writel(page, addr);
	ret = shiba_cfg_pair(regs, t, values);
	if (!ret && (values[0] != page || values[1] != t->selector[1]))
		ret = -EIO;
	if (!ret && regs->chipid_test) {
		ret = shiba_cfg_assign(regs, t);
		if (regs->decode_pending)
			return ret ?: -EIO;
		if (!ret)
			ret = shiba_page_recheck(regs, t, values);
		if (!ret && (values[0] != page || values[1] != t->selector[1]))
			ret = -EIO;
	}

	for (attempt = 0; attempt < 2; attempt++) {
		if (ret) {
			undo = shiba_page_recheck(regs, t, values);
			if (undo)
				continue;
			if (values[1] != t->selector[1])
				break;
			if (values[0] == t->selector[0])
				return ret;
			if (values[0] != page)
				break;
		}
		writel(t->selector[0], addr);
		undo = shiba_cfg_pair(regs, t, values);
		if (!undo && !memcmp(values, t->selector, sizeof(values)))
			return ret;
		ret = ret ?: undo ?: -EIO;
	}
	pr_err("CFG0 page restore unconfirmed error=%d\n", ret);
	return ret;
}

/*
 * Follow __pci_size_rom() with ROM enable clear. The preceding pair
 * check ends with the command off. Restore even on a failed read,
 * then repeat both header checks before interpreting the response.
 */
static int shiba_cfg_rom_size(struct shiba_phy_io *regs, struct shiba_train_trace *t)
{
	void __iomem *addr = regs->cfg + PCI_ROM_ADDRESS;
	u32 restored[ARRAY_SIZE(t->rom)], mask, size;
	int ret;

	if (!regs->rom_test || t->rom[0] || t->rom[1] != 0x00000100)
		return -EBUSY;

	writel(PCI_ROM_ADDRESS_MASK, addr);
	mask = readl(addr);
	writel(t->rom[0], addr);

	ret = shiba_cfg_pair(regs, t, restored);
	if (ret || memcmp(restored, t->rom, sizeof(restored))) {
		pr_err("CFG0 ROM restore unconfirmed error=%d\n", ret ?: -EIO);
		return ret ?: -EIO;
	}

	/* Zero is also possible if the sizing write did not land. */
	size = 0U - mask;
	if ((mask & ~PCI_ROM_ADDRESS_MASK) || (size & (size - 1)))
		return -EINVAL;
	t->rom_mask = mask;
	return 0;
}

/* Keep the probe and restore adjacent, even on a failed mask read. As in
 * __pci_size_bars(), probe each dword separately, never the expansion ROM.
 */
static int shiba_cfg_bars(struct shiba_phy_io *regs, struct shiba_train_trace *t)
{
	unsigned int i;
	u32 word;
	int ret;

	if (!shiba_cfg_known(t))
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(t->masks); i++) {
		u32 offset = PCI_BASE_ADDRESS_0 + i * sizeof(u32);
		void __iomem *addr = regs->cfg + offset;
		u32 saved = t->header[4 + i], mask, size;

		ret = shiba_cfg_word(regs, offset, &word);
		if (ret || word != saved)
			return ret ?: -EBUSY;
		ret = shiba_cfg_word(regs, PCI_COMMAND, &word);
		if (ret || word != t->header[1])
			return ret ?: -EBUSY;

		writel(~0U, addr);
		mask = readl(addr);
		writel(saved, addr);
		ret = shiba_cfg_word(regs, offset, &word);
		if (ret || word != saved) {
			pr_err("CFG0 BAR restore offset=%02x word=%08x error=%d\n",
			       offset, word, ret);
			return ret ?: -EIO;
		}
		ret = shiba_cfg_word(regs, PCI_COMMAND, &word);
		if (ret || word != t->header[1])
			return ret ?: -EIO;

		/* A high word may legitimately read as all ones. Refuse
		 * unchanged probes, holes and apertures of 4 GiB or more.
		 */
		if (mask == saved)
			return -EIO;
		if (i & 1) {
			if (mask & (mask + 1))
				return -EINVAL;
		} else {
			size = 0U - (mask & ~0xfU);
			if ((mask & 0xf) != saved || !size || (size & (size - 1)))
				return -EINVAL;
		}
		t->masks[i] = mask;
	}

	/* Also catch a later write affecting the other half of a pair. */
	for (i = 0; i < ARRAY_SIZE(t->masks); i++) {
		ret = shiba_cfg_word(regs, PCI_BASE_ADDRESS_0 + i * sizeof(u32), &word);
		if (ret || word != t->header[4 + i])
			return ret ?: -EIO;
	}
	ret = shiba_cfg_word(regs, PCI_COMMAND, &word);
	if (ret || word != t->header[1])
		return ret ?: -EIO;
	return 0;
}

/* BAR0, BAR2 and BAR4 in the measured six MiB layout. Leave the high
 * words zero and preserve the low attributes.
 */
static const u32 shiba_bar_targets[] = { SHIBA_BAR0_BASE | 4, 0x60000004, 0x6050000c };

/* The first count pairs should be assigned. Only during undo may the
 * last low word already be idle if its write never landed. With a
 * live layout all BARs must match and idle refers to the command.
 * Revalidate the route even after a failed transaction. Read command
 * last so no BAR write follows a change to decoding or bus mastering.
 */
static int shiba_assign_check(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			      unsigned int count, bool *idle, struct shiba_route *layout)
{
	unsigned int i;
	u32 word;
	int ret = layout ? shiba_atu_check(regs, layout) : shiba_cfg_check(regs, true, true);

	if (ret)
		return ret;
	ret = shiba_cfg_readback(regs, PCI_VENDOR_ID, &word, layout);
	if (ret || word != t->header[0])
		return ret ?: -ENODEV;
	for (i = 0; i < 2 * ARRAY_SIZE(shiba_bar_targets); i++) {
		u32 saved = t->header[4 + i];
		u32 want = i % 2 || i >= 2 * count ? saved : shiba_bar_targets[i / 2];

		ret = shiba_cfg_readback(regs, PCI_BASE_ADDRESS_0 + i * sizeof(u32), &word, layout);
		if (ret)
			return ret;
		if (!layout && idle && i + 2 == 2 * count && word == saved)
			*idle = true;
		else if (word != want)
			return -EAGAIN;
	}
	ret = shiba_cfg_readback(regs, PCI_COMMAND, &word, layout);
	if (ret)
		return ret;
	if (layout && layout->endpoint_decode) {
		if (idle && word == t->header[1]) {
			*idle = true;
			return 0;
		}
		return word == (t->header[1] | PCI_COMMAND_MEMORY) ? 0 : -EBUSY;
	}
	return word == t->header[1] ? 0 : -EBUSY;
}

/* Resolve a possibly dropped bridge write before checking the whole
 * route. Never write back status or change any other command bit.
 */
static int shiba_decode_close_bridge(struct shiba_phy_io *regs, struct shiba_route *layout,
				     bool *idle)
{
	void __iomem *addr = regs->bridge + PCI_COMMAND;
	u32 command;
	int ret = shiba_release_active(regs, true);

	if (ret)
		return ret;
	command = readl(addr);
	if (command != 0x00100000 && command != (0x00100000 | PCI_COMMAND_MEMORY))
		return -EBUSY;
	regs->bridge_decode = command & PCI_COMMAND_MEMORY;
	ret = shiba_atu_check(regs, layout);
	if (ret)
		return ret;
	*idle = !regs->bridge_decode;
	if (!*idle)
		writew(0, addr);
	regs->bridge_decode = false;
	return shiba_atu_check(regs, layout);
}

/* Check the page and both commands between adjacent BAR0 reads.
 * Each configuration read checks the route including the bridge.
 */
static int shiba_bar0_check(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			    struct shiba_route *layout)
{
	static const u32 offsets[] = { SHIBA_BAR0_WIN, 0x88, PCI_COMMAND };
	const u32 expected[] = {
		regs->bar0_page, SHIBA_SPROM_RESET, t->header[1] | PCI_COMMAND_MEMORY
	};
	unsigned int i;
	u32 word;
	int ret;

	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		ret = shiba_cfg_readback(regs, offsets[i], &word, layout);
		if (ret || word != expected[i])
			return ret ?: -EIO;
	}
	return 0;
}

/* NCI EROM1 starts at the page boundary and contains two words per
 * non-OOBR core. Check the EROM2 pointer twice but never use it as
 * an address. Exclude the known ChipCommon and PCIe pages.
 */
static int shiba_erom_pointer(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			      struct shiba_route *layout)
{
	unsigned int pass;
	int ret;

	if (regs->chipid != 0x60034398)
		return -ENODEV;
	for (pass = 0; pass < 2; pass++) {
		u32 word = readl(regs->bar0 + SHIBA_EROM_PTR);

		ret = shiba_atu_check(regs, layout);
		if (!ret)
			ret = shiba_bar0_check(regs, t, layout);
		if (ret)
			return ret;
		if (word < 0x18002000 || word >= 0x19000000 || !(word & 0xfff) || (word & 7)) {
			pr_err("BAR0 unexpected EROM2 pointer=%08x\n", word);
			return -ENODEV;
		}
		if (pass && regs->erom2 != word)
			return -EAGAIN;
		regs->erom2 = word;
	}
	return 0;
}

/* Offset zero on the NCI out-of-band router is its capability word.
 * Read only that word, never index another register using its count.
 */
static int shiba_oobr_read(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			   struct shiba_route *layout)
{
	unsigned int pass;
	int ret;

	for (pass = 0; pass < 2; pass++) {
		u32 word = readl(regs->bar0);

		ret = shiba_atu_check(regs, layout);
		if (!ret)
			ret = shiba_bar0_check(regs, t, layout);
		if (ret)
			return ret;
		if (word == ~0U || !(word & SHIBA_NCI_COUNT_MASK))
			return -ENODEV;
		if (pass && word != regs->oobr_cap)
			return -EAGAIN;
		regs->oobr_cap = word;
	}
	return 0;
}

/*
 * The last PCIE2 slave interface has two regions. The second starts at
 * 0x8000000000000000 and has a 64-bit inclusive limit. Only allow all
 * ones in that limit after matching the four preceding words twice.
 */
static bool shiba_erom2_limit(const struct shiba_phy_io *regs, u32 offset)
{
	const u32 *desc = &regs->erom2_words[(0x164 - SHIBA_EROM2_START) / sizeof(u32)];

	if (!regs->erom2_test || (offset != 0x174 && offset != 0x178))
		return false;

	return desc[0] == 0x610001c0 && desc[1] == 0x08000013 &&
	       desc[2] == 0x00000020 && desc[3] == 0x80000000 &&
	       (offset == 0x174 || desc[4] == ~0U);
}

static u32 shiba_erom2_start(const struct shiba_phy_io *regs)
{
	return regs->erom2_cores_test ? SHIBA_EROM2_END : SHIBA_EROM2_START;
}

static unsigned int shiba_erom2_count(const struct shiba_phy_io *regs)
{
	return regs->erom2_cores_test ? SHIBA_EROM2_CORES_WORDS : SHIBA_EROM2_WORDS;
}

static int shiba_nci_sample(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			    struct shiba_route *layout, u32 offset, u32 *sample, bool compare)
{
	u32 word = readl(regs->bar0 + offset);
	int ret;

	ret = shiba_atu_check(regs, layout);
	if (!ret)
		ret = shiba_bar0_check(regs, t, layout);
	if (ret)
		return ret;
	if (word == ~0U && !shiba_erom2_limit(regs, offset)) {
		if ((regs->erom2_test || regs->erom2_cores_test) &&
		    offset >= shiba_erom2_start(regs) &&
		    offset < shiba_erom2_start(regs) + 4 * shiba_erom2_count(regs)) {
			regs->erom2_rejected = offset;
			regs->erom2_compare = compare;
		}
		return -ENODEV;
	}
	if (compare && word != *sample)
		return -EAGAIN;
	*sample = word;
	return 0;
}

/*
 * Sample each CoreInfo and InterfaceConfig pair twice before advancing.
 * Stop at the end of the measured table, regardless of descriptor values.
 */
static int shiba_coreinfo_pair(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			       struct shiba_route *layout, unsigned int entry)
{
	u32 *pair = regs->coreinfo[entry];
	u32 base = regs->oobr_cores_test ? SHIBA_OOBR_OFFSET(entry) :
					   entry * sizeof(*regs->coreinfo);
	unsigned int pass, i;
	int ret;

	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < ARRAY_SIZE(regs->coreinfo[entry]); i++) {
			u32 offset = base + i * sizeof(u32);

			ret = shiba_nci_sample(regs, t, layout, offset, &pair[i], pass);
			if (ret)
				return ret;
		}
		if (!pair[0] && !pair[1])
			return -ENODEV;
	}
	return 0;
}

/*
 * Each interval has fixed bounds independent of any device value.
 * Neither node pointers nor slave address descriptors are followed.
 */
static int shiba_erom2_read(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			    struct shiba_route *layout)
{
	unsigned int i, pass;
	int ret;

	if (SHIBA_EROM2_WORDS != 89 || SHIBA_EROM2_CORES_WORDS != 112 ||
	    SHIBA_NCI_EROM2 - SHIBA_NCI_EROM1 != SHIBA_EROM2_START ||
	    (regs->coreinfo[0][1] & 0xfff) != SHIBA_EROM2_END ||
	    shiba_erom2_count(regs) > ARRAY_SIZE(regs->erom2_words))
		return -ENODEV;

	for (i = 0; i < shiba_erom2_count(regs); i++) {
		u32 offset = shiba_erom2_start(regs) + i * sizeof(u32);
		u32 *sample = &regs->erom2_words[i];

		/*
		 * The last interface has no following CoreInfo boundary.
		 * Only read its first address word for a matched BP0 slave
		 * of EROM1 entry 0x110 with one region. Accept the terminal
		 * zero distance or the usual two-word distance from 0x434.
		 * Never load a fourth word, even for an extended address.
		 */
		if (offset == SHIBA_EROM2_LAST_IFACE + 8 &&
		    sample[-1] != 0x08000110 && sample[-1] != 0x28000110)
			return -ENODEV;

		for (pass = 0; pass < 2; pass++) {
			ret = shiba_nci_sample(regs, t, layout, offset, sample, pass);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static int shiba_coreinfo_read(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			       struct shiba_route *layout)
{
	unsigned int i;
	int ret;

	ret = shiba_coreinfo_pair(regs, t, layout, 0);
	if (ret || !(regs->erom1_test || regs->erom2_test))
		return ret;

	/* The known DAP entry must be present before the first new load. */
	if (regs->coreinfo[0][0] != 0x65 || regs->coreinfo[0][1] != 0x227c ||
	    sizeof(regs->coreinfo) != SHIBA_NCI_EROM2 - SHIBA_NCI_EROM1)
		return -ENODEV;
	if (regs->erom2_test)
		return shiba_erom2_read(regs, t, layout);
	for (i = 1; i < ARRAY_SIZE(regs->coreinfo); i++) {
		ret = shiba_coreinfo_pair(regs, t, layout, i);
		if (ret)
			return ret;
	}
	if (regs->erom2_cores_test) {
		const u32 *last = regs->coreinfo[SHIBA_EROM1_ENTRIES - 1];

		/* The last EROM1 pair must still advertise one interface at 0x430. */
		if (last[0] != 0x1820043b || last[1] != (0x1000 | SHIBA_EROM2_LAST_IFACE))
			return -ENODEV;
		return shiba_erom2_read(regs, t, layout);
	}
	return 0;
}

/*
 * BCM4398 router descriptors start at 0x100 + 0x40. Skip all other
 * registers in each 0x80-byte block, including the DMP controls.
 */
static int shiba_oobr_cores_read(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
				 struct shiba_route *layout)
{
	unsigned int i;
	int ret;

	if (regs->oobr_cap != SHIBA_NCI_ROUTER_CAP ||
	    (SHIBA_NCI_ROUTER_CAP & SHIBA_NCI_COUNT_MASK) != SHIBA_OOBR_ENTRIES ||
	    ARRAY_SIZE(regs->coreinfo) < SHIBA_OOBR_ENTRIES)
		return -ENODEV;

	for (i = 0; i < SHIBA_OOBR_ENTRIES; i++) {
		ret = shiba_coreinfo_pair(regs, t, layout, i);
		if (ret)
			return ret;
	}
	return 0;
}

/* Never retry a BAR0 read on failure. */
static int shiba_bar0_read(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			     struct shiba_route *layout)
{
	int ret;

	if (!regs->bar0 || !regs->decode_pending || !regs->bridge_decode ||
	    !layout->endpoint_decode)
		return -EINVAL;
	ret = shiba_bar0_check(regs, t, layout);
	if (ret)
		return ret;
	if (regs->bar0_page == SHIBA_NCI_EROM1)
		return shiba_coreinfo_read(regs, t, layout);
	if (regs->bar0_page == SHIBA_NCI_OOBR) {
		ret = shiba_oobr_read(regs, t, layout);
		if (ret || !regs->oobr_cores_test)
			return ret;
		return shiba_oobr_cores_read(regs, t, layout);
	}
	regs->chipid = readl(regs->bar0);
	ret = shiba_atu_check(regs, layout);
	if (!ret)
		ret = shiba_bar0_check(regs, t, layout);
	if (ret)
		return ret;
	/* Chip number in bits 15:0 and silicon revision in bits 19:16. */
	if ((regs->chipid & 0xfffff) != 0x34398) {
		pr_err("BAR0 unexpected chipid=%08x\n", regs->chipid);
		return -ENODEV;
	}
	return regs->erom_test ? shiba_erom_pointer(regs, t, layout) : 0;
}

/* Enable the endpoint first. Close the bridge before touching the
 * endpoint command again.
 */
static int shiba_decode_cycle(struct shiba_phy_io *regs, const struct shiba_train_trace *t,
			      struct shiba_route *layout)
{
	unsigned int count = ARRAY_SIZE(shiba_bar_targets);
	void __iomem *addr = regs->cfg + PCI_COMMAND;
	int ret, undo, attempt;
	bool idle;

	if (!t || !regs->layout_test || layout->windows[0][1] != BIT(31))
		return -EINVAL;

	/* The caller just verified the ID, BARs and clear commands. */
	regs->decode_pending = true;
	writew(PCI_COMMAND_MEMORY, addr);
	layout->endpoint_decode = true;
	ret = shiba_assign_check(regs, t, count, NULL, layout);
	if (!ret) {
		writew(PCI_COMMAND_MEMORY, regs->bridge + PCI_COMMAND);
		regs->bridge_decode = true;
		ret = shiba_assign_check(regs, t, count, NULL, layout);
		if (!ret && regs->chipid_test)
			ret = shiba_bar0_read(regs, t, layout);

		for (attempt = 0; attempt < 2; attempt++) {
			idle = false;
			undo = shiba_decode_close_bridge(regs, layout, &idle);
			if (idle)
				ret = ret ?: -EAGAIN;
			if (!undo)
				break;
			ret = ret ?: undo;
		}
		if (undo)
			goto failed;
	}

	for (attempt = 0; attempt < 2; attempt++) {
		idle = false;
		layout->endpoint_decode = true;
		undo = shiba_assign_check(regs, t, count, &idle, layout);
		if (!undo) {
			if (idle)
				ret = ret ?: -EAGAIN;
			else
				writew(0, addr);
			layout->endpoint_decode = false;
			undo = shiba_assign_check(regs, t, count, NULL, layout);
		}
		if (!undo) {
			regs->decode_pending = false;
			return ret;
		}
		ret = ret ?: undo;
	}

failed:
	/* Still cancel translation. Leave the memory addresses alone. */
	regs->bridge_decode = false;
	pr_err("CFG0 decode restore unconfirmed error=%d\n", undo);
	return ret;
}

static int shiba_cfg_assign(struct shiba_phy_io *regs, const struct shiba_train_trace *t)
{
	void __iomem *base = regs->cfg + PCI_BASE_ADDRESS_0;
	unsigned int count = 0;
	int ret;

	static_assert(2 * ARRAY_SIZE(shiba_bar_targets) == ARRAY_SIZE(t->masks));
	if (!shiba_cfg_known(t))
		return -EBUSY;
	ret = shiba_assign_check(regs, t, 0, NULL, NULL);
	while (!ret && count < ARRAY_SIZE(shiba_bar_targets)) {
		void __iomem *addr = base + 2 * count * sizeof(u32);

		writel(shiba_bar_targets[count], addr);
		count++;
		ret = shiba_assign_check(regs, t, count, NULL, NULL);
	}
	if (!ret && regs->layout_test)
		ret = shiba_bridge_window(regs, t);
	if (regs->decode_pending)
		return ret;

	/* Include the last attempted write. A retry can restore the state
	 * but must never turn a fault into a successful report.
	 */
	while (count) {
		unsigned int i = 2 * (count - 1);
		void __iomem *addr = base + i * sizeof(u32);
		int attempt, undo;

		for (attempt = 0; attempt < 2; attempt++) {
			bool idle = false;

			undo = shiba_assign_check(regs, t, count, &idle, NULL);
			if (!undo) {
				if (!idle)
					writel(t->header[4 + i], addr);
				else if (regs->match_test && !ret)
					ret = -EAGAIN;
				undo = shiba_assign_check(regs, t, count - 1, NULL, NULL);
			}
			if (!undo)
				break;
			ret = ret ?: undo;
		}
		if (undo) {
			pr_err("CFG0 BAR%u undo unconfirmed error=%d\n", i, undo);
			return ret;
		}
		count--;
	}
	return ret;
}

/* Called only with the complete resource tree in place. Compare each
 * reservation with the fixed target used for guarded write and readback.
 * Finish restoring the BARs before releasing any claim or stopping PCI.
 */
static int shiba_match_bars(struct shiba_phy_io *regs, struct pci_dev *dev)
{
	struct shiba_train_trace *t;
	struct resource *window = dev->bus->resource[1];
	unsigned int i;
	int ret;

	if (!regs || !regs->claim_test || !regs->live_scan_test)
		return -EINVAL;
	if (regs->owned_chipid_test && (!regs->owned_decode_test || regs->erom_test ||
					regs->rom_test || regs->extcfg_test))
		return -EINVAL;
	if (regs->owned_decode_test && (!regs->owned_layout_test ||
					regs->chipid_test || regs->bar0))
		return -EINVAL;
	if (!regs->match_test)
		return regs->owned_layout_test ? -EINVAL : 0;
	t = regs->match_trace;
	if (!t || regs->assign_test || regs->layout_test || regs->decode_test ||
	    regs->decode_pending || regs->bridge_decode)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(shiba_bar_targets); i++) {
		struct resource *r = pci_resource_n(dev, 2 * i);
		u32 target = shiba_bar_targets[i];

		if (r->child || r->parent != window ||
		    r->start != (target & PCI_BASE_ADDRESS_MEM_MASK) ||
		    t->header[4 + 2 * i] != (target & ~PCI_BASE_ADDRESS_MEM_MASK) ||
		    t->header[5 + 2 * i])
			return -EIO;
	}
	if (!regs->owned_layout_test)
		return shiba_cfg_assign(regs, t);

	/* Require the full identity range used by the bridge and ATU1. */
	if (!window || window->parent != &shiba_aperture ||
	    window->flags != (IORESOURCE_MEM | IORESOURCE_WINDOW) ||
	    window->start != 0x60000000 || window->end != 0x605fffff)
		return -EIO;

	/* Check the live BARs and selector before opening a private mapping.
	 * No separate region request here. The full tree is already held.
	 */
	if (regs->owned_chipid_test) {
		if (!shiba_cfg_known(t))
			return -EBUSY;
		ret = shiba_assign_check(regs, t, 0, NULL, NULL);
		if (!ret)
			ret = shiba_cfg_pair(regs, t, t->selector);
		if (ret)
			return ret;
		if (t->selector[0] != SHIBA_BAR0_RESET || t->selector[1] != SHIBA_SPROM_RESET)
			return -EBUSY;
		regs->bar0 = ioremap(pci_resource_start(dev, 0), sizeof(u32));
		if (!regs->bar0)
			return -ENOMEM;
	}

	regs->layout_test = true;
	regs->decode_test = regs->owned_decode_test;
	if (regs->owned_chipid_test) {
		/* The page helper owns assignment, decoding and reverse cleanup. */
		regs->chipid_test = true;
		ret = shiba_cfg_page(regs, t, SHIBA_CHIPCOMMON);
		regs->chipid_test = false;
		iounmap(regs->bar0);
		regs->bar0 = NULL;
		if (!ret && regs->chipid != 0x60034398)
			ret = -ENODEV;
	} else {
		ret = shiba_cfg_assign(regs, t);
	}
	regs->decode_test = false;
	regs->layout_test = false;
	return ret;
}

/* BCM4398 uses the Broadcom prefix for short core IDs. */
static u32 shiba_nci_id(u32 core)
{
	u32 id = core & 0xfff;

	return id < 0xff ? id | 0x800 : id;
}

static void shiba_cfg_report(const struct shiba_phy_io *regs, const struct shiba_train_trace *t)
{
	const u32 *header = t->header;
	unsigned int i, reads = regs->inventory_test ? 24 : 8;
	u32 pos;

	if (!regs->header_test) {
		pr_info("CFG0 01:00.0 id=%08x reads=1 restored=1\n", header[0]);
		return;
	}
	pr_info("CFG0 01:00.0 id=%08x cmdstat=%08x classrev=%08x misc=%08x passes=2 reads=%u restored=1\n",
		header[0], header[1], header[2], header[3], reads + 2 * t->nr_caps);
	if (regs->inventory_test)
		pr_info("CFG0 bars=%08x/%08x/%08x/%08x/%08x/%08x subsys=%08x cap=%08x\n",
			header[4], header[5], header[6], header[7],
			header[8], header[9], header[10], header[11]);
	if (!regs->caps_test)
		return;
	pos = header[11];
	for (i = 0; i < t->nr_caps; i++) {
		pr_info("CFG0 cap offset=%02x word=%08x\n", pos, t->caps[i]);
		pos = shiba_cap_next(t->caps[i]);
	}
	if (regs->rom_test)
		pr_info("CFG0 rom 30=%08x 3c=%08x passes=2 reads=7 writes=0 cmd=0\n",
			t->rom[0], t->rom[1]);
	if (regs->rom_size_test)
		pr_info("CFG0 rom-size 30=%08x mask=%08x restored=%08x reads=8 writes=2 cmd=0\n",
			t->rom[0], t->rom_mask, t->rom[0]);
	if (regs->extcfg_test)
		pr_info("CFG0 extcfg 00=%08x 100=%08x passes=2 reads=7 writes=0 cmd=0\n",
			t->extcfg[0], t->extcfg[1]);
	if (regs->pcie_ctl_test) {
		pr_info("CFG0 pcie-ctl 06=0010 3d=01 3c=00 passes=2 reads=27 writes=0 cmd=0\n");
		pr_info("CFG0 pcie b0=%08x b4=%04x b8=%08x bc=%04x d0=%08x d4=%04x\n",
			t->pcie_caps[0], t->pcie_ctl[0], t->pcie_caps[1], t->pcie_ctl[1],
			t->pcie_caps[2], t->pcie_ctl[2]);
	}
	if (regs->rcb_test)
		pr_info("CFG0 RCB bc=%08x/%08x width=16 writes=1 repeat=59 cmd=0\n",
			t->rcb_link[0], t->rcb_link[1]);
	if (regs->ep_intx_test)
		pr_info("CFG0 INTx 04=0000/0400/0000 06=0010 width=16 reads=13 writes=2 root=0 restored=1\n");
	if (regs->retrain_test)
		pr_info("CFG0 retrain request=0060 polls=%u lt=%u lbms=%u link=%08x width=16 writes=5 restored=1 cmd=0\n",
			t->retrain_polls, t->retrain_lt, regs->retrain_lbms,
			shiba_cfg_root_link(regs));
	else if (regs->common_clock_test)
		pr_info("CFG0 clock bc=0000/0040/0040/0000/0000 80=0000/0000/0040/0040/0000 width=16 writes=4 retrain=0 cmd=0\n");
	if (regs->extcaps_test) {
		pr_info("CFG0 extcaps 00=%08x count=%u passes=2 reads=%u writes=0 cmd=0\n",
			header[0], t->nr_extcaps, 5 + 2 * t->nr_extcaps);
		pos = PCI_CFG_SPACE_SIZE;
		for (i = 0; i < t->nr_extcaps; i++) {
			pr_info("CFG0 ext offset=%03x word=%08x\n", pos, t->extcaps[i]);
			pos = PCI_EXT_CAP_NEXT(t->extcaps[i]);
		}
	}
	if (regs->l1ss_test) {
		pr_info("DBI extcaps count=%u passes=2 reads=%u writes=0 cmd=0\n",
			t->nr_root_ext, 2 * t->nr_root_ext);
		pos = PCI_CFG_SPACE_SIZE;
		for (i = 0; i < t->nr_root_ext; i++) {
			pr_info("DBI ext offset=%03x word=%08x\n", pos, t->root_ext[i]);
			pos = PCI_EXT_CAP_NEXT(t->root_ext[i]);
		}
		if (!t->root_l1ss)
			pr_info("L1SS root absent\n");
		for (i = !t->root_l1ss; i < 2; i++)
			pr_info("L1SS %s offset=%03x cap=%08x ctl1=%08x ctl2=%08x passes=2\n",
				i ? "ep" : "root", i ? 0x240 : t->root_l1ss,
				t->l1ss[i][0], t->l1ss[i][1], t->l1ss[i][2]);
	}
	if (regs->pci) {
		const u32 *root = regs->pci->root;
		const u32 (*pmcsr)[2] = regs->pci->pmcsr;

		pr_info("PCI read 00:00.0 id=%08x classrev=%08x type=%02x cap=%02x 70=%08x root=53 ep=69 writes=0 cmd=0\n",
			root[1], root[2], root[3], root[4], root[5]);
		pr_info("PCI root 74=%08x 78=%04x 7c=%08x 80=%04x 94=%08x 98=%04x\n",
			root[6], root[7], root[8], root[9], root[10], root[11]);
		pr_info("PCI class view=%08x lanes=7 passes=2 3e=%04x raw-after=%08x\n",
			regs->pci->class_rev, regs->pci->bridge_control, regs->pci->raw_after);
		pr_info("PCI PMCSR 44=%04x/%04x 4c=%04x/%04x width=16 passes=2 writes=0 cmd=0\n",
			pmcsr[0][0], pmcsr[0][1], pmcsr[1][0], pmcsr[1][1]);
		if (regs->pme_test) {
			const u32 (*after)[2] = regs->pci->pme_after;

			pr_info("CFG0 PME 44=%04x/%04x 4c=%04x/%04x width=16 reads=20 writes=2 cmd=0 restored=1\n",
				after[0][0], after[0][1], after[1][0], after[1][1]);
		} else {
			const u32 *irq = regs->pci->irq_cap;
			const u8 *rc = regs->pci->found[0], *ep = regs->pci->found[1];

			pr_info("PCI IRQ root 40=5001 50=%08x 52=%04x 70=0010 reads=18 passes=2 writes=0 cmd=0\n",
				irq[0], irq[0] >> 16);
			pr_info("PCI IRQ ep 48=5801 58=%08x 5a=%04x 68=ac09 ac=0010 reads=20 passes=2 writes=0 cmd=0\n",
				irq[1], irq[1] >> 16);
			pr_info("PCI core present=1/1 pm=%02x/%02x msi=%02x/%02x pcie=%02x/%02x msix=%02x/%02x reads=22/24 writes=0\n",
				rc[0], ep[0], rc[1], ep[1], rc[2], ep[2], rc[3], ep[3]);
			pr_info("PCI size root100=%08x ep100=13c10001 bytes=4096/4096 reads=4/3 writes=0\n",
				regs->pci->root_ext);
			pr_info("PCI retry 8c=%04x/%04x 8e=%04x/%04x cmd=0/0 width=16 reads=8/4 passes=2 writes=0\n",
				regs->pci->root_ctl[0], regs->pci->root_ctl[1],
				regs->pci->root_cap[0], regs->pci->root_cap[1]);
			if (regs->pci_ext_test)
				pr_info("PCI ext aspm=off l1ss=160/240 rebar=000/220 dlf=170/000 reads=11/21 writes=0\n");
			if (regs->pci_vc_test) {
				const u32 *vc = regs->pci->vc_res;
				const u32 *port = regs->pci->vc_port;

				pr_info("PCI VC 164=%08x 168=%08x count=%u caps=%08x/%08x/%08x/%08x/%08x passes=2 writes=0\n",
					port[0], port[1], (port[0] & PCI_VC_CAP1_EVCC) + 1,
					vc[0], vc[1], vc[2], vc[3], vc[4]);
			}
		}
	}
	if (regs->selector_test)
		pr_info("CFG0 selector 80=%08x 88=%08x passes=2 reads=7 writes=0 cmd=0\n",
			t->selector[0], t->selector[1]);
	if (regs->page_test)
		pr_info("CFG0 page 80=%08x/%08x/%08x 88=%08x reads=14 writes=2 cmd=0 restored=1\n",
			t->selector[0], SHIBA_CHIPCOMMON, t->selector[0], t->selector[1]);
	if (regs->bars_test)
		pr_info("CFG0 masks=%08x/%08x/%08x/%08x/%08x/%08x reads=37 writes=12 restored=6\n",
			t->masks[0], t->masks[1], t->masks[2],
			t->masks[3], t->masks[4], t->masks[5]);
	if (regs->assign_test)
		pr_info("CFG0 assigned=%08x/%08x/%08x upper=0 reads=%u writes=6 restored=6\n",
			shiba_bar_targets[0], shiba_bar_targets[1], shiba_bar_targets[2],
			regs->decode_test ? 120 : regs->layout_test ? 88 : 80);
	if (regs->layout_test)
		pr_info("CFG0 layout=60506000 atu1=60000000/605fffff/60000000 enable=0/1/0 cmd=0/0 restored=1\n");
	if (regs->decode_test)
		pr_info("CFG0 decode ep=0/2/2/2/0 bridge=0/0/2/0/0 width=16 writes=4 restored=1\n");
	if (regs->chipid_test)
		pr_info("BAR0 chipid=%08x addr=%08x reads=1 writes=0 cfg_checks=14\n",
			regs->chipid, SHIBA_BAR0_BASE);
	if (regs->erom_test)
		pr_info("BAR0 erom2=%08x addr=%08x reads=2 writes=0 cfg_checks=6 stable=1\n",
			regs->erom2, SHIBA_BAR0_BASE + SHIBA_EROM_PTR);
	if (regs->oobr_test) {
		u32 count = regs->oobr_cap & SHIBA_NCI_COUNT_MASK;

		/* NCI EROM1 has two 32-bit words per non-router core. */
		pr_info("CFG0 router 80=%08x/%08x/%08x reads=30 writes=2 layout=2 restored=1\n",
			t->selector[0], SHIBA_NCI_OOBR, t->selector[0]);
		pr_info("BAR0 oobr=%08x cores=%u total=%u reads=2 writes=0 cfg_checks=9 stable=1\n",
			regs->oobr_cap, count, count + (SHIBA_NCI_EROM2 & 0xfff) / 8);
	}
	if (regs->oobr_cores_test) {
		for (i = 0; i < SHIBA_OOBR_ENTRIES; i++) {
			u32 core = regs->coreinfo[i][0], iface = regs->coreinfo[i][1];

			pr_info("BAR0 coreinfo=%08x iface=%08x id=%03x rev=%u interfaces=%u router=%03x\n",
				core, iface, shiba_nci_id(core), (core >> 12) & 0xff,
				(iface >> 12) & 0xf, SHIBA_OOBR_OFFSET(i));
		}
		/* The capability report accounts for the first nine checks. */
		pr_info("BAR0 router entries=%u last=%03x reads=%u writes=0 cfg_checks=%u stable=1\n",
			SHIBA_OOBR_ENTRIES, SHIBA_OOBR_LAST, 4 * SHIBA_OOBR_ENTRIES,
			12 * SHIBA_OOBR_ENTRIES);
	}
	if (regs->coreinfo_test) {
		u32 core = regs->coreinfo[0][0], iface = regs->coreinfo[0][1];

		pr_info("CFG0 erom1 80=%08x/%08x/%08x reads=30 writes=2 layout=3 restored=1\n",
			t->selector[0], SHIBA_NCI_EROM1, t->selector[0]);
		pr_info("BAR0 coreinfo=%08x iface=%08x id=%03x rev=%u interfaces=%u reads=4 writes=0 cfg_checks=15 stable=1\n",
			core, iface, shiba_nci_id(core), (core >> 12) & 0xff, (iface >> 12) & 0xf);
	}
	if (regs->erom1_test) {
		for (i = 1; i < ARRAY_SIZE(regs->coreinfo); i++) {
			u32 core = regs->coreinfo[i][0], iface = regs->coreinfo[i][1];
			u32 offset = i * sizeof(regs->coreinfo[0]);

			pr_info("BAR0 coreinfo=%08x iface=%08x id=%03x rev=%u interfaces=%u offset=%03x\n",
				core, iface, shiba_nci_id(core), (core >> 12) & 0xff,
				(iface >> 12) & 0xf, offset);
		}
		pr_info("BAR0 erom1 entries=%u last=%03x reads=%u writes=0 cfg_checks=%u stable=1\n",
			SHIBA_EROM1_ENTRIES, (u32)(sizeof(regs->coreinfo) - sizeof(u32)),
			4 * SHIBA_EROM1_ENTRIES, 3 * (1 + 4 * SHIBA_EROM1_ENTRIES));
	}
	if (regs->erom2_test || regs->erom2_cores_test) {
		unsigned int count = shiba_erom2_count(regs);
		u32 start = shiba_erom2_start(regs);

		for (i = 0; i + 3 < count; i += 4) {
			const u32 *words = &regs->erom2_words[i];

			pr_info("BAR0 iface-data %03x=%08x/%08x/%08x/%08x\n",
				start + 4 * i, words[0], words[1], words[2], words[3]);
		}
		if (i < count)
			pr_info("BAR0 iface-data %03x=%08x\n", start + 4 * i,
				regs->erom2_words[i]);
		pr_info("BAR0 interfaces words=%u last=%03x reads=%u writes=0 cfg_checks=%u stable=1\n",
			count, start + 4 * (count - 1), 2 * count,
			6 * count);
	}
}

static bool shiba_direct_config(const struct shiba_phy_io *regs)
{
	return regs && regs->live_config_test;
}

static void __iomem *shiba_config_base(struct shiba_phy_io *regs, bool child)
{
	return child ? regs->cfg : regs->bridge;
}

/* Calls under the PCI config lock cannot use sleeping GPIO or PMU
 * helpers. Command and Bridge Control are checked against the exact
 * setup step by shiba_config_sample(), including during rollback.
 */
static bool shiba_config_route(struct shiba_phy_io *regs)
{
	unsigned int i;

	if (!regs->owned_chipid_test || regs->decode_pending || regs->bridge_decode ||
	    readl(regs->elbi + SHIBA_APP_LTSSM_ENABLE) != 1 ||
	    (readl(regs->elbi + SHIBA_PM_DSTATE) & 3) ||
	    readl(regs->elbi + SHIBA_APP_XFER_PENDING) != 1 ||
	    readl(regs->bridge + 0x8bc) ||
	    readl(regs->bridge + PCI_CACHE_LINE_SIZE) != 0x00010000 ||
	    readl(regs->bridge + PCI_PRIMARY_BUS) != SHIBA_CFG_BUSES ||
	    readl(regs->bridge + PCI_MEMORY_BASE) ||
	    readl(regs->outbound + 0x204) ||
	    readl(regs->outbound + SHIBA_ATU_LAST_CTRL))
		return false;
	for (i = 0; i < ARRAY_SIZE(shiba_cfg_live); i++)
		if (readl(regs->outbound + 4 * i) != shiba_cfg_live[i])
			return false;
	return readl(regs->bridge + SHIBA_EXP_CAP + PCI_EXP_LNKCTL) == SHIBA_CFG_LINK &&
	       (readl(regs->elbi + SHIBA_RDLH_LINKUP) & 0x3f) == SHIBA_TRAIN_L0;
}

static int shiba_ep_read_word(void *ctx, u32 offset, u32 *value)
{
	return shiba_cfg_word(ctx, offset, value);
}

/* Both scan modes require a stable pair of configuration images. */
static int shiba_scan_capture(struct shiba_phy_io *regs)
{
	int ret;

	ret = shiba_cfg_check(regs, true, true);
	if (!ret)
		ret = shiba_root_capture(regs->bridge, SHIBA_CFG_BUSES);
	if (!ret)
		ret = shiba_cfg_check(regs, true, true);
	if (!ret)
		ret = shiba_ep_snapshot(regs, shiba_ep_read_word);
	return ret;
}

/* PCI config callbacks can run under the raw config lock. Only read
 * MMIO here. Check GPIO and PMU state outside the PCI core instead.
 */
static bool shiba_live_route(struct shiba_phy_io *regs)
{
	unsigned int i;

	if (readl(regs->elbi + SHIBA_APP_LTSSM_ENABLE) != 1 ||
	    (readl(regs->elbi + SHIBA_PM_DSTATE) & 3) ||
	    readl(regs->elbi + SHIBA_APP_XFER_PENDING) != 1 ||
	    !shiba_bridge_matches(regs, SHIBA_CFG_BUSES, BIT(31), 0))
		return false;
	for (i = 0; i < ARRAY_SIZE(shiba_cfg_live); i++)
		if (readl(regs->outbound + 4 * i) != shiba_cfg_live[i])
			return false;
	return readl(regs->bridge + SHIBA_EXP_CAP + PCI_EXP_LNKCTL) == SHIBA_CFG_LINK &&
	       (readl(regs->elbi + SHIBA_RDLH_LINKUP) & 0x3f) == SHIBA_TRAIN_L0;
}

static int shiba_live_read(struct shiba_phy_io *regs, bool child, u32 offset, u32 *value)
{
	void __iomem *base = child ? regs->cfg : regs->bridge;

	if (!shiba_live_route(regs))
		return -EBUSY;
	*value = readl(base + offset);
	return shiba_live_route(regs) ? 0 : -EIO;
}

static int shiba_live_scan(struct shiba_phy_io *regs)
{
	int ret, check;

	ret = shiba_cfg_check(regs, true, true);
	if (ret)
		return ret;
	ret = shiba_scan_locked(regs, regs->claim_test);
	check = shiba_cfg_check(regs, true, true);
	return ret ?: check;
}

static int shiba_cfg_access(struct shiba_phy_io *regs, struct shiba_train_trace *t,
			    bool keep_route)
{
	unsigned int count = 0;
	int ret, restore;

	if (!regs->cfg || t->route.link != SHIBA_CFG_LINK ||
	    memcmp(t->route.atu, shiba_cfg_idle, sizeof(shiba_cfg_idle)))
		return -EBUSY;
	ret = shiba_cfg_check(regs, false, false);
	if (ret)
		return ret;

	writel(SHIBA_CFG_BUSES, regs->bridge + PCI_PRIMARY_BUS);
	if (readl(regs->bridge + PCI_PRIMARY_BUS) != SHIBA_CFG_BUSES) {
		ret = -EIO;
		goto out;
	}
	while (count < ARRAY_SIZE(shiba_cfg_order)) {
		u32 i = shiba_cfg_order[count];
		void __iomem *addr = regs->outbound + i * sizeof(u32);

		if (i == 1)
			ret = shiba_cfg_check(regs, true, false);
		else
			ret = shiba_cfg_guard(regs, true, false, 0);
		if (ret)
			goto out;
		count++;
		writel(shiba_cfg_live[i], addr);
		if (readl(addr) != shiba_cfg_live[i]) {
			ret = -EIO;
			goto out;
		}
	}
	ret = shiba_cfg_read(regs, t);
	if (!ret && regs->rom_test)
		ret = shiba_cfg_pair(regs, t, t->rom);
	if (!ret && regs->rom_size_test)
		ret = shiba_cfg_rom_size(regs, t);
	if (!ret && regs->extcfg_test)
		ret = shiba_cfg_pair(regs, t, t->extcfg);
	if (!ret && regs->extcaps_test)
		ret = shiba_cfg_extcaps(regs, t);
	if (!ret && regs->l1ss_test)
		ret = shiba_cfg_l1ss(regs, t);
	if (!ret && regs->pcie_ctl_test)
		ret = shiba_cfg_pcie_ctl(regs, t);
	if (keep_route) {
		if (!ret)
			ret = shiba_cfg_check(regs, true, true);
		if (!ret)
			return 0;
		goto out;
	}
	if (!ret && regs->rcb_test)
		ret = shiba_cfg_rcb(regs, t);
	if (!ret && regs->ep_intx_test)
		ret = shiba_cfg_intx(regs, t);
	if (!ret && regs->common_clock_test)
		ret = shiba_cfg_common_clock(regs, t);
	if (!ret && regs->pci)
		ret = shiba_pci_root(regs);
	if (!ret && regs->pci)
		ret = shiba_pci_pmcsr(regs);
	if (!ret && regs->pci && !regs->pme_test)
		ret = shiba_pci_irq_caps(regs);
	if (!ret && regs->pci && !regs->pme_test)
		ret = shiba_pci_discover(regs, 0);
	if (!ret && regs->pci && !regs->pme_test)
		ret = shiba_pci_discover(regs, 1);
	if (!ret && regs->pci && !regs->pme_test)
		ret = shiba_pci_sizes(regs);
	if (!ret && regs->pci && !regs->pme_test)
		ret = shiba_pci_retry_controls(regs);
	if (!ret && regs->ep_scan_test)
		ret = shiba_scan_capture(regs);
	if (!ret && regs->live_scan_test) {
		if (regs->match_test)
			regs->match_trace = t;
		ret = shiba_live_scan(regs);
		regs->match_trace = NULL;
	}
	if (!ret && regs->pci_ext_test)
		ret = shiba_pci_extended(regs, 0);
	if (!ret && regs->pci_ext_test)
		ret = shiba_pci_extended(regs, 1);
	if (!ret && regs->pci_vc_test)
		ret = shiba_pci_vc(regs);
	if (!ret && regs->pme_test)
		ret = shiba_cfg_pme(regs);
	if (!ret && regs->selector_test)
		ret = shiba_cfg_pair(regs, t, t->selector);
	/* Fully undo each layout before selecting the next fixed page. */
	if (!ret && regs->page_test)
		ret = shiba_cfg_page(regs, t, SHIBA_CHIPCOMMON);
	if (!ret && regs->oobr_test)
		ret = shiba_cfg_page(regs, t, SHIBA_NCI_OOBR);
	if (!ret && regs->coreinfo_test)
		ret = shiba_cfg_page(regs, t, SHIBA_NCI_EROM1);
	if (!ret && regs->bars_test)
		ret = shiba_cfg_bars(regs, t);
	if (!ret && regs->assign_test && !regs->chipid_test)
		ret = shiba_cfg_assign(regs, t);
out:
	restore = shiba_cfg_restore(regs, shiba_cfg_order, count);
	if (restore)
		regs->uncertain = true;
	if (regs->erom2_rejected && !restore) {
		u32 offset = regs->erom2_rejected;
		unsigned int n = (offset - shiba_erom2_start(regs)) / sizeof(u32);
		const u32 *end = regs->erom2_words + n;

		/* Only already matched words, zero filled on the left. */
		pr_err("BAR0 iface all-ones offset=%03x pass=%u prior=%08x/%08x/%08x/%08x\n",
		       offset, 1U + regs->erom2_compare, n >= 4 ? end[-4] : 0,
		       n >= 3 ? end[-3] : 0, n >= 2 ? end[-2] : 0, n ? end[-1] : 0);
	}
	if (ret || restore)
		pr_err("CFG0 writes=%u error=%d restore=%d\n", count, ret, restore);
	return ret ?: restore;
}

/* A bounded observation. A timeout is a separate result from reaching L0.
 * Keep the first sixteen distinct consecutive states in arrival order.
 */
static int shiba_train_once(struct shiba_phy_io *regs, struct shiba_train_trace *t)
{
	u64 start = ktime_get_ns();
	int ret;

	t->started = true;
	writel(1, regs->elbi + SHIBA_APP_LTSSM_ENABLE);
	while (t->polls < SHIBA_TRAIN_POLLS) {
		u32 link;

		ret = shiba_release_active(regs, true);
		if (ret)
			return ret;
		if (readl(regs->elbi + SHIBA_APP_LTSSM_ENABLE) != 1 ||
		    (readl(regs->elbi + SHIBA_PM_DSTATE) & 3))
			return -EIO;
		if (ktime_get_ns() - start >= SHIBA_TRAIN_NS)
			return t->polls && !regs->route_test ? 0 : -ETIMEDOUT;
		link = readl(regs->elbi + SHIBA_RDLH_LINKUP);
		if (link == ~0U)
			return -EIO;
		link &= 0x3f;
		if (!t->polls || link != t->last) {
			u32 n = t->changes++;

			if (n < sizeof(t->path))
				t->path[n / 4] |= link << (24 - 8 * (n % 4));
		}
		t->last = link;
		t->polls++;
		if (link == SHIBA_TRAIN_L0 || t->polls == SHIBA_TRAIN_POLLS)
			break;
		usleep_range(10, 12);
	}
	if (!regs->route_test)
		return 0;
	if (t->last != SHIBA_TRAIN_L0)
		return -ETIMEDOUT;
	return shiba_route_sample(regs, &t->route);
}

/* PERST was driven low even if the enable readback or a poll failed. */
static int shiba_train_stop(struct shiba_phy_io *regs, struct shiba_train_trace *t)
{
	int quiet = 0, ret = shiba_release_active(regs, false);

	if (ret)
		return ret;
	writel(0, regs->elbi + SHIBA_APP_LTSSM_ENABLE);
	while (t->stop_checks < 100) {
		u32 dstate, link, state;

		ret = shiba_release_active(regs, false);
		if (ret)
			return ret;
		if (readl(regs->elbi + SHIBA_APP_LTSSM_ENABLE))
			return -EIO;
		dstate = readl(regs->elbi + SHIBA_PM_DSTATE);
		link = readl(regs->elbi + SHIBA_RDLH_LINKUP);
		if (dstate == ~0U || link == ~0U)
			return -EIO;
		/* Save the observed pair without another access on the error path. */
		state = ((dstate & 3) << 8) | (link & 0x3f);
		if (!t->stop_checks)
			t->stop_first = state;
		else if (state != t->stop_last)
			t->stop_transitions++;
		t->stop_last = state;
		if (!state)
			t->stop_quiet++;
		t->stop_checks++;
		if ((dstate & 3) || (link & 0x3f))
			quiet = 0;
		else if (++quiet == 2)
			return 0;
		usleep_range(10, 20);
	}
	/*
	 * After L0, Shiba can park in Pre-Detect.Quiet with PERST asserted
	 * and LTSSM disabled. Require the entire D0 trace to match and keep
	 * checking this exact state before every setup restore.
	 */
	if (t->last == SHIBA_TRAIN_L0 && t->stop_first == SHIBA_PRE_DETECT_QUIET &&
	    !t->stop_transitions)
		return 0;
	return -ETIMEDOUT;
}

/* Only the low two and six bits describe D-state and LTSSM respectively. */
static int shiba_link_state_read(struct shiba_phy_io *regs, u32 *words, bool verify)
{
	u32 dstate = readl(regs->elbi + SHIBA_PM_DSTATE);
	u32 link = readl(regs->elbi + SHIBA_RDLH_LINKUP);

	if (dstate == ~0U || link == ~0U)
		return -EIO;
	dstate &= 0x3;
	link &= 0x3f;
	/* Outside the poll window training must be off. */
	if (link == SHIBA_TRAIN_L0 || (regs->train_test && (dstate || link != regs->stopped_state)))
		return -EBUSY;
	if (verify && (dstate != words[SHIBA_STATE_D] || link != words[SHIBA_STATE_LTSSM]))
		return -EAGAIN;
	words[SHIBA_STATE_D] = dstate;
	words[SHIBA_STATE_LTSSM] = link;
	return 0;
}

/* The caller has checked the pins, active PMU word and disabled LTSSM. */
static int shiba_release_pair(struct shiba_phy_io *regs, bool high, u32 *words)
{
	unsigned int pass, i;
	int ret;

	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < ARRAY_SIZE(shiba_release_offsets); i++) {
			u32 value = readl(regs->elbi + shiba_release_offsets[i]);

			if (value == ~0U)
				return -EIO;
			if (pass && value != words[i])
				return -EAGAIN;
			words[i] = value;
		}
		if (regs->state_test && !regs->state_error)
			regs->state_error = shiba_link_state_read(regs, words, pass);
		if (regs->train_stopped && regs->state_error)
			return regs->state_error;
		if (!pass)
			usleep_range(10, 20);
		ret = shiba_release_check(regs, high);
		if (ret)
			return ret;
	}
	/* Rollback needs the setup pair result independent of the status reads. */
	return 0;
}

static void shiba_release_report(const char *phase, const u32 *words, bool state)
{
	if (state)
		pr_info("ELBI %s 03bc=%08x 03a0=%08x 0074=%08x 03a8=%08x 0474=%08x samples=2 02e8=%x 02c8=%02x\n",
			phase, words[0], words[1], words[2], words[3], words[4],
			words[SHIBA_STATE_D], words[SHIBA_STATE_LTSSM]);
	else
		pr_info("ELBI %s 03bc=%08x 03a0=%08x 0074=%08x 03a8=%08x 0474=%08x samples=2\n",
			phase, words[0], words[1], words[2], words[3], words[4]);
}

/* Zuma channel 1. Request hardware L1 exit and master NAK control. */
#define SHIBA_MODE_EXIT		BIT(0)
#define SHIBA_MODE_TARGET	(SHIBA_MODE_EXIT | BIT(4))
#define SHIBA_LINKDOWN_MANUAL	BIT(1)
#define SHIBA_QCH_IDLE		0x577

static bool shiba_setup_matches(const u32 *words, u32 mode, u32 linkdown, u32 pending)
{
	return words[0] == mode && words[1] == linkdown && words[2] == pending &&
	       words[3] == SHIBA_QCH_IDLE && !words[4];
}

static bool shiba_mode_matches(const u32 *words, u32 mode)
{
	return shiba_setup_matches(words, mode, 0, 0);
}

static bool shiba_manual_matches(const u32 *words, u32 pending)
{
	return shiba_setup_matches(words, SHIBA_MODE_EXIT, SHIBA_LINKDOWN_MANUAL, pending);
}

static bool shiba_qch_selected(const u32 *words, u32 mnak)
{
	return words[0] == SHIBA_MODE_EXIT && words[1] == SHIBA_LINKDOWN_MANUAL &&
	       words[2] == 1 && !words[3] && words[4] == mnak;
}

static bool shiba_pending_state(const u32 *words)
{
	return shiba_manual_matches(words, 1) || shiba_manual_matches(words, 0) ||
	       shiba_mode_matches(words, SHIBA_MODE_EXIT) || shiba_mode_matches(words, 0);
}

/* Report only fully guarded pairs. Never read hardware on this error path. */
static void shiba_mode_failure(const char *phase, int status, const u32 *words)
{
	if (status == -ENODATA)
		pr_err("ELBI mode %s not sampled\n", phase);
	else if (status)
		pr_err("ELBI mode %s pair error=%d\n", phase, status);
	else
		pr_err("ELBI mode %s 03bc=%08x 03a0=%08x 0074=%08x 03a8=%08x 0474=%08x samples=2\n",
		       phase, words[0], words[1], words[2], words[3], words[4]);
}

/* With PERST low, only clear a request on an otherwise unchanged controller. */
static int shiba_mnak_restore(struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t)
{
	int ret;

	ret = shiba_release_pair(regs, false, t->link_mreset);
	t->mreset_status = ret;
	if (ret)
		return ret;
	if (shiba_qch_selected(t->link_mreset, 1)) {
		t->mnak_clear = true;
		writel(0, regs->elbi + SHIBA_MSTR_PEND_SEL_NAK);
	} else if (!shiba_qch_selected(t->link_mreset, 0) &&
		   !shiba_pending_state(t->link_mreset)) {
		return -EBUSY;
	}
	return 0;
}

/* Only restore the measured Q-channel fields while the other words match. */
static int shiba_qch_restore(struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t)
{
	int ret;

	if (t->mnak_attempted) {
		ret = shiba_mnak_restore(regs, t);
		if (ret)
			return ret;
	}

	ret = shiba_release_pair(regs, false, t->link_qreset);
	t->qreset_status = ret;
	if (ret)
		return ret;
	/* Master NAK must be clear and the preceding four words must agree. */
	if (t->mnak_attempted &&
	    (t->link_qreset[4] || memcmp(t->link_qreset, t->link_mreset, 4 * sizeof(u32))))
		return -EIO;
	if (shiba_qch_selected(t->link_qreset, 0)) {
		t->qch_restore = true;
		writel(SHIBA_QCH_IDLE, regs->elbi + SHIBA_QCH_SEL);
	} else if (!shiba_pending_state(t->link_qreset)) {
		return -EBUSY;
	}
	return 0;
}

/* Recheck under PERST even if the first read after the request failed. */
static int shiba_pending_restore(struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t)
{
	int ret;

	if (t->qch_attempted) {
		ret = shiba_qch_restore(regs, t);
		if (ret)
			return ret;
	}

	ret = shiba_release_pair(regs, false, t->link_held);
	t->held_status = ret;
	if (ret)
		return ret;
	if (t->qch_attempted &&
	    !shiba_setup_matches(t->link_held, t->link_qreset[0], t->link_qreset[1],
				 t->link_qreset[2]))
		return -EIO;
	if (!shiba_pending_state(t->link_held))
		return -EBUSY;
	if (shiba_manual_matches(t->link_held, 1)) {
		t->pending_clear = true;
		writel(0, regs->elbi + SHIBA_APP_XFER_PENDING);
	}
	return 0;
}

/* PERST is confirmed low. Undo the selector before touching L1 mode. */
static int shiba_linkdown_restore(struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t)
{
	int ret;

	if (t->pending_attempted) {
		ret = shiba_pending_restore(regs, t);
		if (ret)
			return ret;
	}

	ret = shiba_release_pair(regs, false, t->link_reset);
	t->reset_status = ret;
	if (ret)
		return ret;
	if (t->pending_attempted &&
	    !shiba_setup_matches(t->link_reset, t->link_held[0], t->link_held[1], 0))
		return -EIO;
	if (shiba_manual_matches(t->link_reset, 0)) {
		t->linkdown_clear = true;
		writel(0, regs->elbi + SHIBA_LINKDOWN_RST_CTRL_SEL);
	} else if (!shiba_mode_matches(t->link_reset, SHIBA_MODE_EXIT) &&
		   !shiba_mode_matches(t->link_reset, 0)) {
		return -EBUSY;
	}
	return 0;
}

/* PERST is confirmed low. Only clear our own change on a known controller. */
static int shiba_mode_restore(struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t)
{
	u32 expected = SHIBA_MODE_TARGET;
	int ret;

	if (t->linkdown_attempted) {
		ret = shiba_linkdown_restore(regs, t);
		if (ret)
			return ret;
	}

	/*
	 * Shiba can read back only the exit bit after requesting both.
	 * Clear that value only if a complete pair already showed it
	 * with PERST high. Never infer it from an incomplete sample.
	 */
	if (!t->changed_status && shiba_mode_matches(t->link_changed, SHIBA_MODE_EXIT))
		expected = SHIBA_MODE_EXIT;

	ret = shiba_release_pair(regs, false, t->link_low);
	t->low_status = ret;
	if (ret)
		return ret;
	if (t->linkdown_attempted && !shiba_mode_matches(t->link_low, t->link_reset[0]))
		return -EIO;
	if (shiba_mode_matches(t->link_low, expected)) {
		t->mode_clear = true;
		writel(0, regs->elbi + SHIBA_EXIT_MODE);
	} else if (!shiba_mode_matches(t->link_low, 0)) {
		return -EBUSY;
	}

	ret = shiba_release_pair(regs, false, t->link_restored);
	t->restored_status = ret;
	if (ret)
		return ret;
	return shiba_mode_matches(t->link_restored, 0) ? 0 : -EIO;
}

static int shiba_linkdown_select(struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t)
{
	int ret;

	/* Only extend the L1 mode transition measured on channel 1. */
	if (!shiba_mode_matches(t->link_changed, SHIBA_MODE_EXIT))
		return -EBUSY;
	t->linkdown_attempted = true;
	t->reset_status = -ENODATA;
	writel(SHIBA_LINKDOWN_MANUAL, regs->elbi + SHIBA_LINKDOWN_RST_CTRL_SEL);
	ret = shiba_release_pair(regs, true, t->link_selected);
	t->selected_status = ret;
	if (ret)
		return ret;
	return shiba_manual_matches(t->link_selected, 0) ? 0 : -EIO;
}

/* The selector pair still shows the measured mode and no pending request. */
static int shiba_pending_request(struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t)
{
	int ret;

	t->pending_attempted = true;
	t->held_status = -ENODATA;
	writel(1, regs->elbi + SHIBA_APP_XFER_PENDING);
	ret = shiba_release_pair(regs, true, t->link_pending);
	t->pending_status = ret;
	if (ret)
		return ret;
	return shiba_manual_matches(t->link_pending, 1) ? 0 : -EIO;
}

/* On this IP the PMU, APB and AXI fields occupy bits 11:0. The verified
 * starting word is exactly 0x577, so clearing those fields leaves zero.
 */
static int shiba_qch_select(struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t)
{
	int ret;

	if (!shiba_manual_matches(t->link_pending, 1))
		return -EBUSY;
	t->qch_attempted = true;
	t->qreset_status = -ENODATA;
	writel(0, regs->elbi + SHIBA_QCH_SEL);
	ret = shiba_release_pair(regs, true, t->link_qch);
	t->qch_status = ret;
	if (ret)
		return ret;
	return shiba_qch_selected(t->link_qch, 0) ? 0 : -EIO;
}

/* Enable NAK for a pending AXI request only after the Q-channel pair. */
static int shiba_mnak_select(struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t)
{
	int ret;

	if (!shiba_qch_selected(t->link_qch, 0))
		return -EBUSY;
	t->mnak_attempted = true;
	t->mreset_status = -ENODATA;
	writel(1, regs->elbi + SHIBA_MSTR_PEND_SEL_NAK);
	ret = shiba_release_pair(regs, true, t->link_mnak);
	t->mnak_status = ret;
	if (ret)
		return ret;
	return shiba_qch_selected(t->link_mnak, 1) ? 0 : -EIO;
}

static int shiba_release_cycle_start(struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t,
				     bool *pending)
{
	int ret;

	if (!regs->clkreq || !regs->retain_test || regs->retained != BIT(10))
		return -EINVAL;
	regs->ltssm_checks = 0;
	ret = shiba_release_check(regs, false);
	if (!ret)
		ret = shiba_release_pair(regs, false, t->link_before);
	if (ret || regs->state_error)
		return ret ?: regs->state_error;

	if (regs->mode_test && !shiba_mode_matches(t->link_before, 0))
		return -EBUSY;
	if (regs->train_test) {
		ret = shiba_train_ready(regs, false, &t->train.route);
		if (ret)
			return ret;
	}

	/* An error from the high request does not prove the pin stayed low. */
	*pending = true;
	ret = gpiod_set_raw_value_cansleep(regs->perst, 1);
	if (!ret)
		ret = shiba_release_check(regs, true);
	if (!ret) {
		usleep_range(15000, 17000);
		ret = shiba_release_check(regs, true);
		if (!ret)
			ret = shiba_release_pair(regs, true, t->link_high);
	}
	if (!ret && !regs->state_error && regs->mode_test) {
		if (!shiba_mode_matches(t->link_high, 0)) {
			ret = -EBUSY;
		} else {
			t->mode_attempted = true;
			t->low_status = -ENODATA;
			t->restored_status = -ENODATA;
			writel(SHIBA_MODE_TARGET, regs->elbi + SHIBA_EXIT_MODE);
			ret = shiba_release_pair(regs, true, t->link_changed);
			t->changed_status = ret;
			if (!ret && !shiba_mode_matches(t->link_changed, SHIBA_MODE_TARGET) &&
			    !shiba_mode_matches(t->link_changed, SHIBA_MODE_EXIT))
				ret = -EIO;
			if (!ret && !regs->state_error && regs->linkdown_test) {
				ret = shiba_linkdown_select(regs, t);
				if (!ret && !regs->state_error && regs->pending_test)
					ret = shiba_pending_request(regs, t);
				if (!ret && !regs->state_error && regs->qch_test)
					ret = shiba_qch_select(regs, t);
				if (!ret && !regs->state_error && regs->mnak_test)
					ret = shiba_mnak_select(regs, t);
				if (!ret && !regs->state_error && regs->train_test) {
					ret = shiba_train_ready(regs, true, &t->train.route);
					if (!ret)
						ret = shiba_train_once(regs, &t->train);
				}
			}
		}
	}
	return ret;
}

static int shiba_release_stop(struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t, int ret)
{
	int i, low;

	for (i = 0; i < 2; i++) {
		low = gpiod_set_raw_value_cansleep(regs->perst, 0);
		if (!low)
			low = shiba_wlan_low(regs->perst, GPIO_LINE_DIRECTION_OUT);
		if (!low)
			break;
		ret = ret ?: low;
	}
	if (!low && t->train.started) {
		const struct shiba_train_trace *tr = &t->train;

		low = shiba_train_stop(regs, &t->train);
		if (!low) {
			regs->train_stopped = true;
			regs->stopped_state = tr->stop_last;
		}
		if (low || ret) {
			pr_err("LTSSM error=%d polls=%u last=%02x stop=%d checks=%u\n",
			       ret, tr->polls, tr->last, low, tr->stop_checks);
			pr_err("LTSSM changes=%u path=%08x%08x%08x%08x\n",
			       tr->changes, tr->path[0], tr->path[1], tr->path[2], tr->path[3]);
			if (tr->stop_checks)
				pr_err("LTSSM stop first=%03x last=%03x transitions=%u quiet=%u\n",
				       tr->stop_first, tr->stop_last, tr->stop_transitions,
				       tr->stop_quiet);
		}
	}
	if (low || regs->uncertain) {
		regs->uncertain = true;
		pr_err("PERST rollback low=%d error=%d\n", low, ret);
		return ret ?: -EIO;
	}
	low = shiba_release_check(regs, false);
	/* A failed readback can still leave the mode set. */
	if (!low && t->mode_attempted)
		low = shiba_mode_restore(regs, t);
	if (low)
		regs->uncertain = true;
	if (!ret && !low && !t->mode_attempted) {
		ret = shiba_release_pair(regs, false, t->link_low);
		/* Recover only if the reasserted state can still be confirmed. */
		if (ret && !regs->uncertain && shiba_release_check(regs, false))
			regs->uncertain = true;
	}
	return ret ?: low ?: regs->state_error;
}

static int shiba_release_cycle(struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t)
{
	bool pending = false;
	int ret = shiba_release_cycle_start(regs, t, &pending);

	if (!ret && t->train.started && regs->cfg)
		ret = shiba_cfg_access(regs, &t->train, false);
	return pending ? shiba_release_stop(regs, t, ret) : ret;
}
#endif

/* One stock Gen3 request with the endpoint initially held in reset. */
static int shiba_eq_cycle_start(struct shiba_phy_io *regs,
				struct shiba_phy_pll_trace *t, bool held, bool *pending)
{
	int ret;

	if (!shiba_pma_baseline(&t->before_reset) || !shiba_pma_baseline(&t->before_cal) ||
	    !shiba_pma_baseline(&t->after_cal) || t->eq_open != SHIBA_GEN3_IDLE ||
	    t->eq_closed != SHIBA_GEN3_IDLE)
		return -EBUSY;
	ret = shiba_phy_active(regs);
	if (ret)
		return ret;

	*pending = true;
	t->eq_changed = ~0U;
	t->eq_restored = ~0U;
	writel(SHIBA_GEN3_TARGET, regs->dbi_eq);
	ret = shiba_cal_eq_pair(regs, false, t->dbi_cap, &t->eq_changed);
	if (!ret && held)
		ret = shiba_hold_check(regs, false, SHIBA_L2_HELD, 1, &t->held);
	return ret;
}

static int shiba_eq_cycle(struct shiba_phy_io *regs,
			  struct shiba_phy_pll_trace *t, bool held)
{
	bool pending = false;
	int ret, restore;

	ret = shiba_eq_cycle_start(regs, t, held, &pending);
	if (!pending)
		return ret;
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
	if (!ret && held && regs->release_test && t->eq_changed == SHIBA_GEN3_TARGET) {
		ret = shiba_release_cycle(regs, t);
		if (regs->state_error)
			pr_err("ELBI link state error=%d checks=%u\n",
			       regs->state_error, regs->ltssm_checks);
		if (regs->uncertain)
			return ret;
		t->release_done = !ret;
	}
#endif
	restore = shiba_eq_restore(regs, t);
	if (ret || restore || t->eq_changed != SHIBA_GEN3_TARGET) {
		pr_err("Gen3 0890 read=%d observed=%08x restore=%d final=%08x\n",
		       ret, t->eq_changed, restore, t->eq_restored);
		return restore ?: ret ?: -EIO;
	}
	return 0;
}

static int shiba_phy_observe(struct shiba_phy_io *regs, enum shiba_wlan_action action)
{
	struct shiba_pll_sample first = {}, second = {}, running = {};
	struct gpio_desc *perst = regs->perst, *enable = regs->enable;
	struct shiba_phy_pll_trace trace = {};
	struct shiba_phy_state state[2] = {};
	struct regmap *map = regs->map;
	bool test_state = action == SHIBA_WLAN_PHY_STATE;
	bool port_cal = shiba_port_cal_test(action);
	bool test_pll = action == SHIBA_WLAN_PLL;
	bool input = action == SHIBA_WLAN_INPUT || shiba_gate_test(action);
	bool joint = action == SHIBA_WLAN_JOINT || input;
	u32 gates[4];
	u32 cap[2] = {};
	u32 port[ARRAY_SIZE(shiba_port_offsets)] = {};
	u32 bridge[ARRAY_SIZE(shiba_bridge_offsets)] = {};
	u32 eq[2] = {};
	u32 levels[3] = {};
	const char *stage = "set";
	unsigned int before, active = 0;
	unsigned int samples = 0;
	int ret, restore;

	ret = regmap_read(map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &before);
	if (ret)
		return ret;
	if (before != SHIBA_PHY_ISOLATED)
		return -EBUSY;
	ret = shiba_phy_pins(regs);
	if (ret)
		return ret;

	ret = regmap_update_bits(map, ZUMA_PHY_CTRL_PCIE_GEN3A_1,
				 ZUMA_PCIE_PHY_BYPASS, ZUMA_PCIE_PHY_BYPASS);
	while (!ret && samples < 2) {
		struct shiba_pll_sample *pll = samples ? &second : &first;

		stage = samples ? "second readback" : "first readback";
		udelay(10);
		ret = regmap_read(map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &active);
		if (ret)
			break;
		if (active != SHIBA_PHY_ACTIVE) {
			ret = -EIO;
			break;
		}
		stage = samples ? "second sample" : "first sample";
		ret = shiba_pll_read(regs->soc, regs->udbg, pll);
		if (!ret && regs->dbi_cap) {
			stage = samples ? "second DBI capability" : "first DBI capability";
			if (!shiba_pll_idle(pll))
				ret = -EBUSY;
			else
				ret = shiba_dbi_cap_read(regs, &cap[samples]);
		}
		if (!ret && (action == SHIBA_WLAN_ROOT_PORT || port_cal)) {
			stage = samples ? "second DBI root port" : "first DBI root port";
			if (cap[samples] != cap[0])
				ret = -EAGAIN;
			else
				ret = shiba_port_read(regs, cap[0], port, samples != 0,
						      port_cal, bridge);
		}
		if (!ret && regs->dbi_eq) {
			stage = samples ? "second DBI Gen3" : "first DBI Gen3";
			if (cap[samples] != cap[0])
				ret = -EAGAIN;
			else
				ret = shiba_dbi_eq_read(regs, cap[0], &eq[samples]);
		}
		if (!ret && test_state) {
			stage = samples ? "second PHY state" : "first PHY state";
			if (!shiba_pll_idle(pll))
				ret = -EBUSY;
			if (!ret)
				ret = shiba_wlan_low(perst, GPIO_LINE_DIRECTION_OUT);
			if (!ret)
				ret = shiba_wlan_low(enable, GPIO_LINE_DIRECTION_IN);
			if (!ret)
				ret = shiba_phy_read_state(regs->phy, &state[samples]);
		}
		samples++;
	}
	if (!ret && memcmp(&first, &second, sizeof(first))) {
		stage = "unstable sample";
		ret = -EAGAIN;
	}
	if (!ret && regs->dbi_cap) {
		stage = "DBI recheck";
		ret = shiba_phy_active(regs);
		if (!ret)
			ret = shiba_pll_read(regs->soc, regs->udbg, &running);
		if (!ret && (!shiba_pll_idle(&running) || cap[0] != cap[1] || eq[0] != eq[1]))
			ret = -EAGAIN;
		if (!ret && shiba_cal_eq_test(action) && eq[0] != SHIBA_GEN3_IDLE)
			ret = -EAGAIN;
		if (!ret && action == SHIBA_WLAN_PORT_TIMING &&
		    memcmp(port, shiba_timing_base, sizeof(port)))
			ret = -EBUSY;
		if (!ret)
			trace.dbi_cap = cap[0];
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
		if (!ret && (action == SHIBA_WLAN_BRIDGE_SIZE ||
			     action == SHIBA_WLAN_BRIDGE_SERR ||
			     action == SHIBA_WLAN_BRIDGE_RRS ||
			     action == SHIBA_WLAN_BRIDGE_INTX ||
			     action == SHIBA_WLAN_ROOT_SETUP ||
			     action == SHIBA_WLAN_ROOT_SCAN) &&
		    memcmp(bridge, shiba_size_idle, sizeof(bridge)))
			ret = -EBUSY;
#endif
	}
	if (!ret && test_state) {
		stage = "PHY state recheck";
		ret = shiba_pll_read(regs->soc, regs->udbg, &running);
		if (!ret && (!shiba_pll_idle(&running) ||
			     memcmp(&state[0], &state[1], sizeof(state[0]))))
			ret = -EAGAIN;
	}
	if (!ret && (test_pll || joint)) {
		stage = joint ? "level and PLL" : "PLL gate";
		if (input)
			trace.input = gates;
		ret = shiba_pll_cycle(regs, &first, &running, &trace, joint ? levels : NULL,
				      action);
	}
	if (!ret && action == SHIBA_WLAN_LEVEL) {
		stage = "level clock";
		ret = shiba_level_cycle(regs, &first, levels);
	}
	restore = shiba_phy_restore(map, before | regs->retained);
	if (regs->retain_test) {
		if (!regs->retained || !trace.down_clocks_restored ||
		    (regs->release_test && !trace.release_done))
			ret = ret ?: -EIO;
		if (ret || restore)
			pr_err("PMU bit 10 retained=%x uncertain=%d clocks_restored=%d isolation=%d restart required\n",
			       regs->retained, regs->uncertain,
			       trace.down_clocks_restored, restore);
	}
	if (restore || ret) {
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
		if (trace.mode_attempted) {
			pr_err("ELBI mode requested=11 clear_requested=%d\n", trace.mode_clear);
			shiba_mode_failure("changed", trace.changed_status, trace.link_changed);
			if (trace.linkdown_attempted) {
				pr_err("ELBI linkdown requested=2 clear_requested=%d\n",
				       trace.linkdown_clear);
				shiba_mode_failure("selected", trace.selected_status,
						   trace.link_selected);
			}
			if (trace.pending_attempted) {
				pr_err("ELBI pending requested=1 clear_requested=%d\n",
				       trace.pending_clear);
				shiba_mode_failure("pending", trace.pending_status,
						   trace.link_pending);
			}
			if (trace.qch_attempted) {
				pr_err("ELBI qch requested=0 restore_requested=%d\n",
				       trace.qch_restore);
				shiba_mode_failure("qch", trace.qch_status, trace.link_qch);
			}
			if (trace.mnak_attempted) {
				pr_err("ELBI mnak requested=1 clear_requested=%d\n",
				       trace.mnak_clear);
				shiba_mode_failure("mnak", trace.mnak_status, trace.link_mnak);
				shiba_mode_failure("mreset", trace.mreset_status,
						   trace.link_mreset);
			}
			if (trace.qch_attempted)
				shiba_mode_failure("qreset", trace.qreset_status,
						   trace.link_qreset);
			if (trace.pending_attempted)
				shiba_mode_failure("held", trace.held_status, trace.link_held);
			if (trace.linkdown_attempted)
				shiba_mode_failure("reset", trace.reset_status, trace.link_reset);
			shiba_mode_failure("low", trace.low_status, trace.link_low);
			shiba_mode_failure("final", trace.restored_status, trace.link_restored);
		}
#endif
		pr_err("PHY %s error=%d restore=%d pmu=%08x/%08x\n",
		       stage, ret, restore, before, active);
		if (regs->dbi_cap)
			pr_err("DBI 0034 low bytes=%02x/%02x\n", cap[0] & 0xff, cap[1] & 0xff);
		if (samples)
			pr_err("PLL samples=%u %08x/%08x %08x/%08x %08x/%08x %08x/%08x\n",
			       samples, first.control, second.control, first.status, second.status,
			       first.level, second.level, first.source, second.source);
		return restore ? restore : ret;
	}
	ret = shiba_phy_pins(regs);
	if (!ret && regs->retain_test)
		pr_info("PMU bit 10 active=%08x samples=2 c800=%08x/%08x pairs=2 restart required\n",
			SHIBA_PHY_ACTIVE | regs->retained, trace.gating[0], trace.gating[1]);
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
	if (!ret && trace.release_done) {
		if (trace.train.started) {
			const struct shiba_train_trace *t = &trace.train;

			pr_info("PERST levels=0/1/1/0 ltssm=0/1/0 checks=%u delay_us=15000-17000\n",
				regs->ltssm_checks);
			pr_info("LTSSM result=%s polls=%u last=%02x changes=%u path=%08x%08x%08x%08x stop=%u parked=%02x\n",
				t->last == SHIBA_TRAIN_L0 ? "L0" : "timeout", t->polls,
				t->last, t->changes, t->path[0], t->path[1], t->path[2],
				t->path[3], t->stop_checks, regs->stopped_state);
			if (regs->route_test) {
				const u32 *a = t->route.atu;

				pr_info("Route link=%08x buses=00000000 samples=2 wait_ms=100\n",
					t->route.link);
				pr_info("Route ATU0 ctrl=%08x/%08x base=%08x/%08x limit=%08x target=%08x/%08x\n",
					a[0], a[1], a[2], a[3], a[4], a[5], a[6]);
				if (regs->windows_test)
					shiba_windows_report(&t->route);
				if (regs->cfg)
					shiba_cfg_report(regs, t);
			}
		} else {
			pr_info("PERST levels=0/1/1/0 ltssm=0 checks=%u delay_us=15000-17000\n",
				regs->ltssm_checks);
		}
		shiba_release_report("before", trace.link_before, regs->state_test);
		shiba_release_report("high", trace.link_high, regs->state_test);
		if (regs->mode_test)
			shiba_release_report("changed", trace.link_changed, regs->state_test);
		if (regs->linkdown_test)
			shiba_release_report("selected", trace.link_selected, regs->state_test);
		if (regs->pending_test)
			shiba_release_report("pending", trace.link_pending, regs->state_test);
		if (regs->qch_test)
			shiba_release_report("qch", trace.link_qch, regs->state_test);
		if (regs->mnak_test) {
			shiba_release_report("mnak", trace.link_mnak, regs->state_test);
			shiba_release_report("mreset", trace.link_mreset, regs->state_test);
		}
		if (regs->qch_test)
			shiba_release_report("qreset", trace.link_qreset, regs->state_test);
		if (regs->pending_test)
			shiba_release_report("held", trace.link_held, regs->state_test);
		if (regs->linkdown_test)
			shiba_release_report("reset", trace.link_reset, regs->state_test);
		shiba_release_report("low", trace.link_low, regs->state_test);
		if (regs->mode_test)
			shiba_release_report("restored", trace.link_restored, regs->state_test);
	}
#endif
	if (!ret && action == SHIBA_WLAN_ROOT_PORT)
		shiba_port_report("port", port, false);
	if (!ret && action == SHIBA_WLAN_DBI_EQ)
		pr_info("DBI Gen3 0890=%08x samples=2 0034=40 checks=4\n", eq[0]);
	else if (!ret && action == SHIBA_WLAN_DBI_CAP)
		pr_info("DBI capability 0034=%02x samples=2\n", cap[0] & 0xff);
	if (!ret && regs->pcs)
		pr_info("PMA settings c710=%08x/%08x/%08x 1078=%08x/%08x/%08x pairs=3\n",
			trace.before_reset.l2_gate, trace.before_cal.l2_gate,
			trace.after_cal.l2_gate, trace.before_reset.dbi_exit,
			trace.before_cal.dbi_exit, trace.after_cal.dbi_exit);
	if (!ret && port_cal) {
		shiba_port_report("idle", port, true);
		shiba_port_report("cal", trace.cal_port, true);
	}
	if (!ret && shiba_bridge_test(action)) {
		shiba_bridge_report("idle", bridge);
		shiba_bridge_report("cal", trace.cal_bridge);
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
		if (action == SHIBA_WLAN_ATU_STAGE)
			pr_info("DBI ATU1 base=60000000 limit=605fffff target=60000000 enable=0 pairs=3 restored=1\n");
		if (action == SHIBA_WLAN_ATU_TOGGLE)
			pr_info("DBI ATU1 base=60000000 limit=605fffff target=60000000 enable=0/1/0 pairs=5 restored=1\n");
		if (action == SHIBA_WLAN_BRIDGE_SIZE)
			pr_info("DBI size 10=%08x 14=%08x 38=%08x 1c=%04x 28=%08x pairs=5 restored=5 cmd=0\n",
				trace.root_masks[0], trace.root_masks[1], trace.root_masks[2],
				trace.root_masks[3], trace.root_masks[4]);
		if (action == SHIBA_WLAN_BRIDGE_SERR)
			pr_info("DBI SERR 3e=%04x/%04x/%04x 3c=000201ff width=16 writes=2 cmd=0\n",
				trace.serr[0], trace.serr[1], trace.serr[2]);
		if (action == SHIBA_WLAN_BRIDGE_RRS)
			pr_info("DBI RRS 8c=0000/0010/0000 8e=0001 width=16 writes=2 cmd=0\n");
		if (action == SHIBA_WLAN_BRIDGE_INTX)
			pr_info("DBI INTx 04=0000/0400/0000 06=0010 width=16 writes=2 cmd=0\n");
		if (action == SHIBA_WLAN_ROOT_SETUP)
			pr_info("DBI root setup rrs=0010 intx=0400 sizes=5 serr=0002 pmcsr=0008 pm_writes=0 writes=14 undo=2 cmd=0\n");
		if (action == SHIBA_WLAN_BRIDGE_MEM)
			pr_info("DBI memory 0020=00000000/60506000/00000000 08bc=0 outbound=0 pairs=3\n");
#endif
	}
	if (!ret && action == SHIBA_WLAN_PORT_TIMING)
		pr_info("DBI timing 0b40=4c/1a/1a/1a/4c 0b44=d2/d2/ea/d2/d2 08bc=0 pairs=7\n");
	if (!ret && regs->gating_test)
		pr_info("PMA gating c800=%08x/%08x/%08x/%08x pairs=4\n",
			trace.gating[0], trace.gating[1], trace.gating[2], trace.gating[3]);
	if (!ret && action == SHIBA_WLAN_CAL_EQ)
		pr_info("PMA Gen3 0890=%08x/%08x/%08x pairs=3 0034=40 checks=12\n",
			eq[0], trace.eq_open, trace.eq_closed);
	if (!ret && action == SHIBA_WLAN_EQ_CYCLE)
		pr_info("PMA Gen3 cycle 0890=%08x/%08x/%08x 0034=40 checks=24\n",
			trace.eq_closed, trace.eq_changed, trace.eq_restored);
	if (!ret && action == SHIBA_WLAN_L2_HOLD)
		pr_info("PMA hold c710=%08x/%08x/%08x 1078=%08x/%08x input=07/04\n",
			trace.changed.l2_gate, trace.held.l2_gate, trace.reverted.l2_gate,
			trace.held.dbi_exit, trace.reverted.dbi_exit);
	if (!ret && action == SHIBA_WLAN_SEQUENCE)
		pr_info("PMA sequence c710=%08x/%08x 1078=%08x/%08x 0890=%08x/%08x checks=24\n",
			trace.held.l2_gate, trace.reverted.l2_gate, trace.held.dbi_exit,
			trace.reverted.dbi_exit, trace.eq_changed, trace.eq_restored);
	if (!ret && (action == SHIBA_WLAN_L2 || action == SHIBA_WLAN_EXIT))
		pr_info("PMA cycle c710=%08x/%08x 1078=%08x/%08x input=%02x source=%02x\n",
			trace.changed.l2_gate, trace.reverted.l2_gate,
			trace.changed.dbi_exit, trace.reverted.dbi_exit,
			action == SHIBA_WLAN_L2 ? SHIBA_INPUT_OPEN : SHIBA_INPUT_CLOSED,
			action == SHIBA_WLAN_L2 ? SHIBA_SOURCE_PLL : SHIBA_SOURCE_TCXO);
	if (trace.down_clocks_restored) {
		if (ret)
			return ret;
		if (regs->pcs)
			pr_info("PMA calibration pll=%x cdr=%x offset=%x pending=0\n",
				trace.pll, trace.cdr, trace.offset_done);
		/* Only the external clocks and isolation have final readbacks. */
		pr_info("PMA clocks pmu=%08x gate=%08x status=%08x level=%08x/%08x source=%08x samples=2+2\n",
			SHIBA_PMA_DOWN_BYPASS | regs->retained, trace.down_clocks.control,
			trace.down_clocks.status,
			SHIBA_LEVEL_OSC, trace.down_clocks.level, trace.down_clocks.source);
		pr_info("PMA %s isolation=%08x analog=skipped\n",
			regs->pcs ? "cal" : "down", before | regs->retained);
		return 0;
	}
	if (!ret && action == SHIBA_WLAN_LEVEL)
		pr_info("Level clock %08x/%08x/%08x source=%08x\n",
			levels[0], levels[1], levels[2], first.source);
	if (!ret && action == SHIBA_WLAN_GATE)
		pr_info("PHY gate 032c=04/07/04 source=07 open=%08x restored=%08x\n",
			trace.open, trace.restored);
	if (!ret && (action == SHIBA_WLAN_SOURCE || shiba_reset_test(action)))
		pr_info("PHY %sgate 032c=04/07/04 source=07/03/33/03/07 open=%08x selected=%08x restored=%08x\n",
			regs->clkreq ? "powered " :
			regs->pcs ? "cal " :
			action == SHIBA_WLAN_DOWN ? "down " :
			action == SHIBA_WLAN_RESET ? "reset " : "",
			trace.open, trace.selected, trace.restored);
	if (!ret && input)
		pr_info("PHY input 032c=%08x/%08x/%08x/%08x\n",
			gates[0], gates[1], gates[2], gates[3]);
	if (!ret && joint)
		pr_info("Level PLL gate=%08x status=%08x source=%08x level=%08x/%08x/%08x 0a80=%08x/%08x/%08x/%08x\n",
			running.control, running.status, running.source, levels[0], levels[1],
			levels[2], trace.before, trace.locked, trace.osc, trace.after);
	if (!ret && shiba_reset_test(action))
		pr_info("ELBI 03a4 writes=0f/0d/0f released=0f setup=04/00 0a80=%08x\n",
			trace.released);
	if (!ret && shiba_pma_test(action))
		pr_info("PMA %s pll=%x cdr=%x offset=%x down=0a/%02x/ff/0a lock=0\n",
			regs->pcs ? "cal" : "down", trace.pll, trace.cdr,
			trace.offset_done, regs->pcs ? 3 : 0);
	if (!ret && test_pll)
		pr_info("PLL locked, gate=%08x status=%08x level=%08x source=%08x, gate restored, 0a80=%08x/%08x/%08x\n",
			running.control, running.status, running.level, running.source,
			trace.before, trace.locked, trace.after);
	if (!ret && test_state)
		pr_info("PHY state 000c=%08x 0204=%08x 0208=%08x 0580=%08x 0a80=%08x\n",
			state[0].reg_000c, state[0].reg_0204, state[0].reg_0208,
			state[0].reg_0580, state[0].pll_status);
	if (!ret)
		pr_info("PHY isolated again, pll=%08x status=%08x level=%08x source=%08x\n",
			first.control, first.status, first.level, first.source);
	return ret;
}

static int shiba_wlan_phy_trial(struct device *port, struct gpio_desc *perst,
				struct gpio_desc *enable, struct gpio_desc *clkreq,
				enum shiba_wlan_action request)
{
	bool retain = shiba_wlan_retains(request);
	enum shiba_wlan_action action = retain ? SHIBA_WLAN_SEQUENCE : request;
	struct platform_device *pdev = to_platform_device(port);
	struct shiba_wlan_clocks clocks;
	struct shiba_wlan_elbi elbi;
	struct resource *soc, *udbg, *phy = NULL, *ctrl = NULL;
	struct resource *pcs = NULL, *dbi = NULL, *cfg = NULL;
	struct shiba_phy_io regs = { .perst = perst, .enable = enable, .clkreq = clkreq };
	bool eq_test = action == SHIBA_WLAN_DBI_EQ || shiba_cal_eq_test(action);
	bool root_port = action == SHIBA_WLAN_ROOT_PORT || shiba_port_cal_test(action);
	bool dbi_test = action == SHIBA_WLAN_DBI_CAP || eq_test || root_port;
	bool setup = shiba_reset_test(action) || dbi_test || clkreq;
	int ret;

	if (retain) {
#ifdef CONFIG_SHIBA_WLAN_RETAIN_TEST
		if (!clkreq)
			return -EINVAL;
		if (request != SHIBA_WLAN_RETAIN) {
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
			if (!shiba_cell(port->of_node, "perst-delay-us", 15000))
				return -ENODEV;
			regs.release_test = true;
			regs.bars_test = request == SHIBA_WLAN_BARS;
			regs.erom2_cores_test = request == SHIBA_WLAN_EROM2_CORES;
			regs.erom1_test = request == SHIBA_WLAN_EROM1 || regs.erom2_cores_test;
			regs.erom2_test = request == SHIBA_WLAN_EROM2;
			regs.coreinfo_test = request == SHIBA_WLAN_COREINFO || regs.erom1_test ||
					     regs.erom2_test;
			regs.oobr_cores_test = request == SHIBA_WLAN_OOBR_CORES;
			regs.oobr_test = request == SHIBA_WLAN_OOBR || regs.oobr_cores_test ||
					 regs.coreinfo_test;
			regs.erom_test = request == SHIBA_WLAN_EROM || regs.oobr_test;
			regs.chipid_test = request == SHIBA_WLAN_CHIPID || regs.erom_test;
			regs.decode_test = request == SHIBA_WLAN_DECODE || regs.chipid_test;
			regs.layout_test = request == SHIBA_WLAN_LAYOUT || regs.decode_test;
			regs.assign_test = request == SHIBA_WLAN_ASSIGN || regs.layout_test;
			regs.page_test = request == SHIBA_WLAN_PAGE || regs.chipid_test;
			regs.selector_test = request == SHIBA_WLAN_SELECTOR || regs.page_test;
			regs.rom_size_test = request == SHIBA_WLAN_ROM_SIZE;
			regs.rom_test = request == SHIBA_WLAN_ROM || regs.rom_size_test;
			regs.extcfg_test = request == SHIBA_WLAN_EXTCFG;
			regs.l1ss_test = request == SHIBA_WLAN_L1SS;
			regs.extcaps_test = regs.l1ss_test || request == SHIBA_WLAN_EXTCAPS;
			regs.rcb_test = request == SHIBA_WLAN_RCB;
			regs.ep_intx_test = request == SHIBA_WLAN_EP_INTX;
			regs.retrain_test = request == SHIBA_WLAN_RETRAIN;
			regs.common_clock_test = regs.retrain_test ||
						 request == SHIBA_WLAN_COMMON_CLOCK;
			regs.pme_test = request == SHIBA_WLAN_PME;
			regs.pci_vc_test = request == SHIBA_WLAN_PCI_VC;
			regs.live_config_test = request == SHIBA_WLAN_LIVE_CONFIG;
			regs.owned_chipid_test = request == SHIBA_WLAN_OWNED_CHIPID ||
						  regs.live_config_test;
			regs.owned_decode_test = request == SHIBA_WLAN_OWNED_DECODE ||
						 regs.owned_chipid_test;
			regs.owned_layout_test = request == SHIBA_WLAN_OWNED_LAYOUT ||
						 regs.owned_decode_test;
			regs.match_test = request == SHIBA_WLAN_MATCH || regs.owned_layout_test;
			regs.claim_test = request == SHIBA_WLAN_CLAIM || regs.match_test;
			regs.live_scan_test = request == SHIBA_WLAN_LIVE_SCAN || regs.claim_test;
			regs.ep_scan_test = request == SHIBA_WLAN_EP_SCAN || regs.live_scan_test;
			regs.pci_ext_test = request == SHIBA_WLAN_PCI_EXT || regs.pci_vc_test;
			regs.pcie_ctl_test = regs.rcb_test || regs.ep_intx_test ||
					     regs.common_clock_test || regs.pme_test ||
					     request == SHIBA_WLAN_PCIE_CTL ||
					     request == SHIBA_WLAN_PCI_READ || regs.ep_scan_test ||
					     regs.pci_ext_test;
			regs.caps_test = request == SHIBA_WLAN_CAPS || regs.rom_test ||
					 regs.extcfg_test || regs.extcaps_test ||
					 regs.pcie_ctl_test || regs.bars_test ||
					 regs.assign_test || regs.selector_test;
			regs.inventory_test = request == SHIBA_WLAN_INVENTORY || regs.caps_test;
			regs.header_test = request == SHIBA_WLAN_HEADER || regs.inventory_test;
			regs.windows_test = request == SHIBA_WLAN_WINDOWS;
			regs.route_test = regs.windows_test || request == SHIBA_WLAN_ROUTE ||
					  request == SHIBA_WLAN_ID || regs.header_test;
			regs.train_test = request == SHIBA_WLAN_TRAIN || regs.route_test;
			regs.state_test = request == SHIBA_WLAN_LINK_STATE || regs.train_test;
			regs.mnak_test = request == SHIBA_WLAN_MNAK || regs.state_test;
			regs.qch_test = request == SHIBA_WLAN_QCH || regs.mnak_test;
			regs.pending_test = request == SHIBA_WLAN_PENDING || regs.qch_test;
			regs.linkdown_test = request == SHIBA_WLAN_LINKDOWN || regs.pending_test;
			regs.mode_test = request == SHIBA_WLAN_MODE || regs.linkdown_test;
#else
			return -EOPNOTSUPP;
#endif
		}
		regs.retain_test = true;
#else
		return -EOPNOTSUPP;
#endif
	}
	if (clkreq && action != SHIBA_WLAN_SOURCE && action != SHIBA_WLAN_RESET &&
	    action != SHIBA_WLAN_CAL && action != SHIBA_WLAN_SEQUENCE)
		return -EINVAL;

	/* Recheck the controller after the PERST settling interval. */
	ret = shiba_wlan_clock_pair(port, &clocks, &elbi, setup);
	if (ret) {
		pr_err("PHY controller recheck failed: %d\n", ret);
		return ret;
	}
	if (elbi.ltssm_enable || elbi.linkdown_reset || elbi.soft_reset != 0xf)
		return -EBUSY;
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
	if ((regs.mode_test || root_port) && elbi.exit_mode)
		return -EBUSY;
#endif
	regs.map = exynos_get_pmu_regmap_by_phandle(port->of_node, "samsung,syscon-phandle");
	if (IS_ERR(regs.map))
		return PTR_ERR(regs.map);
	soc = platform_get_resource_byname(pdev, IORESOURCE_MEM, "soc");
	udbg = platform_get_resource_byname(pdev, IORESOURCE_MEM, "udbg");
	if (!soc || soc->start != 0x13130000 || resource_size(soc) != 0x5000 ||
	    !udbg || udbg->start != 0x13150000 || resource_size(udbg) != 0xd000)
		return -ENODEV;

	if (action == SHIBA_WLAN_PHY_STATE || action == SHIBA_WLAN_PLL ||
	    action == SHIBA_WLAN_JOINT || action == SHIBA_WLAN_INPUT || shiba_gate_test(action)) {
		phy = platform_get_resource_byname(pdev, IORESOURCE_MEM, "phy");
		if (!phy || phy->start != 0x13160000 || resource_size(phy) != 0x3000)
			return -ENODEV;
	}

	if (setup && (elbi.device_type != 4 || elbi.slv_pend_sel_nak))
		return -EBUSY;
	if (dbi_test) {
		dbi = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dbi");
		if (!dbi || dbi->start != 0x13400000 || resource_size(dbi) != 0x381000)
			return -ENODEV;
	}
	if (shiba_reset_test(action)) {
		ctrl = platform_get_resource_byname(pdev, IORESOURCE_MEM, "elbi");
		if (!ctrl || ctrl->start != 0x13120000 || resource_size(ctrl) != 0x2000)
			return -ENODEV;
	}

	if (shiba_cal_test(action)) {
		if (!shiba_cell(port->of_node, "ep-device-type", 1) ||
		    of_property_present(port->of_node, "customized-de-emphasis") ||
		    of_property_present(port->of_node, "de-emphasis-value"))
			return -ENODEV;
		pcs = platform_get_resource_byname(pdev, IORESOURCE_MEM, "pcs");
		if (!pcs || pcs->start != 0x13140000 || resource_size(pcs) != 0x5000)
			return -ENODEV;
	}

	if (request == SHIBA_WLAN_ID || regs.header_test) {
		cfg = platform_get_resource_byname(pdev, IORESOURCE_MEM, "config");
		if (!cfg || cfg->start != 0x60ffe000 || resource_size(cfg) != 0x2000)
			return -ENODEV;
	}

	/* Reserve all requested windows before opening the isolation switch. */
	if (!request_mem_region(soc->start, resource_size(soc), "shiba-wlan-phy"))
		return -EBUSY;
	ret = -EBUSY;
	if (!request_mem_region(udbg->start, resource_size(udbg), "shiba-wlan-phy"))
		goto release_soc;
	if (phy && !request_mem_region(phy->start, resource_size(phy), "shiba-wlan-phy"))
		goto release_udbg;
	if (ctrl && !request_mem_region(ctrl->start, resource_size(ctrl), "shiba-wlan-phy"))
		goto release_phy;
	if (pcs && !request_mem_region(pcs->start, resource_size(pcs), "shiba-wlan-phy"))
		goto release_ctrl;
	if (dbi && !request_mem_region(dbi->start, resource_size(dbi), "shiba-wlan-phy"))
		goto release_pcs;
	if (cfg && !request_mem_region(cfg->start, resource_size(cfg), "shiba-wlan-phy"))
		goto release_dbi;
	if (regs.chipid_test && !request_mem_region(SHIBA_BAR0_BASE, SHIBA_BAR0_SIZE,
						    "shiba-wlan-phy"))
		goto release_cfg;
	ret = -ENOMEM;
	regs.soc = ioremap(soc->start + 0x4000, 8);
	if (!regs.soc)
		goto release_bar0;
	regs.gating_test = action == SHIBA_WLAN_GATING;
	regs.udbg = ioremap(udbg->start + 0xc700, regs.gating_test || regs.retain_test ?
			    SHIBA_UDBG_GATING + sizeof(u32) : 0x38);
	if (!regs.udbg)
		goto unmap_soc;
	if (phy) {
		u32 last = pcs ? 0x1ca4 : shiba_pma_test(action) ? 0x185c : SHIBA_PHY_PLL_STATUS;

		regs.phy = ioremap(phy->start, last + sizeof(u32));
		if (!regs.phy)
			goto unmap_udbg;
	}
	if (ctrl) {
		u32 last = pcs ? 0x1408 : SHIBA_SLV_PEND_SEL_NAK;

		regs.elbi = ioremap(ctrl->start, last + sizeof(u32));
		if (!regs.elbi)
			goto unmap_phy;
	}
	if (pcs) {
		regs.pcs = ioremap(pcs->start, 0x190 + sizeof(u32));
		if (!regs.pcs)
			goto unmap_ctrl;
	}
	if (shiba_bridge_test(action) || regs.train_test) {
		bool windows = regs.windows_test || regs.layout_test || regs.owned_layout_test ||
			       shiba_window_test(action);
		u32 last = windows ? SHIBA_ATU_LAST_TARGET : SHIBA_ATU_LAST_CTRL;

		regs.bridge = ioremap(dbi->start, SHIBA_L1_TIMING + sizeof(u32));
		if (!regs.bridge)
			goto unmap_pcs;
		regs.dbi_cap = regs.bridge + PCI_CAPABILITY_LIST;
		regs.outbound = ioremap(dbi->start + SHIBA_ATU_OUTBOUND, last + sizeof(u32));
		if (!regs.outbound)
			goto unmap_cap;
	} else if (dbi) {
		u32 last = root_port ? SHIBA_L1_TIMING : PCI_CAPABILITY_LIST;

		regs.dbi_cap = ioremap(dbi->start + PCI_CAPABILITY_LIST,
				       last - PCI_CAPABILITY_LIST + sizeof(u32));
		if (!regs.dbi_cap)
			goto unmap_pcs;
	}
	if (eq_test && regs.bridge) {
		regs.dbi_eq = regs.bridge + SHIBA_GEN3_RELATED_OFF;
	} else if (eq_test) {
		regs.dbi_eq = ioremap(dbi->start + SHIBA_GEN3_RELATED_OFF, sizeof(u32));
		if (!regs.dbi_eq)
			goto unmap_cap;
	}
	if (cfg) {
		size_t size = regs.header_test ? 4 * sizeof(u32) : sizeof(u32);

		if (regs.inventory_test)
			size = PCI_CAPABILITY_LIST + sizeof(u32);
		if (regs.caps_test)
			size = PCI_CFG_SPACE_SIZE;
		if (regs.extcfg_test || request == SHIBA_WLAN_PCI_READ || regs.ep_scan_test)
			size = PCI_CFG_SPACE_SIZE + sizeof(u32);
		if (regs.extcaps_test || regs.pci_ext_test)
			size = PCI_CFG_SPACE_EXP_SIZE;
		regs.cfg = pci_remap_cfgspace(cfg->start, size);
		if (!regs.cfg)
			goto unmap_cap;
	}
	if (regs.chipid_test) {
		size_t size = regs.erom_test ? SHIBA_EROM_PTR + sizeof(u32) : sizeof(u32);

		if (regs.erom1_test)
			size = sizeof(regs.coreinfo);
		if (regs.erom2_test)
			size = SHIBA_EROM2_END;
		if (regs.erom2_cores_test)
			size = SHIBA_EROM2_CORES_END;
		if (regs.oobr_cores_test)
			size = SHIBA_OOBR_LAST + sizeof(u32);
		regs.bar0 = ioremap(SHIBA_BAR0_BASE, size);
		if (!regs.bar0)
			goto unmap_cfg;
	}
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
	if (request == SHIBA_WLAN_PCI_READ || regs.ep_scan_test || regs.pci_ext_test ||
	    regs.pme_test) {
		unsigned int i;

		regs.pci = kzalloc_obj(*regs.pci);
		if (!regs.pci) {
			ret = -ENOMEM;
			goto unmap_cfg;
		}
		for (i = 0; i < ARRAY_SIZE(regs.pci->bus); i++) {
			struct pci_bus *bus = &regs.pci->bus[i];

			bus->number = i;
			bus->sysdata = &regs;
			bus->ops = &shiba_pci_ops;
		}
	}
#endif
	ret = shiba_phy_observe(&regs, action);
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
	kfree(regs.pci);
#endif
	if (regs.bar0)
		iounmap(regs.bar0);
unmap_cfg:
	if (regs.cfg)
		iounmap(regs.cfg);
	if (regs.dbi_eq && !regs.bridge)
		iounmap(regs.dbi_eq);
unmap_cap:
	if (regs.outbound)
		iounmap(regs.outbound);
	if (regs.bridge)
		iounmap(regs.bridge);
	else if (regs.dbi_cap)
		iounmap(regs.dbi_cap);
unmap_pcs:
	if (regs.pcs)
		iounmap(regs.pcs);
unmap_ctrl:
	if (regs.elbi)
		iounmap(regs.elbi);
unmap_phy:
	if (regs.phy)
		iounmap(regs.phy);
unmap_udbg:
	iounmap(regs.udbg);
unmap_soc:
	iounmap(regs.soc);
release_bar0:
	if (regs.chipid_test)
		release_mem_region(SHIBA_BAR0_BASE, SHIBA_BAR0_SIZE);
release_cfg:
	if (cfg)
		release_mem_region(cfg->start, resource_size(cfg));
release_dbi:
	if (dbi)
		release_mem_region(dbi->start, resource_size(dbi));
release_pcs:
	if (pcs)
		release_mem_region(pcs->start, resource_size(pcs));
release_ctrl:
	if (ctrl)
		release_mem_region(ctrl->start, resource_size(ctrl));
release_phy:
	if (phy)
		release_mem_region(phy->start, resource_size(phy));
release_udbg:
	release_mem_region(udbg->start, resource_size(udbg));
release_soc:
	release_mem_region(soc->start, resource_size(soc));
	return ret;
}

static int shiba_power_idle(struct device *port)
{
	struct shiba_wlan_clocks clocks;
	struct shiba_wlan_elbi elbi;
	int ret;

	ret = shiba_wlan_clock_pair(port, &clocks, &elbi, true);
	if (ret)
		return ret;
	if (elbi.ltssm_enable || elbi.linkdown_reset || elbi.soft_reset != 0xf ||
	    elbi.device_type != 4 || elbi.slv_pend_sel_nak)
		return -EBUSY;
	return 0;
}

static int shiba_power_check(struct regmap *map, struct gpio_desc *perst,
			     struct gpio_desc *enable, bool high, bool retained, u32 *observed)
{
	unsigned int val;
	int ret;

	ret = shiba_wlan_low(perst, GPIO_LINE_DIRECTION_OUT);
	if (ret)
		return ret;
	ret = regmap_read(map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &val);
	if (ret)
		return ret;
	if (val != (SHIBA_PHY_ISOLATED | (retained ? BIT(10) : 0)))
		return -EBUSY;
	if (observed)
		*observed = val;
	if (!high)
		return shiba_wlan_low(enable, GPIO_LINE_DIRECTION_OUT);
	return shiba_wlan_high(enable);
}

/* Retry a failed shutdown step once, still reporting the original failure. */
static int shiba_power_low(struct gpio_desc *pin, int dir, int *result)
{
	int ret, i;

	for (i = 0; i < 2; i++) {
		if (dir == GPIO_LINE_DIRECTION_IN)
			ret = gpiod_direction_input(pin);
		else
			ret = gpiod_direction_output_raw(pin, 0);
		if (!ret)
			ret = shiba_wlan_low(pin, dir);
		if (!ret)
			return 0;
		if (!*result)
			*result = ret;
	}
	return ret;
}

static int shiba_clkreq_input(struct gpio_desc *clkreq, int level)
{
	int ret = shiba_clkreq_check(clkreq, false);

	if (ret)
		return ret;
	ret = gpiod_get_raw_value_cansleep(clkreq);
	if (ret < 0)
		return ret;
	return ret == level ? 0 : -EBUSY;
}

static int shiba_clkreq_start(struct regmap *map, struct gpio_desc *perst,
			      struct gpio_desc *enable, struct gpio_desc *clkreq,
			      bool *pending, bool retained)
{
	int i, ret;

	/* Sample the request as a GPIO only while the mux is in input mode. */
	ret = shiba_clkreq_input(clkreq, 0);
	if (ret)
		return ret;
	*pending = true;
	ret = shiba_clkreq_switch(clkreq, true);
	for (i = 0; !ret && i <= 12; i++) {
		if (i)
			usleep_range(10000, 11000);
		ret = shiba_power_check(map, perst, enable, true, retained, NULL);
		if (!ret)
			ret = shiba_clkreq_check(clkreq, true);
	}

	return ret;
}

static int shiba_clkreq_stop(struct gpio_desc *clkreq, int ret)
{
	int restore;

	/* Keep reset asserted through source, isolation and pin cleanup. */
	restore = shiba_clkreq_switch(clkreq, false);
	if (restore) {
		/* Retry even an incomplete mux write, preserving the error. */
		ret = restore;
		restore = shiba_clkreq_switch(clkreq, false);
	}
	if (!restore)
		restore = shiba_clkreq_input(clkreq, 0);
	return restore ? restore : ret;
}

static int shiba_clkreq_cycle(struct device *port, struct regmap *map,
			      struct gpio_desc *perst, struct gpio_desc *enable,
			      struct gpio_desc *clkreq, enum shiba_wlan_action action)
{
	bool pending = false;
	int ret = shiba_clkreq_start(map, perst, enable, clkreq, &pending, false);

	if (!ret && action != SHIBA_WLAN_OBSERVE) {
		ret = shiba_wlan_phy_trial(port, perst, enable, clkreq, action);
		if (!ret)
			ret = shiba_power_check(map, perst, enable, true,
						shiba_wlan_retains(action), NULL);
		if (!ret)
			ret = shiba_clkreq_check(clkreq, true);
		if (!ret)
			ret = shiba_power_idle(port);
	}

	return pending ? shiba_clkreq_stop(clkreq, ret) : ret;
}

static enum shiba_wlan_action shiba_powered_action(enum shiba_wlan_action action)
{
	switch (action) {
	case SHIBA_WLAN_POWERED_SOURCE:
		return SHIBA_WLAN_SOURCE;
	case SHIBA_WLAN_POWERED_RESET:
		return SHIBA_WLAN_RESET;
	case SHIBA_WLAN_POWERED_CAL:
		return SHIBA_WLAN_CAL;
	case SHIBA_WLAN_POWERED_SEQUENCE:
		return SHIBA_WLAN_SEQUENCE;
#ifdef CONFIG_SHIBA_WLAN_RETAIN_TEST
	case SHIBA_WLAN_RETAIN:
		return SHIBA_WLAN_RETAIN;
#endif
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
	case SHIBA_WLAN_RELEASE:
	case SHIBA_WLAN_MODE:
	case SHIBA_WLAN_LINKDOWN:
	case SHIBA_WLAN_PENDING:
	case SHIBA_WLAN_QCH:
	case SHIBA_WLAN_MNAK:
	case SHIBA_WLAN_LINK_STATE:
	case SHIBA_WLAN_TRAIN:
	case SHIBA_WLAN_ROUTE:
	case SHIBA_WLAN_ID:
	case SHIBA_WLAN_HEADER:
	case SHIBA_WLAN_INVENTORY:
	case SHIBA_WLAN_CAPS:
	case SHIBA_WLAN_ROM:
	case SHIBA_WLAN_ROM_SIZE:
	case SHIBA_WLAN_EXTCFG:
	case SHIBA_WLAN_EXTCAPS:
	case SHIBA_WLAN_L1SS:
	case SHIBA_WLAN_PCIE_CTL:
	case SHIBA_WLAN_RCB:
	case SHIBA_WLAN_EP_INTX:
	case SHIBA_WLAN_COMMON_CLOCK:
	case SHIBA_WLAN_RETRAIN:
	case SHIBA_WLAN_PCI_READ:
	case SHIBA_WLAN_EP_SCAN:
	case SHIBA_WLAN_LIVE_SCAN:
	case SHIBA_WLAN_CLAIM:
	case SHIBA_WLAN_MATCH:
	case SHIBA_WLAN_OWNED_LAYOUT:
	case SHIBA_WLAN_OWNED_DECODE:
	case SHIBA_WLAN_OWNED_CHIPID:
	case SHIBA_WLAN_LIVE_CONFIG:
	case SHIBA_WLAN_PCI_EXT:
	case SHIBA_WLAN_PCI_VC:
	case SHIBA_WLAN_PME:
	case SHIBA_WLAN_SELECTOR:
	case SHIBA_WLAN_PAGE:
	case SHIBA_WLAN_CHIPID:
	case SHIBA_WLAN_EROM:
	case SHIBA_WLAN_OOBR:
	case SHIBA_WLAN_COREINFO:
	case SHIBA_WLAN_EROM1:
	case SHIBA_WLAN_EROM2:
	case SHIBA_WLAN_EROM2_CORES:
	case SHIBA_WLAN_OOBR_CORES:
	case SHIBA_WLAN_BARS:
	case SHIBA_WLAN_ASSIGN:
	case SHIBA_WLAN_LAYOUT:
	case SHIBA_WLAN_DECODE:
	case SHIBA_WLAN_WINDOWS:
		return action;
#endif
	default:
		return SHIBA_WLAN_OBSERVE;
	}
}

static int shiba_radio_start(struct regmap *map, struct gpio_desc *perst,
			     struct gpio_desc *enable, bool *settled, bool retained)
{
	int i, ret;

	/* Follow the stock GPIO order before running the selected PHY action. */
	ret = gpiod_direction_output_raw(enable, 0);
	if (!ret)
		ret = shiba_wlan_low(enable, GPIO_LINE_DIRECTION_OUT);
	if (ret)
		return ret;
	*settled = true;
	ret = gpiod_direction_output_raw(perst, 0);
	if (!ret)
		ret = shiba_power_check(map, perst, enable, false, retained, NULL);
	if (!ret) {
		msleep(100);
		ret = shiba_power_check(map, perst, enable, false, retained, NULL);
	}
	if (!ret)
		ret = gpiod_direction_output_raw(enable, 1);
	if (!ret)
		ret = shiba_power_check(map, perst, enable, true, retained, NULL);
	for (i = 0; !ret && i < 20; i++) {
		usleep_range(10000, 11000);
		ret = shiba_power_check(map, perst, enable, true, retained, NULL);
	}
	return ret;
}

static int shiba_radio_stop(struct device *port, struct regmap *map,
			    struct gpio_desc *perst, struct gpio_desc *enable,
			    struct gpio_desc *clkreq, bool settled, bool retained,
			    u32 *final_pmu, int ret)
{
	if (settled) {
		/* Even a failed output request may have changed the pin. */
		shiba_power_low(enable, GPIO_LINE_DIRECTION_OUT, &ret);
		msleep(30);
		if (!ret)
			ret = shiba_power_check(map, perst, enable, false,
						retained, final_pmu);
	}
	if (shiba_power_low(enable, GPIO_LINE_DIRECTION_IN, &ret)) {
		pr_err("WL_REG_ON low unconfirmed, leaving PERST untouched\n");
		return ret;
	}
	shiba_power_low(perst, GPIO_LINE_DIRECTION_IN, &ret);
	if (clkreq) {
		int err = shiba_clkreq_input(clkreq, 1);

		if (err) {
			pr_err("CLKREQ input restore failed: %d\n", err);
			return err;
		}
	}
	if (!ret)
		ret = shiba_power_idle(port);
	return ret;
}

static int shiba_wlan_power_trial(struct device *port, struct gpio_desc *perst,
				  struct gpio_desc *enable, struct gpio_desc *clkreq,
				  enum shiba_wlan_action action)
{
	struct regmap *map;
	u32 final_pmu = 0;
	bool settled = false;
	int ret;

	map = exynos_get_pmu_regmap_by_phandle(port->of_node, "samsung,syscon-phandle");
	if (IS_ERR(map))
		return PTR_ERR(map);
	ret = shiba_power_idle(port);
	if (ret)
		return ret;

	if (clkreq) {
		ret = shiba_clkreq_input(clkreq, 1);
		if (ret)
			return ret;
	}

	ret = shiba_radio_start(map, perst, enable, &settled, false);
	if (!ret && clkreq)
		ret = shiba_clkreq_cycle(port, map, perst, enable, clkreq, action);
	ret = shiba_radio_stop(port, map, perst, enable, clkreq, settled,
			       shiba_wlan_retains(action), &final_pmu, ret);
	if (!ret && action != SHIBA_WLAN_OBSERVE)
		pr_info("Powered %sCLKREQ mux=0/2/0 input=1/0/0/1 fields=5 PERST=0 pmu=%08x\n",
			action == SHIBA_WLAN_MNAK ? "mnak " :
			action == SHIBA_WLAN_LINK_STATE ? "link-state " :
			action == SHIBA_WLAN_TRAIN ? "train " :
			action == SHIBA_WLAN_ROUTE ? "route " :
			action == SHIBA_WLAN_ID ? "id " :
			action == SHIBA_WLAN_HEADER ? "header " :
			action == SHIBA_WLAN_INVENTORY ? "inventory " :
			action == SHIBA_WLAN_CAPS ? "caps " :
			action == SHIBA_WLAN_ROM ? "rom " :
			action == SHIBA_WLAN_ROM_SIZE ? "rom-size " :
			action == SHIBA_WLAN_EXTCFG ? "extcfg " :
			action == SHIBA_WLAN_EXTCAPS ? "extcaps " :
			action == SHIBA_WLAN_L1SS ? "l1ss " :
			action == SHIBA_WLAN_PCIE_CTL ? "pcie-ctl " :
			action == SHIBA_WLAN_RCB ? "rcb " :
			action == SHIBA_WLAN_EP_INTX ? "ep-intx " :
			action == SHIBA_WLAN_COMMON_CLOCK ? "common-clock " :
			action == SHIBA_WLAN_RETRAIN ? "retrain " :
			action == SHIBA_WLAN_PCI_READ ? "pci-read " :
			action == SHIBA_WLAN_EP_SCAN ? "pci-read " :
			action == SHIBA_WLAN_LIVE_SCAN ? "pci-read " :
			action == SHIBA_WLAN_CLAIM ? "pci-read " :
			action == SHIBA_WLAN_MATCH ? "pci-read " :
			action == SHIBA_WLAN_OWNED_LAYOUT ? "pci-read " :
			action == SHIBA_WLAN_OWNED_DECODE ? "pci-read " :
			action == SHIBA_WLAN_OWNED_CHIPID ? "pci-read " :
			action == SHIBA_WLAN_LIVE_CONFIG ? "pci-read " :
			action == SHIBA_WLAN_PCI_EXT ? "pci-ext " :
			action == SHIBA_WLAN_PCI_VC ? "pci-vc " :
			action == SHIBA_WLAN_PME ? "pme " :
			action == SHIBA_WLAN_SELECTOR ? "selector " :
			action == SHIBA_WLAN_PAGE ? "page " :
			action == SHIBA_WLAN_CHIPID ? "chipid " :
			action == SHIBA_WLAN_EROM ? "erom " :
			action == SHIBA_WLAN_OOBR ? "oobr " :
			action == SHIBA_WLAN_COREINFO ? "coreinfo " :
			action == SHIBA_WLAN_EROM1 ? "erom1 " :
			action == SHIBA_WLAN_EROM2 ? "erom2 " :
			action == SHIBA_WLAN_EROM2_CORES ? "erom2-cores " :
			action == SHIBA_WLAN_OOBR_CORES ? "oobr-cores " :
			action == SHIBA_WLAN_BARS ? "bars " :
			action == SHIBA_WLAN_ASSIGN ? "assign " :
			action == SHIBA_WLAN_LAYOUT ? "layout " :
			action == SHIBA_WLAN_DECODE ? "decode " :
			action == SHIBA_WLAN_WINDOWS ? "windows " :
			action == SHIBA_WLAN_QCH ? "qch " :
			action == SHIBA_WLAN_PENDING ? "pending " :
			action == SHIBA_WLAN_LINKDOWN ? "linkdown " :
			action == SHIBA_WLAN_MODE ? "mode " :
			action == SHIBA_WLAN_RELEASE ? "release " :
			action == SHIBA_WLAN_RETAIN ? "retain " :
			action == SHIBA_WLAN_SEQUENCE ? "sequence " :
			action == SHIBA_WLAN_RESET ? "reset " :
			action == SHIBA_WLAN_CAL ? "cal " : "", final_pmu);
	else if (!ret && clkreq)
		pr_info("CLKREQ mux=0/2/0 input=1/0/0/1 fields=5 checks=13 PERST=0 pmu=000000c0\n");
	else if (!ret)
		pr_info("WL_REG_ON output=0/1/0 input=0 PERST=0 pmu=000000c0 checks=21\n");
	return ret;
}
#endif

static int shiba_wlan_perst_test(struct device *port, const struct shiba_wlan_elbi *elbi,
				enum shiba_wlan_action action)
{
	struct gpio_desc *perst, *enable;
	int ret, restore;

#ifndef CONFIG_SHIBA_WLAN_PHY_TEST
	if (action != SHIBA_WLAN_PERST)
		return -EOPNOTSUPP;
#endif
	if (!elbi || elbi->ltssm_enable || elbi->linkdown_reset || elbi->soft_reset != 0xf ||
	    !shiba_wlan_gpio_layout(port->of_node))
		return -ENODEV;

	/* Both stock specifiers use flag 1. Check and drive physical levels. */
	enable = gpiod_get(port, "pcie,wlan", GPIOD_ASIS);
	if (IS_ERR(enable))
		return PTR_ERR(enable);
	perst = gpiod_get(port, NULL, GPIOD_ASIS);
	if (IS_ERR(perst)) {
		ret = PTR_ERR(perst);
		goto put_enable;
	}
	ret = shiba_wlan_low(enable, GPIO_LINE_DIRECTION_IN);
	if (!ret)
		ret = shiba_wlan_low(perst, GPIO_LINE_DIRECTION_IN);
	if (ret)
		goto put_perst;

#ifdef CONFIG_SHIBA_WLAN_PHY_TEST
	if (action == SHIBA_WLAN_POWER || action == SHIBA_WLAN_CLKREQ ||
	    shiba_powered_action(action) != SHIBA_WLAN_OBSERVE) {
		struct gpio_desc *clkreq = NULL;

		if (action != SHIBA_WLAN_POWER) {
			clkreq = shiba_clkreq_claim(port, perst, enable);
			if (IS_ERR(clkreq)) {
				ret = PTR_ERR(clkreq);
				goto put_perst;
			}
		}
		ret = shiba_wlan_power_trial(port, perst, enable, clkreq,
					     shiba_powered_action(action));
		if (clkreq)
			gpiochip_free_own_desc(clkreq);
		goto put_perst;
	}
#endif
	ret = gpiod_direction_output_raw(perst, 0);
	if (!ret)
		ret = shiba_wlan_low(perst, GPIO_LINE_DIRECTION_OUT);
	if (!ret) {
		msleep(100);
		ret = shiba_wlan_low(perst, GPIO_LINE_DIRECTION_OUT);
		if (!ret)
			ret = shiba_wlan_low(enable, GPIO_LINE_DIRECTION_IN);
	}
#ifdef CONFIG_SHIBA_WLAN_PHY_TEST
	if (!ret && action != SHIBA_WLAN_PERST)
		ret = shiba_wlan_phy_trial(port, perst, enable, NULL, action);
#endif
	/* Also restore if the output request failed partway through. */
	restore = gpiod_direction_input(perst);
	if (!restore)
		restore = shiba_wlan_low(perst, GPIO_LINE_DIRECTION_IN);
	if (restore) {
		pr_err("PERST input restore failed: %d\n", restore);
		ret = restore;
	}
put_perst:
	gpiod_put(perst);
put_enable:
	gpiod_put(enable);
	return ret;
}

static int shiba_wlan_capture(struct device *port, struct device *ufs,
			      struct shiba_wlan_clocks *sample, struct shiba_wlan_elbi *elbi,
			      enum shiba_wlan_action action)
{
	int ret = -EBUSY;

	if (!device_trylock(port))
		return -EBUSY;
	if (port->driver || !device_trylock(ufs))
		goto unlock_port;
	if (!ufs->driver || strcmp(ufs->driver->name, "exynos-ufshc"))
		goto unlock_ufs;
	/* Never wake UFS for a measurement or ask it to suspend afterwards. */
	ret = pm_runtime_get_if_active(ufs);
	if (ret > 0) {
		ret = shiba_wlan_clock_pair(port, sample, elbi, action == SHIBA_WLAN_SETUP);
		if (!ret && action != SHIBA_WLAN_OBSERVE && action != SHIBA_WLAN_SETUP)
			ret = shiba_wlan_perst_test(port, elbi, action);
		pm_runtime_put_noidle(ufs);
	} else if (!ret) {
		ret = -EAGAIN;
	}
unlock_ufs:
	device_unlock(ufs);
unlock_port:
	device_unlock(port);
	return ret;
}

static struct device *shiba_wlan_device(const char *path, const char *compatible)
{
	struct device_node *np __free(device_node) = of_find_node_by_path(path);

	if (!np || !of_device_is_available(np) || !of_device_is_compatible(np, compatible))
		return NULL;
	return bus_find_device_by_of_node(&platform_bus_type, np);
}

static int shiba_wlan_sample(struct shiba_wlan_clocks *sample, struct shiba_wlan_elbi *elbi,
			     enum shiba_wlan_action action)
{
	struct device *port __free(put_device) =
		shiba_wlan_device("/pcie@13120000", "samsung,exynos-pcie-rc");
	struct device *ufs __free(put_device) =
		shiba_wlan_device("/shiba-ufs-handoff/ufs@13200000", "google,zumapro-ufs");

	if (!port || !ufs)
		return -ENODEV;
	return shiba_wlan_capture(port, ufs, sample, elbi, action);
}

static int shiba_wlan_clocks_show(struct seq_file *s, void *unused)
{
	struct shiba_wlan_clocks sample;
	unsigned int i;
	int ret;

	ret = shiba_wlan_sample(&sample, NULL, SHIBA_WLAN_OBSERVE);
	if (ret)
		return ret;
	seq_printf(s, "top_noc %08x %08x %08x\n", sample.top.noc_mux,
		   sample.top.noc_div, sample.top.noc_gate);
	seq_printf(s, "top_pcie %08x %08x %08x\n", sample.top.pcie_mux,
		   sample.top.pcie_div, sample.top.pcie_gate);
	for (i = 0; i < ARRAY_SIZE(shiba_hsi2_regs); i++)
		seq_printf(s, "%s %08x\n", shiba_hsi2_regs[i].name, sample.local[i]);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(shiba_wlan_clocks);

static int shiba_wlan_elbi_show(struct seq_file *s, void *unused)
{
	struct shiba_wlan_clocks clocks;
	struct shiba_wlan_elbi elbi;
	int ret;

	ret = shiba_wlan_sample(&clocks, &elbi, SHIBA_WLAN_OBSERVE);
	if (ret)
		return ret;
	seq_printf(s, "ltssm_enable %08x\nlinkdown_reset %08x\nsoft_reset %08x\n",
		   elbi.ltssm_enable, elbi.linkdown_reset, elbi.soft_reset);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(shiba_wlan_elbi);

#ifdef CONFIG_SHIBA_WLAN_PHY_TEST
static int shiba_wlan_setup_show(struct seq_file *s, void *unused)
{
	struct shiba_wlan_clocks clocks;
	struct shiba_wlan_elbi elbi;
	int ret;

	ret = shiba_wlan_sample(&clocks, &elbi, SHIBA_WLAN_SETUP);
	if (ret)
		return ret;
	seq_printf(s, "device_type %08x\nslv_pend_sel_nak %08x\n",
		   elbi.device_type, elbi.slv_pend_sel_nak);
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
	seq_printf(s, "exit_mode %08x\n", elbi.exit_mode);
#endif
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(shiba_wlan_setup);
#endif

static int shiba_wlan_trigger(enum shiba_wlan_action action, u64 value)
{
	static atomic_t attempted = ATOMIC_INIT(0);
	struct shiba_wlan_clocks clocks;
	struct shiba_wlan_elbi elbi;
	int ret;

	if (value != 1)
		return -EINVAL;
	if (atomic_xchg(&attempted, 1))
		return -EALREADY;
	ret = shiba_wlan_sample(&clocks, &elbi, action);
	if (!ret)
		pr_info("PERST input-low, output-low, input-low verified\n");
	else if (action != SHIBA_WLAN_PERST)
		pr_err("PHY trial failed: %d\n", ret);
	return ret;
}

static int shiba_wlan_perst_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_PERST, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_perst_fops, NULL, shiba_wlan_perst_set, "%llu\n");

#ifdef CONFIG_SHIBA_WLAN_PHY_TEST
static int shiba_wlan_phy_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_PHY, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_phy_fops, NULL, shiba_wlan_phy_set, "%llu\n");

static int shiba_wlan_pll_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_PLL, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_pll_fops, NULL, shiba_wlan_pll_set, "%llu\n");

static int shiba_wlan_state_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_PHY_STATE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_state_fops, NULL, shiba_wlan_state_set, "%llu\n");

static int shiba_wlan_level_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_LEVEL, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_level_fops, NULL, shiba_wlan_level_set, "%llu\n");

static int shiba_wlan_joint_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_JOINT, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_joint_fops, NULL, shiba_wlan_joint_set, "%llu\n");

static int shiba_wlan_input_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_INPUT, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_input_fops, NULL, shiba_wlan_input_set, "%llu\n");

static int shiba_wlan_gate_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_GATE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_gate_fops, NULL, shiba_wlan_gate_set, "%llu\n");

static int shiba_wlan_source_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_SOURCE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_source_fops, NULL, shiba_wlan_source_set, "%llu\n");

static int shiba_wlan_reset_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_RESET, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_reset_fops, NULL, shiba_wlan_reset_set, "%llu\n");

static int shiba_wlan_down_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_DOWN, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_down_fops, NULL, shiba_wlan_down_set, "%llu\n");

static int shiba_wlan_cal_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_CAL, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_cal_fops, NULL, shiba_wlan_cal_set, "%llu\n");

static int shiba_wlan_l2_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_L2, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_l2_fops, NULL, shiba_wlan_l2_set, "%llu\n");

static int shiba_wlan_exit_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_EXIT, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_exit_fops, NULL, shiba_wlan_exit_set, "%llu\n");

static int shiba_wlan_gating_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_GATING, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_gating_fops, NULL, shiba_wlan_gating_set, "%llu\n");

static int shiba_wlan_cap_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_DBI_CAP, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_cap_fops, NULL, shiba_wlan_cap_set, "%llu\n");

static int shiba_wlan_eq_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_DBI_EQ, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_eq_fops, NULL, shiba_wlan_eq_set, "%llu\n");

static int shiba_wlan_cal_eq_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_CAL_EQ, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_cal_eq_fops, NULL, shiba_wlan_cal_eq_set, "%llu\n");

static int shiba_wlan_eq_cycle_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_EQ_CYCLE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_eq_cycle_fops, NULL, shiba_wlan_eq_cycle_set, "%llu\n");

static int shiba_wlan_hold_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_L2_HOLD, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_hold_fops, NULL, shiba_wlan_hold_set, "%llu\n");

static int shiba_wlan_sequence_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_SEQUENCE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_sequence_fops, NULL, shiba_wlan_sequence_set, "%llu\n");

static int shiba_wlan_power_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_POWER, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_power_fops, NULL, shiba_wlan_power_set, "%llu\n");

static int shiba_wlan_clkreq_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_CLKREQ, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_clkreq_fops, NULL, shiba_wlan_clkreq_set, "%llu\n");

static int shiba_wlan_powered_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_POWERED_SOURCE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_powered_fops, NULL, shiba_wlan_powered_set, "%llu\n");

static int shiba_wlan_powered_reset_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_POWERED_RESET, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_powered_reset_fops, NULL,
			 shiba_wlan_powered_reset_set, "%llu\n");

static int shiba_wlan_powered_cal_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_POWERED_CAL, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_powered_cal_fops, NULL,
			 shiba_wlan_powered_cal_set, "%llu\n");

static int shiba_wlan_powered_sequence_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_POWERED_SEQUENCE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_powered_sequence_fops, NULL,
			 shiba_wlan_powered_sequence_set, "%llu\n");
#ifdef CONFIG_SHIBA_WLAN_RETAIN_TEST
static int shiba_wlan_retain_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_RETAIN, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_retain_fops, NULL, shiba_wlan_retain_set, "%llu\n");
#endif
#ifdef CONFIG_SHIBA_WLAN_RELEASE_TEST
static int shiba_wlan_release_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_RELEASE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_release_fops, NULL, shiba_wlan_release_set, "%llu\n");

static int shiba_wlan_mode_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_MODE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_mode_fops, NULL, shiba_wlan_mode_set, "%llu\n");

static int shiba_wlan_linkdown_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_LINKDOWN, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_linkdown_fops, NULL, shiba_wlan_linkdown_set, "%llu\n");

static int shiba_wlan_pending_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_PENDING, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_pending_fops, NULL, shiba_wlan_pending_set, "%llu\n");

static int shiba_wlan_qch_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_QCH, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_qch_fops, NULL, shiba_wlan_qch_set, "%llu\n");

static int shiba_wlan_mnak_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_MNAK, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_mnak_fops, NULL, shiba_wlan_mnak_set, "%llu\n");

static int shiba_wlan_root_port_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_ROOT_PORT, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_root_port_fops, NULL, shiba_wlan_root_port_set, "%llu\n");

static int shiba_wlan_port_cal_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_PORT_CAL, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_port_cal_fops, NULL, shiba_wlan_port_cal_set, "%llu\n");

static int shiba_wlan_bridge_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_BRIDGE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_bridge_fops, NULL, shiba_wlan_bridge_set, "%llu\n");

static int shiba_wlan_atu_stage_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_ATU_STAGE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_atu_stage_fops, NULL, shiba_wlan_atu_stage_set, "%llu\n");

static int shiba_wlan_atu_toggle_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_ATU_TOGGLE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_atu_toggle_fops, NULL, shiba_wlan_atu_toggle_set, "%llu\n");

static int shiba_wlan_bridge_mem_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_BRIDGE_MEM, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_bridge_mem_fops, NULL, shiba_wlan_bridge_mem_set, "%llu\n");

static int shiba_wlan_bridge_size_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_BRIDGE_SIZE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_bridge_size_fops, NULL, shiba_wlan_bridge_size_set, "%llu\n");

static int shiba_wlan_bridge_serr_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_BRIDGE_SERR, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_bridge_serr_fops, NULL, shiba_wlan_bridge_serr_set, "%llu\n");

static int shiba_wlan_bridge_rrs_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_BRIDGE_RRS, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_bridge_rrs_fops, NULL, shiba_wlan_bridge_rrs_set, "%llu\n");

static int shiba_wlan_bridge_intx_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_BRIDGE_INTX, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_bridge_intx_fops, NULL, shiba_wlan_bridge_intx_set, "%llu\n");

static int shiba_wlan_port_timing_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_PORT_TIMING, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_port_timing_fops, NULL, shiba_wlan_port_timing_set, "%llu\n");

static int shiba_wlan_link_state_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_LINK_STATE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_link_state_fops, NULL, shiba_wlan_link_state_set, "%llu\n");

static int shiba_wlan_train_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_TRAIN, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_train_fops, NULL, shiba_wlan_train_set, "%llu\n");

static int shiba_wlan_route_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_ROUTE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_route_fops, NULL, shiba_wlan_route_set, "%llu\n");

static int shiba_wlan_id_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_ID, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_id_fops, NULL, shiba_wlan_id_set, "%llu\n");

static int shiba_wlan_header_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_HEADER, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_header_fops, NULL, shiba_wlan_header_set, "%llu\n");

static int shiba_wlan_inventory_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_INVENTORY, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_inventory_fops, NULL, shiba_wlan_inventory_set, "%llu\n");

static int shiba_wlan_caps_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_CAPS, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_caps_fops, NULL, shiba_wlan_caps_set, "%llu\n");

static int shiba_wlan_rom_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_ROM, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_rom_fops, NULL, shiba_wlan_rom_set, "%llu\n");

static int shiba_wlan_rom_size_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_ROM_SIZE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_rom_size_fops, NULL, shiba_wlan_rom_size_set, "%llu\n");

static int shiba_wlan_extcfg_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_EXTCFG, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_extcfg_fops, NULL, shiba_wlan_extcfg_set, "%llu\n");

static int shiba_wlan_extcaps_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_EXTCAPS, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_extcaps_fops, NULL, shiba_wlan_extcaps_set, "%llu\n");

static int shiba_wlan_l1ss_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_L1SS, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_l1ss_fops, NULL, shiba_wlan_l1ss_set, "%llu\n");

static int shiba_wlan_pcie_ctl_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_PCIE_CTL, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_pcie_ctl_fops, NULL, shiba_wlan_pcie_ctl_set, "%llu\n");

static int shiba_wlan_rcb_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_RCB, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_rcb_fops, NULL, shiba_wlan_rcb_set, "%llu\n");

static int shiba_wlan_ep_intx_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_EP_INTX, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_ep_intx_fops, NULL, shiba_wlan_ep_intx_set, "%llu\n");

static int shiba_wlan_common_clock_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_COMMON_CLOCK, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_common_clock_fops, NULL, shiba_wlan_common_clock_set, "%llu\n");

static int shiba_wlan_retrain_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_RETRAIN, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_retrain_fops, NULL, shiba_wlan_retrain_set, "%llu\n");

static int shiba_wlan_pci_read_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_PCI_READ, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_pci_read_fops, NULL, shiba_wlan_pci_read_set, "%llu\n");

static int shiba_wlan_pci_trigger(enum shiba_wlan_action action, u64 value)
{
	/* Fail before claiming pins or powering the radio. The stub for
	 * kernels without ASPM also returns false.
	 */
	if (!IS_ENABLED(CONFIG_PCIEASPM) || pcie_aspm_support_enabled())
		return -EOPNOTSUPP;
	return shiba_wlan_trigger(action, value);
}

static int shiba_wlan_pci_ext_set(void *unused, u64 value)
{
	return shiba_wlan_pci_trigger(SHIBA_WLAN_PCI_EXT, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_pci_ext_fops, NULL, shiba_wlan_pci_ext_set, "%llu\n");

static int shiba_wlan_pci_vc_set(void *unused, u64 value)
{
	return shiba_wlan_pci_trigger(SHIBA_WLAN_PCI_VC, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_pci_vc_fops, NULL, shiba_wlan_pci_vc_set, "%llu\n");

static int shiba_wlan_root_setup_set(void *unused, u64 value)
{
	return shiba_wlan_pci_trigger(SHIBA_WLAN_ROOT_SETUP, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_root_setup_fops, NULL, shiba_wlan_root_setup_set, "%llu\n");

static int shiba_wlan_root_scan_set(void *unused, u64 value)
{
	int ret = shiba_wlan_pci_trigger(SHIBA_WLAN_ROOT_SCAN, value);

	return ret ?: shiba_root_enumerate();
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_root_scan_fops, NULL, shiba_wlan_root_scan_set, "%llu\n");

static int shiba_wlan_ep_scan_set(void *unused, u64 value)
{
	int ret = shiba_wlan_pci_trigger(SHIBA_WLAN_EP_SCAN, value);

	return ret ?: shiba_root_enumerate();
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_ep_scan_fops, NULL, shiba_wlan_ep_scan_set, "%llu\n");

static bool shiba_decode_pending(const struct shiba_phy_io *regs)
{
	return regs->decode_pending;
}

static int shiba_run_live_scan(enum shiba_wlan_action action, u64 value)
{
	bool direct = action == SHIBA_WLAN_LIVE_CONFIG;
	bool match = action == SHIBA_WLAN_MATCH || action == SHIBA_WLAN_OWNED_LAYOUT;
	int ret;

	/* Acquire before the port and UFS locks. Even a failed scan
	 * tears down both temporary buses before returning the route.
	 */
	pci_lock_rescan_remove();
	ret = shiba_wlan_pci_trigger(action, value);
	if (!ret && (!shiba_root.removed || !shiba_ep.removed))
		ret = -EIO;
	if (!ret)
		pr_info("Live scan id=444414e4 class=02800003 cfg=256 reads=%u/%u setup=15/18 stop=ep/root buses=1/0 hw_writes=%u removed=1\n",
			shiba_root.reads, shiba_ep.reads,
			shiba_config.stores[0] + shiba_config.stores[1]);
	if (!ret && (action == SHIBA_WLAN_CLAIM || match))
		pr_info("PCI claim window=60000000-605fffff bars=60400000/60000000/60500000 sizes=00010000/00400000/00100000 decode=0 mmap=0 released=3/1/1\n");
	if (!ret && match)
		pr_info("PCI match bars=60400004/60000004/6050000c writes=3/3 decode=0 restored=1\n");
	if (!ret && action == SHIBA_WLAN_OWNED_LAYOUT)
		pr_info("PCI owned layout=60506000 atu1=60000000/605fffff/60000000 enable=0/1/0 cmd=0/0 reads=88 restored=1\n");
	if (!ret && (action == SHIBA_WLAN_OWNED_DECODE || action == SHIBA_WLAN_OWNED_CHIPID ||
		     direct)) {
		pr_info("PCI claim window=60000000-605fffff bars=60400000/60000000/60500000 sizes=00010000/00400000/00100000 decode=cycle mmap=0 released=3/1/1\n");
		pr_info("PCI match bars=60400004/60000004/6050000c writes=3/3 decode=cycle restored=1\n");
		pr_info("PCI owned layout=60506000 atu1=60000000/605fffff/60000000 enable=0/1/0 cmd=cycle reads=120 restored=1\n");
		pr_info("PCI owned decode ep=0/2/2/2/0 bridge=0/0/2/0/0 width=16 writes=4 restored=1\n");
		if (action == SHIBA_WLAN_OWNED_CHIPID || direct)
			pr_info("PCI owned chipid=60034398 selector=18001000/18000000/18001000 addr=60400000 reads=1 writes=0 unmapped=1\n");
		if (direct)
			pr_info("PCI live config root=%u ep=%u pmcsr=0008/4108/4008/4108 w1c=0 undo=%u restored=1\n",
				shiba_config.stores[0], shiba_config.stores[1], shiba_config.undos);
	}
	pci_unlock_rescan_remove();
	return ret;
}

static int shiba_wlan_owned_layout_set(void *unused, u64 value)
{
	return shiba_run_live_scan(SHIBA_WLAN_OWNED_LAYOUT, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_owned_layout_fops, NULL, shiba_wlan_owned_layout_set, "%llu\n");

static int shiba_wlan_owned_decode_set(void *unused, u64 value)
{
	return shiba_run_live_scan(SHIBA_WLAN_OWNED_DECODE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_owned_decode_fops, NULL, shiba_wlan_owned_decode_set, "%llu\n");

static int shiba_wlan_owned_chipid_set(void *unused, u64 value)
{
	return shiba_run_live_scan(SHIBA_WLAN_OWNED_CHIPID, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_owned_chipid_fops, NULL, shiba_wlan_owned_chipid_set, "%llu\n");

static int shiba_wlan_live_config_set(void *unused, u64 value)
{
	return shiba_run_live_scan(SHIBA_WLAN_LIVE_CONFIG, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_live_config_fops, NULL, shiba_wlan_live_config_set, "%llu\n");

static int shiba_wlan_match_set(void *unused, u64 value)
{
	return shiba_run_live_scan(SHIBA_WLAN_MATCH, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_match_fops, NULL, shiba_wlan_match_set, "%llu\n");

static int shiba_wlan_claim_set(void *unused, u64 value)
{
	return shiba_run_live_scan(SHIBA_WLAN_CLAIM, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_claim_fops, NULL, shiba_wlan_claim_set, "%llu\n");

static int shiba_wlan_live_scan_set(void *unused, u64 value)
{
	return shiba_run_live_scan(SHIBA_WLAN_LIVE_SCAN, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_live_scan_fops, NULL, shiba_wlan_live_scan_set, "%llu\n");

static int shiba_wlan_pme_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_PME, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_pme_fops, NULL, shiba_wlan_pme_set, "%llu\n");

static int shiba_wlan_selector_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_SELECTOR, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_selector_fops, NULL, shiba_wlan_selector_set, "%llu\n");

static int shiba_wlan_page_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_PAGE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_page_fops, NULL, shiba_wlan_page_set, "%llu\n");

static int shiba_wlan_chipid_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_CHIPID, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_chipid_fops, NULL, shiba_wlan_chipid_set, "%llu\n");

static int shiba_wlan_erom_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_EROM, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_erom_fops, NULL, shiba_wlan_erom_set, "%llu\n");

static int shiba_wlan_oobr_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_OOBR, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_oobr_fops, NULL, shiba_wlan_oobr_set, "%llu\n");

static int shiba_wlan_coreinfo_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_COREINFO, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_coreinfo_fops, NULL, shiba_wlan_coreinfo_set, "%llu\n");

static int shiba_wlan_erom1_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_EROM1, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_erom1_fops, NULL, shiba_wlan_erom1_set, "%llu\n");

static int shiba_wlan_erom2_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_EROM2, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_erom2_fops, NULL, shiba_wlan_erom2_set, "%llu\n");

static int shiba_wlan_erom2_cores_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_EROM2_CORES, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_erom2_cores_fops, NULL, shiba_wlan_erom2_cores_set, "%llu\n");

static int shiba_wlan_oobr_cores_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_OOBR_CORES, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_oobr_cores_fops, NULL,
			 shiba_wlan_oobr_cores_set, "%llu\n");

static int shiba_wlan_bars_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_BARS, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_bars_fops, NULL, shiba_wlan_bars_set, "%llu\n");

static int shiba_wlan_assign_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_ASSIGN, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_assign_fops, NULL, shiba_wlan_assign_set, "%llu\n");

static int shiba_wlan_layout_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_LAYOUT, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_layout_fops, NULL, shiba_wlan_layout_set, "%llu\n");

static int shiba_wlan_decode_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_DECODE, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_decode_fops, NULL, shiba_wlan_decode_set, "%llu\n");

static int shiba_wlan_windows_set(void *unused, u64 value)
{
	return shiba_wlan_trigger(SHIBA_WLAN_WINDOWS, value);
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_wlan_windows_fops, NULL, shiba_wlan_windows_set, "%llu\n");
#endif
#endif

#ifdef CONFIG_SHIBA_WLAN_HOST
#include "shiba-wlan-link.h"
#include "shiba-wlan-host.h"
#endif
