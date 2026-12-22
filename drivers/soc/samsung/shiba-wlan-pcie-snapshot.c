// SPDX-License-Identifier: GPL-2.0-only
/* Observe the inherited WLAN port without claiming its pins or clocks. */
#define pr_fmt(fmt) "shiba-wlan-pcie: " fmt

#include <linux/init.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/soc/samsung/exynos-pmu.h>
#include <linux/soc/samsung/exynos-regs-pmu.h>

#define ZUMA_PCIE_PHY_BYPASS	BIT(0)

static bool __init shiba_cell(struct device_node *np, const char *key, u32 want)
{
	u32 value;

	return of_property_count_u32_elems(np, key) == 1 &&
	       !of_property_read_u32(np, key, &value) && value == want;
}

static bool __init shiba_wlan_port(struct device_node *np)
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

static bool __init shiba_wlan_resources(struct platform_device *pdev)
{
	static const struct shiba_wlan_block blocks[] __initconst = {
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

static int __init shiba_wlan_snapshot(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct device_node *pmu __free(device_node) =
		of_parse_phandle(np, "samsung,syscon-phandle", 0);
	struct resource res;
	struct regmap *map;
	unsigned int val;
	int ret;

	guard(device)(&pdev->dev);
	if (pdev->dev.driver)
		return -EBUSY;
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
	ret = regmap_read(map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &val);
	if (ret)
		return ret;

	pr_info("channel 1 resources verified, PHY isolation %s\n",
		val & ZUMA_PCIE_PHY_BYPASS ? "bypassed" : "enabled");
	return 0;
}

static int __init shiba_wlan_init(void)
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
	if (ret)
		pr_warn("snapshot unavailable: %pe\n", ERR_PTR(ret));
	return ret;
}
late_initcall(shiba_wlan_init);
