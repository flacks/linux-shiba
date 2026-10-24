// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only HSI0 clock observation before Shiba USB2 PHY bring-up.
 *
 * Google soc/gs 057ab18a9cc0e318538b419eafc565a7fbe1d320 supplies
 * cmucal-sfr/node.c and flexpmu_cal_local_zuma.h. Only configuration/status
 * registers are read; no PHY, DWC3, FIFO or interrupt register is accessed.
 * CMU_TOP is borrowed from the qualified PERIC1 provider that calls us.
 * PMU tuples detect observed transitions, not an atomic power-domain hold.
 */

#define pr_fmt(fmt) "shiba-hsi0-snapshot: " fmt

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/regmap.h>
#include <linux/soc/samsung/shiba.h>
#include <linux/timekeeping.h>

#define SHIBA_CMU_TOP	0x26040000
#define SHIBA_CMU_HSI0	0x11000000
#define SHIBA_CMU_SIZE	0x8000

static const unsigned int shiba_hsi0_top_offsets[] = {
	0x014c, 0x0160, 0x018c, 0x01a0, /* SHARED0/1 PLL CON3/8 */
	0x01cc, 0x01e0, 0x020c, 0x0220, /* SHARED2/3 PLL CON3/8 */
	0x024c, 0x0260,		       /* SPARE PLL CON3/8 */
	0x1094, 0x109c,		       /* HSI0 NOC/USB32DRD source muxes */
	0x188c, 0x1894,		       /* NOC/USB32DRD dividers */
	0x20bc, 0x20c4,		       /* NOC/USB32DRD output gates */
};

static const unsigned int shiba_hsi0_offsets[] = {
	0x010c, 0x0120,		/* USB PLL CON3/8 */
	0x0600, 0x0604,		/* ALT user mux CON0/1 */
	0x0620, 0x0624,		/* NOC user mux CON0/1 */
	0x0630, 0x0634,		/* TCXO user mux CON0/1 */
	0x0640, 0x0644,		/* USB20 user mux CON0/1 */
	0x0650, 0x0654,		/* USB32DRD user mux CON0/1 */
	0x1000, 0x1004, 0x1008,	/* NOC, USB20_REF, USB32DRD muxes */
	0x1800, 0x1804, 0x1808, 0x180c, /* NOC_LH, USB, USB32DRD, EUSB dividers */
	0x2000, 0x204c,		/* CMU PCLK and ALT gate */
	0x2080, 0x2090,		/* NOC and EUSB reset synchronizer clocks */
	0x20a0, 0x20a4, 0x20ac,	/* SUBCTL, LINK and USB32DRD reference gates */
	0x20b8, 0x20d8,		/* EUSB control and APB gates */
	0x2004, 0x20dc, 0x20e4,	/* EUSB PHY APB, reference and suspend gates */
	0x3000, 0x30a8, 0x30b8, 0x30bc, 0x30c0, /* REF/PHY/CTL/SUBCTL/LINK QCH */
};

static struct device_node *shiba_hsi0_dt_resource(const char *path,
						  const char *compatible,
						  resource_size_t start,
						  resource_size_t size)
{
	struct device_node *np = of_find_node_by_path(path);
	struct resource res;
	int ret = -EINVAL;

	if (!np)
		return ERR_PTR(-ENODEV);
	if (!of_device_is_available(np) ||
	    !of_device_is_compatible(np, compatible))
		goto fail;
	ret = of_address_to_resource(np, 0, &res);
	if (ret)
		goto fail;
	if (resource_type(&res) != IORESOURCE_MEM || res.start != start ||
	    resource_size(&res) != size) {
		ret = -EINVAL;
		goto fail;
	}
	return np;
fail:
	of_node_put(np);
	return ERR_PTR(ret);
}

static struct regmap *shiba_hsi0_pmu(void)
{
	static const char * const rejected_properties[] = {
		"clocks", "resets", "hwlocks", "reg-io-width",
		"big-endian", "little-endian", "native-endian",
	};
	struct device_node *np;
	struct regmap *map;
	unsigned int i;
	u32 cmu;
	int ret;

	np = shiba_hsi0_dt_resource("/clock-controller@26040000",
				    "samsung,zuma-clock", SHIBA_CMU_TOP,
				    SHIBA_CMU_SIZE);
	if (IS_ERR(np))
		return ERR_PTR(PTR_ERR(np));
	of_node_put(np);
	np = shiba_hsi0_dt_resource("/pd-hsi0@15462A80", "samsung,exynos-pd",
				    0x15462a80, 0x20);
	if (IS_ERR(np))
		return ERR_PTR(PTR_ERR(np));
	ret = of_property_read_u32(np, "cmu_id", &cmu);
	of_node_put(np);
	if (ret || cmu != SHIBA_CMU_HSI0)
		return ERR_PTR(ret ? ret : -EINVAL);
	np = shiba_hsi0_dt_resource("/system-controller@15460000",
				    "samsung,gs101-pmu", 0x15460000, 0x10000);
	if (IS_ERR(np))
		return ERR_PTR(PTR_ERR(np));
	map = ERR_PTR(-EINVAL);
	if (!of_device_is_compatible(np, "syscon"))
		goto put_pmu;
	/* Generic syscon creation may attach clocks, resets and a hardware lock. */
	for (i = 0; i < ARRAY_SIZE(rejected_properties); i++)
		if (of_property_present(np, rejected_properties[i]))
			goto put_pmu;
	map = syscon_node_to_regmap(np);
put_pmu:
	of_node_put(np);
	return map;
}

static int shiba_hsi0_power_read(struct regmap *pmu, u32 values[3])
{
	static const unsigned int offsets[] = { 0x2a80, 0x2a84, 0x3eb0 };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		ret = regmap_read(pmu, offsets[i], &values[i]);
		if (ret)
			return ret;
	}
	return 0;
}

int shiba_hsi0_clock_snapshot(void __iomem *top)
{
	u32 top_values[ARRAY_SIZE(shiba_hsi0_top_offsets)];
	u32 hsi0_values[ARRAY_SIZE(shiba_hsi0_offsets)];
	u32 before[3], after[3];
	void __iomem *hsi0;
	struct regmap *pmu;
	unsigned int i, sample;
	u64 uptime_ms;
	int ret = 0;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	if (!top)
		return -EINVAL;
	pmu = shiba_hsi0_pmu();
	if (IS_ERR(pmu))
		return PTR_ERR(pmu);
	if (!request_mem_region(SHIBA_CMU_HSI0, SHIBA_CMU_SIZE,
				"shiba-hsi0-snapshot"))
		return -EBUSY;
	hsi0 = ioremap(SHIBA_CMU_HSI0, SHIBA_CMU_SIZE);
	if (!hsi0) {
		ret = -ENOMEM;
		goto release;
	}
	for (sample = 0; sample < 2; sample++) {
		if (sample)
			msleep(100);
		ret = shiba_hsi0_power_read(pmu, before);
		if (ret)
			goto unmap;
		if (!(before[0] & BIT(0)) || !(before[1] & BIT(0))) {
			pr_info("sample=%u gate=before configuration=%08x status=%08x utmi=%08x\n",
				sample, before[0], before[1], before[2]);
			ret = -EHOSTDOWN;
			goto unmap;
		}
		uptime_ms = ktime_to_ms(ktime_get_boottime());
		for (i = 0; i < ARRAY_SIZE(top_values); i++)
			top_values[i] = readl(top + shiba_hsi0_top_offsets[i]);
		for (i = 0; i < ARRAY_SIZE(hsi0_values); i++)
			hsi0_values[i] = readl(hsi0 + shiba_hsi0_offsets[i]);
		ret = shiba_hsi0_power_read(pmu, after);
		/* Keep console latency outside the before/read/after observation. */
		pr_info("sample=%u gate=before configuration=%08x status=%08x utmi=%08x\n",
			sample, before[0], before[1], before[2]);
		if (ret)
			goto unmap;
		pr_info("sample=%u gate=after configuration=%08x status=%08x utmi=%08x\n",
			sample, after[0], after[1], after[2]);
		if (memcmp(before, after, sizeof(before))) {
			ret = -EAGAIN;
			goto unmap;
		}
		for (i = 0; i < ARRAY_SIZE(top_values); i++)
			pr_info("sample=%u uptime_ms=%llu block=top offset=%04x value=%08x\n",
				sample, uptime_ms, shiba_hsi0_top_offsets[i], top_values[i]);
		for (i = 0; i < ARRAY_SIZE(hsi0_values); i++)
			pr_info("sample=%u uptime_ms=%llu block=hsi0 offset=%04x value=%08x\n",
				sample, uptime_ms, shiba_hsi0_offsets[i], hsi0_values[i]);
	}
	pr_info("complete; 2 samples, 52 CMU registers; no clock, power or PHY writes\n");
unmap:
	iounmap(hsi0);
release:
	release_mem_region(SHIBA_CMU_HSI0, SHIBA_CMU_SIZE);
	if (ret)
		pr_warn("snapshot incomplete: %d; no state repaired\n", ret);
	return ret;
}
