// SPDX-License-Identifier: GPL-2.0-only
/* Pixel 8 MP bootloader scanout for a stock device tree. */
#define pr_fmt(fmt) "shiba-stock-simplefb: " fmt

#include <linux/init.h>
#include <linux/ioport.h>
#include <linux/libfdt.h>
#include <linux/memblock.h>
#include <linux/mm.h>
#include <linux/of_fdt.h>
#include <linux/platform_data/simplefb.h>
#include <linux/platform_device.h>
#include <linux/soc/samsung/shiba.h>

#define SHIBA_SPLASH_BASE	0xfac00000
#define SHIBA_SPLASH_WIDTH	1080
#define SHIBA_SPLASH_HEIGHT	2400
#define SHIBA_SPLASH_STRIDE	(SHIBA_SPLASH_WIDTH * 4)
#define SHIBA_SPLASH_BYTES	(SHIBA_SPLASH_HEIGHT * SHIBA_SPLASH_STRIDE)

static bool shiba_scanout_reserved __initdata;

#ifdef CONFIG_SHIBA_RAM_DISPLAY
static bool shiba_scanout_bound __initdata;

bool __init shiba_ram_scanout_ready(void)
{
	return shiba_scanout_bound;
}
#endif

/*
 * At this point arm64 has reserved the kernel, initrd and firmware regions,
 * but has not constructed the linear map yet. Only take an entire, free
 * range of normal RAM. Leave DT-provided framebuffers to the OF driver.
 */
void __init shiba_reserve_scanout(void)
{
	const phys_addr_t size = PAGE_ALIGN(SHIBA_SPLASH_BYTES);
	const char *model;

	if (!initial_boot_params ||
	    !of_flat_dt_is_compatible(of_get_flat_dt_root(), "google,ZUMA SHIBA"))
		return;

	model = of_flat_dt_get_machine_name();
	if (!model || strcmp(model, "ZUMA SHIBA MP based on ZUMA"))
		return;
	if (fdt_path_offset(initial_boot_params, "/chosen/framebuffer") != -FDT_ERR_NOTFOUND ||
	    fdt_path_offset(initial_boot_params,
			    "/reserved-memory/splash@fac00000") != -FDT_ERR_NOTFOUND)
		return;

	if (!memblock_is_region_memory(SHIBA_SPLASH_BASE, size) ||
	    !memblock_is_map_memory(SHIBA_SPLASH_BASE) ||
	    memblock_is_region_reserved(SHIBA_SPLASH_BASE, size) ||
	    memblock_mark_nomap(SHIBA_SPLASH_BASE, size)) {
		pr_warn("cannot reserve the inherited scanout\n");
		return;
	}

	shiba_scanout_reserved = true;
	pr_info("excluded %llu bytes at %#x from the linear map\n",
		(unsigned long long)size, SHIBA_SPLASH_BASE);
}

bool __init shiba_scanout_matches(u32 address)
{
	return shiba_scanout_reserved && address == SHIBA_SPLASH_BASE;
}

int __init shiba_register_scanout(void)
{
	const struct simplefb_platform_data data = {
		.width = SHIBA_SPLASH_WIDTH,
		.height = SHIBA_SPLASH_HEIGHT,
		.stride = SHIBA_SPLASH_STRIDE,
		.format = "a8r8g8b8",
	};
	const struct resource res = DEFINE_RES_MEM(SHIBA_SPLASH_BASE,
						   SHIBA_SPLASH_BYTES);
	struct platform_device *pdev;

	if (!shiba_scanout_reserved)
		return -ENODEV;
	pdev = platform_device_register_resndata(NULL, "simple-framebuffer",
						PLATFORM_DEVID_NONE,
						&res, 1, &data, sizeof(data));
#ifdef CONFIG_SHIBA_RAM_DISPLAY
	if (!IS_ERR(pdev)) {
		device_lock(&pdev->dev);
		shiba_scanout_bound = device_is_bound(&pdev->dev);
		device_unlock(&pdev->dev);
	}
#endif
	return PTR_ERR_OR_ZERO(pdev);
}
