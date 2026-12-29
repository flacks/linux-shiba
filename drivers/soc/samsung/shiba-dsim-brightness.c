// SPDX-License-Identifier: GPL-2.0-only
/*
 * Pixel 8 Shoreline brightness on the bootloader's active DSI link.
 *
 * The register layout and FIFO protocol come from Google's Zuma display
 * sources (cal_9865/regs-dsim.h, dsim_reg.c and exynos_drm_dsim.c at
 * 5a7677a080329e38b6cdd4c174bfc97c0fb3c627). Leave link, PHY, clocks and
 * DECON under the same handoff configuration.
 */
#define pr_fmt(fmt) "shiba-dsim-brightness: " fmt

#include <linux/backlight.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/soc/samsung/shiba.h>
#include <video/mipi_display.h>

#define DSIM0_BASE			0x19440000
#define DSIM0_SIZE			0x300
#define DSIM0_DPHY_BASE			0x19460100
#define DSIM0_DPHY_SIZE			0x700
#define DSIM_PHY_PLL_STAT0		0x40
#define DSIM_PHY_PLL_LOCK		BIT(0)
#define DSIM_VERSION			0x00
#define DSIM_ZUMA_VERSION		0x02090100
#define DSIM_LINK_STATUS1		0x0c
#define DSIM_LINK_STATUS3		0x14
#define DSIM_DPHY_STATUS		0x1c
#define DSIM_DPHY_ULPS			(BIT(9) | (0xf << 4))
#define DSIM_CLK_CTRL			0x20
#define DSIM_LINK_CLOCKS		(BIT(20) | BIT(17) | BIT(16))
#define DSIM_TIMEOUT			0x28
#define DSIM_ESCMODE			0x2c
#define DSIM_CONFIG			0x4c
#define DSIM_VIDEO_MODE			BIT(18)
#define DSIM_VC_MASK			(3 << 15)
#define DSIM_LANE_MASK			0x7f
#define DSIM_FOUR_LANES			0x7f
#define DSIM_INTSRC			0x50
#define DSIM_RX_DONE			BIT(18)
#define DSIM_BTA_TIMEOUT		BIT(20)
#define DSIM_TX_ERRORS			(BIT(27) | BIT(23) | BIT(22))
#define DSIM_RX_ERRORS			(BIT(21) | BIT(15) | BIT(14))
#define DSIM_PKTHDR			0x58
#define DSIM_BTA			BIT(24)
#define DSIM_PAYLOAD			0x5c
#define DSIM_RXFIFO			0x60
#define DSIM_FIFOCTRL			0x68
#define DSIM_RX_EMPTY			BIT(12)
#define DSIM_TX_EMPTY			(BIT(10) | BIT(8))
#define DSIM_CMD_CONFIG			0x80
#define DSIM_PACKET_GO			(BIT(17) | BIT(16))
#define DSIM_RX_DRAIN_LIMIT		10

/* Normal brightness limits for this Shoreline panel. */
#define SHORELINE_NORMAL_MIN		209
#define SHORELINE_NORMAL_MAX		3514
#define SHORELINE_MAX_DBV		4095

static int shiba_dsim_ready(void __iomem *base, void __iomem *dphy, bool read)
{
	u32 config, pll;
	u32 empty = DSIM_TX_EMPTY | (read ? DSIM_RX_EMPTY : 0);

	if (readl(base + DSIM_VERSION) != DSIM_ZUMA_VERSION)
		return -ENODEV;
	config = readl(base + DSIM_CONFIG);
	if ((config & (DSIM_VIDEO_MODE | DSIM_VC_MASK | DSIM_LANE_MASK)) !=
	    DSIM_FOUR_LANES ||
	    (readl(base + DSIM_CLK_CTRL) & DSIM_LINK_CLOCKS) != DSIM_LINK_CLOCKS ||
	    readl(base + DSIM_DPHY_STATUS) & DSIM_DPHY_ULPS ||
	    readl(base + DSIM_CMD_CONFIG) & DSIM_PACKET_GO)
		return -EOPNOTSUPP;

	/* Zuma uses the PHY lock bit. DSIM schedules SFR commands between frames. */
	pll = readl(dphy + DSIM_PHY_PLL_STAT0);
	if (!(pll & DSIM_PHY_PLL_LOCK)) {
		pr_warn_ratelimited("D-PHY PLL lock absent: %08x\n", pll);
		return -EAGAIN;
	}
	if ((readl(base + DSIM_FIFOCTRL) & empty) != empty)
		return -EBUSY;
	return 0;
}

static int shiba_dsim_response(void __iomem *base, u8 len, u16 *value)
{
	u32 word, data;
	int ret = -EPROTO;

	if (readl(base + DSIM_FIFOCTRL) & DSIM_RX_EMPTY)
		return -ENODATA;

	word = readl(base + DSIM_RXFIFO);
	switch ((u8)word) {
	case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_1BYTE:
		if (len != 1)
			break;
		data = word >> 8;
		ret = 0;
		break;
	case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_2BYTE:
		if (len != 2)
			break;
		data = word >> 8;
		ret = 0;
		break;
	case MIPI_DSI_RX_DCS_LONG_READ_RESPONSE:
		if ((u16)(word >> 8) != len ||
		    readl(base + DSIM_FIFOCTRL) & DSIM_RX_EMPTY)
			break;
		data = readl(base + DSIM_RXFIFO);
		ret = 0;
		break;
	}
	if (ret) {
		pr_warn("unexpected RX header: %08x\n", word);
		return ret;
	}
	if (!(readl(base + DSIM_FIFOCTRL) & DSIM_RX_EMPTY)) {
		word = readl(base + DSIM_RXFIFO);
		if ((u8)word != MIPI_DSI_RX_END_OF_TRANSMISSION ||
		    !(readl(base + DSIM_FIFOCTRL) & DSIM_RX_EMPTY)) {
			pr_warn("unexpected RX trailer: %08x\n", word);
			return -EPROTO;
		}
	}

	/* DSIM puts the first response byte at the low end of the word. */
	*value = len == 1 ? (u8)data : (u8)data << 8 | (u8)(data >> 8);
	return 0;
}

static int shiba_dsim_read_dcs(void __iomem *base, void __iomem *dphy,
			       u8 cmd, u8 len, u16 *value)
{
	const u32 errors = DSIM_TX_ERRORS | DSIM_RX_ERRORS;
	const u32 events = DSIM_RX_DONE | DSIM_BTA_TIMEOUT | errors;
	u32 before, irq;
	int ret;

	ret = shiba_dsim_ready(base, dphy, true);
	if (ret)
		return ret;

	/* W1C only the command status bits used by this transfer. */
	writel(events, base + DSIM_INTSRC);
	before = readl(base + DSIM_INTSRC) & events;
	if (before & (DSIM_RX_DONE | errors))
		return -EBUSY;

	writel(MIPI_DSI_SET_MAXIMUM_RETURN_PACKET_SIZE | len << 8,
	       base + DSIM_PKTHDR);
	writel(DSIM_BTA | MIPI_DSI_DCS_READ | cmd << 8, base + DSIM_PKTHDR);

	/* A turnaround timeout can accompany a completed DCS response. */
	ret = readl_poll_timeout(base + DSIM_INTSRC, irq,
				 irq & (DSIM_RX_DONE | DSIM_TX_ERRORS), 50, 100000);
	writel(irq & events, base + DSIM_INTSRC);
	if (!ret && (irq & errors))
		ret = -EIO;
	if (!ret)
		ret = shiba_dsim_response(base, len, value);

	if (ret) {
		unsigned int i;

		pr_warn("DCS read %#x failed: %d before=%08x irq=%08x fifo=%08x\n",
			cmd, ret, before, irq, readl(base + DSIM_FIFOCTRL));
		for (i = 0; i < DSIM_RX_DRAIN_LIMIT; i++) {
			u32 word;

			if (readl(base + DSIM_FIFOCTRL) & DSIM_RX_EMPTY)
				break;
			word = readl(base + DSIM_RXFIFO);
			pr_warn("discarded RX word %08x\n", word);
		}
	} else if (irq & DSIM_BTA_TIMEOUT) {
		pr_debug("DCS read %#x response=%#x before=%08x irq=%08x\n",
			cmd, *value, before, irq);
	}
	return ret;
}

static int shiba_dsim_get_dbv(void __iomem *base, void __iomem *dphy, u16 *dbv)
{
	int ret;

	ret = shiba_dsim_read_dcs(base, dphy, MIPI_DCS_GET_DISPLAY_BRIGHTNESS, 2, dbv);
	if (ret)
		return ret;
	return *dbv <= SHORELINE_MAX_DBV ? 0 : -ERANGE;
}

static int shiba_dsim_set_dbv(void __iomem *base, void __iomem *dphy, u16 dbv)
{
	u32 payload = MIPI_DCS_SET_DISPLAY_BRIGHTNESS | (dbv & 0xff00) |
		      (u32)(dbv & 0xff) << 16;
	u32 fifo, irq;
	int ret;

	ret = shiba_dsim_ready(base, dphy, false);
	if (ret)
		return ret;

	writel(DSIM_TX_ERRORS, base + DSIM_INTSRC);
	writel(payload, base + DSIM_PAYLOAD);
	writel(MIPI_DSI_DCS_LONG_WRITE | 3 << 8, base + DSIM_PKTHDR);
	ret = readl_poll_timeout(base + DSIM_FIFOCTRL, fifo,
				 (fifo & DSIM_TX_EMPTY) == DSIM_TX_EMPTY, 50, 50000);
	irq = readl(base + DSIM_INTSRC) & DSIM_TX_ERRORS;
	if (irq)
		writel(irq, base + DSIM_INTSRC);
	return ret ?: (irq ? -EIO : 0);
}

static int shiba_dsim_dim(void __iomem *base, void __iomem *dphy)
{
	u16 original, dimmed, observed;
	int ret, restore;

	ret = shiba_dsim_get_dbv(base, dphy, &original);
	if (ret)
		return ret;
	if (original <= SHORELINE_NORMAL_MIN || original > SHORELINE_NORMAL_MAX)
		return -ERANGE;
	dimmed = original - min_t(u16, original / 4, 512);
	if (dimmed < SHORELINE_NORMAL_MIN)
		dimmed = SHORELINE_NORMAL_MIN;

	ret = shiba_dsim_set_dbv(base, dphy, dimmed);
	if (!ret) {
		ret = shiba_dsim_get_dbv(base, dphy, &observed);
		if (!ret && observed != dimmed)
			ret = -EIO;
		if (!ret) {
			pr_info("dimmed %u -> %u for five seconds\n", original, dimmed);
			msleep(5000);
		}
	}

	/* Restore even when a dimming transfer or its readback failed. */
	restore = shiba_dsim_set_dbv(base, dphy, original);
	if (!restore) {
		restore = shiba_dsim_get_dbv(base, dphy, &observed);
		if (!restore && observed != original)
			restore = -EIO;
	}
	if (restore)
		pr_warn("brightness restore to %u failed: %d\n", original, restore);
	else
		pr_info("restored brightness %u\n", original);
	return restore ?: ret;
}

struct shiba_dsim {
	void __iomem *base;
	void __iomem *dphy;
	struct mutex lock;
#ifdef CONFIG_SHIBA_RAM_DISPLAY
	u16 inherited;
	bool restore_pending;
#endif
};

static int shiba_dsim_brightness_read(struct shiba_dsim *dsim)
{
	u16 dbv;
	int ret;

	mutex_lock(&dsim->lock);
	ret = shiba_dsim_get_dbv(dsim->base, dsim->dphy, &dbv);
	mutex_unlock(&dsim->lock);
	return ret ? ret : dbv;
}

static int shiba_backlight_get(struct backlight_device *bd)
{
	return shiba_dsim_brightness_read(bl_get_data(bd));
}

static int shiba_backlight_update(struct backlight_device *bd)
{
	struct shiba_dsim *dsim = bl_get_data(bd);
	int target = backlight_get_brightness(bd);
	u16 observed;
	int ret;

	mutex_lock(&dsim->lock);
	ret = shiba_dsim_get_dbv(dsim->base, dsim->dphy, &observed);
	if (ret || observed == target)
		goto out;
	ret = shiba_dsim_set_dbv(dsim->base, dsim->dphy, target);
	if (!ret) {
		ret = shiba_dsim_get_dbv(dsim->base, dsim->dphy, &observed);
		if (!ret && observed != target)
			ret = -EIO;
	}
out:
	mutex_unlock(&dsim->lock);
	return ret;
}

static const struct backlight_ops shiba_backlight_ops = {
	.get_brightness = shiba_backlight_get,
	.update_status = shiba_backlight_update,
};

static int __init shiba_backlight_register(struct device *parent,
					   struct shiba_dsim *dsim)
{
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = SHORELINE_NORMAL_MAX,
	};
	struct backlight_device *bd;
	int initial;

	initial = shiba_dsim_brightness_read(dsim);
	if (initial < 0)
		return initial;
	if (initial > props.max_brightness)
		return -ERANGE;
	props.brightness = initial;
	bd = backlight_device_register("shoreline", parent, dsim, &shiba_backlight_ops, &props);
	if (IS_ERR(bd))
		return PTR_ERR(bd);
#ifdef CONFIG_SHIBA_RAM_DISPLAY
	dsim->inherited = initial;
#endif
	pr_info("shoreline backlight inherited DBV %d\n", initial);
	return 0;
}

static struct shiba_dsim shiba_dsim = {
	.lock = __MUTEX_INITIALIZER(shiba_dsim.lock),
};

#ifdef CONFIG_SHIBA_RAM_DISPLAY
/* Blank before simpledrm suspends. Keep the public backlight setting
 * unchanged so the driver can check the inherited level on both cycles.
 */
int shiba_ram_display_blank(void)
{
	struct shiba_dsim *dsim = &shiba_dsim;
	u16 observed;
	int ret;

	guard(mutex)(&dsim->lock);
	if (dsim->inherited < SHORELINE_NORMAL_MIN || dsim->restore_pending)
		return -ENODEV;
	ret = shiba_dsim_get_dbv(dsim->base, dsim->dphy, &observed);
	if (ret || observed != dsim->inherited)
		return ret ?: -EIO;

	/* Even a failed transfer can change the panel. The PM core calls
	 * .end on every path out of .begin, including failed entry.
	 */
	dsim->restore_pending = true;
	ret = shiba_dsim_set_dbv(dsim->base, dsim->dphy, 0);
	if (!ret)
		ret = shiba_dsim_get_dbv(dsim->base, dsim->dphy, &observed);
	return ret ?: (observed ? -EIO : 0);
}

int shiba_ram_display_restore(void)
{
	struct shiba_dsim *dsim = &shiba_dsim;
	u16 before, after;
	int check, ret;

	guard(mutex)(&dsim->lock);
	if (!dsim->restore_pending)
		return -ENODATA;
	dsim->restore_pending = false;

	/* Always attempt the restore, even if the blank did not survive. */
	check = shiba_dsim_get_dbv(dsim->base, dsim->dphy, &before);
	ret = shiba_dsim_set_dbv(dsim->base, dsim->dphy, dsim->inherited);
	if (!ret)
		ret = shiba_dsim_get_dbv(dsim->base, dsim->dphy, &after);
	if (ret || check || before || after != dsim->inherited)
		return ret ?: check ?: -EIO;
	return after;
}
#endif

static int shiba_dsim_power_mode_get(void *data, u64 *value)
{
	struct shiba_dsim *dsim = data;
	u16 mode;
	int ret;

	mutex_lock(&dsim->lock);
	ret = shiba_dsim_read_dcs(dsim->base, dsim->dphy,
				 MIPI_DCS_GET_POWER_MODE, 1, &mode);
	mutex_unlock(&dsim->lock);
	if (!ret)
		*value = mode;
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_dsim_power_mode_fops, shiba_dsim_power_mode_get,
			 NULL, "0x%02llx\n");

static int shiba_dsim_brightness_get(void *data, u64 *value)
{
	int dbv = shiba_dsim_brightness_read(data);

	if (dbv < 0)
		return dbv;
	*value = dbv;
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_dsim_brightness_fops, shiba_dsim_brightness_get,
			 NULL, "%llu\n");

static int shiba_dsim_test_dim_set(void *data, u64 value)
{
	struct shiba_dsim *dsim = data;
	int ret;

	if (value != 1)
		return -EINVAL;
	mutex_lock(&dsim->lock);
	ret = shiba_dsim_dim(dsim->base, dsim->dphy);
	mutex_unlock(&dsim->lock);
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(shiba_dsim_test_dim_fops, NULL, shiba_dsim_test_dim_set,
			 "%llu\n");

static bool shiba_shoreline_selected __initdata;

static int __init shiba_dsim_panel_setup(char *name)
{
	shiba_shoreline_selected = !strcmp(name, "google-shoreline.80a00a");
	return 1;
}
__setup("exynos_drm.panel_name=", shiba_dsim_panel_setup);

static bool __init shiba_dsim_resource_is(struct device_node *np, const char *name,
					resource_size_t start, resource_size_t size)
{
	int index = of_property_match_string(np, "reg-names", name);
	struct resource res;

	return index >= 0 && !of_address_to_resource(np, index, &res) &&
	       resource_type(&res) == IORESOURCE_MEM &&
	       res.start == start && resource_size(&res) == size;
}

static int __init shiba_dsim_check_node(struct device **parent)
{
	struct device_node *dsim, *panel;
	u32 channel;
	int ret = -ENODEV;

	dsim = of_find_node_by_path("/drmdsim@19440000");
	if (!dsim)
		return ret;
	if (!of_device_is_available(dsim) ||
	    !of_device_is_compatible(dsim, "samsung,exynos-dsim") ||
	    !shiba_dsim_resource_is(dsim, "dsi", DSIM0_BASE, DSIM0_SIZE) ||
	    !shiba_dsim_resource_is(dsim, "dphy", DSIM0_DPHY_BASE, DSIM0_DPHY_SIZE))
		goto out_put_dsim;
	panel = of_get_compatible_child(dsim, "google,shoreline");
	if (panel && of_device_is_available(panel) &&
	    !of_property_read_u32(panel, "channel", &channel) && !channel) {
		*parent = bus_find_device_by_of_node(&platform_bus_type, dsim);
		if (*parent)
			ret = 0;
	}
	of_node_put(panel);
out_put_dsim:
	of_node_put(dsim);
	return ret;
}

static int __init shiba_dsim_brightness_init(void)
{
	struct device *parent __free(put_device) = NULL;
	struct dentry *dir;
	void __iomem *base, *dphy;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA") || !shiba_shoreline_selected)
		return 0;
#ifdef CONFIG_SHIBA_RAM_DISPLAY
	if (!shiba_ram_scanout_ready())
		return -ENODEV;
#endif
	ret = shiba_dsim_check_node(&parent);
	if (ret)
		return ret;
	if (!request_mem_region(DSIM0_BASE, DSIM0_SIZE, "shiba-dsim-brightness"))
		return -EBUSY;
	base = ioremap(DSIM0_BASE, DSIM0_SIZE);
	if (!base) {
		ret = -ENOMEM;
		goto release_region;
	}
	pr_info("DSIM0 version=%08x\n", readl(base + DSIM_VERSION));
	if (readl(base + DSIM_VERSION) != DSIM_ZUMA_VERSION) {
		ret = -ENODEV;
		goto unmap;
	}
	if (!request_mem_region(DSIM0_DPHY_BASE, DSIM0_DPHY_SIZE, "shiba-dsim-dphy")) {
		ret = -EBUSY;
		goto unmap;
	}
	dphy = ioremap(DSIM0_DPHY_BASE, DSIM0_DPHY_SIZE);
	if (!dphy) {
		ret = -ENOMEM;
		goto release_dphy;
	}
	pr_info("link=%08x link3=%08x phy=%08x clk=%08x esc=%08x config=%08x irq=%08x fifo=%08x cmd=%08x\n",
		readl(base + DSIM_LINK_STATUS1), readl(base + DSIM_LINK_STATUS3),
		readl(base + DSIM_DPHY_STATUS), readl(base + DSIM_CLK_CTRL),
		readl(base + DSIM_ESCMODE), readl(base + DSIM_CONFIG),
		readl(base + DSIM_INTSRC), readl(base + DSIM_FIFOCTRL),
		readl(base + DSIM_CMD_CONFIG));
	pr_info("phy_pll_stat0=%08x timeout=%08x\n",
		readl(dphy + DSIM_PHY_PLL_STAT0), readl(base + DSIM_TIMEOUT));
	dir = debugfs_create_dir("shiba-dsim-brightness", NULL);
	if (IS_ERR(dir)) {
		ret = PTR_ERR(dir);
		goto unmap_dphy;
	}

	shiba_dsim.base = base;
	shiba_dsim.dphy = dphy;
	ret = shiba_backlight_register(parent, &shiba_dsim);
	if (ret)
		pr_warn("shoreline backlight registration failed: %d\n", ret);
	debugfs_create_file("power_mode", 0400, dir, &shiba_dsim, &shiba_dsim_power_mode_fops);
	debugfs_create_file("brightness", 0400, dir, &shiba_dsim, &shiba_dsim_brightness_fops);
	debugfs_create_file("test_dim", 0200, dir, &shiba_dsim, &shiba_dsim_test_dim_fops);
	return 0;

unmap_dphy:
	iounmap(dphy);
release_dphy:
	release_mem_region(DSIM0_DPHY_BASE, DSIM0_DPHY_SIZE);
unmap:
	iounmap(base);
release_region:
	release_mem_region(DSIM0_BASE, DSIM0_SIZE);
	return ret;
}
late_initcall(shiba_dsim_brightness_init);
