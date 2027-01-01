// SPDX-License-Identifier: GPL-2.0-only
/* Shiba suspend experiment. One PMIC meter bank per test image. */
#include <linux/delay.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/samsung/shiba-noirq.h>
#include <linux/unaligned.h>

#define METER_BANK	0x0a
#define METER_CTRL1	0x08
#define METER_CTRL2	0x09
#define METER_ENABLE	BIT(0)
#define METER_LATCH	BIT(7)
#define ACC_MODE	0x0b
#define MUXSEL0		0x11
#define ACC_SUM(ch)	(0x63 + 6 * (ch))
#define ACC_COUNT	0xab

#ifdef CONFIG_SHIBA_PHOSH_MAIN_METER_TEST
#define METER_SPEEDY	0
#define METER_BUS	"acpm_mfd_bus@15500000"
#define METER_ADDR	0x1f
#else
#define METER_SPEEDY	1
#define METER_BUS	"acpm_mfd_bus@15510000"
#define METER_ADDR	0x2f
#endif

/* Only the freezer owner may start or stop. Serialize teardown as well. */
static DEFINE_MUTEX(meter_lock);
static struct acpm_handle *meter;
static ktime_t opening;
static bool restore_needed;

static int meter_read(u8 reg, u8 len, u8 *bytes)
{
	return meter->ops->pmic.bulk_read(meter, 2, METER_BANK, reg, METER_SPEEDY,
					  len, bytes);
}

static int meter_update(u8 reg, u8 mask, u8 value)
{
	return meter->ops->pmic.update_reg(meter, 2, METER_BANK, reg, METER_SPEEDY,
					   value, mask);
}

/* Only these two idle states have been observed on Shiba. */
struct meter_config {
	u8 ctrl[2], mode[6], mux[12];
};

static const struct meter_config inherited = {
#ifdef CONFIG_SHIBA_PHOSH_MAIN_METER_TEST
	.ctrl = { 0x10, 0x3a },
	.mode = { 0, 0, 0xff, 0x0f, 0xff, 0x01 },
	.mux = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06,
		 0x07, 0x08, 0x36, 0x09, 0x5d, 0x5e },
#else
	.ctrl = { 0x30, 0x3a },
	.mode = { 0, 0, 0xff, 0x0f, 0xbb, 0x09 },
	.mux = { 0x01, 0x02, 0x04, 0x05, 0x08, 0x09,
		 0x22, 0x06, 0x35, 0x5c, 0x5d, 0x0c },
#endif
};
static const struct meter_config bare = {
	.ctrl = { 0x0c, 0x3b },
	.mode = { 0xff, 0x0f, 0xff, 0x0f, 0, 0 },
};
static const struct meter_config configured = {
	.ctrl = { 0x10, 0x3b },
#ifdef CONFIG_SHIBA_PHOSH_MAIN_METER_TEST
	.mode = { 0xe6, 0x0d, 0xff, 0x0f, 0x19, 0x01 },
	.mux = { [0] = 1, [3] = 4, [4] = 5, [9] = 9 },
#else
	.mode = { 0xcd, 0x0f, 0xff, 0x0f, 0x82, 0x01 },
	.mux = { [1] = 2, [4] = 8, [5] = 9 },
#endif
};
static const struct meter_config *baseline;
static unsigned int modified;
static bool enable_attempted;

/* BUCKEN selects meter sensors, separate from the regulator bank. */
static const struct {
	u8 reg, mask, value, original;
} setup[] = {
	{ METER_CTRL1, 0x1c, 0x10, 0x0c },	/* Internal 125 Hz */
#ifdef CONFIG_SHIBA_PHOSH_MAIN_METER_TEST
	{ ACC_MODE, 0x19, 0, 0x19 },		/* Power on 0, 3, 4 */
	{ ACC_MODE + 1, 0x02, 0, 0x02 },	/* Power on 9 */
	{ MUXSEL0, 0x7f, 1, 0 },
	{ MUXSEL0 + 3, 0x7f, 4, 0 },
	{ MUXSEL0 + 4, 0x7f, 5, 0 },
	{ MUXSEL0 + 9, 0x7f, 9, 0 },
	{ 0x0f, 0x19, 0x19, 0 },		/* BUCK1M, BUCK4M, BUCK5M */
	{ 0x10, 0x01, 0x01, 0 },		/* BUCK9M */
#else
	{ ACC_MODE, 0x32, 0, 0x32 },		/* Power on 1, 4, 5 */
	{ MUXSEL0 + 1, 0x7f, 2, 0 },
	{ MUXSEL0 + 4, 0x7f, 8, 0 },
	{ MUXSEL0 + 5, 0x7f, 9, 0 },
	{ 0x0f, 0x82, 0x82, 0 },		/* BUCK2S, BUCK8S */
	{ 0x10, 0x01, 0x01, 0 },		/* BUCK9S */
#endif
};

static int meter_config_read(struct meter_config *cfg)
{
	int ret;

	ret = meter_read(METER_CTRL1, sizeof(cfg->ctrl), cfg->ctrl);
	if (!ret)
		ret = meter_read(ACC_MODE, sizeof(cfg->mode), cfg->mode);
	if (!ret)
		ret = meter_read(MUXSEL0, 8, cfg->mux);
	if (!ret)
		ret = meter_read(MUXSEL0 + 8, 4, cfg->mux + 8);
	if (ret)
		pr_warn("shiba-rail-meter: configuration read failed: %d\n", ret);
	return ret;
}

static int meter_mismatch(const struct meter_config *cfg)
{
	pr_warn("shiba-rail-meter: unexpected ctrl=%2phN mode=%6phN mux=%12phN\n",
		cfg->ctrl, cfg->mode, cfg->mux);
	return -EBUSY;
}

static int meter_identify(void)
{
	struct meter_config cfg;
	int ret;

	ret = meter_config_read(&cfg);
	if (ret)
		return ret;
	if (!memcmp(&cfg, &inherited, sizeof(cfg)))
		baseline = &inherited;
	else if (!memcmp(&cfg, &bare, sizeof(cfg)))
		baseline = &bare;
	else
		return meter_mismatch(&cfg);
	return 0;
}

static int meter_check(const struct meter_config *expected, bool enabled)
{
	struct meter_config want = *expected, cfg;
	int ret;

	if (enabled)
		want.ctrl[0] |= METER_ENABLE;
	ret = meter_config_read(&cfg);
	if (ret)
		return ret;
	if (memcmp(&cfg, &want, sizeof(cfg)))
		return meter_mismatch(&cfg);
	return 0;
}

static const struct meter_config *meter_routes(void)
{
	return baseline == &bare ? &configured : &inherited;
}

static int meter_latch(ktime_t *stamp)
{
	ktime_t start = ktime_get_boottime();
	u8 ctrl;
	int ret;

	ret = meter_update(METER_CTRL2, METER_LATCH, METER_LATCH);
	if (ret)
		return ret;
	for (;;) {
		ret = meter_read(METER_CTRL2, 1, &ctrl);
		if (ret)
			return ret;
		*stamp = ktime_get_boottime();
		if (ktime_us_delta(*stamp, start) > 160000)
			return -ETIMEDOUT;
		if (!(ctrl & METER_LATCH))
			return ctrl == baseline->ctrl[1] ? 0 : -EIO;
		usleep_range(1000, 2000);
	}
}

static int meter_sum(u8 channel, u64 *sum)
{
	u8 bytes[6];
	int ret;

	ret = meter_read(ACC_SUM(channel), sizeof(bytes), bytes);
	if (ret)
		return ret;
	*sum = get_unaligned_le32(bytes) | (u64)bytes[4] << 32 | (u64)(bytes[5] & 1) << 40;
	return 0;
}

static int meter_collect(struct shiba_rail_sample *sample)
{
	ktime_t closing;
	u8 bytes[3];
	int ret;

	ret = meter_check(meter_routes(), true);
	if (!ret)
		ret = meter_latch(&closing);
	if (!ret)
		ret = meter_read(ACC_COUNT, sizeof(bytes), bytes);
	if (ret)
		return ret;

	/* Latching resets all accumulators. Allow 5% around 8 ms/sample. */
	sample->elapsed_us = ktime_us_delta(closing, opening);
	sample->count = get_unaligned_le24(bytes) & GENMASK(19, 0);
	if (sample->elapsed_us < 17000000 || sample->elapsed_us > 23000000 ||
	    sample->count * 800000ULL < sample->elapsed_us * 95 ||
	    sample->count * 800000ULL > sample->elapsed_us * 105)
		return -ERANGE;

#ifdef CONFIG_SHIBA_PHOSH_MAIN_METER_TEST
	ret = meter_sum(0, &sample->mif);
	if (!ret)
		ret = meter_sum(3, &sample->cpucl0);
	if (!ret)
		ret = meter_sum(4, &sample->vdd_int);
	if (!ret)
		ret = meter_sum(9, &sample->cpucl0_m);
	if (!ret && (!sample->mif || !sample->vdd_int))
		return -ENODATA;
#else
	ret = meter_sum(1, &sample->g3d);
	if (!ret)
		ret = meter_sum(4, &sample->l2);
	if (!ret)
		ret = meter_sum(5, &sample->aoc);
	if (!ret && !sample->aoc)
		return -ENODATA;
#endif
	return ret;
}

/* On a transport error the device may already have acted on the write. */
static int meter_rollback(void)
{
	u8 val;
	int ret, status = 0;

	/* Check both enables even on partial setup and on a cleanup retry. */
	if (enable_attempted)
		status = meter_update(METER_CTRL1, METER_ENABLE, 0);
	ret = meter_read(METER_CTRL1, 1, &val);
	if (ret)
		return ret;
	if (val & (METER_ENABLE | BIT(1)))
		return status ?: -EBUSY;
	enable_attempted = false;

	/* Undo only attempted fields, in reverse order, with acquisition off. */
	for (int i = ARRAY_SIZE(setup) - 1; i >= 0; i--) {
		if (!(modified & BIT(i)))
			continue;
		ret = meter_read(setup[i].reg, 1, &val);
		if (ret)
			return ret;
		if ((val & setup[i].mask) != setup[i].original) {
			status = meter_update(setup[i].reg, setup[i].mask, setup[i].original);
			ret = meter_read(setup[i].reg, 1, &val);
			if (ret)
				return ret;
			if ((val & setup[i].mask) != setup[i].original)
				continue;
		}
		modified &= ~BIT(i);
	}
	if (modified)
		return status ?: -EIO;
	return meter_check(baseline, false);
}

static int meter_restore(void)
{
	int ret;

	if (!restore_needed)
		return 0;
	ret = meter_rollback();
	if (ret)
		ret = meter_rollback();
	if (ret)
		pr_err("shiba-rail-meter: restore failed: %d\n", ret);
	else
		restore_needed = false;
	return ret;
}

static int meter_enable(void)
{
	int ret;

	if (baseline == &bare) {
		for (unsigned int i = 0; i < ARRAY_SIZE(setup); i++) {
			modified |= BIT(i);
			ret = meter_update(setup[i].reg, setup[i].mask, setup[i].value);
			if (ret)
				return ret;
		}
		ret = meter_check(&configured, false);
		if (ret)
			return ret;
	}

	enable_attempted = true;
	ret = meter_update(METER_CTRL1, METER_ENABLE, METER_ENABLE);
	if (ret)
		return ret;
	return meter_check(meter_routes(), true);
}

int shiba_rail_meter_start(void)
{
	int ret;

	guard(mutex)(&meter_lock);
	if (!meter || !baseline || restore_needed)
		return -EBUSY;
	ret = meter_check(baseline, false);
	if (ret)
		return ret;
	restore_needed = true;
	ret = meter_enable();
	if (!ret) {
		/* Discard the startup interval, including any stale data. */
		msleep(64);
		ret = meter_latch(&opening);
	}
	if (ret && meter_restore())
		return -EIO;
	return ret;
}

int shiba_rail_meter_stop(struct shiba_rail_sample *sample)
{
	int ret;

	guard(mutex)(&meter_lock);
	if (!meter || !restore_needed)
		return -ENODEV;
	ret = sample ? meter_collect(sample) : 0;
	if (meter_restore())
		return -EIO;
	if (ret)
		pr_warn("shiba-rail-meter: sample failed: %d\n", ret);
	return ret;
}

static struct platform_device *owner;

static int shiba_meter_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	u32 ipc, speedy, reg;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA") ||
	    !dev->parent || !dev->parent->driver ||
	    strcmp(dev->parent->driver->name, "i2c-acpm") ||
	    strcmp(dev_name(dev->parent), METER_BUS) ||
	    of_property_read_u32(dev->of_node, "reg", &reg) || reg != METER_ADDR ||
	    of_property_read_u32(dev->of_node, "acpm-ipc-channel", &ipc) || ipc != 2 ||
	    of_property_read_u32(dev->of_node, "acpm-speedy-channel", &speedy) ||
	    speedy != METER_SPEEDY)
		return -ENODEV;

	guard(mutex)(&meter_lock);
	if (meter || restore_needed)
		return -EBUSY;
	meter = dev_get_drvdata(dev->parent);
	if (!meter)
		return -EPROBE_DEFER;
	ret = meter_identify();
	if (ret) {
		meter = NULL;
		return dev_err_probe(dev, ret, "unexpected meter configuration\n");
	}
	owner = pdev;
	dev_info(dev, "idle meter profile: %s\n", baseline == &bare ? "unrouted" : "inherited");
	return 0;
}

static void shiba_meter_cleanup(struct platform_device *pdev)
{
	guard(mutex)(&meter_lock);
	if (owner == pdev) {
		meter_restore();
		owner = NULL;
		meter = NULL;
		baseline = NULL;
	}
}

#ifdef CONFIG_SHIBA_PHOSH_MAIN_METER_TEST
static void shiba_main_meter_detach(void *data)
{
	shiba_meter_cleanup(data);
}

/* The existing PMIC driver keeps ownership even if the meter is unavailable. */
void shiba_main_meter_attach(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret;

	if (!of_device_is_compatible(dev->of_node, "samsung,s2mpg14mfd"))
		return;
	ret = shiba_meter_probe(pdev);
	if (!ret)
		ret = devm_add_action_or_reset(dev, shiba_main_meter_detach, pdev);
	if (ret)
		dev_warn(dev, "main meter unavailable: %d\n", ret);
}

void shiba_main_meter_shutdown(struct platform_device *pdev)
{
	shiba_meter_cleanup(pdev);
}
#else
static const struct of_device_id shiba_meter_match[] = {
	{ .compatible = "samsung,s2mpg15mfd" },
	{}
};

static struct platform_driver shiba_meter_driver = {
	.probe = shiba_meter_probe,
	.remove = shiba_meter_cleanup,
	.shutdown = shiba_meter_cleanup,
	.driver = {
		.name = "shiba-gpu-meter",
		.of_match_table = shiba_meter_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(shiba_meter_driver);
#endif
