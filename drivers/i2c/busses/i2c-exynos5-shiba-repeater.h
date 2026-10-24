/* SPDX-License-Identifier: GPL-2.0-only */
/* Debug-only, one-shot read of the inherited eUSB2 repeater revision. */
#ifndef I2C_EXYNOS5_SHIBA_REPEATER_H
#define I2C_EXYNOS5_SHIBA_REPEATER_H

#if IS_ENABLED(CONFIG_SHIBA_HSI2C11_REPEATER_READ)
#include <linux/atomic.h>
#include <linux/regmap.h>
#include "i2c-exynos5-zuma-xfer.h"

/* A failed probe or transport must not cause another peripheral transaction. */
static atomic_t shiba_hsi2c_repeater_attempted = ATOMIC_INIT(0);

struct shiba_hsi2c_repeater {
	struct zuma_hsi2c_xfer *xfer;
	u8 value;
};

static bool shiba_repeater_readable(struct device *dev, unsigned int reg)
{
	return reg == 0xb0;
}

static bool shiba_repeater_writeable(struct device *dev, unsigned int reg)
{
	return false;
}

static int shiba_hsi2c_read_repeater(struct shiba_hsi2c_repeater *id)
{
	static const struct regmap_config config = {
		.reg_bits = 8,
		.val_bits = 8,
		.max_register = 0xb0,
		.cache_type = REGCACHE_NONE,
		.readable_reg = shiba_repeater_readable,
		.writeable_reg = shiba_repeater_writeable,
	};
	struct zuma_hsi2c_xfer *xfer = id->xfer;
	struct exynos5_i2c *i2c = xfer->i2c;
	struct i2c_client *client;
	struct regmap *map;
	unsigned int i, received;
	u8 value = 0;
	int ret;

	if (atomic_cmpxchg(&shiba_hsi2c_repeater_attempted, 0, 1))
		return -EALREADY;
	id->value = 0;
	client = i2c_new_dummy_device(&i2c->adap, 0x3e);
	if (IS_ERR(client)) {
		ret = PTR_ERR(client);
		goto report;
	}
	map = regmap_init_i2c(client, &config);
	if (IS_ERR(map)) {
		ret = PTR_ERR(map);
		goto unregister;
	}

	/* The private literal call fixes RX1; bus quirks bound generic raw reads. */
	ret = regmap_raw_read(map, 0xb0, &value, 1);
	regmap_exit(map);

unregister:
	i2c_unregister_device(client);
report:
	id->value = value;
	received = xfer->phases[1].transferred;
	if (!ret && received != 1)
		ret = -EIO;
	/* TI REV_ID A0/B0/B1 encodings; this byte is not a unique chip ID. */
	if (!ret && (value < 1 || value > 3))
		ret = -ENODEV;
	for (i = 0; i < xfer->phase_count; i++)
		dev_info(i2c->dev,
			 "repeater-read phase=%s result=%d irqs=%u status=%08x done=%u data=%u\n",
			 i ? "rx" : "tx", xfer->phases[i].result,
			 xfer->phases[i].irqs, xfer->phases[i].status,
			 xfer->phases[i].done, i ? received : 0);
	dev_info(i2c->dev,
		 "repeater-read path=regmap-i2c-core addr=3e reg=b0 value=%02x bytes=%u valid=%u result=%d reset=%d write_irqs=%u read_irqs=%u idle_irqs=%u\n",
		 value, received, received == 1, ret, xfer->reset_result,
		 xfer->phases[0].irqs, xfer->phases[1].irqs, xfer->idle_irqs);
	return ret;
}
#endif
#endif
