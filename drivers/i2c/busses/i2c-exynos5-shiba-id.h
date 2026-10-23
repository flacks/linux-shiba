/* SPDX-License-Identifier: GPL-2.0-only */
/* Debug-only, one-shot identity client of the bounded Zuma transport. */
#ifndef I2C_EXYNOS5_SHIBA_ID_H
#define I2C_EXYNOS5_SHIBA_ID_H

#if IS_ENABLED(CONFIG_SHIBA_HSI2C11_ID_READ)
#include <linux/atomic.h>
#include "i2c-exynos5-zuma-xfer.h"

/* Survives a failed platform probe; no probe retry may repeat the write. */
static atomic_t shiba_hsi2c_id_attempted = ATOMIC_INIT(0);

struct shiba_hsi2c_id {
	struct zuma_hsi2c_xfer *xfer;
	u16 value;
	u8 reg;
	u8 length;
};

#if IS_ENABLED(CONFIG_SHIBA_HSI2C11_REGMAP_READ)
#include <linux/regmap.h>

static bool shiba_hsi2c_revision_readable(struct device *dev, unsigned int reg)
{
	return reg == 0x04 || reg == 0x05;
}

static bool shiba_hsi2c_revision_writeable(struct device *dev, unsigned int reg)
{
	return false;
}

static int shiba_hsi2c_read_regmap(struct shiba_hsi2c_id *id, u8 *bytes)
{
	static const struct regmap_config config = {
		.reg_bits = 8,
		.val_bits = 8,
		.max_register = 0x05,
		.cache_type = REGCACHE_NONE,
		.readable_reg = shiba_hsi2c_revision_readable,
		.writeable_reg = shiba_hsi2c_revision_writeable,
	};
	struct i2c_client *client;
	struct regmap *map;
	int ret;

	client = i2c_new_dummy_device(&id->xfer->i2c->adap, 0x25);
	if (IS_ERR(client))
		return PTR_ERR(client);
	map = regmap_init_i2c(client, &config);
	if (IS_ERR(map)) {
		ret = PTR_ERR(map);
		goto unregister;
	}
	/* Raw I2C limits come from bus quirks; this call fixes the read to RX2. */
	ret = regmap_raw_read(map, id->reg, bytes, id->length);
	regmap_exit(map);

unregister:
	i2c_unregister_device(client);
	return ret;
}
#endif

static int shiba_hsi2c_read_identity(struct shiba_hsi2c_id *id)
{
	struct zuma_hsi2c_xfer *xfer = id->xfer;
	struct exynos5_i2c *i2c = xfer->i2c;
#if !IS_ENABLED(CONFIG_SHIBA_HSI2C11_REGMAP_READ)
	struct i2c_msg msgs[2];
#endif
	unsigned int i, received;
	u8 bytes[2] = { };
	int ret;

	if (atomic_cmpxchg(&shiba_hsi2c_id_attempted, 0, 1))
		return -EALREADY;
	id->reg = IS_ENABLED(CONFIG_SHIBA_HSI2C11_REV_READ) ? 0x04 : 0x02;
	id->length = IS_ENABLED(CONFIG_SHIBA_HSI2C11_REV_READ) ? 2 : 1;
#if IS_ENABLED(CONFIG_SHIBA_HSI2C11_REGMAP_READ)
	ret = shiba_hsi2c_read_regmap(id, bytes);
	dev_info(i2c->dev, "regmap-read path=i2c-core addr=25 reg=04 bytes=2 result=%d\n",
		 ret);
#else
	msgs[0] = (struct i2c_msg) { .addr = 0x25, .len = 1, .buf = &id->reg };
	msgs[1] = (struct i2c_msg) { .addr = 0x25, .flags = I2C_M_RD,
				  .len = id->length, .buf = bytes };
	ret = zuma_hsi2c_transfer(xfer, msgs, 2);
#endif
	id->value = bytes[0] | bytes[1] << 8;
	received = xfer->phases[1].transferred;
	if (!ret && id->length == 1 && id->value != 0x59 && id->value != 0x79)
		ret = -ENODEV;
	for (i = 0; i < xfer->phase_count; i++)
		dev_info(i2c->dev, "%s phase=%s result=%d irqs=%u status=%08x done=%u data=%u\n",
			 id->length == 2 ? "rev-read" : "id-read", i ? "rx" : "tx",
			 xfer->phases[i].result, xfer->phases[i].irqs, xfer->phases[i].status,
			 xfer->phases[i].done, i ? received : 0);
	if (id->length == 2)
		dev_info(i2c->dev,
			 "rev-read addr=25 reg=04 value=%04x bytes=%u valid=%u result=%d reset=%d write_irqs=%u read_irqs=%u idle_irqs=%u\n",
			 id->value, received, received == id->length, ret, xfer->reset_result,
			 xfer->phases[0].irqs, xfer->phases[1].irqs, xfer->idle_irqs);
	else
		dev_info(i2c->dev,
			 "id-read addr=25 reg=02 value=%02x valid=%u result=%d reset=%d write_irqs=%u read_irqs=%u idle_irqs=%u\n",
			 id->value, received == id->length, ret, xfer->reset_result,
			 xfer->phases[0].irqs, xfer->phases[1].irqs, xfer->idle_irqs);
	return ret;
}
#endif
#endif
