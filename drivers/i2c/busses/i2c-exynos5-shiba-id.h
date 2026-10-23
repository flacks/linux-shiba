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
	struct zuma_hsi2c_xfer xfer;
	u16 value;
	u8 reg;
	u8 length;
};

static irqreturn_t shiba_hsi2c_id_irq(int irq, void *data)
{
	struct shiba_hsi2c_id *id = data;

	return zuma_hsi2c_xfer_irq(irq, &id->xfer);
}

static int shiba_hsi2c_read_identity(struct shiba_hsi2c_id *id)
{
	struct zuma_hsi2c_xfer *xfer = &id->xfer;
	struct exynos5_i2c *i2c = xfer->i2c;
	struct i2c_msg msgs[2];
	unsigned int i, received;
	u8 bytes[2] = { };
	int ret;

	if (atomic_cmpxchg(&shiba_hsi2c_id_attempted, 0, 1))
		return -EALREADY;
	id->reg = IS_ENABLED(CONFIG_SHIBA_HSI2C11_REV_READ) ? 0x04 : 0x02;
	id->length = IS_ENABLED(CONFIG_SHIBA_HSI2C11_REV_READ) ? 2 : 1;
	msgs[0] = (struct i2c_msg) { .addr = 0x25, .len = 1, .buf = &id->reg };
	msgs[1] = (struct i2c_msg) { .addr = 0x25, .flags = I2C_M_RD,
				  .len = id->length, .buf = bytes };
	ret = zuma_hsi2c_transfer(xfer, msgs, 2);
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
