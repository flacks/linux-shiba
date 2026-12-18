// SPDX-License-Identifier: GPL-2.0-only
/* Powered Goodix Berlin-D identification over Shiba SPI20. */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#define SHIBA_GOODIX_READ		0xf1
#define SHIBA_GOODIX_WRITE		0xf0
#define SHIBA_GOODIX_CMD_LEN		5
#define SHIBA_GOODIX_READ_DUMMY		3
#define SHIBA_GOODIX_BOOTOPTION		0x10000
#define SHIBA_GOODIX_FW_ADDR		0x10014
#define SHIBA_GOODIX_FW_VERSION_LEN	28
#define SHIBA_GOODIX_CONFIRM_LEN	8
#define SHIBA_GOODIX_CONFIRM_BYTE	0xaa

static void shiba_goodix_check_loopback(struct spi_device *spi)
{
	const size_t len = SHIBA_GOODIX_CMD_LEN + SHIBA_GOODIX_CONFIRM_LEN;
	const u32 mode = spi->mode;
	struct spi_transfer transfer = { .len = len };
	u8 *buf __free(kfree) = NULL;
	int ret;

	if (!(spi->controller->mode_bits & SPI_LOOP)) {
		dev_warn(&spi->dev, "SPI controller loopback unavailable\n");
		return;
	}

	buf = kzalloc(2 * len, GFP_KERNEL);
	if (!buf) {
		dev_warn(&spi->dev, "SPI controller loopback buffer unavailable\n");
		return;
	}

	memset(buf, 0xa5, len);
	transfer.tx_buf = buf;
	transfer.rx_buf = buf + len;
	/* The probe owns the device and s3c64xx applies mode per transfer. */
	spi->mode = mode | SPI_LOOP;
	ret = spi_sync_transfer(spi, &transfer, 1);
	spi->mode = mode;
	if (ret)
		dev_warn(&spi->dev, "SPI controller loopback failed: %d\n", ret);
	else if (memcmp(buf, transfer.rx_buf, len))
		dev_warn(&spi->dev, "SPI controller loopback mismatch: %*ph\n",
			 (int)len, transfer.rx_buf);
	else
		dev_info(&spi->dev, "SPI controller loopback echoed all %zu bytes\n", len);
}

static int shiba_goodix_read(struct spi_device *spi, u32 address,
			     u8 *data, size_t len)
{
	const size_t prefix = SHIBA_GOODIX_CMD_LEN + SHIBA_GOODIX_READ_DUMMY;
	u8 *buf __free(kfree) = kzalloc(prefix + len, GFP_KERNEL);
	struct spi_transfer transfer = {
		.tx_buf = buf,
		.rx_buf = buf,
		.len = prefix + len,
	};
	int ret;

	if (!buf)
		return -ENOMEM;

	buf[0] = SHIBA_GOODIX_READ;
	put_unaligned_be32(address, buf + 1);
	memset(buf + SHIBA_GOODIX_CMD_LEN, 0xff, SHIBA_GOODIX_READ_DUMMY);
	ret = spi_sync_transfer(spi, &transfer, 1);
	if (ret)
		return ret;

	memcpy(data, buf + prefix, len);
	return 0;
}

static int shiba_goodix_confirm(struct spi_device *spi)
{
	u8 reply[SHIBA_GOODIX_CONFIRM_LEN];
	const size_t len = SHIBA_GOODIX_CMD_LEN + sizeof(reply);
	u8 *tx __free(kfree) = kmalloc(len, GFP_KERNEL);
	int tries, ret;

	if (!tx)
		return -ENOMEM;

	tx[0] = SHIBA_GOODIX_WRITE;
	put_unaligned_be32(SHIBA_GOODIX_BOOTOPTION, tx + 1);
	memset(tx + SHIBA_GOODIX_CMD_LEN, SHIBA_GOODIX_CONFIRM_BYTE, sizeof(reply));

	for (tries = 0; tries < 3; tries++) {
		ret = spi_write(spi, tx, len);
		if (ret)
			return ret;

		ret = shiba_goodix_read(spi, SHIBA_GOODIX_BOOTOPTION, reply, sizeof(reply));
		if (ret)
			return ret;

		if (!memcmp(reply, tx + SHIBA_GOODIX_CMD_LEN, sizeof(reply))) {
			dev_info(&spi->dev, "Goodix confirmation matched %*ph\n",
				 (int)sizeof(reply), reply);
			return 0;
		}

		usleep_range(5000, 5100);
	}

	dev_err(&spi->dev, "Goodix confirmation mismatch: %*ph\n",
		(int)sizeof(reply), reply);
	return -ENODEV;
}

static int shiba_goodix_read_version(struct spi_device *spi)
{
	u8 version[SHIBA_GOODIX_FW_VERSION_LEN];
	const size_t payload_len = sizeof(version) - sizeof(u16);
	bool valid_data = false;
	u16 checksum = 0;
	size_t i;
	int ret;

	ret = shiba_goodix_read(spi, SHIBA_GOODIX_FW_ADDR, version, sizeof(version));
	if (ret)
		return ret;

	/* The Berlin-D version record ends in a little-endian byte sum. */
	for (i = 0; i < payload_len; i++) {
		checksum += version[i];
		valid_data |= version[i] != 0 && version[i] != 0xff;
	}
	if (!valid_data || checksum != get_unaligned_le16(version + payload_len))
		return -EBADMSG;

	dev_info(&spi->dev, "Goodix Berlin-D firmware version %*ph\n",
		 (int)sizeof(version), version);
	return 0;
}

static void shiba_touch_assert_reset(void *data)
{
	gpiod_set_value_cansleep(data, 1);
}

static int shiba_touch_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct gpio_desc *irq, *reset;
	int ret;

	irq = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(irq))
		return dev_err_probe(dev, PTR_ERR(irq), "failed to get IRQ GPIO\n");

	reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "failed to assert reset\n");

	/* These supplies are required. Optional lookup rejects dummy regulators. */
	ret = devm_regulator_get_enable_optional(dev, "vdd");
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable vdd\n");
	usleep_range(3000, 3100);

	ret = devm_regulator_get_enable_optional(dev, "avdd");
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable avdd\n");
	usleep_range(15000, 15100);

	/* Assert reset before devres turns either rail off. */
	ret = devm_add_action_or_reset(dev, shiba_touch_assert_reset, reset);
	if (ret)
		return ret;

	/* Keep the Goodix in reset during the internal controller check. */
	shiba_goodix_check_loopback(spi);

	ret = gpiod_set_value_cansleep(reset, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to release reset\n");
	usleep_range(4000, 4100);
	dev_info(dev, "Goodix supplies enabled, reset released, IRQ level %d\n",
		 gpiod_get_value_cansleep(irq));

	ret = shiba_goodix_confirm(spi);
	if (ret)
		return dev_err_probe(dev, ret, "Goodix device confirmation failed\n");

	msleep(100);
	ret = shiba_goodix_read_version(spi);
	if (ret)
		return dev_err_probe(dev, ret, "Goodix firmware version read failed\n");

	return 0;
}

static const struct spi_device_id shiba_touch_id[] = {
	{ .name = "touch-probe" },
	{ }
};
MODULE_DEVICE_TABLE(spi, shiba_touch_id);

static const struct of_device_id shiba_touch_of_match[] = {
	{ .compatible = "shiba,touch-probe" },
	{ }
};
MODULE_DEVICE_TABLE(of, shiba_touch_of_match);

static struct spi_driver shiba_touch_driver = {
	.probe = shiba_touch_probe,
	.id_table = shiba_touch_id,
	.driver = {
		.name = "shiba-touch-probe",
		.of_match_table = shiba_touch_of_match,
	},
};
module_spi_driver(shiba_touch_driver);

MODULE_DESCRIPTION("Powered Shiba Goodix Berlin-D identification probe");
MODULE_LICENSE("GPL");
