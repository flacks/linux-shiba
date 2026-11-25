// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only S6SY79x touch identification over the Shiba SPI20 controller.
 *
 * After the SPI controller probed, the adapter adds one child with a
 * dedicated compatible. This driver requests only the touch IRQ pin
 * (GPN0-0, input) and performs one bounded READ_ONE_EVENT using the frame
 * from the stock sec_ts driver: a 7-byte request (0xAA, 0, 1, len_hi,
 * len_lo, reg, checksum) followed by a read of len + 8 bytes whose reply
 * echoes the register and carries the payload at offset 7.
 *
 * No reset line, rail, mode write, IRQ request or event handling is added.
 */

#define pr_fmt(fmt) "shiba-touch-probe: " fmt

#include <linux/gpio/consumer.h>
#include <linux/kernel.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/spi/spi.h>

#define SHIBA_TOUCH_SYNC		0xaa
#define SHIBA_TOUCH_READ_HEADER	7
#define SHIBA_TOUCH_CMD_OK	0x00
#define SHIBA_TOUCH_READ_ONE	0x60
#define SHIBA_TOUCH_EVENT_SIZE	8
#define SHIBA_TOUCH_MAX_READ	64

static int shiba_touch_read(struct spi_device *spi, u8 reg, u8 *data, u8 len)
{
	u8 request[SHIBA_TOUCH_READ_HEADER];
	u8 reply[SHIBA_TOUCH_READ_HEADER + SHIBA_TOUCH_MAX_READ + 1];
	unsigned int read_len, i;
	u8 checksum = 0;
	struct spi_transfer xfers[1] = { };
	struct spi_message message;
	int ret;

	if (!len || len > SHIBA_TOUCH_MAX_READ)
		return -EINVAL;
	request[0] = SHIBA_TOUCH_SYNC;
	request[1] = 0;
	request[2] = 1;
	request[3] = 0;
	request[4] = len;
	request[5] = reg;
	for (i = 0; i < 6; i++)
		checksum += request[i];
	request[6] = checksum;
	read_len = (len + SHIBA_TOUCH_READ_HEADER + 1 + 3) & ~3;

	spi_message_init(&message);
	xfers[0].tx_buf = request;
	xfers[0].len = sizeof(request);
	spi_message_add_tail(&xfers[0], &message);
	ret = spi_sync(spi, &message);
	if (ret)
		return ret;

	memset(reply, 0, sizeof(reply));
	spi_message_init(&message);
	xfers[0].tx_buf = NULL;
	xfers[0].rx_buf = reply;
	xfers[0].len = read_len;
	spi_message_add_tail(&xfers[0], &message);
	ret = spi_sync(spi, &message);
	if (ret)
		return ret;

	checksum = 0;
	for (i = 0; i < (unsigned int)SHIBA_TOUCH_READ_HEADER + len; i++)
		checksum += reply[i];
	pr_info("request_reg=%02x reply=%*ph echoed=%02x command=%02x checksum=%02x ok=%d\n",
		reg, SHIBA_TOUCH_READ_HEADER + len + 1, reply,
		reply[5], reply[6], checksum,
		reply[0] == SHIBA_TOUCH_SYNC && reply[5] == reg &&
		reply[6] == SHIBA_TOUCH_CMD_OK &&
		checksum == reply[SHIBA_TOUCH_READ_HEADER + len]);
	if (reply[0] != SHIBA_TOUCH_SYNC || reply[5] != reg)
		return -EIO;
	memcpy(data, reply + SHIBA_TOUCH_READ_HEADER, len);
	return 0;
}

static int shiba_touch_probe(struct spi_device *spi)
{
	struct gpio_desc *irq;
	u8 event[SHIBA_TOUCH_EVENT_SIZE];
	int ret;

	irq = devm_gpiod_get(&spi->dev, "irq", GPIOD_IN);
	if (IS_ERR(irq)) {
		ret = PTR_ERR(irq);
		pr_err("IRQ pin unavailable: %d\n", ret);
		return ret;
	}
	pr_info("IRQ pin level=%d\n", gpiod_get_value_cansleep(irq));
	ret = shiba_touch_read(spi, SHIBA_TOUCH_READ_ONE, event, sizeof(event));
	if (ret) {
		pr_err("one event read failed: %d\n", ret);
		return ret;
	}
	pr_info("one event read ok: event_id=%02x touch_state=%u complete\n",
		event[0] & 0x03, event[0] >> 6);
	return 0;
}

static const struct spi_device_id shiba_touch_id[] = {
	{ .name = "shiba-touch-probe" },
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

MODULE_DESCRIPTION("Read-only Shiba touch identification probe");
MODULE_LICENSE("GPL");
