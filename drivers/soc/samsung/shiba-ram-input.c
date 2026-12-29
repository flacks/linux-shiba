// SPDX-License-Identifier: GPL-2.0-only
/* Bound the normal Berlin driver's I/O in the isolated Shiba RAM test. */
#define pr_fmt(fmt) "shiba-ram-input: " fmt

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mfd/samsung/s2mpg14.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/sched.h>
#include <linux/soc/samsung/shiba.h>
#include <linux/spi/spi.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>

/*
 * One device, synchronous system PM, no runtime power cycling. The initial
 * probe may run on a deferred probe worker. After that only the two PM
 * resumes may start the controller. Removal can always power it down.
 */
static struct task_struct *owner;
static unsigned int step;
static bool started, powered, failed;
static bool enabling, io, analog, released;

/* Only the second resume follows a human start and a Power wake. */
#ifdef CONFIG_SHIBA_RAM_TOUCH_POWER_WAKE
#define INPUT_RESUME_LIMIT	230
#define INPUT_SPI_LIMIT		250
#else
#define INPUT_RESUME_LIMIT	16
#define INPUT_SPI_LIMIT		52
#endif

bool shiba_ram_input_probe_ready(void)
{
	return !started && ktime_get_boottime_seconds() < 12;
}

bool shiba_ram_input_ready(unsigned int index, bool on)
{
	return started && !failed && !owner && powered == on &&
	       step == (on ? index : index + 1);
}

static int read_controls(struct regulator *avdd, struct gpio_desc *reset, bool on)
{
	struct regmap *map = regulator_get_regmap(avdd);
	unsigned int ldo4, ldo25;

	if (IS_ERR_OR_NULL(map) || !reset || !gpiod_is_active_low(reset) ||
	    gpiod_get_direction(reset) || gpiod_get_raw_value_cansleep(reset) != on ||
	    regmap_read(map, S2MPG14_PMIC_L4CTRL, &ldo4) ||
	    regmap_read(map, S2MPG14_PMIC_L25CTRL, &ldo25) ||
	    ldo4 != (on ? 0xfc : 0x3c) || ldo25 != (on ? 0xec : 0x2c))
		return -EIO;
	return 0;
}

int shiba_ram_input_begin(struct regulator *avdd, struct gpio_desc *reset, bool on)
{
	if (owner || failed || step > 2 || powered == on)
		return -EPERM;
	if (on) {
		if ((!step && !shiba_ram_input_probe_ready()) ||
		    (step && !shiba_ram_s2idle_active()) ||
		    ktime_get_boottime_seconds() >= (step == 2 ? INPUT_RESUME_LIMIT : 16))
			return -EPERM;
		if (read_controls(avdd, reset, false))
			return -EIO;
		started = true;
	}

	enabling = on;
	owner = current;
	return 0;
}

/* Only the mode bits of the two verified S2MPG14 supplies may change. */
bool shiba_ram_touch_update(unsigned int reg, unsigned int mask, unsigned int val)
{
	if (owner != current || mask != 0xc0 || (val && (val != mask || !enabling)))
		return false;

	if (reg == S2MPG14_PMIC_L25CTRL && !analog && !released && io != !!val)
		io = !!val;
	else if (reg == S2MPG14_PMIC_L4CTRL && io && !released && analog != !!val)
		analog = !!val;
	else
		return false;
	return true;
}

bool shiba_ram_touch_drive(int value)
{
	if (owner != current || !io || !analog ||
	    (value && (!enabling || value != 1)) || released == !!value)
		return false;

	WRITE_ONCE(released, !!value);
	return true;
}

int shiba_ram_input_check(struct regulator *avdd, struct gpio_desc *reset, bool on)
{
	if (!on)
		usleep_range(2000, 2100);
	if (owner != current || enabling != on || io != on || analog != on ||
	    released != on || read_controls(avdd, reset, on)) {
		pr_err("power check failed step=%u on=%u\n", step, on);
		return -EIO;
	}
	pr_info("%s step=%u reset=%u ldo4=0x%02x ldo25=0x%02x\n",
		on ? "on" : "off", step, on, on ? 0xfc : 0x3c, on ? 0xec : 0x2c);
	if (!on)
		step++;
	WRITE_ONCE(powered, on);
	owner = NULL;
	return 0;
}

/* A failed AVDD operation must not let us remove VDDIO first. */
bool shiba_ram_input_avdd_off(struct regulator *avdd)
{
	struct regmap *map = regulator_get_regmap(avdd);
	unsigned int value;

	return owner == current && !IS_ERR_OR_NULL(map) && !released &&
	       !regmap_read(map, S2MPG14_PMIC_L4CTRL, &value) && value == 0x3c;
}

/*
 * An enable may have reached the PMIC despite an error return. Undo only
 * observed normal-mode settings, in reverse order, after the driver unwinds.
 */
void shiba_ram_input_abort(struct regulator *avdd, struct gpio_desc *reset)
{
	struct regmap *map = regulator_get_regmap(avdd);
	unsigned int value;

	failed = true;
	pr_err("power failed step=%u\n", step);
	if (owner != current)
		return;
	enabling = false;
	if (released)
		gpiod_set_value_cansleep(reset, 1);
	usleep_range(2000, 2100);
	if (!IS_ERR_OR_NULL(map) && gpiod_get_raw_value_cansleep(reset) == 0) {
		if (!regmap_read(map, S2MPG14_PMIC_L4CTRL, &value) && value == 0xfc) {
			io = true;
			analog = true;
			regmap_update_bits(map, S2MPG14_PMIC_L4CTRL, 0xc0, 0);
		}
		if (shiba_ram_input_avdd_off(avdd) &&
		    !regmap_read(map, S2MPG14_PMIC_L25CTRL, &value) && value == 0xec) {
			analog = false;
			io = true;
			regmap_update_bits(map, S2MPG14_PMIC_L25CTRL, 0xc0, 0);
		}
	}
	if (read_controls(avdd, reset, false))
		pr_err("power cleanup failed\n");
	owner = NULL;
}

/*
 * The SPI core can hand work to a different task. The host has checked
 * the target, manual CS and clocks. Limit the driver to its Berlin-D
 * confirmation, identification, layout and single-contact report paths.
 */
bool shiba_ram_spi_message(struct spi_message *msg)
{
	struct spi_transfer *xfer;
	const u8 *tx;
	unsigned int addr, len;

	if (!READ_ONCE(released) || !list_is_singular(&msg->transfers) ||
	    ktime_get_boottime_seconds() >= INPUT_SPI_LIMIT)
		return false;
	xfer = list_first_entry(&msg->transfers, struct spi_transfer, transfer_list);
	tx = xfer->tx_buf;
	len = xfer->len;
	if (!tx || len < 6 || len > 63 || xfer->cs_change ||
	    xfer->bits_per_word != 8 || xfer->speed_hz != 6240000)
		return false;
	addr = get_unaligned_be32(tx + 1);
	if (tx[0] == 0xf0 && !xfer->rx_buf) {
		if (addr == 0x10000)
			return !READ_ONCE(powered) && len == 13 &&
			       !memchr_inv(tx + 5, 0xaa, 8);
		return READ_ONCE(powered) && addr == 0x10308 && len == 6 && !tx[5];
	}
	if (tx[0] != 0xf1 || xfer->rx_buf != tx || len <= 8 ||
	    memchr_inv(tx + 5, 0xff, 3) || memchr_inv(tx + 8, 0, len - 8))
		return false;
	len -= 8;
	if (!READ_ONCE(powered))
		return addr == 0x10000 && len == 8;
	if (addr == 0x10308)
		return len == 38;
	if (READ_ONCE(step))
		return false;
	/* regmap splits 199 bytes into chunks with a 55-byte payload. */
	return (addr == 0x10014 && len == 28) ||
	       (addr == 0x10070 && (len == 2 || len == 55)) ||
	       (addr == 0x100a7 && len == 55) ||
	       (addr == 0x100de && len == 55) ||
	       (addr == 0x10115 && len == 34);
}
