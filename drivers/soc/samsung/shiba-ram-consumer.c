// SPDX-License-Identifier: GPL-2.0-only
/* Isolated checks of the Goodix resources around two timer wakes. */
#define pr_fmt(fmt) "shiba-ram-consumer: " fmt

#include <linux/device.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mfd/samsung/s2mpg14.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/sched.h>
#include <linux/soc/samsung/shiba.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

struct shiba_ram_consumer {
#ifdef CONFIG_SHIBA_RAM_TOUCH_IDENTITY
	struct spi_device *spi;
	u8 identity[28];
#endif
	struct regulator *avdd;
	struct regulator *vddio;
	struct gpio_desc *reset;
	unsigned int step;
	int raw;
	bool failed;
};

#ifdef CONFIG_SHIBA_RAM_TOUCH_RESET
static int shiba_ram_check_reset(struct shiba_ram_consumer *test, int raw)
{
	unsigned int step = test->step;
	int before, after;

	if (raw)
		return -EIO;
	before = gpiod_get_direction(test->reset);
	if (before != 0 && (step || before != 1))
		return -EIO;
	/* Logical assertion drives active-low reset to the sampled level. */
	if (!step && (!shiba_ram_acpm_ready(step) ||
		      gpiod_direction_output(test->reset, 1)))
		return -EIO;
	if (!shiba_ram_acpm_ready(step))
		return -EIO;
	after = gpiod_get_direction(test->reset);
	if (after || !shiba_ram_acpm_ready(step) ||
	    gpiod_get_raw_value_cansleep(test->reset) != 0 ||
	    !shiba_ram_acpm_ready(step))
		return -EIO;
	pr_info("reset step=%u before=%d after=0 raw=0\n", step, before);
	return 0;
}
#endif

#ifdef CONFIG_SHIBA_RAM_TOUCH_POWER
/* Only single-threaded PID 1 can issue or consume a synchronous request. */
static struct {
	unsigned int reg;
	unsigned int val;
	unsigned int step;
} touch_gate;

bool shiba_ram_touch_update(unsigned int reg, unsigned int mask, unsigned int val)
{
	if (current->pid != 1 || !touch_gate.reg || reg != touch_gate.reg ||
	    val != touch_gate.val || mask != 0xc0)
		return false;
	/* Never start another enable after the deadline. Still allow cleanup. */
	if (val && !shiba_ram_acpm_ready(touch_gate.step))
		return false;
	touch_gate.reg = 0;
	return true;
}

static int shiba_ram_touch_switch(struct shiba_ram_consumer *test, struct regmap *map,
				  bool analog, bool on, bool *held)
{
	struct regulator *supply = analog ? test->avdd : test->vddio;
	unsigned int reg = analog ? S2MPG14_PMIC_L4CTRL : S2MPG14_PMIC_L25CTRL;
	unsigned int value;
	bool sent;
	int ret;

	if (on && !shiba_ram_acpm_ready(test->step))
		return -ETIME;
	touch_gate.step = test->step;
	touch_gate.val = on ? 0xc0 : 0;
	touch_gate.reg = reg;
	ret = on ? regulator_enable(supply) : regulator_disable(supply);
	sent = !touch_gate.reg;
	touch_gate.reg = 0;
	if (!ret)
		*held = on;

	/*
	 * Firmware may apply an enable before reporting an error. The core
	 * owns no reference in that case. Only undo a confirmed transition
	 * to the expected normal mode, never a blind retry or selector write.
	 */
	if (on && sent && ret && !regmap_read(map, reg, &value) &&
	    value == (analog ? 0xfc : 0xec)) {
		touch_gate.val = 0;
		touch_gate.reg = reg;
		if (regmap_update_bits(map, reg, 0xc0, 0))
			pr_err("failed to clear unclaimed supply\n");
		touch_gate.reg = 0;
	}
	return ret ?: (sent ? 0 : -EIO);
}

static int shiba_ram_touch_verify(struct shiba_ram_consumer *test, struct regmap *map,
				  unsigned int expected4, unsigned int expected25, bool log)
{
	unsigned int ldo4, ldo25;

	if (regmap_read(map, S2MPG14_PMIC_L4CTRL, &ldo4) ||
	    regmap_read(map, S2MPG14_PMIC_L25CTRL, &ldo25) ||
	    ldo4 != expected4 || ldo25 != expected25 ||
	    gpiod_get_direction(test->reset) ||
	    gpiod_get_raw_value_cansleep(test->reset) != 0 ||
	    !shiba_ram_acpm_ready(test->step))
		return -EIO;
	if (log)
		pr_info("power step=%u ldo4=0x%02x ldo25=0x%02x reset=0\n",
			test->step, ldo4, ldo25);
	return 0;
}

#ifdef CONFIG_SHIBA_RAM_TOUCH_RELEASE
/* One physical level per synchronous call, with active-low descriptor semantics. */
static int reset_target = -1;

bool shiba_ram_touch_drive(int value)
{
	if (current->pid != 1 || reset_target < 0 || value != reset_target ||
	    (value && !shiba_ram_acpm_ready(touch_gate.step)))
		return false;
	reset_target = -1;
	return true;
}

static int shiba_ram_touch_set(struct shiba_ram_consumer *test, int level)
{
	int ret;

	reset_target = level;
	ret = gpiod_set_value_cansleep(test->reset, !level);
	if (reset_target >= 0) {
		reset_target = -1;
		return -EIO;
	}
	return ret;
}

#ifdef CONFIG_SHIBA_RAM_TOUCH_IDENTITY
/* Berlin-D read at 0x10014, three dummy bytes, then clocks for 28 bytes. */
static const u8 shiba_identity_cmd[36] = { 0xf1, 0, 1, 0, 0x14, 0xff, 0xff, 0xff };
static struct spi_message *pending_identity;

/* The SPI worker may differ from the submitting task. Consume this message once. */
bool shiba_ram_spi_message(struct spi_message *msg)
{
	struct spi_transfer *xfer;

	if (!msg || cmpxchg(&pending_identity, msg, NULL) != msg ||
	    !list_is_singular(&msg->transfers))
		return false;
	xfer = list_first_entry(&msg->transfers, struct spi_transfer, transfer_list);
	return xfer->len == sizeof(shiba_identity_cmd) && xfer->tx_buf &&
	       xfer->rx_buf && xfer->bits_per_word == 8 && xfer->speed_hz == 6240000 &&
	       !xfer->cs_change && !memcmp(xfer->tx_buf, shiba_identity_cmd, xfer->len);
}

static noinline int shiba_ram_touch_identity(struct shiba_ram_consumer *test)
{
	const size_t len = sizeof(shiba_identity_cmd);
	const size_t payload = sizeof(test->identity) - sizeof(u16);
	struct spi_transfer xfer = { .len = len, .bits_per_word = 8, .speed_hz = 6240000 };
	struct spi_message msg;
	bool valid = false;
	u16 checksum = 0;
	u8 *version;
	size_t i;
	int ret;

	u8 *buf __free(kfree) = kzalloc(2 * len, GFP_KERNEL);

	if (!buf)
		return -ENOMEM;
	memcpy(buf, shiba_identity_cmd, len);
	xfer.tx_buf = buf;
	xfer.rx_buf = buf + len;
	spi_message_init_with_transfers(&msg, &xfer, 1);
	msleep(100);
	if (!shiba_ram_acpm_ready(test->step) || gpiod_get_direction(test->reset) ||
	    gpiod_get_raw_value_cansleep(test->reset) != 1)
		return -EIO;
	if (cmpxchg(&pending_identity, NULL, &msg))
		return -EBUSY;
	ret = spi_sync(test->spi, &msg);
	if (xchg(&pending_identity, NULL) || ret || msg.status || msg.actual_length != len ||
	    !shiba_ram_acpm_ready(test->step)) {
		pr_err("identity transfer failed step=%u ret=%d status=%d len=%u\n",
		       test->step, ret, msg.status, msg.actual_length);
		return -EIO;
	}
	version = buf + len + 8;
	for (i = 0; i < payload; i++) {
		checksum += version[i];
		valid |= version[i] != 0 && version[i] != 0xff;
	}
	if (!valid || checksum != get_unaligned_le16(version + payload)) {
		pr_err("identity checksum failed step=%u\n", test->step);
		return -EBADMSG;
	}
	if (!test->step)
		memcpy(test->identity, version, sizeof(test->identity));
	else if (memcmp(test->identity, version, sizeof(test->identity))) {
		pr_err("identity changed step=%u\n", test->step);
		return -EIO;
	}
	pr_info("identity step=%u bytes=28 checksum=ok match=1\n", test->step);
	return 0;
}
#endif

static int shiba_ram_touch_release(struct shiba_ram_consumer *test)
{
	int ret, drive, direction, immediate, settled;

	if (!shiba_ram_acpm_ready(test->step))
		return -ETIME;
	ret = shiba_ram_touch_set(test, 1);
	if (!ret) {
		usleep_range(4000, 4100);
		if (gpiod_get_direction(test->reset) ||
		    gpiod_get_raw_value_cansleep(test->reset) != 1 ||
		    !shiba_ram_acpm_ready(test->step))
			ret = -EIO;
		else
			pr_info("release step=%u raw=1\n", test->step);
	}

#ifdef CONFIG_SHIBA_RAM_TOUCH_IDENTITY
	if (!ret)
		ret = shiba_ram_touch_identity(test);
#endif
	/* Always drive reset low again, including after an uncertain release. */
	drive = shiba_ram_touch_set(test, 0);
	immediate = gpiod_get_raw_value_cansleep(test->reset);
	/* Use the Berlin reset pulse interval before testing the pin again. */
	usleep_range(2000, 2100);
	direction = gpiod_get_direction(test->reset);
	settled = gpiod_get_raw_value_cansleep(test->reset);
	if (drive || (immediate != 0 && immediate != 1) || direction || settled ||
	    !shiba_ram_acpm_ready(test->step)) {
		pr_err("reset failed step=%u drive=%d immediate=%d direction=%d settled=%d\n",
		       test->step, drive, immediate, direction, settled);
		return -EIO;
	}
	if (!ret)
		pr_info("reassert step=%u immediate=%d raw=0\n", test->step, immediate);
	return ret;
}
#endif

static noinline int shiba_ram_touch_cycle(struct shiba_ram_consumer *test)
{
	struct regmap *map = regulator_get_regmap(test->vddio);
	bool io = false, analog = false;
	int ret;

	if (IS_ERR(map) || !map || map != regulator_get_regmap(test->avdd) ||
	    shiba_ram_touch_verify(test, map, 0x3c, 0x2c, false))
		return -EIO;
	ret = shiba_ram_touch_switch(test, map, false, true, &io);
	if (ret)
		goto off;
	usleep_range(3000, 3100);
	ret = shiba_ram_touch_verify(test, map, 0x3c, 0xec, true);
	if (ret)
		goto off;
	ret = shiba_ram_touch_switch(test, map, true, true, &analog);
	if (ret)
		goto off;
	usleep_range(15000, 15100);
	ret = shiba_ram_touch_verify(test, map, 0xfc, 0xec, true);
#ifdef CONFIG_SHIBA_RAM_TOUCH_RELEASE
	if (!ret)
		ret = shiba_ram_touch_release(test);
#endif
off:
	/* Unwind both references even on a bad readback or an expired window. */
	if (analog) {
		if (shiba_ram_touch_switch(test, map, true, false, &analog))
			ret = -EIO;
		if (shiba_ram_touch_verify(test, map, 0x3c, 0xec, !ret))
			ret = -EIO;
	}
	if (io && shiba_ram_touch_switch(test, map, false, false, &io))
		ret = -EIO;
	if (shiba_ram_touch_verify(test, map, 0x3c, 0x2c, !ret))
		return -EIO;
	return ret;
}
#endif

static ssize_t shiba_ram_consumer_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct shiba_ram_consumer *test = dev_get_drvdata(dev);
	unsigned int step = test->step;
	int raw, avdd, vddio;

	/* Only the single-threaded RAM init can consume each checkpoint. */
	if (test->failed || !shiba_ram_acpm_ready(step))
		return -EPERM;
	test->failed = true;
	raw = gpiod_get_raw_value_cansleep(test->reset);
	if ((raw != 0 && raw != 1) || (step && raw != test->raw))
		return -EIO;
	if (!shiba_ram_acpm_ready(step) || regulator_is_enabled(test->avdd) ||
	    !shiba_ram_acpm_ready(step) || regulator_is_enabled(test->vddio) ||
	    !shiba_ram_acpm_ready(step))
		return -EIO;
	avdd = regulator_get_voltage(test->avdd);
	if (avdd != 3300000 || !shiba_ram_acpm_ready(step))
		return -EIO;
	vddio = regulator_get_voltage(test->vddio);
	if (vddio != 1800000 || !shiba_ram_acpm_ready(step))
		return -EIO;
#ifdef CONFIG_SHIBA_RAM_TOUCH_RESET
	if (shiba_ram_check_reset(test, raw))
		return -EIO;
#endif
#ifdef CONFIG_SHIBA_RAM_TOUCH_POWER
	if (shiba_ram_touch_cycle(test))
		return -EIO;
#endif

	pr_info("step=%u reset_raw=%d avdd_uv=%d vddio_uv=%d enabled=0\n",
		step, raw, avdd, vddio);
	test->raw = raw;
	test->step++;
	test->failed = false;
#ifdef CONFIG_SHIBA_RAM_TOUCH_IDENTITY
	return sysfs_emit(buf, "identity-off\n");
#elif defined(CONFIG_SHIBA_RAM_TOUCH_RELEASE)
	return sysfs_emit(buf, "reset-off\n");
#elif defined(CONFIG_SHIBA_RAM_TOUCH_POWER)
	return sysfs_emit(buf, "cycle-off\n");
#elif defined(CONFIG_SHIBA_RAM_TOUCH_RESET)
	return sysfs_emit(buf, "output-low\n");
#else
	return sysfs_emit(buf, "match\n");
#endif
}
static DEVICE_ATTR_RO(shiba_ram_consumer);

static struct attribute *shiba_ram_consumer_attrs[] = {
	&dev_attr_shiba_ram_consumer.attr,
	NULL,
};
ATTRIBUTE_GROUPS(shiba_ram_consumer);

static int shiba_ram_consumer_probe(struct device *dev)
{
#ifdef CONFIG_SHIBA_RAM_TOUCH_IDENTITY
	struct device_node *node __free(device_node) =
		of_find_node_by_path("/usi@111d00c0/spi@111d0000/touch@0");
#else
	struct device_node *node __free(device_node) =
		of_find_node_by_path("/shiba-ram-consumer");
#endif
	struct shiba_ram_consumer *test;

	if (!of_machine_is_compatible("google,ZUMA SHIBA") ||
	    !shiba_spi20_adapter_ready() || !node || node != dev->of_node)
		return -ENODEV;
	test = devm_kzalloc(dev, sizeof(*test), GFP_KERNEL);
	if (!test)
		return -ENOMEM;
	/* Both handles are mandatory. Do not accept a dummy regulator. */
	test->avdd = devm_regulator_get_optional(dev, "avdd");
	if (IS_ERR(test->avdd))
		return PTR_ERR(test->avdd);
	test->vddio = devm_regulator_get_optional(dev, "vddio");
	if (IS_ERR(test->vddio))
		return PTR_ERR(test->vddio);
	test->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(test->reset))
		return PTR_ERR(test->reset);
	if (!gpiod_is_active_low(test->reset))
		return -EINVAL;
#ifdef CONFIG_SHIBA_RAM_TOUCH_IDENTITY
	test->spi = to_spi_device(dev);
#endif
	dev_set_drvdata(dev, test);
	pr_info("acquired GPP21-2 active-low AVDD VDDIO\n");
	return 0;
}

static const struct of_device_id shiba_ram_consumer_match[] = {
	{ .compatible = "google,shiba-ram-consumer" },
	{}
};

#ifdef CONFIG_SHIBA_RAM_TOUCH_IDENTITY
static int shiba_ram_spi_probe(struct spi_device *spi)
{
	return shiba_ram_consumer_probe(&spi->dev);
}

static const struct spi_device_id shiba_ram_ids[] = {
	{ "shiba-ram-consumer" },
	{}
};

static struct spi_driver shiba_ram_consumer_driver = {
	.probe = shiba_ram_spi_probe,
	.id_table = shiba_ram_ids,
#else
static int shiba_ram_platform_probe(struct platform_device *pdev)
{
	return shiba_ram_consumer_probe(&pdev->dev);
}

static struct platform_driver shiba_ram_consumer_driver = {
	.probe = shiba_ram_platform_probe,
#endif
	.driver = {
		.name = "shiba-ram-consumer",
		.of_match_table = shiba_ram_consumer_match,
		.dev_groups = shiba_ram_consumer_groups,
		.suppress_bind_attrs = true,
	},
};
#ifdef CONFIG_SHIBA_RAM_TOUCH_IDENTITY
module_spi_driver(shiba_ram_consumer_driver);
#else
builtin_platform_driver(shiba_ram_consumer_driver);
#endif
