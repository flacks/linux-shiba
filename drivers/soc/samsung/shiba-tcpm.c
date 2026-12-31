// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fixed-sink MAX77759 handoff on Shiba. Leave the enumerated boot link
 * alone. Register TCPCI only after a stable physical disconnect, then
 * let TCPM drive the DWC3 peripheral role switch on every cable event.
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#ifdef CONFIG_SHIBA_PHOSH_NOIRQ_TEST
#include <linux/soc/samsung/shiba-noirq.h>
#endif
#include <linux/unaligned.h>
#include <linux/usb/tcpci.h>
#include <dt-bindings/gpio/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/mutex.h>
#include <linux/usb/tcpm.h>
#include <linux/soc/samsung/shiba.h>

#define SHIBA_VENDOR_TOP	BIT(15)
#define SHIBA_BC_FLAGS		GENMASK(5, 0)
#define SHIBA_ATTACH_FLAGS	(TCPC_ALERT_CC_STATUS | TCPC_ALERT_POWER_STATUS | \
				 TCPC_ALERT_EXTENDED_STATUS | TCPC_ALERT_VBUS_DISCNCT)

#define MAX77759_BC_STATUS1	0x87
#define MAX77759_BC_ALERT1	0x80
#define MAX77759_BC_CTRL1	0x8f
#define MAX77759_USBSW_CTRL	0x93

static int shiba_usb_read(struct i2c_client *client, u8 reg, u8 *data, u16 len)
{
	struct i2c_msg msgs[] = {
		{ .addr = client->addr, .len = 1, .buf = &reg },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = len, .buf = data },
	};
	int ret;

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;
	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static const struct regmap_config shiba_attach_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

/* These are the configuration registers used by the generic fixed-sink driver. */
static const struct {
	u8 reg, bytes;
} shiba_attach_saved[] = {
	{ TCPC_TCPC_CTRL, 1 }, { TCPC_ROLE_CTRL, 1 }, { TCPC_MSG_HDR_INFO, 1 },
	{ TCPC_RX_DETECT, 1 }, { TCPC_VBUS_SINK_DISCONNECT_THRESH, 2 },
	{ TCPC_POWER_CTRL, 1 }, { TCPC_ALERT_MASK, 2 },
};

enum shiba_attach_phase { ATTACH_NEW, ATTACH_ARMED, ATTACH_MANAGING, ATTACH_ERROR };

struct shiba_attach {
	struct mutex lock;
	struct i2c_client *c;
	struct tcpci_data data;
	struct tcpci *tcpci;
	enum shiba_attach_phase phase;
	bool saved, have_sample, stopping;
	u8 original[ARRAY_SIZE(shiba_attach_saved)][2];
	u8 cc, power, initial_cc;
	unsigned int cc_events, power_events, io_errors;
	int irq;
	bool irq_enabled, irq_faulted;
	unsigned int irq_calls, irq_errors, irq_burst;
	unsigned long irq_window;
};

static int shiba_attach_init(struct tcpci *tcpci, struct tcpci_data *data)
{
	/* The firmware left VBUS detection and BC1.2 alerts enabled. */
	return 1;
}

static int shiba_attach_vbus(struct tcpci *tcpci, struct tcpci_data *data, bool source, bool sink)
{
	/* The autonomous charger already accepts this input. TCPM owns the data attachment. */
	return source ? -EOPNOTSUPP : 1;
}

static int shiba_attach_vconn(struct tcpci *tcpci, struct tcpci_data *data, bool on)
{
	return on ? -EOPNOTSUPP : 0;
}

static int shiba_attach_flags(struct shiba_attach *a, u16 *status)
{
	u8 bytes[2];
	int ret = shiba_usb_read(a->c, TCPC_ALERT, bytes, sizeof(bytes));

	if (!ret)
		*status = get_unaligned_le16(bytes);
	return ret;
}

/* Acknowledge only observed events. Other functions retain their pending bits. */
static int shiba_attach_ack(struct shiba_attach *a, u16 status)
{
	u16 clear = status & SHIBA_ATTACH_FLAGS;
	u8 vendor[2], bytes[2], bits;
	int ret;

	if (status & SHIBA_VENDOR_TOP) {
		ret = shiba_usb_read(a->c, MAX77759_BC_ALERT1, vendor, sizeof(vendor));
		if (ret)
			return ret;
		bits = vendor[0] & SHIBA_BC_FLAGS;
		if (bits) {
			ret = regmap_write(a->data.regmap, MAX77759_BC_ALERT1, bits);
			if (ret)
				return ret;
		}
		/* Keep the summary asserted for any unhandled vendor source. */
		if (!(vendor[0] & ~SHIBA_BC_FLAGS) && !vendor[1])
			clear |= SHIBA_VENDOR_TOP;
	}
	if (!clear)
		return 0;
	put_unaligned_le16(clear, bytes);
	return regmap_raw_write(a->data.regmap, TCPC_ALERT, bytes, sizeof(bytes));
}

static int shiba_attach_save(struct shiba_attach *a)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(shiba_attach_saved); i++) {
		ret = shiba_usb_read(a->c, shiba_attach_saved[i].reg, a->original[i],
				     shiba_attach_saved[i].bytes);
		if (ret)
			return ret;
	}
	a->saved = true;
	return 0;
}

static int shiba_attach_restore(struct shiba_attach *a)
{
	u8 value[2];
	int i, ret, first = 0;

	if (!a->saved)
		return 0;
	for (i = 0; i < ARRAY_SIZE(shiba_attach_saved); i++) {
		u8 reg = shiba_attach_saved[i].reg, len = shiba_attach_saved[i].bytes;

		ret = shiba_usb_read(a->c, reg, value, len);
		if (!ret && memcmp(value, a->original[i], len)) {
			ret = regmap_raw_write(a->data.regmap, reg, a->original[i], len);
			if (!ret)
				ret = shiba_usb_read(a->c, reg, value, len);
			if (!ret && memcmp(value, a->original[i], len))
				ret = -EIO;
		}
		if (ret && !first)
			first = ret;
	}
	if (!first)
		a->saved = false;
	return first;
}

static int shiba_attach_identity(struct shiba_attach *a, bool present)
{
	u8 first[2], last[2], sw, role, bc, ctrl;
	int ret;

	ret = shiba_usb_read(a->c, TCPC_CC_STATUS, first, 2);
	if (ret)
		return ret;
	ret = shiba_usb_read(a->c, TCPC_ROLE_CTRL, &role, 1);
	if (ret)
		return ret;
	ret = shiba_usb_read(a->c, MAX77759_USBSW_CTRL, &sw, 1);
	if (ret)
		return ret;
	ret = shiba_usb_read(a->c, MAX77759_BC_STATUS1, &bc, 1);
	if (ret)
		return ret;
	ret = shiba_usb_read(a->c, MAX77759_BC_CTRL1, &ctrl, 1);
	if (ret)
		return ret;
	ret = shiba_usb_read(a->c, TCPC_CC_STATUS, last, 2);
	if (ret)
		return ret;
	if (memcmp(first, last, 2))
		return -EAGAIN;
	if (role != 0x0a || ctrl != 0x81 ||
	    !(last[1] & TCPC_POWER_STATUS_VBUS_DET) ||
	    last[1] & (TCPC_POWER_STATUS_SOURCING_VBUS | TCPC_POWER_STATUS_UNINIT))
		return -ENOLINK;
	if (present) {
		/* Require the same Rp on exactly one pin in either orientation. */
		if (last[0] != (TCPC_CC_STATUS_TERM | TCPC_CC_STATUS_CC1) &&
		    last[0] != (TCPC_CC_STATUS_TERM | TCPC_CC_STATUS_CC2))
			return -ENOLINK;
		if (!(last[1] & TCPC_POWER_STATUS_VBUS_PRES) ||
		    sw != 9 || (bc & BIT(6)) || ((bc & 3) != 1 && (bc & 3) != 2))
			return -ENOLINK;
		a->initial_cc = last[0];
	} else if (last[0] != 0x10 || last[1] & (TCPC_POWER_STATUS_VBUS_PRES |
		   TCPC_POWER_STATUS_SINKING_VBUS) || sw || (bc & (BIT(6) | 3))) {
		return -EAGAIN;
	}
	return 0;
}

static int shiba_attach_begin(struct shiba_attach *a)
{
	struct tcpci *tcpci;
	u16 off;
	int ret;

	ret = shiba_attach_identity(a, false);
	if (ret)
		return ret;
	ret = shiba_attach_save(a);
	if (ret)
		return ret;
	ret = shiba_attach_flags(a, &off);
	if (!ret)
		ret = shiba_attach_ack(a, off);
	if (ret)
		goto fail;
	if (!devres_open_group(&a->c->dev, a, GFP_KERNEL)) {
		ret = -ENOMEM;
		goto fail;
	}
	tcpci = tcpci_register_port(&a->c->dev, &a->data);
	devres_close_group(&a->c->dev, a);
	if (IS_ERR(tcpci)) {
		ret = PTR_ERR(tcpci);
		devres_release_group(&a->c->dev, a);
		goto fail;
	}
	a->tcpci = tcpci;
	a->phase = ATTACH_MANAGING;
	dev_info(&a->c->dev, "fixed-sink TCPM registered after detach alert=%#06x\n", off);
	return 0;
fail:
	a->phase = ATTACH_ERROR;
	if (shiba_attach_restore(a))
		dev_err(&a->c->dev, "could not restore configuration after TCPM setup failure\n");
	return ret;
}

static int shiba_attach_step(struct shiba_attach *a)
{
	struct tcpm_port *port = tcpci_get_tcpm_port(a->tcpci);
	u8 raw[2];
	u16 alert;
	int ret;

	ret = shiba_attach_flags(a, &alert);
	if (ret)
		return ret;
	ret = shiba_attach_ack(a, alert);
	if (ret)
		return ret;
	/* Reread levels after W1C so an edge during acknowledgement is preserved. */
	ret = shiba_usb_read(a->c, TCPC_CC_STATUS, raw, 2);
	if (ret)
		return ret;
	if (!a->have_sample || raw[0] != a->cc || (alert & TCPC_ALERT_CC_STATUS)) {
		tcpm_cc_change(port);
		a->cc_events++;
	}
	if (!a->have_sample || ((raw[1] ^ a->power) & TCPC_POWER_STATUS_VBUS_PRES) ||
	    alert & (TCPC_ALERT_POWER_STATUS | TCPC_ALERT_VBUS_DISCNCT | TCPC_ALERT_EXTENDED_STATUS)) {
		tcpm_vbus_change(port);
		a->power_events++;
	}
	a->cc = raw[0];
	a->power = raw[1];
	a->have_sample = true;
	return 0;
}

static void shiba_irq_enable(struct shiba_attach *a)
{
	if (a->irq && !a->irq_enabled && !a->irq_faulted &&
	    !a->stopping && (a->phase == ATTACH_ARMED || a->phase == ATTACH_MANAGING)) {
		a->irq_enabled = true;
		enable_irq(a->irq);
	}
}

static void shiba_irq_disable(struct shiba_attach *a)
{
	if (a->irq_enabled) {
		disable_irq_nosync(a->irq);
		a->irq_enabled = false;
	}
}

/* CC and VBUS can fall separately. Wait only in response to a real alert. */
static int shiba_irq_first_detach(struct shiba_attach *a)
{
	u8 raw[2];
	u16 flags;
	int i, ret;

	for (i = 0; i < 10; i++) {
		ret = shiba_attach_begin(a);
		if (!ret)
			return shiba_attach_step(a);
		if (ret != -EAGAIN)
			return ret;
		ret = shiba_usb_read(a->c, TCPC_CC_STATUS, raw, sizeof(raw));
		if (ret)
			return ret;
		if (raw[0] == a->initial_cc && raw[1] & TCPC_POWER_STATUS_VBUS_PRES)
			break;
		usleep_range(18000, 22000);
	}

	/* Leave an unrelated vendor source latched for its owner. */
	ret = shiba_attach_flags(a, &flags);
	if (!ret)
		ret = shiba_attach_ack(a, flags);
	if (ret)
		return ret;

	/* Account for an unplug edge that raced the acknowledgement. */
	ret = shiba_attach_begin(a);
	if (!ret)
		return shiba_attach_step(a);
	return ret == -EAGAIN ? 0 : ret;
}

static irqreturn_t shiba_tcpc_irq_thread(int irq, void *ptr)
{
	struct shiba_attach *a = ptr;
	int ret;

	mutex_lock(&a->lock);
	if (!a->irq_enabled || a->stopping)
		goto out;
	a->irq_calls++;
	if (time_after_eq(jiffies, a->irq_window + HZ)) {
		a->irq_window = jiffies;
		a->irq_burst = 0;
	}
	if (++a->irq_burst > 128) {
		ret = -EOVERFLOW;
		goto fault;
	}
	ret = a->phase == ATTACH_ARMED ? shiba_irq_first_detach(a) : shiba_attach_step(a);
	if (ret) {
		a->io_errors++;
		if (a->phase == ATTACH_ERROR || ++a->irq_errors >= 3)
			goto fault;
	} else {
		a->irq_errors = 0;
	}
	goto out;
fault:
	a->irq_faulted = true;
	shiba_irq_disable(a);
	dev_err(&a->c->dev, "MAX77759 alert IRQ paused after service error %d\n", ret);
out:
	mutex_unlock(&a->lock);
	return IRQ_HANDLED;
}

/* The disabled stock node carries a GPIO specifier, not an IRQ specifier. */
static int shiba_irq_number(void)
{
	struct device_node *stock __free(device_node) =
		of_find_node_by_path("/hsi2c@10CB0000/max77759tcpc@25");
	struct device_node *bank __free(device_node) =
		of_find_node_by_path("/pinctrl@154D0000/gpa8");
	struct gpio_device *gdev;
	struct gpio_desc *desc;
	struct of_phandle_args spec;
	int ret;

	if (!stock || !bank)
		return -ENODEV;
	ret = of_parse_phandle_with_args(stock, "usbpd,usbpd_int", "#gpio-cells", 0, &spec);
	if (ret)
		return ret;
	ret = spec.np == bank && spec.args_count == 2 && spec.args[0] == 3 &&
	      spec.args[1] == GPIO_ACTIVE_LOW ? 0 : -EINVAL;
	of_node_put(spec.np);
	if (ret)
		return ret;
	gdev = gpio_device_find_by_fwnode(of_fwnode_handle(bank));
	if (!gdev)
		return -EPROBE_DEFER;
	desc = gpio_device_get_desc(gdev, spec.args[0]);
	ret = IS_ERR(desc) ? PTR_ERR(desc) : gpiod_to_irq(desc);
	gpio_device_put(gdev);
	return ret ? ret : -ENXIO;
}

static ssize_t status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	u8 data[2];
	int ret;

	/* CC_STATUS and POWER_STATUS are consecutive, read-only TCPCI bytes. */
	ret = shiba_usb_read(to_i2c_client(dev), TCPC_CC_STATUS, data, sizeof(data));
	if (ret)
		return ret;

	return sysfs_emit(buf, "cc=0x%02x power=0x%02x detect=%u present=%u\n",
			  data[0], data[1], !!(data[1] & TCPC_POWER_STATUS_VBUS_DET),
			  !!(data[1] & TCPC_POWER_STATUS_VBUS_PRES));
}
static DEVICE_ATTR_RO(status);

static ssize_t data_path_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct i2c_client *client = to_i2c_client(dev);
	u8 sw, role, ctrl, status;
	int ret;

	ret = shiba_usb_read(client, MAX77759_USBSW_CTRL, &sw, 1);
	if (ret)
		return ret;
	ret = shiba_usb_read(client, TCPC_ROLE_CTRL, &role, 1);
	if (ret)
		return ret;
	ret = shiba_usb_read(client, MAX77759_BC_CTRL1, &ctrl, 1);
	if (ret)
		return ret;
	ret = shiba_usb_read(client, MAX77759_BC_STATUS1, &status, 1);
	if (ret)
		return ret;

	return sysfs_emit(buf, "switch=0x%02x role=0x%02x bc_ctrl=0x%02x bc_status=0x%02x\n",
			  sw, role, ctrl, status);
}
static DEVICE_ATTR_RO(data_path);


static ssize_t link_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	static const char * const phases[] = { "new", "armed", "managing", "error" };
	struct shiba_attach *a = dev_get_drvdata(dev);
	ssize_t len;

	mutex_lock(&a->lock);
	len = sysfs_emit(buf, "%s irq=%d enabled=%u threads=%u cc=%u power=%u errors=%u faulted=%u\n",
			 phases[a->phase], a->irq, a->irq_enabled, a->irq_calls,
			 a->cc_events, a->power_events, a->io_errors, a->irq_faulted);
	mutex_unlock(&a->lock);
	return len;
}
static DEVICE_ATTR_RO(link);

static ssize_t arm_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct shiba_attach *a = dev_get_drvdata(dev);
	u16 flags;
	int ret;

	if (!sysfs_streq(buf, "arm"))
		return -EINVAL;

	mutex_lock(&a->lock);
	if (a->stopping || a->phase != ATTACH_NEW) {
		ret = -EBUSY;
		goto out;
	}
	ret = shiba_attach_identity(a, true);
	if (!ret)
		ret = shiba_attach_flags(a, &flags);
	if (!ret && flags)
		ret = -EBUSY;
	if (!ret) {
		a->phase = ATTACH_ARMED;
		shiba_irq_enable(a);
	}
out:
	mutex_unlock(&a->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(arm);

static struct attribute *shiba_tcpm_attrs[] = {
	&dev_attr_status.attr, &dev_attr_data_path.attr,
	&dev_attr_link.attr, &dev_attr_arm.attr, NULL
};
ATTRIBUTE_GROUPS(shiba_tcpm);

static void shiba_tcpm_stop(struct i2c_client *client)
{
	struct shiba_attach *a = i2c_get_clientdata(client);

	mutex_lock(&a->lock);
	a->stopping = true;
	shiba_irq_disable(a);
	mutex_unlock(&a->lock);
	synchronize_irq(a->irq);
	if (a->tcpci) {
		tcpci_unregister_port(a->tcpci);
		a->tcpci = NULL;
		devres_release_group(&client->dev, a);
	}
	if (shiba_attach_restore(a))
		dev_err(&client->dev, "could not restore port configuration\n");
}

static void shiba_put_connector(void *node)
{
	of_node_put(node);
}

static int shiba_tcpm_probe(struct i2c_client *client)
{
	struct device_node *stock __free(device_node) =
		of_find_node_by_path("/hsi2c@10CB0000/max77759tcpc@25");
	struct device_node *bus __free(device_node) =
		of_find_node_by_path("/usi@10cb00c0/i2c@10cb0000");
	struct device_node *connector;
	struct shiba_attach *a;
	struct device *dev = &client->dev;
	u8 pid, rev[2];
	u32 addr;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA") || !bus ||
	    client->adapter->dev.of_node != bus || client->flags & I2C_CLIENT_TEN ||
	    !i2c_check_functionality(client->adapter, I2C_FUNC_I2C) ||
	    client->addr != 0x25 || !of_device_is_compatible(stock, "max77759tcpc") ||
	    of_device_is_available(stock) || of_property_read_u32(stock, "reg", &addr) ||
	    addr != client->addr)
		return -ENODEV;

	ret = shiba_usb_read(client, TCPC_PRODUCT_ID, &pid, sizeof(pid));
	if (!ret)
		ret = shiba_usb_read(client, TCPC_BCD_DEV, rev, sizeof(rev));
	if (ret)
		return dev_err_probe(dev, ret, "reading TCPC identity\n");
	if (pid != 0x59 || get_unaligned_le16(rev) != 2)
		return -ENODEV;

	a = devm_kzalloc(dev, sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;
	a->c = client;
	mutex_init(&a->lock);
	i2c_set_clientdata(client, a);
	a->data.regmap = devm_regmap_init_i2c(client, &shiba_attach_regmap);
	if (IS_ERR(a->data.regmap))
		return PTR_ERR(a->data.regmap);
	a->data.init = shiba_attach_init;
	a->data.set_vbus = shiba_attach_vbus;
	a->data.set_vconn = shiba_attach_vconn;
	a->data.auto_discharge_disconnect = true;
	connector = of_find_node_by_path("/shiba-usb-handoff/usb@11210000/connector");
	if (!connector)
		return -ENODEV;
	ret = devm_add_action_or_reset(dev, shiba_put_connector, connector);
	if (ret)
		return ret;
	a->data.connector = of_fwnode_handle(connector);

	a->irq = shiba_irq_number();
	if (a->irq < 0)
		return dev_err_probe(dev, a->irq, "resolving GPA8.3 alert\n");
	return devm_request_threaded_irq(dev, a->irq, NULL, shiba_tcpc_irq_thread,
					 IRQF_TRIGGER_LOW | IRQF_ONESHOT | IRQF_NO_AUTOEN,
					 "shiba-max77759-alert", a);
}

static const struct i2c_device_id shiba_tcpm_ids[] = {
	{ .name = "shiba-tcpm" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, shiba_tcpm_ids);

#ifdef CONFIG_SHIBA_RAM_USB_TCPM
/*
 * The attached-cable RAM test has no USB wake source. Drain the alert
 * thread before the parent I2C adapter stops accepting transfers.
 */
static int shiba_tcpm_suspend(struct device *dev)
{
	struct shiba_attach *a = dev_get_drvdata(dev);
	bool ready;

	if (!shiba_ram_s2idle_active())
		return -EBUSY;

	disable_irq(a->irq);
	mutex_lock(&a->lock);
#ifdef CONFIG_SHIBA_RAM_USB_MANAGED
	ready = a->phase == ATTACH_MANAGING && a->tcpci && !a->stopping &&
		a->irq_enabled && !a->irq_faulted && !a->io_errors &&
		a->have_sample && a->cc == a->initial_cc &&
		(a->power & TCPC_POWER_STATUS_VBUS_PRES);
#else
	ready = a->phase == ATTACH_ARMED && !a->tcpci && !a->stopping &&
		a->irq_enabled && !a->irq_faulted && !a->irq_calls && !a->io_errors;
#endif
	mutex_unlock(&a->lock);
#ifdef CONFIG_SHIBA_RAM_USB_MANAGED
	if (ready)
		ready = shiba_tcpm_sink_idle(tcpci_get_tcpm_port(a->tcpci));
#endif
	if (!ready) {
		enable_irq(a->irq);
		return -EBUSY;
	}
#ifdef CONFIG_SHIBA_RAM_USB_MANAGED
	pr_info("shiba-ram-tcpm: managed alert paused\n");
#else
	pr_info("shiba-ram-tcpm: alert paused\n");
#endif
	return 0;
}

static int shiba_tcpm_resume(struct device *dev)
{
	struct shiba_attach *a = dev_get_drvdata(dev);

	enable_irq(a->irq);
#ifdef CONFIG_SHIBA_RAM_USB_MANAGED
	pr_info("shiba-ram-tcpm: managed alert resumed\n");
#else
	pr_info("shiba-ram-tcpm: alert resumed\n");
#endif
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(shiba_tcpm_pm, shiba_tcpm_suspend, shiba_tcpm_resume);
#endif

static struct i2c_driver shiba_tcpm_driver = {
	.driver = {
		.name = "shiba-tcpm",
		.dev_groups = shiba_tcpm_groups,
#ifdef CONFIG_SHIBA_RAM_USB_TCPM
		.pm = &shiba_tcpm_pm,
#endif
	},
	.probe = shiba_tcpm_probe,
	.remove = shiba_tcpm_stop,
	.shutdown = shiba_tcpm_stop,
	.id_table = shiba_tcpm_ids,
};
module_i2c_driver(shiba_tcpm_driver);

#ifdef CONFIG_SHIBA_PHOSH_NOIRQ_TEST
/* The alert thread needs the I2C IRQ. Drain it before suspending that IRQ. */
int shiba_tcpm_quiesce(bool hold)
{
	static struct device *paused;
#ifdef CONFIG_SHIBA_PHOSH_WIFI_UNPLUGGED_TEST
	static unsigned int unplugged_irqs;
	bool managed, detached;
#endif
	struct shiba_attach *a;
	bool ready;

	/* Called only by the synchronous test under system_transition_mutex. */
	if (hold) {
		if (paused)
			return -EBUSY;
		paused = driver_find_next_device(&shiba_tcpm_driver.driver, NULL);
	}
	if (!paused)
		return -ENODEV;
	a = dev_get_drvdata(paused);
	if (hold)
		disable_irq(a->irq);
	mutex_lock(&a->lock);
#ifdef CONFIG_SHIBA_PHOSH_WIFI_UNPLUGGED_TEST
	/*
	 * First detach already passed shiba_attach_identity(a, false).
	 * Pin the serviced IRQ count across all three freezes. Live status
	 * reads belong outside the freezer since each resets the adapter.
	 */
	managed = a->phase == ATTACH_MANAGING && a->tcpci && !a->stopping &&
		a->irq_enabled && !a->irq_faulted && !a->io_errors && a->have_sample &&
		a->cc_events && a->cc_events <= a->irq_calls &&
		a->power_events && a->power_events <= a->irq_calls &&
		(!unplugged_irqs || unplugged_irqs == a->irq_calls);
	/*
	 * After the fixed-sink handoff the MAX77759 can set LOOK4CONNECTION
	 * with Rd on both pins and no partner. As in tcpci_get_cc(), decode
	 * the two open pins independently of that bit. Keep the initial
	 * handoff strict and require the TCPM sink to be idle below.
	 */
	detached = (a->cc & ~TCPC_CC_STATUS_TOGGLING) == TCPC_CC_STATUS_TERM &&
		a->power == TCPC_POWER_STATUS_VBUS_DET;
	if (managed && detached && !unplugged_irqs)
		unplugged_irqs = a->irq_calls;
	mutex_unlock(&a->lock);
	ready = managed && detached &&
		shiba_tcpm_unplugged_idle(tcpci_get_tcpm_port(a->tcpci));
	if (ready)
		pr_info("shiba-unplugged: tcpm idle hold=%u\n", hold);
	else
		pr_warn("shiba-unplugged: tcpm reject hold=%u managed=%u detached=%u\n",
			hold, managed, detached);
#else
	ready = a->phase == ATTACH_ARMED && !a->tcpci && !a->stopping &&
		a->irq_enabled && !a->irq_faulted && !a->irq_calls && !a->io_errors;
	mutex_unlock(&a->lock);
#endif
	if (!hold || !ready) {
		enable_irq(a->irq);
		put_device(paused);
		paused = NULL;
	}
	return ready ? 0 : -EBUSY;
}
#endif

MODULE_DESCRIPTION("Shiba MAX77759 fixed-sink peripheral handoff");
MODULE_LICENSE("GPL");
