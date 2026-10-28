// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright 2020 Samsung Electronics Co., Ltd.
 * Copyright 2020 Google LLC.
 * Copyright 2024 Linaro Ltd.
 */

#include <linux/align.h>
#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/interrupt.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox_controller.h>
#include <linux/mailbox/exynos-message.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#define EXYNOS_MBOX_INTMR0		0x28	/* Interrupt Mask Register 0 */
#define EXYNOS_MBOX_INTCR0		0x24	/* Interrupt Clear Register 0 */
#define EXYNOS_MBOX_INTSR0		0x2c	/* Raw Interrupt Status 0 */
#define EXYNOS_MBOX_INTMSR0		0x30	/* Masked Interrupt Status 0 */
#define EXYNOS_MBOX_INTGR1		0x40	/* Interrupt Generation Register 1 */

#define EXYNOS_MBOX_INTMR0_MASK		GENMASK(15, 0)
#define EXYNOS_MBOX_INTGR1_MASK		GENMASK(15, 0)

#define EXYNOS_MBOX_CHAN_COUNT		HWEIGHT32(EXYNOS_MBOX_INTGR1_MASK)

#define EXYNOS850_MBOX_INTGR0		0x8	/* Interrupt Generation Register 0	*/
#define EXYNOS850_MBOX_INTMR1		0x24	/* Interrupt Mask Register 1		*/

#define EXYNOS850_MBOX_INTMR1_MASK	GENMASK(15, 0)
#define EXYNOS850_MBOX_INTGR0_MASK	GENMASK(31, 16)

#define EXYNOS850_MBOX_CHAN_COUNT	HWEIGHT32(EXYNOS850_MBOX_INTGR0_MASK)

/**
 * struct exynos_mbox_driver_data - platform-specific mailbox configuration.
 * @intgr:		offset to the IRQ generation register, doorbell
 *			to APM co-processor.
 * @intgr_shift:	shift to apply to the value written to IRQ generation
 *			register.
 * @intmr:		offset to the IRQ mask register.
 * @intmr_mask:		polling IRQ bits supported by this profile. Legacy
 *			initialization writes this value to the mask register.
 * @num_chans:		number of channels the mailbox can support (hardware
 *			capability).
 * @tx_mask:		channel IDs admitted for doorbells.
 * @preserve_irq_mask:	check polling bits without modifying the IRQ mask.
 * @rx_mask:		opt-in aggregate RX logical IDs; zero keeps TX-only ABI.
 */
struct exynos_mbox_driver_data {
	u32 intgr;
	u32 intgr_shift;
	u32 intmr;
	u32 intmr_mask;
	int num_chans;
	u32 tx_mask;
	bool preserve_irq_mask;
	u32 rx_mask;
};

/**
 * struct exynos_mbox - driver's private data.
 * @regs:	mailbox registers base address.
 * @mbox:	pointer to the mailbox controller.
 * @data:	pointer to driver platform-specific data.
 * @rx_lock:	serializes RX state and opt-in TX doorbells.
 * @rx_enabled:	the aggregate RX endpoint is running.
 * @rx_retired:	latches retirement; a new controller instance is required.
 * @rx_bound:	the aggregate endpoint holds a client reference.
 * @irq:		dedicated aggregate RX interrupt.
 * @rx_pending:	owned logical IDs handed from hard IRQ to its thread.
 * @rx_fault:	latched negative errno for lost receive ownership.
 * @rx_fault_reported: the fault notification was handed to the bound client.
 */
struct exynos_mbox {
	void __iomem *regs;
	struct mbox_controller *mbox;
	const struct exynos_mbox_driver_data *data;
	/* Shared with the hard IRQ primary; never hold across client callbacks. */
	raw_spinlock_t rx_lock;
	bool rx_enabled;
	bool rx_retired;
	bool rx_bound;
	int irq;
	u32 rx_pending;
	int rx_fault;
	bool rx_fault_reported;
};

static const struct exynos_mbox_driver_data exynos850_mbox_data = {
	.intgr = EXYNOS850_MBOX_INTGR0,
	.intgr_shift = 16,
	.intmr = EXYNOS850_MBOX_INTMR1,
	.intmr_mask = EXYNOS850_MBOX_INTMR1_MASK,
	.num_chans = EXYNOS850_MBOX_CHAN_COUNT,
	.tx_mask = EXYNOS850_MBOX_INTMR1_MASK,
};

static const struct exynos_mbox_driver_data exynos_gs101_mbox_data = {
	.intgr = EXYNOS_MBOX_INTGR1,
	.intgr_shift = 0,
	.intmr = EXYNOS_MBOX_INTMR0,
	.intmr_mask = EXYNOS_MBOX_INTMR0_MASK,
	.num_chans = EXYNOS_MBOX_CHAN_COUNT,
	.tx_mask = EXYNOS_MBOX_INTGR1_MASK,
};

static int exynos_mbox_validate_data(const struct exynos_mbox_driver_data *data)
{
	if (data->num_chans < 1 || data->num_chans > 32 ||
	    data->intgr_shift > 32 - data->num_chans || !data->tx_mask ||
	    data->tx_mask & ~GENMASK(data->num_chans - 1, 0))
		return -EINVAL;

	if (data->preserve_irq_mask && data->tx_mask & ~data->intmr_mask)
		return -EINVAL;
	if (data->rx_mask) {
		if (!data->preserve_irq_mask || data->num_chans != 16 ||
		    data->intgr != EXYNOS_MBOX_INTGR1 || data->intgr_shift ||
		    data->intmr != EXYNOS_MBOX_INTMR0 ||
		    data->rx_mask & ~GENMASK(data->num_chans - 1, 0) ||
		    data->rx_mask & data->tx_mask)
			return -EINVAL;
	}

	return 0;
}

static int exynos_mbox_polling_ready(struct exynos_mbox *exynos_mbox)
{
	const struct exynos_mbox_driver_data *data = exynos_mbox->data;
	u32 mask;

	/* A mask observation does not serialize firmware updates. */
	if (data->preserve_irq_mask) {
		mask = readl(exynos_mbox->regs + data->intmr);
		if (data->rx_mask &&
		    (mask & GENMASK(15, 0)) != (~data->rx_mask & GENMASK(15, 0)))
			return -EIO;
		if (!data->rx_mask && (mask & data->tx_mask) != data->tx_mask)
			return -EIO;
	}

	return 0;
}

/* Caller holds rx_lock. IRQ shutdown waits for any current callback separately. */
static void exynos_mbox_rx_retire(struct exynos_mbox *b)
{
	b->rx_retired = true;
	b->rx_pending = 0;
	b->rx_fault = -EIO;
	if (b->rx_enabled) {
		b->rx_enabled = false;
		disable_irq_nosync(b->irq);
	}
}

static int exynos_mbox_rx_startup(struct mbox_chan *chan)
{
	struct exynos_mbox *b = dev_get_drvdata(chan->mbox->dev);
	unsigned long flags;
	int ret = 0;

	if (chan != &b->mbox->chans[b->data->num_chans])
		return 0;
	if (!chan->cl || !chan->cl->rx_callback)
		return -EINVAL;

	raw_spin_lock_irqsave(&b->rx_lock, flags);
	if (b->rx_retired)
		ret = -ESHUTDOWN;
	else if (b->rx_bound)
		ret = -EBUSY;
	else
		ret = exynos_mbox_polling_ready(b);
	if (!ret) {
		b->rx_bound = true;
		b->rx_enabled = true;
	}
	raw_spin_unlock_irqrestore(&b->rx_lock, flags);
	if (!ret)
		enable_irq(b->irq);
	return ret;
}

static void exynos_mbox_rx_shutdown(struct mbox_chan *chan)
{
	struct exynos_mbox *b = dev_get_drvdata(chan->mbox->dev);
	unsigned long flags;
	bool enabled;

	if (chan != &b->mbox->chans[b->data->num_chans])
		return;
	raw_spin_lock_irqsave(&b->rx_lock, flags);
	b->rx_retired = true;
	b->rx_bound = false;
	enabled = b->rx_enabled;
	b->rx_enabled = false;
	raw_spin_unlock_irqrestore(&b->rx_lock, flags);
	if (enabled)
		disable_irq_nosync(b->irq);
	synchronize_irq(b->irq);
}

static void exynos_mbox_rx_stop(void *data)
{
	struct exynos_mbox *b = data;

	exynos_mbox_rx_shutdown(&b->mbox->chans[b->data->num_chans]);
}

static irqreturn_t exynos_mbox_rx_irq(int irq, void *data)
{
	struct exynos_mbox *b = data;
	unsigned long flags;
	u32 pending = 0;
	bool fault = false;

	raw_spin_lock_irqsave(&b->rx_lock, flags);
	if (b->rx_enabled && b->rx_bound && !b->rx_retired) {
		if (exynos_mbox_polling_ready(b)) {
			fault = true;
		} else {
			pending = readl(b->regs + EXYNOS_MBOX_INTMSR0);
			fault = pending & ~b->data->rx_mask;
		}
		if (fault)
			exynos_mbox_rx_retire(b);
		else
			b->rx_pending |= pending;
	}
	raw_spin_unlock_irqrestore(&b->rx_lock, flags);
	return fault || pending ? IRQ_WAKE_THREAD : IRQ_NONE;
}

static irqreturn_t exynos_mbox_rx_thread(int irq, void *data)
{
	struct exynos_mbox *b = data;
	struct mbox_chan *chan = &b->mbox->chans[b->data->num_chans];
	struct exynos_mbox_rx_msg msg = {
		.phase = EXYNOS_MBOX_RX_PENDING,
		.client_result = -EINPROGRESS,
	};
	unsigned long flags;
	bool acked = false, notify_fault = false;
	u32 pending = 0;

	raw_spin_lock_irqsave(&b->rx_lock, flags);
	if (b->rx_bound && b->rx_fault && !b->rx_fault_reported) {
		msg.phase = EXYNOS_MBOX_RX_FAULT;
		msg.result = b->rx_fault;
		b->rx_fault_reported = true;
	} else if (b->rx_enabled && b->rx_bound && !b->rx_retired) {
		pending = b->rx_pending;
	}
	b->rx_pending = 0;
	raw_spin_unlock_irqrestore(&b->rx_lock, flags);
	if (msg.phase == EXYNOS_MBOX_RX_FAULT) {
		mbox_chan_received_data(chan, &msg);
		return IRQ_HANDLED;
	}
	if (!pending)
		return IRQ_HANDLED;

	msg.pending = pending;
	mbox_chan_received_data(chan, &msg);
	raw_spin_lock_irqsave(&b->rx_lock, flags);
	if (b->rx_enabled && !b->rx_retired) {
		if (msg.client_result || exynos_mbox_polling_ready(b)) {
			exynos_mbox_rx_retire(b);
		} else {
			writel(pending, b->regs + EXYNOS_MBOX_INTCR0);
			/* Raw status flushes W1C; reassertion is not an ACK failure. */
			readl(b->regs + EXYNOS_MBOX_INTSR0);
			acked = true;
		}
	}
	raw_spin_unlock_irqrestore(&b->rx_lock, flags);
	if (acked) {
		msg = (struct exynos_mbox_rx_msg) {
			.pending = pending,
			.phase = EXYNOS_MBOX_RX_RESCAN,
			.client_result = -EINPROGRESS,
		};
		mbox_chan_received_data(chan, &msg);
		raw_spin_lock_irqsave(&b->rx_lock, flags);
		if (b->rx_enabled && !b->rx_retired && msg.client_result)
			exynos_mbox_rx_retire(b);
		raw_spin_unlock_irqrestore(&b->rx_lock, flags);
	}

	raw_spin_lock_irqsave(&b->rx_lock, flags);
	if (b->rx_bound && b->rx_fault && !b->rx_fault_reported) {
		msg = (struct exynos_mbox_rx_msg) {
			.phase = EXYNOS_MBOX_RX_FAULT,
			.result = b->rx_fault,
			.client_result = -EINPROGRESS,
		};
		b->rx_fault_reported = true;
		notify_fault = true;
	}
	raw_spin_unlock_irqrestore(&b->rx_lock, flags);
	if (notify_fault)
		mbox_chan_received_data(chan, &msg);
	return IRQ_HANDLED;
}

static int exynos_mbox_send_data(struct mbox_chan *chan, void *data)
{
	struct device *dev = chan->mbox->dev;
	struct exynos_mbox *exynos_mbox = dev_get_drvdata(dev);
	struct exynos_mbox_msg *msg = data;
	unsigned long flags;
	bool wake = false;
	int ret;

	if (exynos_mbox->data->rx_mask &&
	    chan == &exynos_mbox->mbox->chans[exynos_mbox->data->num_chans]) {
		ret = -EOPNOTSUPP;
		goto out;
	}

	if (msg->chan_id >= exynos_mbox->data->num_chans) {
		dev_err(dev, "Invalid channel ID %d\n", msg->chan_id);
		ret = -EINVAL;
		goto out;
	}

	if (msg->chan_type != EXYNOS_MBOX_CHAN_TYPE_DOORBELL) {
		dev_err(dev, "Unsupported channel type [%d]\n", msg->chan_type);
		ret = -EINVAL;
		goto out;
	}

	if (!(exynos_mbox->data->tx_mask & BIT(msg->chan_id))) {
		ret = -EOPNOTSUPP;
		goto out;
	}

	if (exynos_mbox->data->rx_mask) {
		raw_spin_lock_irqsave(&exynos_mbox->rx_lock, flags);
		if (!exynos_mbox->rx_enabled || exynos_mbox->rx_retired) {
			ret = -ESHUTDOWN;
		} else {
			ret = exynos_mbox_polling_ready(exynos_mbox);
			if (ret) {
				exynos_mbox_rx_retire(exynos_mbox);
				wake = true;
			} else {
				writel(BIT(msg->chan_id) << exynos_mbox->data->intgr_shift,
				       exynos_mbox->regs + exynos_mbox->data->intgr);
			}
		}
		raw_spin_unlock_irqrestore(&exynos_mbox->rx_lock, flags);
		if (wake)
			irq_wake_thread(exynos_mbox->irq, exynos_mbox);
	} else {
		ret = exynos_mbox_polling_ready(exynos_mbox);
		if (!ret)
			writel(BIT(msg->chan_id) << exynos_mbox->data->intgr_shift,
			       exynos_mbox->regs + exynos_mbox->data->intgr);
	}

out:
	/* Nonzero callback returns retain the request for a later core retry. */
	msg->result = ret;
	return 0;
}

static const struct mbox_chan_ops exynos_mbox_chan_ops = {
	.send_data = exynos_mbox_send_data,
};

static const struct mbox_chan_ops exynos_mbox_rx_chan_ops = {
	.send_data = exynos_mbox_send_data,
	.startup = exynos_mbox_rx_startup,
	.shutdown = exynos_mbox_rx_shutdown,
};

static struct mbox_chan *exynos_mbox_of_xlate(struct mbox_controller *mbox,
					      const struct of_phandle_args *sp)
{
	struct exynos_mbox *exynos_mbox = dev_get_drvdata(mbox->dev);
	int i;

	if (exynos_mbox->data->rx_mask) {
		if (sp->args_count != 1 || sp->args[0] >= mbox->num_chans)
			return ERR_PTR(-EINVAL);
		return &mbox->chans[sp->args[0]];
	}

	if (sp->args_count != 0)
		return ERR_PTR(-EINVAL);

	/*
	 * Return the first available channel. When we don't pass the
	 * channel ID from device tree, each channel populated by the driver is
	 * just a software construct or a virtual channel. We use 'void *data'
	 * in send_data() to pass the channel identifiers.
	 */
	for (i = 0; i < mbox->num_chans; i++)
		if (mbox->chans[i].cl == NULL)
			return &mbox->chans[i];
	return ERR_PTR(-EINVAL);
}

static const struct of_device_id exynos_mbox_match[] = {
	{
		.compatible = "google,gs101-mbox",
		.data = &exynos_gs101_mbox_data
	},
	{
		.compatible = "samsung,exynos850-mbox",
		.data = &exynos850_mbox_data
	},
	{},
};
MODULE_DEVICE_TABLE(of, exynos_mbox_match);

static int exynos_mbox_probe(struct platform_device *pdev)
{
	const struct exynos_mbox_driver_data *data;
	struct device *dev = &pdev->dev;
	struct exynos_mbox *exynos_mbox;
	struct mbox_controller *mbox;
	struct mbox_chan *chans;
	struct clk *pclk;
	struct resource *res;
	int ret, irq = 0;

	data = device_get_match_data(&pdev->dev);
	if (!data)
		return -ENODEV;

	ret = exynos_mbox_validate_data(data);
	if (ret)
		return dev_err_probe(dev, ret, "Invalid mailbox policy.\n");
	if (data->rx_mask) {
		res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
		if (!res || res->end < res->start || !IS_ALIGNED(res->start, sizeof(u32)) ||
		    resource_size(res) < EXYNOS_MBOX_INTGR1 + sizeof(u32))
			return -EINVAL;
		irq = platform_get_irq(pdev, 0);
		if (irq < 0)
			return irq;
	}

	exynos_mbox = devm_kzalloc(dev, sizeof(*exynos_mbox), GFP_KERNEL);
	if (!exynos_mbox)
		return -ENOMEM;

	mbox = devm_kzalloc(dev, sizeof(*mbox), GFP_KERNEL);
	if (!mbox)
		return -ENOMEM;

	chans = devm_kcalloc(dev, data->num_chans + !!data->rx_mask,
			     sizeof(*chans), GFP_KERNEL);
	if (!chans)
		return -ENOMEM;

	exynos_mbox->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(exynos_mbox->regs))
		return PTR_ERR(exynos_mbox->regs);

	pclk = devm_clk_get_enabled(dev, "pclk");
	if (IS_ERR(pclk))
		return dev_err_probe(dev, PTR_ERR(pclk),
				     "Failed to enable clock.\n");

	exynos_mbox->data = data;
	exynos_mbox->irq = irq;
	raw_spin_lock_init(&exynos_mbox->rx_lock);
	mbox->num_chans = data->num_chans + !!data->rx_mask;
	mbox->chans = chans;
	mbox->dev = dev;
	mbox->ops = data->rx_mask ? &exynos_mbox_rx_chan_ops : &exynos_mbox_chan_ops;
	mbox->of_xlate = exynos_mbox_of_xlate;

	exynos_mbox->mbox = mbox;

	platform_set_drvdata(pdev, exynos_mbox);

	if (data->preserve_irq_mask) {
		ret = exynos_mbox_polling_ready(exynos_mbox);
		if (ret)
			return dev_err_probe(dev, ret, "Polling channels are not masked.\n");
	} else {
		/* Retain legacy initialization of all polling IRQs. */
		writel(data->intmr_mask, exynos_mbox->regs + data->intmr);
	}

	if (data->rx_mask) {
		ret = devm_request_threaded_irq(dev, irq, exynos_mbox_rx_irq,
						exynos_mbox_rx_thread,
						IRQF_ONESHOT | IRQF_NO_AUTOEN,
						dev_name(dev), exynos_mbox);
		if (ret)
			return ret;
	}
	ret = devm_mbox_controller_register(dev, mbox);
	if (ret || !data->rx_mask)
		return ret;
	return devm_add_action_or_reset(dev, exynos_mbox_rx_stop, exynos_mbox);
}

static struct platform_driver exynos_mbox_driver = {
	.probe	= exynos_mbox_probe,
	.driver	= {
		.name = "exynos-acpm-mbox",
		.of_match_table	= exynos_mbox_match,
	},
};
module_platform_driver(exynos_mbox_driver);

MODULE_AUTHOR("Tudor Ambarus <tudor.ambarus@linaro.org>");
MODULE_DESCRIPTION("Samsung Exynos mailbox driver");
MODULE_LICENSE("GPL");
