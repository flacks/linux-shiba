// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright 2020 Samsung Electronics Co., Ltd.
 * Copyright 2020 Google LLC.
 * Copyright 2024 Linaro Ltd.
 */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/container_of.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/find.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/limits.h>
#include <linux/ktime.h>
#include <linux/mailbox/exynos-message.h>
#include <linux/mailbox_client.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/math.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#ifdef CONFIG_SHIBA_PHOSH_RATE_TEST
#include <linux/soc/samsung/shiba-noirq.h>
#endif
#include <linux/spinlock.h>
#include <linux/types.h>

#include "exynos-acpm.h"
#include "exynos-acpm-dvfs.h"
#include "exynos-acpm-pmic.h"
#include "exynos-acpm-tmu.h"

#define ACPM_PROTOCOL_SEQNUM		GENMASK(21, 16)

#define ACPM_POLL_TIMEOUT_US		(100 * USEC_PER_MSEC)
#define ACPM_TX_TIMEOUT_US		500000

#define ACPM_GS101_INITDATA_BASE	0xa000
/* Fallback when the DT omits initdata-base; Zuma's signed tree uses the same. */
#define ACPM_INITDATA_BASE_FALLBACK	0xa000
#define ACPM_ZUMA_APM_INTGR		0x40

/**
 * struct acpm_shmem - shared memory configuration information.
 * @reserved:	unused fields.
 * @chans:	offset to array of struct acpm_chan_shmem.
 * @reserved1:	unused fields.
 * @num_chans:	number of channels.
 */
struct acpm_shmem {
	u32 reserved[2];
	u32 chans;
	u32 reserved1[3];
	u32 num_chans;
};

/**
 * struct acpm_chan_shmem - descriptor of a shared memory channel.
 *
 * @id:			channel ID.
 * @reserved:		unused fields.
 * @rx_rear:		rear pointer of APM RX queue (TX for AP).
 * @rx_front:		front pointer of APM RX queue (TX for AP).
 * @rx_base:		base address of APM RX queue (TX for AP).
 * @reserved1:		unused fields.
 * @tx_rear:		rear pointer of APM TX queue (RX for AP).
 * @tx_front:		front pointer of APM TX queue (RX for AP).
 * @tx_base:		base address of APM TX queue (RX for AP).
 * @qlen:		queue length. Applies to both TX/RX queues.
 * @mlen:		message length. Applies to both TX/RX queues.
 * @reserved2:		unused fields.
 * @poll_completion:	true when the channel works on polling.
 */
struct acpm_chan_shmem {
	u32 id;
	u32 reserved[3];
	u32 rx_rear;
	u32 rx_front;
	u32 rx_base;
	u32 reserved1[3];
	u32 tx_rear;
	u32 tx_front;
	u32 tx_base;
	u32 qlen;
	u32 mlen;
	u32 reserved2[2];
	u32 poll_completion;
};

/**
 * struct acpm_queue - exynos acpm queue.
 *
 * @rear:	rear address of the queue.
 * @front:	front address of the queue.
 * @base:	base address of the queue.
 */
struct acpm_queue {
	void __iomem *rear;
	void __iomem *front;
	void __iomem *base;
};

/**
 * struct acpm_rx_data - RX queue data.
 *
 * @cmd:	pointer to where the data shall be saved.
 * @cmdcnt:	allocated capacity of the @cmd buffer in 32-bit words.
 * @rxcnt:	expected length of the response in 32-bit words.
 * @completed:	flag indicating if the firmware response has been fully
 *		processed.
 */
struct acpm_rx_data {
	u32 *cmd __counted_by_ptr(cmdcnt);
	size_t cmdcnt;
	size_t rxcnt;
	bool completed;
};

#define ACPM_SEQNUM_MAX    64

/**
 * struct acpm_chan - driver internal representation of a channel.
 * @cl:		mailbox client.
 * @chan:	mailbox channel.
 * @mbox_msg:	persistent doorbell request, protected by tx_lock.
 * @tx_slots:	empty mailbox queue capacity recorded at binding.
 * @transport_dead: latched transport failure or retirement; no automatic retry.
 * @acpm:	pointer to driver private data.
 * @tx:		TX queue. The enqueue is done by the host.
 *			- front index is written by the host.
 *			- rear index is written by the firmware.
 *
 * @rx:		RX queue. The enqueue is done by the firmware.
 *			- front index is written by the firmware.
 *			- rear index is written by the host.
 * @tx_lock:	protects TX queue.
 * @rx_lock:	protects legacy polling capture and sequence slots.
 * @qlen:	queue length. Applies to both TX/RX queues.
 * @mlen:	message length. Applies to both TX/RX queues.
 * @seqnum:	sequence number of the last message enqueued on TX queue.
 * @id:		channel ID.
 * @poll_completion:	indicates if the transfer needs to be polled for
 *			completion or interrupt mode is used.
 * @admitted:	channel may be opened by this controller profile.
 * @bitmap_seqnum: bitmap that tracks the messages on the TX/RX queues.
 * @rx_data:	internal buffer used to drain the RX queue.
 */
struct acpm_chan {
	struct mbox_client cl;
	struct mbox_chan *chan;
	struct exynos_mbox_msg mbox_msg;
	unsigned int tx_slots;
	bool transport_dead;
	struct acpm_info *acpm;
	struct acpm_queue tx;
	struct acpm_queue rx;
	struct mutex tx_lock;
	struct mutex rx_lock;

	unsigned int qlen;
	unsigned int mlen;
	u8 seqnum;
	u8 id;
	bool poll_completion;
	bool admitted;

	DECLARE_BITMAP(bitmap_seqnum, ACPM_SEQNUM_MAX - 1);
	struct acpm_rx_data rx_data[ACPM_SEQNUM_MAX];
};

/**
 * struct acpm_info - driver's private data.
 * @shmem:	pointer to the SRAM configuration data.
 * @sram_base:	base address of SRAM.
 * @sram_size:	validated SRAM extent in bytes.
 * @chans:	pointer to the ACPM channel parameters retrieved from SRAM.
 * @dev:	pointer to the exynos-acpm device.
 * @handle:	instance of acpm_handle to send to clients.
 * @num_chans:	number of channels available for this controller.
 * @rx_headroom:	RX-front spacing required before publishing a request.
 * @channel_policy: optional restricted descriptor admission policy.
 * @rx_limits: optional receive work limits for the restricted table ABI.
 * @rx_atomic_lock: bounded-profile controller RX/slot/publication guard.
 * @rx_error: first terminal bounded-profile error, protected by rx_atomic_lock.
 */
struct acpm_info {
	struct acpm_shmem __iomem *shmem;
	void __iomem *sram_base;
	size_t sram_size;
	struct acpm_chan *chans;
	struct device *dev;
	struct acpm_handle handle;
	u32 num_chans;
	u8 rx_headroom;
	const struct acpm_channel_policy *channel_policy;
	const struct acpm_rx_limits *rx_limits;
	raw_spinlock_t rx_atomic_lock;
	int rx_error;
	/* Direct INTGR doorbell when the node has no mailbox phandle (Zuma). */
	void __iomem *intgr;
};

/**
 * struct acpm_channel_policy - opt-in admission for the 16-channel table ABI.
 * @mask: nonempty set of queue IDs that this driver may open.
 *
 * Admitted payloads and index words must be disjoint from one another and the
 * configuration header/table. Unopened queue and buffer offsets remain opaque.
 * This does not establish firmware, clock or mailbox IRQ-mask ownership.
 */
struct acpm_channel_policy {
	u32 mask;
};

/**
 * struct acpm_rx_limits - explicit work limits for an opt-in RX profile.
 * @max_qlen: maximum number of entries in each admitted ring.
 * @max_message_words: maximum message/cache size in 32-bit words.
 * @max_batch_messages: maximum sum of qlen - 1 over admitted channels.
 * @max_batch_words: maximum sum of (qlen - 1) * message words.
 *
 * Limits come from match data, never firmware. They bound one front snapshot
 * per admitted channel, not repeated rescans, MMIO latency or interrupt rate.
 * No current compatible selects these limits or an aggregate RX consumer.
 */
struct acpm_rx_limits {
	u32 max_qlen;
	u32 max_message_words;
	u32 max_batch_messages;
	u32 max_batch_words;
};

/**
 * struct acpm_match_data - of_device_id data.
 * @initdata_base:	offset in SRAM where the channels configuration resides.
 * @acpm_clk_dev_name:	clock child name, or NULL to register no clock child.
 * @rx_headroom:	RX-front spacing, one or two entries.
 * @channel_policy: NULL preserves legacy descriptor admission.
 * @rx_limits: NULL preserves unbounded, mutex-protected legacy polling.
 * @populate_children: register child devices described in DT.
 * @direct_doorbell: use the controller's INTGR when there is no mailbox phandle.
 */
struct acpm_match_data {
	loff_t initdata_base;
	const char *acpm_clk_dev_name;
	u8 rx_headroom;
	const struct acpm_channel_policy *channel_policy;
	const struct acpm_rx_limits *rx_limits;
	bool populate_children;
	bool direct_doorbell;
};

#define client_to_acpm_chan(c) container_of(c, struct acpm_chan, cl)
#define handle_to_acpm_info(h) container_of(h, struct acpm_info, handle)

/* The immutable profile selects one lock for the channel's entire lifetime. */
static void acpm_rx_lock(struct acpm_chan *achan, unsigned long *flags)
{
	if (achan->acpm->rx_limits)
		raw_spin_lock_irqsave(&achan->acpm->rx_atomic_lock, *flags);
	else
		mutex_lock(&achan->rx_lock);
}

static void acpm_rx_unlock(struct acpm_chan *achan, unsigned long flags)
{
	if (achan->acpm->rx_limits)
		raw_spin_unlock_irqrestore(&achan->acpm->rx_atomic_lock, flags);
	else
		mutex_unlock(&achan->rx_lock);
}

DEFINE_LOCK_GUARD_1(acpm_rx, struct acpm_chan,
		    acpm_rx_lock(_T->lock, &_T->flags),
		    acpm_rx_unlock(_T->lock, _T->flags),
		    unsigned long flags
);

/* Caller holds the selected RX guard; retirement never reclaims wire slots. */
static int acpm_rx_fail_locked(struct acpm_chan *achan, int error)
{
	struct acpm_info *acpm = achan->acpm;

	if (!acpm->rx_limits)
		return error;
	if (!acpm->rx_error)
		acpm->rx_error = error;
	return acpm->rx_error;
}

/* Caller holds the RX guard. Readback observes publication, not a firmware fence. */
static int acpm_publish_index(struct acpm_chan *achan, void __iomem *reg, u32 value)
{
	writel(value, reg);
	if (achan->acpm->rx_limits && readl(reg) != value)
		return acpm_rx_fail_locked(achan, -EIO);

	return 0;
}

/**
 * acpm_get_saved_rx() - get the response if it was already saved.
 * @achan:	ACPM channel info.
 * @xfer:	reference to the transfer to get response for.
 * @tx_seqnum:	xfer TX sequence number.
 *
 * Caller holds the profile's RX lock through copy and sequence-slot release.
 */
static void acpm_get_saved_rx(struct acpm_chan *achan,
			      const struct acpm_xfer *xfer, u32 tx_seqnum)
{
	const struct acpm_rx_data *rx_data = &achan->rx_data[tx_seqnum - 1];
	u32 rx_seqnum;

	if (!rx_data->rxcnt)
		return;

	rx_seqnum = FIELD_GET(ACPM_PROTOCOL_SEQNUM, rx_data->cmd[0]);

	if (rx_seqnum == tx_seqnum)
		memcpy(xfer->rxd, rx_data->cmd, xfer->rxcnt * sizeof(*xfer->rxd));
}

/*
 * Caller holds the profile's RX lock. Capture one front snapshot into persistent
 * sequence-slot buffers, never caller memory. An opt-in profile bounds geometry
 * before binding. Legacy polling retains its mutex and allocation-sized limits.
 * Neither path establishes firmware ownership or a measured IRQ latency budget.
 * Validation failure can retain a completed cache prefix without publishing rear.
 * A failed index readback can follow an applied publication; it is not undone.
 */
static int acpm_capture_rx(struct acpm_chan *achan)
{
	const void __iomem *addr;
	struct acpm_rx_data *rx_data;
	u32 front, rear, seqnum;

	if (achan->acpm->rx_limits && achan->acpm->rx_error)
		return achan->acpm->rx_error;
	if (achan->qlen < 2 || !achan->mlen || achan->mlen % sizeof(u32))
		return acpm_rx_fail_locked(achan, -EIO);
	front = readl(achan->rx.front);
	rear = readl(achan->rx.rear);
	if (front >= achan->qlen || rear >= achan->qlen)
		return acpm_rx_fail_locked(achan, -EIO);
	if (front == rear)
		return 0;

	do {
		addr = achan->rx.base + (size_t)achan->mlen * rear;
		seqnum = FIELD_GET(ACPM_PROTOCOL_SEQNUM, readl(addr));
		if (!seqnum || !test_bit(seqnum - 1, achan->bitmap_seqnum))
			return acpm_rx_fail_locked(achan, -EIO);
		rx_data = &achan->rx_data[seqnum - 1];
		if (rx_data->completed)
			return acpm_rx_fail_locked(achan, -EIO);
		if (rx_data->rxcnt > achan->mlen / sizeof(u32) ||
		    rx_data->rxcnt > rx_data->cmdcnt ||
		    (rx_data->rxcnt && !rx_data->cmd))
			return acpm_rx_fail_locked(achan, -EIO);
		if (rx_data->rxcnt) {
			__ioread32_copy(rx_data->cmd, addr, rx_data->rxcnt);
			if (FIELD_GET(ACPM_PROTOCOL_SEQNUM, rx_data->cmd[0]) != seqnum)
				return acpm_rx_fail_locked(achan, -EIO);
		}
		/* Publish the copied payload before the polling waiter observes it. */
		smp_store_release(&rx_data->completed, true);
		rear = (rear + 1) % achan->qlen;
	} while (rear != front);

	return acpm_publish_index(achan, achan->rx.rear, front);
}

/**
 * acpm_get_rx() - capture responses and retrieve this caller's saved response.
 * @achan:	ACPM channel info.
 * @xfer:	reference to the transfer to get response for.
 * @native_match: response was copied to this caller while holding rx_lock.
 *
 * Return: 0 on success, -errno otherwise.
 */
static int acpm_get_rx(struct acpm_chan *achan, const struct acpm_xfer *xfer,
		       bool *native_match)
{
	u32 seqnum = FIELD_GET(ACPM_PROTOCOL_SEQNUM, xfer->txd[0]);
	int ret;

	*native_match = false;
	guard(acpm_rx)(achan);
	ret = acpm_capture_rx(achan);
	if (ret)
		return ret;
	if (achan->rx_data[seqnum - 1].completed) {
		acpm_get_saved_rx(achan, xfer, seqnum);
		*native_match = true;
	}
	return 0;
}

/* Caller holds the controller RX guard; success linearizes copy and release. */
static int acpm_complete_rx_locked(struct acpm_chan *achan,
				   const struct acpm_xfer *xfer, u32 seqnum)
{
	if (achan->acpm->rx_error)
		return achan->acpm->rx_error;
	if (!achan->rx_data[seqnum - 1].completed)
		return -EINPROGRESS;
	acpm_get_saved_rx(achan, xfer, seqnum);
	clear_bit_unlock(seqnum - 1, achan->bitmap_seqnum);
	return 0;
}

static int acpm_dequeue_bounded(struct acpm_chan *achan,
				const struct acpm_xfer *xfer)
{
	u32 seqnum = FIELD_GET(ACPM_PROTOCOL_SEQNUM, xfer->txd[0]);
	ktime_t timeout = ktime_add_us(ktime_get(), ACPM_POLL_TIMEOUT_US);
	int ret;

	do {
		scoped_guard(acpm_rx, achan) {
			ret = acpm_capture_rx(achan);
			if (!ret)
				ret = acpm_complete_rx_locked(achan, xfer, seqnum);
		}
		if (ret != -EINPROGRESS)
			return ret;
		udelay(20);
	} while (ktime_before(ktime_get(), timeout));

	/* Resolve completion or another error before committing a timeout. */
	guard(acpm_rx)(achan);
	ret = acpm_complete_rx_locked(achan, xfer, seqnum);
	return ret == -EINPROGRESS ? acpm_rx_fail_locked(achan, -ETIME) : ret;
}

/**
 * acpm_dequeue_by_polling() - RX dequeue by polling.
 * @achan:	ACPM channel info.
 * @xfer:	reference to the transfer being waited for.
 *
 * Return: 0 on success, -errno otherwise.
 */
static int acpm_dequeue_by_polling(struct acpm_chan *achan,
				   const struct acpm_xfer *xfer)
{
	struct device *dev = achan->acpm->dev;
	bool native_match;
	ktime_t timeout;
	u32 seqnum;
	int ret;

	if (achan->acpm->rx_limits)
		return acpm_dequeue_bounded(achan, xfer);

	seqnum = FIELD_GET(ACPM_PROTOCOL_SEQNUM, xfer->txd[0]);

	timeout = ktime_add_us(ktime_get(), ACPM_POLL_TIMEOUT_US);
	do {
		ret = acpm_get_rx(achan, xfer, &native_match);
		if (ret)
			return ret;

		/*
		 * Safely check if our specific transaction has been processed.
		 * smp_load_acquire prevents the CPU from speculatively
		 * executing subsequent instructions before the transaction is
		 * synchronized.
		 */
		if (smp_load_acquire(&achan->rx_data[seqnum - 1].completed)) {
			guard(acpm_rx)(achan);
			/* Retrieve payload if another thread cached it for us */
			if (!native_match)
				acpm_get_saved_rx(achan, xfer, seqnum);

			/* Relinquish ownership of the sequence slot */
			clear_bit_unlock(seqnum - 1, achan->bitmap_seqnum);
			return 0;
		}

		/* Determined experimentally. */
		udelay(20);
	} while (ktime_before(ktime_get(), timeout));

	dev_err(dev, "Timeout! ch:%u s:%u bitmap:%lx.\n",
		achan->id, seqnum, achan->bitmap_seqnum[0]);

	return -ETIME;
}

/**
 * acpm_wait_for_queue_slots() - wait for queue slots.
 *
 * @achan:		ACPM channel info.
 * @next_tx_front:	next front index of the TX queue.
 *
 * Return: 0 on success, -errno otherwise.
 */
static int acpm_wait_for_queue_slots(struct acpm_chan *achan, u32 next_tx_front)
{
	u32 rx_limit = next_tx_front;
	u32 val, ret;

	/*
	 * TX always advances one slot. Some firmware needs an additional slot
	 * between TX front and RX front; advance the wrapped index to avoid
	 * computing an overflowing TX front + 2.
	 */
	if (achan->acpm->rx_headroom == 2)
		rx_limit = (rx_limit + 1) % achan->qlen;

	ret = readl_poll_timeout(achan->rx.front, val, rx_limit != val, 0,
				 ACPM_TX_TIMEOUT_US);
	if (val >= achan->qlen)
		return -EIO;
	if (ret) {
		dev_err(achan->acpm->dev, "RX front can not keep up with TX front.\n");
		return ret;
	}

	ret = readl_poll_timeout(achan->tx.rear, val, next_tx_front != val, 0,
				 ACPM_TX_TIMEOUT_US);
	if (val >= achan->qlen)
		return -EIO;
	if (ret)
		dev_err(achan->acpm->dev, "TX queue is full.\n");

	return ret;
}

/**
 * acpm_prepare_xfer_locked() - initialize a sequence slot under the RX lock.
 * @achan:	ACPM channel info.
 * @xfer:	reference to the transfer being prepared.
 *
 * Return: 0 on success, -errno otherwise.
 */
static int acpm_prepare_xfer_locked(struct acpm_chan *achan,
				    const struct acpm_xfer *xfer)
{
	struct acpm_rx_data *rx_data;
	u32 *txd = (u32 *)xfer->txd;
	unsigned long size = ACPM_SEQNUM_MAX - 1;
	unsigned long bit = achan->seqnum;

	if (achan->acpm->rx_limits && achan->acpm->rx_error)
		return achan->acpm->rx_error;
	bit = find_next_zero_bit(achan->bitmap_seqnum, size, bit);
	if (bit >= size) {
		bit = find_first_zero_bit(achan->bitmap_seqnum, size);
		if (bit >= size)
			return -EBUSY;
	}

	/*
	 * Execute the atomic set to formally claim the bit and establish
	 * LKMM Acquire semantics against the RX thread's clear_bit_unlock().
	 * A loop is unnecessary because allocations are strictly serialized
	 * by tx_lock.
	 */
	if (test_and_set_bit_lock(bit, achan->bitmap_seqnum))
		return -EIO;

	/* Flag the index based on seqnum. (seqnum: 1~63, bitmap: 0~62) */
	achan->seqnum = bit + 1;
	txd[0] = (txd[0] & ~ACPM_PROTOCOL_SEQNUM) |
		 FIELD_PREP(ACPM_PROTOCOL_SEQNUM, achan->seqnum);

	/* Clear data for upcoming responses */
	rx_data = &achan->rx_data[bit];
	rx_data->completed = false;
	memset(rx_data->cmd, 0, sizeof(*rx_data->cmd) * rx_data->cmdcnt);
	/* zero means no response expected */
	rx_data->rxcnt = xfer->rxcnt;

	return 0;
}

static int acpm_prepare_xfer(struct acpm_chan *achan,
			     const struct acpm_xfer *xfer)
{
	int ret;

	/* Lock order is TX mutex then RX lock; capture never takes TX mutex. */
	scoped_guard(acpm_rx, achan)
		ret = acpm_prepare_xfer_locked(achan, xfer);
	/* Diagnostics may stall on a console; keep them outside the atomic lock. */
	if (ret == -EBUSY)
		dev_err_ratelimited(achan->acpm->dev,
				    "ACPM sequence number pool exhausted\n");
	WARN_ON_ONCE(!achan->acpm->rx_limits && ret == -EIO);
	return ret;
}

/* Caller holds TX mutex; claim and SRAM publication precede retirement or fail. */
static int acpm_enqueue_bounded(struct acpm_chan *achan,
				const struct acpm_xfer *xfer, u32 front, u32 next)
{
	int ret;

	guard(acpm_rx)(achan);
	ret = acpm_prepare_xfer_locked(achan, xfer);
	if (ret)
		return ret;
	__iowrite32_copy(achan->tx.base + (size_t)achan->mlen * front,
			 xfer->txd, xfer->txcnt);
	return acpm_publish_index(achan, achan->tx.front, next);
}

/**
 * acpm_wait_for_message_response - an helper to group all possible ways of
 * waiting for a synchronous message response.
 *
 * @achan:	ACPM channel info.
 * @xfer:	reference to the transfer being waited for.
 *
 * Return: 0 on success, -errno otherwise.
 */
static int acpm_wait_for_message_response(struct acpm_chan *achan,
					  const struct acpm_xfer *xfer)
{
	/* Just polling mode supported for now. */
	return acpm_dequeue_by_polling(achan, xfer);
}

/* Caller holds tx_lock. Normal teardown still requires quiesced consumers. */
static void acpm_close_mbox(struct acpm_chan *achan)
{
	struct mbox_chan *chan = achan->chan;

	if (achan->acpm->rx_limits) {
		guard(acpm_rx)(achan);
		acpm_rx_fail_locked(achan, -ESHUTDOWN);
	}
	achan->transport_dead = true;
	achan->chan = NULL;
	/* Abort directly: an ACK would submit the next queued request first. */
	if (!IS_ERR_OR_NULL(chan))
		mbox_free_channel(chan);
}

/* Probe-time binding only; a failed transport requires a fresh instance. */
static int acpm_request_mbox(struct acpm_chan *achan)
{
	struct mbox_chan *chan;

	if (achan->transport_dead)
		return -ESHUTDOWN;

	achan->cl.dev = achan->acpm->dev;
	/* Restore ACK mode if this virtual channel was previously freed. */
	achan->cl.knows_txdone = true;
	chan = mbox_request_channel(&achan->cl, 0);
	if (IS_ERR(chan))
		return PTR_ERR(chan);

	achan->chan = chan;
	/* Fresh binding resets the core queue. This does not count active_req. */
	achan->tx_slots = mbox_chan_tx_slots_available(chan);
	if (!achan->tx_slots) {
		guard(mutex)(&achan->tx_lock);
		acpm_close_mbox(achan);
		return -EIO;
	}

	return 0;
}

/* Caller holds tx_lock; Exynos consumes each typed request synchronously. */
static int acpm_send_doorbell(struct acpm_chan *achan, unsigned int id)
{
	struct exynos_mbox_msg *msg = &achan->mbox_msg;
	int ret;

	/*
	 * Zuma has no mailbox phandle: the vendor interface rings APM_INTGR
	 * directly with the hardware ID of this request's SRAM queue.
	 */
	if (achan->acpm->intgr) {
		if (achan->transport_dead)
			return -ESHUTDOWN;
		writel(BIT(achan->id), achan->acpm->intgr);
		return 0;
	}

	msg->chan_id = id;
	msg->chan_type = EXYNOS_MBOX_CHAN_TYPE_DOORBELL;
	msg->result = -EINPROGRESS;
	ret = mbox_send_message(achan->chan, msg);
	if (ret < 0)
		goto abort;

	/* A nonnegative token proves queue acceptance, not provider execution. */
	switch (msg->result) {
	case 0:
		break;
	case -EINVAL:
	case -EOPNOTSUPP:
	case -EIO:
		ret = msg->result;
		goto abort;
	default:
		ret = -EIO;
		goto abort;
	}
	if (mbox_chan_tx_slots_available(achan->chan) != achan->tx_slots) {
		ret = -EIO;
		goto abort;
	}

	mbox_client_txdone(achan->chan, 0);
	return 0;

abort:
	/* SRAM publication may already be visible; do not replay or roll it back. */
	acpm_close_mbox(achan);
	return ret;
}

/**
 * acpm_do_xfer() - do one transfer.
 * @handle:	pointer to the acpm handle.
 * @xfer:	transfer to initiate and wait for response.
 *
 * Return: 0 on success, -errno otherwise.
 */
int acpm_do_xfer(struct acpm_handle *handle, const struct acpm_xfer *xfer)
{
	struct acpm_info *acpm = handle_to_acpm_info(handle);
	struct acpm_chan *achan;
	u32 idx, tx_front;
	int ret;

	if (xfer->acpm_chan_id >= acpm->num_chans)
		return -EINVAL;

	achan = &acpm->chans[xfer->acpm_chan_id];

	if (!achan->admitted)
		return -EOPNOTSUPP;

	if (achan->qlen <= acpm->rx_headroom || achan->mlen % sizeof(u32) ||
	    !xfer->txd || !xfer->txcnt ||
	    (xfer->rxcnt && !xfer->rxd) ||
	    xfer->txcnt > achan->mlen / sizeof(*xfer->txd) ||
	    xfer->rxcnt > achan->mlen / sizeof(*xfer->rxd))
		return -EINVAL;

	if (!achan->poll_completion) {
		dev_err(achan->acpm->dev, "Interrupt mode not supported\n");
		return -EOPNOTSUPP;
	}

	scoped_guard(mutex, &achan->tx_lock) {
		if (acpm->rx_limits) {
			guard(acpm_rx)(achan);
			if (acpm->rx_error)
				return acpm->rx_error;
		}
		if (achan->transport_dead)
			return -ESHUTDOWN;
		if (!acpm->intgr) {
			if (!achan->chan)
				return -ESHUTDOWN;
			/* Only this serialized producer may use the freshly bound queue. */
			if (mbox_chan_tx_slots_available(achan->chan) != achan->tx_slots) {
				acpm_close_mbox(achan);
				return -EIO;
			}
		}

		tx_front = readl(achan->tx.front);
		if (tx_front >= achan->qlen)
			return -EIO;
		idx = (tx_front + 1) % achan->qlen;

		ret = acpm_wait_for_queue_slots(achan, idx);
		if (ret) {
			if (acpm->rx_limits) {
				guard(acpm_rx)(achan);
				if (acpm->rx_error)
					return acpm->rx_error;
			}
			return ret;
		}

		if (acpm->rx_limits) {
			ret = acpm_enqueue_bounded(achan, xfer, tx_front, idx);
			if (ret)
				return ret;
		} else {
			ret = acpm_prepare_xfer(achan, xfer);
			if (ret)
				return ret;
			/* Write TX command and advance TX front. */
			__iowrite32_copy(achan->tx.base + achan->mlen * tx_front,
					 xfer->txd, xfer->txcnt);
			writel(idx, achan->tx.front);
		}

		/* An already-published request may ring after RX retirement. */
		ret = acpm_send_doorbell(achan, xfer->acpm_chan_id);
		if (ret)
			return ret;
	}

	return acpm_wait_for_message_response(achan, xfer);
}

/**
 * acpm_set_xfer() - initialize an ACPM IPC transfer structure.
 * @xfer:	pointer to the ACPM transfer structure that is being initialized.
 * @cmd:	pointer to the buffer containing the command to be transmitted
 *              to the ACPM firmware.
 * @cmdcnt:	length of the command in 32-bit words.
 * @acpm_chan_id: mailbox channel identifier.
 * @response:	boolean flag indicating whether the kernel expects the ACPM
 *              firmware to send a reply to this specific command.
 */
void acpm_set_xfer(struct acpm_xfer *xfer, u32 *cmd, size_t cmdcnt,
		   unsigned int acpm_chan_id, bool response)
{
	xfer->acpm_chan_id = acpm_chan_id;
	xfer->txcnt = cmdcnt;
	xfer->txd = cmd;

	if (response) {
		xfer->rxcnt = cmdcnt;
		xfer->rxd = cmd;
	} else {
		xfer->rxcnt = 0;
		xfer->rxd = NULL;
	}
}

static bool acpm_sram_range(size_t size, size_t offset, size_t count, size_t stride)
{
	if (!IS_ALIGNED(offset, sizeof(u32)) || offset > size)
		return false;
	return !stride || count <= (size - offset) / stride;
}

struct acpm_sram_span {
	size_t offset;
	size_t size;
};

static bool acpm_spans_overlap(const struct acpm_sram_span *a,
			       const struct acpm_sram_span *b)
{
	if (!a->size || !b->size)
		return false;
	if (a->offset <= b->offset)
		return b->offset - a->offset < a->size;
	return a->offset - b->offset < b->size;
}

static void acpm_chan_spans(const struct acpm_chan *achan,
			    struct acpm_sram_span spans[6])
{
	const void __iomem *addresses[] = {
		achan->tx.base, achan->rx.base, achan->tx.front,
		achan->tx.rear, achan->rx.front, achan->rx.rear,
	};
	u32 i;

	/* All extents have already passed acpm_sram_range(). */
	for (i = 0; i < 6; i++) {
		spans[i].offset = (const u8 __iomem *)addresses[i] -
				 (const u8 __iomem *)achan->acpm->sram_base;
		spans[i].size = i < 2 ? (size_t)achan->qlen * achan->mlen : sizeof(u32);
	}
}

static int acpm_validate_layout(struct acpm_info *acpm, u32 table_offset)
{
	struct acpm_sram_span metadata[] = {
		{
			.offset = (u8 __iomem *)acpm->shmem - (u8 __iomem *)acpm->sram_base,
			.size = sizeof(*acpm->shmem),
		}, {
			.offset = table_offset,
			.size = (size_t)acpm->num_chans * sizeof(struct acpm_chan_shmem),
		},
	};
	struct acpm_sram_span spans[6], previous[6];
	u32 i, j, k, n;

	if (!acpm->channel_policy)
		return 0;

	/* Validate cached admitted geometry, not firmware coherence or opaque buffers. */
	if (acpm_spans_overlap(&metadata[0], &metadata[1]))
		return -EINVAL;

	for (i = 0; i < acpm->num_chans; i++) {
		if (!acpm->chans[i].admitted)
			continue;
		acpm_chan_spans(&acpm->chans[i], spans);
		for (j = 0; j < 6; j++) {
			for (k = 0; k < 2; k++)
				if (acpm_spans_overlap(&spans[j], &metadata[k]))
					return -EINVAL;
			for (k = 0; k < j; k++)
				if (acpm_spans_overlap(&spans[j], &spans[k]))
					return -EINVAL;
		}
		for (n = 0; n < i; n++) {
			if (!acpm->chans[n].admitted)
				continue;
			acpm_chan_spans(&acpm->chans[n], previous);
			for (j = 0; j < 6; j++)
				for (k = 0; k < 6; k++)
					if (acpm_spans_overlap(&spans[j], &previous[k]))
						return -EINVAL;
		}
	}
	return 0;
}

static int acpm_chan_admission(const struct acpm_channel_policy *policy,
			       const struct acpm_chan_shmem *s, u32 index)
{
	if (!policy)
		return 1;

	if (index >= 16 || s->id != index)
		return -EINVAL;

	/* reserved[0]/[2] encode field/flags and type in the opt-in table ABI. */
	if ((s->reserved[0] & ~(BIT(30) | BIT(31))) != BIT(index) ||
	    (s->reserved[2] != 1 && s->reserved[2] != 2))
		return -EINVAL;

	if (!(policy->mask & BIT(index)))
		return 0;

	/* Buffers, late-init and SACPM channels need separate lifecycle owners. */
	if (s->reserved[2] != 1 || s->reserved[0] & (BIT(30) | BIT(31)) ||
	    s->poll_completion != 1 || !s->mlen || s->mlen % sizeof(u32))
		return -EINVAL;

	return 1;
}

/* Validate all admitted geometry before allocating caches or binding transport. */
static int acpm_validate_rx_limits(const struct acpm_info *acpm)
{
	const struct acpm_rx_limits *limits = acpm->rx_limits;
	u32 messages, words, i;

	if (!limits)
		return 0;
	if (!acpm->channel_policy || limits->max_qlen < 2 ||
	    !limits->max_message_words || !limits->max_batch_messages ||
	    !limits->max_batch_words)
		return -EINVAL;

	messages = limits->max_batch_messages;
	words = limits->max_batch_words;
	for (i = 0; i < acpm->num_chans; i++) {
		const struct acpm_chan *achan = &acpm->chans[i];
		u32 entries, message_words;

		if (!achan->admitted)
			continue;
		if (achan->qlen < 2 || achan->qlen > limits->max_qlen ||
		    !achan->mlen || achan->mlen % sizeof(u32) ||
		    achan->mlen / sizeof(u32) > limits->max_message_words)
			return -EINVAL;
		entries = achan->qlen - 1;
		message_words = achan->mlen / sizeof(u32);
		if (entries > messages || entries > words / message_words)
			return -EINVAL;
		messages -= entries;
		words -= entries * message_words;
	}
	return 0;
}

/**
 * acpm_chan_shmem_get_params() - get channel parameters and addresses of the
 * TX/RX queues.
 * @achan:	ACPM channel info.
 * @chan_shmem:	__iomem pointer to a channel described in shared memory.
 * @index:	descriptor index in the bounded table.
 *
 * Return: 0 on success (including an unopened entry), -EINVAL for an invalid
 * descriptor or SRAM range.
 */
static int acpm_chan_shmem_get_params(struct acpm_chan *achan,
				      struct acpm_chan_shmem __iomem *chan_shmem,
				      u32 index)
{
	void __iomem *base = achan->acpm->sram_base;
	size_t size = achan->acpm->sram_size;
	struct acpm_queue *rx = &achan->rx;
	struct acpm_queue *tx = &achan->tx;
	struct acpm_chan_shmem s = {
		.id = readl(&chan_shmem->id),
		.mlen = readl(&chan_shmem->mlen),
		.poll_completion = readl(&chan_shmem->poll_completion),
		.qlen = readl(&chan_shmem->qlen),
		.rx_base = readl(&chan_shmem->rx_base),
		.rx_rear = readl(&chan_shmem->rx_rear),
		.rx_front = readl(&chan_shmem->rx_front),
		.tx_base = readl(&chan_shmem->tx_base),
		.tx_rear = readl(&chan_shmem->tx_rear),
		.tx_front = readl(&chan_shmem->tx_front),
	};
	int ret;

	if (achan->acpm->channel_policy) {
		s.reserved[0] = readl(&chan_shmem->reserved[0]);
		s.reserved[2] = readl(&chan_shmem->reserved[2]);
		if (achan->acpm->channel_policy->mask & BIT(index) &&
		    s.qlen <= achan->acpm->rx_headroom)
			return -EINVAL;
	}

	ret = acpm_chan_admission(achan->acpm->channel_policy, &s, index);
	if (ret <= 0)
		return ret;

	if (!acpm_sram_range(size, s.rx_base, s.qlen, s.mlen) ||
	    !acpm_sram_range(size, s.tx_base, s.qlen, s.mlen) ||
	    !acpm_sram_range(size, s.rx_rear, 1, sizeof(u32)) ||
	    !acpm_sram_range(size, s.rx_front, 1, sizeof(u32)) ||
	    !acpm_sram_range(size, s.tx_rear, 1, sizeof(u32)) ||
	    !acpm_sram_range(size, s.tx_front, 1, sizeof(u32)))
		return -EINVAL;

	achan->admitted = true;
	achan->mlen = s.mlen;
	achan->poll_completion = s.poll_completion;
	achan->id = s.id;
	achan->qlen = s.qlen;

	tx->base = base + s.rx_base;
	tx->rear = base + s.rx_rear;
	tx->front = base + s.rx_front;
	rx->base = base + s.tx_base;
	rx->rear = base + s.tx_rear;
	rx->front = base + s.tx_front;

	dev_vdbg(achan->acpm->dev, "ID = %d poll = %d, mlen = %d, qlen = %d\n",
		 achan->id, achan->poll_completion, achan->mlen, achan->qlen);
	return 0;
}

/**
 * acpm_achan_alloc_cmds() - allocate buffers for retrieving data from the ACPM
 * firmware.
 * @achan:	ACPM channel info.
 *
 * Return: 0 on success, -errno otherwise.
 */
static int acpm_achan_alloc_cmds(struct acpm_chan *achan)
{
	struct device *dev = achan->acpm->dev;
	struct acpm_rx_data *rx_data;
	size_t cmd_size, cmdcnt;
	int i;

	/* These geometries cannot reach a transfer through acpm_do_xfer(). */
	if (!achan->mlen || achan->mlen % sizeof(u32) ||
	    achan->qlen <= achan->acpm->rx_headroom)
		return 0;

	cmd_size = sizeof(*(achan->rx_data[0].cmd));
	cmdcnt = DIV_ROUND_UP_ULL(achan->mlen, cmd_size);

	for (i = 0; i < ACPM_SEQNUM_MAX; i++) {
		rx_data = &achan->rx_data[i];
		rx_data->cmdcnt = cmdcnt;
		rx_data->cmd = devm_kcalloc(dev, cmdcnt, cmd_size, GFP_KERNEL);
		if (!rx_data->cmd)
			return -ENOMEM;
	}

	return 0;
}

/**
 * acpm_free_mbox_chans() - free mailbox channels.
 * @data:	pointer to driver data.
 */
static void acpm_free_mbox_chans(void *data)
{
	struct acpm_info *acpm = data;
	u32 i;

	for (i = 0; i < acpm->num_chans; i++) {
		struct acpm_chan *achan = &acpm->chans[i];

		if (!achan->admitted)
			continue;
		guard(mutex)(&achan->tx_lock);
		acpm_close_mbox(achan);
	}
}

/**
 * acpm_channels_init() - initialize channels based on the configuration data in
 * the shared memory.
 * @acpm:	pointer to driver data.
 *
 * Return: 0 on success, -errno otherwise.
 */
static int acpm_channels_init(struct acpm_info *acpm)
{
	struct acpm_shmem __iomem *shmem = acpm->shmem;
	struct acpm_chan_shmem __iomem *chans_shmem;
	struct device *dev = acpm->dev;
	u32 offset, count, i;
	int ret;

	count = readl(&shmem->num_chans);
	offset = readl(&shmem->chans);
	/*
	 * Bounded read-only dump of the firmware header and the first
	 * descriptors, so a rejected table can be compared with the expected
	 * ABI instead of guessed at. No registers are written.
	 */
	dev_info(dev, "shmem: num_chans=%u chans_off=0x%x sram=%zu headroom=%u\n",
		 count, offset, acpm->sram_size, acpm->rx_headroom);
	for (i = 0; i < min_t(u32, count, 16) &&
		    acpm_sram_range(acpm->sram_size, offset, count, sizeof(*chans_shmem)); i++) {
		struct acpm_chan_shmem __iomem *c = acpm->sram_base + offset + i * sizeof(*c);

		dev_info(dev, "chan%u: id=%u res=%08x %08x %08x rx=%u/%u/%u tx=%u/%u/%u qlen=%u mlen=%u res2=%08x %08x poll=%u\n",
			 i, readl(&c->id), readl(&c->reserved[0]), readl(&c->reserved[1]),
			 readl(&c->reserved[2]), readl(&c->rx_rear), readl(&c->rx_front),
			 readl(&c->rx_base), readl(&c->tx_rear), readl(&c->tx_front),
			 readl(&c->tx_base), readl(&c->qlen), readl(&c->mlen),
			 readl(&c->reserved2[0]), readl(&c->reserved2[1]),
			 readl(&c->poll_completion));
	}
	if (acpm->channel_policy &&
	    (!count || count > 16 || acpm->channel_policy->mask >> count))
		return -EINVAL;
	if (!acpm_sram_range(acpm->sram_size, offset, count, sizeof(*chans_shmem)))
		return -EINVAL;
	acpm->num_chans = count;
	acpm->chans = devm_kcalloc(dev, acpm->num_chans, sizeof(*acpm->chans),
				   GFP_KERNEL);
	if (!acpm->chans)
		return -ENOMEM;

	chans_shmem = acpm->sram_base + offset;

	for (i = 0; i < acpm->num_chans; i++) {
		struct acpm_chan_shmem __iomem *chan_shmem = &chans_shmem[i];
		struct acpm_chan *achan = &acpm->chans[i];

		achan->acpm = acpm;

		ret = acpm_chan_shmem_get_params(achan, chan_shmem, i);
		if (ret)
			return ret;
	}

	ret = acpm_validate_layout(acpm, offset);
	if (ret)
		return ret;
	ret = acpm_validate_rx_limits(acpm);
	if (ret)
		return ret;

	for (i = 0; i < acpm->num_chans; i++) {
		struct acpm_chan *achan = &acpm->chans[i];

		if (!achan->admitted)
			continue;

		ret = acpm_achan_alloc_cmds(achan);
		if (ret)
			return ret;

		mutex_init(&achan->rx_lock);
		mutex_init(&achan->tx_lock);
	}

	/* Discover every range before acquiring transport; release it before buffers. */
	ret = devm_add_action_or_reset(dev, acpm_free_mbox_chans, acpm);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to add mbox free action.\n");
	for (i = 0; i < acpm->num_chans; i++) {
		struct acpm_chan *achan = &acpm->chans[i];

		if (!achan->admitted)
			continue;
		if (acpm->intgr)
			continue;
		ret = acpm_request_mbox(achan);
		if (ret)
			return ret;
	}

	return 0;
}

static void acpm_clk_pdev_unregister(void *data)
{
	platform_device_unregister(data);
}

static const struct acpm_ops exynos_acpm_driver_ops = {
	.dvfs = {
		.set_rate = acpm_dvfs_set_rate,
		.get_rate = acpm_dvfs_get_rate,
	},

	.pmic = {
		.read_reg = acpm_pmic_read_reg,
		.bulk_read = acpm_pmic_bulk_read,
		.write_reg = acpm_pmic_write_reg,
		.bulk_write = acpm_pmic_bulk_write,
		.update_reg = acpm_pmic_update_reg,
	},

	.tmu = {
		.init = acpm_tmu_init,
		.read_temp = acpm_tmu_read_temp,
		.set_threshold = acpm_tmu_set_threshold,
		.set_interrupt_enable = acpm_tmu_set_interrupt_enable,
		.tz_control = acpm_tmu_tz_control,
		.clear_tz_irq = acpm_tmu_clear_tz_irq,
		.suspend = acpm_tmu_suspend,
		.resume = acpm_tmu_resume,
	},
};

static int acpm_probe(struct platform_device *pdev)
{
	const struct acpm_match_data *match_data;
	struct platform_device *acpm_clk_pdev;
	struct device *dev = &pdev->dev;
	struct device_node *shmem;
	struct acpm_info *acpm;
	resource_size_t size;
	struct resource res, *res_int;
	struct device_node *mbox_np;
	u32 dt_base;
	loff_t initdata_base;
	int ret;

	acpm = devm_kzalloc(dev, sizeof(*acpm), GFP_KERNEL);
	if (!acpm)
		return -ENOMEM;

	match_data = of_device_get_match_data(dev);
	if (!match_data)
		return dev_err_probe(dev, -EINVAL,
				     "Failed to get match data.\n");
	if (match_data->rx_headroom != 1 && match_data->rx_headroom != 2)
		return dev_err_probe(dev, -EINVAL, "Invalid RX headroom.\n");
	acpm->rx_headroom = match_data->rx_headroom;
	acpm->channel_policy = match_data->channel_policy;
	acpm->rx_limits = match_data->rx_limits;
	raw_spin_lock_init(&acpm->rx_atomic_lock);
	if (acpm->channel_policy &&
	    (!acpm->channel_policy->mask ||
	     acpm->channel_policy->mask & ~GENMASK(15, 0)))
		return dev_err_probe(dev, -EINVAL, "Invalid channel mask.\n");

	/*
	 * GS101 points at a separate shmem node. Zuma's signed tree has no
	 * such phandle: the ACPM SRAM is the second entry of this node's reg
	 * (0x15700000/0x58000), so fall back to the node's own resource.
	 */
	shmem = of_parse_phandle(dev->of_node, "shmem", 0);
	if (shmem) {
		ret = of_address_to_resource(shmem, 0, &res);
		of_node_put(shmem);
	} else {
		ret = of_address_to_resource(dev->of_node, 1, &res);
	}
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to get shared memory.\n");

	size = resource_size(&res);
	initdata_base = match_data->initdata_base;
	if (!of_property_read_u32(dev->of_node, "initdata-base", &dt_base))
		initdata_base = dt_base;
	/* The firmware offsets and existing runtime slot products are u32. */
	if (resource_type(&res) != IORESOURCE_MEM ||
	    !IS_ALIGNED(res.start, sizeof(u32)) || size > U32_MAX ||
	    initdata_base < 0 || (u64)initdata_base > size ||
	    !acpm_sram_range(size, initdata_base, 1, sizeof(*acpm->shmem)))
		return dev_err_probe(dev, -EINVAL, "Invalid shared memory extent.\n");
	acpm->sram_size = size;
	acpm->sram_base = devm_ioremap(dev, res.start, size);
	if (!acpm->sram_base)
		return dev_err_probe(dev, -ENOMEM,
				     "Failed to ioremap shared memory.\n");

	/*
	 * Zuma's signed tree gives the mailbox register block as reg[0].
	 * Its AP-to-APM doorbell is INTGR1 within that block.
	 */
	mbox_np = of_parse_phandle(dev->of_node, "mboxes", 0);
	if (!mbox_np && match_data->direct_doorbell) {
		res_int = platform_get_resource(pdev, IORESOURCE_MEM, 0);
		if (!res_int || resource_size(res_int) < ACPM_ZUMA_APM_INTGR + sizeof(u32))
			return dev_err_probe(dev, -EINVAL, "Invalid ACPM mailbox extent\n");
		acpm->intgr = devm_ioremap_resource(dev, res_int);
		if (IS_ERR(acpm->intgr))
			return PTR_ERR(acpm->intgr);
		acpm->intgr += ACPM_ZUMA_APM_INTGR;
	}
	of_node_put(mbox_np);

	acpm->shmem = acpm->sram_base + initdata_base;
	acpm->dev = dev;

	ret = acpm_channels_init(acpm);
	if (ret)
		return ret;

	acpm->handle.ops = &exynos_acpm_driver_ops;

	platform_set_drvdata(pdev, acpm);

	if (match_data->acpm_clk_dev_name) {
		acpm_clk_pdev = platform_device_register_data(dev,
							      match_data->acpm_clk_dev_name,
							      PLATFORM_DEVID_NONE, NULL, 0);
		if (IS_ERR(acpm_clk_pdev))
			return dev_err_probe(dev, PTR_ERR(acpm_clk_pdev),
					     "Failed to register ACPM clocks device.\n");

		ret = devm_add_action_or_reset(dev, acpm_clk_pdev_unregister,
					       acpm_clk_pdev);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to add devm action.\n");
	}

#ifdef CONFIG_SHIBA_PHOSH_RATE_TEST
	if (res.start == 0x15700000 && size == 0x58000 && initdata_base == 0xa000 &&
	    of_device_is_compatible(dev->of_node, "google,gs-acpm-ipc"))
		shiba_rate_sram(dev, acpm->sram_base);
#endif
	return match_data->populate_children ? devm_of_platform_populate(dev) : 0;
}

/**
 * acpm_handle_put() - release the handle acquired by acpm_get_by_phandle.
 * @handle:	Handle acquired by acpm_get_by_phandle.
 */
static void acpm_handle_put(struct acpm_handle *handle)
{
	struct acpm_info *acpm = handle_to_acpm_info(handle);
	struct device *dev = acpm->dev;

	module_put(dev->driver->owner);
	/* Drop reference taken with of_find_device_by_node(). */
	put_device(dev);
}

/**
 * devm_acpm_release() - devres release method.
 * @dev: pointer to device.
 * @res: pointer to resource.
 */
static void devm_acpm_release(struct device *dev, void *res)
{
	acpm_handle_put(*(struct acpm_handle **)res);
}

/**
 * acpm_get_by_node() - get the ACPM handle using node pointer.
 * @dev:	device pointer requesting ACPM handle.
 * @np:		ACPM device tree node.
 *
 * Return: pointer to handle on success, ERR_PTR(-errno) otherwise.
 *
 * Note: handle CANNOT be pointer to const
 */
static struct acpm_handle *acpm_get_by_node(struct device *dev,
					    struct device_node *np)
{
	struct platform_device *pdev;
	struct device_link *link;
	struct acpm_info *acpm;

	pdev = of_find_device_by_node(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	acpm = platform_get_drvdata(pdev);
	if (!acpm) {
		platform_device_put(pdev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	if (!try_module_get(pdev->dev.driver->owner)) {
		platform_device_put(pdev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	link = device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_SUPPLIER);
	if (!link) {
		dev_err(&pdev->dev,
			"Failed to create device link to consumer %s.\n",
			dev_name(dev));
		platform_device_put(pdev);
		module_put(pdev->dev.driver->owner);
		return ERR_PTR(-EINVAL);
	}

	return &acpm->handle;
}

/**
 * devm_acpm_get_by_node() - managed get handle using node pointer.
 * @dev: device pointer requesting ACPM handle.
 * @np:  ACPM device tree node.
 *
 * Return: pointer to handle on success, ERR_PTR(-errno) otherwise.
 */
struct acpm_handle *devm_acpm_get_by_node(struct device *dev,
					  struct device_node *np)
{
	struct acpm_handle **ptr, *handle;

	ptr = devres_alloc(devm_acpm_release, sizeof(*ptr), GFP_KERNEL);
	if (!ptr)
		return ERR_PTR(-ENOMEM);

	handle = acpm_get_by_node(dev, np);
	if (!IS_ERR(handle)) {
		*ptr = handle;
		devres_add(dev, ptr);
	} else {
		devres_free(ptr);
	}

	return handle;
}
EXPORT_SYMBOL_GPL(devm_acpm_get_by_node);

/**
 * devm_acpm_get_by_phandle - Resource managed lookup of the standardized
 * "samsung,acpm-ipc" handle.
 * @dev: consumer device
 *
 * Return: pointer to handle on success, ERR_PTR(-errno) otherwise.
 */
struct acpm_handle *devm_acpm_get_by_phandle(struct device *dev)
{
	struct acpm_handle *handle;
	struct device_node *np;

	np = of_parse_phandle(dev->of_node, "samsung,acpm-ipc", 0);
	if (!np)
		return ERR_PTR(-ENODEV);

	handle = devm_acpm_get_by_node(dev, np);
	of_node_put(np);

	return handle;
}
EXPORT_SYMBOL_GPL(devm_acpm_get_by_phandle);

static const struct acpm_match_data acpm_gs101 = {
	.initdata_base = ACPM_GS101_INITDATA_BASE,
	.acpm_clk_dev_name = "gs101-acpm-clk",
	.rx_headroom = 1,
	.populate_children = true,
};

/*
 * Zuma: the signed tree sets initdata-base=0xa000 over 0x58000 of SRAM. The
 * transport requires two-entry RX-front spacing with qlen>=3. No Zuma DVFS
 * clock names are established, so no clock child is registered; the PMIC
 * child devices still come from DT.
 */
static const struct acpm_channel_policy acpm_zuma_policy = {
	/* PMIC uses IPC2; the other firmware queues have separate owners. */
	.mask = BIT(2),
};

static const struct acpm_match_data acpm_zuma = {
	.initdata_base = ACPM_INITDATA_BASE_FALLBACK,
	.acpm_clk_dev_name = NULL,
	.rx_headroom = 2,
	.channel_policy = &acpm_zuma_policy,
	.populate_children = true,
	.direct_doorbell = true,
};

static const struct of_device_id acpm_match[] = {
	{
		.compatible = "google,gs101-acpm-ipc",
		.data = &acpm_gs101,
	},
	{
		.compatible = "google,gs-acpm-ipc",
		.data = &acpm_zuma,
	},
	{},
};
MODULE_DEVICE_TABLE(of, acpm_match);

static struct platform_driver acpm_driver = {
	.probe	= acpm_probe,
	.driver	= {
		.name = "exynos-acpm-protocol",
		.of_match_table	= acpm_match,
	},
};
module_platform_driver(acpm_driver);

MODULE_AUTHOR("Tudor Ambarus <tudor.ambarus@linaro.org>");
MODULE_DESCRIPTION("Samsung Exynos ACPM mailbox protocol driver");
MODULE_LICENSE("GPL");
