/* SPDX-License-Identifier: GPL-2.0-only */
/* Included only by the temporary Trusty IPC diagnostic. */
#include <linux/unaligned.h>

/*
 * Classify a single storage_msg. No message bytes reach userspace.
 * The envelope and transfer lengths are little endian. The fields at
 * the end of the 512-byte UFS frame are big endian.
 */
static const char *shiba_storage_kind(const u8 *msg, size_t len)
{
	const u8 *frame;
	u32 cmd, reply;
	u16 address, count, op;

	if (len < 24 || get_unaligned_le32(msg + 12) != len ||
	    get_unaligned_le32(msg + 16) || get_unaligned_le32(msg + 20))
		return "invalid";
	cmd = get_unaligned_le32(msg);
	if (cmd & 1)
		return "invalid";
	if (cmd == 4)
		return "file-open";
	if (cmd != 16)
		return "other";
	if (len < 40)
		return "invalid";
	if (get_unaligned_le32(msg + 24))
		return "reliable";
	if (get_unaligned_le32(msg + 8))
		return "flagged";
	if (len != 40 + 512 || get_unaligned_le32(msg + 28) != 512 ||
	    get_unaligned_le32(msg + 36))
		return "invalid";

	reply = get_unaligned_le32(msg + 32);
	frame = msg + 40;
	address = get_unaligned_be16(frame + 504);
	count = get_unaligned_be16(frame + 506);
	op = get_unaligned_be16(frame + 510);
	if (op != 2 && op != 4)
		return "other-frame";
	/* Leave the nonce at bytes 484..499 opaque. */
	if (memchr_inv(frame, 0, 484) || get_unaligned_be32(frame + 500) ||
	    get_unaligned_be16(frame + 508))
		return "invalid";
	if (op == 2)
		return !address && !count && reply == 512 ? "counter" : "invalid";
	if (count == 1 && reply == 512)
		return address == U16_MAX ? "read-last" : "read-single";
	if (count == 2 && address < U16_MAX && reply == 1024)
		return "read-pair";
	return "invalid";
}

/* Static lifetime covers an RX callback already running at timeout. */
static DEFINE_MUTEX(storage_lock);
static DECLARE_COMPLETION(storage_done);
static struct tipc_chan *storage_chan;
static u32 storage_local;
static u32 storage_peer;
static bool storage_zero_source;
static const char *storage_result;
static bool storage_started;

static void storage_finish(const char *result)
{
	lockdep_assert_held(&storage_lock);
	if (!storage_result) {
		storage_result = result;
		complete(&storage_done);
	}
}

static void storage_event(void *arg, int event)
{
	mutex_lock(&storage_lock);
	if (!storage_result) {
		/* The IPC driver holds the channel lock during this event. */
		if (event == TIPC_CHANNEL_CONNECTED && storage_chan && !storage_peer) {
			storage_local = storage_chan->local;
			storage_peer = storage_chan->remote;
		} else {
			storage_finish(storage_peer ? "disconnected" : "unavailable");
		}
	}
	mutex_unlock(&storage_lock);
}

static struct tipc_msg_buf *storage_message(void *arg, struct tipc_msg_buf *mb)
{
	const struct tipc_msg_hdr *hdr = mb->buf_va;

	mutex_lock(&storage_lock);
	if (!storage_result) {
		/*
		 * Trusty's handle_tx_msg() can send data with src == 0.
		 * Linux dispatches by dst. Require the connected endpoint
		 * and reject any other nonzero source.
		 */
		if (!storage_local || !storage_peer || mb->rpos != sizeof(*hdr) ||
		    mb->wpos < mb->rpos || mb->wpos > mb->buf_sz ||
		    hdr->dst != storage_local || (hdr->src && hdr->src != storage_peer) ||
		    hdr->shm_cnt || hdr->flags || hdr->reserved ||
		    hdr->len != mb_avail_data(mb)) {
			storage_finish("invalid-envelope");
		} else {
			storage_zero_source = !hdr->src;
			storage_finish(shiba_storage_kind(hdr->data, mb_avail_data(mb)));
		}
	}
	mutex_unlock(&storage_lock);
	return mb;
}

static const struct tipc_chan_ops storage_ops = {
	.handle_event = storage_event,
	.handle_msg = storage_message,
};

static ssize_t storage_probe_store(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct tipc_chan *chan;
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EACCES;
	if (count != 8 || memcmp(buf, "observe\n", 8))
		return -EINVAL;

	mutex_lock(&storage_lock);
	if (storage_started) {
		mutex_unlock(&storage_lock);
		return -EALREADY;
	}
	storage_started = true;
	mutex_unlock(&storage_lock);

	chan = tipc_create_channel(dev, &storage_ops, NULL);
	mutex_lock(&storage_lock);
	if (IS_ERR(chan)) {
		storage_finish("no-channel");
		mutex_unlock(&storage_lock);
		return PTR_ERR(chan);
	}
	storage_chan = chan;
	mutex_unlock(&storage_lock);

	ret = tipc_chan_connect(chan, "com.android.trusty.storage.proxy");
	if (!ret)
		wait_for_completion_timeout(&storage_done, msecs_to_jiffies(REPLY_TIMEOUT));

	mutex_lock(&storage_lock);
	if (ret)
		storage_finish("connect-error");
	else
		storage_finish(storage_peer ? "request-timeout" : "connect-timeout");
	storage_chan = NULL;
	mutex_unlock(&storage_lock);
	if (!ret)
		tipc_chan_shutdown(chan);
	tipc_chan_destroy(chan);
	return ret ? ret : (ssize_t)count;
}

static ssize_t storage_probe_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	const char *result;
	bool zero_source;

	if (!capable(CAP_SYS_ADMIN))
		return -EACCES;
	mutex_lock(&storage_lock);
	result = storage_result ?: (storage_started ? "pending" : "idle");
	zero_source = storage_zero_source;
	mutex_unlock(&storage_lock);
	return sysfs_emit(buf, "%s%s\n", result, zero_source ? " zero-source" : "");
}
static DEVICE_ATTR_ADMIN_RW(storage_probe);

static struct attribute *shiba_storage_attrs[] = {
	&dev_attr_storage_probe.attr,
	NULL,
};
ATTRIBUTE_GROUPS(shiba_storage);
