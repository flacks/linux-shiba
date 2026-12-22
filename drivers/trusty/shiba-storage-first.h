/* SPDX-License-Identifier: GPL-2.0-only */
/* Private one-shot client. Never connects automatically. */
#include "shiba-storage.h"

/* Static lifetime covers callbacks already holding a channel reference
 * at timeout. No callback retains an RX buffer or touches the adapter.
 */
static DEFINE_MUTEX(first_lock);
static DECLARE_COMPLETION(first_event);
static struct {
	enum { FIRST_IDLE, FIRST_CONNECT, FIRST_WAIT, FIRST_PENDING,
	       FIRST_FOLLOWUP, FIRST_DONE } phase;
	struct tipc_chan *chan;
	u32 local;
	u32 remote;
	u8 request[SHIBA_STORAGE_HEADER + SHIBA_STORAGE_TRANSFER + SHIBA_STORAGE_FRAME];
	enum shiba_storage_kind next;
	unsigned int queued;
	int error;
} first;

static void first_finish(int error)
{
	lockdep_assert_held(&first_lock);
	if (first.phase != FIRST_DONE) {
		first.phase = FIRST_DONE;
		first.error = error;
		complete(&first_event);
	}
}

static void first_notify(void *arg, int event)
{
	mutex_lock(&first_lock);
	if (first.phase == FIRST_CONNECT && event == TIPC_CHANNEL_CONNECTED &&
	    first.chan && first.chan->local && first.chan->remote) {
		first.local = first.chan->local;
		first.remote = first.chan->remote;
		first.phase = FIRST_WAIT;
	} else {
		first_finish(-ENOTCONN);
	}
	mutex_unlock(&first_lock);
}

static struct tipc_msg_buf *first_message(void *arg, struct tipc_msg_buf *mb)
{
	const struct tipc_msg_hdr *hdr = mb->buf_va;

	mutex_lock(&first_lock);
	if (!shiba_storage_from_peer(hdr, mb, first.local, first.remote)) {
		first_finish(-EPROTO);
	} else if (first.phase == FIRST_WAIT && mb_avail_data(mb) == sizeof(first.request)) {
		memcpy(first.request, hdr->data, sizeof(first.request));
		first.phase = FIRST_PENDING;
		complete(&first_event);
	} else if (first.phase == FIRST_FOLLOWUP) {
		first.next = shiba_storage_decode(hdr->data, mb_avail_data(mb), NULL);
		first_finish(first.next == SHIBA_INVALID_MSG ? -EPROTO : 0);
	} else {
		first_finish(-EPROTO);
	}
	mutex_unlock(&first_lock);
	return mb;
}

static const struct tipc_chan_ops first_ops = {
	.handle_event = first_notify,
	.handle_msg = first_message,
};

/* The request buffer belongs to this thread while FIRST_PENDING.
 * Reopen it for the next request only after the UFS exchange has ended.
 */
static int first_send(struct tipc_chan *chan, struct shiba_ufs_rpmb *ctx,
		      enum shiba_storage_kind expected, bool more)
{
	struct shiba_storage_reply *reply;
	struct tipc_msg_buf *tx;
	size_t len, reply_size = SHIBA_STORAGE_HEADER +
		(expected == SHIBA_PAIR ? 2 : 1) * SHIBA_STORAGE_FRAME;
	int ret;

	if (shiba_storage_decode(first.request, sizeof(first.request), NULL) != expected)
		return -EACCES;
	tx = tipc_chan_get_txbuf_timeout(chan, REPLY_TIMEOUT);
	if (IS_ERR(tx))
		return PTR_ERR(tx);
	ret = -EMSGSIZE;
	if (mb_avail_space(tx) < reply_size)
		goto put;
	ret = -ENOMEM;
	reply = kzalloc_obj(*reply);
	if (!reply)
		goto put;

	mutex_lock(&first_lock);
	ret = first.error;
	mutex_unlock(&first_lock);
	if (ret)
		goto free;
	len = shiba_storage_exchange(ctx, first.request, sizeof(first.request), reply);
	if (len != reply_size || reply->result) {
		ret = -EIO;
		goto free;
	}
	mutex_lock(&first_lock);
	ret = first.error;
	if (!ret) {
		memcpy(mb_put_data(tx, len), reply, len);
		memzero_explicit(first.request, sizeof(first.request));
		first.phase = more ? FIRST_WAIT : FIRST_FOLLOWUP;
	}
	mutex_unlock(&first_lock);
	/* Queueing takes the channel mutex, which is held on notification. */
	if (!ret)
		ret = tipc_chan_queue_msg(chan, tx);
free:
	kfree_sensitive(reply);
	if (!ret)
		return 0;
put:
	tipc_chan_put_txbuf(chan, tx);
	return ret;
}

int shiba_storage_first_read(struct device *dev, struct shiba_ufs_rpmb *ctx,
			     enum shiba_storage_kind *next)
{
	/* Fixed at build time. Neither endpoint can extend or reorder this list. */
	static const enum shiba_storage_kind sequence[] = {
		SHIBA_SINGLE,
#ifdef CONFIG_SHIBA_STORAGE_COUNTER_TEST
		SHIBA_COUNTER,
#endif
#ifdef CONFIG_SHIBA_STORAGE_THIRD_TEST
		SHIBA_SINGLE,
#endif
#ifdef CONFIG_SHIBA_STORAGE_LAST_TEST
		SHIBA_LAST,
#endif
#ifdef CONFIG_SHIBA_STORAGE_PAIR_TEST
		SHIBA_PAIR,
#endif
	};
	struct tipc_chan *chan;
	bool connected = false;
	int ret;

	if (!ctx || !next || shiba_ufs_rpmb_capacity(ctx) != U16_MAX + 1u)
		return -EINVAL;
	mutex_lock(&first_lock);
	if (first.phase != FIRST_IDLE) {
		mutex_unlock(&first_lock);
		return -EALREADY;
	}
	first.phase = FIRST_CONNECT;
	mutex_unlock(&first_lock);

	chan = tipc_create_channel(dev, &first_ops, NULL);
	if (IS_ERR(chan)) {
		ret = PTR_ERR(chan);
		goto finish;
	}
	mutex_lock(&first_lock);
	first.chan = chan;
	mutex_unlock(&first_lock);
	ret = tipc_chan_connect(chan, "com.android.trusty.storage.proxy");
	if (ret)
		goto finish;
	connected = true;
	for (unsigned int i = 0; i < ARRAY_SIZE(sequence); i++) {
		if (!wait_for_completion_timeout(&first_event, msecs_to_jiffies(REPLY_TIMEOUT))) {
			ret = -ETIMEDOUT;
			goto finish;
		}
		mutex_lock(&first_lock);
		if (first.phase != FIRST_PENDING)
			first_finish(-EPROTO);
		ret = first.error;
		mutex_unlock(&first_lock);
		if (ret)
			goto finish;
		ret = first_send(chan, ctx, sequence[i], i + 1 < ARRAY_SIZE(sequence));
		if (ret)
			goto finish;
		first.queued++;
	}
	/* The last message is only classified. It cannot reach first_send(). */
	if (!wait_for_completion_timeout(&first_event, msecs_to_jiffies(REPLY_TIMEOUT)))
		ret = -ETIMEDOUT;
finish:
	mutex_lock(&first_lock);
	first_finish(ret ?: -ETIMEDOUT);
	ret = ret ?: first.error;
	if (!ret)
		*next = first.next;
	memzero_explicit(first.request, sizeof(first.request));
	first.chan = NULL;
	mutex_unlock(&first_lock);
	if (connected)
		tipc_chan_shutdown(chan);
	if (!IS_ERR(chan))
		tipc_chan_destroy(chan);
	return ret;
}

#ifdef CONFIG_SHIBA_STORAGE_FIRST_TEST
/* Use the default channel device pinned by tipc_create_channel(). */
const char *shiba_storage_trial(struct shiba_ufs_rpmb *ctx)
{
	enum shiba_storage_kind next;
	int ret = shiba_storage_first_read(NULL, ctx, &next);

#ifdef CONFIG_SHIBA_STORAGE_PAIR_TEST
	if (first.queued == 4) {
		switch (ret) {
		case -EACCES:
			return "pair-refused";
		case -EIO:
			return "pair-error";
		case -ETIMEDOUT:
			return "pair-timeout";
		default:
			return "pair-channel-error";
		}
	}
#endif
#ifdef CONFIG_SHIBA_STORAGE_LAST_TEST
	if (first.queued == 3) {
		switch (ret) {
		case -EACCES:
			return "last-refused";
		case -EIO:
			return "last-error";
		case -ETIMEDOUT:
			return "last-timeout";
		default:
			return "last-channel-error";
		}
	}
#endif
#ifdef CONFIG_SHIBA_STORAGE_THIRD_TEST
	if (first.queued == 2) {
		switch (ret) {
		case -EACCES:
			return "third-refused";
		case -EIO:
			return "third-error";
		case -ETIMEDOUT:
			return "third-timeout";
		default:
			return "third-channel-error";
		}
	}
#endif
#ifdef CONFIG_SHIBA_STORAGE_COUNTER_TEST
	if (first.queued == 1) {
		switch (ret) {
		case -EACCES:
			return "counter-refused";
		case -EIO:
			return "counter-error";
		case -ETIMEDOUT:
			return "counter-timeout";
		default:
			return "counter-channel-error";
		}
	}
#endif
	switch (ret) {
	case 0:
		return shiba_storage_label(next);
	case -EINVAL:
		return "invalid-setup";
	case -EACCES:
		return "refused";
	case -EIO:
		return "read-error";
	case -ETIMEDOUT:
		return first.queued ? "reply-timeout" : "request-timeout";
	default:
		return first.queued ? "followup-error" : "channel-error";
	}
}
#endif
