/* SPDX-License-Identifier: GPL-2.0-only */
/* Private one-shot client. Never connects automatically. */
#include "shiba-storage.h"
#ifdef CONFIG_SHIBA_STORAGE_OPEN_TEST
#include "shiba-storage-open.h"
#endif
#ifdef CONFIG_SHIBA_STORAGE_FALLBACK_TEST
#include "shiba-storage-command.h"
#endif

/* Static lifetime covers callbacks already holding a channel reference
 * at timeout. No callback retains an RX buffer or touches the adapter.
 */
static DEFINE_MUTEX(first_lock);
static DECLARE_COMPLETION(first_event);
#ifdef CONFIG_SHIBA_STORAGE_GENERATE_TEST
#include "shiba-keymint-generate.h"
#endif
#ifdef CONFIG_SHIBA_STORAGE_READY_TEST
enum { FIRST_READY_TIMEOUT = 20000 };
#endif
#ifdef CONFIG_SHIBA_STORAGE_WALK_TEST
enum { FIRST_WALK_PAIRS = 8 };
#endif
#ifdef CONFIG_SHIBA_STORAGE_FOLLOW_TEST
enum { FIRST_FOLLOW_LIMIT = 8 };
#endif
static struct {
	enum { FIRST_IDLE, FIRST_CONNECT, FIRST_WAIT, FIRST_PENDING,
	       FIRST_FOLLOWUP, FIRST_DONE } phase;
	struct tipc_chan *chan;
	u32 local;
	u32 remote;
	u8 request[SHIBA_STORAGE_HEADER + SHIBA_STORAGE_TRANSFER + SHIBA_STORAGE_FRAME];
	enum shiba_storage_kind next;
	unsigned int queued;
#ifdef CONFIG_SHIBA_STORAGE_MISSING_TEST
	bool missing_seen, missing_sent;
#endif
#ifdef CONFIG_SHIBA_STORAGE_FALLBACK_TEST
	bool fallback_seen, fallback_sent;
	struct shiba_command_info command;
#endif
#ifdef CONFIG_SHIBA_STORAGE_READY_TEST
	bool ready_seen, ready_sent;
#endif
#ifdef CONFIG_SHIBA_STORAGE_GENERATE_TEST
	bool generate_claimed;
#endif
#ifdef CONFIG_SHIBA_STORAGE_FOLLOW_TEST
	unsigned int follow_seen, follow_sent;
	u16 follow_addresses[FIRST_FOLLOW_LIMIT];
	unsigned int follow_distinct, follow_repeats;
#endif
#ifdef CONFIG_SHIBA_STORAGE_OPEN_TEST
	struct shiba_open_info open;
#endif
#ifdef CONFIG_SHIBA_STORAGE_WALK_TEST
	bool walking;
	u16 addresses[FIRST_WALK_PAIRS];
	unsigned int pairs, distinct, repeats;
#endif
	int error;
} first;

#ifdef CONFIG_SHIBA_STORAGE_READY_TEST
const char *shiba_storage_ready_phase(void)
{
	const char *phase;

	mutex_lock(&first_lock);
	phase = first.phase == FIRST_DONE ? "closed" :
		first.ready_sent ? "ready" : first.phase == FIRST_IDLE ? "idle" : "starting";
	mutex_unlock(&first_lock);
	return phase;
}
#endif

static void first_finish(int error)
{
	lockdep_assert_held(&first_lock);
	if (first.phase != FIRST_DONE) {
		first.phase = FIRST_DONE;
		first.error = error;
		complete(&first_event);
	}
}

#ifdef CONFIG_SHIBA_STORAGE_GENERATE_TEST
bool shiba_storage_generate_claim(const u8 *data, size_t len)
{
	bool allowed = false;

	if (!shiba_generate_matches(data, len))
		return false;
	mutex_lock(&first_lock);
	if (first.phase == FIRST_FOLLOWUP && first.ready_sent &&
	    !first.generate_claimed) {
		first.generate_claimed = true;
		allowed = true;
	}
	mutex_unlock(&first_lock);
	return allowed;
}
#endif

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

static void first_followup(const u8 *msg, size_t len)
{
	first.next = shiba_storage_decode(msg, len, NULL);
#ifdef CONFIG_SHIBA_STORAGE_FALLBACK_TEST
	if (first.next == SHIBA_OTHER_CMD)
		shiba_command_decode(msg, len, &first.command);
#endif
#ifdef CONFIG_SHIBA_STORAGE_OPEN_TEST
	if (first.next == SHIBA_FILE_OPEN)
		shiba_open_decode(msg, len, &first.open);
#endif
	first_finish(first.next == SHIBA_INVALID_MSG ? -EPROTO : 0);
}

static struct tipc_msg_buf *first_message(void *arg, struct tipc_msg_buf *mb)
{
	const struct tipc_msg_hdr *hdr = mb->buf_va;

	mutex_lock(&first_lock);
	if (!shiba_storage_from_peer(hdr, mb, first.local, first.remote)) {
		first_finish(-EPROTO);
#ifdef CONFIG_SHIBA_STORAGE_FOLLOW_TEST
	} else if (first.phase == FIRST_FOLLOWUP && first.ready_sent &&
		   first.generate_claimed && first.follow_seen < FIRST_FOLLOW_LIMIT &&
		   shiba_storage_decode(hdr->data, mb_avail_data(mb), NULL) == SHIBA_PAIR) {
		u16 address = get_unaligned_be16(hdr->data + SHIBA_STORAGE_HEADER +
					       SHIBA_STORAGE_TRANSFER + 504);
		bool seen = false;

		memcpy(first.request, hdr->data, sizeof(first.request));
		for (unsigned int i = 0; i < first.follow_seen; i++)
			seen |= first.follow_addresses[i] == address;
		if (seen)
			first.follow_repeats++;
		else
			first.follow_distinct++;
		first.follow_addresses[first.follow_seen++] = address;
		first.phase = FIRST_PENDING;
		complete(&first_event);
#endif
#ifdef CONFIG_SHIBA_STORAGE_READY_TEST
	} else if (first.phase == FIRST_FOLLOWUP && first.fallback_seen &&
		   !first.ready_seen && shiba_command_ready(hdr->data, mb_avail_data(mb))) {
		memzero_explicit(first.request, sizeof(first.request));
		memcpy(first.request, hdr->data, SHIBA_STORAGE_HEADER);
		shiba_command_decode(hdr->data, mb_avail_data(mb), &first.command);
		first.ready_seen = true;
		first.phase = FIRST_PENDING;
		complete(&first_event);
#endif
#ifdef CONFIG_SHIBA_STORAGE_FALLBACK_TEST
	} else if (first.phase == FIRST_FOLLOWUP && first.missing_seen &&
		   !first.fallback_seen &&
		   shiba_open_alternate_create(hdr->data, mb_avail_data(mb))) {
		memzero_explicit(first.request, sizeof(first.request));
		memcpy(first.request, hdr->data, SHIBA_OPEN_ALTERNATE_SIZE);
		shiba_open_decode(hdr->data, mb_avail_data(mb), &first.open);
		first.fallback_seen = true;
		first.phase = FIRST_PENDING;
		complete(&first_event);
#endif
#ifdef CONFIG_SHIBA_STORAGE_MISSING_TEST
	} else if (((first.phase == FIRST_WAIT && first.walking) ||
		    first.phase == FIRST_FOLLOWUP) && !first.missing_seen &&
		   shiba_open_data_create(hdr->data, mb_avail_data(mb))) {
		memzero_explicit(first.request, sizeof(first.request));
		memcpy(first.request, hdr->data, SHIBA_OPEN_DATA_SIZE);
		shiba_open_decode(hdr->data, mb_avail_data(mb), &first.open);
		first.missing_seen = true;
		first.phase = FIRST_PENDING;
		complete(&first_event);
#endif
#ifdef CONFIG_SHIBA_STORAGE_WALK_TEST
	} else if (first.phase == FIRST_WAIT && first.walking &&
		   shiba_storage_decode(hdr->data, mb_avail_data(mb), NULL) != SHIBA_PAIR) {
		first_followup(hdr->data, mb_avail_data(mb));
#endif
	} else if (first.phase == FIRST_WAIT && mb_avail_data(mb) == sizeof(first.request)) {
		memcpy(first.request, hdr->data, sizeof(first.request));
		first.phase = FIRST_PENDING;
		complete(&first_event);
	} else if (first.phase == FIRST_FOLLOWUP) {
		first_followup(hdr->data, mb_avail_data(mb));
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
	size_t request_size = sizeof(first.request);
	u32 expected_result = 0;
	int ret;
#ifdef CONFIG_SHIBA_STORAGE_READY_TEST
	bool ready = expected == SHIBA_OTHER_CMD;

	if (ready) {
		request_size = reply_size = SHIBA_STORAGE_HEADER;
		if (!shiba_command_ready(first.request, request_size))
			return -EACCES;
	}
#endif

#ifdef CONFIG_SHIBA_STORAGE_MISSING_TEST
	if (expected == SHIBA_FILE_OPEN) {
#ifdef CONFIG_SHIBA_STORAGE_FALLBACK_TEST
		if (first.fallback_seen) {
			request_size = SHIBA_OPEN_ALTERNATE_SIZE;
			if (!shiba_open_alternate_create(first.request, request_size))
				return -EACCES;
		} else
#endif
		{
			request_size = SHIBA_OPEN_DATA_SIZE;
			if (!shiba_open_data_create(first.request, request_size))
				return -EACCES;
		}
		reply_size = SHIBA_STORAGE_HEADER;
		expected_result = SHIBA_OPEN_NOT_FOUND;
	}
#endif
	if (shiba_storage_decode(first.request, request_size, NULL) != expected)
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
#ifdef CONFIG_SHIBA_STORAGE_READY_TEST
	if (ready) {
		/* Matches AOSP's header-only success response; no UFS operation. */
		reply->cmd = cpu_to_le32(31);
		reply->op_id = cpu_to_le32(get_unaligned_le32(first.request + 4));
		reply->size = cpu_to_le32(SHIBA_STORAGE_HEADER);
		len = SHIBA_STORAGE_HEADER;
	} else
#endif
		len = shiba_storage_exchange(ctx, first.request, request_size, reply);
	if (len != reply_size || reply->result != cpu_to_le32(expected_result)) {
		ret = -EIO;
		goto free;
	}
	mutex_lock(&first_lock);
	ret = first.error;
	if (!ret) {
		memcpy(mb_put_data(tx, len), reply, len);
		memzero_explicit(first.request, sizeof(first.request));
#ifdef CONFIG_SHIBA_STORAGE_WALK_TEST
		/* Publish before queueing: the next request may arrive immediately. */
		first.walking = first.queued >= 3;
#endif
#ifdef CONFIG_SHIBA_STORAGE_MISSING_TEST
		if (expected == SHIBA_FILE_OPEN)
			memset(&first.open, 0, sizeof(first.open));
#endif
#ifdef CONFIG_SHIBA_STORAGE_READY_TEST
		if (ready)
			memset(&first.command, 0, sizeof(first.command));
#endif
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

#ifdef CONFIG_SHIBA_STORAGE_WALK_TEST
static void first_walk_record(u16 address)
{
	bool seen = false;

	for (unsigned int i = 0; i < first.pairs; i++)
		seen |= first.addresses[i] == address;
	if (seen)
		first.repeats++;
	else
		first.distinct++;
	first.addresses[first.pairs++] = address;
}
#endif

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
#ifdef CONFIG_SHIBA_STORAGE_WALK_TEST
		SHIBA_PAIR, SHIBA_PAIR, SHIBA_PAIR, SHIBA_PAIR,
		SHIBA_PAIR, SHIBA_PAIR, SHIBA_PAIR,
#endif
	};
	struct tipc_chan *chan;
	bool connected = false;
#ifdef CONFIG_SHIBA_STORAGE_MISSING_TEST
	bool missing;
#endif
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
		bool done;
#ifdef CONFIG_SHIBA_STORAGE_WALK_TEST
		u16 address = 0;
#endif

		if (!wait_for_completion_timeout(&first_event, msecs_to_jiffies(REPLY_TIMEOUT))) {
			ret = -ETIMEDOUT;
			goto finish;
		}
		mutex_lock(&first_lock);
		done = first.phase == FIRST_DONE;
		if (!done && first.phase != FIRST_PENDING)
			first_finish(-EPROTO);
		ret = first.error;
#ifdef CONFIG_SHIBA_STORAGE_MISSING_TEST
		missing = first.missing_seen;
#endif
		mutex_unlock(&first_lock);
		if (ret || done)
			goto finish;
#ifdef CONFIG_SHIBA_STORAGE_MISSING_TEST
		if (missing)
			goto missing_request;
#endif
#ifdef CONFIG_SHIBA_STORAGE_WALK_TEST
		if (i >= 4)
			address = get_unaligned_be16(first.request + SHIBA_STORAGE_HEADER +
						    SHIBA_STORAGE_TRANSFER + 504);
#endif
		ret = first_send(chan, ctx, sequence[i], i + 1 < ARRAY_SIZE(sequence));
		if (ret)
			goto finish;
		first.queued++;
#ifdef CONFIG_SHIBA_STORAGE_WALK_TEST
		if (i >= 4)
			first_walk_record(address);
#endif
	}
	/* Reads stop here. The missing-file trial may send its single error reply. */
	if (!wait_for_completion_timeout(&first_event, msecs_to_jiffies(REPLY_TIMEOUT)))
		ret = -ETIMEDOUT;
#ifdef CONFIG_SHIBA_STORAGE_MISSING_TEST
	mutex_lock(&first_lock);
	missing = !ret && first.phase == FIRST_PENDING && first.missing_seen && !first.error;
	mutex_unlock(&first_lock);
	if (missing)
		goto missing_request;
	goto finish;

missing_request:
	/* This branch cannot return to the UFS read loop. */
	ret = first_send(chan, ctx, SHIBA_FILE_OPEN, false);
	if (ret)
		goto finish;
	first.missing_sent = true;
	if (!wait_for_completion_timeout(&first_event, msecs_to_jiffies(REPLY_TIMEOUT)))
		ret = -ETIMEDOUT;
#ifdef CONFIG_SHIBA_STORAGE_FALLBACK_TEST
	mutex_lock(&first_lock);
	missing = !ret && first.phase == FIRST_PENDING && first.fallback_seen && !first.error;
	mutex_unlock(&first_lock);
	if (!missing)
		goto finish;
	/* The only second file response. Its follow-up is observation only. */
	ret = first_send(chan, ctx, SHIBA_FILE_OPEN, false);
	if (ret)
		goto finish;
	first.fallback_sent = true;
	if (!wait_for_completion_timeout(&first_event, msecs_to_jiffies(REPLY_TIMEOUT)))
		ret = -ETIMEDOUT;
#ifdef CONFIG_SHIBA_STORAGE_READY_TEST
	mutex_lock(&first_lock);
	missing = !ret && first.phase == FIRST_PENDING && first.ready_seen && !first.error;
	mutex_unlock(&first_lock);
	if (!missing)
		goto finish;
	ret = first_send(chan, ctx, SHIBA_OTHER_CMD, false);
	if (ret)
		goto finish;
	mutex_lock(&first_lock);
	first.ready_sent = true;
	mutex_unlock(&first_lock);
	if (!wait_for_completion_timeout(&first_event, msecs_to_jiffies(FIRST_READY_TIMEOUT)))
		ret = -ETIMEDOUT;
#ifdef CONFIG_SHIBA_STORAGE_FOLLOW_TEST
	for (unsigned int i = 0; i < FIRST_FOLLOW_LIMIT; i++) {
		mutex_lock(&first_lock);
		missing = !ret && first.phase == FIRST_PENDING &&
			  first.follow_seen == i + 1 && !first.error;
		mutex_unlock(&first_lock);
		if (!missing)
			goto finish;
		ret = first_send(chan, ctx, SHIBA_PAIR, false);
		if (ret)
			goto finish;
		first.follow_sent++;
		if (!wait_for_completion_timeout(&first_event, msecs_to_jiffies(REPLY_TIMEOUT)))
			ret = -ETIMEDOUT;
	}
#endif
#endif
#endif
#endif
finish:
	mutex_lock(&first_lock);
	first_finish(ret ?: -ETIMEDOUT);
	ret = ret ?: first.error;
	if (!ret)
		*next = first.next;
	memzero_explicit(first.request, sizeof(first.request));
	first.chan = NULL;
#ifdef CONFIG_SHIBA_STORAGE_FOLLOW_TEST
	memzero_explicit(first.follow_addresses, sizeof(first.follow_addresses));
#endif
#ifdef CONFIG_SHIBA_STORAGE_WALK_TEST
	memzero_explicit(first.addresses, sizeof(first.addresses));
#endif
	mutex_unlock(&first_lock);
	if (connected)
		tipc_chan_shutdown(chan);
	if (!IS_ERR(chan))
		tipc_chan_destroy(chan);
	return ret;
}

#ifdef CONFIG_SHIBA_STORAGE_FIRST_TEST
static const char *first_status(int ret, enum shiba_storage_kind next)
{

#ifdef CONFIG_SHIBA_STORAGE_FOLLOW_TEST
	if (ret && first.follow_seen) {
		switch (ret) {
		case -EACCES: return "follow-refused";
		case -EIO: return "follow-error";
		case -ETIMEDOUT: return "follow-timeout";
		default: return "follow-channel-error";
		}
	}
#endif
#ifdef CONFIG_SHIBA_STORAGE_READY_TEST
	if (ret && first.ready_seen) {
		switch (ret) {
		case -EACCES: return "ready-refused";
		case -EIO: return "ready-error";
		case -ETIMEDOUT: return "ready-timeout";
		default: return "ready-channel-error";
		}
	}
#endif
#ifdef CONFIG_SHIBA_STORAGE_MISSING_TEST
	if (ret && first.missing_seen) {
		switch (ret) {
		case -EACCES:
			return "missing-refused";
		case -EIO:
			return "missing-error";
		case -ETIMEDOUT:
			return "missing-timeout";
		default:
			return "missing-channel-error";
		}
	}
#endif

#ifdef CONFIG_SHIBA_STORAGE_PAIR_TEST
#ifdef CONFIG_SHIBA_STORAGE_WALK_TEST
	if (ret && first.queued >= 4 && first.queued < 4 + FIRST_WALK_PAIRS) {
#else
	if (first.queued == 4) {
#endif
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
/* Use the default channel device pinned by tipc_create_channel(). */
const char *shiba_storage_trial(struct shiba_ufs_rpmb *ctx)
{
	enum shiba_storage_kind next = SHIBA_INVALID_MSG;
	int ret = shiba_storage_first_read(NULL, ctx, &next);
	const char *status = first_status(ret, next);

#ifdef CONFIG_SHIBA_STORAGE_WALK_TEST
	/* The one-shot sysfs callback serializes this buffer and its readers. */
	static char result[256];

#if defined(CONFIG_SHIBA_STORAGE_FOLLOW_TEST)
	snprintf(result, sizeof(result),
		 "%s replies=%u pairs=%u distinct=%u repeats=%u file=%s open=%s msgflags=%u missing=%u command=%s bytes=%u flags=%u ready=%u keymint=%u follow=%u follow_seen=%u follow_distinct=%u follow_repeats=%u",
		 status, first.queued + first.missing_sent + first.fallback_sent + first.ready_sent + first.follow_sent,
		 first.pairs, first.distinct, first.repeats, first.open.file ?: "none",
		 first.open.mode ?: "none", first.open.message_flags,
		 first.missing_sent + first.fallback_sent,
		 first.command.name ?: "none", first.command.bytes, first.command.flags,
		 first.ready_sent, first.generate_claimed, first.follow_sent,
		 first.follow_seen, first.follow_distinct, first.follow_repeats);
#elif defined(CONFIG_SHIBA_STORAGE_GENERATE_TEST)
	snprintf(result, sizeof(result),
		 "%s replies=%u pairs=%u distinct=%u repeats=%u file=%s open=%s msgflags=%u missing=%u command=%s bytes=%u flags=%u ready=%u keymint=%u",
		 status, first.queued + first.missing_sent + first.fallback_sent + first.ready_sent,
		 first.pairs, first.distinct, first.repeats, first.open.file ?: "none",
		 first.open.mode ?: "none", first.open.message_flags,
		 first.missing_sent + first.fallback_sent,
		 first.command.name ?: "none", first.command.bytes, first.command.flags,
		 first.ready_sent, first.generate_claimed);
#elif defined(CONFIG_SHIBA_STORAGE_READY_TEST)
	snprintf(result, sizeof(result),
		 "%s replies=%u pairs=%u distinct=%u repeats=%u file=%s open=%s msgflags=%u missing=%u command=%s bytes=%u flags=%u ready=%u",
		 status, first.queued + first.missing_sent + first.fallback_sent + first.ready_sent,
		 first.pairs, first.distinct, first.repeats, first.open.file ?: "none",
		 first.open.mode ?: "none", first.open.message_flags,
		 first.missing_sent + first.fallback_sent,
		 first.command.name ?: "none", first.command.bytes, first.command.flags, first.ready_sent);
#elif defined(CONFIG_SHIBA_STORAGE_FALLBACK_TEST)
	snprintf(result, sizeof(result),
		 "%s replies=%u pairs=%u distinct=%u repeats=%u file=%s open=%s msgflags=%u missing=%u command=%s bytes=%u flags=%u",
		 status, first.queued + first.missing_sent + first.fallback_sent,
		 first.pairs, first.distinct, first.repeats, first.open.file ?: "none",
		 first.open.mode ?: "none", first.open.message_flags,
		 first.missing_sent + first.fallback_sent,
		 first.command.name ?: "none", first.command.bytes, first.command.flags);
#elif defined(CONFIG_SHIBA_STORAGE_MISSING_TEST)
	snprintf(result, sizeof(result),
		 "%s replies=%u pairs=%u distinct=%u repeats=%u file=%s open=%s msgflags=%u missing=%u",
		 status, first.queued + first.missing_sent, first.pairs, first.distinct, first.repeats,
		 first.open.file ?: "none", first.open.mode ?: "none", first.open.message_flags,
		 first.missing_sent);
#elif defined(CONFIG_SHIBA_STORAGE_OPEN_TEST)
	snprintf(result, sizeof(result),
		 "%s replies=%u pairs=%u distinct=%u repeats=%u file=%s open=%s msgflags=%u",
		 status, first.queued, first.pairs, first.distinct, first.repeats,
		 first.open.file ?: "none", first.open.mode ?: "none", first.open.message_flags);
#else
	snprintf(result, sizeof(result), "%s replies=%u pairs=%u distinct=%u repeats=%u",
		 status, first.queued, first.pairs, first.distinct, first.repeats);
#endif
	return result;
#else
	return status;
#endif
}
#endif
