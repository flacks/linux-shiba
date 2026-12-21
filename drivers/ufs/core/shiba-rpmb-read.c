// SPDX-License-Identifier: GPL-2.0-only
/*
 * Shiba UFS read transaction prototype. No hardware transport, registration
 * or linkage to the UFS queue. Trusty must authenticate the returned frames.
 */
#include <linux/slab.h>
#include <linux/string.h>
#include <scsi/scsi_common.h>
#include <ufs/ufshci.h>
#include "shiba-rpmb-read.h"

#define SHIBA_RPMB_ADDRESS_FAILURE	0x0004

struct shiba_rpmb_transfer {
	struct rpmb_frame request;
	struct shiba_rpmb_reply response;
};

static_assert(sizeof(struct rpmb_frame) == 512);

enum shiba_rpmb_phase {
	UNCLAIMED, CLAIMING, FIRST, TESTING_READY, RETESTING_READY,
	READY, SENDING, RECEIVING, REVOKED,
};

void shiba_rpmb_port_init(struct shiba_rpmb_port *port,
			  const struct shiba_rpmb_transport *transport, void *ctx,
			  enum shiba_rpmb_reply_policy policy)
{
	mutex_init(&port->lock);
	atomic_set(&port->phase, UNCLAIMED);
	port->owner = NULL;
	port->transport = transport;
	port->ctx = ctx;
	port->policy = policy;
}

/* A fresh reader must be zeroed and private until the claim completes. */
int shiba_rpmb_claim(struct shiba_rpmb_port *port, struct shiba_rpmb_reader *reader)
{
	const struct shiba_rpmb_transport *ops;
	int phase, ret = -ENODEV;

	if (!port || !reader || reader->port)
		return -EINVAL;
	if (!mutex_trylock(&port->lock))
		return -EBUSY;
	ops = port->transport;
	if (!ops || !ops->claim || !ops->commit || !ops->close ||
	    !ops->test_ready || !ops->send || !ops->receive)
		goto out;
	phase = atomic_cmpxchg(&port->phase, UNCLAIMED, CLAIMING);
	if (phase != UNCLAIMED) {
		if (phase != REVOKED)
			ret = -EBUSY;
		goto out;
	}
	if (!ops->claim(port->ctx)) {
		shiba_rpmb_revoke(port);
		ret = -EBUSY;
		goto out;
	}
	if (atomic_cmpxchg(&port->phase, CLAIMING, FIRST) != CLAIMING) {
		ops->close(port->ctx);
		goto out;
	}
	port->owner = reader;
	reader->port = port;
	ret = 0;
out:
	mutex_unlock(&port->lock);
	return ret;
}

/* May race a callback. Never take a sleeping lock in the reset path. */
void shiba_rpmb_revoke(struct shiba_rpmb_port *port)
{
	atomic_xchg(&port->phase, REVOKED);
}

/* The port mutex serializes close against claim and the entire exchange. */
static void retire_owner(struct shiba_rpmb_port *port)
{
	shiba_rpmb_revoke(port);
	if (port->owner) {
		port->transport->close(port->ctx);
		port->owner = NULL;
	}
}

/*
 * Drain an admitted callback in process context, outside reset/IO locks.
 * Keep the port and reader alive until all callers have been quiesced.
 * A revoked port cannot be reclaimed.
 */
void shiba_rpmb_shutdown(struct shiba_rpmb_port *port)
{
	shiba_rpmb_revoke(port);
	mutex_lock(&port->lock);
	retire_owner(port);
	port->transport = NULL;
	port->ctx = NULL;
	mutex_unlock(&port->lock);
}

enum shiba_completion {
	SHIBA_INVALID, SHIBA_COVERED_GOOD, SHIBA_COVERED_RESET,
	SHIBA_GOOD, SHIBA_RESET_NOTICE,
};

static bool reset_sense(const struct utp_upiu_rsp *rsp, size_t segment)
{
	const struct utp_cmd_rsp *sr = &rsp->sr;
	struct scsi_sense_hdr hdr;
	unsigned int len;
	u8 code = rsp->header.response;

	/* Reject truncated fixed or descriptor sense before normalization
	 * can supply a zero for an absent qualifier.
	 */
	if (segment < sizeof(sr->sense_data_len))
		return false;
	len = be16_to_cpu(sr->sense_data_len);
	if (len < 8 || len > sizeof(sr->sense_data) ||
	    segment != sizeof(sr->sense_data_len) + len || sr->sense_data[7] + 8U > len ||
	    !scsi_normalize_sense(sr->sense_data, len, &hdr))
		return false;
	/* Shiba reported UFS failure with the first no-data command.
	 * Only the observed 18-byte fixed reset notice permits another
	 * readiness check. A data transfer always requires code zero.
	 */
	if (code && (code != 1 || hdr.response_code != 0x70 || len != 18))
		return false;
	if (hdr.response_code == 0x70) {
		if (sr->sense_data[7] < 6)
			return false;
	} else if (hdr.response_code != 0x72) {
		return false;
	}
	return hdr.sense_key == UNIT_ATTENTION && hdr.asc == 0x29 && !hdr.ascq;
}

/*
 * Shiba's descriptor retains the programmed capacity. A contiguous run of
 * changed markers bounds the fields we can inspect, but padding can hide
 * a short reply. Only an independent count can admit a phase transition.
 */
static enum shiba_completion assess_response(const struct shiba_rpmb_status *status)
{
	const struct utp_upiu_rsp *rsp = &status->rsp;
	const struct utp_upiu_header *hdr = &rsp->header;
	size_t base = offsetof(struct utp_upiu_rsp, sr.sense_data_len);
	size_t prefix = status->changed_prefix;
	size_t bytes = status->received_upiu_bytes;
	size_t segment, declared;

	if (status->ocs != OCS_SUCCESS || status->resid ||
	    status->upiu_capacity > ALIGNED_UPIU_SIZE || prefix > status->upiu_capacity ||
	    prefix < base || prefix != status->changed_bytes ||
	    (bytes && (bytes < base || bytes > prefix || bytes > sizeof(*rsp))))
		return SHIBA_INVALID;

	segment = be16_to_cpu(hdr->data_segment_length);
	declared = base + segment;
	if (declared > sizeof(*rsp) || declared > prefix || (bytes && bytes != declared) ||
	    hdr->transaction_code != UPIU_TRANSACTION_RESPONSE ||
	    hdr->lun != UFS_UPIU_RPMB_WLUN || hdr->task_tag != status->tag ||
	    hdr->command_set_type || hdr->ehs_length || hdr->status != status->result ||
	    hdr->flags || rsp->sr.residual_transfer_count)
		return SHIBA_INVALID;

	if (!status->result) {
		if (hdr->response || segment || prefix != declared)
			return SHIBA_INVALID;
		return bytes ? SHIBA_GOOD : SHIBA_COVERED_GOOD;
	}
	if (status->result != SAM_STAT_CHECK_CONDITION || !reset_sense(rsp, segment))
		return SHIBA_INVALID;

	/* Allow the observed 52/64 fixed reset only. No general rounding rule. */
	if (prefix != declared && !(hdr->response == 1 && declared == 52 && prefix == 64))
		return SHIBA_INVALID;
	return bytes ? SHIBA_RESET_NOTICE : SHIBA_COVERED_RESET;
}

static bool completion_matches(const struct shiba_rpmb_port *port,
			       enum shiba_completion completion,
			       enum shiba_completion counted,
			       enum shiba_completion covered)
{
	return completion == counted ||
	       (port->policy == SHIBA_RPMB_TRUSTY_AUTHENTICATES &&
		completion == covered);
}

static bool advance(struct shiba_rpmb_port *port, int from, int to)
{
	return atomic_cmpxchg(&port->phase, from, to) == from;
}

/*
 * A startup attention may be consumed by a no-data readiness check.
 * No frame can be in flight yet. Once admitted, never replay an OUT,
 * even when the transport reports that it sent zero bytes.
 */
static bool admit_send(struct shiba_rpmb_port *port)
{
	struct shiba_rpmb_status status = {};
	enum shiba_completion completion;
	int phase = TESTING_READY;

	if (atomic_read(&port->phase) == READY)
		return advance(port, READY, SENDING);
	if (!advance(port, FIRST, phase) ||
	    port->transport->test_ready(port->ctx, &status))
		return false;

	completion = assess_response(&status);
	if (completion_matches(port, completion, SHIBA_RESET_NOTICE,
			       SHIBA_COVERED_RESET)) {
		if (!advance(port, phase, RETESTING_READY))
			return false;
		phase = RETESTING_READY;
		memset(&status, 0, sizeof(status));
		if (port->transport->test_ready(port->ctx, &status))
			return false;
		completion = assess_response(&status);
	}
	return completion_matches(port, completion, SHIBA_GOOD,
				  SHIBA_COVERED_GOOD) &&
	       advance(port, phase, SENDING);
}

static bool exchange_frames(struct shiba_rpmb_port *port, struct shiba_rpmb_transfer *transfer,
			    size_t bytes)
{
	const struct shiba_rpmb_transport *ops = port->transport;
	struct shiba_rpmb_status status = {};
	ssize_t n;

	if (!admit_send(port))
		return false;
	n = ops->send(port->ctx, &transfer->request, &status);
	if (n != (ssize_t)sizeof(transfer->request) ||
	    !completion_matches(port, assess_response(&status), SHIBA_GOOD,
				SHIBA_COVERED_GOOD) ||
	    !advance(port, SENDING, RECEIVING))
		return false;

	memset(&status, 0, sizeof(status));
	n = ops->receive(port->ctx, transfer->response.frames, bytes, &status);
	return n == (ssize_t)bytes &&
	       completion_matches(port, assess_response(&status), SHIBA_GOOD,
				  SHIBA_COVERED_GOOD);
}

static int response_frames(const struct shiba_rpmb_query *q)
{
	switch (q->operation) {
	case RPMB_GET_WRITE_COUNTER:
		return q->address || q->blocks ? -EINVAL : 1;
	case RPMB_READ_DATA:
		if (!q->blocks || q->blocks > 2 ||
		    (unsigned int)q->address + q->blocks > 65536)
			return -EINVAL;
		return q->blocks;
	default:
		return -EACCES;
	}
}

static bool matches_query(const struct shiba_rpmb_query *q, const struct rpmb_frame *frame)
{
	if (be16_to_cpu(frame->req_resp) != q->operation << 8 ||
	    be16_to_cpu(frame->addr) != q->address ||
	    be16_to_cpu(frame->block_count) != q->blocks ||
	    memcmp(frame->nonce, q->nonce, sizeof(q->nonce)))
		return false;

	if (!frame->result)
		return true;

	/* A discovery miss is a complete device reply. Never manufacture
	 * one from a short transfer, errno or a partially failed pair.
	 */
	return q->operation == RPMB_READ_DATA && q->blocks == 1 &&
	       be16_to_cpu(frame->result) == SHIBA_RPMB_ADDRESS_FAILURE &&
	       !memchr_inv(frame->data, 0, sizeof(frame->data));
}

/*
 * Process context only. A reader owns both phases for the entire exchange.
 * An ambiguous completion retires it, preventing stale replies from being
 * consumed by a later caller. The caller owns separate query and reply
 * storage. On success return the exact number of response bytes, including
 * an intact one-block address failure. On error the entire reply is zero.
 */
ssize_t shiba_rpmb_read(struct shiba_rpmb_reader *reader,
			const struct shiba_rpmb_query *query, struct shiba_rpmb_reply *reply)
{
	struct shiba_rpmb_port *port;
	struct shiba_rpmb_transfer *transfer;
	struct shiba_rpmb_query q;
	size_t bytes;
	ssize_t ret;
	int count, i;

	if (!reply)
		return -EINVAL;
	memset(reply, 0, sizeof(*reply));
	if (!reader || !reader->port || !query)
		return -EINVAL;
	port = reader->port;
	q = *query;
	count = response_frames(&q);
	if (count < 0)
		return count;

	if (!mutex_trylock(&port->lock))
		return -EBUSY;
	ret = -ENODEV;
	if (atomic_read(&port->phase) == REVOKED || port->owner != reader)
		goto unlock;

	transfer = kzalloc_obj(*transfer);
	if (!transfer) {
		ret = -ENOMEM;
		goto unlock;
	}
	transfer->request.req_resp = cpu_to_be16(q.operation);
	transfer->request.addr = cpu_to_be16(q.address);
	transfer->request.block_count = cpu_to_be16(q.blocks);
	memcpy(transfer->request.nonce, q.nonce, sizeof(q.nonce));

	/*
	 * Both response types end in zero. A short copy into zeroed
	 * storage could therefore pass even with the last byte missing
	 * if the transport reported the requested size. Every byte of
	 * the result and type must change for any accepted response.
	 */
	for (i = 0; i < count; i++) {
		struct rpmb_frame *frame = &transfer->response.frames[i];

		frame->result = cpu_to_be16(0xffff);
		frame->req_resp = cpu_to_be16(0xffff);
	}

	bytes = count * sizeof(struct rpmb_frame);
	ret = -EIO;
	if (!exchange_frames(port, transfer, bytes))
		goto retire;

	ret = -EPROTO;
	for (i = 0; i < count; i++)
		if (!matches_query(&q, &transfer->response.frames[i]))
			goto retire;

	/* Consume the pending completion only after every frame matches.
	 * The host can reject a late completion even before a port reset.
	 * A concurrent port reset still wins until the final transition.
	 */
	ret = -EIO;
	if (atomic_read(&port->phase) != RECEIVING ||
	    !port->transport->commit(port->ctx) || !advance(port, RECEIVING, READY))
		goto retire;
	memcpy(reply->frames, transfer->response.frames, bytes);
	ret = bytes;
retire:
	if (ret < 0)
		retire_owner(port);
	kfree_sensitive(transfer);
unlock:
	mutex_unlock(&port->lock);
	return ret;
}
