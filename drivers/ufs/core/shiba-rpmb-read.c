// SPDX-License-Identifier: GPL-2.0-only
/*
 * Shiba UFS read transaction prototype. No hardware transport, registration
 * or linkage to the UFS queue. Trusty must authenticate the returned frames.
 */
#include <linux/slab.h>
#include <linux/string.h>
#include <scsi/scsi_common.h>
#include "shiba-rpmb-read.h"

#define SHIBA_RPMB_ADDRESS_FAILURE	0x0004

struct shiba_rpmb_transfer {
	struct rpmb_frame request;
	struct shiba_rpmb_reply response;
};

static_assert(sizeof(struct rpmb_frame) == 512);

enum shiba_rpmb_phase {
	UNCLAIMED, FIRST, TESTING_READY, RETESTING_READY, READY, SENDING, RECEIVING, REVOKED,
};

void shiba_rpmb_port_init(struct shiba_rpmb_port *port,
			  const struct shiba_rpmb_transport *transport, void *ctx)
{
	mutex_init(&port->lock);
	atomic_set(&port->phase, UNCLAIMED);
	port->owner = NULL;
	port->transport = transport;
	port->ctx = ctx;
}

/* A fresh reader must be zeroed and private until the claim completes. */
int shiba_rpmb_claim(struct shiba_rpmb_port *port, struct shiba_rpmb_reader *reader)
{
	int phase;

	if (!port || !reader || reader->port)
		return -EINVAL;
	if (!mutex_trylock(&port->lock))
		return -EBUSY;
	phase = atomic_cmpxchg(&port->phase, UNCLAIMED, FIRST);
	if (phase == UNCLAIMED) {
		port->owner = reader;
		reader->port = port;
	}
	mutex_unlock(&port->lock);
	if (phase == REVOKED)
		return -ENODEV;
	return phase == UNCLAIMED ? 0 : -EBUSY;
}

/* May race a callback. Never take a sleeping lock in the reset path. */
void shiba_rpmb_revoke(struct shiba_rpmb_port *port)
{
	atomic_xchg(&port->phase, REVOKED);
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
	port->owner = NULL;
	port->transport = NULL;
	port->ctx = NULL;
	mutex_unlock(&port->lock);
}

static bool initial_reset(const struct shiba_rpmb_status *status)
{
	struct scsi_sense_hdr hdr;
	unsigned int len = status->sense_len;

	/* Reject truncated fixed or descriptor sense before normalization
	 * can supply a zero for an absent qualifier.
	 */
	if (status->result != SAM_STAT_CHECK_CONDITION ||
	    len < 8 || len > sizeof(status->sense) || status->sense[7] + 8U > len ||
	    !scsi_normalize_sense(status->sense, len, &hdr))
		return false;
	if (hdr.response_code == 0x70) {
		if (status->sense[7] < 6)
			return false;
	} else if (hdr.response_code != 0x72) {
		return false;
	}
	return hdr.sense_key == UNIT_ATTENTION && hdr.asc == 0x29 && !hdr.ascq;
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
	int phase = TESTING_READY;

	if (atomic_read(&port->phase) == READY)
		return advance(port, READY, SENDING);
	if (!advance(port, FIRST, phase) ||
	    port->transport->test_ready(port->ctx, &status))
		return false;

	if (initial_reset(&status)) {
		if (!advance(port, phase, RETESTING_READY))
			return false;
		phase = RETESTING_READY;
		memset(&status, 0, sizeof(status));
		if (port->transport->test_ready(port->ctx, &status))
			return false;
	}
	return !status.result && !status.sense_len && advance(port, phase, SENDING);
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
	if (n != (ssize_t)sizeof(transfer->request) || status.result || status.sense_len ||
	    !advance(port, SENDING, RECEIVING))
		return false;

	memset(&status, 0, sizeof(status));
	n = ops->receive(port->ctx, transfer->response.frames, bytes, &status);
	return n == (ssize_t)bytes && !status.result && !status.sense_len;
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
	if (atomic_read(&port->phase) == REVOKED || port->owner != reader ||
	    !port->transport || !port->transport->test_ready ||
	    !port->transport->send || !port->transport->receive)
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

	bytes = count * sizeof(struct rpmb_frame);
	ret = -EIO;
	if (!exchange_frames(port, transfer, bytes))
		goto retire;

	ret = -EPROTO;
	for (i = 0; i < count; i++)
		if (!matches_query(&q, &transfer->response.frames[i]))
			goto retire;

	/* A concurrent reset either revokes this exchange or follows its
	 * commit. No transition out of REVOKED is possible.
	 */
	ret = -EIO;
	if (!advance(port, RECEIVING, READY))
		goto retire;
	memcpy(reply->frames, transfer->response.frames, bytes);
	ret = bytes;
retire:
	if (ret < 0)
		shiba_rpmb_revoke(port);
	kfree_sensitive(transfer);
unlock:
	mutex_unlock(&port->lock);
	return ret;
}
