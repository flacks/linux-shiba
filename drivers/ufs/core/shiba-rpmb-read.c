// SPDX-License-Identifier: GPL-2.0-only
/*
 * Shiba UFS read transaction prototype. No hardware transport, registration
 * or linkage to the UFS queue. Trusty must authenticate the returned frames.
 */
#include <linux/slab.h>
#include <linux/string.h>
#include "shiba-rpmb-read.h"

#define SHIBA_RPMB_ADDRESS_FAILURE	0x0004

struct shiba_rpmb_transfer {
	struct rpmb_frame request;
	struct shiba_rpmb_reply response;
};

static_assert(sizeof(struct rpmb_frame) == 512);

void shiba_rpmb_reader_init(struct shiba_rpmb_reader *reader,
			    const struct shiba_rpmb_transport *transport, void *ctx)
{
	mutex_init(&reader->lock);
	reader->transport = transport;
	reader->ctx = ctx;
	reader->failed = false;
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
	const struct shiba_rpmb_transport *ops;
	struct shiba_rpmb_transfer *transfer;
	struct shiba_rpmb_query q;
	size_t bytes;
	ssize_t ret;
	int count, i;

	if (!reply)
		return -EINVAL;
	memset(reply, 0, sizeof(*reply));
	if (!reader || !query)
		return -EINVAL;
	q = *query;
	count = response_frames(&q);
	if (count < 0)
		return count;

	if (!mutex_trylock(&reader->lock))
		return -EBUSY;
	ops = reader->transport;
	ret = -ENODEV;
	if (!ops || !ops->send || !ops->receive || reader->failed)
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
	if (ops->send(reader->ctx, &transfer->request) != (ssize_t)sizeof(transfer->request))
		goto retire;
	if (ops->receive(reader->ctx, transfer->response.frames, bytes) != (ssize_t)bytes)
		goto retire;

	ret = -EPROTO;
	for (i = 0; i < count; i++)
		if (!matches_query(&q, &transfer->response.frames[i]))
			goto retire;

	memcpy(reply->frames, transfer->response.frames, bytes);
	ret = bytes;
retire:
	if (ret < 0)
		reader->failed = true;
	kfree_sensitive(transfer);
unlock:
	mutex_unlock(&reader->lock);
	return ret;
}
