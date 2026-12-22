// SPDX-License-Identifier: GPL-2.0-only
/* Private region-zero transport. No registration or userspace entry point. */
#include <linux/blk-mq.h>
#include <linux/highmem.h>
#include <linux/slab.h>
#include <linux/soc/samsung/shiba-ufs.h>
#include <linux/unaligned.h>
#include <scsi/scsi.h>
#include <scsi/scsi_cmnd.h>
#include <scsi/scsi_device.h>
#include <ufs/ufshcd.h>
#include "shiba-rpmb-read.h"
#include "shiba-rpmb-ufs.h"

#define SHIBA_RPMB_LUN (SCSI_W_LUN_BASE | (UFS_UPIU_RPMB_WLUN & UFS_UPIU_MAX_UNIT_NUM_ID))

/* Serialize commands with the port mutex. The host lock below protects
 * ownership and the in-flight command against interrupt and reset paths.
 */
struct shiba_ufs_rpmb {
	struct ufs_hba *hba;
	struct scsi_device *sdev;
	struct shiba_rpmb_port port;
	struct shiba_rpmb_reader reader;
	unsigned int capacity;
	unsigned int reply_bytes;
	bool expect_miss;

	enum { IO_IDLE, IO_ARMED, IO_DISPATCHED, IO_PREPARED, IO_DONE, IO_PENDING } phase;
	struct scsi_cmnd *cmd;
	u8 cdb[12];
	unsigned int bytes;
	enum dma_data_direction direction;
	struct shiba_rpmb_status status;
};

static void revoke_locked(struct shiba_ufs_rpmb *ctx)
{
	shiba_rpmb_revoke(&ctx->port);
	ctx->cmd = NULL;
	ctx->hba->shiba_rpmb.owner = NULL;
	ctx->hba->shiba_rpmb.closed = true;
}

void shiba_ufs_rpmb_revoke(struct ufs_hba *hba)
{
	unsigned long flags;

	spin_lock_irqsave(&hba->shiba_rpmb.lock, flags);
	if (hba->shiba_rpmb.owner)
		revoke_locked(hba->shiba_rpmb.owner);
	spin_unlock_irqrestore(&hba->shiba_rpmb.lock, flags);
}

static bool claim(void *data)
{
	struct shiba_ufs_rpmb *ctx = data;
	struct ufs_hba *hba = ctx->hba;
	unsigned long flags;
	bool ok;

	spin_lock_irqsave(&hba->shiba_rpmb.lock, flags);
	ok = !hba->shiba_rpmb.closed && !hba->shiba_rpmb.owner &&
	     hba->ufs_rpmb_wlun == ctx->sdev;
	if (ok) {
		hba->shiba_rpmb.owner = ctx;
		/* Discovery may still hold a dispatch budget on the LUN. */
		if (READ_ONCE(hba->ufshcd_state) != UFSHCD_STATE_OPERATIONAL ||
		    scsi_device_busy(ctx->sdev)) {
			revoke_locked(ctx);
			ok = false;
		}
	}
	spin_unlock_irqrestore(&hba->shiba_rpmb.lock, flags);
	return ok;
}

static bool commit(void *data)
{
	struct shiba_ufs_rpmb *ctx = data;
	struct ufs_hba *hba = ctx->hba;
	unsigned long flags;
	bool ok;

	spin_lock_irqsave(&hba->shiba_rpmb.lock, flags);
	ok = hba->shiba_rpmb.owner == ctx && ctx->phase == IO_PENDING;
	if (ok)
		ctx->phase = IO_IDLE;
	spin_unlock_irqrestore(&hba->shiba_rpmb.lock, flags);
	return ok;
}

static void release_owner(void *data)
{
	struct shiba_ufs_rpmb *ctx = data;

	shiba_ufs_rpmb_revoke(ctx->hba);
}

/* All aliases of the RPMB LUN arrive here before the ordinary data guard.
 * Discovery INQUIRY remains subject to that guard. Only the exact request
 * constructed below can enter the queue as an owned transfer, once.
 */
bool shiba_ufs_rpmb_admit(struct ufs_hba *hba, struct scsi_cmnd *cmd, bool *owned)
{
	struct shiba_ufs_rpmb *ctx;
	unsigned long flags;
	bool ok = false;

	*owned = false;
	if (cmd->device->lun != SHIBA_RPMB_LUN)
		return false;
	spin_lock_irqsave(&hba->shiba_rpmb.lock, flags);
	ctx = hba->shiba_rpmb.owner;
	if (!ctx) {
		ok = !hba->shiba_rpmb.closed && cmd->cmnd[0] == INQUIRY;
	} else if (ctx->cmd == cmd) {
		ok = ctx->phase == IO_ARMED && cmd->device == ctx->sdev &&
		     blk_rq_is_passthrough(scsi_cmd_to_rq(cmd)) &&
		     cmd->cmd_len == (ctx->bytes ? sizeof(ctx->cdb) : 6) &&
		     !memcmp(cmd->cmnd, ctx->cdb, cmd->cmd_len) &&
		     cmd->sc_data_direction == ctx->direction && scsi_bufflen(cmd) == ctx->bytes;
		if (ok) {
			ctx->phase = IO_DISPATCHED;
			*owned = true;
		} else {
			revoke_locked(ctx);
		}
	}
	spin_unlock_irqrestore(&hba->shiba_rpmb.lock, flags);
	return ok;
}

static bool valid_slot(struct ufs_hba *hba, struct ufshcd_lrb *lrb)
{
	return !hba->mcq_enabled && !(hba->quirks & UFSHCD_QUIRK_PRDT_BYTE_GRAN) &&
	       le16_to_cpu(lrb->utr_descriptor_ptr->response_upiu_length) ==
	       ALIGNED_UPIU_SIZE / sizeof(u32);
}

bool shiba_ufs_rpmb_prepare(struct ufs_hba *hba, struct scsi_cmnd *cmd)
{
	struct ufshcd_lrb *lrb = scsi_cmd_priv(cmd);
	u8 *slot = (u8 *)lrb->ucd_rsp_ptr;
	struct shiba_ufs_rpmb *ctx;
	unsigned long flags;
	size_t i;
	bool ok;

	spin_lock_irqsave(&hba->shiba_rpmb.lock, flags);
	ctx = hba->shiba_rpmb.owner;
	ok = ctx && ctx->cmd == cmd && ctx->phase == IO_DISPATCHED && valid_slot(hba, lrb) &&
	     (unsigned int)scsi_cmd_to_rq(cmd)->tag < 256;
	if (ok) {
		memset(&ctx->status, 0, sizeof(ctx->status));
		ctx->status.tag = scsi_cmd_to_rq(cmd)->tag;
		ctx->status.upiu_capacity = ALIGNED_UPIU_SIZE;
		for (i = 0; i < ALIGNED_UPIU_SIZE; i++)
			slot[i] = shiba_ready_marker(i);
		ctx->phase = IO_PREPARED;
	}
	spin_unlock_irqrestore(&hba->shiba_rpmb.lock, flags);
	return ok;
}

/* Capture raw OCS before the descriptor can be recycled. The SCSI result
 * alone can hide a controller error on this host. No receipt count exists.
 */
void shiba_ufs_rpmb_complete(struct ufs_hba *hba, struct scsi_cmnd *cmd, unsigned int ocs)
{
	struct ufshcd_lrb *lrb = scsi_cmd_priv(cmd);
	const u8 *slot = (const u8 *)lrb->ucd_rsp_ptr;
	struct shiba_rpmb_status *s;
	struct shiba_ufs_rpmb *ctx;
	unsigned long flags;
	size_t i;

	spin_lock_irqsave(&hba->shiba_rpmb.lock, flags);
	ctx = hba->shiba_rpmb.owner;
	if (!ctx || ctx->cmd != cmd)
		goto out;
	s = &ctx->status;
	if (ctx->phase != IO_PREPARED || !valid_slot(hba, lrb) ||
	    s->tag != (unsigned int)scsi_cmd_to_rq(cmd)->tag) {
		revoke_locked(ctx);
		goto out;
	}
	s->ocs = ocs;
	s->result = cmd->result;
	s->resid = scsi_get_resid(cmd);
	memcpy(&s->rsp, slot, sizeof(s->rsp));
	for (i = 0; i < ALIGNED_UPIU_SIZE; i++) {
		if (slot[i] == shiba_ready_marker(i))
			continue;
		if (i == s->changed_prefix)
			s->changed_prefix++;
		s->changed_bytes++;
	}
	ctx->phase = IO_DONE;
out:
	spin_unlock_irqrestore(&hba->shiba_rpmb.lock, flags);
}

/*
 * Exynos requires 4 KiB alignment. For smaller reads blk_rq_map_kern()
 * allocates zeroed bounce pages and copies the entire mapping back on
 * completion. A missing final zero could then look like a complete frame.
 * Mark the actual receive segments before DMA, including every frame tail.
 */
static void mark_receive_buffer(struct request *rq)
{
	struct req_iterator iter;
	struct bio_vec bv;

	rq_for_each_segment(bv, rq, iter)
		memset_page(bv.bv_page, bv.bv_offset, 0xff, bv.bv_len);
}

/* The port mutex covers allocation through retirement.
 * Always drain a mapped request through blk-mq.
 */
static int execute(struct shiba_ufs_rpmb *ctx, enum dma_data_direction dir,
		   void *buffer, unsigned int bytes, struct shiba_rpmb_status *status)
{
	struct ufs_hba *hba = ctx->hba;
	bool send = dir == DMA_TO_DEVICE;
	struct scsi_cmnd *cmd;
	unsigned long flags;
	struct request *rq;
	blk_status_t block;
	int ret = -EIO;

	rq = scsi_alloc_request(ctx->sdev->request_queue, send ? REQ_OP_DRV_OUT : REQ_OP_DRV_IN, 0);
	if (IS_ERR(rq))
		return PTR_ERR(rq);
	cmd = blk_mq_rq_to_pdu(rq);
	cmd->allowed = 0;
	rq->timeout = 30 * HZ;
	rq->rq_flags |= RQF_QUIET;
	/* Bounce pages satisfy address alignment without extending the wire data. */
	if (bytes & rq->q->limits.dma_pad_mask)
		goto free;

	spin_lock_irqsave(&hba->shiba_rpmb.lock, flags);
	if (hba->shiba_rpmb.owner != ctx || ctx->phase != IO_IDLE) {
		spin_unlock_irqrestore(&hba->shiba_rpmb.lock, flags);
		goto free;
	}
	memset(ctx->cdb, 0, sizeof(ctx->cdb));
	if (bytes) {
		ctx->cdb[0] = send ? SECURITY_PROTOCOL_OUT : SECURITY_PROTOCOL_IN;
		ctx->cdb[1] = 0xec; /* JEDEC UFS */
		ctx->cdb[3] = 1; /* RPMB region zero */
		put_unaligned_be32(bytes, &ctx->cdb[6]);
	} else {
		ctx->cdb[0] = TEST_UNIT_READY;
	}
	cmd->cmd_len = bytes ? sizeof(ctx->cdb) : 6;
	memcpy(cmd->cmnd, ctx->cdb, cmd->cmd_len);
	ctx->bytes = bytes;
	ctx->direction = dir;
	ctx->cmd = cmd;
	ctx->phase = IO_ARMED;
	spin_unlock_irqrestore(&hba->shiba_rpmb.lock, flags);

	if (bytes && blk_rq_map_kern(rq, buffer, bytes, GFP_NOIO)) {
		shiba_ufs_rpmb_revoke(hba);
		goto free;
	}
	if (dir == DMA_FROM_DEVICE)
		mark_receive_buffer(rq);
	block = blk_execute_rq(rq, true);
	spin_lock_irqsave(&hba->shiba_rpmb.lock, flags);
	if (hba->shiba_rpmb.owner == ctx && ctx->cmd == cmd && ctx->phase == IO_DONE &&
	    cmd->result == ctx->status.result && !scsi_get_resid(cmd) &&
	    (!block || (!bytes && block == BLK_STS_IOERR &&
			cmd->result == SAM_STAT_CHECK_CONDITION))) {
		*status = ctx->status;
		ctx->cmd = NULL;
		ctx->phase = dir == DMA_FROM_DEVICE ? IO_PENDING : IO_IDLE;
		ret = 0;
	} else if (hba->shiba_rpmb.owner == ctx) {
		revoke_locked(ctx);
	}
	spin_unlock_irqrestore(&hba->shiba_rpmb.lock, flags);
free:
	blk_mq_free_request(rq);
	return ret;
}

static int test_ready(void *data, struct shiba_rpmb_status *status)
{
	return execute(data, DMA_NONE, NULL, 0, status);
}

static ssize_t send_query(void *data, const struct rpmb_frame *request,
			  struct shiba_rpmb_status *status)
{
	struct shiba_ufs_rpmb *ctx = data;
	unsigned int address = be16_to_cpu(request->addr);
	unsigned int count = be16_to_cpu(request->block_count);
	int ret;

	ctx->expect_miss = false;
	switch (be16_to_cpu(request->req_resp)) {
	case RPMB_GET_WRITE_COUNTER:
		if (address || count)
			return -EINVAL;
		ctx->reply_bytes = sizeof(*request);
		break;
	case RPMB_READ_DATA:
		if (count != 1 && count != 2)
			return -EINVAL;
		ctx->expect_miss = address >= ctx->capacity;
		if (count == 2 && address + count > ctx->capacity)
			return -ERANGE;
		ctx->reply_bytes = count * sizeof(*request);
		break;
	default:
		return -EACCES;
	}
	ret = execute(ctx, DMA_TO_DEVICE, (void *)request, sizeof(*request), status);
	return ret ? ret : (ssize_t)sizeof(*request);
}

static ssize_t receive_reply(void *data, struct rpmb_frame *frames, size_t bytes,
			     struct shiba_rpmb_status *status)
{
	struct shiba_ufs_rpmb *ctx = data;
	int ret;

	if (!bytes || bytes != ctx->reply_bytes)
		return -EINVAL;
	ret = execute(ctx, DMA_FROM_DEVICE, frames, bytes, status);
	if (ret)
		return ret;
	/* Trusty consumes an address failure before authenticating a read.
	 * Require agreement with region zero. The reader checks the exact
	 * result code, address, count, nonce and empty data before commit.
	 */
	if (!!frames->result != ctx->expect_miss)
		return -EPROTO;
	return bytes;
}

static const struct shiba_rpmb_transport transport = {
	.claim = claim,
	.commit = commit,
	.close = release_owner,
	.test_ready = test_ready,
	.send = send_query,
	.receive = receive_reply,
};

struct shiba_ufs_rpmb *shiba_ufs_rpmb_open(struct ufs_hba *hba)
{
	unsigned int units = hba->dev_info.rpmb_region_size[0];
	struct shiba_ufs_rpmb *ctx;
	int ret;

	if (!shiba_ufs_data_guard_active() || !shiba_ufs_controller_matches(hba->dev) ||
	    hba->mcq_enabled || (hba->quirks & UFSHCD_QUIRK_PRDT_BYTE_GRAN) ||
	    hba->dev_info.b_advanced_rpmb_en || !units || units > 128)
		return ERR_PTR(-ENODEV);

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return ERR_PTR(-ENOMEM);
	ctx->hba = hba;
	ctx->capacity = units * 512; /* 128 KiB per unit, 256 payload bytes per block */
	ctx->sdev = scsi_device_lookup(hba->host, 0, 0, SHIBA_RPMB_LUN);
	if (!ctx->sdev) {
		kfree_sensitive(ctx);
		return ERR_PTR(-ENODEV);
	}
	shiba_rpmb_port_init(&ctx->port, &transport, ctx, SHIBA_RPMB_TRUSTY_AUTHENTICATES);
	ret = shiba_rpmb_claim(&ctx->port, &ctx->reader);
	if (ret) {
		scsi_device_put(ctx->sdev);
		kfree_sensitive(ctx);
		return ERR_PTR(ret);
	}
	return ctx;
}

unsigned int shiba_ufs_rpmb_capacity(const struct shiba_ufs_rpmb *ctx)
{
	return ctx->capacity;
}

ssize_t shiba_ufs_rpmb_read(struct shiba_ufs_rpmb *ctx,
			    const struct shiba_rpmb_query *query, struct shiba_rpmb_reply *reply)
{
	return shiba_rpmb_read(&ctx->reader, query, reply);
}

void shiba_ufs_rpmb_close(struct shiba_ufs_rpmb *ctx)
{
	shiba_rpmb_shutdown(&ctx->port);
	scsi_device_put(ctx->sdev);
	kfree_sensitive(ctx);
}
