// SPDX-License-Identifier: GPL-2.0-only
/* One explicit confirmation of the tested Shiba B image from a USB boot. */
#include <crypto/sha2.h>
#include <linux/blk-mq.h>
#include <linux/blkdev.h>
#include <linux/capability.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/hex.h>
#include <linux/slab.h>
#include <linux/soc/samsung/shiba-ufs.h>
#include <linux/uuid.h>
#include <scsi/scsi_cmnd.h>
#include <scsi/scsi_device.h>
#include <scsi/scsi_host.h>

#include "sd.h"

/* LUN 3, partition 1, 512-byte sectors [48,64). Native blocks 6 and 7. */
#define SLOT_BLOCK	4096
#define SLOT_BYTES	(2 * SLOT_BLOCK)
#define SLOT_B_FLAGS	53
#define SLOT_SUCCESS	0x02

static const u8 slot_read[10] = { READ_10, 0, 0, 0, 0, 6, 0, 0, 2, 0 };
static const u8 slot_write[10] = { WRITE_10, 0, 0, 0, 0, 6, 0, 0, 1, 0 };
static const u8 slot_flush[10] = { SYNCHRONIZE_CACHE };
static DEFINE_MUTEX(slot_lock);
static struct scsi_cmnd *pending_write, *pending_flush;
static bool spent;

/*
 * Pixel gs-common bootctrl/aidl/DevInfo.h. Only accept the measured 3.19
 * layout. A must remain successful and inactive. B must be selected with
 * fastboot_ok set, as measured on USB boot. Preserve both fastboot_ok
 * bits. Never select a slot, reset a retry count or change A.
 */
static int slot_prepare(u8 *data)
{
	static const u8 header[] = { 'D', 'E', 'V', 'I', 3, 0, 19, 0 };

	if (memcmp(data, header, sizeof(header)) ||
	    (data[48] != 2 && data[48] != 3) || data[49] != 0x0a ||
	    !data[52] || data[52] > 3 || data[SLOT_B_FLAGS] != 0x0c)
		return -ESTALE;

	data[SLOT_B_FLAGS] |= SLOT_SUCCESS;
	return 0;
}

/* Called before DMA. Even an identical userspace CDB has a different cmd. */
bool shiba_slot_admit(struct scsi_cmnd *cmd)
{
	bool flush = READ_ONCE(pending_flush) == cmd;
	struct scsi_cmnd **pending = flush ? &pending_flush : &pending_write;

	if (READ_ONCE(*pending) != cmd)
		return false;
	if (cmd->device->lun != 3 || cmd->device->sector_size != SLOT_BLOCK ||
	    !shiba_ufs_controller_matches(cmd->device->host->dma_dev) ||
	    cmd->sc_data_direction != (flush ? DMA_NONE : DMA_TO_DEVICE) ||
	    scsi_bufflen(cmd) != (flush ? 0 : SLOT_BLOCK) ||
	    cmd->cmd_len != sizeof(slot_write) ||
	    memcmp(cmd->cmnd, flush ? slot_flush : slot_write, sizeof(slot_write)) ||
	    !blk_rq_is_passthrough(scsi_cmd_to_rq(cmd)))
		return false;

	/* Charge admission even on HOST_BUSY. Never allow a redispatch. */
	return cmpxchg(pending, cmd, NULL) == cmd;
}

static int slot_read_all(struct scsi_device *sdp, u8 *data)
{
	int resid = SLOT_BYTES;
	const struct scsi_exec_args args = { .resid = &resid };
	int err;

	err = scsi_execute_cmd(sdp, slot_read, REQ_OP_DRV_IN, data,
			       SLOT_BYTES, 10 * HZ, 0, &args);
	return err < 0 ? err : (err || resid ? -EIO : 0);
}

static int slot_issue(struct scsi_device *sdp, u8 *data)
{
	struct scsi_cmnd **pending = data ? &pending_write : &pending_flush;
	struct scsi_cmnd *cmd;
	struct request *rq;
	blk_status_t status;
	int err = 0;

	lockdep_assert_held(&slot_lock);
	rq = scsi_alloc_request(sdp->request_queue, REQ_OP_DRV_OUT, 0);
	if (IS_ERR(rq))
		return PTR_ERR(rq);
	if (data) {
		err = blk_rq_map_kern(rq, data, SLOT_BLOCK, GFP_NOIO);
		if (err)
			goto out;
	}

	cmd = blk_mq_rq_to_pdu(rq);
	cmd->cmd_len = sizeof(slot_write);
	memcpy(cmd->cmnd, data ? slot_write : slot_flush, sizeof(slot_write));
	cmd->allowed = 0;
	rq->timeout = 10 * HZ;
	rq->rq_flags |= RQF_QUIET;

	/* Keep the request allocated until the exception has been revoked. */
	spent = true;
	WRITE_ONCE(*pending, cmd);
	status = blk_execute_rq(rq, true);
	if (xchg(pending, NULL) || status || cmd->result || scsi_get_resid(cmd))
		err = -EIO;
out:
	blk_mq_free_request(rq);
	return err;
}

static int slot_transaction(struct scsi_device *sdp, const u8 *expected,
			    bool commit)
{
	u8 digest[SHA256_DIGEST_SIZE];
	u8 *before, *verify;
	int err;

	lockdep_assert_held(&slot_lock);
	if (spent)
		return -EALREADY;
	before = kzalloc(2 * SLOT_BYTES, GFP_KERNEL);
	if (!before)
		return -ENOMEM;
	verify = before + SLOT_BYTES;
	err = slot_read_all(sdp, before);
	if (err)
		goto out;
	sha256(before, SLOT_BYTES, digest);
	if (memcmp(digest, expected, sizeof(digest))) {
		err = -ESTALE;
		goto out;
	}
	err = slot_read_all(sdp, verify);
	if (err)
		goto out;
	if (memcmp(before, verify, SLOT_BYTES)) {
		err = -EIO;
		goto out;
	}
	err = slot_prepare(before);
	if (err || !commit)
		goto out;
	err = slot_issue(sdp, before);
	if (err)
		goto out;
	/* sd suppresses WCE on protected disks. Flush even if it reads zero. */
	err = slot_issue(sdp, NULL);
	if (err)
		goto out;
	err = slot_read_all(sdp, verify);
	if (!err && memcmp(before, verify, SLOT_BYTES))
		err = -EIO;
out:
	kfree_sensitive(before);
	return err;
}

static bool slot_partition(struct scsi_disk *sdkp, struct block_device *part)
{
	struct gendisk *disk = sdkp->disk;
	struct partition_meta_info *meta = part->bd_meta_info;

	return disk_live(disk) && get_disk_ro(disk) &&
	       sdkp->write_prot && !sdkp->cache_override &&
	       get_capacity(disk) == 8192 && part->bd_disk == disk &&
	       bdev_partno(part) == 1 && get_start_sect(part) == 48 &&
	       bdev_nr_sectors(part) == 16 && meta &&
	       !strcmp((const char *)meta->volname, "devinfo") &&
	       uuid_is_valid(meta->uuid);
}

static ssize_t shiba_slot_confirm_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct scsi_disk *sdkp = to_scsi_disk(dev);
	struct scsi_device *sdp = sdkp->device;
	u8 expected[SHA256_DIGEST_SIZE];
	struct file *file;
	bool commit;
	dev_t devt;
	int err;

	if (!capable(CAP_SYS_ADMIN))
		return -EACCES;
	if (!shiba_ufs_data_guard_active() || !shiba_ufs_root_write_enabled() ||
	    !shiba_ufs_controller_matches(sdp->host->dma_dev) ||
	    sdp->lun != 3 || sdp->sector_size != SLOT_BLOCK)
		return -ENODEV;
	if (count != 8 + 2 * sizeof(expected) + 1 || buf[count - 1] != '\n' ||
	    hex2bin(expected, buf + 8, sizeof(expected)))
		return -EINVAL;
	commit = !memcmp(buf, "apply-b ", 8);
	if (!commit && memcmp(buf, "check-b ", 8))
		return -EINVAL;

	devt = part_devt(sdkp->disk, 1);
	if (!devt)
		return -ENODEV;
	file = bdev_file_open_by_dev(devt, BLK_OPEN_READ, NULL, NULL);
	if (IS_ERR(file))
		return PTR_ERR(file);

	mutex_lock(&slot_lock);
	mutex_lock(&sdkp->disk->open_mutex);
	if (slot_partition(sdkp, file_bdev(file)))
		err = slot_transaction(sdp, expected, commit);
	else
		err = -ENODEV;
	mutex_unlock(&sdkp->disk->open_mutex);
	mutex_unlock(&slot_lock);
	fput(file);
	return err ? err : count;
}

struct device_attribute dev_attr_shiba_slot_confirm = __ATTR_WO(shiba_slot_confirm);
