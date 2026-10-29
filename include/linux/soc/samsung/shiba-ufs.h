/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_SAMSUNG_SHIBA_UFS_H
#define __LINUX_SOC_SAMSUNG_SHIBA_UFS_H

#include <linux/dma-direction.h>
#include <linux/kconfig.h>
#include <linux/of.h>
#include <linux/types.h>
#include <scsi/scsi_proto.h>

/* Temporary first-probe policy, also reapplied when sd revalidates a disk. */
static inline bool shiba_ufs_read_only_active(void)
{
	return IS_ENABLED(CONFIG_SHIBA_UFS_READ_ONLY) &&
	       of_machine_is_compatible("google,ZUMA SHIBA");
}

/*
 * A disk's software RO flag can be cleared and SG_IO bypasses that flag.
 * Deny every unlisted SCSI command before DMA, including data-less flush,
 * erase, discard and security commands. UFS query/device-init operations
 * are separate: this protects LBA contents, not all device state.
 */
static inline bool shiba_ufs_scsi_read_allowed(const unsigned char *cdb,
					    unsigned int length, int direction)
{
	if (length < 6)
		return false;
	if (direction == DMA_NONE) {
		if (cdb[0] == TEST_UNIT_READY)
			return length == 6;
		/* UFS active/sleep/powerdown; no eject or other command bits. */
		return cdb[0] == START_STOP && length == 6 &&
		       !cdb[1] && !cdb[2] && !cdb[3] && !cdb[5] &&
		       (cdb[4] == 0x10 || cdb[4] == 0x20 || cdb[4] == 0x30);
	}
	if (direction != DMA_FROM_DEVICE)
		return false;
	switch (cdb[0]) {
	case REQUEST_SENSE:
	case READ_6:
	case INQUIRY:
	case MODE_SENSE:
		return length == 6;
	case READ_CAPACITY:
	case READ_10:
	case MODE_SENSE_10:
		return length == 10;
	case REPORT_LUNS:
	case READ_12:
		return length == 12;
	case READ_16:
		return length == 16;
	case SERVICE_ACTION_IN_16:
		return length == 16 && cdb[1] == SAI_READ_CAPACITY_16;
	default:
		return false;
	}
}


/*
 * Optional raw-SCSI experiment on the backed-up first 64 KiB of boot_a.
 * Normal sd disks stay RO. This protocol requires one exclusive producer
 * with at most one outstanding synchronous SG_IO command: only completion
 * of an ioctl, not a host timeout, permits the next phase. Phase inference
 * does not distinguish concurrent producers or inspect the data payload.
 *
 * Charge every admission conservatively, including later HOST_BUSY or
 * redispatch. Separate write/flush buckets retain second-phase capacity
 * after exhausting the first. The owning caller keeps this state for the
 * whole kernel lifetime, including controller reset/unbind/reprobe.
 */
enum shiba_ufs_prefix_phase {
	SHIBA_UFS_PREFIX_PATTERN,
	SHIBA_UFS_PREFIX_RESTORE,
	SHIBA_UFS_PREFIX_CLOSED,
};

struct shiba_ufs_prefix_state {
	unsigned int phase;
	unsigned int writes[2];
	unsigned int flushes[2];
};

static inline bool shiba_ufs_prefix_command_allowed(
		struct shiba_ufs_prefix_state *state, const unsigned char *cdb,
		unsigned int length, int direction, u64 lun,
		unsigned int logical_block_size, unsigned int payload_bytes,
		bool controller_matches)
{
	unsigned int i, count, bucket;
	u64 lba = 0;

	if (!IS_ENABLED(CONFIG_SHIBA_UFS_PREFIX_WRITE_TEST) ||
	    !controller_matches || lun || logical_block_size != 4096 ||
	    state->phase > SHIBA_UFS_PREFIX_CLOSED)
		return false;

	if (length == 16 && cdb[0] == WRITE_16) {
		if (direction != DMA_TO_DEVICE || payload_bytes != 65536 ||
		    cdb[1] || cdb[14] || cdb[15] ||
		    state->phase == SHIBA_UFS_PREFIX_CLOSED)
			return false;
		for (i = 2; i < 10; i++)
			lba = (lba << 8) | cdb[i];
		count = ((unsigned int)cdb[10] << 24) |
			((unsigned int)cdb[11] << 16) |
			((unsigned int)cdb[12] << 8) | cdb[13];
		/* start512 1227824 * 512 / 4096; exactly 16 native blocks. */
		if (lba != 153478 || count != 16 ||
		    state->writes[state->phase] >= 4)
			return false;
		state->writes[state->phase]++;
		return true;
	}

	if (length != 10 || cdb[0] != SYNCHRONIZE_CACHE ||
	    direction != DMA_NONE || payload_bytes || !state->writes[0])
		return false;
	/* IMMED, LBA, range, group and control all zero: whole-LUN flush. */
	for (i = 1; i < 10; i++)
		if (cdb[i])
			return false;
	bucket = state->writes[1] ? 1 : 0;
	if ((!bucket && state->phase == SHIBA_UFS_PREFIX_CLOSED) ||
	    state->flushes[bucket] >= 4)
		return false;
	state->flushes[bucket]++;
	state->phase = bucket ? SHIBA_UFS_PREFIX_CLOSED : SHIBA_UFS_PREFIX_RESTORE;
	return true;
}

#endif
