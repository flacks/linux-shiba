/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_SAMSUNG_SHIBA_UFS_H
#define __LINUX_SOC_SAMSUNG_SHIBA_UFS_H

#include <linux/dma-direction.h>
#include <linux/kconfig.h>
#include <linux/of.h>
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

#endif
