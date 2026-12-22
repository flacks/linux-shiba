/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_RPMB_UFS_H
#define SHIBA_RPMB_UFS_H

/* Equality with the marker is indistinguishable from an unwritten byte. */
static inline u8 shiba_ready_marker(size_t offset)
{
	return 0x80 | ((offset * 37 + 1) % 0x7f);
}

bool shiba_ufs_rpmb_admit(struct ufs_hba *hba, struct scsi_cmnd *cmd, bool *owned);
bool shiba_ufs_rpmb_prepare(struct ufs_hba *hba, struct scsi_cmnd *cmd);
void shiba_ufs_rpmb_complete(struct ufs_hba *hba, struct scsi_cmnd *cmd, unsigned int ocs);
void shiba_ufs_rpmb_revoke(struct ufs_hba *hba);

#endif
