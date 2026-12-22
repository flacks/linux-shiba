/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_RPMB_UFS_H
#define SHIBA_RPMB_UFS_H

struct shiba_ufs_rpmb;
struct shiba_rpmb_query;
struct shiba_rpmb_reply;

/* Equality with the marker is indistinguishable from an unwritten byte. */
static inline u8 shiba_ready_marker(size_t offset)
{
	return 0x80 | ((offset * 37 + 1) % 0x7f);
}

/* The caller holds the host alive and stops new reads before close. */
struct shiba_ufs_rpmb *shiba_ufs_rpmb_open(struct ufs_hba *hba);
ssize_t shiba_ufs_rpmb_read(struct shiba_ufs_rpmb *ctx,
			    const struct shiba_rpmb_query *query, struct shiba_rpmb_reply *reply);
void shiba_ufs_rpmb_close(struct shiba_ufs_rpmb *ctx);

bool shiba_ufs_rpmb_admit(struct ufs_hba *hba, struct scsi_cmnd *cmd, bool *owned);
bool shiba_ufs_rpmb_prepare(struct ufs_hba *hba, struct scsi_cmnd *cmd);
void shiba_ufs_rpmb_complete(struct ufs_hba *hba, struct scsi_cmnd *cmd, unsigned int ocs);
void shiba_ufs_rpmb_revoke(struct ufs_hba *hba);

#endif
