/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _UFS_SHIBA_RPMB_H
#define _UFS_SHIBA_RPMB_H

#include <linux/rpmb.h>

struct ufs_hba;
struct shiba_ufs_rpmb;

/* Internal to the Shiba experiment. No userspace layout or raw frame input. */
struct shiba_rpmb_query {
	u16 operation;
	u16 address;
	u16 blocks;
	u8 nonce[16];
};

struct shiba_rpmb_reply {
	struct rpmb_frame frames[2];
};

/* The caller holds the host alive and stops new reads before close. */
struct shiba_ufs_rpmb *shiba_ufs_rpmb_open(struct ufs_hba *hba);
unsigned int shiba_ufs_rpmb_capacity(const struct shiba_ufs_rpmb *ctx);
ssize_t shiba_ufs_rpmb_read(struct shiba_ufs_rpmb *ctx,
			    const struct shiba_rpmb_query *query, struct shiba_rpmb_reply *reply);
void shiba_ufs_rpmb_close(struct shiba_ufs_rpmb *ctx);

#ifdef CONFIG_SHIBA_STORAGE_FIRST_TEST
const char *shiba_storage_trial(struct shiba_ufs_rpmb *ctx);
#endif
#ifdef CONFIG_SHIBA_STORAGE_READY_TEST
const char *shiba_storage_ready_phase(void);
#endif
#ifdef CONFIG_SHIBA_STORAGE_GENERATE_TEST
bool shiba_storage_generate_claim(const u8 *data, size_t len);
#endif

#endif
