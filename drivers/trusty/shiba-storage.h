/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SHIBA_STORAGE_H
#define _SHIBA_STORAGE_H

#include <ufs/shiba-rpmb.h>

struct shiba_storage_reply {
	__le32 cmd, op_id, flags, size, result, reserved;
	struct shiba_rpmb_reply payload;
};

/*
 * Process context only. The caller owns an immutable, private request
 * and separate reply storage for one connected Trusty session. Send
 * only the returned prefix to that channel and wipe the reply after use.
 * Zero means drop the packet without replying.
 */
size_t shiba_storage_exchange(struct shiba_ufs_rpmb *ctx, const u8 *msg,
			      size_t len, struct shiba_storage_reply *reply);
#endif
