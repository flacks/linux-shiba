// SPDX-License-Identifier: GPL-2.0-only
/* Read-only Trusty storage messages. No file, IPC or device registration. */
#include <linux/build_bug.h>
#include <linux/stddef.h>
#include "shiba-storage.h"
#include "shiba-storage-message.h"

enum {
	STORAGE_OK = 0,
	STORAGE_IO = 1,
	STORAGE_INVALID = 2,
	STORAGE_DENIED = 4,
	STORAGE_ABSENT = 5,
};

static_assert(offsetof(struct shiba_storage_reply, payload) == SHIBA_STORAGE_HEADER);
static_assert(sizeof(struct rpmb_frame) == SHIBA_STORAGE_FRAME);
static_assert(sizeof(struct shiba_storage_reply) == SHIBA_STORAGE_HEADER + 2 * SHIBA_STORAGE_FRAME);

/* Match only the reference client's early create-if-missing opens. */
static u32 absent_file(const u8 *body, size_t len)
{
	if (len < sizeof(u32))
		return STORAGE_INVALID;
	if (get_unaligned_le32(body) != 1)
		return STORAGE_DENIED;
	body += sizeof(u32);
	len -= sizeof(u32);
	if ((len == 1 && body[0] == '0') ||
	    (len == sizeof("alternate/0") - 1 && !memcmp(body, "alternate/0", len)) ||
	    (len == sizeof("persist/0") - 1 && !memcmp(body, "persist/0", len)))
		return STORAGE_ABSENT;
	return STORAGE_DENIED;
}

size_t shiba_storage_exchange(struct shiba_ufs_rpmb *ctx, const u8 *msg,
			      size_t len, struct shiba_storage_reply *reply)
{
	struct shiba_rpmb_query query = {};
	size_t bytes = SHIBA_STORAGE_HEADER;
	enum shiba_storage_kind kind;
	u32 result, expected;

	if (!reply)
		return 0;
	memset(reply, 0, sizeof(*reply));
	if (!ctx || !msg || len < SHIBA_STORAGE_HEADER)
		return 0;
	reply->cmd = cpu_to_le32(get_unaligned_le32(msg) | 1);
	reply->op_id = cpu_to_le32(get_unaligned_le32(msg + 4));
	kind = shiba_storage_decode(msg, len, &query);
	switch (kind) {
	case SHIBA_INVALID_MSG:
		result = STORAGE_INVALID;
		break;
	case SHIBA_FILE_OPEN:
		result = get_unaligned_le32(msg + 8) ? STORAGE_DENIED :
			 absent_file(msg + SHIBA_STORAGE_HEADER, len - SHIBA_STORAGE_HEADER);
		break;
	case SHIBA_COUNTER:
	case SHIBA_SINGLE:
	case SHIBA_LAST:
	case SHIBA_PAIR:
		/* Only a one-block discovery probe may miss the device. */
		if (kind == SHIBA_PAIR &&
		    query.address + 2u > shiba_ufs_rpmb_capacity(ctx)) {
			result = STORAGE_INVALID;
			break;
		}
		expected = kind == SHIBA_PAIR ? 2 * SHIBA_STORAGE_FRAME : SHIBA_STORAGE_FRAME;
		if (shiba_ufs_rpmb_read(ctx, &query, &reply->payload) != expected) {
			memzero_explicit(&reply->payload, sizeof(reply->payload));
			result = STORAGE_IO;
			break;
		}
		result = STORAGE_OK;
		bytes += expected;
		break;
	default:
		result = STORAGE_DENIED;
		break;
	}
	memzero_explicit(&query, sizeof(query));
	reply->size = cpu_to_le32(bytes);
	reply->result = cpu_to_le32(result);
	return bytes;
}
