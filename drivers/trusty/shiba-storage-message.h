/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SHIBA_STORAGE_MESSAGE_H
#define _SHIBA_STORAGE_MESSAGE_H

#include <linux/string.h>
#include <linux/unaligned.h>
#include <ufs/shiba-rpmb.h>

/* Trusty storage IPC uses little endian headers around big endian frames. */
enum shiba_storage_kind {
	SHIBA_INVALID_MSG,
	SHIBA_FILE_OPEN,
	SHIBA_OTHER_CMD,
	SHIBA_RELIABLE,
	SHIBA_FLAGGED,
	SHIBA_OTHER_FRAME,
	SHIBA_COUNTER,
	SHIBA_SINGLE,
	SHIBA_LAST,
	SHIBA_PAIR,
};

static inline const char *shiba_storage_label(enum shiba_storage_kind kind)
{
	static const char *const kinds[] = {
		[SHIBA_INVALID_MSG] = "invalid",
		[SHIBA_FILE_OPEN] = "file-open",
		[SHIBA_OTHER_CMD] = "other",
		[SHIBA_RELIABLE] = "reliable",
		[SHIBA_FLAGGED] = "flagged",
		[SHIBA_OTHER_FRAME] = "other-frame",
		[SHIBA_COUNTER] = "counter",
		[SHIBA_SINGLE] = "read-single",
		[SHIBA_LAST] = "read-last",
		[SHIBA_PAIR] = "read-pair",
	};

	return kinds[kind];
}

enum {
	SHIBA_STORAGE_HEADER = 24,
	SHIBA_STORAGE_TRANSFER = 16,
	SHIBA_STORAGE_FRAME = 512,
};

/* Only populate a query for a complete canonical read. The diagnostic
 * passes NULL, so it never takes a copy of the request nonce.
 */
static inline enum shiba_storage_kind
shiba_storage_decode(const u8 *msg, size_t len, struct shiba_rpmb_query *query)
{
	const size_t start = SHIBA_STORAGE_HEADER + SHIBA_STORAGE_TRANSFER;
	enum shiba_storage_kind kind;
	const u8 *frame;
	u32 cmd, reply;
	u16 address, count, op;

	if (len < SHIBA_STORAGE_HEADER || get_unaligned_le32(msg + 12) != len ||
	    get_unaligned_le32(msg + 16) || get_unaligned_le32(msg + 20))
		return SHIBA_INVALID_MSG;
	cmd = get_unaligned_le32(msg);
	if (cmd & 1)
		return SHIBA_INVALID_MSG;
	if (cmd == 4)
		return SHIBA_FILE_OPEN;
	if (cmd != 16)
		return SHIBA_OTHER_CMD;
	if (get_unaligned_le32(msg + 8))
		return SHIBA_FLAGGED;
	if (len < start)
		return SHIBA_INVALID_MSG;
	if (get_unaligned_le32(msg + 24))
		return SHIBA_RELIABLE;
	if (len != start + SHIBA_STORAGE_FRAME ||
	    get_unaligned_le32(msg + 28) != SHIBA_STORAGE_FRAME ||
	    get_unaligned_le32(msg + 36))
		return SHIBA_INVALID_MSG;

	reply = get_unaligned_le32(msg + 32);
	frame = msg + start;
	address = get_unaligned_be16(frame + 504);
	count = get_unaligned_be16(frame + 506);
	op = get_unaligned_be16(frame + 510);
	if (op != RPMB_GET_WRITE_COUNTER && op != RPMB_READ_DATA)
		return SHIBA_OTHER_FRAME;
	if (memchr_inv(frame, 0, 484) || get_unaligned_be32(frame + 500) ||
	    get_unaligned_be16(frame + 508))
		return SHIBA_INVALID_MSG;
	if (op == RPMB_GET_WRITE_COUNTER) {
		if (address || count || reply != SHIBA_STORAGE_FRAME)
			return SHIBA_INVALID_MSG;
		kind = SHIBA_COUNTER;
	} else if (count == 1 && reply == SHIBA_STORAGE_FRAME) {
		kind = address == U16_MAX ? SHIBA_LAST : SHIBA_SINGLE;
	} else if (count == 2 && address < U16_MAX && reply == 2 * SHIBA_STORAGE_FRAME) {
		kind = SHIBA_PAIR;
	} else {
		return SHIBA_INVALID_MSG;
	}

	if (query) {
		query->operation = op;
		query->address = address;
		query->blocks = count;
		memcpy(query->nonce, frame + 484, sizeof(query->nonce));
	}
	return kind;
}

#endif
