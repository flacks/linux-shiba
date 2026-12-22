/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SHIBA_STORAGE_OPEN_H
#define _SHIBA_STORAGE_OPEN_H

#include "shiba-storage-message.h"

enum {
	SHIBA_OPEN_CREATE = 1,
	SHIBA_OPEN_EXCLUSIVE = 2,
	SHIBA_OPEN_TRUNCATE = 4,
	SHIBA_OPEN_MASK = 7,
	SHIBA_OPEN_MSG_MASK = 0x7f,
	SHIBA_OPEN_MSG_OTHER = 0x80,
	SHIBA_OPEN_DATA_SIZE = SHIBA_STORAGE_HEADER + sizeof(u32) + 1,
	SHIBA_OPEN_ALTERNATE_SIZE = SHIBA_STORAGE_HEADER + sizeof(u32) + sizeof("alternate/0") - 1,
	SHIBA_OPEN_NOT_FOUND = 5,
};

/* Only the exact observed request is eligible for the missing-file trial. */
static inline bool shiba_open_data_create(const u8 *msg, size_t len)
{
	return len == SHIBA_OPEN_DATA_SIZE &&
		shiba_storage_decode(msg, len, NULL) == SHIBA_FILE_OPEN &&
		!get_unaligned_le32(msg + 8) &&
		get_unaligned_le32(msg + SHIBA_STORAGE_HEADER) == SHIBA_OPEN_CREATE &&
		msg[SHIBA_OPEN_DATA_SIZE - 1] == '0';
}

static inline bool shiba_open_alternate_create(const u8 *msg, size_t len)
{
	return len == SHIBA_OPEN_ALTERNATE_SIZE &&
		shiba_storage_decode(msg, len, NULL) == SHIBA_FILE_OPEN &&
		!get_unaligned_le32(msg + 8) &&
		get_unaligned_le32(msg + SHIBA_STORAGE_HEADER) == SHIBA_OPEN_CREATE &&
		!memcmp(msg + SHIBA_STORAGE_HEADER + sizeof(u32), "alternate/0", sizeof("alternate/0") - 1);
}

struct shiba_open_info {
	const char *file;
	const char *mode;
	unsigned int message_flags;
};

/* Classify public protocol names and flags; retain no request bytes. */
static inline void shiba_open_decode(const u8 *msg, size_t len,
				     struct shiba_open_info *info)
{
	static const char *const modes[] = {
		"existing", "create", "exclusive", "create-exclusive",
		"truncate", "create-truncate", "exclusive-truncate",
		"create-exclusive-truncate",
	};
	const u8 *name;
	u32 flags;

	*info = (struct shiba_open_info){ .file = "invalid", .mode = "invalid" };
	if (shiba_storage_decode(msg, len, NULL) != SHIBA_FILE_OPEN)
		return;
	flags = get_unaligned_le32(msg + 8);
	info->message_flags = flags & ~SHIBA_OPEN_MSG_MASK ? SHIBA_OPEN_MSG_OTHER : flags;
	if (len <= SHIBA_STORAGE_HEADER + sizeof(u32))
		return;
	flags = get_unaligned_le32(msg + SHIBA_STORAGE_HEADER);
	info->mode = flags & ~SHIBA_OPEN_MASK ? "other" : modes[flags];
	name = msg + SHIBA_STORAGE_HEADER + sizeof(u32);
	len -= SHIBA_STORAGE_HEADER + sizeof(u32);
	info->file = "other";
	if (len == 1 && name[0] == '0')
		info->file = "data";
	else if (len == sizeof("alternate/0") - 1 && !memcmp(name, "alternate/0", len))
		info->file = "alternate";
	else if (len == sizeof("persist/0") - 1 && !memcmp(name, "persist/0", len))
		info->file = "persist";
	else if (len == sizeof("persist/nsp") - 1 && !memcmp(name, "persist/nsp", len))
		info->file = "nsp";
}
#endif
