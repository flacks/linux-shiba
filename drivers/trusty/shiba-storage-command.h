/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SHIBA_STORAGE_COMMAND_H
#define _SHIBA_STORAGE_COMMAND_H

#include "shiba-storage-message.h"

struct shiba_command_info {
	const char *name;
	unsigned int bytes;
	unsigned int flags;
};

/* Name a protocol command, not its payload. Unknown bits/commands stay opaque. */
static inline void shiba_command_decode(const u8 *msg, size_t len,
					struct shiba_command_info *info)
{
	static const char *const names[] = {
		[1] = "file-delete", [2] = "file-open", [3] = "file-close",
		[4] = "file-read", [5] = "file-write", [6] = "file-get-size",
		[7] = "file-set-size", [8] = "rpmb", [9] = "end-transaction",
		[10] = "file-move", [11] = "file-list", [12] = "file-get-max-size",
		[13] = "checkpointing-state", [15] = "ready-for-clients",
	};
	u32 command, flags;

	*info = (struct shiba_command_info){ .name = "invalid" };
	if (len < SHIBA_STORAGE_HEADER || len > U16_MAX ||
	    get_unaligned_le32(msg + 12) != len ||
	    get_unaligned_le32(msg + 16) || get_unaligned_le32(msg + 20))
		return;
	command = get_unaligned_le32(msg);
	if (command & 1)
		return;
	command >>= 1;
	info->name = command < sizeof(names) / sizeof(names[0]) && names[command] ?
		names[command] : "other";
	info->bytes = len;
	flags = get_unaligned_le32(msg + 8);
	info->flags = flags & ~0x7fu ? 128 : flags;
}
static inline bool shiba_command_ready(const u8 *msg, size_t len)
{
	struct shiba_command_info info;

	shiba_command_decode(msg, len, &info);
	return info.bytes == SHIBA_STORAGE_HEADER && !info.flags &&
		!strcmp(info.name, "ready-for-clients");
}
#endif
