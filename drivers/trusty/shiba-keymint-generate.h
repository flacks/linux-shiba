/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_KEYMINT_GENERATE_H
#define SHIBA_KEYMINT_GENERATE_H

/* Both profiles use a 19-byte application ID. Admit only the selected one. */
static const u8 shiba_generate_request[] =
	"\x82\x13\x82\x89"
	"\x82\x1a\x20\x00\x00\x01\x00"
	"\x82\x1a\x20\x00\x00\x01\x01"
	"\x82\x1a\x10\x00\x00\x02\x18\x20"
	"\x82\x1a\x30\x00\x00\x03\x19\x01\x00"
	"\x82\x1a\x20\x00\x00\x04\x18\x20"
	"\x82\x1a\x20\x00\x00\x06\x01"
	"\x82\x1a\x30\x00\x00\x08\x18\x80"
	"\x82\x1a\x70\x00\x01\xf7\xf5"
	"\x82\x3a\x6f\xff\xfd\xa6\x53"
#ifdef CONFIG_SHIBA_DEVELOPMENT_UNLOCK
	"shiba-devel-root-v1"
#else
	"shiba-disposable-v1"
#endif
	"\x80";

static inline bool shiba_generate_matches(const u8 *data, size_t len)
{
	return len == sizeof(shiba_generate_request) - 1 &&
		!memcmp(data, shiba_generate_request, len);
}
#endif
