/* SPDX-License-Identifier: GPL-2.0-only */
/* Restricted AES-GCM interface. All offsets are CBOR wire bytes. */
#ifndef SHIBA_KEYMINT_TEST_H
#define SHIBA_KEYMINT_TEST_H

#define KM_TEST_MAX 1152
#ifdef CONFIG_SHIBA_DEVELOPMENT_UNLOCK
#define KM_APP "\x82\x3a\x6f\xff\xfd\xa6\x53" "shiba-devel-root-v1"
#else
#define KM_APP "\x82\x3a\x6f\xff\xfd\xa6\x53" "shiba-disposable-v1"
#endif
#define KM_GCM "\x82\x1a\x20\x00\x00\x04\x18\x20"
#define KM_NO_PAD "\x82\x1a\x20\x00\x00\x06\x01"
#define KM_MAC "\x82\x1a\x30\x00\x03\xeb\x18\x80"
#define KM_NONCE "\x82\x3a\x6f\xff\xfc\x16\x4c"
#define KM_TEXT "Shiba AES-GCM disposable test v1"

struct shiba_km_test {
	u8 handle[9];
	u8 len;
	bool encrypt;
#ifdef CONFIG_SHIBA_STORAGE_FOLLOW_TEST
	u8 step;
#endif
};

/* Match a complete fixed segment and advance only on success. */
static bool km_match(const u8 **p, const u8 *end, const char *bytes, size_t n)
{
	if ((size_t)(end - *p) < n || memcmp(*p, bytes, n))
		return false;
	*p += n;
	return true;
}

#define KM_MATCH(bytes) km_match(&p, end, bytes, sizeof(bytes) - 1)

static size_t km_int_len(const u8 *p, const u8 *end)
{
	unsigned int ai;
	size_t n;

	if (p == end || *p >= 0x3c)
		return 0;
	ai = *p & 31;
	if (ai > 27)
		return 0;
	n = ai < 24 ? 1 : 1 + (1U << (ai - 24));
	return n <= (size_t)(end - p) ? n : 0;
}

/* A finish can use only an operation handle returned on this channel.
 * Record the signed CBOR integer verbatim. Caller holds dn->lock.
 */
static void km_test_reply(struct shiba_km_test *test, const u8 *p, size_t size)
{
	const u8 *end = p + size;
	size_t n;

	test->len = 0;
	if (!KM_MATCH("\x00\x82\x00\x81\x82\x18\x1a\x81\x83"))
		return;
	n = km_int_len(p, end); /* challenge */
	if (!n)
		return;
	p += n;
	if (KM_MATCH("\x81" KM_NONCE)) {
		if (end - p < 12)
			return;
		p += 12;
		test->encrypt = true;
	} else if (KM_MATCH("\x80")) {
		test->encrypt = false;
	} else {
		return;
	}
	n = km_int_len(p, end);
	if (n && n == (size_t)(end - p)) {
		memcpy(test->handle, p, n);
		test->len = n;
	}
}

static bool km_test_begin(const u8 *p, const u8 *end)
{
	bool encrypt;
	size_t blob;

	if (!KM_MATCH("\x82\x18\x1a\x84") || p == end || *p > 1)
		return false;
	encrypt = *p++ == 0;
	if (KM_MATCH("\x58") && p < end) {
		blob = *p++;
		if (blob < 24)
			return false;
	} else if (KM_MATCH("\x59") && end - p >= 2) {
		blob = (p[0] << 8) | p[1];
		p += 2;
		if (blob < 256 || blob > 1024)
			return false;
	} else {
		return false;
	}
	if ((size_t)(end - p) < blob)
		return false;
	p += blob;
	if (encrypt)
		return KM_MATCH("\x84" KM_GCM KM_NO_PAD KM_MAC KM_APP "\x80") &&
		       p == end;
	if (!KM_MATCH("\x85" KM_GCM KM_NO_PAD KM_MAC KM_APP KM_NONCE) ||
	    end - p != 13)
		return false;
	return p[12] == 0x80; /* nonce and absent auth token */
}

static bool km_test_packet(struct shiba_km_test *test, const u8 *p, size_t size,
			   bool disposable_input)
{
	const u8 *end = p + size;

	/* GenerateKey, AES-256, encrypt/decrypt, GCM, 128-bit minimum
	 * tag, no padding, no authentication, application ID, no attestation.
	 */
	if (KM_MATCH("\x82\x13\x82\x89"
		     "\x82\x1a\x20\x00\x00\x01\x00"
		     "\x82\x1a\x20\x00\x00\x01\x01"
		     "\x82\x1a\x10\x00\x00\x02\x18\x20"
		     "\x82\x1a\x30\x00\x00\x03\x19\x01\x00"
		     KM_GCM KM_NO_PAD
		     "\x82\x1a\x30\x00\x00\x08\x18\x80"
		     "\x82\x1a\x70\x00\x01\xf7\xf5"
		     KM_APP "\x80"))
		return p == end;
	if (km_test_begin(p, end))
		return true;
	if (!test->len || !KM_MATCH("\x82\x18\x33\x86") ||
	    end - p < test->len || memcmp(p, test->handle, test->len))
		return false;
	p += test->len;
	if (test->encrypt) {
		if (!KM_MATCH("\x81\x58\x20") || end - p < 32)
			return false;
		if (!disposable_input && memcmp(p, KM_TEXT, 32))
			return false;
		p += 32;
	} else {
		if (!KM_MATCH("\x81\x58\x30") || end - p < 48)
			return false;
		p += 48;
	}
	if (!KM_MATCH("\x80\x80\x80\x80") || p != end)
		return false;
	test->len = 0;
	return true;
}

static inline bool km_test_allow(struct shiba_km_test *test, const u8 *p, size_t size)
{
	return km_test_packet(test, p, size, false);
}

#undef KM_MATCH
#endif
