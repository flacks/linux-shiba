/* SPDX-License-Identifier: GPL-2.0-only */
/* Included after the one-shot storage client. The caller holds dn->lock.
 * One channel per boot can create the disposable sample or reopen it.
 * Advance before TX allocation, including when that allocation fails.
 */
static bool shiba_storage_crypt_allow(struct shiba_km_test *test, const u8 *data, size_t len)
{
	enum { START, ENC_BEGIN, ENC_FINISH, DEC_BEGIN, DEC_FINISH,
	       TAG_BEGIN, TAG_FINISH, DONE };
	bool allowed = false;
	u8 step = test->step;

	if (step == START && shiba_storage_generate_claim(data, len)) {
		test->step = ENC_BEGIN;
		return true;
	}
	mutex_lock(&first_lock);
	if (!first.ready_sent || first.phase != FIRST_FOLLOWUP ||
	    first.keymint_claimed != (step != START))
		goto out;

	/* Reopening omits generation and encryption. Both paths end with
	 * decryption followed by the client's changed-tag control.
	 */
	if (step == START)
		step = DEC_BEGIN;
	switch (step) {
	case ENC_BEGIN:
	case DEC_BEGIN:
	case TAG_BEGIN:
		if (len < 5 || data[4] != (step != ENC_BEGIN) ||
		    !km_test_begin(data, data + len))
			goto out;
		test->len = 0;
		break;
	case ENC_FINISH:
	case DEC_FINISH:
	case TAG_FINISH:
		if (len < 4 || memcmp(data, "\x82\x18\x33\x86", 4) ||
		    test->encrypt != (step == ENC_FINISH) ||
		    !km_test_packet(test, data, len, step == ENC_FINISH))
			goto out;
		break;
	default:
		goto out;
	}
	first.keymint_claimed = true;
	test->step = step + 1;
	allowed = true;
out:
	mutex_unlock(&first_lock);
	return allowed;
}
