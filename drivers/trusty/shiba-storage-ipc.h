/* SPDX-License-Identifier: GPL-2.0-only */
/* Called with the endpoint state locked. Trusty's handle_tx_msg() can
 * send ordinary data with src == 0. Always check the connected destination.
 */
static bool shiba_storage_from_peer(const struct tipc_msg_hdr *hdr,
				    struct tipc_msg_buf *mb, u32 local, u32 remote)
{
	return local && remote && mb->rpos == sizeof(*hdr) &&
	       mb->wpos >= mb->rpos && mb->wpos <= mb->buf_sz &&
	       hdr->dst == local && (!hdr->src || hdr->src == remote) &&
	       !hdr->shm_cnt && !hdr->flags && !hdr->reserved &&
	       hdr->len == mb_avail_data(mb);
}
