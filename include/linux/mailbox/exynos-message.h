/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Exynos mailbox message.
 *
 * Copyright 2024 Linaro Ltd.
 */

#ifndef _LINUX_EXYNOS_MESSAGE_H_
#define _LINUX_EXYNOS_MESSAGE_H_

#define EXYNOS_MBOX_CHAN_TYPE_DOORBELL		0
#define EXYNOS_MBOX_CHAN_TYPE_DATA		1

struct exynos_mbox_msg {
	unsigned int chan_id;
	unsigned int chan_type;
	/*
	 * Synchronous provider result: initialize to -EINPROGRESS before sending.
	 * send_data consumes the request even on terminal error and sets 0 or
	 * -errno here. This reports doorbell submission, not firmware completion.
	 */
	int result;
};

enum exynos_mbox_rx_phase {
	EXYNOS_MBOX_RX_PENDING,
	EXYNOS_MBOX_RX_RESCAN,
	EXYNOS_MBOX_RX_FAULT,
};

/*
 * Aggregate RX notification; callbacks retain no pointer to this stack object.
 * PENDING runs before W1C so a client can copy buffer payloads. RESCAN follows
 * W1C and a posted-write flush; the client must recheck/drain queue SRAM before
 * returning, covering arrivals between its first inspection and the clear.
 * Callbacks obey the mailbox API's atomic-context contract. Process copied RAM
 * later; do not defer the SRAM rescan or free the RX endpoint in its callback.
 * For PENDING and RESCAN, set client_result to zero only after successful
 * synchronous inspection/draining. It starts at -EINPROGRESS for each phase;
 * any nonzero value retires RX and blocks TX. PENDING failure prevents W1C;
 * RESCAN failure cannot undo the clear and stops subsequent traffic instead.
 * pending, phase and result are provider inputs; client edits are ignored.
 * FAULT carries a negative result and no pending bits; the instance is retired.
 * client_result is ignored for FAULT. No callback may reopen the instance.
 */
struct exynos_mbox_rx_msg {
	unsigned int pending;
	enum exynos_mbox_rx_phase phase;
	int result;
	int client_result;
};

#endif /* _LINUX_EXYNOS_MESSAGE_H_ */
