/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_RPMB_READ_H
#define SHIBA_RPMB_READ_H

#include <linux/mutex.h>
#include <linux/rpmb.h>

/* Internal to the Shiba experiment. No userspace layout or raw frame input. */
struct shiba_rpmb_query {
	u16 operation;
	u16 address;
	u16 blocks;
	u8 nonce[16];
};

struct shiba_rpmb_reply {
	struct rpmb_frame frames[2];
};

/*
 * Synchronous memory fixture only. Return the transferred byte count or
 * a negative error. Neither callback may retain a pointer after return.
 */
struct shiba_rpmb_transport {
	ssize_t (*send)(void *ctx, const struct rpmb_frame *request);
	ssize_t (*receive)(void *ctx, struct rpmb_frame *frames, size_t bytes);
};

struct shiba_rpmb_reader {
	struct mutex lock;
	const struct shiba_rpmb_transport *transport;
	void *ctx;
	bool failed;
};

/* Initialize once per transport before publishing it to callers. */
void shiba_rpmb_reader_init(struct shiba_rpmb_reader *reader,
			    const struct shiba_rpmb_transport *transport, void *ctx);
ssize_t shiba_rpmb_read(struct shiba_rpmb_reader *reader,
			const struct shiba_rpmb_query *query, struct shiba_rpmb_reply *reply);

#endif
