/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_RPMB_READ_H
#define SHIBA_RPMB_READ_H

#include <linux/atomic.h>
#include <linux/mutex.h>
#include <linux/rpmb.h>
#include <scsi/scsi_device.h>
#include <ufs/ufs.h>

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

struct shiba_rpmb_status {
	unsigned int tag;
	unsigned int ocs;
	/*
	 * Measure the changed prefix and total against the markers in the
	 * entire response slot. Leave the independent receipt count zero
	 * if unavailable. All four sizes exclude the separate frame I/O.
	 */
	size_t upiu_capacity;
	size_t changed_prefix;
	size_t changed_bytes;
	size_t received_upiu_bytes;
	struct utp_upiu_rsp rsp;
	int result;
	int resid;
};

/*
 * Synchronous transport. Claim the shared adapter once. Keep the
 * final IN completion pending until commit consumes it or close revokes it.
 * A reset must prevent further dispatch and commit. Callbacks run under
 * the port mutex, never retry and retain no caller buffers. test_ready
 * has no transfer buffer. Frame callbacks return bytes or negative errno.
 * Receive must leave uncopied bytes untouched, including the frame tails.
 */
struct shiba_rpmb_transport {
	bool (*claim)(void *ctx);
	bool (*commit)(void *ctx);
	void (*close)(void *ctx);
	int (*test_ready)(void *ctx, struct shiba_rpmb_status *status);
	ssize_t (*send)(void *ctx, const struct rpmb_frame *request,
			struct shiba_rpmb_status *status);
	ssize_t (*receive)(void *ctx, struct rpmb_frame *frames, size_t bytes,
			   struct shiba_rpmb_status *status);
};

enum shiba_rpmb_reply_policy {
	SHIBA_RPMB_COUNTED_ONLY,
	/*
	 * Read-only Trusty requests. Trusty must verify successful data
	 * and counters. The transport must independently constrain capacity
	 * misses. Never use this policy for an RPMB write.
	 */
	SHIBA_RPMB_TRUSTY_AUTHENTICATES,
};

/* One shared port per transport lifetime, including across client opens. */
struct shiba_rpmb_port {
	struct mutex lock;
	atomic_t phase;
	struct shiba_rpmb_reader *owner;
	const struct shiba_rpmb_transport *transport;
	void *ctx;
	enum shiba_rpmb_reply_policy policy;
};

struct shiba_rpmb_reader {
	struct shiba_rpmb_port *port;
};

void shiba_rpmb_port_init(struct shiba_rpmb_port *port,
			  const struct shiba_rpmb_transport *transport, void *ctx,
			  enum shiba_rpmb_reply_policy policy);
int shiba_rpmb_claim(struct shiba_rpmb_port *port, struct shiba_rpmb_reader *reader);
void shiba_rpmb_revoke(struct shiba_rpmb_port *port);
void shiba_rpmb_shutdown(struct shiba_rpmb_port *port);
ssize_t shiba_rpmb_read(struct shiba_rpmb_reader *reader,
			const struct shiba_rpmb_query *query, struct shiba_rpmb_reply *reply);

#endif
