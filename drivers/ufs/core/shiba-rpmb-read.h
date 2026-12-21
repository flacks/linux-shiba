/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_RPMB_READ_H
#define SHIBA_RPMB_READ_H

#include <linux/atomic.h>
#include <linux/mutex.h>
#include <linux/rpmb.h>
#include <scsi/scsi_device.h>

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
	int result;
	unsigned int sense_len;
	u8 sense[SCSI_SENSE_BUFFERSIZE];
};

/*
 * Synchronous memory fixture only. Report the SCSI result and actual sense
 * length separately from the byte count or negative transport error. No
 * retries inside callbacks. No callback may retain a pointer. test_ready
 * has no transfer buffer and must fail on any nonzero residual.
 */
struct shiba_rpmb_transport {
	int (*test_ready)(void *ctx, struct shiba_rpmb_status *status);
	ssize_t (*send)(void *ctx, const struct rpmb_frame *request,
			struct shiba_rpmb_status *status);
	ssize_t (*receive)(void *ctx, struct rpmb_frame *frames, size_t bytes,
			   struct shiba_rpmb_status *status);
};

/* One shared port per transport lifetime, including across client opens. */
struct shiba_rpmb_port {
	struct mutex lock;
	atomic_t phase;
	struct shiba_rpmb_reader *owner;
	const struct shiba_rpmb_transport *transport;
	void *ctx;
};

struct shiba_rpmb_reader {
	struct shiba_rpmb_port *port;
};

void shiba_rpmb_port_init(struct shiba_rpmb_port *port,
			  const struct shiba_rpmb_transport *transport, void *ctx);
int shiba_rpmb_claim(struct shiba_rpmb_port *port, struct shiba_rpmb_reader *reader);
void shiba_rpmb_revoke(struct shiba_rpmb_port *port);
void shiba_rpmb_shutdown(struct shiba_rpmb_port *port);
ssize_t shiba_rpmb_read(struct shiba_rpmb_reader *reader,
			const struct shiba_rpmb_query *query, struct shiba_rpmb_reply *reply);

#endif
