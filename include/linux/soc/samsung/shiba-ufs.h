/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_SAMSUNG_SHIBA_UFS_H
#define __LINUX_SOC_SAMSUNG_SHIBA_UFS_H

#include <linux/device.h>
#include <linux/dma-direction.h>
#include <linux/kconfig.h>
#include <linux/of.h>
#include <linux/string.h>
#include <linux/types.h>
#include <scsi/scsi_proto.h>

/* Every RAM topology handoff has an explicit data policy, including sd scans. */
static inline bool shiba_ufs_data_guard_active(void)
{
	return IS_ENABLED(CONFIG_SHIBA_UFS_HANDOFF) &&
	       of_machine_is_compatible("google,ZUMA SHIBA");
}

/* Shared by sd's disk presentation and the pre-DMA transport filter. */
static inline bool shiba_ufs_controller_matches(const struct device *dev)
{
	return dev && of_device_is_compatible(dev->of_node, "google,zumapro-ufs") &&
	       !strcmp(of_node_full_name(dev->of_node),
		       "/shiba-ufs-handoff/ufs@13200000");
}

#ifdef CONFIG_SHIBA_UFS_FREEZER_TEST
int shiba_ufs_check_freeze(void);
#endif

#ifdef CONFIG_SHIBA_PHOSH_SCSI_TEST
struct scsi_device;
bool shiba_sd_pm_ready(struct scsi_device *sdev, bool suspended);
#endif

#if IS_ENABLED(CONFIG_SHIBA_UFS_ROOT_WRITE)
bool shiba_ufs_root_write_enabled(void);
#endif

struct scsi_cmnd;
#ifdef CONFIG_SHIBA_SLOT_CONFIRM
bool shiba_slot_admit(struct scsi_cmnd *cmd);
#else
static inline bool shiba_slot_admit(struct scsi_cmnd *cmd)
{
	return false;
}
#endif

#if IS_ENABLED(CONFIG_SHIBA_UFS_GPT_TEST)
bool shiba_ufs_gpt_write_enabled(void);
int shiba_ufs_gpt_set_write(bool enable);
#endif

/* Bounded original GPT experiment. */
static inline bool shiba_ufs_gpt_geometry_valid(u64 disk_sectors,
					      u64 userdata_start,
					      u64 userdata_sectors)
{
	return disk_sectors == 499490816ULL &&
	       userdata_start == 19599152ULL &&
	       userdata_sectors == 479891624ULL;
}

struct shiba_ufs_gpt_state {
	bool used;
	bool armed;
	unsigned int step;
	unsigned int writes[4];
	unsigned int flushes[4];
};

static inline bool shiba_ufs_gpt_arm_state(struct shiba_ufs_gpt_state *state)
{
	unsigned int i;

	if (!IS_ENABLED(CONFIG_SHIBA_UFS_GPT_TEST) || state->used || state->step)
		return false;
	for (i = 0; i < 4; i++)
		if (state->writes[i] || state->flushes[i])
			return false;
	state->used = true;
	state->armed = true;
	return true;
}

static inline void shiba_ufs_gpt_close_state(struct shiba_ufs_gpt_state *state)
{
	state->used = true;
	state->armed = false;
}

/*
 * Charge every admission, including HOST_BUSY and redispatch, before DMA.
 * A flush admission closes writes to that block, not its pending command.
 * The exclusive producer must wait for synchronous completion and verify
 * readbacks before submitting the next command. No payload authentication
 * or producer ownership is inferred from CDB order.
 */
static inline bool shiba_ufs_gpt_command_allowed(
		struct shiba_ufs_gpt_state *state, const unsigned char *cdb,
		unsigned int length, int direction, u64 lun,
		unsigned int logical_block_size, unsigned int payload_bytes,
		bool controller_matches, bool passthrough)
{
#if IS_ENABLED(CONFIG_SHIBA_UFS_GPT_PRIMARY_HEADER_PILOT)
	static const u64 blocks[] = { 1 };
#elif IS_ENABLED(CONFIG_SHIBA_UFS_GPT_HEADER_FIRST)
	static const u64 blocks[] = { 62436351, 1, 62436348, 3 };
#else
	static const u64 blocks[] = { 62436348, 62436351, 3, 1 };
#endif
	const unsigned int steps = sizeof(blocks) / sizeof(blocks[0]);
	unsigned int i, step = state->step;
	u64 lba = 0;

	if (!IS_ENABLED(CONFIG_SHIBA_UFS_GPT_TEST) || !state->used ||
	    !state->armed || step >= steps || !controller_matches || lun ||
	    logical_block_size != 4096 || !passthrough)
		return false;
	if (length == 16 && cdb[0] == WRITE_16) {
		if (direction != DMA_TO_DEVICE || payload_bytes != 4096 ||
		    cdb[1] || cdb[10] || cdb[11] || cdb[12] || cdb[13] != 1 ||
		    cdb[14] || cdb[15])
			return false;
		for (i = 2; i < 10; i++)
			lba = (lba << 8) | cdb[i];
		if (lba != blocks[step]) {
			if (step + 1 == steps || !state->flushes[step] ||
			    lba != blocks[step + 1])
				return false;
			step++;
		}
		if (state->flushes[step] || state->writes[step] >= 4)
			return false;
		state->step = step;
		state->writes[step]++;
		return true;
	}
	if (length != 10 || cdb[0] != SYNCHRONIZE_CACHE ||
	    direction != DMA_NONE || payload_bytes || !state->writes[step] ||
	    state->flushes[step] >= 4)
		return false;
	for (i = 1; i < 10; i++)
		if (cdb[i])
			return false;
	state->flushes[step]++;
	return true;
}
/* End original GPT experiment. */

/* Bounded repair GPT experiment. */
enum shiba_ufs_gpt_repair_role {
	SHIBA_UFS_GPT_REPAIR_NONE,
	SHIBA_UFS_GPT_REPAIR_PRIMARY,
	SHIBA_UFS_GPT_REPAIR_BACKUP,
};

struct shiba_ufs_gpt_repair_state {
	bool used;
	bool armed;
	enum shiba_ufs_gpt_repair_role role;
	unsigned int step;
	unsigned int writes[5];
	unsigned int flushes[5];
};

#if IS_ENABLED(CONFIG_SHIBA_UFS_GPT_REPAIR_TEST)
enum shiba_ufs_gpt_repair_role shiba_ufs_gpt_repair_get_role(void);
int shiba_ufs_gpt_repair_set_role(enum shiba_ufs_gpt_repair_role role);
#endif

static inline bool shiba_ufs_gpt_repair_profile_active(void)
{
	return IS_ENABLED(CONFIG_SHIBA_UFS_GPT_REPAIR_TEST) &&
		IS_ENABLED(CONFIG_SHIBA_UFS_READ_ONLY) &&
		IS_ENABLED(CONFIG_SHIBA_UFS_HANDOFF) &&
		IS_BUILTIN(CONFIG_SCSI_UFSHCD) &&
		!IS_ENABLED(CONFIG_SHIBA_UFS_GPT_TEST) &&
		!IS_ENABLED(CONFIG_SHIBA_UFS_PREFIX_WRITE_TEST) &&
		!IS_ENABLED(CONFIG_SHIBA_UFS_BLOCK_WRITE_TEST) &&
		!IS_ENABLED(CONFIG_SHIBA_UFS_FILESYSTEM_TEST) &&
		!IS_ENABLED(CONFIG_SHIBA_UFS_IMAGE_RESTORE_TEST) &&
		!IS_ENABLED(CONFIG_SHIBA_UFS_ROOT_WRITE);
}

static inline bool shiba_ufs_gpt_rollback_profile_active(void)
{
	return IS_ENABLED(CONFIG_SHIBA_UFS_GPT_ROLLBACK_TEST) &&
		shiba_ufs_gpt_repair_profile_active();
}

static inline bool shiba_ufs_gpt_repair_arm_state(
		struct shiba_ufs_gpt_repair_state *state,
		enum shiba_ufs_gpt_repair_role role)
{
	unsigned int i;

	if (!shiba_ufs_gpt_repair_profile_active() || state->used ||
	    state->armed || state->role != SHIBA_UFS_GPT_REPAIR_NONE ||
	    state->step || (role != SHIBA_UFS_GPT_REPAIR_PRIMARY &&
			    role != SHIBA_UFS_GPT_REPAIR_BACKUP))
		return false;
	for (i = 0; i < 5; i++)
		if (state->writes[i] || state->flushes[i])
			return false;
	state->used = true;
	state->armed = true;
	state->role = role;
	return true;
}

static inline void shiba_ufs_gpt_repair_close_state(
		struct shiba_ufs_gpt_repair_state *state)
{
	state->used = true;
	state->armed = false;
}

/*
 * Repair only the latched victim: its complete table precedes its header.
 * The exclusive rollback profile narrows this to its changed table block
 * followed by its header, using the same one-use role and admission state.
 * Charge all admissions before DMA, including HOST_BUSY and redispatch.
 * The first flush closes writes to that step. This does not authenticate
 * payloads, establish exclusive ownership or prove command retirement.
 */
static inline bool shiba_ufs_gpt_repair_command_allowed(
		struct shiba_ufs_gpt_repair_state *state, const unsigned char *cdb,
		unsigned int length, int direction, u64 lun,
		unsigned int logical_block_size, unsigned int payload_bytes,
		bool controller_matches, bool passthrough)
{
	static const u64 primary[5] = { 2, 3, 4, 5, 1 };
	static const u64 backup[5] = {
		62436347, 62436348, 62436349, 62436350, 62436351
	};
	static const u64 rollback_primary[2] = { 3, 1 };
	static const u64 rollback_backup[2] = { 62436348, 62436351 };
	const u64 *blocks;
	unsigned int i, step = state->step;
	unsigned int steps = IS_ENABLED(CONFIG_SHIBA_UFS_GPT_ROLLBACK_TEST) ? 2 : 5;
	u64 lba = 0;

	if (!shiba_ufs_gpt_repair_profile_active() || !state->used ||
	    !state->armed || (state->role != SHIBA_UFS_GPT_REPAIR_PRIMARY &&
			      state->role != SHIBA_UFS_GPT_REPAIR_BACKUP) ||
	    step >= steps || !controller_matches || lun ||
	    logical_block_size != 4096 || !passthrough)
		return false;
	blocks = state->role == SHIBA_UFS_GPT_REPAIR_PRIMARY ? primary : backup;
	if (IS_ENABLED(CONFIG_SHIBA_UFS_GPT_ROLLBACK_TEST))
		blocks = state->role == SHIBA_UFS_GPT_REPAIR_PRIMARY ?
			 rollback_primary : rollback_backup;
	if (length == 16 && cdb[0] == WRITE_16) {
		if (direction != DMA_TO_DEVICE || payload_bytes != 4096 ||
		    cdb[1] || cdb[10] || cdb[11] || cdb[12] || cdb[13] != 1 ||
		    cdb[14] || cdb[15])
			return false;
		for (i = 2; i < 10; i++)
			lba = (lba << 8) | cdb[i];
		if (lba != blocks[step]) {
			if (step + 1 == steps || !state->flushes[step] ||
			    lba != blocks[step + 1])
				return false;
			step++;
		}
		if (state->flushes[step] || state->writes[step] >= 4)
			return false;
		state->step = step;
		state->writes[step]++;
		return true;
	}
	if (length != 10 || cdb[0] != SYNCHRONIZE_CACHE ||
	    direction != DMA_NONE || payload_bytes || !state->writes[step] ||
	    state->flushes[step] >= 4)
		return false;
	for (i = 1; i < 10; i++)
		if (cdb[i])
			return false;
	state->flushes[step]++;
	return true;
}
/* End repair GPT experiment. */

static inline bool shiba_ufs_block_lun_writable(u64 lun,
						unsigned int logical_block_size,
						bool controller_matches)
{
#if IS_ENABLED(CONFIG_SHIBA_UFS_ROOT_WRITE)
	if (shiba_ufs_root_write_enabled() && controller_matches && !lun &&
	    logical_block_size == 4096)
		return true;
#endif
	return (IS_ENABLED(CONFIG_SHIBA_UFS_BLOCK_WRITE_TEST) ||
		IS_ENABLED(CONFIG_SHIBA_UFS_FILESYSTEM_TEST)) &&
	       controller_matches && !lun && logical_block_size == 4096;
}

/*
 * A disk's software RO flag can be cleared and SG_IO bypasses that flag.
 * Deny every unlisted SCSI command before DMA, including data-less flush,
 * erase, discard and security commands. UFS query/device-init operations
 * are separate: this protects LBA contents, not all device state.
 */
static inline bool shiba_ufs_scsi_read_allowed(const unsigned char *cdb,
					    unsigned int length, int direction)
{
	if (length < 6)
		return false;
	if (direction == DMA_NONE) {
		if (cdb[0] == TEST_UNIT_READY)
			return length == 6;
		/* UFS active/sleep/powerdown; no eject or other command bits. */
		return cdb[0] == START_STOP && length == 6 &&
		       !cdb[1] && !cdb[2] && !cdb[3] && !cdb[5] &&
		       (cdb[4] == 0x10 || cdb[4] == 0x20 || cdb[4] == 0x30);
	}
	if (direction != DMA_FROM_DEVICE)
		return false;
	switch (cdb[0]) {
	case REQUEST_SENSE:
	case READ_6:
	case INQUIRY:
	case MODE_SENSE:
		return length == 6;
	case READ_CAPACITY:
	case READ_10:
	case MODE_SENSE_10:
		return length == 10;
	case REPORT_LUNS:
	case READ_12:
		return length == 12;
	case READ_16:
		return length == 16;
	case SERVICE_ACTION_IN_16:
		return length == 16 && cdb[1] == SAI_READ_CAPACITY_16;
	default:
		return false;
	}
}

#define SHIBA_UFS_ROOT_START_LBA 10838528ULL
#define SHIBA_UFS_ROOT_END_LBA 62436347ULL

/* Kernel partition objects provide a second check before stage 1 can arm. */
static inline bool
shiba_ufs_root_geometry_valid(u64 disk_sectors, u64 userdata_start,
			      u64 userdata_sectors, u64 root_start,
			      u64 root_sectors)
{
	return disk_sectors == 62436352ULL * 8 &&
	       userdata_start == 19599152 && userdata_sectors == 67108864 &&
	       root_start == SHIBA_UFS_ROOT_START_LBA * 8 &&
	       root_sectors == (SHIBA_UFS_ROOT_END_LBA -
				SHIBA_UFS_ROOT_START_LBA) * 8;
}

/* Normal root I/O has no fixture budget; the grant and extent remain mandatory. */
static inline bool
shiba_ufs_root_command_allowed(const unsigned char *cdb, unsigned int length,
			       int direction, u64 lun,
			       unsigned int logical_block_size,
			       unsigned int payload_bytes,
			       bool controller_matches, bool passthrough,
			       bool armed)
{
	unsigned int i, count;
	u64 lba = 0;

	if (!IS_ENABLED(CONFIG_SHIBA_UFS_ROOT_WRITE) || !armed ||
	    !controller_matches || lun || logical_block_size != 4096)
		return false;

	if ((length == 10 && cdb[0] == WRITE_10) ||
	    (length == 16 && cdb[0] == WRITE_16)) {
		if (direction != DMA_TO_DEVICE || passthrough || (cdb[1] & ~0x08))
			return false;
		if (length == 10) {
			if (cdb[6] || cdb[9])
				return false;
			for (i = 2; i < 6; i++)
				lba = (lba << 8) | cdb[i];
			count = ((unsigned int)cdb[7] << 8) | cdb[8];
		} else {
			if (cdb[14] || cdb[15])
				return false;
			for (i = 2; i < 10; i++)
				lba = (lba << 8) | cdb[i];
			count = ((unsigned int)cdb[10] << 24) |
				((unsigned int)cdb[11] << 16) |
				((unsigned int)cdb[12] << 8) | cdb[13];
		}
		return lba >= SHIBA_UFS_ROOT_START_LBA &&
		       lba < SHIBA_UFS_ROOT_END_LBA && count &&
		       count <= SHIBA_UFS_ROOT_END_LBA - lba &&
		       (u64)count * 4096 == payload_bytes;
	}

	if (!((length == 10 && cdb[0] == SYNCHRONIZE_CACHE) ||
	      (length == 16 && cdb[0] == SYNCHRONIZE_CACHE_16)) ||
	    direction != DMA_NONE || payload_bytes)
		return false;
	/* Whole-LUN cache flush only, including filesystem preflush. */
	for (i = 1; i < length; i++)
		if (cdb[i])
			return false;
	return true;
}


/*
 * Optional raw-SCSI experiment on the backed-up first 64 KiB of boot_a.
 * Normal sd disks stay RO. This protocol requires one exclusive producer
 * with at most one outstanding synchronous SG_IO command: only completion
 * of an ioctl, not a host timeout, permits the next phase. Phase inference
 * does not distinguish concurrent producers or inspect the data payload.
 *
 * Charge every admission conservatively, including later HOST_BUSY or
 * redispatch. Separate write/flush buckets retain second-phase capacity
 * after exhausting the first. The owning caller keeps this state for the
 * whole kernel lifetime, including controller reset/unbind/reprobe.
 */
enum shiba_ufs_prefix_phase {
	SHIBA_UFS_PREFIX_PATTERN,
	SHIBA_UFS_PREFIX_RESTORE,
	SHIBA_UFS_PREFIX_CLOSED,
};

struct shiba_ufs_prefix_state {
	unsigned int phase;
	unsigned int writes[2];
	unsigned int flushes[2];
};

static inline bool shiba_ufs_prefix_command_allowed(
		struct shiba_ufs_prefix_state *state, const unsigned char *cdb,
		unsigned int length, int direction, u64 lun,
		unsigned int logical_block_size, unsigned int payload_bytes,
		bool controller_matches)
{
	unsigned int i, count, bucket;
	u64 lba = 0;

	if (!IS_ENABLED(CONFIG_SHIBA_UFS_PREFIX_WRITE_TEST) ||
	    !controller_matches || lun || logical_block_size != 4096 ||
	    state->phase > SHIBA_UFS_PREFIX_CLOSED)
		return false;

	if (length == 16 && cdb[0] == WRITE_16) {
		if (direction != DMA_TO_DEVICE || payload_bytes != 65536 ||
		    cdb[1] || cdb[14] || cdb[15] ||
		    state->phase == SHIBA_UFS_PREFIX_CLOSED)
			return false;
		for (i = 2; i < 10; i++)
			lba = (lba << 8) | cdb[i];
		count = ((unsigned int)cdb[10] << 24) |
			((unsigned int)cdb[11] << 16) |
			((unsigned int)cdb[12] << 8) | cdb[13];
		/* start512 1227824 * 512 / 4096; exactly 16 native blocks. */
		if (lba != 153478 || count != 16 ||
		    state->writes[state->phase] >= 4)
			return false;
		state->writes[state->phase]++;
		return true;
	}

	if (length != 10 || cdb[0] != SYNCHRONIZE_CACHE ||
	    direction != DMA_NONE || payload_bytes || !state->writes[0])
		return false;
	/* IMMED, LBA, range, group and control all zero: whole-LUN flush. */
	for (i = 1; i < 10; i++)
		if (cdb[i])
			return false;
	bucket = state->writes[1] ? 1 : 0;
	if ((!bucket && state->phase == SHIBA_UFS_PREFIX_CLOSED) ||
	    state->flushes[bucket] >= 4)
		return false;
	state->flushes[bucket]++;
	state->phase = bucket ? SHIBA_UFS_PREFIX_CLOSED : SHIBA_UFS_PREFIX_RESTORE;
	return true;
}

/*
 * Ordinary direct block writes can become WRITE(10)/WRITE(16), with FUA or
 * native-sector splits. Keep their physical extent identical to the raw test.
 * Here writes[] counts native blocks admitted, not commands: 64 per phase
 * bounds both total data (256 KiB per phase) and commands (at most 64).
 * Charge every redispatch before DMA; a new phase never refills an old one.
 *
 * An exclusive producer must wait for every synchronous O_DIRECT pwrite to
 * return before flushing, and every flush to return before restoring. Require
 * an explicit checked synchronous SCSI flush: fsync may emit no command when
 * the queue reports WCE=0 and cannot alone prove the phase transition. No
 * buffered/async I/O, O_SYNC/O_DSYNC, preflush or competing producer is safe
 * under this inferred phase protocol. Completion, payload authenticity and
 * restoration are not guaranteed by admission alone.
 */
static inline bool
shiba_ufs_block_command_allowed(struct shiba_ufs_prefix_state *state,
				const unsigned char *cdb, unsigned int length,
				int direction, u64 lun,
				unsigned int logical_block_size,
				unsigned int payload_bytes,
				bool controller_matches)
{
	unsigned int i, count, bucket;
	u64 lba = 0;

	if (!IS_ENABLED(CONFIG_SHIBA_UFS_BLOCK_WRITE_TEST) ||
	    !controller_matches || lun || logical_block_size != 4096 ||
	    state->phase > SHIBA_UFS_PREFIX_CLOSED)
		return false;

	if ((length == 10 && cdb[0] == WRITE_10) ||
	    (length == 16 && cdb[0] == WRITE_16)) {
		if (direction != DMA_TO_DEVICE || (cdb[1] & ~0x08) ||
		    state->phase == SHIBA_UFS_PREFIX_CLOSED)
			return false;
		if (length == 10) {
			if (cdb[6] || cdb[9])
				return false;
			for (i = 2; i < 6; i++)
				lba = (lba << 8) | cdb[i];
			count = ((unsigned int)cdb[7] << 8) | cdb[8];
		} else {
			if (cdb[14] || cdb[15])
				return false;
			for (i = 2; i < 10; i++)
				lba = (lba << 8) | cdb[i];
			count = ((unsigned int)cdb[10] << 24) |
				((unsigned int)cdb[11] << 16) |
				((unsigned int)cdb[12] << 8) | cdb[13];
		}
		/* Subtract only after checking lba: no end/length overflow. */
		if (lba < 153478 || lba >= 153494 || !count ||
		    count > 153494 - lba || payload_bytes != count * 4096 ||
		    state->writes[state->phase] > 64 - count)
			return false;
		state->writes[state->phase] += count;
		return true;
	}

	if (!((length == 10 && cdb[0] == SYNCHRONIZE_CACHE) ||
	      (length == 16 && cdb[0] == SYNCHRONIZE_CACHE_16)) ||
	    direction != DMA_NONE || payload_bytes || !state->writes[0])
		return false;
	/* Both standard sd flush formats: all options/ranges must be zero. */
	for (i = 1; i < length; i++)
		if (cdb[i])
			return false;
	bucket = state->writes[1] ? 1 : 0;
	if ((!bucket && state->phase == SHIBA_UFS_PREFIX_CLOSED) ||
	    state->flushes[bucket] >= 4)
		return false;
	state->flushes[bucket]++;
	state->phase = bucket ? SHIBA_UFS_PREFIX_CLOSED : SHIBA_UFS_PREFIX_RESTORE;
	return true;
}

struct shiba_ufs_extent_state {
	unsigned int native_blocks;
	unsigned int flushes;
};

/*
 * Separate whole-boot budgets for filesystem qualification and image restore.
 * Neither uses the prefix experiment's inferred two-phase flush protocol.
 *
 * Filesystem mode admits ordinary writes and preflush/journal flush traffic.
 * Restore mode runs in a fresh kernel, with all normal disks RO, and admits
 * only aligned 64 KiB passthrough WRITE(16) chunks. Its first flush admission
 * closes writes, including when that flush later returns HOST_BUSY.
 *
 * Both are limited to the backed-up 64 MiB boot_a extent. Count redispatch
 * before DMA and retain state across controller reset/reprobe. These bounds
 * do not authenticate payloads, enforce producer exclusivity, prove command
 * retirement or guarantee restoration/durability through failures.
 */
static inline bool
shiba_ufs_extent_command_allowed(struct shiba_ufs_extent_state *state,
				 const unsigned char *cdb, unsigned int length,
				 int direction, u64 lun,
				 unsigned int logical_block_size,
				 unsigned int payload_bytes,
				 bool controller_matches, bool passthrough)
{
	bool filesystem = IS_ENABLED(CONFIG_SHIBA_UFS_FILESYSTEM_TEST);
	bool restore = IS_ENABLED(CONFIG_SHIBA_UFS_IMAGE_RESTORE_TEST);
	unsigned int i, count, max_flushes = filesystem ? 128 : 8;
	u64 lba = 0;

	if (filesystem == restore || !controller_matches || lun ||
	    logical_block_size != 4096 || state->native_blocks > 65536 ||
	    state->flushes > max_flushes)
		return false;

	if ((length == 10 && cdb[0] == WRITE_10) ||
	    (length == 16 && cdb[0] == WRITE_16)) {
		if (direction != DMA_TO_DEVICE || passthrough != restore ||
		    (cdb[1] & ~(filesystem ? 0x08 : 0)) ||
		    state->flushes >= max_flushes ||
		    (restore && (length != 16 || state->flushes)))
			return false;
		if (length == 10) {
			if (cdb[6] || cdb[9])
				return false;
			for (i = 2; i < 6; i++)
				lba = (lba << 8) | cdb[i];
			count = ((unsigned int)cdb[7] << 8) | cdb[8];
		} else {
			if (cdb[14] || cdb[15])
				return false;
			for (i = 2; i < 10; i++)
				lba = (lba << 8) | cdb[i];
			count = ((unsigned int)cdb[10] << 24) |
				((unsigned int)cdb[11] << 16) |
				((unsigned int)cdb[12] << 8) | cdb[13];
		}
		/* Check the interval before subtraction/multiplication. */
		if (lba < 153478 || lba >= 169862 || !count ||
		    count > 169862 - lba || payload_bytes != count * 4096 ||
		    state->native_blocks > 65536 - count)
			return false;
		if (restore && (count != 16 || (lba - 153478) % 16))
			return false;
		state->native_blocks += count;
		return true;
	}

	if (!((length == 10 && cdb[0] == SYNCHRONIZE_CACHE) ||
	      (length == 16 && cdb[0] == SYNCHRONIZE_CACHE_16)) ||
	    direction != DMA_NONE || payload_bytes ||
	    state->flushes >= max_flushes ||
	    (restore && (!passthrough || !state->native_blocks)))
		return false;
	/* Permit filesystem preflush; reject IMMED and every range/option bit. */
	for (i = 1; i < length; i++)
		if (cdb[i])
			return false;
	state->flushes++;
	return true;
}

#endif
