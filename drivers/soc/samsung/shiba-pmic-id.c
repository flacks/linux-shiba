// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fixed boot-only S2MPG14 transactions, not a reusable ACPM provider.
 * ABI: Google soc/gs 057ab18a9cc0e318538b419eafc565a7fbe1d320;
 * channel2 layout measured by Shiba captures33/49, access observed by55.
 * No retry, mailbox-mask/CMU/PMU write, foreign drain or IRQ registration.
 * Boot access and software deadlines do not fence firmware or hung MMIO.
 */
#ifdef CONFIG_SHIBA_PMIC_LDO19_UPDATE
#define PMIC_DIAG_NAME "shiba-pmic-update"
#define PMIC_LDO19_CONTROL 0x003f3c02
#define PMIC_LDO19_FUNCTION 2
#define PMIC_LDO19_REQUESTED "requested_value=3c requested_mask=3f"
#define PMIC_LDO19_BATCH "same-value LDO19 selector update, no retry"
#elif defined(CONFIG_SHIBA_PMIC_LDO19_REWRITE)
#define PMIC_DIAG_NAME "shiba-pmic-rewrite"
#define PMIC_LDO19_CONTROL 0x0000fc01
#define PMIC_LDO19_FUNCTION 1
#define PMIC_LDO19_REQUESTED "requested_value=fc"
#define PMIC_LDO19_BATCH "same-value LDO19 write, no retry"
#elif defined(CONFIG_SHIBA_PMIC_RAILS_READ)
#define PMIC_DIAG_NAME "shiba-pmic-rails"
#else
#define PMIC_DIAG_NAME "shiba-pmic-id"
#endif
#define pr_fmt(fmt) PMIC_DIAG_NAME ": " fmt

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/irqflags.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/soc/samsung/shiba-boot-wdt.h>
#include <linux/string.h>
#include <linux/timekeeping.h>

#define PMIC_CMU_BASE 0x15400000
#define PMIC_CMU_SIZE 0x8000
#define PMIC_MBOX_BASE 0x15110000
#define PMIC_MBOX_SIZE 0x1000
#define PMIC_SRAM_BASE 0x15700000
#define PMIC_SRAM_SIZE 0x58000
#define PMIC_BIT BIT(2)
#define PMIC_TX_REAR 0x3c2e8
#define PMIC_TX_FRONT 0x3c2ec
#define PMIC_TX_BASE 0x3c2f0
#define PMIC_RX_REAR 0x3c288
#define PMIC_RX_FRONT 0x3c28c
#define PMIC_RX_BASE 0x3c290

static const u32 pmic_cmu_offsets[] = {
	0x0800, 0x1000, 0x1004, 0x1808, 0x20d4, 0x211c, 0x30c8,
};

static const u32 pmic_descriptor[] = {
	2, 4, 8, 1, PMIC_TX_REAR, PMIC_TX_FRONT, PMIC_TX_BASE, 0, 0, 0,
	PMIC_RX_REAR, PMIC_RX_FRONT, PMIC_RX_BASE, 5, 16, 2, 0xa5100000, 1,
};

static const u32 pmic_indices[] = {
	PMIC_TX_REAR, PMIC_TX_FRONT, PMIC_RX_REAR, PMIC_RX_FRONT,
};

#ifdef CONFIG_SHIBA_PMIC_LDO19_UPDATE
/* Bank1 LDO19: read, one FUNC_UPDATE(value3c, mask3f), read. Sequence53..55. */
static const u32 pmic_commands[] = {0x0035013d, 0x0036013d, 0x0037013d};
#elif defined(CONFIG_SHIBA_PMIC_LDO19_REWRITE)
/* Bank1 LDO19: read, one fixed FUNC_WRITE(fc), read. Sequence56..58. */
static const u32 pmic_commands[] = {0x0038013d, 0x0039013d, 0x003a013d};
#elif defined(CONFIG_SHIBA_PMIC_RAILS_READ)
/* FUNC_READ, Speedy0, PMIC bank1; unique sequence60..63, no reuse. */
static const u32 pmic_commands[] = {
	0x003c013d, 0x003d0133, 0x003e0132, 0x003f0144,
};
#else
static const u32 pmic_commands[] = {0x003f000b};
#endif

struct shiba_pmic_io {
	void __iomem *cmu, *mbox, *sram;
	u64 watchdog, expires;
	u32 route[ARRAY_SIZE(pmic_cmu_offsets)], mask;
	unsigned int writes, completed;
};

struct shiba_pmic_result {
	u64 uptime_ms;
	u32 request[4], response[4], mask_after, status_after;
	u32 route_after[ARRAY_SIZE(pmic_cmu_offsets)];
	unsigned int phase, words, writes;
	int result;
	bool published, doorbell, consumed, ack;
};

static int __init shiba_pmic_check(struct shiba_pmic_io *io)
{
	u64 cutoff = shiba_boot_wdt_deadline_ns();
	u64 now = ktime_get_boottime_ns();

	if (!cutoff)
		return -ESHUTDOWN;
	if (cutoff != io->watchdog)
		return -EUCLEAN;
	if (now >= io->expires || cutoff <= 5 * NSEC_PER_SEC ||
	    now >= cutoff - 5 * NSEC_PER_SEC)
		return -ETIME;
	return 0;
}

static int __init shiba_pmic_access(struct shiba_pmic_io *io, void __iomem *reg,
				    u32 *value, bool write)
{
	unsigned long flags;
	int ret;

	local_irq_save(flags);
	ret = shiba_pmic_check(io);
	if (!ret) {
		if (write) {
			io->writes++;
			writel(*value, reg);
		} else {
			*value = readl(reg);
		}
	}
	local_irq_restore(flags);
	return ret;
}

static int __init pmic_read(struct shiba_pmic_io *io, void __iomem *base,
			    u32 offset, u32 *value)
{
	return shiba_pmic_access(io, base + offset, value, false);
}

static int __init pmic_write(struct shiba_pmic_io *io, void __iomem *base,
			     u32 offset, u32 value)
{
	return shiba_pmic_access(io, base + offset, &value, true);
}

static bool __init shiba_pmic_route_supported(const u32 *s)
{
	unsigned int i;

	if ((s[0] & (BIT(28) | BIT(29))) != (BIT(28) | BIT(29)) ||
	    s[1] != 1 || s[2] || s[3] || s[6] != 2)
		return false;
	for (i = 4; i <= 5; i++)
		if (!(s[i] & BIT(21)) || (!(s[i] & BIT(20)) && (s[i] & BIT(28))))
			return false;
	return true;
}

static int __init shiba_pmic_context(struct shiba_pmic_io *io,
				     struct shiba_pmic_result *r, bool first)
{
	u32 mask;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(pmic_cmu_offsets); i++) {
		ret = pmic_read(io, io->cmu, pmic_cmu_offsets[i], &r->route_after[i]);
		if (ret)
			return ret;
	}
	if (!shiba_pmic_route_supported(r->route_after))
		return -EUCLEAN;
	ret = pmic_read(io, io->mbox, 0x28, &mask);
	if (ret)
		return ret;
	r->mask_after = mask;
	if (first) {
		memcpy(io->route, r->route_after, sizeof(io->route));
		io->mask = mask;
	} else if (mask != io->mask || memcmp(io->route, r->route_after, sizeof(io->route))) {
		return -EAGAIN;
	}
	return 0;
}

static int __init shiba_pmic_layout(struct shiba_pmic_io *io)
{
	u32 value;
	unsigned int i;
	int ret;

	/* Fixed ranges are disjoint; no firmware offset is used as an address. */
	for (i = 0; i < 2; i++) {
		ret = pmic_read(io, io->sram, 0xa008, &value);
		if (ret || value != 0x9224)
			return ret ?: -EUCLEAN;
		ret = pmic_read(io, io->sram, 0xa018, &value);
		if (ret || value != 16)
			return ret ?: -EUCLEAN;
		if (i)
			break;
		for (unsigned int j = 0; j < ARRAY_SIZE(pmic_descriptor); j++) {
			ret = pmic_read(io, io->sram, 0x92b4 + j * 4, &value);
			if (ret || value != pmic_descriptor[j])
				return ret ?: -EUCLEAN;
		}
	}
	return 0;
}

static int __init shiba_pmic_indices(struct shiba_pmic_io *io, u32 *v)
{
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(pmic_indices); i++) {
		ret = pmic_read(io, io->sram, pmic_indices[i], &v[i]);
		if (ret || v[i] >= 5)
			return ret ?: -EIO;
	}
	return 0;
}

static int __init shiba_pmic_transaction(struct shiba_pmic_io *io,
					 struct shiba_pmic_result *r,
					 u32 command)
{
	u32 initial[4], observed[4], tx_next, rx_next, status, mask, control = 0;
	unsigned int i, poll;
	int ret;

	r->phase = 1;
	ret = shiba_pmic_context(io, r, !io->completed);
	if (!ret)
		ret = shiba_pmic_layout(io);
	if (!ret)
		ret = shiba_pmic_indices(io, initial);
	if (ret)
		return ret;
	if (initial[0] != initial[1] || initial[2] != initial[3])
		return -EBUSY;
	tx_next = (initial[1] + 1) % 5;
	rx_next = (initial[2] + 1) % 5;
	if ((tx_next + 1) % 5 == initial[3] || tx_next == initial[0])
		return -EBUSY;
	ret = pmic_read(io, io->mbox, 0x2c, &status);
	if (ret || status & PMIC_BIT)
		return ret ?: -EBUSY;
	ret = shiba_pmic_layout(io);
	if (!ret)
		ret = shiba_pmic_context(io, r, false);
	if (!ret)
		ret = shiba_pmic_indices(io, observed);
	if (ret || memcmp(initial, observed, sizeof(initial)))
		return ret ?: -EAGAIN;
	ret = pmic_read(io, io->mbox, 0x2c, &status);
	if (ret || status & PMIC_BIT)
		return ret ?: -EBUSY;
	/* Only the compile-time fixed request list reaches this boot-only path. */
#ifdef CONFIG_SHIBA_PMIC_LDO19_REWRITE
	if (command == pmic_commands[1])
		control = PMIC_LDO19_CONTROL;
#endif
	r->request[0] = command;
	r->request[1] = control;
	r->request[3] = ktime_get_boottime_ns() / NSEC_PER_MSEC;
	r->phase = 2;
	for (i = 0; i < 4; i++) {
		ret = pmic_write(io, io->sram, PMIC_TX_BASE + initial[1] * 16 + i * 4,
				 r->request[i]);
		if (ret)
			return ret;
	}
	ret = shiba_pmic_layout(io);
	if (!ret)
		ret = shiba_pmic_context(io, r, false);
	if (!ret)
		ret = shiba_pmic_indices(io, observed);
	if (ret || memcmp(initial, observed, sizeof(initial)))
		return ret ?: -EAGAIN;
	ret = pmic_read(io, io->mbox, 0x2c, &status);
	if (ret || status & PMIC_BIT)
		return ret ?: -EBUSY;
	r->phase = 3;
	/* Order the complete request payload before publishing its ring slot. */
	wmb();
	ret = pmic_write(io, io->sram, PMIC_TX_FRONT, tx_next);
	if (ret)
		return ret;
	r->published = true;
	ret = pmic_read(io, io->sram, PMIC_TX_FRONT, &status);
	if (ret || status != tx_next)
		return ret ?: -EIO;
	ret = shiba_pmic_context(io, r, false);
	if (ret)
		return ret;
	r->phase = 4;
	ret = pmic_write(io, io->mbox, 0x40, PMIC_BIT);
	if (ret)
		return ret;
	r->doorbell = true;
	r->phase = 5;
	for (poll = 0; poll < 4096; poll++) {
		ret = shiba_pmic_indices(io, observed);
		if (!ret)
			ret = pmic_read(io, io->mbox, 0x28, &mask);
		if (!ret)
			ret = pmic_read(io, io->mbox, 0x2c, &status);
		if (ret)
			return ret;
		r->mask_after = mask;
		if (mask != io->mask || observed[1] != tx_next || observed[2] != initial[2] ||
		    (observed[0] != initial[0] && observed[0] != tx_next) ||
		    (observed[3] != initial[3] && observed[3] != rx_next))
			return -EUCLEAN;
		if (observed[0] == tx_next && observed[3] == rx_next && status & PMIC_BIT)
			break;
		usleep_range(20, 40);
	}
	if (poll == 4096)
		return -ETIME;
	r->phase = 6;
	ret = shiba_pmic_layout(io);
	if (!ret)
		ret = shiba_pmic_context(io, r, false);
	if (ret)
		return ret;
	for (i = 0; i < 4; i++) {
		ret = pmic_read(io, io->sram, PMIC_RX_BASE + initial[2] * 16 + i * 4,
				&r->response[i]);
		if (ret)
			return ret;
		r->words++;
	}
	/* Echo is an extra canary guard, not a proven firmware timestamp ABI. */
	/* WRITE returns status with zero payload; READ returns the byte in bits15:8. */
	if (r->response[0] != r->request[0] || r->response[2] != r->request[2] ||
	    r->response[3] != r->request[3] ||
	    (control ? r->response[1] & 0x00ffffff :
	     r->response[1] & 0x00ff00ff))
		return -EPROTO;
	ret = shiba_pmic_indices(io, observed);
	if (ret || observed[0] != tx_next || observed[1] != tx_next ||
	    observed[2] != initial[2] || observed[3] != rx_next)
		return ret ?: -EAGAIN;
	ret = shiba_pmic_context(io, r, false);
	if (!ret)
		ret = pmic_read(io, io->mbox, 0x2c, &status);
	if (ret || !(status & PMIC_BIT))
		return ret ?: -EAGAIN;
	r->phase = 7;
	/* Complete response reads before firmware can reuse the released slot. */
	mb();
	ret = pmic_write(io, io->sram, PMIC_RX_REAR, rx_next);
	if (ret)
		return ret;
	r->consumed = true;
	r->phase = 8;
	ret = pmic_write(io, io->mbox, 0x24, PMIC_BIT);
	if (ret)
		return ret;
	r->ack = true;
	/* Flush the W1C and rescan; never drain or clear a later response. */
	ret = pmic_read(io, io->mbox, 0x2c, &status);
	if (ret || status & PMIC_BIT)
		return ret ?: -EAGAIN;
	ret = shiba_pmic_indices(io, observed);
	if (ret || observed[0] != tx_next || observed[1] != tx_next ||
	    observed[2] != rx_next || observed[3] != rx_next)
		return ret ?: -EAGAIN;
	ret = shiba_pmic_context(io, r, false);
	if (!ret)
		ret = shiba_pmic_layout(io);
	if (!ret)
		ret = pmic_read(io, io->mbox, 0x2c, &r->status_after);
	if (ret || r->status_after & PMIC_BIT)
		return ret ?: -EAGAIN;
	ret = shiba_pmic_check(io);
	if (ret)
		return ret;
	r->phase = 9;
	return r->response[1] >> 24 ? -EACCES : 0;
}

static int __init shiba_pmic_resource(const char *path, const char *compatible,
				      unsigned int index, resource_size_t start,
				      resource_size_t size)
{
	struct device_node *np = of_find_node_by_path(path);
	struct resource res;
	u32 init;
	int ret = -EINVAL;

	if (!np)
		return -ENODEV;
	if (!of_device_is_available(np) || !of_device_is_compatible(np, compatible))
		goto put;
	if (index) {
		ret = of_property_read_u32(np, "initdata-base", &init);
		if (ret || init != 0xa000) {
			ret = ret ?: -EINVAL;
			goto put;
		}
	}
	ret = of_address_to_resource(np, index, &res);
	if (!ret && (resource_type(&res) != IORESOURCE_MEM || res.start != start ||
		     resource_size(&res) != size))
		ret = -EINVAL;
put:
	of_node_put(np);
	return ret;
}

static void __init shiba_pmic_log(const struct shiba_pmic_io *io,
				  const struct shiba_pmic_result *r,
				  unsigned int sample)
{
	unsigned int i;

#ifdef CONFIG_SHIBA_PMIC_LDO19_REWRITE
	pr_info("sample=%u type=1 reg=3d function=%u\n", sample,
		sample == 1 ? PMIC_LDO19_FUNCTION : 0);
#elif defined(CONFIG_SHIBA_PMIC_RAILS_READ)
	pr_info("sample=%u type=1 reg=%02x\n", sample, pmic_commands[sample] & 0xff);
#endif
	pr_info("transaction result=%d phase=%u uptime_ms=%llu words=%u writes=%u published=%u doorbell=%u consumed=%u ack=%u mask=%08x mask_after=%08x status_after=%08x\n",
		r->result, r->phase, r->uptime_ms, r->words, r->writes, r->published,
		r->doorbell, r->consumed, r->ack, io->mask, r->mask_after, r->status_after);
	pr_info("request=%08x,%08x,%08x,%08x response=%08x,%08x,%08x,%08x\n",
		r->request[0], r->request[1], r->request[2], r->request[3],
		r->response[0], r->response[1], r->response[2], r->response[3]);
	for (i = 0; i < ARRAY_SIZE(pmic_cmu_offsets); i++)
		pr_info("route offset=%04x before=%08x after=%08x\n",
			pmic_cmu_offsets[i], io->route[i], r->route_after[i]);
#ifdef CONFIG_SHIBA_PMIC_LDO19_REWRITE
	if (sample == 1) {
		pr_info("sample_complete sample=1 result=%d channel=2 speedy=0 type=1 reg=3d ack_valid=%u "
			PMIC_LDO19_REQUESTED " firmware_return=%02x\n",
			r->result, !r->result, r->response[1] >> 24);
		return;
	}
#endif
#if defined(CONFIG_SHIBA_PMIC_RAILS_READ) || defined(CONFIG_SHIBA_PMIC_LDO19_REWRITE)
	pr_info("sample_complete sample=%u result=%d channel=2 speedy=0 type=1 reg=%02x value_valid=%u value=%02x firmware_return=%02x\n",
		sample, r->result, pmic_commands[sample] & 0xff, !r->result,
		(r->response[1] >> 8) & 0xff, r->response[1] >> 24);
#else
	pr_info("complete result=%d channel=2 speedy=0 type=0 reg=0b value_valid=%u value=%02x firmware_return=%02x; one request, no retry\n",
		r->result, !r->result, (r->response[1] >> 8) & 0xff, r->response[1] >> 24);
#endif
}

static int __init shiba_pmic_id_init(void)
{
	struct shiba_pmic_io io = {};
	struct shiba_pmic_result r[ARRAY_SIZE(pmic_commands)] = {};
	const resource_size_t bases[] = {PMIC_CMU_BASE, PMIC_MBOX_BASE, PMIC_SRAM_BASE};
	const resource_size_t sizes[] = {PMIC_CMU_SIZE, PMIC_MBOX_SIZE, PMIC_SRAM_SIZE};
	void __iomem *maps[3] = {};
	unsigned int claimed = 0, mapped = 0, attempted = 0, i, before;
	u64 now;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	ret = shiba_pmic_resource("/clock-controller@26040000", "samsung,zuma-clock",
				  0, 0x26040000, PMIC_CMU_SIZE);
	if (!ret)
		ret = shiba_pmic_resource("/acpm_ipc", "google,gs-acpm-ipc", 0,
					  PMIC_MBOX_BASE, PMIC_MBOX_SIZE);
	if (!ret)
		ret = shiba_pmic_resource("/acpm_ipc", "google,gs-acpm-ipc", 1,
					  PMIC_SRAM_BASE, PMIC_SRAM_SIZE);
	if (ret)
		return ret;
	io.watchdog = shiba_boot_wdt_deadline_ns();
	now = ktime_get_boottime_ns();
	if (!io.watchdog || io.watchdog <= 5 * NSEC_PER_SEC)
		return -ETIME;
	io.expires = min(now + 250 * NSEC_PER_MSEC, io.watchdog - 5 * NSEC_PER_SEC);
	if (now >= io.expires)
		return -ETIME;
	for (i = 0; i < 3; i++) {
		if (!request_mem_region(bases[i], sizes[i], PMIC_DIAG_NAME)) {
			ret = -EBUSY;
			goto cleanup;
		}
		claimed++;
	}
	for (i = 0; i < 3; i++) {
		maps[i] = ioremap(bases[i], sizes[i]);
		if (!maps[i]) {
			ret = -ENOMEM;
			goto cleanup;
		}
		mapped++;
	}
	io.cmu = maps[0];
	io.mbox = maps[1];
	io.sram = maps[2];
	for (i = 0; i < ARRAY_SIZE(pmic_commands); i++) {
		r[i].uptime_ms = ktime_get_boottime_ns() / NSEC_PER_MSEC;
		before = io.writes;
		attempted++;
		ret = shiba_pmic_transaction(&io, &r[i], pmic_commands[i]);
#ifdef CONFIG_SHIBA_PMIC_LDO19_REWRITE
		/* Check the preceding read and the independent readback; never repair. */
		if (!ret && i != 1 && ((r[i].response[1] >> 8) & 0xff) != 0xfc)
			ret = -ERANGE;
#endif
		r[i].result = ret;
		r[i].writes = io.writes - before;
		if (ret)
			break;
		io.completed++;
	}
cleanup:
	while (mapped)
		iounmap(maps[--mapped]);
	while (claimed) {
		claimed--;
		release_mem_region(bases[claimed], sizes[claimed]);
	}
#ifdef CONFIG_SHIBA_PMIC_LDO19_REWRITE
	for (i = 0; i < attempted; i++)
		shiba_pmic_log(&io, &r[i], i);
	pr_info("complete result=%d requested=3 attempted=%u completed=%u writes=%u write_published=%u; "
		PMIC_LDO19_BATCH "\n",
		ret, attempted, io.completed, io.writes, r[1].published);
#elif defined(CONFIG_SHIBA_PMIC_RAILS_READ)
	for (i = 0; i < attempted; i++)
		shiba_pmic_log(&io, &r[i], i);
	pr_info("complete result=%d requested=4 attempted=%u completed=%u writes=%u; fixed rail reads, no retry\n",
		ret, attempted, io.completed, io.writes);
#else
	if (!attempted)
		r[0].result = ret;
	shiba_pmic_log(&io, &r[0], 0);
#endif
	return ret;
}
late_initcall(shiba_pmic_id_init);
