// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only Shiba mailbox handoff observation after a verified watchdog feed.
 * Layout: Google soc/gs 057ab18a9cc0e318538b419eafc565a7fbe1d320.
 * Boot handoff permits these diagnostic reads; neither a clock/domain hold nor
 * firmware ownership is established. A software deadline cannot abort hung MMIO.
 */
#define pr_fmt(fmt) "shiba-mailbox-handoff: " fmt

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

#define SHIBA_APM_BASE 0x15400000
#define SHIBA_APM_SIZE 0x8000
#define SHIBA_MBOX_BASE 0x15110000
#define SHIBA_MBOX_SIZE 0x1000

static const u32 shiba_handoff_cmu[] = {
	0x0800, 0x1000, 0x1004, 0x1808, 0x20d4, 0x211c, 0x30c8,
};
/* Read only: mask, raw status, masked status, mask again. No ACK or doorbell. */
static const u32 shiba_handoff_mbox[] = { 0x28, 0x2c, 0x30, 0x28 };

struct shiba_handoff_sample {
	u32 before[ARRAY_SIZE(shiba_handoff_cmu)];
	u32 mailbox[ARRAY_SIZE(shiba_handoff_mbox)];
	u32 after[ARRAY_SIZE(shiba_handoff_cmu)];
	u64 uptime_ms;
	unsigned int before_words;
	unsigned int mailbox_words;
	unsigned int after_words;
	int result;
};

static int __init shiba_handoff_resource(const char *path, const char *compatible,
				       resource_size_t start, resource_size_t size)
{
	struct device_node *np = of_find_node_by_path(path);
	struct resource res;
	int ret = -EINVAL;

	if (!np)
		return -ENODEV;
	if (!of_device_is_available(np) || !of_device_is_compatible(np, compatible))
		goto put;
	ret = of_address_to_resource(np, 0, &res);
	if (ret)
		goto put;
	if (resource_type(&res) != IORESOURCE_MEM || res.start != start ||
	    resource_size(&res) != size)
		ret = -EINVAL;
put:
	of_node_put(np);
	return ret;
}

static int __init shiba_handoff_check(u64 watchdog, u64 expires)
{
	u64 cutoff, now;

	cutoff = shiba_boot_wdt_deadline_ns();
	now = ktime_get_boottime_ns();
	if (!cutoff)
		return -ESHUTDOWN;
	if (cutoff != watchdog)
		return -EUCLEAN;
	if (now >= expires || cutoff <= 5 * NSEC_PER_SEC ||
	    now >= cutoff - 5 * NSEC_PER_SEC)
		return -ETIME;
	return 0;
}

static int __init shiba_handoff_read(void __iomem *reg, u32 *value,
				   u64 watchdog, u64 expires)
{
	unsigned long flags;
	int ret;

	local_irq_save(flags);
	ret = shiba_handoff_check(watchdog, expires);
	if (!ret)
		*value = readl(reg);
	local_irq_restore(flags);
	return ret;
}

static bool __init shiba_handoff_supported(const u32 *s)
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

static int __init shiba_handoff_sample(void __iomem *cmu, void __iomem *mbox,
				     struct shiba_handoff_sample *s,
				     u64 watchdog, u64 expires)
{
	unsigned int i;
	int ret;

	s->uptime_ms = ktime_get_boottime_ns() / NSEC_PER_MSEC;
	for (i = 0; i < ARRAY_SIZE(shiba_handoff_cmu); i++) {
		ret = shiba_handoff_read(cmu + shiba_handoff_cmu[i], &s->before[i],
					watchdog, expires);
		if (ret)
			return ret;
		s->before_words++;
	}
	if (!shiba_handoff_supported(s->before))
		return -EUCLEAN;
	for (i = 0; i < ARRAY_SIZE(shiba_handoff_mbox); i++) {
		ret = shiba_handoff_read(mbox + shiba_handoff_mbox[i], &s->mailbox[i],
					watchdog, expires);
		if (ret)
			return ret;
		s->mailbox_words++;
	}
	for (i = 0; i < ARRAY_SIZE(shiba_handoff_cmu); i++) {
		ret = shiba_handoff_read(cmu + shiba_handoff_cmu[i], &s->after[i],
					watchdog, expires);
		if (ret)
			return ret;
		s->after_words++;
	}
	if (memcmp(s->before, s->after, sizeof(s->before)))
		return -EAGAIN;
	/* Qualify completion too: the final MMIO access may cross the deadline. */
	return shiba_handoff_check(watchdog, expires);
}

static int __init shiba_mailbox_handoff_init(void)
{
	struct shiba_handoff_sample samples[2] = {};
	void __iomem *cmu, *mbox;
	u64 watchdog, now, expires;
	unsigned int i, j, taken = 0;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	ret = shiba_handoff_resource("/clock-controller@26040000", "samsung,zuma-clock",
				     0x26040000, SHIBA_APM_SIZE);
	if (!ret)
		ret = shiba_handoff_resource("/acpm_ipc", "google,gs-acpm-ipc",
					     SHIBA_MBOX_BASE, SHIBA_MBOX_SIZE);
	if (ret)
		return ret;
	watchdog = shiba_boot_wdt_deadline_ns();
	now = ktime_get_boottime_ns();
	if (!watchdog || watchdog <= 5 * NSEC_PER_SEC)
		return -ETIME;
	expires = min(now + NSEC_PER_SEC, watchdog - 5 * NSEC_PER_SEC);
	if (now >= expires)
		return -ETIME;
	if (!request_mem_region(SHIBA_APM_BASE, SHIBA_APM_SIZE, "shiba-mailbox-handoff"))
		return -EBUSY;
	if (!request_mem_region(SHIBA_MBOX_BASE, SHIBA_MBOX_SIZE, "shiba-mailbox-handoff")) {
		ret = -EBUSY;
		goto release_cmu;
	}
	cmu = ioremap(SHIBA_APM_BASE, SHIBA_APM_SIZE);
	if (!cmu) {
		ret = -ENOMEM;
		goto release_mbox;
	}
	mbox = ioremap(SHIBA_MBOX_BASE, SHIBA_MBOX_SIZE);
	if (!mbox) {
		ret = -ENOMEM;
		goto unmap_cmu;
	}
	ret = 0;
	for (i = 0; i < ARRAY_SIZE(samples); i++) {
		if (i)
			msleep(100);
		samples[i].result = shiba_handoff_sample(cmu, mbox, &samples[i], watchdog, expires);
		taken++;
		ret = samples[i].result;
		if (ret)
			break;
	}
	iounmap(mbox);
	iounmap(cmu);
	release_mem_region(SHIBA_MBOX_BASE, SHIBA_MBOX_SIZE);
	release_mem_region(SHIBA_APM_BASE, SHIBA_APM_SIZE);
	/* Status words are sequential; do not assert an atomic MR/SR/MSR relation. */
	for (i = 0; i < taken; i++) {
		pr_info("sample=%u uptime_ms=%llu result=%d words=%u mask=%08x raw=%08x masked=%08x mask_after=%08x\n",
			i, samples[i].uptime_ms, samples[i].result, samples[i].mailbox_words,
			samples[i].mailbox[0], samples[i].mailbox[1],
			samples[i].mailbox[2], samples[i].mailbox[3]);
		for (j = 0; j < samples[i].before_words; j++)
			pr_info("sample=%u phase=before offset=%04x value=%08x\n", i,
				shiba_handoff_cmu[j], samples[i].before[j]);
		for (j = 0; j < samples[i].after_words; j++)
			pr_info("sample=%u phase=after offset=%04x value=%08x\n", i,
				shiba_handoff_cmu[j], samples[i].after[j]);
	}
	pr_info("complete result=%d; sequential observations only; no writes or IRQ owner\n", ret);
	return ret;
unmap_cmu:
	iounmap(cmu);
release_mbox:
	release_mem_region(SHIBA_MBOX_BASE, SHIBA_MBOX_SIZE);
release_cmu:
	release_mem_region(SHIBA_APM_BASE, SHIBA_APM_SIZE);
	return ret;
}
late_initcall(shiba_mailbox_handoff_init);
