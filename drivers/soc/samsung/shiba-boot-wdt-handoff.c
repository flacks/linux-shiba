// SPDX-License-Identifier: GPL-2.0-only
/*
 * Temporary bridge until the Zuma clocks and secure-PMU watchdog driver work.
 * Probe 05 observed CL0 counting with WTCON=0x1af39, WTDAT=0xffaf and window
 * mode off. Google's s3c2410_wdt.c at soc/gs 057ab18a9cc0e318538b419eafc565a7fbe1d320
 * reloads WTCNT to feed this timer. Preserve every other inherited setting.
 */
#define pr_fmt(fmt) "shiba-wdt-handoff: " fmt

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/irqflags.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>
#include <linux/soc/samsung/shiba-boot-wdt.h>

#define SHIBA_WDT_BASE		0x10060000
#define SHIBA_WDT_SIZE		0x100
#define SHIBA_WTCON		0x00
#define SHIBA_WTDAT		0x04
#define SHIBA_WTCNT		0x08
#define SHIBA_WTMINCNT		0x10
#define SHIBA_HANDOFF_MS		(CONFIG_SHIBA_BOOT_WDT_HANDOFF_SECONDS * 1000U)
#define SHIBA_FEED_INTERVAL_MS	5000

struct shiba_wdt_state {
	u32 control;
	u32 reload;
	u32 count;
	u32 window;
};

static void __iomem *shiba_wdt_base;
static u64 shiba_wdt_deadline_ms;
static u32 shiba_wdt_last_count;
static unsigned int shiba_wdt_feeds;
static bool shiba_wdt_feed_confirmed;

u64 shiba_boot_wdt_deadline_ns(void)
{
	/* Pair with feed publication before reading the immutable cutoff. */
	if (!smp_load_acquire(&shiba_wdt_feed_confirmed))
		return 0;
	return READ_ONCE(shiba_wdt_deadline_ms) * NSEC_PER_MSEC;
}

static void shiba_wdt_stop_publishing(void)
{
	/* Withdraw before stop logging/unmapping; this is not a reader drain. */
	smp_store_release(&shiba_wdt_feed_confirmed, false);
}

static struct shiba_wdt_state shiba_wdt_read(void)
{
	return (struct shiba_wdt_state) {
		.control = readl(shiba_wdt_base + SHIBA_WTCON),
		.reload = readl(shiba_wdt_base + SHIBA_WTDAT),
		.count = readl(shiba_wdt_base + SHIBA_WTCNT),
		.window = readl(shiba_wdt_base + SHIBA_WTMINCNT),
	};
}

/* Strictly the observed non-windowed boot state, with forward count motion. */
static bool shiba_wdt_can_feed(struct shiba_wdt_state state, u32 previous)
{
	return state.control == 0x0001af39 && state.reload == 0x0000ffaf &&
	       state.window == 0x00008000 && state.count > 0 &&
	       state.count <= state.reload && state.count < previous;
}

static void shiba_wdt_release(void)
{
	shiba_wdt_stop_publishing();
	iounmap(shiba_wdt_base);
	shiba_wdt_base = NULL;
	release_mem_region(SHIBA_WDT_BASE, SHIBA_WDT_SIZE);
}

static void shiba_wdt_feed_work(struct work_struct *work);
static DECLARE_DELAYED_WORK(shiba_wdt_work, shiba_wdt_feed_work);

static void shiba_wdt_feed_work(struct work_struct *work)
{
	struct shiba_wdt_state state;
	u64 now = ktime_to_ms(ktime_get_boottime());
	unsigned long flags;
	unsigned int delay_ms;
	u32 after;

	if (now >= shiba_wdt_deadline_ms)
		goto expired;
	state = shiba_wdt_read();
	if (!shiba_wdt_can_feed(state, shiba_wdt_last_count)) {
		shiba_wdt_stop_publishing();
		pr_warn("stopped: state changed or count not decreasing; feeds=%u control=%08x reload=%08x count=%08x window=%08x\n",
			shiba_wdt_feeds, state.control, state.reload,
			state.count, state.window);
		goto release;
	}
	/* Do not allow ordinary preemption between the deadline check and feed. */
	local_irq_save(flags);
	now = ktime_to_ms(ktime_get_boottime());
	if (now >= shiba_wdt_deadline_ms) {
		local_irq_restore(flags);
		goto expired;
	}
	writel(state.reload, shiba_wdt_base + SHIBA_WTCNT);
	after = readl(shiba_wdt_base + SHIBA_WTCNT);
	local_irq_restore(flags);
	shiba_wdt_feeds++;
	if (after <= state.count || after > state.reload ||
	    after < state.reload - 16) {
		shiba_wdt_stop_publishing();
		pr_warn("stopped: feed readback failed; feeds=%u before=%08x after=%08x\n",
			shiba_wdt_feeds, state.count, after);
		goto release;
	}
	shiba_wdt_last_count = after;
	pr_info("feed=%u uptime_ms=%llu before=%08x after=%08x deadline_ms=%llu\n",
		shiba_wdt_feeds, now, state.count, after, shiba_wdt_deadline_ms);
	/* Publish the initialized cutoff only after verified feed readback. */
	smp_store_release(&shiba_wdt_feed_confirmed, true);
	now = ktime_to_ms(ktime_get_boottime());
	if (now >= shiba_wdt_deadline_ms)
		goto expired;
	delay_ms = min_t(u64, SHIBA_FEED_INTERVAL_MS, shiba_wdt_deadline_ms - now);
	schedule_delayed_work(&shiba_wdt_work, msecs_to_jiffies(delay_ms));
	return;

expired:
	shiba_wdt_stop_publishing();
	pr_info("expired uptime_ms=%llu feeds=%u; inherited watchdog left running\n",
		now, shiba_wdt_feeds);
release:
	shiba_wdt_release();
}

static int __init shiba_boot_wdt_handoff_init(void)
{
	struct shiba_wdt_state first, second;
	struct device_node *np;
	struct resource res;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	np = of_find_compatible_node(NULL, NULL, "google,zuma-cl0-wdt");
	if (!np)
		return -ENODEV;
	if (!of_device_is_available(np)) {
		ret = -ENODEV;
		goto put_node;
	}
	ret = of_address_to_resource(np, 0, &res);
	if (ret)
		goto put_node;
	if (resource_type(&res) != IORESOURCE_MEM ||
	    res.start != SHIBA_WDT_BASE || resource_size(&res) != SHIBA_WDT_SIZE) {
		ret = -EINVAL;
		goto put_node;
	}
	if (!request_mem_region(res.start, resource_size(&res), "shiba-wdt-handoff")) {
		ret = -EBUSY;
		goto put_node;
	}
	shiba_wdt_base = ioremap(res.start, resource_size(&res));
	if (!shiba_wdt_base) {
		release_mem_region(res.start, resource_size(&res));
		ret = -ENOMEM;
		goto put_node;
	}
	of_node_put(np);
	first = shiba_wdt_read();
	msleep(100);
	second = shiba_wdt_read();
	if (!shiba_wdt_can_feed(first, 0x10000) ||
	    !shiba_wdt_can_feed(second, first.count)) {
		pr_warn("refused inherited state: control=%08x reload=%08x window=%08x count=%08x->%08x; no writes\n",
			second.control, second.reload, second.window,
			first.count, second.count);
		shiba_wdt_release();
		return -EINVAL;
	}
	shiba_wdt_last_count = first.count;
	shiba_wdt_deadline_ms = ktime_to_ms(ktime_get_boottime()) + SHIBA_HANDOFF_MS;
	pr_info("armed duration_ms=%u interval_ms=%u; CL0 WTCNT writes only\n",
		SHIBA_HANDOFF_MS, SHIBA_FEED_INTERVAL_MS);
	schedule_delayed_work(&shiba_wdt_work, 0);
	return 0;

put_node:
	of_node_put(np);
	return ret;
}
device_initcall(shiba_boot_wdt_handoff_init);
