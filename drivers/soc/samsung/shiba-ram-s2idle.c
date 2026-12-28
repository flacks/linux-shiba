// SPDX-License-Identifier: GPL-2.0-only
/* Shiba RAM-only s2idle test. No ownership of a physical wake source. */
#define pr_fmt(fmt) "shiba-ram-sleep: " fmt

#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/kobject.h>
#include <linux/of.h>
#include <linux/sched.h>
#include <linux/soc/samsung/shiba.h>
#include <linux/soc/samsung/shiba-boot-wdt.h>
#include <linux/suspend.h>
#include <linux/timekeeping.h>
#include <linux/timer.h>

#define WAKE_MS		2000
#define MAX_ATTEMPTS	3

static struct timer_list wake_timer;
static unsigned int attempts;
static unsigned int wakes;
static bool armed;
static bool entered;
static u64 start_ns;
static u64 fire_ns;
static struct task_struct *owner;

/* The core watchdog may stay live only in this synchronous, bounded test. */
bool shiba_ram_s2idle_active(void)
{
	return pm_suspend_target_state == PM_SUSPEND_TO_IDLE &&
		READ_ONCE(owner) == current;
}

#ifdef CONFIG_SHIBA_RAM_WLAN_INTERLEAVE
bool shiba_ram_wakes_ready(unsigned int expected, bool preparing)
{
	/* Count only completed timer wakes. A failed attempt cannot be
	 * retried as if it were the previous successful stage.
	 */
	if (expected > MAX_ATTEMPTS || READ_ONCE(attempts) != expected ||
	    READ_ONCE(wakes) != expected || READ_ONCE(armed))
		return false;

	if (preparing)
		return shiba_ram_s2idle_active();

	return READ_ONCE(pm_suspend_target_state) == PM_SUSPEND_ON && !READ_ONCE(owner);
}
#elif defined(CONFIG_SHIBA_RAM_WLAN_RESTART)
bool shiba_ram_wakes_ready(void)
{
#ifdef CONFIG_SHIBA_RAM_WLAN_COMPARE
	return !READ_ONCE(wakes) && !READ_ONCE(owner);
#else
	return READ_ONCE(wakes) == MAX_ATTEMPTS && !READ_ONCE(owner);
#endif
}
#endif

/* Leave room for the five-second pm_test delays and a normal restart. */
static bool ram_window_open(void)
{
#ifdef CONFIG_SHIBA_BOOT_WDT_HANDOFF
	return shiba_boot_wdt_deadline_ns() >
		ktime_get_boottime_ns() + 15ULL * NSEC_PER_SEC;
#elif defined(CONFIG_SHIBA_RAM_WLAN_INTERLEAVE)
	/* Two extra station lifetimes precede the last suspend. PID 1
	 * reloads the core watchdog separately before every stage.
	 */
	return ktime_get_boottime_seconds() < 70;
#else
	/* PID 1 owns the watchdog. Its PM callback checks the live counter. */
	return ktime_get_boottime_seconds() < 45;
#endif
}

static ssize_t shiba_ram_wakes_show(struct kobject *kobj,
				   struct kobj_attribute *attr, char *buf)
{
	/* The freezer comparison checks for zero wakes throughout the run. */
	if (!IS_ENABLED(CONFIG_SHIBA_RAM_WLAN_COMPARE) && !ram_window_open())
		return -EAGAIN;

	return sysfs_emit(buf, "%u\n", READ_ONCE(wakes));
}
static struct kobj_attribute wakes_attr = __ATTR_RO(shiba_ram_wakes);

static void wake_timeout(struct timer_list *timer)
{
	WRITE_ONCE(fire_ns, ktime_get_boottime_ns());
	WRITE_ONCE(entered, READ_ONCE(s2idle_state) == S2IDLE_STATE_ENTER);
	pm_system_wakeup();
}

static int ram_begin(void)
{
	/* The comparison never enters device PM, even on a stray suspend. */
	if (IS_ENABLED(CONFIG_SHIBA_RAM_WLAN_COMPARE) ||
	    !ram_window_open() || attempts >= MAX_ATTEMPTS)
		return -EBUSY;

	WRITE_ONCE(owner, current);
	return 0;
}

/* Only the actual idle loop reaches .check, after device suspend_noirq.
 * A spurious wake must not move the deadline forward.
 */
static void ram_check(void)
{
	if (armed)
		return;

	armed = true;
	attempts++;
	entered = false;
	fire_ns = 0;
	start_ns = ktime_get_boottime_ns();
	mod_timer(&wake_timer, jiffies + msecs_to_jiffies(WAKE_MS));
}

static void ram_end(void)
{
	u64 ms;

	WRITE_ONCE(owner, NULL);
	if (!armed)
		return;

	timer_delete_sync(&wake_timer);
	armed = false;
	ms = fire_ns >= start_ns ? div_u64(fire_ns - start_ns, NSEC_PER_MSEC) : 0;
	if (entered && ms >= WAKE_MS - 100 && ms < WAKE_MS + 500)
		WRITE_ONCE(wakes, wakes + 1);

	pr_info("attempt=%u entered=%u elapsed_ms=%llu wakes=%u\n",
		attempts, entered, ms, wakes);
}

static const struct platform_s2idle_ops ram_ops = {
	.begin = ram_begin,
	.check = ram_check,
	.end = ram_end,
};

static int __init shiba_ram_sleep_init(void)
{
	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return -ENODEV;

	timer_setup(&wake_timer, wake_timeout, 0);
	s2idle_set_ops(&ram_ops);
	return sysfs_create_file(kernel_kobj, &wakes_attr.attr);
}
late_initcall(shiba_ram_sleep_init);
