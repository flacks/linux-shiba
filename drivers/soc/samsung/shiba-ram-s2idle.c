// SPDX-License-Identifier: GPL-2.0-only
/* Shiba RAM-only s2idle tests with a bounded timer on every attempt. */
#define pr_fmt(fmt) "shiba-ram-sleep: " fmt

#include <linux/init.h>
#include <linux/irq.h>
#include <linux/jiffies.h>
#include <linux/kobject.h>
#include <linux/of.h>
#include <linux/sched.h>
#include <linux/soc/samsung/shiba.h>
#include <linux/soc/samsung/shiba-core8.h>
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
#elif defined(CONFIG_SHIBA_RAM_TOUCH_POWER_WAKE)
	/* Begin before 200 s, resume by 230 s and allow a 15 s tap. */
	return ktime_get_boottime_seconds() < 250;
#elif defined(CONFIG_SHIBA_RAM_TOUCH_IRQ)
	/* The final tap wait is bounded separately by the test consumer. */
	return ktime_get_boottime_seconds() < 52;
#elif IS_ENABLED(CONFIG_SHIBA_RAM_SPI_HOST)
	/* Both SPI host checks use the short timer without a human wait. */
	return ktime_get_boottime_seconds() < 30;
#elif defined(CONFIG_SHIBA_RAM_SIDE_KEYS)
	/* PID 1 keeps CL0 fed while waiting for a person to start the
	 * key test. Allow time to read the results after its fallback.
	 */
	return ktime_get_boottime_seconds() < 230;
#elif defined(CONFIG_SHIBA_RAM_WLAN_INTERLEAVE)
	/* Two extra station lifetimes precede the last suspend. PID 1
	 * reloads the core watchdog separately before every stage.
	 */
	return ktime_get_boottime_seconds() < 70;
#elif defined(CONFIG_SHIBA_RAM_USB_MANAGED)
	/*
	 * Allow the 180 s operator wait, 25 s replug and remaining PM
	 * controls. PID 1 feeds CL0 during the wait and before each stage.
	 */
	return ktime_get_boottime_seconds() < 300;
#else
	/* PID 1 owns the watchdog. Its PM callback checks the live counter. */
	return ktime_get_boottime_seconds() < 45;
#endif
}

#if defined(CONFIG_SHIBA_RAM_ACPM_READ) || defined(CONFIG_SHIBA_RAM_ACPM_MFD)
/* Only the single-threaded test init may submit a sleeping IPC request.
 * An interrupted attempt must never advance the read window.
 */
bool shiba_ram_acpm_ready(unsigned int step)
{
	return current->pid == 1 && step <= 2 && ram_window_open() &&
		READ_ONCE(pm_suspend_target_state) == PM_SUSPEND_ON &&
		!READ_ONCE(owner) && !READ_ONCE(armed) &&
		READ_ONCE(attempts) == step && READ_ONCE(wakes) == step;
}
#endif

static ssize_t shiba_ram_wakes_show(struct kobject *kobj,
				   struct kobj_attribute *attr, char *buf)
{
	/* The freezer comparison checks for zero wakes throughout the run. */
	if (!IS_ENABLED(CONFIG_SHIBA_RAM_WLAN_COMPARE) && !ram_window_open())
		return -EAGAIN;

	return sysfs_emit(buf, "%u\n", READ_ONCE(wakes));
}
static struct kobj_attribute wakes_attr = __ATTR_RO(shiba_ram_wakes);

#ifdef CONFIG_SHIBA_RAM_CORE8_TEST
static ssize_t shiba_core8_store(struct kobject *kobj, struct kobj_attribute *attr,
				 const char *buf, size_t count)
{
	int ret;

	if (current->pid != 1 || count != 4 || memcmp(buf, "pair", 4) ||
	    attempts != MAX_ATTEMPTS || wakes != MAX_ATTEMPTS || owner || armed ||
	    pm_suspend_target_state != PM_SUSPEND_ON || ktime_get_boottime_seconds() > 40)
		return -EPERM;
	ret = shiba_core8_run();
	return ret ? ret : count;
}
static struct kobj_attribute core8_attr = __ATTR_WO(shiba_core8);
#endif

#ifdef CONFIG_SHIBA_RAM_KEY_WAKE
#define POWER_MS	22000

static unsigned int key_irq;
static unsigned int matched_irq;
static bool key_enabled;
static u64 edge_ns;

static bool ram_power_attempt(unsigned int attempt)
{
#ifdef CONFIG_SHIBA_RAM_TOUCH_POWER_WAKE
	return attempt == 2;
#else
	return attempt == 2 && !IS_ENABLED(CONFIG_SHIBA_RAM_SPI_HOST);
#endif
}

/* The callback runs under the child descriptor lock. The IRQ core
 * keeps chained parents live during s2idle, so no PMU writes are needed.
 */
int shiba_ram_key_set_wake(unsigned int irq, bool on)
{
	if (!irq)
		return -EINVAL;
	if (on) {
		if (!shiba_ram_s2idle_active() || key_irq || !ram_power_attempt(attempts + 1) ||
		    wakes != 1)
			return -EBUSY;
		WRITE_ONCE(key_irq, irq);
	} else if (!key_enabled || irq != key_irq) {
		return -EINVAL;
	}
	WRITE_ONCE(key_enabled, on);
	return 0;
}

bool shiba_ram_key_resume(void)
{
	return shiba_ram_s2idle_active() && armed && ram_power_attempt(attempts);
}

/* Observe the Power parent before generic_handle_domain_irq() clears
 * IRQD_WAKEUP_ARMED. Reject early presses and interrupts during resume.
 */
void shiba_ram_key_edge(unsigned int irq)
{
	struct irq_data *data;

	if (!irq || !READ_ONCE(key_enabled) || irq != READ_ONCE(key_irq) ||
	    READ_ONCE(s2idle_state) != S2IDLE_STATE_ENTER)
		return;
	data = irq_get_irq_data(irq);
	if (data && irqd_is_wakeup_armed(data))
		cmpxchg(&edge_ns, 0ULL, ktime_get_boottime_ns());
}

static int ram_key_prepare_late(void)
{
	struct irq_data *data;

	if (!ram_power_attempt(attempts + 1))
		return key_enabled || key_irq ? -EBUSY : 0;
	if (!key_enabled || !key_irq)
		return -ENXIO;
	data = irq_get_irq_data(key_irq);
	return data && irqd_is_wakeup_armed(data) ? 0 : -EBUSY;
}

static ssize_t shiba_ram_key_irq_show(struct kobject *kobj,
				      struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(matched_irq));
}
static struct kobj_attribute key_irq_attr = __ATTR_RO(shiba_ram_key_irq);
#endif

static void wake_timeout(struct timer_list *timer)
{
	WRITE_ONCE(fire_ns, ktime_get_boottime_ns());
	WRITE_ONCE(entered, READ_ONCE(s2idle_state) == S2IDLE_STATE_ENTER);
	pm_system_wakeup();
}

static int ram_begin(void)
{
#ifdef CONFIG_SHIBA_RAM_KEY_WAKE
	/* Only PID 1 can run these two attempts. Only the Power trial
	 * allows an extended wait for a person between attempts.
	 */
	if (current->pid != 1 || attempts >= 2 || attempts != wakes ||
	    key_irq || ktime_get_boottime_seconds() >= (ram_power_attempt(attempts + 1) ? 200 : 12))
		return -EBUSY;
#else
	/* The side key profile qualifies runtime IRQs while awake only. */
	if (IS_ENABLED(CONFIG_SHIBA_RAM_SIDE_KEYS))
		return -EBUSY;
#endif

	/* The comparison never enters device PM, even on a stray suspend. */
	if (IS_ENABLED(CONFIG_SHIBA_RAM_WLAN_COMPARE) ||
	    !ram_window_open() || attempts >= MAX_ATTEMPTS)
		return -EBUSY;

#ifdef CONFIG_SHIBA_RAM_DISPLAY
	if (shiba_ram_display_blank())
		return -EIO;
	pr_info("display blank dbv=0\n");
#endif
	WRITE_ONCE(owner, current);
	return 0;
}

/* Only the actual idle loop reaches .check, after device suspend_noirq.
 * A spurious wake must not move the deadline forward.
 */
static void ram_check(void)
{
	unsigned int timeout = WAKE_MS;

	if (armed)
		return;

	armed = true;
	attempts++;
	entered = false;
	fire_ns = 0;
#ifdef CONFIG_SHIBA_RAM_KEY_WAKE
	if (ram_power_attempt(attempts))
		timeout = POWER_MS;
#endif
	start_ns = ktime_get_boottime_ns();
	mod_timer(&wake_timer, jiffies + msecs_to_jiffies(timeout));
}

static void ram_end(void)
{
	bool timer_wake;
	u64 ms;
#ifdef CONFIG_SHIBA_RAM_DISPLAY
	int dbv;
#endif

	WRITE_ONCE(owner, NULL);
	if (armed)
		timer_delete_sync(&wake_timer);
#ifdef CONFIG_SHIBA_RAM_DISPLAY
	/* Unwind a partial blank even when suspend never reached idle. */
	dbv = shiba_ram_display_restore();
	if (dbv < 0) {
		armed = false;
		return;
	}
	pr_info("display restore dbv=%d\n", dbv);
#endif
	if (!armed)
		return;
	armed = false;
	ms = fire_ns >= start_ns ? div_u64(fire_ns - start_ns, NSEC_PER_MSEC) : 0;
	timer_wake = entered && ms >= WAKE_MS - 100 && ms < WAKE_MS + 500;
#ifdef CONFIG_SHIBA_RAM_KEY_WAKE
	timer_wake = timer_wake && !ram_power_attempt(attempts) && !pm_wakeup_irq();
	if (ram_power_attempt(attempts)) {
		unsigned int wake_irq = pm_wakeup_irq();
		u64 edge = READ_ONCE(edge_ns);

		entered = edge && edge >= start_ns;
		if (entered)
			ms = div_u64(edge - start_ns, NSEC_PER_MSEC);
		if (entered && !fire_ns && !key_enabled && ms < POWER_MS &&
		    key_irq && wake_irq == key_irq) {
			WRITE_ONCE(matched_irq, key_irq);
			WRITE_ONCE(wakes, 2);
		}
		pr_info("power irq=%u wake_irq=%u idle=%u fallback=%u\n",
			key_irq, wake_irq, entered, !!fire_ns);
	}
#endif
	if (timer_wake)
		WRITE_ONCE(wakes, wakes + 1);

	pr_info("attempt=%u entered=%u elapsed_ms=%llu wakes=%u\n",
		attempts, entered, ms, wakes);
}

static const struct platform_s2idle_ops ram_ops = {
	.begin = ram_begin,
#ifdef CONFIG_SHIBA_RAM_KEY_WAKE
	.prepare_late = ram_key_prepare_late,
#endif
	.check = ram_check,
	.end = ram_end,
};

static int __init shiba_ram_sleep_init(void)
{
#ifdef CONFIG_SHIBA_RAM_KEY_WAKE
	int ret;
#endif

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return -ENODEV;

	timer_setup(&wake_timer, wake_timeout, 0);
	s2idle_set_ops(&ram_ops);
#ifdef CONFIG_SHIBA_RAM_CORE8_TEST
	if (sysfs_create_file(kernel_kobj, &core8_attr.attr))
		return -ENODEV;
#endif
#ifdef CONFIG_SHIBA_RAM_KEY_WAKE
	ret = sysfs_create_file(kernel_kobj, &key_irq_attr.attr);
	if (ret)
		return ret;
#endif
	return sysfs_create_file(kernel_kobj, &wakes_attr.attr);
}
late_initcall(shiba_ram_sleep_init);
