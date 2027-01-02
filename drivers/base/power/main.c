// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/base/power/main.c - Where the driver meets power management.
 *
 * Copyright (c) 2003 Patrick Mochel
 * Copyright (c) 2003 Open Source Development Lab
 *
 * The driver model core calls device_pm_add() when a device is registered.
 * This will initialize the embedded device_pm_info object in the device
 * and add it to the list of power-controlled devices. sysfs entries for
 * controlling device power management will also be added.
 *
 * A separate list is used for keeping track of power info, because the power
 * domain dependencies may differ from the ancestral dependencies that the
 * subsystem list maintains.
 */

#define pr_fmt(fmt) "PM: " fmt
#define dev_fmt pr_fmt

#include <linux/device.h>
#include <linux/export.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/pm-trace.h>
#include <linux/pm_wakeirq.h>
#include <linux/interrupt.h>
#include <linux/sched.h>
#include <linux/sched/debug.h>
#ifdef CONFIG_SHIBA_PHOSH_NOIRQ_TEST
#include <linux/soc/samsung/shiba-noirq.h>
#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
#include <linux/of.h>
#include <linux/platform_device.h>
#endif
#endif
#include <linux/sysctl.h>
#include <linux/async.h>
#include <linux/suspend.h>
#include <linux/freezer.h>
#include <linux/console.h>
#include <trace/events/power.h>
#include <linux/cpufreq.h>
#include <linux/devfreq.h>
#include <linux/thermal.h>
#include <linux/timer.h>
#include <linux/nmi.h>

#include "../base.h"
#include "power.h"

#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "pm."

typedef int (*pm_callback_t)(struct device *);

#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
/* Only wired tests with Wi-Fi off can select driver noirq callbacks. */
enum shiba_callback_id {
	SHIBA_PMU, SHIBA_HSI2C, SHIBA_USI_I2C, SHIBA_USI_SPI,
	SHIBA_AMBA, SHIBA_ODM, SHIBA_UFS_BUS, SHIBA_USB_BUS, SHIBA_NR_CALLBACKS
};

struct shiba_callback_set {
	struct device *devices[SHIBA_NR_CALLBACKS];
	const struct dev_pm_ops *ops[SHIBA_NR_CALLBACKS];
	unsigned int done[2];
	bool failed;
};

#define SHIBA_BUS_MASK GENMASK(SHIBA_USB_BUS, SHIBA_AMBA)
#define SHIBA_SUSPEND_MASK (BIT(SHIBA_PMU) | BIT(SHIBA_HSI2C) | SHIBA_BUS_MASK)
#define SHIBA_RESUME_MASK GENMASK(SHIBA_NR_CALLBACKS - 1, 0)

#endif

/*
 * The entries in the dpm_list list are in a depth first order, simply
 * because children are guaranteed to be discovered after parents, and
 * are inserted at the back of the list on discovery.
 *
 * Since device_pm_add() may be called with a device lock held,
 * we must never try to acquire a device lock while holding
 * dpm_list_mutex.
 */

LIST_HEAD(dpm_list);
static LIST_HEAD(dpm_prepared_list);
static LIST_HEAD(dpm_suspended_list);
static LIST_HEAD(dpm_late_early_list);
static LIST_HEAD(dpm_noirq_list);

static DEFINE_MUTEX(dpm_list_mtx);
static pm_message_t pm_transition;

#ifdef CONFIG_SHIBA_PHOSH_PREPARE_TEST
/* Only one transition can run under system_transition_mutex. */
static struct {
	unsigned long deadline;
	unsigned int prepared, completed;
	unsigned int prepare_calls, complete_calls;
#ifdef CONFIG_SHIBA_PHOSH_DEVPM_TEST
	unsigned int suspended, resumed, direct, syscore;
	unsigned int suspend_calls, resume_calls, seen[2];
	struct task_struct *owner;
	bool resuming;
#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
	unsigned int late, early, late_calls, early_calls, pins_pending;
	unsigned int skipped, late_stop;
	unsigned int sync_preserved, direct_restored;
	int late_error, early_error;
	bool late_checked, early_checked;
	struct device *pins[13];
#ifdef CONFIG_SHIBA_PHOSH_NOIRQ_TEST
	unsigned int noirq, restored, noirq_calls, restore_calls;
#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
	struct shiba_callback_set callbacks;
#endif
	int irqs, masked, unmasked;
#ifdef CONFIG_SHIBA_PHOSH_IRQ_TIMER_TEST
	struct completion timer_done;
	u64 timer_ns;
	unsigned int fired_us, completed_us;
	int still_masked;
#ifdef CONFIG_SHIBA_PHOSH_IDLE_LOOP_TEST
	struct shiba_idle_report idle;
	int idle_masked;
#ifdef CONFIG_SHIBA_PHOSH_POWER_WAKE_TEST
	struct shiba_idle_report power;
	int power_irq, power_masked;
#endif
#endif
#endif
#endif
#endif
#endif
} shiba_dpm;
#endif

static DEFINE_MUTEX(async_wip_mtx);
static int async_error;

/**
 * pm_hibernate_is_recovering - if recovering from hibernate due to error.
 *
 * Used to query if dev_pm_ops.thaw() is called for normal hibernation case or
 * recovering from some error.
 *
 * Return: true for error case, false for normal case.
 */
bool pm_hibernate_is_recovering(void)
{
	return pm_transition.event == PM_EVENT_RECOVER;
}
EXPORT_SYMBOL_GPL(pm_hibernate_is_recovering);

static const char *pm_verb(int event)
{
	switch (event) {
	case PM_EVENT_SUSPEND:
		return "suspend";
	case PM_EVENT_RESUME:
		return "resume";
	case PM_EVENT_FREEZE:
		return "freeze";
	case PM_EVENT_QUIESCE:
		return "quiesce";
	case PM_EVENT_HIBERNATE:
		return "hibernate";
	case PM_EVENT_THAW:
		return "thaw";
	case PM_EVENT_RESTORE:
		return "restore";
	case PM_EVENT_RECOVER:
		return "recover";
	case PM_EVENT_POWEROFF:
		return "poweroff";
	default:
		return "(unknown PM event)";
	}
}

/**
 * device_pm_sleep_init - Initialize system suspend-related device fields.
 * @dev: Device object being initialized.
 */
void device_pm_sleep_init(struct device *dev)
{
	dev->power.is_prepared = false;
	dev->power.is_suspended = false;
	dev->power.is_noirq_suspended = false;
	dev->power.is_late_suspended = false;
	init_completion(&dev->power.completion);
	complete(&dev->power.completion);
	dev->power.wakeup = NULL;
	INIT_LIST_HEAD(&dev->power.entry);
}

/**
 * device_pm_lock - Lock the list of active devices used by the PM core.
 */
void device_pm_lock(void)
{
	mutex_lock(&dpm_list_mtx);
}

/**
 * device_pm_unlock - Unlock the list of active devices used by the PM core.
 */
void device_pm_unlock(void)
{
	mutex_unlock(&dpm_list_mtx);
}

/**
 * device_pm_add - Add a device to the PM core's list of active devices.
 * @dev: Device to add to the list.
 */
void device_pm_add(struct device *dev)
{
	/* Skip PM setup/initialization. */
	if (device_pm_not_required(dev))
		return;

	pr_debug("Adding info for %s:%s\n",
		 dev->bus ? dev->bus->name : "No Bus", dev_name(dev));
	device_pm_check_callbacks(dev);
	mutex_lock(&dpm_list_mtx);
	if (dev->parent && dev->parent->power.is_prepared)
		dev_warn(dev, "parent %s should not be sleeping\n",
			dev_name(dev->parent));
	list_add_tail(&dev->power.entry, &dpm_list);
	dev->power.in_dpm_list = true;
	mutex_unlock(&dpm_list_mtx);
}

/**
 * device_pm_remove - Remove a device from the PM core's list of active devices.
 * @dev: Device to be removed from the list.
 */
void device_pm_remove(struct device *dev)
{
	if (device_pm_not_required(dev))
		return;

	pr_debug("Removing info for %s:%s\n",
		 dev->bus ? dev->bus->name : "No Bus", dev_name(dev));
	complete_all(&dev->power.completion);
	mutex_lock(&dpm_list_mtx);
	list_del_init(&dev->power.entry);
	dev->power.in_dpm_list = false;
	mutex_unlock(&dpm_list_mtx);
	device_wakeup_disable(dev);
	pm_runtime_remove(dev);
	device_pm_check_callbacks(dev);
}

/**
 * device_pm_move_before - Move device in the PM core's list of active devices.
 * @deva: Device to move in dpm_list.
 * @devb: Device @deva should come before.
 */
void device_pm_move_before(struct device *deva, struct device *devb)
{
	pr_debug("Moving %s:%s before %s:%s\n",
		 deva->bus ? deva->bus->name : "No Bus", dev_name(deva),
		 devb->bus ? devb->bus->name : "No Bus", dev_name(devb));
	/* Delete deva from dpm_list and reinsert before devb. */
	list_move_tail(&deva->power.entry, &devb->power.entry);
}

/**
 * device_pm_move_after - Move device in the PM core's list of active devices.
 * @deva: Device to move in dpm_list.
 * @devb: Device @deva should come after.
 */
void device_pm_move_after(struct device *deva, struct device *devb)
{
	pr_debug("Moving %s:%s after %s:%s\n",
		 deva->bus ? deva->bus->name : "No Bus", dev_name(deva),
		 devb->bus ? devb->bus->name : "No Bus", dev_name(devb));
	/* Delete deva from dpm_list and reinsert after devb. */
	list_move(&deva->power.entry, &devb->power.entry);
}

/**
 * device_pm_move_last - Move device to end of the PM core's list of devices.
 * @dev: Device to move in dpm_list.
 */
void device_pm_move_last(struct device *dev)
{
	pr_debug("Moving %s:%s to end of list\n",
		 dev->bus ? dev->bus->name : "No Bus", dev_name(dev));
	list_move_tail(&dev->power.entry, &dpm_list);
}

static ktime_t initcall_debug_start(struct device *dev, void *cb)
{
	if (!pm_print_times_enabled)
		return 0;

	dev_info(dev, "calling %ps @ %i, parent: %s\n", cb,
		 task_pid_nr(current),
		 dev->parent ? dev_name(dev->parent) : "none");
	return ktime_get();
}

static void initcall_debug_report(struct device *dev, ktime_t calltime,
				  void *cb, int error)
{
	ktime_t rettime;

	if (!pm_print_times_enabled)
		return;

	rettime = ktime_get();
	dev_info(dev, "%ps returned %d after %Ld usecs\n", cb, error,
		 (unsigned long long)ktime_us_delta(rettime, calltime));
}

/**
 * dpm_wait - Wait for a PM operation to complete.
 * @dev: Device to wait for.
 * @async: If unset, wait only if the device's power.async_suspend flag is set.
 */
static void dpm_wait(struct device *dev, bool async)
{
	if (!dev)
		return;

	/* Devices with no PM support don't use the completion. */
	if (dev->power.no_pm)
		return;

	if (async || (pm_async_enabled && dev->power.async_suspend))
		wait_for_completion(&dev->power.completion);
}

static int dpm_wait_fn(struct device *dev, void *async_ptr)
{
	dpm_wait(dev, *((bool *)async_ptr));
	return 0;
}

static void dpm_wait_for_children(struct device *dev, bool async)
{
	device_for_each_child(dev, &async, dpm_wait_fn);
}

static void dpm_wait_for_suppliers(struct device *dev, bool async)
{
	struct device_link *link;
	int idx;

	idx = device_links_read_lock();

	/*
	 * If the supplier goes away right after we've checked the link to it,
	 * we'll wait for its completion to change the state, but that's fine,
	 * because the only things that will block as a result are the SRCU
	 * callbacks freeing the link objects for the links in the list we're
	 * walking.
	 */
	dev_for_each_link_to_supplier(link, dev)
		if (READ_ONCE(link->status) != DL_STATE_DORMANT &&
		    !device_link_flag_is_sync_state_only(link->flags))
			dpm_wait(link->supplier, async);

	device_links_read_unlock(idx);
}

static bool dpm_wait_for_superior(struct device *dev, bool async)
{
	struct device *parent;

	/*
	 * If the device is resumed asynchronously and the parent's callback
	 * deletes both the device and the parent itself, the parent object may
	 * be freed while this function is running, so avoid that by reference
	 * counting the parent once more unless the device has been deleted
	 * already (in which case return right away).
	 */
	mutex_lock(&dpm_list_mtx);

	if (!device_pm_initialized(dev)) {
		mutex_unlock(&dpm_list_mtx);
		return false;
	}

	parent = get_device(dev->parent);

	mutex_unlock(&dpm_list_mtx);

	dpm_wait(parent, async);
	put_device(parent);

	dpm_wait_for_suppliers(dev, async);

	/*
	 * If the parent's callback has deleted the device, attempting to resume
	 * it would be invalid, so avoid doing that then.
	 */
	return device_pm_initialized(dev);
}

static void dpm_wait_for_consumers(struct device *dev, bool async)
{
	struct device_link *link;
	int idx;

	idx = device_links_read_lock();

	/*
	 * The status of a device link can only be changed from "dormant" by a
	 * probe, but that cannot happen during system suspend/resume.  In
	 * theory it can change to "dormant" at that time, but then it is
	 * reasonable to wait for the target device anyway (eg. if it goes
	 * away, it's better to wait for it to go away completely and then
	 * continue instead of trying to continue in parallel with its
	 * unregistration).
	 */
	dev_for_each_link_to_consumer(link, dev)
		if (READ_ONCE(link->status) != DL_STATE_DORMANT &&
		    !device_link_flag_is_sync_state_only(link->flags))
			dpm_wait(link->consumer, async);

	device_links_read_unlock(idx);
}

static void dpm_wait_for_subordinate(struct device *dev, bool async)
{
	dpm_wait_for_children(dev, async);
	dpm_wait_for_consumers(dev, async);
}

/**
 * pm_op - Return the PM operation appropriate for given PM event.
 * @ops: PM operations to choose from.
 * @state: PM transition of the system being carried out.
 */
static pm_callback_t pm_op(const struct dev_pm_ops *ops, pm_message_t state)
{
	switch (state.event) {
#if defined(CONFIG_SUSPEND) || defined(CONFIG_SHIBA_PHOSH_DEVPM_TEST)
	case PM_EVENT_SUSPEND:
		return ops->suspend;
	case PM_EVENT_RESUME:
		return ops->resume;
#endif /* CONFIG_SUSPEND */
#ifdef CONFIG_HIBERNATE_CALLBACKS
	case PM_EVENT_FREEZE:
	case PM_EVENT_QUIESCE:
		return ops->freeze;
	case PM_EVENT_POWEROFF:
	case PM_EVENT_HIBERNATE:
		return ops->poweroff;
	case PM_EVENT_THAW:
	case PM_EVENT_RECOVER:
		return ops->thaw;
	case PM_EVENT_RESTORE:
		return ops->restore;
#endif /* CONFIG_HIBERNATE_CALLBACKS */
	}

	return NULL;
}

/**
 * pm_late_early_op - Return the PM operation appropriate for given PM event.
 * @ops: PM operations to choose from.
 * @state: PM transition of the system being carried out.
 *
 * Runtime PM is disabled for @dev while this function is being executed.
 */
static pm_callback_t pm_late_early_op(const struct dev_pm_ops *ops,
				      pm_message_t state)
{
	switch (state.event) {
#if defined(CONFIG_SUSPEND) || defined(CONFIG_SHIBA_PHOSH_LATE_TEST)
	case PM_EVENT_SUSPEND:
		return ops->suspend_late;
	case PM_EVENT_RESUME:
		return ops->resume_early;
#endif /* CONFIG_SUSPEND */
#ifdef CONFIG_HIBERNATE_CALLBACKS
	case PM_EVENT_FREEZE:
	case PM_EVENT_QUIESCE:
		return ops->freeze_late;
	case PM_EVENT_POWEROFF:
	case PM_EVENT_HIBERNATE:
		return ops->poweroff_late;
	case PM_EVENT_THAW:
	case PM_EVENT_RECOVER:
		return ops->thaw_early;
	case PM_EVENT_RESTORE:
		return ops->restore_early;
#endif /* CONFIG_HIBERNATE_CALLBACKS */
	}

	return NULL;
}

/**
 * pm_noirq_op - Return the PM operation appropriate for given PM event.
 * @ops: PM operations to choose from.
 * @state: PM transition of the system being carried out.
 *
 * The driver of @dev will not receive interrupts while this function is being
 * executed.
 */
static pm_callback_t pm_noirq_op(const struct dev_pm_ops *ops, pm_message_t state)
{
	switch (state.event) {
#if defined(CONFIG_SUSPEND) || defined(CONFIG_SHIBA_PHOSH_CALLBACKS_TEST)
	case PM_EVENT_SUSPEND:
		return ops->suspend_noirq;
	case PM_EVENT_RESUME:
		return ops->resume_noirq;
#endif /* CONFIG_SUSPEND */
#ifdef CONFIG_HIBERNATE_CALLBACKS
	case PM_EVENT_FREEZE:
	case PM_EVENT_QUIESCE:
		return ops->freeze_noirq;
	case PM_EVENT_POWEROFF:
	case PM_EVENT_HIBERNATE:
		return ops->poweroff_noirq;
	case PM_EVENT_THAW:
	case PM_EVENT_RECOVER:
		return ops->thaw_noirq;
	case PM_EVENT_RESTORE:
		return ops->restore_noirq;
#endif /* CONFIG_HIBERNATE_CALLBACKS */
	}

	return NULL;
}

static void pm_dev_dbg(struct device *dev, pm_message_t state, const char *info)
{
	dev_dbg(dev, "%s%s%s driver flags: %x\n", info, pm_verb(state.event),
		((state.event & PM_EVENT_SLEEP) && device_may_wakeup(dev)) ?
		", may wakeup" : "", dev->power.driver_flags);
}

static void pm_dev_err(struct device *dev, pm_message_t state, const char *info,
			int error)
{
	dev_err(dev, "failed to %s%s: error %d\n", pm_verb(state.event), info,
		error);
}

static void dpm_show_time(ktime_t starttime, pm_message_t state, int error,
			  const char *info)
{
	ktime_t calltime;
	u64 usecs64;
	int usecs;

	calltime = ktime_get();
	usecs64 = ktime_to_ns(ktime_sub(calltime, starttime));
	do_div(usecs64, NSEC_PER_USEC);
	usecs = usecs64;
	if (usecs == 0)
		usecs = 1;

	pm_pr_dbg("%s%s%s of devices %s after %ld.%03ld msecs\n",
		  info ?: "", info ? " " : "", pm_verb(state.event),
		  error ? "aborted" : "complete",
		  usecs / USEC_PER_MSEC, usecs % USEC_PER_MSEC);
}

static int dpm_run_callback(pm_callback_t cb, struct device *dev,
			    pm_message_t state, const char *info)
{
	ktime_t calltime;
	int error;

	if (!cb)
		return 0;

	calltime = initcall_debug_start(dev, cb);

	pm_dev_dbg(dev, state, info);
	trace_device_pm_callback_start(dev, info, state.event);
	error = cb(dev);
	trace_device_pm_callback_end(dev, error);
	suspend_report_result(dev, cb, error);

	initcall_debug_report(dev, calltime, cb, error);

	return error;
}

#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
/*
 * Mirror the PM core's first applicable middle layer. A domain or bus
 * wrapper can do more than invoke the driver's own method. Refuse any
 * such wrapper before any of the devices lose their interrupts.
 */
static int shiba_noirq_check(struct shiba_callback_set *set, struct device *dev)
{
	static const struct {
		const char *device, *driver, *compatible;
	} allow[] = {
		[SHIBA_PMU] = { "15460000.system-controller", "exynos-pmu", "google,zuma-pmu" },
		[SHIBA_HSI2C] = { "10cb0000.i2c", "exynos5-hsi2c", "google,zuma-hsi2c" },
		[SHIBA_USI_I2C] = { "10cb00c0.usi", "exynos-usi", "google,zuma-usi" },
		[SHIBA_USI_SPI] = { "111d00c0.usi", "exynos-usi", "google,zuma-usi" },
		[SHIBA_AMBA] = { "amba", "simple-pm-bus", "arm,amba-bus" },
		[SHIBA_ODM] = { "odm", "simple-pm-bus", "simple-bus" },
		[SHIBA_UFS_BUS] = { "shiba-ufs-handoff", "simple-pm-bus", "simple-bus" },
		[SHIBA_USB_BUS] = { "shiba-usb-handoff", "simple-pm-bus", "simple-bus" },
	};
	const struct dev_pm_ops *ops = NULL;
	unsigned int i;

	if (dev->power.syscore || dev->power.direct_complete)
		return 0;

	if (dev->pm_domain)
		ops = &dev->pm_domain->ops;
	else if (dev->type && dev->type->pm)
		ops = dev->type->pm;
	else if (dev->class && dev->class->pm)
		ops = dev->class->pm;
	else if (dev->bus)
		ops = dev->bus->pm;
	if (ops && (ops->suspend_noirq || ops->resume_noirq))
		return -EOPNOTSUPP;

	ops = dev->driver ? dev->driver->pm : NULL;
	if (!ops || !(ops->suspend_noirq || ops->resume_noirq))
		return 0;
	if (dev->bus != &platform_bus_type || !dev->of_node || dev_pm_skip_suspend(dev))
		return -ENODEV;

	for (i = 0; i < ARRAY_SIZE(allow); i++) {
		if (strcmp(dev_name(dev), allow[i].device))
			continue;
		if (set->devices[i] || strcmp(dev->driver->name, allow[i].driver) ||
		    !of_device_is_compatible(dev->of_node, allow[i].compatible) ||
		    !ops->resume_noirq ||
		    !!ops->suspend_noirq != !!(SHIBA_SUSPEND_MASK & BIT(i)))
			return -EINVAL;
		/* Only transparent buses take the no-op path in simple-pm-bus. */
		if ((SHIBA_BUS_MASK & BIT(i)) &&
		    (dev_get_drvdata(dev) ||
		     of_property_match_string(dev->of_node, "compatible", allow[i].compatible) != 0))
			return -EINVAL;
		set->devices[i] = dev;
		set->ops[i] = ops;
		return 0;
	}
	return -ENODEV;
}

static bool shiba_noirq_ready(const struct shiba_callback_set *set)
{
	unsigned int i;

	for (i = 0; i < SHIBA_NR_CALLBACKS; i++)
		if (!set->devices[i])
			return false;
	return set->devices[SHIBA_HSI2C]->parent == set->devices[SHIBA_USI_I2C];
}

/* Resume must still unwind every validated device after an earlier error. */
static int shiba_noirq_run(pm_callback_t cb, struct device *dev,
			   pm_message_t state, const char *info)
{
	struct shiba_callback_set *set = &shiba_dpm.callbacks;
	bool resume = state.event == PM_EVENT_RESUME;
	unsigned int i;
	int ret = -EBUSY;

	if (!cb)
		return 0;
	if (current != shiba_dpm.owner || (!resume && state.event != PM_EVENT_SUSPEND))
		goto failed;
	for (i = 0; i < SHIBA_NR_CALLBACKS; i++)
		if (set->devices[i] == dev)
			break;
	if (i == SHIBA_NR_CALLBACKS || !dev->driver || dev->driver->pm != set->ops[i] ||
	    ((SHIBA_BUS_MASK & BIT(i)) && dev_get_drvdata(dev)) ||
	    pm_noirq_op(set->ops[i], state) != cb || (set->done[resume] & BIT(i)))
		goto failed;
	ret = dpm_run_callback(cb, dev, state, info);
	if (!ret) {
		set->done[resume] |= BIT(i);
		return 0;
	}
failed:
	set->failed = true;
	return ret;
}
#endif

#ifdef CONFIG_DPM_WATCHDOG
struct dpm_watchdog {
	struct device		*dev;
	struct task_struct	*tsk;
	struct timer_list	timer;
	bool			fatal;
};

#define DECLARE_DPM_WATCHDOG_ON_STACK(wd) \
	struct dpm_watchdog wd

static bool __read_mostly dpm_watchdog_all_cpu_backtrace;
module_param(dpm_watchdog_all_cpu_backtrace, bool, 0644);
MODULE_PARM_DESC(dpm_watchdog_all_cpu_backtrace,
		 "Backtrace all CPUs on DPM watchdog timeout");

static bool __read_mostly dpm_watchdog_enabled =
				IS_ENABLED(CONFIG_DPM_WATCHDOG_ENABLED);
module_param(dpm_watchdog_enabled, bool, 0644);
MODULE_PARM_DESC(dpm_watchdog_enabled, "Enable DPM watchdog");

static unsigned int __read_mostly dpm_watchdog_timeout = CONFIG_DPM_WATCHDOG_TIMEOUT;
static unsigned int __read_mostly dpm_watchdog_warning_timeout =
						CONFIG_DPM_WATCHDOG_WARNING_TIMEOUT;
static const unsigned int dpm_watchdog_timeout_max = CONFIG_DPM_WATCHDOG_TIMEOUT;

static int proc_dodpm_watchdog_timeout_secs(const struct ctl_table *table,
					    int write, void *buffer,
					    size_t *lenp, loff_t *ppos)
{
	struct ctl_table ctl = *table;
	unsigned int val = dpm_watchdog_timeout;
	int ret;

	ctl.data = &val;
	ret = proc_douintvec_minmax(&ctl, write, buffer, lenp, ppos);
	if (ret || !write)
		return ret;

	if (val < dpm_watchdog_warning_timeout)
		dpm_watchdog_warning_timeout = val;
	dpm_watchdog_timeout = val;

	return 0;
}

static const struct ctl_table dpm_watchdog_sysctls[] = {
	{
		.procname	= "dpm_watchdog_timeout_secs",
		.maxlen		= sizeof(unsigned int),
		.mode		= 0644,
		.proc_handler	= proc_dodpm_watchdog_timeout_secs,
		.extra1		= SYSCTL_ONE,
		.extra2		= (void *)&dpm_watchdog_timeout_max,
	},
	{
		.procname	= "dpm_watchdog_warning_timeout_secs",
		.data		= &dpm_watchdog_warning_timeout,
		.maxlen		= sizeof(unsigned int),
		.mode		= 0644,
		.proc_handler	= proc_douintvec_minmax,
		.extra1		= SYSCTL_ONE,
		.extra2		= (void *)&dpm_watchdog_timeout,
	},
};

static int __init dpm_watchdog_sysctl_init(void)
{
	register_sysctl_init("kernel", dpm_watchdog_sysctls);
	return 0;
}
subsys_initcall(dpm_watchdog_sysctl_init);

/**
 * dpm_watchdog_handler - Driver suspend / resume watchdog handler.
 * @t: The timer that PM watchdog depends on.
 *
 * Called when a driver has timed out suspending or resuming.
 * There's not much we can do here to recover so panic() to
 * capture a crash-dump in pstore.
 */
static void dpm_watchdog_handler(struct timer_list *t)
{
	struct dpm_watchdog *wd = timer_container_of(wd, t, timer);
	struct timer_list *timer = &wd->timer;
	unsigned int time_left;

	if (wd->fatal) {
		unsigned int this_cpu = smp_processor_id();

		dev_emerg(wd->dev, "**** DPM device timeout ****\n");
		show_stack(wd->tsk, NULL, KERN_EMERG);
		if (dpm_watchdog_all_cpu_backtrace)
			trigger_allbutcpu_cpu_backtrace(this_cpu);
		panic("%s %s: unrecoverable failure\n",
			dev_driver_string(wd->dev), dev_name(wd->dev));
	}

	time_left = dpm_watchdog_timeout - dpm_watchdog_warning_timeout;
	dev_warn(wd->dev, "**** DPM device timeout after %u seconds; %u seconds until panic ****\n",
		 dpm_watchdog_warning_timeout, time_left);
	show_stack(wd->tsk, NULL, KERN_WARNING);

	wd->fatal = true;
	mod_timer(timer, jiffies + HZ * time_left);
}

/**
 * dpm_watchdog_set - Enable pm watchdog for given device.
 * @wd: Watchdog. Must be allocated on the stack.
 * @dev: Device to handle.
 */
static void dpm_watchdog_set(struct dpm_watchdog *wd, struct device *dev)
{
	struct timer_list *timer = &wd->timer;

	if (!dpm_watchdog_enabled)
		return;

	wd->dev = dev;
	wd->tsk = current;
	wd->fatal = dpm_watchdog_timeout == dpm_watchdog_warning_timeout;

	timer_setup_on_stack(timer, dpm_watchdog_handler, 0);
	/* use same timeout value for both suspend and resume */
	timer->expires = jiffies + HZ * dpm_watchdog_warning_timeout;
	add_timer(timer);
}

/**
 * dpm_watchdog_clear - Disable suspend/resume watchdog.
 * @wd: Watchdog to disable.
 */
static void dpm_watchdog_clear(struct dpm_watchdog *wd)
{
	struct timer_list *timer = &wd->timer;

	if (!dpm_watchdog_enabled)
		return;

	timer_delete_sync(timer);
	timer_destroy_on_stack(timer);
}
#else
#define DECLARE_DPM_WATCHDOG_ON_STACK(wd)
#define dpm_watchdog_set(x, y)
#define dpm_watchdog_clear(x)
#endif

/*------------------------- Resume routines -------------------------*/

/**
 * dev_pm_skip_resume - System-wide device resume optimization check.
 * @dev: Target device.
 *
 * Return:
 * - %false if the transition under way is RESTORE.
 * - Return value of dev_pm_skip_suspend() if the transition under way is THAW.
 * - The logical negation of %power.must_resume otherwise (that is, when the
 *   transition under way is RESUME).
 */
bool dev_pm_skip_resume(struct device *dev)
{
	if (pm_transition.event == PM_EVENT_RESTORE)
		return false;

	if (pm_transition.event == PM_EVENT_THAW)
		return dev_pm_skip_suspend(dev);

	return !dev->power.must_resume;
}

static bool is_async(struct device *dev)
{
	return dev->power.async_suspend && pm_async_enabled
		&& !pm_trace_is_enabled();
}

static bool __dpm_async(struct device *dev, async_func_t func)
{
	if (dev->power.work_in_progress)
		return true;

	if (!is_async(dev))
		return false;

	dev->power.work_in_progress = true;

	get_device(dev);

	if (async_schedule_dev_nocall(func, dev))
		return true;

	put_device(dev);

	return false;
}

static bool dpm_async_fn(struct device *dev, async_func_t func)
{
	guard(mutex)(&async_wip_mtx);

	return __dpm_async(dev, func);
}

static int dpm_async_with_cleanup(struct device *dev, void *fn)
{
	guard(mutex)(&async_wip_mtx);

	if (!__dpm_async(dev, fn))
		dev->power.work_in_progress = false;

	return 0;
}

static void dpm_async_resume_children(struct device *dev, async_func_t func)
{
	/*
	 * Prevent racing with dpm_clear_async_state() during initial list
	 * walks in dpm_noirq_resume_devices(), dpm_resume_early(), and
	 * dpm_resume().
	 */
	guard(mutex)(&dpm_list_mtx);

	/*
	 * Start processing "async" children of the device unless it's been
	 * started already for them.
	 */
	device_for_each_child(dev, func, dpm_async_with_cleanup);
}

static void dpm_async_resume_subordinate(struct device *dev, async_func_t func)
{
	struct device_link *link;
	int idx;

	dpm_async_resume_children(dev, func);

	idx = device_links_read_lock();

	/* Start processing the device's "async" consumers. */
	dev_for_each_link_to_consumer(link, dev)
		if (READ_ONCE(link->status) != DL_STATE_DORMANT)
			dpm_async_with_cleanup(link->consumer, func);

	device_links_read_unlock(idx);
}

static void dpm_clear_async_state(struct device *dev)
{
	reinit_completion(&dev->power.completion);
	dev->power.work_in_progress = false;
}

static bool dpm_root_device(struct device *dev)
{
	lockdep_assert_held(&dpm_list_mtx);

	/*
	 * Since this function is required to run under dpm_list_mtx, the
	 * list_empty() below will only return true if the device's list of
	 * consumers is actually empty before calling it.
	 */
	return !dev->parent && list_empty(&dev->links.suppliers);
}

static void async_resume_noirq(void *data, async_cookie_t cookie);

/**
 * device_resume_noirq - Execute a "noirq resume" callback for given device.
 * @dev: Device to handle.
 * @state: PM transition of the system being carried out.
 * @async: If true, the device is being resumed asynchronously.
 *
 * The driver of @dev will not receive interrupts while this function is being
 * executed.
 */
static void device_resume_noirq(struct device *dev, pm_message_t state, bool async)
{
	pm_callback_t callback = NULL;
	const char *info = NULL;
	bool skip_resume;
	int error = 0;

	TRACE_DEVICE(dev);
	TRACE_RESUME(0);

	if (dev->power.syscore || dev->power.direct_complete)
		goto Out;

	if (!dev->power.is_noirq_suspended) {
		/*
		 * This means that system suspend has been aborted in the noirq
		 * phase before invoking the noirq suspend callback for the
		 * device, so if device_suspend_late() has left it in suspend,
		 * device_resume_early() should leave it in suspend either in
		 * case the early resume of it depends on the noirq resume that
		 * has not run.
		 */
		if (dev_pm_skip_suspend(dev))
			dev->power.must_resume = false;

		goto Out;
	}

	if (!dpm_wait_for_superior(dev, async))
		goto Out;

	skip_resume = dev_pm_skip_resume(dev);
	/*
	 * If the driver callback is skipped below or by the middle layer
	 * callback and device_resume_early() also skips the driver callback for
	 * this device later, it needs to appear as "suspended" to PM-runtime,
	 * so change its status accordingly.
	 *
	 * Otherwise, the device is going to be resumed, so set its PM-runtime
	 * status to "active" unless its power.smart_suspend flag is clear, in
	 * which case it is not necessary to update its PM-runtime status.
	 */
	if (skip_resume)
		pm_runtime_set_suspended(dev);
	else if (dev_pm_smart_suspend(dev))
		pm_runtime_set_active(dev);

	if (dev->pm_domain) {
		info = "noirq power domain ";
		callback = pm_noirq_op(&dev->pm_domain->ops, state);
	} else if (dev->type && dev->type->pm) {
		info = "noirq type ";
		callback = pm_noirq_op(dev->type->pm, state);
	} else if (dev->class && dev->class->pm) {
		info = "noirq class ";
		callback = pm_noirq_op(dev->class->pm, state);
	} else if (dev->bus && dev->bus->pm) {
		info = "noirq bus ";
		callback = pm_noirq_op(dev->bus->pm, state);
	}
	if (callback)
		goto Run;

	if (skip_resume)
		goto Skip;

	if (dev->driver && dev->driver->pm) {
		info = "noirq driver ";
		callback = pm_noirq_op(dev->driver->pm, state);
	}

Run:
#ifdef CONFIG_SHIBA_PHOSH_NOIRQ_TEST
	if (callback)
		shiba_dpm.restore_calls++;
#endif
#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
	error = shiba_noirq_run(callback, dev, state, info);
#else
	error = dpm_run_callback(callback, dev, state, info);
#endif

Skip:
	dev->power.is_noirq_suspended = false;
#ifdef CONFIG_SHIBA_PHOSH_NOIRQ_TEST
	shiba_dpm.restored++;
#endif

Out:
	complete_all(&dev->power.completion);
	TRACE_RESUME(error);

	if (error) {
		WRITE_ONCE(async_error, error);
		dpm_save_failed_dev(dev_name(dev));
		pm_dev_err(dev, state, async ? " async noirq" : " noirq", error);
	}

	dpm_async_resume_subordinate(dev, async_resume_noirq);
}

static void async_resume_noirq(void *data, async_cookie_t cookie)
{
	struct device *dev = data;

	device_resume_noirq(dev, pm_transition, true);
	put_device(dev);
}

static void dpm_noirq_resume_devices(pm_message_t state)
{
	struct device *dev;
	ktime_t starttime = ktime_get();

	trace_suspend_resume(TPS("dpm_resume_noirq"), state.event, true);

	async_error = 0;
	pm_transition = state;

	mutex_lock(&dpm_list_mtx);

	/*
	 * Start processing "async" root devices upfront so they don't wait for
	 * the "sync" devices they don't depend on.
	 */
	list_for_each_entry(dev, &dpm_noirq_list, power.entry) {
		dpm_clear_async_state(dev);
		if (dpm_root_device(dev))
			dpm_async_with_cleanup(dev, async_resume_noirq);
	}

	while (!list_empty(&dpm_noirq_list)) {
		dev = to_device(dpm_noirq_list.next);
		list_move_tail(&dev->power.entry, &dpm_late_early_list);

		if (!dpm_async_fn(dev, async_resume_noirq)) {
			get_device(dev);

			mutex_unlock(&dpm_list_mtx);

			device_resume_noirq(dev, state, false);

			put_device(dev);

			mutex_lock(&dpm_list_mtx);
		}
	}
	mutex_unlock(&dpm_list_mtx);
	async_synchronize_full();
	dpm_show_time(starttime, state, 0, "noirq");
	if (READ_ONCE(async_error))
		dpm_save_failed_step(SUSPEND_RESUME_NOIRQ);

	trace_suspend_resume(TPS("dpm_resume_noirq"), state.event, false);
}

/**
 * dpm_resume_noirq - Execute "noirq resume" callbacks for all devices.
 * @state: PM transition of the system being carried out.
 *
 * Invoke the "noirq" resume callbacks for all devices in dpm_noirq_list and
 * allow device drivers' interrupt handlers to be called.
 */
void dpm_resume_noirq(pm_message_t state)
{
	dpm_noirq_resume_devices(state);

	resume_device_irqs();
	device_wakeup_disarm_wake_irqs();
}

static void async_resume_early(void *data, async_cookie_t cookie);

#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
static unsigned int shiba_pm_depth(struct device *dev)
{
	unsigned int depth;

	spin_lock_irq(&dev->power.lock);
	depth = dev->power.disable_depth;
	spin_unlock_irq(&dev->power.lock);
	return depth;
}

static int shiba_late_callback(pm_callback_t callback, struct device *dev,
			       pm_message_t state, const char *info, bool resume)
{
	if (!callback)
		return 0;
	if (current != shiba_dpm.owner || !shiba_pinctrl_callback(dev, callback, resume))
		return -EBUSY;
	if (resume)
		shiba_dpm.early_calls++;
	else
		shiba_dpm.late_calls++;
	return dpm_run_callback(callback, dev, state, info);
}
#endif

/**
 * device_resume_early - Execute an "early resume" callback for given device.
 * @dev: Device to handle.
 * @state: PM transition of the system being carried out.
 * @async: If true, the device is being resumed asynchronously.
 *
 * Runtime PM is disabled for @dev while this function is being executed.
 */
static void device_resume_early(struct device *dev, pm_message_t state, bool async)
{
	pm_callback_t callback = NULL;
	const char *info = NULL;
	int error = 0;

	TRACE_DEVICE(dev);
	TRACE_RESUME(0);

	if (dev->power.direct_complete)
		goto Out;

	if (!dev->power.is_late_suspended)
		goto Out;

	if (dev->power.syscore)
		goto Skip;

	if (!dpm_wait_for_superior(dev, async))
		goto Out;

	if (dev->pm_domain) {
		info = "early power domain ";
		callback = pm_late_early_op(&dev->pm_domain->ops, state);
	} else if (dev->type && dev->type->pm) {
		info = "early type ";
		callback = pm_late_early_op(dev->type->pm, state);
	} else if (dev->class && dev->class->pm) {
		info = "early class ";
		callback = pm_late_early_op(dev->class->pm, state);
	} else if (dev->bus && dev->bus->pm) {
		info = "early bus ";
		callback = pm_late_early_op(dev->bus->pm, state);
	}
	if (callback)
		goto Run;

	if (dev_pm_skip_resume(dev))
		goto Skip;

	if (dev->driver && dev->driver->pm) {
		info = "early driver ";
		callback = pm_late_early_op(dev->driver->pm, state);
	}

Run:
#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
	error = shiba_late_callback(callback, dev, state, info, true);
#else
	error = dpm_run_callback(callback, dev, state, info);
#endif

Skip:
	dev->power.is_late_suspended = false;
	pm_runtime_enable(dev);
#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
	shiba_dpm.early++;
	if (shiba_pm_depth(dev) != dev->power.shiba_late_depth)
		error = -EIO;
#endif

Out:
	TRACE_RESUME(error);

	complete_all(&dev->power.completion);

	if (error) {
		WRITE_ONCE(async_error, error);
		dpm_save_failed_dev(dev_name(dev));
		pm_dev_err(dev, state, async ? " async early" : " early", error);
	}

	dpm_async_resume_subordinate(dev, async_resume_early);
}

static void async_resume_early(void *data, async_cookie_t cookie)
{
	struct device *dev = data;

	device_resume_early(dev, pm_transition, true);
	put_device(dev);
}

/**
 * dpm_resume_early - Execute "early resume" callbacks for all devices.
 * @state: PM transition of the system being carried out.
 */
void dpm_resume_early(pm_message_t state)
{
	struct device *dev;
	ktime_t starttime = ktime_get();

	trace_suspend_resume(TPS("dpm_resume_early"), state.event, true);

	async_error = 0;
	pm_transition = state;

	mutex_lock(&dpm_list_mtx);

	/*
	 * Start processing "async" root devices upfront so they don't wait for
	 * the "sync" devices they don't depend on.
	 */
	list_for_each_entry(dev, &dpm_late_early_list, power.entry) {
		dpm_clear_async_state(dev);
		if (dpm_root_device(dev))
			dpm_async_with_cleanup(dev, async_resume_early);
	}

	while (!list_empty(&dpm_late_early_list)) {
		dev = to_device(dpm_late_early_list.next);
		list_move_tail(&dev->power.entry, &dpm_suspended_list);

		if (!dpm_async_fn(dev, async_resume_early)) {
			get_device(dev);

			mutex_unlock(&dpm_list_mtx);

			device_resume_early(dev, state, false);

			put_device(dev);

			mutex_lock(&dpm_list_mtx);
		}
	}
	mutex_unlock(&dpm_list_mtx);
	async_synchronize_full();
	dpm_show_time(starttime, state, 0, "early");
	if (READ_ONCE(async_error))
		dpm_save_failed_step(SUSPEND_RESUME_EARLY);

	trace_suspend_resume(TPS("dpm_resume_early"), state.event, false);
}

/**
 * dpm_resume_start - Execute "noirq" and "early" device callbacks.
 * @state: PM transition of the system being carried out.
 */
void dpm_resume_start(pm_message_t state)
{
	dpm_resume_noirq(state);
	dpm_resume_early(state);
}
EXPORT_SYMBOL_GPL(dpm_resume_start);

static void async_resume(void *data, async_cookie_t cookie);

/**
 * device_resume - Execute "resume" callbacks for given device.
 * @dev: Device to handle.
 * @state: PM transition of the system being carried out.
 * @async: If true, the device is being resumed asynchronously.
 */
static void device_resume(struct device *dev, pm_message_t state, bool async)
{
	pm_callback_t callback = NULL;
	const char *info = NULL;
	int error = 0;
	DECLARE_DPM_WATCHDOG_ON_STACK(wd);

	TRACE_DEVICE(dev);
	TRACE_RESUME(0);

	if (dev->power.syscore)
		goto Complete;

	if (!dev->power.is_suspended)
		goto Complete;

#ifdef CONFIG_SHIBA_PHOSH_DEVPM_TEST
	shiba_dpm.resumed++;
#endif
	dev->power.is_suspended = false;

	if (dev->power.direct_complete) {
		/*
		 * Allow new children to be added under the device after this
		 * point if it has no PM callbacks.
		 */
		if (dev->power.no_pm_callbacks)
			dev->power.is_prepared = false;

		/* Match the pm_runtime_disable() in device_suspend(). */
		pm_runtime_enable(dev);
#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
		if (shiba_pm_depth(dev) != dev->power.shiba_late_depth)
			error = -EIO;
		else
			shiba_dpm.direct_restored++;
#endif
		goto Complete;
	}

	if (!dpm_wait_for_superior(dev, async))
		goto Complete;

	dpm_watchdog_set(&wd, dev);
	device_lock(dev);

	/*
	 * This is a fib.  But we'll allow new children to be added below
	 * a resumed device, even if the device hasn't been completed yet.
	 */
	dev->power.is_prepared = false;

	if (dev->pm_domain) {
		info = "power domain ";
		callback = pm_op(&dev->pm_domain->ops, state);
		goto Driver;
	}

	if (dev->type && dev->type->pm) {
		info = "type ";
		callback = pm_op(dev->type->pm, state);
		goto Driver;
	}

	if (dev->class && dev->class->pm) {
		info = "class ";
		callback = pm_op(dev->class->pm, state);
		goto Driver;
	}

	if (dev->bus) {
		if (dev->bus->pm) {
			info = "bus ";
			callback = pm_op(dev->bus->pm, state);
		} else if (dev->bus->resume) {
			info = "legacy bus ";
			callback = dev->bus->resume;
			goto End;
		}
	}

 Driver:
	if (!callback && dev->driver && dev->driver->pm) {
		info = "driver ";
		callback = pm_op(dev->driver->pm, state);
	}

 End:
#ifdef CONFIG_SHIBA_PHOSH_DEVPM_TEST
	if (callback)
		shiba_dpm.resume_calls++;
#endif
	error = dpm_run_callback(callback, dev, state, info);

	device_unlock(dev);
	dpm_watchdog_clear(&wd);

 Complete:
	complete_all(&dev->power.completion);

	TRACE_RESUME(error);

	if (error) {
		WRITE_ONCE(async_error, error);
		dpm_save_failed_dev(dev_name(dev));
		pm_dev_err(dev, state, async ? " async" : "", error);
	}

	dpm_async_resume_subordinate(dev, async_resume);
}

static void async_resume(void *data, async_cookie_t cookie)
{
	struct device *dev = data;

	device_resume(dev, pm_transition, true);
	put_device(dev);
}

/**
 * dpm_resume - Execute "resume" callbacks for non-sysdev devices.
 * @state: PM transition of the system being carried out.
 *
 * Execute the appropriate "resume" callback for all devices whose status
 * indicates that they are suspended.
 */
void dpm_resume(pm_message_t state)
{
	struct device *dev;
	ktime_t starttime = ktime_get();

	trace_suspend_resume(TPS("dpm_resume"), state.event, true);

	pm_transition = state;
	async_error = 0;

	mutex_lock(&dpm_list_mtx);

	/*
	 * Start processing "async" root devices upfront so they don't wait for
	 * the "sync" devices they don't depend on.
	 */
	list_for_each_entry(dev, &dpm_suspended_list, power.entry) {
		dpm_clear_async_state(dev);
		if (dpm_root_device(dev))
			dpm_async_with_cleanup(dev, async_resume);
	}

	while (!list_empty(&dpm_suspended_list)) {
		dev = to_device(dpm_suspended_list.next);
		list_move_tail(&dev->power.entry, &dpm_prepared_list);

		if (!dpm_async_fn(dev, async_resume)) {
			get_device(dev);

			mutex_unlock(&dpm_list_mtx);

			device_resume(dev, state, false);

			put_device(dev);

			mutex_lock(&dpm_list_mtx);
		}
	}
	mutex_unlock(&dpm_list_mtx);
	async_synchronize_full();
	dpm_show_time(starttime, state, 0, NULL);
	if (READ_ONCE(async_error))
		dpm_save_failed_step(SUSPEND_RESUME);

	cpufreq_resume();
	devfreq_resume();
	trace_suspend_resume(TPS("dpm_resume"), state.event, false);
}

/**
 * device_complete - Complete a PM transition for given device.
 * @dev: Device to handle.
 * @state: PM transition of the system being carried out.
 */
static void device_complete(struct device *dev, pm_message_t state)
{
	void (*callback)(struct device *) = NULL;
	const char *info = NULL;

	if (dev->power.syscore)
		goto out;

	device_lock(dev);

	if (dev->pm_domain) {
		info = "completing power domain ";
		callback = dev->pm_domain->ops.complete;
	} else if (dev->type && dev->type->pm) {
		info = "completing type ";
		callback = dev->type->pm->complete;
	} else if (dev->class && dev->class->pm) {
		info = "completing class ";
		callback = dev->class->pm->complete;
	} else if (dev->bus && dev->bus->pm) {
		info = "completing bus ";
		callback = dev->bus->pm->complete;
	}

	if (!callback && dev->driver && dev->driver->pm) {
		info = "completing driver ";
		callback = dev->driver->pm->complete;
	}

	if (callback) {
		pm_dev_dbg(dev, state, info);
#ifdef CONFIG_SHIBA_PHOSH_PREPARE_TEST
		shiba_dpm.complete_calls++;
#endif
		callback(dev);
	}

	device_unlock(dev);

out:
	/* If enabling runtime PM for the device is blocked, unblock it. */
	pm_runtime_unblock(dev);
	pm_runtime_put(dev);
}

/**
 * dpm_complete - Complete a PM transition for all non-sysdev devices.
 * @state: PM transition of the system being carried out.
 *
 * Execute the ->complete() callbacks for all devices whose PM status is not
 * DPM_ON (this allows new devices to be registered).
 */
void dpm_complete(pm_message_t state)
{
	struct list_head list;

	trace_suspend_resume(TPS("dpm_complete"), state.event, true);

	INIT_LIST_HEAD(&list);
	mutex_lock(&dpm_list_mtx);
	while (!list_empty(&dpm_prepared_list)) {
		struct device *dev = to_device(dpm_prepared_list.prev);

		get_device(dev);
		dev->power.is_prepared = false;
		list_move(&dev->power.entry, &list);

		mutex_unlock(&dpm_list_mtx);

		trace_device_pm_callback_start(dev, "", state.event);
		device_complete(dev, state);
#ifdef CONFIG_SHIBA_PHOSH_PREPARE_TEST
		shiba_dpm.completed++;
#endif
		trace_device_pm_callback_end(dev, 0);

		put_device(dev);

		mutex_lock(&dpm_list_mtx);
	}
	list_splice(&list, &dpm_list);
	mutex_unlock(&dpm_list_mtx);

	/* Start resuming thermal control */
	thermal_pm_complete();
	/* Allow device probing and trigger re-probing of deferred devices */
	device_unblock_probing();
	trace_suspend_resume(TPS("dpm_complete"), state.event, false);
}

/**
 * dpm_resume_end - Execute "resume" callbacks and complete system transition.
 * @state: PM transition of the system being carried out.
 *
 * Execute "resume" callbacks for all devices and complete the PM transition of
 * the system.
 */
void dpm_resume_end(pm_message_t state)
{
	dpm_resume(state);
	pm_restore_gfp_mask();
	dpm_complete(state);
}
EXPORT_SYMBOL_GPL(dpm_resume_end);


/*------------------------- Suspend routines -------------------------*/

static bool dpm_leaf_device(struct device *dev)
{
	struct device *child;

	lockdep_assert_held(&dpm_list_mtx);

	child = device_find_any_child(dev);
	if (child) {
		put_device(child);

		return false;
	}

	/*
	 * Since this function is required to run under dpm_list_mtx, the
	 * list_empty() below will only return true if the device's list of
	 * consumers is actually empty before calling it.
	 */
	return list_empty(&dev->links.consumers);
}

static bool dpm_async_suspend_parent(struct device *dev, async_func_t func)
{
	guard(mutex)(&dpm_list_mtx);

	/*
	 * If the device is suspended asynchronously and the parent's callback
	 * deletes both the device and the parent itself, the parent object may
	 * be freed while this function is running, so avoid that by checking
	 * if the device has been deleted already as the parent cannot be
	 * deleted before it.
	 */
	if (!device_pm_initialized(dev))
		return false;

	/* Start processing the device's parent if it is "async". */
	if (dev->parent)
		dpm_async_with_cleanup(dev->parent, func);

	return true;
}

static void dpm_async_suspend_superior(struct device *dev, async_func_t func)
{
	struct device_link *link;
	int idx;

	if (!dpm_async_suspend_parent(dev, func))
		return;

	idx = device_links_read_lock();

	/* Start processing the device's "async" suppliers. */
	dev_for_each_link_to_supplier(link, dev)
		if (READ_ONCE(link->status) != DL_STATE_DORMANT)
			dpm_async_with_cleanup(link->supplier, func);

	device_links_read_unlock(idx);
}

static void dpm_async_suspend_complete_all(struct list_head *device_list)
{
	struct device *dev;

	guard(mutex)(&async_wip_mtx);

	list_for_each_entry_reverse(dev, device_list, power.entry) {
		/*
		 * In case the device is being waited for and async processing
		 * has not started for it yet, let the waiters make progress.
		 */
		if (!dev->power.work_in_progress)
			complete_all(&dev->power.completion);
	}
}

/**
 * resume_event - Return a "resume" message for given "suspend" sleep state.
 * @sleep_state: PM message representing a sleep state.
 *
 * Return a PM message representing the resume event corresponding to given
 * sleep state.
 */
static pm_message_t resume_event(pm_message_t sleep_state)
{
	switch (sleep_state.event) {
	case PM_EVENT_SUSPEND:
		return PMSG_RESUME;
	case PM_EVENT_FREEZE:
	case PM_EVENT_QUIESCE:
		return PMSG_RECOVER;
	case PM_EVENT_HIBERNATE:
		return PMSG_RESTORE;
	}
	return PMSG_ON;
}

static void dpm_superior_set_must_resume(struct device *dev)
{
	struct device_link *link;
	int idx;

	if (dev->parent)
		dev->parent->power.must_resume = true;

	idx = device_links_read_lock();

	dev_for_each_link_to_supplier(link, dev)
		link->supplier->power.must_resume = true;

	device_links_read_unlock(idx);
}

static void async_suspend_noirq(void *data, async_cookie_t cookie);

/**
 * device_suspend_noirq - Execute a "noirq suspend" callback for given device.
 * @dev: Device to handle.
 * @state: PM transition of the system being carried out.
 * @async: If true, the device is being suspended asynchronously.
 *
 * The driver of @dev will not receive interrupts while this function is being
 * executed.
 */
static void device_suspend_noirq(struct device *dev, pm_message_t state, bool async)
{
	pm_callback_t callback = NULL;
	const char *info = NULL;
	int error = 0;

	TRACE_DEVICE(dev);
	TRACE_SUSPEND(0);

	dpm_wait_for_subordinate(dev, async);

	if (READ_ONCE(async_error))
		goto Complete;

	if (dev->power.syscore || dev->power.direct_complete)
		goto Complete;

#ifdef CONFIG_SHIBA_PHOSH_NOIRQ_TEST
	if (current != shiba_dpm.owner || time_after_eq(jiffies, shiba_dpm.deadline)) {
		WRITE_ONCE(async_error, -EBUSY);
		goto Complete;
	}
#endif
	if (dev->pm_domain) {
		info = "noirq power domain ";
		callback = pm_noirq_op(&dev->pm_domain->ops, state);
	} else if (dev->type && dev->type->pm) {
		info = "noirq type ";
		callback = pm_noirq_op(dev->type->pm, state);
	} else if (dev->class && dev->class->pm) {
		info = "noirq class ";
		callback = pm_noirq_op(dev->class->pm, state);
	} else if (dev->bus && dev->bus->pm) {
		info = "noirq bus ";
		callback = pm_noirq_op(dev->bus->pm, state);
	}
	if (callback)
		goto Run;

	if (dev_pm_skip_suspend(dev))
		goto Skip;

	if (dev->driver && dev->driver->pm) {
		info = "noirq driver ";
		callback = pm_noirq_op(dev->driver->pm, state);
	}

Run:
#ifdef CONFIG_SHIBA_PHOSH_NOIRQ_TEST
	if (callback)
		shiba_dpm.noirq_calls++;
#endif
#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
	error = shiba_noirq_run(callback, dev, state, info);
#else
	error = dpm_run_callback(callback, dev, state, info);
#endif
	if (error) {
		WRITE_ONCE(async_error, error);
		dpm_save_failed_dev(dev_name(dev));
		pm_dev_err(dev, state, async ? " async noirq" : " noirq", error);
		goto Complete;
	}

Skip:
	dev->power.is_noirq_suspended = true;
#ifdef CONFIG_SHIBA_PHOSH_NOIRQ_TEST
	shiba_dpm.noirq++;
#endif

	/*
	 * Devices must be resumed unless they are explicitly allowed to be left
	 * in suspend, but even in that case skipping the resume of devices that
	 * were in use right before the system suspend (as indicated by their
	 * runtime PM usage counters and child counters) would be suboptimal.
	 */
	if (!(dev_pm_test_driver_flags(dev, DPM_FLAG_MAY_SKIP_RESUME) &&
	      dev->power.may_skip_resume) || !pm_runtime_need_not_resume(dev))
		dev->power.must_resume = true;

	if (dev->power.must_resume)
		dpm_superior_set_must_resume(dev);

Complete:
	complete_all(&dev->power.completion);
	TRACE_SUSPEND(error);

	if (error || READ_ONCE(async_error))
		return;

	dpm_async_suspend_superior(dev, async_suspend_noirq);
}

static void async_suspend_noirq(void *data, async_cookie_t cookie)
{
	struct device *dev = data;

	device_suspend_noirq(dev, pm_transition, true);
	put_device(dev);
}

static int dpm_noirq_suspend_devices(pm_message_t state)
{
	ktime_t starttime = ktime_get();
	struct device *dev;
	int error;

	trace_suspend_resume(TPS("dpm_suspend_noirq"), state.event, true);

	pm_transition = state;
	async_error = 0;

	mutex_lock(&dpm_list_mtx);

	/*
	 * Start processing "async" leaf devices upfront so they don't need to
	 * wait for the "sync" devices they don't depend on.
	 */
	list_for_each_entry_reverse(dev, &dpm_late_early_list, power.entry) {
		dpm_clear_async_state(dev);
		if (dpm_leaf_device(dev))
			dpm_async_with_cleanup(dev, async_suspend_noirq);
	}

	while (!list_empty(&dpm_late_early_list)) {
		dev = to_device(dpm_late_early_list.prev);

		list_move(&dev->power.entry, &dpm_noirq_list);

		if (dpm_async_fn(dev, async_suspend_noirq))
			continue;

		get_device(dev);

		mutex_unlock(&dpm_list_mtx);

		device_suspend_noirq(dev, state, false);

		put_device(dev);

		mutex_lock(&dpm_list_mtx);

		if (READ_ONCE(async_error)) {
			dpm_async_suspend_complete_all(&dpm_late_early_list);
			/*
			 * Move all devices to the target list to resume them
			 * properly.
			 */
			list_splice_init(&dpm_late_early_list, &dpm_noirq_list);
			break;
		}
	}

	mutex_unlock(&dpm_list_mtx);

	async_synchronize_full();

	error = READ_ONCE(async_error);
	if (error)
		dpm_save_failed_step(SUSPEND_SUSPEND_NOIRQ);

	dpm_show_time(starttime, state, error, "noirq");
	trace_suspend_resume(TPS("dpm_suspend_noirq"), state.event, false);
	return error;
}

/**
 * dpm_suspend_noirq - Execute "noirq suspend" callbacks for all devices.
 * @state: PM transition of the system being carried out.
 *
 * Prevent device drivers' interrupt handlers from being called and invoke
 * "noirq" suspend callbacks for all non-sysdev devices.
 */
int dpm_suspend_noirq(pm_message_t state)
{
	int ret;

	device_wakeup_arm_wake_irqs();
	suspend_device_irqs();

	ret = dpm_noirq_suspend_devices(state);
	if (ret)
		dpm_resume_noirq(resume_event(state));

	return ret;
}

static void dpm_propagate_wakeup_to_parent(struct device *dev)
{
	struct device *parent = dev->parent;

	if (!parent)
		return;

	spin_lock_irq(&parent->power.lock);

	if (device_wakeup_path(dev) && !parent->power.ignore_children)
		parent->power.wakeup_path = true;

	spin_unlock_irq(&parent->power.lock);
}

static void async_suspend_late(void *data, async_cookie_t cookie);

/**
 * device_suspend_late - Execute a "late suspend" callback for given device.
 * @dev: Device to handle.
 * @state: PM transition of the system being carried out.
 * @async: If true, the device is being suspended asynchronously.
 *
 * Runtime PM is disabled for @dev while this function is being executed.
 */
static void device_suspend_late(struct device *dev, pm_message_t state, bool async)
{
	pm_callback_t callback = NULL;
	const char *info = NULL;
	int error = 0;

	TRACE_DEVICE(dev);
	TRACE_SUSPEND(0);

	dpm_wait_for_subordinate(dev, async);

#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
	if (current != shiba_dpm.owner || time_after_eq(jiffies, shiba_dpm.deadline)) {
		shiba_dpm.late_stop = 1;
		WRITE_ONCE(async_error, -ETIMEDOUT);
	}
#endif
	if (READ_ONCE(async_error))
		goto Complete;

	if (pm_wakeup_pending()) {
#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
		shiba_dpm.late_stop = 2;
#endif
		WRITE_ONCE(async_error, -EBUSY);
		goto Complete;
	}

	if (dev->power.direct_complete) {
#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
		shiba_dpm.skipped++;
#endif
		goto Complete;
	}

#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
	/* disable_depth is three bits. Do not wrap a nested runtime disable. */
	dev->power.shiba_late_depth = shiba_pm_depth(dev);
	if (dev->power.shiba_late_depth == 7 || dev->power.is_late_suspended) {
		shiba_dpm.late_stop = dev->power.is_late_suspended ? 3 : 4;
		WRITE_ONCE(async_error, -EBUSY);
		goto Complete;
	}
#endif
	/*
	 * After this point, any runtime PM operations targeting the device
	 * will fail until the corresponding pm_runtime_enable() call in
	 * device_resume_early().
	 */
	pm_runtime_disable(dev);

	if (dev->power.syscore)
		goto Skip;

	if (dev->pm_domain) {
		info = "late power domain ";
		callback = pm_late_early_op(&dev->pm_domain->ops, state);
	} else if (dev->type && dev->type->pm) {
		info = "late type ";
		callback = pm_late_early_op(dev->type->pm, state);
	} else if (dev->class && dev->class->pm) {
		info = "late class ";
		callback = pm_late_early_op(dev->class->pm, state);
	} else if (dev->bus && dev->bus->pm) {
		info = "late bus ";
		callback = pm_late_early_op(dev->bus->pm, state);
	}
	if (callback)
		goto Run;

	if (dev_pm_skip_suspend(dev))
		goto Skip;

	if (dev->driver && dev->driver->pm) {
		info = "late driver ";
		callback = pm_late_early_op(dev->driver->pm, state);
	}

Run:
#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
	error = shiba_late_callback(callback, dev, state, info, false);
#else
	error = dpm_run_callback(callback, dev, state, info);
#endif
	if (error) {
		WRITE_ONCE(async_error, error);
		dpm_save_failed_dev(dev_name(dev));
		pm_dev_err(dev, state, async ? " async late" : " late", error);
		pm_runtime_enable(dev);
		goto Complete;
	}
	dpm_propagate_wakeup_to_parent(dev);

Skip:
	dev->power.is_late_suspended = true;
#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
	shiba_dpm.late++;
	if (shiba_pm_depth(dev) != dev->power.shiba_late_depth + 1U) {
		shiba_dpm.late_stop = 5;
		WRITE_ONCE(async_error, -EIO);
	}
#endif

Complete:
	TRACE_SUSPEND(error);
	complete_all(&dev->power.completion);

	if (error || READ_ONCE(async_error))
		return;

	dpm_async_suspend_superior(dev, async_suspend_late);
}

static void async_suspend_late(void *data, async_cookie_t cookie)
{
	struct device *dev = data;

	device_suspend_late(dev, pm_transition, true);
	put_device(dev);
}

/**
 * dpm_suspend_late - Execute "late suspend" callbacks for all devices.
 * @state: PM transition of the system being carried out.
 */
int dpm_suspend_late(pm_message_t state)
{
	ktime_t starttime = ktime_get();
	struct device *dev;
	int error;

	trace_suspend_resume(TPS("dpm_suspend_late"), state.event, true);

	pm_transition = state;
	async_error = 0;

	wake_up_all_idle_cpus();

	mutex_lock(&dpm_list_mtx);

	/*
	 * Start processing "async" leaf devices upfront so they don't need to
	 * wait for the "sync" devices they don't depend on.
	 */
	list_for_each_entry_reverse(dev, &dpm_suspended_list, power.entry) {
		dpm_clear_async_state(dev);
		if (dpm_leaf_device(dev))
			dpm_async_with_cleanup(dev, async_suspend_late);
	}

	while (!list_empty(&dpm_suspended_list)) {
		dev = to_device(dpm_suspended_list.prev);

		list_move(&dev->power.entry, &dpm_late_early_list);

		if (dpm_async_fn(dev, async_suspend_late))
			continue;

		get_device(dev);

		mutex_unlock(&dpm_list_mtx);

		device_suspend_late(dev, state, false);

		put_device(dev);

		mutex_lock(&dpm_list_mtx);

		if (READ_ONCE(async_error)) {
			dpm_async_suspend_complete_all(&dpm_suspended_list);
			/*
			 * Move all devices to the target list to resume them
			 * properly.
			 */
			list_splice_init(&dpm_suspended_list, &dpm_late_early_list);
			break;
		}
	}

	mutex_unlock(&dpm_list_mtx);

	async_synchronize_full();

	error = READ_ONCE(async_error);
	if (error) {
		dpm_save_failed_step(SUSPEND_SUSPEND_LATE);
		dpm_resume_early(resume_event(state));
	}
	dpm_show_time(starttime, state, error, "late");
	trace_suspend_resume(TPS("dpm_suspend_late"), state.event, false);
	return error;
}

/**
 * dpm_suspend_end - Execute "late" and "noirq" device suspend callbacks.
 * @state: PM transition of the system being carried out.
 */
int dpm_suspend_end(pm_message_t state)
{
	ktime_t starttime = ktime_get();
	int error;

	error = dpm_suspend_late(state);
	if (error)
		goto out;

	error = dpm_suspend_noirq(state);
	if (error)
		dpm_resume_early(resume_event(state));

out:
	dpm_show_time(starttime, state, error, "end");
	return error;
}
EXPORT_SYMBOL_GPL(dpm_suspend_end);

/**
 * legacy_suspend - Execute a legacy (bus or class) suspend callback for device.
 * @dev: Device to suspend.
 * @state: PM transition of the system being carried out.
 * @cb: Suspend callback to execute.
 * @info: string description of caller.
 */
static int legacy_suspend(struct device *dev, pm_message_t state,
			  int (*cb)(struct device *dev, pm_message_t state),
			  const char *info)
{
	int error;
	ktime_t calltime;

	calltime = initcall_debug_start(dev, cb);

	trace_device_pm_callback_start(dev, info, state.event);
	error = cb(dev, state);
	trace_device_pm_callback_end(dev, error);
	suspend_report_result(dev, cb, error);

	initcall_debug_report(dev, calltime, cb, error);

	return error;
}

static void dpm_clear_superiors_direct_complete(struct device *dev)
{
	struct device_link *link;
	int idx;

	if (dev->parent) {
		spin_lock_irq(&dev->parent->power.lock);
		dev->parent->power.direct_complete = false;
		spin_unlock_irq(&dev->parent->power.lock);
	}

	idx = device_links_read_lock();

	dev_for_each_link_to_supplier(link, dev) {
#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
		/*
		 * Match dpm_wait_for_suppliers(). Sync-only links impose no
		 * PM order. Their supplier may already have disabled runtime
		 * PM for direct completion and still needs the matching enable.
		 */
		if (device_link_flag_is_sync_state_only(link->flags)) {
			if (link->supplier->power.is_suspended &&
			    link->supplier->power.direct_complete)
				shiba_dpm.sync_preserved++;
			continue;
		}
#endif
		spin_lock_irq(&link->supplier->power.lock);
		link->supplier->power.direct_complete = false;
		spin_unlock_irq(&link->supplier->power.lock);
	}

	device_links_read_unlock(idx);
}

static void async_suspend(void *data, async_cookie_t cookie);

/**
 * device_suspend - Execute "suspend" callbacks for given device.
 * @dev: Device to handle.
 * @state: PM transition of the system being carried out.
 * @async: If true, the device is being suspended asynchronously.
 */
static void device_suspend(struct device *dev, pm_message_t state, bool async)
{
	pm_callback_t callback = NULL;
	const char *info = NULL;
	int error = 0;
	DECLARE_DPM_WATCHDOG_ON_STACK(wd);

	TRACE_DEVICE(dev);
	TRACE_SUSPEND(0);

	dpm_wait_for_subordinate(dev, async);

#ifdef CONFIG_SHIBA_PHOSH_DEVPM_TEST
	/* Stop at the next device boundary. Always run the full unwind. */
	if (current != shiba_dpm.owner || time_after_eq(jiffies, shiba_dpm.deadline))
		WRITE_ONCE(async_error, -ETIMEDOUT);
#endif
	if (READ_ONCE(async_error)) {
		dev->power.direct_complete = false;
		goto Complete;
	}

	/*
	 * Wait for possible runtime PM transitions of the device in progress
	 * to complete and if there's a runtime resume request pending for it,
	 * resume it before proceeding with invoking the system-wide suspend
	 * callbacks for it.
	 *
	 * If the system-wide suspend callbacks below change the configuration
	 * of the device, they must disable runtime PM for it or otherwise
	 * ensure that its runtime-resume callbacks will not be confused by that
	 * change in case they are invoked going forward.
	 */
	pm_runtime_barrier(dev);

	if (pm_wakeup_pending()) {
		dev->power.direct_complete = false;
		WRITE_ONCE(async_error, -EBUSY);
		goto Complete;
	}

	if (dev->power.syscore)
		goto Complete;

	/* Avoid direct_complete to let wakeup_path propagate. */
	if (device_may_wakeup(dev) || device_wakeup_path(dev))
		dev->power.direct_complete = false;

	if (dev->power.direct_complete) {
		if (pm_runtime_status_suspended(dev)) {
#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
			dev->power.shiba_late_depth = shiba_pm_depth(dev);
			if (dev->power.shiba_late_depth == 7) {
				dev->power.direct_complete = false;
				WRITE_ONCE(async_error, -EBUSY);
				goto Complete;
			}
#endif
			pm_runtime_disable(dev);
			if (pm_runtime_status_suspended(dev)) {
				pm_dev_dbg(dev, state, "direct-complete ");
				dev->power.is_suspended = true;
#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
				if (shiba_pm_depth(dev) != dev->power.shiba_late_depth + 1U)
					WRITE_ONCE(async_error, -EIO);
#endif
				goto Complete;
			}

			pm_runtime_enable(dev);
		}
		dev->power.direct_complete = false;
	}

	dev->power.may_skip_resume = true;
	dev->power.must_resume = !dev_pm_test_driver_flags(dev, DPM_FLAG_MAY_SKIP_RESUME);

	dpm_watchdog_set(&wd, dev);
	device_lock(dev);

	if (dev->pm_domain) {
		info = "power domain ";
		callback = pm_op(&dev->pm_domain->ops, state);
		goto Run;
	}

	if (dev->type && dev->type->pm) {
		info = "type ";
		callback = pm_op(dev->type->pm, state);
		goto Run;
	}

	if (dev->class && dev->class->pm) {
		info = "class ";
		callback = pm_op(dev->class->pm, state);
		goto Run;
	}

	if (dev->bus) {
		if (dev->bus->pm) {
			info = "bus ";
			callback = pm_op(dev->bus->pm, state);
		} else if (dev->bus->suspend) {
			pm_dev_dbg(dev, state, "legacy bus ");
			error = legacy_suspend(dev, state, dev->bus->suspend,
						"legacy bus ");
			goto End;
		}
	}

 Run:
	if (!callback && dev->driver && dev->driver->pm) {
		info = "driver ";
		callback = pm_op(dev->driver->pm, state);
	}

#ifdef CONFIG_SHIBA_PHOSH_DEVPM_TEST
	if (callback)
		shiba_dpm.suspend_calls++;
#endif
	error = dpm_run_callback(callback, dev, state, info);

 End:
	if (!error) {
		dev->power.is_suspended = true;
		if (device_may_wakeup(dev))
			dev->power.wakeup_path = true;

		dpm_propagate_wakeup_to_parent(dev);
		dpm_clear_superiors_direct_complete(dev);
	}

	device_unlock(dev);
	dpm_watchdog_clear(&wd);

 Complete:
#ifdef CONFIG_SHIBA_PHOSH_DEVPM_TEST
	if (dev->power.syscore) {
		shiba_dpm.syscore++;
	} else if (dev->power.is_suspended) {
		shiba_dpm.suspended++;
		if (dev->power.direct_complete)
			shiba_dpm.direct++;
	}
#endif
	if (error) {
		WRITE_ONCE(async_error, error);
		dpm_save_failed_dev(dev_name(dev));
		pm_dev_err(dev, state, async ? " async" : "", error);
	}

	complete_all(&dev->power.completion);
	TRACE_SUSPEND(error);

	if (error || READ_ONCE(async_error))
		return;

	dpm_async_suspend_superior(dev, async_suspend);
}

static void async_suspend(void *data, async_cookie_t cookie)
{
	struct device *dev = data;

	device_suspend(dev, pm_transition, true);
	put_device(dev);
}

/**
 * dpm_suspend - Execute "suspend" callbacks for all non-sysdev devices.
 * @state: PM transition of the system being carried out.
 */
int dpm_suspend(pm_message_t state)
{
	ktime_t starttime = ktime_get();
	struct device *dev;
	int error;

	trace_suspend_resume(TPS("dpm_suspend"), state.event, true);
	might_sleep();

	devfreq_suspend();
	cpufreq_suspend();

	pm_transition = state;
	async_error = 0;

	mutex_lock(&dpm_list_mtx);

	/*
	 * Start processing "async" leaf devices upfront so they don't need to
	 * wait for the "sync" devices they don't depend on.
	 */
	list_for_each_entry_reverse(dev, &dpm_prepared_list, power.entry) {
		dpm_clear_async_state(dev);
		if (dpm_leaf_device(dev))
			dpm_async_with_cleanup(dev, async_suspend);
	}

	while (!list_empty(&dpm_prepared_list)) {
		dev = to_device(dpm_prepared_list.prev);

		list_move(&dev->power.entry, &dpm_suspended_list);

		if (dpm_async_fn(dev, async_suspend))
			continue;

		get_device(dev);

		mutex_unlock(&dpm_list_mtx);

		device_suspend(dev, state, false);

		put_device(dev);

		mutex_lock(&dpm_list_mtx);

		if (READ_ONCE(async_error)) {
			dpm_async_suspend_complete_all(&dpm_prepared_list);
			/*
			 * Move all devices to the target list to resume them
			 * properly.
			 */
			list_splice_init(&dpm_prepared_list, &dpm_suspended_list);
			break;
		}
	}

	mutex_unlock(&dpm_list_mtx);

	async_synchronize_full();

	error = READ_ONCE(async_error);
	if (error)
		dpm_save_failed_step(SUSPEND_SUSPEND);

	dpm_show_time(starttime, state, error, NULL);
	trace_suspend_resume(TPS("dpm_suspend"), state.event, false);
	return error;
}

static bool device_prepare_smart_suspend(struct device *dev)
{
	struct device_link *link;
	bool ret = true;
	int idx;

	/*
	 * The "smart suspend" feature is enabled for devices whose drivers ask
	 * for it and for devices without PM callbacks.
	 *
	 * However, if "smart suspend" is not enabled for the device's parent
	 * or any of its suppliers that take runtime PM into account, it cannot
	 * be enabled for the device either.
	 */
	if (!dev->power.no_pm_callbacks &&
	    !dev_pm_test_driver_flags(dev, DPM_FLAG_SMART_SUSPEND))
		return false;

	if (dev->parent && !dev_pm_smart_suspend(dev->parent) &&
	    !dev->parent->power.ignore_children && !pm_runtime_blocked(dev->parent))
		return false;

	idx = device_links_read_lock();

	dev_for_each_link_to_supplier(link, dev) {
		if (!device_link_test(link, DL_FLAG_PM_RUNTIME))
			continue;

		if (!dev_pm_smart_suspend(link->supplier) &&
		    !pm_runtime_blocked(link->supplier)) {
			ret = false;
			break;
		}
	}

	device_links_read_unlock(idx);

	return ret;
}

/**
 * device_prepare - Prepare a device for system power transition.
 * @dev: Device to handle.
 * @state: PM transition of the system being carried out.
 *
 * Execute the ->prepare() callback(s) for given device.  No new children of the
 * device may be registered after this function has returned.
 */
static int device_prepare(struct device *dev, pm_message_t state)
{
	int (*callback)(struct device *) = NULL;
	bool smart_suspend;
	int ret = 0;

	/*
	 * If a device's parent goes into runtime suspend at the wrong time,
	 * it won't be possible to resume the device.  To prevent this we
	 * block runtime suspend here, during the prepare phase, and allow
	 * it again during the complete phase.
	 */
	pm_runtime_get_noresume(dev);
	/*
	 * If runtime PM is disabled for the device at this point and it has
	 * never been enabled so far, it should not be enabled until this system
	 * suspend-resume cycle is complete, so prepare to trigger a warning on
	 * subsequent attempts to enable it.
	 */
	smart_suspend = !pm_runtime_block_if_disabled(dev);

	if (dev->power.syscore)
		return 0;

#ifdef CONFIG_SHIBA_PHOSH_PREPARE_TEST
	if (!device_trylock(dev)) {
		pm_runtime_unblock(dev);
		pm_runtime_put(dev);
		return -EBUSY;
	}
#else
	device_lock(dev);
#endif

	dev->power.wakeup_path = false;
	dev->power.out_band_wakeup = false;

	if (dev->power.no_pm_callbacks)
		goto unlock;

	if (dev->pm_domain)
		callback = dev->pm_domain->ops.prepare;
	else if (dev->type && dev->type->pm)
		callback = dev->type->pm->prepare;
	else if (dev->class && dev->class->pm)
		callback = dev->class->pm->prepare;
	else if (dev->bus && dev->bus->pm)
		callback = dev->bus->pm->prepare;

	if (!callback && dev->driver && dev->driver->pm)
		callback = dev->driver->pm->prepare;

	if (callback) {
#ifdef CONFIG_SHIBA_PHOSH_PREPARE_TEST
		shiba_dpm.prepare_calls++;
#endif
		ret = callback(dev);
	}

unlock:
	device_unlock(dev);

	if (ret < 0) {
		suspend_report_result(dev, callback, ret);
		pm_runtime_unblock(dev);
		pm_runtime_put(dev);
		return ret;
	}
	/* Do not enable "smart suspend" for devices with disabled runtime PM. */
	if (smart_suspend)
		smart_suspend = device_prepare_smart_suspend(dev);

	spin_lock_irq(&dev->power.lock);

	dev->power.smart_suspend = smart_suspend;
	/*
	 * A positive return value from ->prepare() means "this device appears
	 * to be runtime-suspended and its state is fine, so if it really is
	 * runtime-suspended, you can leave it in that state provided that you
	 * will do the same thing with all of its descendants".  This only
	 * applies to suspend transitions, however.
	 */
	dev->power.direct_complete = state.event == PM_EVENT_SUSPEND &&
		(ret > 0 || dev->power.no_pm_callbacks) &&
		!dev_pm_test_driver_flags(dev, DPM_FLAG_NO_DIRECT_COMPLETE);

	spin_unlock_irq(&dev->power.lock);

	return 0;
}

/**
 * dpm_prepare - Prepare all non-sysdev devices for a system PM transition.
 * @state: PM transition of the system being carried out.
 *
 * Execute the ->prepare() callback(s) for all devices.
 */
int dpm_prepare(pm_message_t state)
{
	int error = 0;

	trace_suspend_resume(TPS("dpm_prepare"), state.event, true);

	/*
	 * Give a chance for the known devices to complete their probes, before
	 * disable probing of devices. This sync point is important at least
	 * at boot time + hibernation restore.
	 */
	wait_for_device_probe();
	/*
	 * It is unsafe if probing of devices will happen during suspend or
	 * hibernation and system behavior will be unpredictable in this case.
	 * So, let's prohibit device's probing here and defer their probes
	 * instead. The normal behavior will be restored in dpm_complete().
	 */
	device_block_probing();
	/* Suspend thermal control. */
	thermal_pm_prepare();

	mutex_lock(&dpm_list_mtx);
	while (!list_empty(&dpm_list) && !error) {
		struct device *dev = to_device(dpm_list.next);

#ifdef CONFIG_SHIBA_PHOSH_PREPARE_TEST
		if (time_after_eq(jiffies, shiba_dpm.deadline)) {
			error = -ETIMEDOUT;
			break;
		}
#endif
		get_device(dev);

		mutex_unlock(&dpm_list_mtx);

		trace_device_pm_callback_start(dev, "", state.event);
		error = device_prepare(dev, state);
		trace_device_pm_callback_end(dev, error);

		mutex_lock(&dpm_list_mtx);

		if (!error) {
#ifdef CONFIG_SHIBA_PHOSH_PREPARE_TEST
			shiba_dpm.prepared++;
#endif
			dev->power.is_prepared = true;
			if (!list_empty(&dev->power.entry))
				list_move_tail(&dev->power.entry, &dpm_prepared_list);
		} else if (error == -EAGAIN && !IS_ENABLED(CONFIG_SHIBA_PHOSH_PREPARE_TEST)) {
			error = 0;
		} else {
			dev_info(dev, "not prepared for power transition: code %d\n",
				 error);
		}

		mutex_unlock(&dpm_list_mtx);

		put_device(dev);

		mutex_lock(&dpm_list_mtx);
	}
	mutex_unlock(&dpm_list_mtx);
	trace_suspend_resume(TPS("dpm_prepare"), state.event, false);
	return error;
}

#ifdef CONFIG_SHIBA_PHOSH_PREPARE_TEST
#if !defined(CONFIG_SHIBA_PHOSH_SCSI_TEST) || defined(CONFIG_SUSPEND) || \
	defined(CONFIG_HIBERNATE_CALLBACKS) || defined(CONFIG_HOTPLUG_CPU)
#error "Shiba device preparation requires the isolated handheld SCSI test"
#endif

#ifdef CONFIG_SHIBA_PHOSH_DEVPM_TEST
/* A single owner must see each retained driver once per direction. */
int shiba_dpm_mark(enum shiba_dpm_path path, bool resume)
{
	if (READ_ONCE(shiba_dpm.owner) != current || resume != shiba_dpm.resuming ||
	    (unsigned int)path >= SHIBA_DPM_PATHS || (shiba_dpm.seen[resume] & BIT(path)))
		return -EBUSY;
	shiba_dpm.seen[resume] |= BIT(path);
	return 0;
}

#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
/* Synchronous resume must visit the same pin controllers in reverse. */
int shiba_dpm_pinctrl(struct device *dev, bool resume)
{
	unsigned int i, n = shiba_dpm.pins_pending;

	if (current != shiba_dpm.owner || shiba_dpm.resuming ||
	    dev->power.is_late_suspended != resume)
		return -EBUSY;
	if (resume) {
		if (!n || shiba_dpm.pins[n - 1] != dev)
			return -EIO;
		shiba_dpm.pins[--shiba_dpm.pins_pending] = NULL;
		return 0;
	}
	if (n == ARRAY_SIZE(shiba_dpm.pins))
		return -EBUSY;
	for (i = 0; i < n; i++)
		if (shiba_dpm.pins[i] == dev)
			return -EBUSY;
	shiba_dpm.pins[shiba_dpm.pins_pending++] = dev;
	return 0;
}

#ifdef CONFIG_SHIBA_PHOSH_IRQ_TIMER_TEST
static void shiba_dpm_timer_fire(struct timer_list *timer)
{
	WRITE_ONCE(shiba_dpm.timer_ns, ktime_get_boottime_ns());
	complete(&shiba_dpm.timer_done);
}

/* Enter each timed wait only with the entire suspend pass complete. */
static bool shiba_dpm_wait_ready(void)
{
#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
	return !shiba_dpm.callbacks.failed && shiba_dpm.noirq_calls == 6 &&
	       shiba_dpm.callbacks.done[0] == SHIBA_SUSPEND_MASK &&
	       !shiba_dpm.restore_calls && !shiba_dpm.callbacks.done[1];
#else
	return !shiba_dpm.noirq_calls;
#endif
}

static int shiba_dpm_timer_wait(void)
{
	struct timer_list timer;
	unsigned long done;
	u64 start, fired, end;

	/* Leave room for the timeout and resume inside the device PM deadline. */
	if (shiba_dpm.masked != shiba_dpm.irqs || !shiba_dpm_wait_ready() ||
	    shiba_dpm.noirq + shiba_dpm.syscore != shiba_dpm.late ||
	    time_after_eq(jiffies + msecs_to_jiffies(750), shiba_dpm.deadline))
		return -EIO;

	init_completion(&shiba_dpm.timer_done);
	timer_setup_on_stack(&timer, shiba_dpm_timer_fire, 0);
	start = ktime_get_boottime_ns();
	/* Allow for the fraction of the current tick already elapsed. */
	mod_timer(&timer, jiffies + msecs_to_jiffies(200) + 1);
	done = wait_for_completion_timeout(&shiba_dpm.timer_done, msecs_to_jiffies(500));
	/* A callback can race a timeout. Drain it before the stack unwinds. */
	timer_delete_sync(&timer);
	timer_destroy_on_stack(&timer);
	end = ktime_get_boottime_ns();
	fired = READ_ONCE(shiba_dpm.timer_ns);
	shiba_dpm.still_masked = shiba_dpm_irqs(true);
	if (!done || fired < start + 200 * NSEC_PER_MSEC || end < fired ||
	    end - start >= 500 * NSEC_PER_MSEC || shiba_dpm.still_masked != shiba_dpm.irqs)
		return -EIO;

	shiba_dpm.fired_us = (fired - start) / NSEC_PER_USEC;
	shiba_dpm.completed_us = (end - start) / NSEC_PER_USEC;
	return 0;
}
#endif

#ifdef CONFIG_SHIBA_PHOSH_POWER_WAKE_TEST
static int shiba_dpm_power_cycle(void)
{
	unsigned long start, elapsed;
	int ret;

	if (!shiba_dpm_wait_ready())
		return -EIO;
	if (time_after_eq(jiffies + msecs_to_jiffies(750), shiba_dpm.deadline))
		return -ETIMEDOUT;
#ifdef CONFIG_SHIBA_PHOSH_DOMAIN_TEST
	shiba_dpm.power.domains_entry = shiba_pmu_domains();
#ifdef CONFIG_SHIBA_PHOSH_RATE_TEST
	shiba_rate_mark(SHIBA_RATE_ENTRY);
#endif
	if (shiba_dpm.power.domains_entry < 0)
		return -EIO;
#endif
	start = jiffies;
#ifdef CONFIG_SHIBA_PHOSH_WFI_TEST
	shiba_wfi_mark(true);
#endif
	ret = shiba_dpm_power_wait(shiba_dpm.power_irq, &shiba_dpm.power);
#ifdef CONFIG_SHIBA_PHOSH_WFI_TEST
	shiba_wfi_mark(false);
#endif
	elapsed = jiffies - start;
#ifdef CONFIG_SHIBA_PHOSH_DOMAIN_TEST
	/* The timer has been joined and the device interrupts remain masked. */
	shiba_dpm.power.domains_exit = shiba_pmu_domains();
#ifdef CONFIG_SHIBA_PHOSH_RATE_TEST
	shiba_rate_mark(SHIBA_RATE_EXIT);
#endif
	if (shiba_dpm.power.domains_exit < 0 || shiba_dpm.power.domains_timer < 0 ||
	    !shiba_dpm.power.tickless || !shiba_dpm.power.fallback)
		ret = -EIO;
#endif
	/* Exclude only this bounded wait from the two-second device budget. */
	if (elapsed > msecs_to_jiffies(SHIBA_PHOSH_POWER_WAIT_MS +
				       SHIBA_PHOSH_POWER_MARGIN_MS))
		return -ETIMEDOUT;
	shiba_dpm.deadline += elapsed;
	shiba_dpm.power_masked = shiba_dpm_irqs(true);
	if (shiba_dpm.power_masked != shiba_dpm.irqs)
		return -EIO;
#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
	/* A timer cannot satisfy a key request or vice versa. */
	if (!ret && shiba_dpm.power.fallback == shiba_phosh_power_requested())
		return -EIO;
#endif
	return ret;
}
#endif

#ifdef CONFIG_SHIBA_PHOSH_NOIRQ_TEST
/* Exercise IRQ suspension and check the list walk in both directions. */
static int shiba_dpm_noirq_cycle(void)
{
	struct device *dev;
	int ret = -EBUSY;

	mutex_lock(&dpm_list_mtx);
	list_for_each_entry(dev, &dpm_late_early_list, power.entry) {
		if (dev->power.wakeirq || dev->power.is_noirq_suspended) {
			mutex_unlock(&dpm_list_mtx);
			return -EBUSY;
		}
#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
		if (shiba_noirq_check(&shiba_dpm.callbacks, dev)) {
			dev_warn(dev, "unexpected noirq callback on %s\n", dev_driver_string(dev));
			mutex_unlock(&dpm_list_mtx);
			return -EBUSY;
		}
#endif
	}
	mutex_unlock(&dpm_list_mtx);
#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
	if (!shiba_noirq_ready(&shiba_dpm.callbacks)) {
		pr_warn("shiba-callbacks: incomplete device inventory\n");
		return -ENODEV;
	}
#endif

	if (shiba_tcpm_quiesce(true))
		return -EBUSY;
#ifdef CONFIG_SHIBA_PHOSH_POWER_WAKE_TEST
	shiba_dpm.power_irq = shiba_dpm_power_arm();
	if (shiba_dpm.power_irq <= 0)
		goto out;
#endif
	shiba_dpm.irqs = shiba_dpm_irqs(false);
#ifdef CONFIG_SHIBA_PHOSH_POWER_WAKE_TEST
	if (shiba_dpm.irqs != 13)
		goto out;
#endif
	if (shiba_dpm.irqs <= 0 || time_after_eq(jiffies, shiba_dpm.deadline))
		goto out;

	ret = dpm_suspend_noirq(PMSG_SUSPEND);
	/* On failure the core has already resumed devices and interrupts. */
	if (!ret) {
		shiba_dpm.masked = shiba_dpm_irqs(true);
#ifdef CONFIG_SHIBA_PHOSH_IRQ_TIMER_TEST
		ret = shiba_dpm_timer_wait();
#endif
#ifdef CONFIG_SHIBA_PHOSH_IDLE_LOOP_TEST
		if (!ret && (!shiba_dpm_wait_ready() ||
			     time_after_eq(jiffies + msecs_to_jiffies(750), shiba_dpm.deadline)))
			ret = -EIO;
		if (!ret) {
			ret = shiba_dpm_idle_wait(&shiba_dpm.idle);
			shiba_dpm.idle_masked = shiba_dpm_irqs(true);
			if (shiba_dpm.idle_masked != shiba_dpm.irqs)
				ret = -EIO;
		}
#endif
#ifdef CONFIG_SHIBA_PHOSH_POWER_WAKE_TEST
		if (!ret)
			ret = shiba_dpm_power_cycle();
#endif
		dpm_resume_noirq(PMSG_RESUME);
	}
	shiba_dpm.unmasked = shiba_dpm_irqs(false);
	if (READ_ONCE(async_error) || shiba_dpm.noirq + shiba_dpm.syscore != shiba_dpm.late ||
	    shiba_dpm.restored != shiba_dpm.noirq ||
#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
	    shiba_dpm.callbacks.failed || shiba_dpm.noirq_calls != 6 ||
	    shiba_dpm.restore_calls != 8 ||
	    shiba_dpm.callbacks.done[0] != SHIBA_SUSPEND_MASK ||
	    shiba_dpm.callbacks.done[1] != SHIBA_RESUME_MASK ||
#else
	    shiba_dpm.noirq_calls || shiba_dpm.restore_calls ||
#endif
	    shiba_dpm.masked != shiba_dpm.irqs ||
	    shiba_dpm.unmasked != shiba_dpm.irqs)
		ret = -EIO;
out:
#ifdef CONFIG_SHIBA_PHOSH_POWER_WAKE_TEST
	if (shiba_dpm.power_irq > 0 && shiba_dpm_power_disarm())
		ret = -EIO;
	if (pm_wakeup_irq() || pm_wakeup_pending())
		ret = -EIO;
#endif
	if (shiba_tcpm_quiesce(false))
		ret = -EIO;
	return ret;
}
#endif

static int shiba_dpm_late_cycle(bool (*check)(void *, bool), void *context)
{
	int ret = dpm_suspend_late(PMSG_SUSPEND);

	shiba_dpm.late_error = ret;
	/* dpm_suspend_late() already runs early resume on failure. */
	if (!ret) {
		shiba_dpm.late_checked = check(context, true);
		if (shiba_dpm.late + shiba_dpm.direct != shiba_dpm.prepared ||
		    shiba_dpm.skipped != shiba_dpm.direct ||
		    shiba_dpm.pins_pending != ARRAY_SIZE(shiba_dpm.pins) ||
		    shiba_dpm.late_calls != shiba_dpm.pins_pending || !shiba_dpm.late_checked)
			ret = -EIO;
#ifdef CONFIG_SHIBA_PHOSH_NOIRQ_TEST
		if (!ret)
			ret = shiba_dpm_noirq_cycle();
#endif
		dpm_resume_early(PMSG_RESUME);
	}
	/* Normal resume resets async_error. Sample it before returning. */
	shiba_dpm.early_error = READ_ONCE(async_error);
	shiba_dpm.early_checked = check(context, true);
	if (shiba_dpm.early_error || shiba_dpm.early != shiba_dpm.late ||
	    shiba_dpm.pins_pending || shiba_dpm.early_calls != shiba_dpm.late_calls ||
	    !shiba_dpm.early_checked)
		ret = -EIO;
	return ret;
}
#endif

int shiba_dpm_cycle(bool (*check)(void *, bool), void *context)
{
	unsigned int all = BIT(SHIBA_DPM_PATHS) - 1;
	int ret;
#ifdef CONFIG_SHIBA_PHOSH_DOMAIN_TEST
	int domains_before, domains_after;
#endif

	lockdep_assert_held(&system_transition_mutex);
	if (!pm_freezing || !pm_nosig_freezing || READ_ONCE(pm_async_enabled) ||
	    shiba_dpm.owner || shiba_dpm.resuming || !shiba_dpm.prepared)
		return -EBUSY;

#ifdef CONFIG_SHIBA_PHOSH_DOMAIN_TEST
	domains_before = shiba_pmu_domains();
#ifdef CONFIG_SHIBA_PHOSH_RATE_TEST
	shiba_rate_mark(SHIBA_RATE_BEFORE);
#endif
	if (domains_before < 0)
		return domains_before;
#endif
	WRITE_ONCE(shiba_dpm.owner, current);
	console_suspend_all();
	pm_restrict_gfp_mask();
	ret = dpm_suspend(PMSG_SUSPEND);
	if (!ret && (shiba_dpm.suspended + shiba_dpm.syscore != shiba_dpm.prepared ||
		     shiba_dpm.seen[0] != all || !check(context, true)))
		ret = -EIO;
#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
	if (!ret)
		ret = shiba_dpm_late_cycle(check, context);
#endif

	/* Even a failed suspend moves the unvisited entries to the resume list. */
	shiba_dpm.resuming = true;
	dpm_resume(PMSG_RESUME);
#ifdef CONFIG_SHIBA_PHOSH_DOMAIN_TEST
	domains_after = shiba_pmu_domains();
#ifdef CONFIG_SHIBA_PHOSH_RATE_TEST
	shiba_rate_mark(SHIBA_RATE_AFTER);
#endif
	if (domains_after < 0)
		ret = -EIO;
#endif
	if (READ_ONCE(async_error) || shiba_dpm.resumed != shiba_dpm.suspended ||
	    shiba_dpm.seen[1] != shiba_dpm.seen[0] || !check(context, false))
		ret = -EIO;
	pm_restore_gfp_mask();
	console_resume_all();
	WRITE_ONCE(shiba_dpm.owner, NULL);
#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
	if (shiba_dpm.direct_restored != shiba_dpm.direct)
		ret = -EIO;
	if (ret) {
#ifdef CONFIG_SHIBA_PHOSH_POWER_WAKE_TEST
		pr_warn("shiba-dpm: power-check=%d entered=%u fallback=%u returned_us=%u masked=%d\n",
			shiba_dpm.power_irq, shiba_dpm.power.entered, shiba_dpm.power.fallback,
			shiba_dpm.power.returned_us, shiba_dpm.power_masked);
#endif
#ifdef CONFIG_SHIBA_PHOSH_IDLE_LOOP_TEST
		pr_warn("shiba-dpm: idle-check=%u/%u entered=%u fallback=%u irqs=%d\n",
			shiba_dpm.idle.fired_us, shiba_dpm.idle.returned_us,
			shiba_dpm.idle.entered, shiba_dpm.idle.fallback, shiba_dpm.idle_masked);
#endif
#ifdef CONFIG_SHIBA_PHOSH_NOIRQ_TEST
		pr_warn("shiba-dpm: irq-check=%d/%d/%d devices=%u/%u\n",
			shiba_dpm.irqs, shiba_dpm.masked, shiba_dpm.unmasked,
			shiba_dpm.noirq, shiba_dpm.restored);
#endif
		pr_warn("shiba-dpm: restored=%u sync=%u\n",
			shiba_dpm.direct_restored, shiba_dpm.sync_preserved);
		pr_warn("shiba-dpm: reject=%d prepared=%u suspended=%u resumed=%u direct=%u skipped=%u endpoints=%x/%x\n",
			ret, shiba_dpm.prepared, shiba_dpm.suspended, shiba_dpm.resumed,
			shiba_dpm.direct, shiba_dpm.skipped, shiba_dpm.seen[0], shiba_dpm.seen[1]);
		pr_warn("shiba-dpm: stop=%u errors=%d/%d entries=%u/%u calls=%u/%u pending=%u ufs=%d/%d\n",
			shiba_dpm.late_stop, shiba_dpm.late_error, shiba_dpm.early_error,
			shiba_dpm.late, shiba_dpm.early, shiba_dpm.late_calls,
			shiba_dpm.early_calls, shiba_dpm.pins_pending,
			shiba_dpm.late_checked, shiba_dpm.early_checked);
	}
#endif
	if (ret)
		return ret;
#ifdef CONFIG_SHIBA_PHOSH_IRQ_TIMER_TEST
	pr_info("shiba-dpm: timer_ms=%u fired_us=%u completed_us=%u still_masked=%u\n",
		200U, shiba_dpm.fired_us, shiba_dpm.completed_us, shiba_dpm.still_masked);
#endif
#ifdef CONFIG_SHIBA_PHOSH_IDLE_LOOP_TEST
	pr_info("shiba-dpm: idle_ms=%u fired_us=%u returned_us=%u entered=%u fallback=%u masked=%u\n",
		200U, shiba_dpm.idle.fired_us, shiba_dpm.idle.returned_us,
		shiba_dpm.idle.entered, shiba_dpm.idle.fallback, shiba_dpm.idle_masked);
#endif
#ifdef CONFIG_SHIBA_PHOSH_POWER_WAKE_TEST
	pr_info("shiba-dpm: power_irq=%u entered=%u fallback=%u returned_us=%u masked=%u\n",
		shiba_dpm.power_irq, shiba_dpm.power.entered, shiba_dpm.power.fallback,
		shiba_dpm.power.returned_us, shiba_dpm.power_masked);
#ifdef CONFIG_SHIBA_PHOSH_TICK_TEST
	{
		const unsigned int *n = shiba_dpm.power.timer_irqs;

		pr_info("shiba-dpm: tickless=%u arch_timer_irqs=%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
			shiba_dpm.power.tickless, n[0], n[1], n[2], n[3], n[4],
			n[5], n[6], n[7], n[8]);
	}
#ifdef CONFIG_SHIBA_PHOSH_DOMAIN_TEST
	pr_info("shiba-dpm: domains=%02x,%02x,%02x,%02x,%02x\n",
		domains_before, shiba_dpm.power.domains_entry, shiba_dpm.power.domains_timer,
		shiba_dpm.power.domains_exit, domains_after);
#endif
#endif
#endif
#ifdef CONFIG_SHIBA_PHOSH_NOIRQ_TEST
#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
	pr_info("shiba-callbacks: pmu=1/1 i2c=1/1 usi=2 buses=4/4\n");
#endif
	pr_info("shiba-dpm: noirq=%u restored=%u suspend_noirq=%u resume_noirq=%u\n",
		shiba_dpm.noirq, shiba_dpm.restored,
		shiba_dpm.noirq_calls, shiba_dpm.restore_calls);
	pr_info("shiba-dpm: irqs=%u masked=%u unmasked=%u\n",
		shiba_dpm.irqs, shiba_dpm.masked, shiba_dpm.unmasked);
#endif
#ifdef CONFIG_SHIBA_PHOSH_LATE_TEST
	pr_info("shiba-dpm: direct_restored=%u sync_preserved=%u\n",
		shiba_dpm.direct_restored, shiba_dpm.sync_preserved);
	pr_info("shiba-dpm: late=%u early=%u late_calls=%u early_calls=%u pinctrl=%u\n",
		shiba_dpm.late, shiba_dpm.early, shiba_dpm.late_calls, shiba_dpm.early_calls,
		(unsigned int)ARRAY_SIZE(shiba_dpm.pins));
#endif
	pr_info("shiba-dpm: suspended=%u resumed=%u suspend_calls=%u resume_calls=%u direct=%u syscore=%u\n",
		shiba_dpm.suspended, shiba_dpm.resumed, shiba_dpm.suspend_calls,
		shiba_dpm.resume_calls, shiba_dpm.direct, shiba_dpm.syscore);
	return 0;
}
#endif

/*
 * Check the live UFS driver's reference across the PM core transition.
 * No driver or queue locks may be held when blocking probes. The deadline
 * limits the walk between callbacks, not the duration of a callback.
 */
int shiba_dpm_rehearse(struct device *host, const bool *held)
{
	int ret;

	lockdep_assert_held(&system_transition_mutex);
	if (!pm_freezing || !pm_nosig_freezing || !mutex_is_locked(&system_transition_mutex) ||
	    READ_ONCE(*held) || host->power.is_prepared)
		return -EBUSY;

	memset(&shiba_dpm, 0, sizeof(shiba_dpm));
#if defined(CONFIG_SHIBA_PHOSH_GPU_METER_TEST) || defined(CONFIG_SHIBA_PHOSH_MAIN_METER_TEST)
	/* ACPM may sleep. Bracket the entire transition outside UFS locks. */
	ret = shiba_rail_meter_start();
	if (ret)
		return ret;
#endif
	shiba_dpm.deadline = jiffies + msecs_to_jiffies(2000);
	ret = dpm_prepare(PMSG_SUSPEND);
	if (!ret && (!host->power.is_prepared || !READ_ONCE(*held)))
		ret = -EIO;

#ifdef CONFIG_SHIBA_PHOSH_DEVPM_TEST
	/* On success the caller owns completion after releasing all queues. */
	if (!ret)
		return 0;
#endif
	return shiba_dpm_finish(host, held, ret);
}

int shiba_dpm_finish(struct device *host, const bool *held, int ret)
{
#if defined(CONFIG_SHIBA_PHOSH_GPU_METER_TEST) || defined(CONFIG_SHIBA_PHOSH_MAIN_METER_TEST)
	struct shiba_rail_sample rails;
#endif
#ifdef CONFIG_SHIBA_PHOSH_DEVPM_TEST
	if (!ret && (!READ_ONCE(*held) || !shiba_dpm.resuming))
		ret = -EIO;
#endif
	/* Restore probing, thermal control and every partial success. */
	dpm_complete(PMSG_RESUME);
#if defined(CONFIG_SHIBA_PHOSH_GPU_METER_TEST) || defined(CONFIG_SHIBA_PHOSH_MAIN_METER_TEST)
	if (shiba_rail_meter_stop(ret ? NULL : &rails))
		return -EIO;
#endif
	if (ret)
		return ret;
	if (host->power.is_prepared || READ_ONCE(*held) ||
	    shiba_dpm.prepared != shiba_dpm.completed || !shiba_dpm.prepare_calls ||
	    !shiba_dpm.complete_calls || time_after_eq(jiffies, shiba_dpm.deadline))
		return -EIO;

#ifdef CONFIG_SHIBA_PHOSH_MAIN_METER_TEST
	pr_info("shiba-dpm: main_meter=%llu,%u,%llu,%llu,%llu,%llu\n",
		rails.elapsed_us, rails.count, rails.mif, rails.cpucl0,
		rails.vdd_int, rails.cpucl0_m);
#elif defined(CONFIG_SHIBA_PHOSH_GPU_METER_TEST)
	pr_info("shiba-dpm: gpu_meter=%llu,%u,%llu,%llu,%llu\n",
		rails.elapsed_us, rails.count, rails.g3d, rails.l2, rails.aoc);
#endif
	pr_info("shiba-dpm: prepared=%u completed=%u prepare_calls=%u complete_calls=%u\n",
		shiba_dpm.prepared, shiba_dpm.completed,
		shiba_dpm.prepare_calls, shiba_dpm.complete_calls);
	return 0;
}
#endif

/**
 * dpm_suspend_start - Prepare devices for PM transition and suspend them.
 * @state: PM transition of the system being carried out.
 *
 * Prepare all non-sysdev devices for system PM transition and execute "suspend"
 * callbacks for them.
 */
int dpm_suspend_start(pm_message_t state)
{
	ktime_t starttime = ktime_get();
	int error;

	error = dpm_prepare(state);
	if (error)
		dpm_save_failed_step(SUSPEND_PREPARE);
	else {
		pm_restrict_gfp_mask();
		error = dpm_suspend(state);
	}

	dpm_show_time(starttime, state, error, "start");
	return error;
}
EXPORT_SYMBOL_GPL(dpm_suspend_start);

void __suspend_report_result(const char *function, struct device *dev, void *fn, int ret)
{
	if (ret)
		dev_err(dev, "%s(): %ps returns %d\n", function, fn, ret);
}
EXPORT_SYMBOL_GPL(__suspend_report_result);

/**
 * device_pm_wait_for_dev - Wait for suspend/resume of a device to complete.
 * @subordinate: Device that needs to wait for @dev.
 * @dev: Device to wait for.
 */
int device_pm_wait_for_dev(struct device *subordinate, struct device *dev)
{
	dpm_wait(dev, subordinate->power.async_suspend);
	return async_error;
}
EXPORT_SYMBOL_GPL(device_pm_wait_for_dev);

/**
 * dpm_for_each_dev - device iterator.
 * @data: data for the callback.
 * @fn: function to be called for each device.
 *
 * Iterate over devices in dpm_list, and call @fn for each device,
 * passing it @data.
 */
void dpm_for_each_dev(void *data, void (*fn)(struct device *, void *))
{
	struct device *dev;

	if (!fn)
		return;

	device_pm_lock();
	list_for_each_entry(dev, &dpm_list, power.entry)
		fn(dev, data);
	device_pm_unlock();
}
EXPORT_SYMBOL_GPL(dpm_for_each_dev);

static bool pm_ops_is_empty(const struct dev_pm_ops *ops)
{
	if (!ops)
		return true;

	return !ops->prepare &&
	       !ops->suspend &&
	       !ops->suspend_late &&
	       !ops->suspend_noirq &&
	       !ops->resume_noirq &&
	       !ops->resume_early &&
	       !ops->resume &&
	       !ops->complete;
}

void device_pm_check_callbacks(struct device *dev)
{
	unsigned long flags;

	spin_lock_irqsave(&dev->power.lock, flags);
	dev->power.no_pm_callbacks =
		(!dev->bus || (pm_ops_is_empty(dev->bus->pm) &&
		 !dev->bus->suspend && !dev->bus->resume)) &&
		(!dev->class || pm_ops_is_empty(dev->class->pm)) &&
		(!dev->type || pm_ops_is_empty(dev->type->pm)) &&
		(!dev->pm_domain || pm_ops_is_empty(&dev->pm_domain->ops)) &&
		(!dev->driver || (pm_ops_is_empty(dev->driver->pm) &&
		 !dev->driver->suspend && !dev->driver->resume));
	spin_unlock_irqrestore(&dev->power.lock, flags);
}

bool dev_pm_skip_suspend(struct device *dev)
{
	return dev_pm_smart_suspend(dev) && pm_runtime_status_suspended(dev);
}
