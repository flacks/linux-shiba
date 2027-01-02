// SPDX-License-Identifier: GPL-2.0-only
/* One CPU 8 core-only admission after a matching timer handoff on Shiba. */
#define pr_fmt(fmt) "shiba-core8: " fmt

#include <linux/completion.h>
#include <linux/cpu.h>
#include <linux/cpu_pm.h>
#include <linux/cpuidle.h>
#include <linux/hrtimer.h>
#include <linux/irq.h>
#include <linux/kernel_stat.h>
#include <linux/of_address.h>
#include <linux/regmap.h>
#include <linux/sched/idle.h>
#include <linux/soc/samsung/exynos-pmu.h>
#include <linux/soc/samsung/shiba-core8.h>
#include <linux/tick.h>
#include <linux/workqueue.h>

#include <clocksource/arm_arch_timer.h>
#include <trace/events/ipi.h>
#include <asm/smp_plat.h>
#include <asm/sysreg.h>
#include "exynos-pmu.h"

#define PMU_BASE	0x15460000
#define ALLOW_C2	0x0800
#define CORE_HINT	0x0880
#define CORE_STATUS	0x1604
#define CLUSTER_STATUS	0x1704
#define MS		NSEC_PER_MSEC
#define TARGET_DELAY	(108 * MS)

struct power {
	u32 gate, hint, core, cluster;
};

struct trial {
	bool live, released, claimed, grant, rescued, local;
	struct work_struct target_work, lead_work;
	struct hrtimer target, lead, rescue;
	struct completion request, done, checked;
	s64 park, deadline, start, sample, send, returned, fire;
	int observer, sender, target_cpu, timer_irq;
	unsigned int sends, timer_count, pending;
	unsigned int choices, handoffs, exact;
	unsigned int leads, candidates;
	int owner;
	unsigned int before;
	s64 last, left, first[5];
	struct power mid, after;
	struct shiba_core8_call call;
	int rc, enter, exit;
};

/* Static storage remains valid even on a deadline miss or late IPI. */
static struct trial control, test;
static struct trial *active;
static atomic_t spent = ATOMIC_INIT(0);

static struct power power_read(void)
{
	return (struct power) {
		.gate = readl(pmu_base_addr + ALLOW_C2),
		.hint = readl(pmu_base_addr + CORE_HINT),
		.core = readl(pmu_base_addr + CORE_STATUS) & 1,
		.cluster = readl(pmu_base_addr + CLUSTER_STATUS) & 1,
	};
}

static bool power_ok(struct power p, bool asleep)
{
	return p.gate == asleep && p.hint == asleep && p.core == !asleep && p.cluster;
}

/* The isolated kernel has no other writers. Never clear an unexpected word.
 * Include partial firmware failures in the same readback and cleanup path.
 */
static int set_word(u32 offset, bool on, bool *attempted)
{
	int ret;

	if (readl(pmu_base_addr + offset) != !on)
		return -EBUSY;
	if (attempted)
		*attempted = true;
	ret = tensor_sec_reg_write((void *)(uintptr_t)PMU_BASE, offset, on);
	if (readl(pmu_base_addr + offset) != on)
		return -EIO;
	return ret;
}

static int restore_word(u32 offset)
{
	int tries = 2, ret = 0;

	while (tries-- && readl(pmu_base_addr + offset) == 1)
		ret = set_word(offset, false, NULL);
	return readl(pmu_base_addr + offset) ? -EIO : ret;
}

static unsigned int pending_irq(void)
{
	isb();
	return read_sysreg_s(SYS_ICC_HPPIR1_EL1) & 0xffffff;
}

static bool timer_off(void)
{
	u32 ctl = read_sysreg(cntp_ctl_el0);

	return !(ctl & ARCH_TIMER_CTRL_ENABLE) || (ctl & ARCH_TIMER_CTRL_IT_MASK);
}

static void enter_core(struct trial *p)
{
	bool attempted = false, notified = false;

	p->rc = set_word(CORE_HINT, true, &attempted);
	if (p->rc)
		goto clear;
	p->enter = cpu_pm_enter();
	if (p->enter)
		goto clear;
	notified = true;
	p->start = ktime_get_ns();
	if (readl(pmu_base_addr + ALLOW_C2) != 1 || !timer_off() ||
	    p->deadline - p->start < 80 * MS) {
		p->rc = -EAGAIN;
		goto clear;
	}
	p->rc = shiba_core8_psci_enter(&p->call);
	p->returned = ktime_get_ns();
clear:
	if (attempted && restore_word(CORE_HINT))
		p->rc = -EIO;
	if (notified)
		p->exit = cpu_pm_exit();
}

static void wait_for_irq(void)
{
	ct_cpuidle_enter();
	arch_cpu_idle();
	ct_cpuidle_exit();
}

static void target_idle(struct trial *p)
{
	s64 end = ktime_get_ns() + MS;

	p->claimed = true;
	complete(&p->request);
	/* Only CPU 0 may grant this particular handoff. */
	while (!smp_load_acquire(&p->grant)) {
		if (ktime_get_ns() >= end) {
			p->rc = -ETIMEDOUT;
			return;
		}
		cpu_relax();
	}
	if (pending_irq() != 1023 || need_resched() || !timer_off() ||
	    shiba_core8_deadline(true, NULL) != p->deadline ||
	    readl(pmu_base_addr + ALLOW_C2) != p->live ||
	    readl(pmu_base_addr + CORE_HINT) || !(readl(pmu_base_addr + CORE_STATUS) & 1)) {
		p->rc = -EBUSY;
		return;
	}
	if (p->live) {
		enter_core(p);
	} else {
		p->start = ktime_get_ns();
		wait_for_irq();
		p->returned = ktime_get_ns();
	}
	p->pending = pending_irq();
}

/* Called before the scheduler's normal idle tracking, with IRQs masked. */
bool shiba_core8_idle(void)
{
	/* The published record includes both deadlines and the rescue timer. */
	struct trial *p = smp_load_acquire(&active);
	unsigned int cpu;
	bool match;

	if (!p)
		return false;
	cpu = raw_smp_processor_id();
	if ((cpu != 2 && cpu != 8) || (cpu == 8 && p->claimed) ||
	    ktime_get_ns() >= p->deadline)
		return false;
	/* Let CPU 2 take the first deadline. An early tick on CPU 8 must
	 * not move the broadcast timer to the CPU that needs to sleep.
	 */
	if (cpu == 8) {
		if (!p->released)
			return false;
		p->choices++;
		p->last = shiba_core8_deadline(false, &p->owner);
		if (p->choices <= ARRAY_SIZE(p->first))
			p->first[p->choices - 1] = p->last - p->park;
		if (p->last != p->deadline || p->owner != 2)
			return false;
		p->candidates++;
	} else {
		p->leads++;
	}
	if (tick_broadcast_enter())
		return false;
	isb();
	match = false;
	if (cpu == 8 && p->released && timer_off()) {
		p->handoffs++;
		if (shiba_core8_deadline(true, NULL) == p->deadline) {
			p->exact++;
			p->before = pending_irq();
			p->left = p->deadline - ktime_get();
			match = p->before == 1023 && p->left >= 85 * MS;
		}
	}
	if (match)
		target_idle(p);
	else
		wait_for_irq();
	tick_broadcast_exit();
	if (match)
		complete(&p->done);
	return true;
}

void shiba_core8_broadcast(const struct cpumask *mask)
{
	/* Pair with the CPU 0 publication of the target deadline. */
	struct trial *p = smp_load_acquire(&active);

	if (!p || !cpumask_test_cpu(8, mask) || ktime_get_ns() < p->deadline)
		return;
	/* The broadcast device serializes senders under its lock. */
	p->sends++;
	p->sender = raw_smp_processor_id();
	p->send = ktime_get_ns();
}

static enum hrtimer_restart sample_power(struct hrtimer *timer)
{
	struct trial *p = container_of(timer, struct trial, lead);

	p->observer = raw_smp_processor_id();
	p->sample = ktime_get_ns();
	p->mid = power_read();
	return HRTIMER_NORESTART;
}

static enum hrtimer_restart target_timer(struct hrtimer *timer)
{
	struct trial *p = container_of(timer, struct trial, target);
	unsigned int count = kstat_irqs_cpu(p->timer_irq, 8);

	if (!p->fire) {
		p->target_cpu = raw_smp_processor_id();
		p->fire = ktime_get_ns();
		p->timer_count = count;
		/* The next timer must run locally after leaving broadcast. */
		hrtimer_forward_now(timer, ms_to_ktime(12));
		return HRTIMER_RESTART;
	}
	p->local = raw_smp_processor_id() == 8 && count > p->timer_count;
	complete(&p->checked);
	return HRTIMER_NORESTART;
}

static enum hrtimer_restart rescue_timer(struct hrtimer *timer)
{
	struct trial *p = container_of(timer, struct trial, rescue);

	p->rescued = true;
	smp_send_reschedule(8);
	return HRTIMER_NORESTART;
}

static void start_lead(struct work_struct *work)
{
	struct trial *p = container_of(work, struct trial, lead_work);

	hrtimer_start(&p->lead, p->park + 48 * MS, HRTIMER_MODE_ABS_PINNED_HARD);
}

static void start_target(struct work_struct *work)
{
	struct trial *p = container_of(work, struct trial, target_work);

	hrtimer_start(&p->target, p->park + TARGET_DELAY, HRTIMER_MODE_ABS_PINNED_HARD);
	/* Give CPU 2 time to take the earlier broadcast deadline. */
	while (ktime_get_ns() < p->park)
		cpu_relax();
	p->released = true;
}

static bool report(struct trial *p, bool finished)
{
	const char *mode = p->live ? "c2" : "wfi";
	bool ok = finished && !p->rescued && p->observer == 2 && p->sender == 2 &&
		p->sends == 1 && p->target_cpu == 8 && p->pending == IPI_TIMER &&
		p->local && p->start < p->sample && p->sample < p->deadline &&
		p->deadline <= p->send && p->send <= p->returned && p->returned <= p->fire &&
		p->fire - p->deadline <= 10 * MS && p->returned - p->start >= 80 * MS &&
		p->returned - p->start <= 120 * MS && power_ok(p->mid, p->live) &&
		power_ok(p->after, false) && p->call.issued == p->live && !p->call.direct &&
		!p->rc && !p->enter && !p->exit;

	pr_info("%s start=%lld sample=%lld deadline=%lld send=%lld return=%lld fire=%lld\n",
		mode, p->start, p->sample, p->deadline, p->send, p->returned, p->fire);
	pr_info("%s mid=%u,%u,%u,%u after=%u,%u,%u,%u observer=%d sender=%d sends=%u target=%d pending=%u rescue=%u\n",
		mode, p->mid.gate, p->mid.hint, p->mid.core, p->mid.cluster,
		p->after.gate, p->after.hint, p->after.core, p->after.cluster,
		p->observer, p->sender, p->sends, p->target_cpu, p->pending, p->rescued);
	pr_info("%s state=%x issued=%u direct=%u rc=%d pm=%d,%d local=%u ok=%u\n",
		mode, p->live ? 0x10000 : 0, p->call.issued, p->call.direct, p->rc,
		p->enter, p->exit, p->local, ok);
	return ok;
}

static bool run_one(struct trial *p, bool live, int irq)
{
	bool granted = false, attempted = false, finished = false, requested, checked;
	s64 expires;

	if (!power_ok(power_read(), false))
		return false;
	p->live = live;
	p->timer_irq = irq;
	init_completion(&p->request);
	init_completion(&p->done);
	init_completion(&p->checked);
	INIT_WORK(&p->lead_work, start_lead);
	INIT_WORK(&p->target_work, start_target);
	hrtimer_setup(&p->target, target_timer, CLOCK_MONOTONIC, HRTIMER_MODE_ABS_PINNED_HARD);
	hrtimer_setup(&p->lead, sample_power, CLOCK_MONOTONIC, HRTIMER_MODE_ABS_PINNED_HARD);
	hrtimer_setup(&p->rescue, rescue_timer, CLOCK_MONOTONIC, HRTIMER_MODE_ABS_PINNED_HARD);
	p->park = ktime_get_ns() + 12 * MS;
	expires = p->park + TARGET_DELAY;
	/* The low-resolution 250 Hz clock rounds up to a whole tick. */
	p->deadline = DIV_ROUND_UP_ULL(expires, TICK_NSEC) * TICK_NSEC;
	hrtimer_start(&p->rescue, p->park + 250 * MS, HRTIMER_MODE_ABS_PINNED_HARD);
	/* Publish only after the independent CPU 0 rescue is armed. */
	smp_store_release(&active, p);
	queue_work_on(2, system_percpu_wq, &p->lead_work);
	queue_work_on(8, system_percpu_wq, &p->target_work);
	/*
	 * This timeout uses a migratable timer. CPU 8 can be the last CPU
	 * going idle and inherit it. Keep it beyond the target's deadline
	 * so the coordinator never shortens the interval it is measuring.
	 */
	requested = wait_for_completion_timeout(&p->request, msecs_to_jiffies(160));
	if (requested &&
	    p->deadline - ktime_get() >= 80 * MS && power_ok(power_read(), false)) {
		granted = !live || !set_word(ALLOW_C2, true, &attempted);
		/* CPU 8 may only change its hint after verified permission. */
		smp_store_release(&p->grant, granted);
	}
	if (wait_for_completion_timeout(&p->done, msecs_to_jiffies(500)))
		finished = true;
	if (attempted && restore_word(ALLOW_C2))
		granted = false;
	/* Stop new handoffs before testing normal local timer delivery. */
	smp_store_release(&active, NULL);
	checked = wait_for_completion_timeout(&p->checked, msecs_to_jiffies(100));
	if (!checked)
		finished = false;
	hrtimer_cancel(&p->rescue);
	if (!finished) {
		pr_err("choices=%u handoffs=%u exact=%u\n", READ_ONCE(p->choices),
		       READ_ONCE(p->handoffs), READ_ONCE(p->exact));
		pr_err("leads=%u candidates=%u owner=%d delta=%lld\n",
		       READ_ONCE(p->leads), READ_ONCE(p->candidates),
		       READ_ONCE(p->owner), READ_ONCE(p->last) - p->deadline);
		pr_err("before=%u left=%lld\n", READ_ONCE(p->before), READ_ONCE(p->left));
		pr_err("events=%lld,%lld,%lld,%lld,%lld\n", READ_ONCE(p->first[0]),
		       READ_ONCE(p->first[1]), READ_ONCE(p->first[2]),
		       READ_ONCE(p->first[3]), READ_ONCE(p->first[4]));
		pr_err("missed deadline live=%u granted=%u request=%u local=%u rescue=%u\n",
		       live, granted, requested, checked, p->rescued);
		return false;
	}
	flush_work(&p->target_work);
	flush_work(&p->lead_work);
	hrtimer_cancel(&p->lead);
	hrtimer_cancel(&p->target);
	p->after = power_read();
	return report(p, granted);
}

static bool core8_platform(void)
{
	struct device_node *node, *idle;
	struct regmap *map;
	struct device *dev;
	struct resource res;
	u32 state, minimum;
	bool ok;

	if (!of_machine_is_compatible("google,ZUMA SHIBA") ||
	    IS_ERR_OR_NULL(pmu_base_addr) || cpu_logical_map(8) != 0x800 ||
	    cpu_logical_map(2) != 0x200 || !shiba_core8_psci_ready())
		return false;
	map = exynos_get_pmu_regmap();
	if (IS_ERR_OR_NULL(map))
		return false;
	dev = regmap_get_device(map);
	node = of_find_node_by_path("/system-controller@15460000");
	ok = node && dev && dev->of_node == node && dev_get_drvdata(dev) &&
		of_device_is_compatible(node, "google,zuma-pmu") &&
		!of_address_to_resource(node, 0, &res) && res.start == PMU_BASE &&
		resource_size(&res) == 0x10000;
	of_node_put(node);
	if (!ok)
		return false;
	node = of_get_cpu_node(8, NULL);
	if (!node)
		return false;
	idle = of_parse_phandle(node, "cpu-idle-states", 0);
	of_node_put(node);
	ok = idle && of_device_is_available(idle) &&
		of_device_is_compatible(idle, "arm,idle-state") &&
		of_property_read_bool(idle, "local-timer-stop") &&
		!of_property_read_u32(idle, "arm,psci-suspend-param", &state) && state == 0x10000 &&
		!of_property_read_u32(idle, "min-residency-us", &minimum) && minimum == 3500;
	of_node_put(idle);
	return ok;
}

static long run_pair(void *unused)
{
	struct irq_data *data;
	int irq = shiba_core8_timer_irq();

	if (raw_smp_processor_id() || num_online_cpus() != 9 || irq <= 0)
		return -ENODEV;
	data = irq_get_irq_data(irq);
	if (!data || irqd_to_hwirq(data) != 30 || !core8_platform())
		return -EINVAL;
	if (!run_one(&control, false, irq))
		return -EIO;
	return run_one(&test, true, irq) ? 0 : -EIO;
}

int shiba_core8_run(void)
{
	int ret;

	if (atomic_xchg(&spent, 1))
		return -EBUSY;
	cpus_read_lock();
	ret = cpu_online(0) ? work_on_cpu(0, run_pair, NULL) : -ENODEV;
	cpus_read_unlock();
	if (ret)
		pr_err("aborted rc=%d\n", ret);
	return ret;
}
