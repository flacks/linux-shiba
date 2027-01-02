// SPDX-License-Identifier: GPL-2.0-only
/* Account arm64 WFI path time during the three Shiba USB idle waits. */
#include <linux/cpu.h>
#include <linux/init.h>
#include <linux/kobject.h>
#include <linux/of.h>
#include <linux/percpu.h>
#include <linux/seqlock.h>
#include <linux/soc/samsung/shiba-noirq.h>
#include <asm/arch_timer.h>

#define SHIBA_WFI_WAITS	3
#define SHIBA_WFI_HZ	24576000

struct shiba_wfi_cpu {
	seqcount_t seq;
	u64 since, total, entries;
	bool active;
};

struct shiba_wfi_sample {
	u64 ticks, idle, entries;
	bool active;
};

struct shiba_wfi_wait {
	struct shiba_wfi_sample start[SHIBA_TICK_CPUS];
	struct shiba_wfi_sample end[SHIBA_TICK_CPUS];
};

static DEFINE_PER_CPU(struct shiba_wfi_cpu, wfi_cpu);
static struct shiba_wfi_wait waits[SHIBA_WFI_WAITS];
static unsigned int published;
static bool observing, started, failed;

/*
 * Only the local CPU writes, with interrupts masked. Publish entry before
 * the barrier and WFI. A reader can then count an in-flight wait without
 * forcing a wakeup. Never leave a sequence write open across WFI.
 */
bool __cpuidle shiba_wfi_enter(void)
{
	struct shiba_wfi_cpu *c;

	if (!smp_load_acquire(&observing))
		return false;
	c = raw_cpu_ptr(&wfi_cpu);
	raw_write_seqcount_begin(&c->seq);
	c->entries++;
	c->active = true;
	c->since = __arch_counter_get_cntvct();
	raw_write_seqcount_end(&c->seq);
	return true;
}

void __cpuidle shiba_wfi_exit(void)
{
	struct shiba_wfi_cpu *c = raw_cpu_ptr(&wfi_cpu);

	raw_write_seqcount_begin(&c->seq);
	c->total += __arch_counter_get_cntvct() - c->since;
	c->active = false;
	raw_write_seqcount_end(&c->seq);
}

/* Each CPU gets its own observation time inside the read section. */
static bool shiba_wfi_read(unsigned int cpu, struct shiba_wfi_sample *s)
{
	struct shiba_wfi_cpu *c = per_cpu_ptr(&wfi_cpu, cpu);
	unsigned int seq, attempt;
	u64 since;

	for (attempt = 0; attempt < 16; attempt++) {
		seq = raw_seqcount_begin(&c->seq);
		s->entries = READ_ONCE(c->entries);
		s->active = READ_ONCE(c->active);
		s->idle = READ_ONCE(c->total);
		since = READ_ONCE(c->since);
		s->ticks = __arch_counter_get_cntvct();
		if (read_seqcount_retry(&c->seq, seq))
			continue;
		if (s->active) {
			if (since > s->ticks || s->idle > since)
				return false;
			s->idle += s->ticks - since;
		}
		return s->idle <= s->ticks;
	}
	return false;
}

static bool shiba_wfi_snapshot(struct shiba_wfi_sample *samples)
{
	unsigned int cpu;
	unsigned long flags;
	bool ok = true;

	if (!smp_load_acquire(&observing) || num_online_cpus() != SHIBA_TICK_CPUS)
		return false;
	local_irq_save(flags);
	for (cpu = 0; cpu < SHIBA_TICK_CPUS; cpu++) {
		if (!shiba_wfi_read(cpu, &samples[cpu])) {
			ok = false;
			break;
		}
	}
	local_irq_restore(flags);
	return ok;
}

/* The PM test serializes waits. Publish immutable pairs after return. */
void shiba_wfi_mark(bool enter)
{
	unsigned int n = READ_ONCE(published);

	if (failed || n >= SHIBA_WFI_WAITS || enter == started ||
	    !shiba_wfi_snapshot(enter ? waits[n].start : waits[n].end)) {
		WRITE_ONCE(failed, true);
		return;
	}
	started = enter;
	if (!enter)
		smp_store_release(&published, n + 1);
}

static ssize_t shiba_wfi_samples_show(struct kobject *kobj,
				      struct kobj_attribute *attr, char *buf)
{
	struct shiba_wfi_sample live[SHIBA_TICK_CPUS];
	unsigned int n = smp_load_acquire(&published);
	unsigned int i, cpu;
	int len;

	if (READ_ONCE(failed))
		return -EIO;
	if (!shiba_wfi_snapshot(live))
		return -EAGAIN;
	len = sysfs_emit(buf, "hz=%u\n", SHIBA_WFI_HZ);
	for (cpu = 0; cpu < SHIBA_TICK_CPUS; cpu++)
		len += sysfs_emit_at(buf, len,
				     "live cpu=%u ticks=%llu idle=%llu entries=%llu active=%u\n",
				     cpu, live[cpu].ticks, live[cpu].idle,
				     live[cpu].entries, live[cpu].active);
	for (i = 0; i < n; i++) {
		for (cpu = 0; cpu < SHIBA_TICK_CPUS; cpu++) {
			const struct shiba_wfi_sample *a = &waits[i].start[cpu];
			const struct shiba_wfi_sample *b = &waits[i].end[cpu];

			if (b->ticks <= a->ticks || b->idle < a->idle ||
			    b->entries < a->entries || b->idle - a->idle > b->ticks - a->ticks)
				return -EIO;
			len += sysfs_emit_at(buf, len,
					     "wait=%u cpu=%u ticks=%llu idle=%llu entries=%llu active=%u,%u\n",
					     i + 1, cpu, b->ticks - a->ticks,
					     b->idle - a->idle, b->entries - a->entries,
					     a->active, b->active);
		}
	}
	return len;
}
static struct kobj_attribute shiba_wfi_attr = __ATTR_RO_MODE(shiba_wfi_samples, 0400);

static int __init shiba_wfi_init(void)
{
	unsigned int cpu;
	int ret;

	if (!power_kobj || !of_machine_is_compatible("google,ZUMA SHIBA") ||
	    arch_timer_get_cntfrq() != SHIBA_WFI_HZ || nr_cpu_ids != SHIBA_TICK_CPUS)
		return -ENODEV;

	for_each_possible_cpu(cpu)
		seqcount_init(&per_cpu(wfi_cpu, cpu).seq);
	ret = sysfs_create_file(power_kobj, &shiba_wfi_attr.attr);
	if (!ret)
		smp_store_release(&observing, true);
	return ret;
}
late_initcall(shiba_wfi_init);
