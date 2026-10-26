// SPDX-License-Identifier: GPL-2.0-only
/*
 * Bounded observation of the resident firmware's claimed ACPM descriptor table.
 * Offsets follow Google soc/gs 057ab18a9cc0e318538b419eafc565a7fbe1d320.
 * No queue or indirect offsets are followed. Bounds do not prove table semantics,
 * coherent firmware state, power ownership, or absence of aliases.
 */
#define pr_fmt(fmt) "shiba-acpm-snapshot: " fmt

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>

#define SHIBA_ACPM_BASE		0x15700000
#define SHIBA_ACPM_SIZE		0x58000
#define SHIBA_ACPM_INIT		0xa000
#define SHIBA_ACPM_HEADER_SIZE	28
#define SHIBA_ACPM_DESC_WORDS	18
#define SHIBA_ACPM_MAX_CHANNELS	16

struct shiba_acpm_sample {
	u32 table;
	u32 count;
	u32 words[SHIBA_ACPM_MAX_CHANNELS][SHIBA_ACPM_DESC_WORDS];
	u64 uptime_ms;
	int result;
};

static bool shiba_acpm_range(u32 offset, u32 count, size_t stride)
{
	if (!IS_ALIGNED(offset, sizeof(u32)) || offset > SHIBA_ACPM_SIZE)
		return false;
	return !stride || count <= (SHIBA_ACPM_SIZE - offset) / stride;
}

static int __init shiba_acpm_resource(struct resource *res)
{
	struct device_node *np;
	u32 init;
	int ret = -EINVAL;

	np = of_find_node_by_path("/acpm_ipc");
	if (!np)
		return -ENODEV;
	if (!of_device_is_available(np) ||
	    !of_device_is_compatible(np, "google,gs-acpm-ipc"))
		goto put;
	ret = of_property_read_u32(np, "initdata-base", &init);
	if (ret)
		goto put;
	if (init != SHIBA_ACPM_INIT) {
		ret = -EINVAL;
		goto put;
	}
	ret = of_address_to_resource(np, 1, res);
	if (ret)
		goto put;
	if (resource_type(res) != IORESOURCE_MEM ||
	    res->start != SHIBA_ACPM_BASE || resource_size(res) != SHIBA_ACPM_SIZE)
		ret = -EINVAL;
put:
	of_node_put(np);
	return ret;
}

static int __init shiba_acpm_read(void __iomem *base, struct shiba_acpm_sample *s)
{
	u32 table_after, count_after;
	unsigned int i, word;

	if (!shiba_acpm_range(SHIBA_ACPM_INIT, 1, SHIBA_ACPM_HEADER_SIZE))
		return -EINVAL;
	s->uptime_ms = ktime_to_ms(ktime_get_boottime());
	s->table = readl(base + SHIBA_ACPM_INIT + 8);
	s->count = readl(base + SHIBA_ACPM_INIT + 24);
	if (s->count > SHIBA_ACPM_MAX_CHANNELS)
		return -E2BIG;
	if (!shiba_acpm_range(s->table, s->count,
			      SHIBA_ACPM_DESC_WORDS * sizeof(u32)))
		return -EINVAL;
	for (i = 0; i < s->count; i++)
		for (word = 0; word < SHIBA_ACPM_DESC_WORDS; word++)
			s->words[i][word] = readl(base + s->table +
				(i * SHIBA_ACPM_DESC_WORDS + word) * sizeof(u32));
	table_after = readl(base + SHIBA_ACPM_INIT + 8);
	count_after = readl(base + SHIBA_ACPM_INIT + 24);
	return table_after == s->table && count_after == s->count ? 0 : -EAGAIN;
}

static int __init shiba_acpm_snapshot_init(void)
{
	struct shiba_acpm_sample *samples, *s;
	struct resource res;
	void __iomem *base;
	unsigned int sample, i, word;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	ret = shiba_acpm_resource(&res);
	if (ret) {
		pr_warn("resource unavailable: %d; no SRAM mapped\n", ret);
		return ret;
	}
	samples = kcalloc(2, sizeof(*samples), GFP_KERNEL);
	if (!samples)
		return -ENOMEM;
	if (!request_mem_region(res.start, resource_size(&res), "shiba-acpm-snapshot")) {
		ret = -EBUSY;
		goto free_samples;
	}
	base = ioremap(res.start, resource_size(&res));
	if (!base) {
		ret = -ENOMEM;
		goto release;
	}
	ret = 0;
	for (sample = 0; sample < 2; sample++) {
		if (sample)
			msleep(100);
		samples[sample].result = shiba_acpm_read(base, &samples[sample]);
		if (samples[sample].result && !ret)
			ret = samples[sample].result;
	}
	iounmap(base);
	release_mem_region(res.start, resource_size(&res));
	/* Keep console latency outside both observations and the resource claim. */
	for (sample = 0; sample < 2; sample++) {
		s = &samples[sample];
		pr_info("sample=%u uptime_ms=%llu table=%08x count=%u result=%d\n",
			sample, s->uptime_ms, s->table, s->count, s->result);
		if (s->result)
			continue;
		for (i = 0; i < s->count; i++)
			for (word = 0; word < SHIBA_ACPM_DESC_WORDS; word += 6)
				pr_info("sample=%u descriptor=%u word=%u values=%08x,%08x,%08x,%08x,%08x,%08x\n",
					sample, i, word, s->words[i][word],
					s->words[i][word + 1], s->words[i][word + 2],
					s->words[i][word + 3], s->words[i][word + 4],
					s->words[i][word + 5]);
	}
	if (!ret)
		pr_info("complete samples=2 channels=%u,%u; no queue or indirect offsets followed\n",
			samples[0].count, samples[1].count);
	goto free_samples;
release:
	release_mem_region(res.start, resource_size(&res));
free_samples:
	kfree(samples);
	if (ret)
		pr_warn("incomplete result=%d; no state repaired\n", ret);
	return ret;
}
late_initcall(shiba_acpm_snapshot_init);
