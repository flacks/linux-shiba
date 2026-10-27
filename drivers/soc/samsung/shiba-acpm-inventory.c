// SPDX-License-Identifier: GPL-2.0-only
/*
 * Bounded, read-only interpretation of firmware-claimed metadata.
 * Layout: Google soc/gs 057ab18a9cc0e318538b419eafc565a7fbe1d320,
 * fw_header/{framework,common}.h with CONFIG_GS_ACPM_MODULE.
 * Bounds and rereads do not prove the ABI, coherence, ownership or no aliases.
 */
#define pr_fmt(fmt) "shiba-acpm-inventory: " fmt

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/timekeeping.h>

#define SHIBA_INVENTORY_BASE 0x15700000
#define SHIBA_INVENTORY_SIZE 0x58000
#define SHIBA_INVENTORY_MAX_READS 1536
#define SHIBA_INVENTORY_INIT 0xa000
#define SHIBA_INVENTORY_MAX_PLUGINS 16
#define SHIBA_INVENTORY_PLUGIN_WORDS 12
#define SHIBA_INVENTORY_NAME_BYTES 32
#define SHIBA_INVENTORY_MAX_BUFFERS 32

struct shiba_inventory_name {
	u32 len;
	u8 bytes[SHIBA_INVENTORY_NAME_BYTES];
};

struct shiba_inventory_plugin {
	u32 words[SHIBA_INVENTORY_PLUGIN_WORDS];
	struct shiba_inventory_name name;
	u32 ops[3];
	bool ops_present;
};

struct shiba_inventory_buffer {
	u32 offset;
	u32 plugin;
	u32 words[6];
};

struct shiba_acpm_inventory {
	u64 uptime_ms;
	int result;
	u32 reads;
	u32 table;
	u32 count;
	u32 num_buffers;
	struct shiba_inventory_plugin plugins[SHIBA_INVENTORY_MAX_PLUGINS];
	struct shiba_inventory_buffer buffers[SHIBA_INVENTORY_MAX_BUFFERS];
};

static bool shiba_inventory_range(u32 offset, u32 count)
{
	return IS_ALIGNED(offset, sizeof(u32)) && offset <= SHIBA_INVENTORY_SIZE &&
		count <= (SHIBA_INVENTORY_SIZE - offset) / sizeof(u32);
}

static int shiba_inventory_words(void __iomem *base, u32 offset, u32 count,
				 u32 *words, struct shiba_acpm_inventory *s)
{
	u32 i;

	if (!shiba_inventory_range(offset, count))
		return -EINVAL;
	if (s->reads > SHIBA_INVENTORY_MAX_READS ||
	    count > SHIBA_INVENTORY_MAX_READS - s->reads)
		return -E2BIG;
	for (i = 0; i < count; i++) {
		words[i] = readl(base + offset + i * sizeof(u32));
		s->reads++;
	}
	return 0;
}

static int shiba_inventory_name(void __iomem *base, u32 offset,
				struct shiba_inventory_name *name,
				struct shiba_acpm_inventory *s)
{
	u32 i, word = 0, pos;
	int ret;

	memset(name, 0, sizeof(*name));
	if (offset >= SHIBA_INVENTORY_SIZE)
		return -EINVAL;
	for (i = 0; i < SHIBA_INVENTORY_NAME_BYTES; i++) {
		pos = offset + i;
		if (!i || IS_ALIGNED(pos, sizeof(u32))) {
			ret = shiba_inventory_words(base, pos & ~3U, 1, &word, s);
			if (ret)
				return ret;
		}
		name->bytes[i] = word >> ((pos & 3) * 8);
		if (!name->bytes[i]) {
			name->len = i;
			return 0;
		}
	}
	return -E2BIG;
}

static int shiba_inventory_plugin(void __iomem *base, u32 index,
				  struct shiba_acpm_inventory *s)
{
	struct shiba_inventory_plugin *p = &s->plugins[index];
	struct shiba_inventory_buffer *b;
	u32 offset = p->words[3], next, i;
	int ret;

	if (p->words[11]) {
		ret = shiba_inventory_name(base, p->words[11], &p->name, s);
		if (ret)
			return ret;
	}
	/* Detached/absent operations are opaque, even if the offset is nonzero. */
	if (!(p->words[8] & 0xff) || !offset)
		return 0;
	if (!shiba_inventory_range(offset, 17))
		return -EINVAL;
	ret = shiba_inventory_words(base, offset + 60, 2, p->ops, s);
	if (ret)
		return ret;
	p->ops_present = true;
	/* build_version[47] == 0 and major >= BUILD_INFO_MAJOR_BUFFERS (1). */
	if (p->ops[0] >> 24 || !(p->ops[1] & 0xff))
		return 0;
	ret = shiba_inventory_words(base, offset + 68, 1, &p->ops[2], s);
	if (ret)
		return ret;
	next = p->ops[2];
	while (next) {
		if (s->num_buffers == SHIBA_INVENTORY_MAX_BUFFERS)
			return -E2BIG;
		for (i = 0; i < s->num_buffers; i++)
			if (s->buffers[i].offset == next)
				return -ELOOP;
		b = &s->buffers[s->num_buffers];
		b->offset = next;
		b->plugin = index;
		ret = shiba_inventory_words(base, next, 6, b->words, s);
		if (ret)
			return ret;
		s->num_buffers++;
		next = b->words[2];
	}
	return 0;
}

static int shiba_inventory_verify(void __iomem *base, struct shiba_acpm_inventory *s)
{
	struct shiba_inventory_name name;
	struct shiba_inventory_plugin *p;
	u32 words[SHIBA_INVENTORY_PLUGIN_WORDS], i, count;
	int ret;

	for (i = 0; i < s->count; i++) {
		p = &s->plugins[i];
		ret = shiba_inventory_words(base, s->table + i * 48,
					    SHIBA_INVENTORY_PLUGIN_WORDS, words, s);
		if (ret)
			return ret;
		if (memcmp(words, p->words, sizeof(p->words)))
			return -EAGAIN;
		if (p->words[11]) {
			ret = shiba_inventory_name(base, p->words[11], &name, s);
			if (ret)
				return ret;
			if (memcmp(&name, &p->name, sizeof(name)))
				return -EAGAIN;
		}
		if (!p->ops_present)
			continue;
		count = p->ops[0] >> 24 || !(p->ops[1] & 0xff) ? 2 : 3;
		ret = shiba_inventory_words(base, p->words[3] + 60, count, words, s);
		if (ret)
			return ret;
		if (memcmp(words, p->ops, count * sizeof(u32)))
			return -EAGAIN;
	}
	for (i = 0; i < s->num_buffers; i++) {
		ret = shiba_inventory_words(base, s->buffers[i].offset, 6, words, s);
		if (ret)
			return ret;
		if (memcmp(words, s->buffers[i].words, sizeof(s->buffers[i].words)))
			return -EAGAIN;
	}
	ret = shiba_inventory_words(base, SHIBA_INVENTORY_INIT, 2, words, s);
	if (ret)
		return ret;
	return words[0] == s->table && words[1] == s->count ? 0 : -EAGAIN;
}

static int shiba_inventory_read(void __iomem *base, struct shiba_acpm_inventory *s)
{
	u32 header[2], i;
	int ret;

	ret = shiba_inventory_words(base, SHIBA_INVENTORY_INIT, 2, header, s);
	if (ret)
		return ret;
	s->table = header[0];
	s->count = header[1];
	if (s->count > SHIBA_INVENTORY_MAX_PLUGINS)
		return -E2BIG;
	if (!s->count)
		return shiba_inventory_verify(base, s);
	if (!s->table)
		return -EINVAL;
	if (!shiba_inventory_range(s->table, s->count * SHIBA_INVENTORY_PLUGIN_WORDS))
		return -EINVAL;
	for (i = 0; i < s->count; i++) {
		ret = shiba_inventory_words(base, s->table + i * 48,
					    SHIBA_INVENTORY_PLUGIN_WORDS,
					    s->plugins[i].words, s);
		if (ret)
			return ret;
	}
	for (i = 0; i < s->count; i++) {
		ret = shiba_inventory_plugin(base, i, s);
		if (ret)
			return ret;
	}
	return shiba_inventory_verify(base, s);
}

/* Resource lifetime */
static int __init shiba_inventory_resource(struct resource *res)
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
	if (init != SHIBA_INVENTORY_INIT) {
		ret = -EINVAL;
		goto put;
	}
	ret = of_address_to_resource(np, 1, res);
	if (ret)
		goto put;
	if (resource_type(res) != IORESOURCE_MEM ||
	    res->start != SHIBA_INVENTORY_BASE ||
	    resource_size(res) != SHIBA_INVENTORY_SIZE)
		ret = -EINVAL;
put:
	of_node_put(np);
	return ret;
}

static void __init shiba_inventory_print(struct shiba_acpm_inventory *s, u32 sample)
{
	struct shiba_inventory_plugin *p;
	struct shiba_inventory_buffer *b;
	u32 i;

	pr_info("sample=%u uptime_ms=%llu table=%08x count=%u buffers=%u reads=%u result=%d\n",
		sample, s->uptime_ms, s->table, s->count, s->num_buffers, s->reads, s->result);
	if (s->result)
		return;
	for (i = 0; i < s->count; i++) {
		p = &s->plugins[i];
		pr_info("sample=%u plugin=%u id=%08x attached=%u stay=%u size=%08x ops_offset=%08x ops_present=%u ops=%08x,%08x,%08x name_offset=%08x name_len=%u name=%32phN\n",
			sample, i, p->words[0], p->words[8] & 0xff, p->words[10] & 0xff,
			p->words[9], p->words[3], p->ops_present, p->ops[0], p->ops[1],
			p->ops[2], p->words[11], p->name.len, p->name.bytes);
	}
	for (i = 0; i < s->num_buffers; i++) {
		b = &s->buffers[i];
		pr_info("sample=%u buffer=%u plugin=%u node=%08x size=%08x address=%08x next=%08x name=%12phN\n",
			sample, i, b->plugin, b->offset, b->words[0], b->words[1],
			b->words[2], &b->words[3]);
	}
}

static int __init shiba_acpm_inventory_init(void)
{
	struct shiba_acpm_inventory *samples;
	struct resource res;
	void __iomem *base;
	u32 i;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return 0;
	ret = shiba_inventory_resource(&res);
	if (ret) {
		pr_warn("resource unavailable: %d; no SRAM mapped\n", ret);
		return ret;
	}
	samples = kcalloc(2, sizeof(*samples), GFP_KERNEL);
	if (!samples)
		return -ENOMEM;
	if (!request_mem_region(res.start, resource_size(&res), "shiba-acpm-inventory")) {
		ret = -EBUSY;
		goto free_samples;
	}
	base = ioremap(res.start, resource_size(&res));
	if (!base) {
		ret = -ENOMEM;
		goto release;
	}
	ret = 0;
	for (i = 0; i < 2; i++) {
		if (i)
			msleep(100);
		samples[i].uptime_ms = ktime_to_ms(ktime_get_boottime());
		samples[i].result = shiba_inventory_read(base, &samples[i]);
		if (samples[i].result && !ret)
			ret = samples[i].result;
	}
	iounmap(base);
	release_mem_region(res.start, resource_size(&res));
	/* Console latency is outside the resource claim and both observations. */
	for (i = 0; i < 2; i++)
		shiba_inventory_print(&samples[i], i);
	if (!ret)
		pr_info("complete samples=2 plugins=%u,%u buffers=%u,%u; no payload followed\n",
			samples[0].count, samples[1].count,
			samples[0].num_buffers, samples[1].num_buffers);
	goto free_samples;
release:
	release_mem_region(res.start, resource_size(&res));
free_samples:
	kfree(samples);
	if (ret)
		pr_warn("incomplete result=%d; no state repaired\n", ret);
	return ret;
}
late_initcall(shiba_acpm_inventory_init);
