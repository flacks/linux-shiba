// SPDX-License-Identifier: GPL-2.0-only
/*
 * Temporary Shiba KeyMint test only. Use the Trusty v1 shared log ABI
 * without a raw log device, printk forwarding or panic dump.
 */
#include <linux/capability.h>
#include <linux/ctype.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/trusty/smcall.h>
#include <linux/trusty/trusty.h>

#include "trusty-log.h"

#define SHIBA_LOG_BYTES SZ_64K

struct log_counts {
	u32 lines, keymint, storage, rpmb, proxy, wait, storage_wait;
	u32 failure, panic, long_lines, overrun;
};

struct log_reader {
	struct log_counts counts;
	u32 cursor;
	bool skip;
};

static void count_line(struct log_counts *c, const char *line)
{
	bool storage = strstr(line, "storage") || strstr(line, "rpmb") ||
		       strstr(line, "secure_deletion");
	bool waiting = strstr(line, "wait") || strstr(line, "timed out") ||
		       strstr(line, "timeout") || strstr(line, "not ready");

	c->lines++;
	c->keymint += strstr(line, "keymint") || strstr(line, "keymaster");
	c->storage += storage;
	c->rpmb += !!strstr(line, "rpmb");
	c->proxy += !!strstr(line, "proxy");
	c->wait += waiting;
	c->storage_wait += storage && waiting;
	c->failure += strstr(line, "fail") || strstr(line, "error") ||
		      strstr(line, "denied") || strstr(line, "cannot");
	c->panic += !!strstr(line, "panic");
}

/* Sample completed records only. The producer can wrap while we read. */
static int sample_log(struct log_reader *reader, const struct log_rb *log)
{
	struct log_reader next = *reader;
	char line[384];
	u32 size = READ_ONCE(log->sz);
	u32 put = READ_ONCE(log->put);
	u32 pos = next.cursor, n = 0;

	if (!is_power_of_2(size) || size > SHIBA_LOG_BYTES - sizeof(*log))
		return -EPROTO;
	if (put - pos > size)
		goto lost;
	rmb();
	while (pos != put) {
		u8 ch = READ_ONCE(log->data[pos & (size - 1)]);

		pos++;
		if (ch == '\n') {
			if (!next.skip) {
				line[n] = '\0';
				count_line(&next.counts, line);
			}
			next.cursor = pos;
			next.skip = false;
			n = 0;
		} else if (!next.skip) {
			if (n == sizeof(line) - 1) {
				next.counts.long_lines++;
				next.skip = true;
				next.cursor = pos;
			} else {
				line[n++] = ch ? tolower(ch) : ' ';
			}
		}
	}
	memzero_explicit(line, sizeof(line));
	rmb();
	if (READ_ONCE(log->alloc) - reader->cursor > size ||
	    READ_ONCE(log->sz) != size)
		goto lost;
	*reader = next;
	return 0;

lost:
	/* Discard ambiguous data and resynchronize at a subsequent newline. */
	reader->cursor = put;
	reader->skip = true;
	reader->counts.overrun++;
	return 0;
}

struct shiba_log {
	struct mutex lock;
	struct log_reader reader;
	struct log_rb *ring;
	struct scatterlist sg;
	u64 id;
};

static ssize_t keymint_counts_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct shiba_log *s = dev_get_drvdata(dev);
	struct log_counts c;
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;

	mutex_lock(&s->lock);
	ret = sample_log(&s->reader, s->ring);
	c = s->reader.counts;
	mutex_unlock(&s->lock);
	if (ret)
		return ret;

	return sysfs_emit(buf, "lines=%u keymint=%u storage=%u rpmb=%u proxy=%u wait=%u "
			  "storage_wait=%u failure=%u panic=%u long=%u overrun=%u\n",
			  c.lines, c.keymint, c.storage, c.rpmb, c.proxy, c.wait,
			  c.storage_wait, c.failure, c.panic, c.long_lines, c.overrun);
}
static DEVICE_ATTR(keymint_counts, 0400, keymint_counts_show, NULL);

static void shiba_log_release(struct device *dev, struct shiba_log *s, bool added)
{
	if (added && trusty_std_call32(dev->parent, SMC_SC_SHARED_LOG_RM,
				      lower_32_bits(s->id), upper_32_bits(s->id), 0)) {
		dev_err(dev, "Trusty log detach failed, retaining shared pages\n");
		return;
	}
	if (trusty_reclaim_memory(dev->parent, s->id, &s->sg, 1)) {
		dev_err(dev, "Trusty log reclaim failed, retaining shared pages\n");
		return;
	}
	memzero_explicit(s->ring, SHIBA_LOG_BYTES);
	free_pages_exact(s->ring, SHIBA_LOG_BYTES);
}

static int shiba_log_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct shiba_log *s;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA") ||
	    !dev->parent || !of_device_is_compatible(dev->parent->of_node, "android,trusty-smc-v1"))
		return -ENODEV;

	ret = trusty_std_call32(dev->parent, SMC_SC_SHARED_LOG_VERSION,
				TRUSTY_LOG_API_VERSION, 0, 0);
	if (ret != TRUSTY_LOG_API_VERSION)
		return -EOPNOTSUPP;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	mutex_init(&s->lock);
	s->ring = alloc_pages_exact(SHIBA_LOG_BYTES, GFP_KERNEL | __GFP_ZERO);
	if (!s->ring)
		return -ENOMEM;
	sg_init_one(&s->sg, s->ring, SHIBA_LOG_BYTES);
	ret = trusty_share_memory_compat(dev->parent, &s->id, &s->sg, 1, PAGE_KERNEL);
	if (ret) {
		free_pages_exact(s->ring, SHIBA_LOG_BYTES);
		return ret;
	}
	ret = trusty_std_call32(dev->parent, SMC_SC_SHARED_LOG_ADD,
				lower_32_bits(s->id), upper_32_bits(s->id), SHIBA_LOG_BYTES);
	if (ret < 0) {
		shiba_log_release(dev, s, false);
		return ret;
	}

	platform_set_drvdata(pdev, s);
	ret = device_create_file(dev, &dev_attr_keymint_counts);
	if (ret)
		shiba_log_release(dev, s, true);
	return ret;
}

static void shiba_log_remove(struct platform_device *pdev)
{
	device_remove_file(&pdev->dev, &dev_attr_keymint_counts);
	shiba_log_release(&pdev->dev, platform_get_drvdata(pdev), true);
}

static const struct of_device_id shiba_log_match[] = {
	{ .compatible = "android,trusty-log-v1" },
	{}
};

static struct platform_driver shiba_keymint_log_driver = {
	.probe = shiba_log_probe,
	.remove = shiba_log_remove,
	.driver = {
		.name = "shiba-keymint-log",
		.of_match_table = shiba_log_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(shiba_keymint_log_driver);
