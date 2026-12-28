/* SPDX-License-Identifier: GPL-2.0-only */
/* Included only by the Shiba USB test build of slub.c. */
#include <linux/sched/task.h>

static atomic64_t shiba_all[SHIBA_PATHS];
static DEFINE_SPINLOCK(shiba_reader_lock);
static struct task_struct *shiba_reader;
static u64 shiba_task[SHIBA_PATHS];

static void shiba_path_record(enum shiba_path path)
{
	atomic64_inc(&shiba_all[path]);
	if (path == SHIBA_BAD)
		pr_err_once("shiba skb: unexpected 2 KiB allocation\n");

	/* A socket send can sleep and migrate. Exclude unrelated IRQ work. */
	if (!in_task() || READ_ONCE(shiba_reader) != current)
		return;
	spin_lock(&shiba_reader_lock);
	if (shiba_reader == current)
		shiba_task[path]++;
	spin_unlock(&shiba_reader_lock);
}

/*
 * Follow the same path as __kmalloc_node_track_caller_noprof(). Keep
 * provenance on this call's stack, including across sheaf replacement.
 * Only inspect page metadata. Never follow or expose buffer contents.
 */
void *shiba_skb_head_noprof(gfp_t flags, int node, unsigned long caller,
			    kmalloc_token_t token)
{
	enum shiba_path path = SHIBA_OTHER;
	const struct slab_alloc_context ac = {
		.caller_addr = caller,
		.orig_size = SZ_2K,
		.alloc_flags = SLAB_ALLOC_DEFAULT,
		.shiba = &path,
	};
	struct slab *slab;
	void *ret;

	ret = __do_kmalloc_node(NULL, flags, node, token, &ac);
	if (!ret) {
		path = SHIBA_MISS;
	} else if (path != SHIBA_OTHER) {
		slab = IS_ALIGNED((unsigned long)ret, SZ_2K) &&
		       virt_addr_valid(ret) ? virt_to_slab(ret) : NULL;
		if (!slab || slab->slab_cache != kmalloc_slab(SZ_2K, NULL, flags,
							      token, ac.alloc_flags))
			path = SHIBA_BAD;
	}
	shiba_path_record(path);
	return ret;
}

/* Only one reader. Keep the task alive even if it hands off the fd. */
static int shiba_path_open(struct inode *inode, struct file *file)
{
	int ret = 0;

	spin_lock(&shiba_reader_lock);
	if (shiba_reader) {
		ret = -EBUSY;
	} else {
		memset(shiba_task, 0, sizeof(shiba_task));
		get_task_struct(current);
		WRITE_ONCE(shiba_reader, current);
	}
	spin_unlock(&shiba_reader_lock);
	return ret;
}

static int shiba_path_release(struct inode *inode, struct file *file)
{
	struct task_struct *reader;

	spin_lock(&shiba_reader_lock);
	reader = shiba_reader;
	WRITE_ONCE(shiba_reader, NULL);
	spin_unlock(&shiba_reader_lock);
	put_task_struct(reader);
	return 0;
}

static int shiba_path_row(char *buf, size_t len, const char *label, const u64 *v)
{
	return scnprintf(buf, len, "%s direct=%llu empty=%llu fallback=%llu other=%llu miss=%llu bad=%llu\n",
			 label, v[SHIBA_DIRECT], v[SHIBA_EMPTY], v[SHIBA_FALLBACK],
			 v[SHIBA_OTHER], v[SHIBA_MISS], v[SHIBA_BAD]);
}

static ssize_t shiba_path_read(struct file *file, char __user *dst,
			       size_t size, loff_t *pos)
{
	u64 totals[SHIBA_PATHS];
	char buf[512];
	int i, len;

	if (READ_ONCE(shiba_reader) != current)
		return -EPERM;
	if (*pos)
		return 0;

	/* Independent monotonic totals. The caller takes one full sample. */
	for (i = 0; i < SHIBA_PATHS; i++)
		totals[i] = atomic64_read(&shiba_all[i]);
	len = shiba_path_row(buf, sizeof(buf), "all", totals);
	len += shiba_path_row(buf + len, sizeof(buf) - len, "task", shiba_task);
	if (size < len)
		return -EINVAL;
	return simple_read_from_buffer(dst, size, pos, buf, len);
}

static const struct proc_ops shiba_path_ops = {
	.proc_open = shiba_path_open,
	.proc_read = shiba_path_read,
	.proc_lseek = default_llseek,
	.proc_release = shiba_path_release,
};

static int __init shiba_path_init(void)
{
	return proc_create("shiba_skb_path", 0400, NULL, &shiba_path_ops) ? 0 : -ENOMEM;
}
late_initcall(shiba_path_init);
