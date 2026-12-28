/* SPDX-License-Identifier: GPL-2.0-only */
/* Included only from slub.c. No allocation or object dereference in hooks. */
#ifdef CONFIG_SHIBA_RAM_WLAN_SPARE
static atomic64_t shiba_saved, shiba_checked, shiba_flush, shiba_objects;
static atomic64_t shiba_bad;

static void shiba_spare_error(const char *stage, unsigned int size,
			      unsigned int index)
{
	atomic64_inc(&shiba_bad);
	printk_deferred_once(KERN_ERR "shiba spare: %s size=%u index=%u\n",
			     stage, size, index);
}

/*
 * Run with the same exclusion as the assignment to pcs->spare. Partial
 * sheaves can come back from a prefill. Only the live prefix is defined.
 * Refuse to sample an unexpected capacity instead of truncating the copy.
 */
static noinline void shiba_spare_save(struct kmem_cache *s,
				      struct slub_percpu_sheaves *pcs)
{
	struct slab_sheaf *spare = pcs->spare;
	unsigned int i, nr;

	pcs->shadow.owner = NULL;
	if (unlikely(!IS_ALIGNED((unsigned long)spare, sizeof(void *)) ||
		     !virt_addr_valid(spare))) {
		shiba_spare_error("install-owner", 0, 0);
		return;
	}
	nr = READ_ONCE(spare->size);
	if (unlikely(spare->cache != s || nr > s->sheaf_capacity ||
		     s->sheaf_capacity > ARRAY_SIZE(pcs->shadow.objects))) {
		shiba_spare_error("install-header", nr, 0);
		return;
	}
	for (i = 0; i < nr; i++) {
		void *p = READ_ONCE(spare->objects[i]);

		if (unlikely(!IS_ALIGNED((unsigned long)p, sizeof(void *)) ||
			     !virt_addr_valid(p))) {
			shiba_spare_error("install-entry", nr, i);
			return;
		}
		pcs->shadow.objects[i] = p;
	}
	pcs->shadow.size = nr;
	pcs->shadow.owner = spare;
	atomic64_inc(&shiba_saved);
}

/*
 * Check while the spare is exclusively owned, before a swap, a transfer
 * to the barn or a bulk free, which can reorder the entries. CPU teardown
 * has the same exclusion because the target CPU is already offline.
 */
static noinline void shiba_spare_check(struct kmem_cache *s,
				       struct slub_percpu_sheaves *pcs, bool flush)
{
	struct slab_sheaf *spare = pcs->spare;
	struct slab_sheaf *owner = READ_ONCE(pcs->shadow.owner);
	unsigned int i, nr;

	pcs->shadow.owner = NULL;
	if (unlikely(!spare || spare != owner)) {
		shiba_spare_error("remove-owner", 0, 0);
		return;
	}
	nr = READ_ONCE(spare->size);
	if (unlikely(spare->cache != s || nr != pcs->shadow.size ||
		     nr > s->sheaf_capacity || nr > ARRAY_SIZE(pcs->shadow.objects) ||
		     (flush && (!nr || nr != s->sheaf_capacity)))) {
		shiba_spare_error("remove-header", nr, 0);
		return;
	}
	for (i = 0; i < nr; i++) {
		if (unlikely(READ_ONCE(spare->objects[i]) != pcs->shadow.objects[i])) {
			shiba_spare_error("remove-entry", nr, i);
			return;
		}
	}
	atomic64_inc_return_release(&shiba_checked);
	if (flush) {
		atomic64_add(nr, &shiba_objects);
		atomic64_inc_return_release(&shiba_flush);
	}
}

static ssize_t shiba_spare_read(struct file *file, char __user *dst,
				size_t count, loff_t *pos)
{
	char buf[192];
	u64 flush, objects, checked, saved;
	int len;

	if (*pos)
		return 0;
	if (count < sizeof(buf))
		return -EINVAL;
	/* Read dependent counters first. Totals include interrupt work. */
	flush = atomic64_read_acquire(&shiba_flush);
	objects = atomic64_read(&shiba_objects);
	checked = atomic64_read_acquire(&shiba_checked);
	saved = atomic64_read(&shiba_saved);
	len = scnprintf(buf, sizeof(buf),
			"saved=%llu checked=%llu flush=%llu objects=%llu bad=%lld\n",
			saved, checked, flush, objects, atomic64_read(&shiba_bad));
	return simple_read_from_buffer(dst, count, pos, buf, len);
}

static const struct proc_ops shiba_spare_ops = {
	.proc_read = shiba_spare_read,
};

static int __init shiba_spare_init(void)
{
	return proc_create("shiba_spare", 0400, NULL, &shiba_spare_ops) ? 0 : -ENOMEM;
}
late_initcall(shiba_spare_init);
#else
static inline void shiba_spare_save(struct kmem_cache *s, struct slub_percpu_sheaves *pcs) {}
static inline void shiba_spare_check(struct kmem_cache *s, struct slub_percpu_sheaves *pcs,
				     bool flush) {}
#endif
