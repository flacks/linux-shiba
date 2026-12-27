/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_WLAN_LIVE_CONFIG_H
#define SHIBA_WLAN_LIVE_CONFIG_H

static bool shiba_direct_config(const struct shiba_phy_io *regs);
static void __iomem *shiba_config_base(struct shiba_phy_io *regs, bool child);
static bool shiba_config_route(struct shiba_phy_io *regs);

/* Only the rescan owner may issue these accesses. Root Control can
 * remain changed while one sizing pair or Bridge Control is in flight.
 * Restore both before scanning the child, which needs only one slot.
 */
struct shiba_config_change {
	u32 target;
	u8 pos;
	u8 width;
	u8 restores;
	bool child;
};

static struct shiba_config_state {
	struct shiba_config_change changes[2];
	unsigned int depth;
	unsigned int stores[2];
	unsigned int undos;
	bool active;
	bool pme;
#if defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	bool pme_child;
#endif
	bool client_drained;
} shiba_config;

/* The live endpoint can still assert its read-only INTx indication
 * after MSI is disabled. Ignore only that status bit while dismantling
 * a drained client. Keep all command, error and port checks exact.
 */
static u32 shiba_ep_command_status(u32 word)
{
	if (shiba_config.client_drained)
		word &= ~(PCI_STATUS_INTERRUPT << 16);
	return word;
}

/* Sticky failure on a pending wake, even if it first appears during
 * rollback. Exclude only the W1C bit when checking a rollback value.
 */
static u32 shiba_config_pm(u32 word, bool child)
{
	if (word & PCI_PM_CTRL_PME_STATUS) {
#if defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
		if (!shiba_config.pme)
			shiba_config.pme_child = child;
#else
		(void)child;
#endif
		shiba_config.pme = true;
	}
	return word & ~PCI_PM_CTRL_PME_STATUS;
}

/* Check the independent controls around the field being sampled.
 * The caller checks that field itself, including its other halfword.
 * The immutable route check also brackets every endpoint access.
 */
static bool shiba_config_sample(bool child, unsigned int off, u32 *value, bool undo)
{
	void __iomem *root = shiba_config_base(shiba_live_io, false);
	void __iomem *base = child ? shiba_config_base(shiba_live_io, true) : root;

	if (!shiba_config_route(shiba_live_io) || readl(root) != 0xa5a5144d ||
	    ((child || off != PCI_COMMAND) &&
	     readl(root + PCI_COMMAND) != shiba_root.words[PCI_COMMAND / 4]) ||
	    ((child || off != PCI_INTERRUPT_LINE) &&
	     readl(root + PCI_INTERRUPT_LINE) != shiba_root.words[PCI_INTERRUPT_LINE / 4]) ||
	    ((child || off != 0x8c) && readl(root + 0x8c) != shiba_root.words[0x8c / 4]) ||
	    shiba_config_pm(readl(root + 0x44), false) != 8)
		return false;
	if (child && (readl(base) != 0x444414e4 ||
		      (off != PCI_COMMAND &&
		       shiba_ep_command_status(readl(base + PCI_COMMAND)) !=
			       shiba_ep.words[PCI_COMMAND / 4]) ||
		      (off != 0x4c && shiba_config_pm(readl(base + 0x4c), true) !=
				      shiba_ep.words[0x4c / 4])))
		return false;

	*value = readl(base + off);
	if (child && off == PCI_COMMAND)
		*value = shiba_ep_command_status(*value);
	if (off == (child ? 0x4c : 0x44))
		*value = shiba_config_pm(*value, child);
	return shiba_config_route(shiba_live_io) && (undo || !shiba_config.pme);
}

/* Return the hardware value, including legitimate all-one upper BAR
 * masks. Only the class field of the known Type 1 port is synthesized.
 */
static bool shiba_config_read(struct shiba_root_image *image, unsigned int off, u32 *word)
{
	bool child = image == &shiba_ep;

	if (!shiba_config_sample(child, off, word, false))
		return false;
	if (!child && off == PCI_CLASS_REVISION) {
		if (*word != 1)
			return false;
		*word |= PCI_CLASS_BRIDGE_PCI_NORMAL << 8;
	}
	return *word == image->words[off / 4];
}

static void shiba_config_store(bool child, int pos, int width, u32 value)
{
	void __iomem *addr = shiba_config_base(shiba_live_io, child) + pos;

	if (width == 2)
		writew(value, addr);
	else
		writel(value, addr);
}

/* The caller has checked the exact request, width, position and order.
 * Record the attempted change before the MMIO store. Linux can ignore a
 * failed write or skip the paired restore after a failed read.
 */
static bool shiba_config_write(struct shiba_root_image *image, int pos, int width,
			       u32 value, u32 result)
{
	bool child = image == &shiba_ep;
	unsigned int index = pos / 4, shift = (pos & 2) * 8;
	u32 mask = width == 2 ? 0xffff : ~0U;
	u32 original = image->baseline[index];
	struct shiba_config_change *entry;
	u32 before, after;
	bool restore;

	if (!shiba_config_read(image, index * 4, &before))
		return false;
	if (pos == (child ? 0x4c : 0x44)) {
		/* Both root requests and the child's stop are already
		 * satisfied. Disable only the child's PME enable at setup.
		 */
		if (!child)
			return before == 8;
		if (shiba_root.stopping)
			return (before & 0xffff) == 0x4008;
		if ((before & 0xffff) != 0x4108)
			return false;
		value = 0x4008;
	}

	after = (before & ~(mask << shift)) | (result << shift);
	restore = before != original;
	if (restore) {
		if (!shiba_config.depth || after != original)
			return false;
		entry = &shiba_config.changes[shiba_config.depth - 1];
		if (entry->child != child || entry->pos != pos ||
		    entry->width != width || entry->target != before)
			return false;
		entry->restores++;
	} else if (after != original) {
		if (shiba_config.depth == ARRAY_SIZE(shiba_config.changes))
			return false;
		entry = &shiba_config.changes[shiba_config.depth++];
		*entry = (struct shiba_config_change) {
			.target = after,
			.pos = pos,
			.width = width,
			.child = child,
		};
	}
	shiba_config_store(child, pos, width, value);
	shiba_config.stores[child]++;
	image->words[index] = after;
	if (!shiba_config_read(image, index * 4, &after))
		return false;
	if (restore)
		shiba_config.depth--;
	return true;
}

/* Run even when the access callbacks are closed after an error. Never
 * overwrite a foreign value. Allow just one retry of a dropped restore,
 * including any restore attempted by the PCI core. A retry fails the run.
 */
static int shiba_config_restore(bool child)
{
	struct shiba_root_image *image = child ? &shiba_ep : &shiba_root;
	int ret = 0;

	while (shiba_config.depth) {
		struct shiba_config_change *entry = &shiba_config.changes[shiba_config.depth - 1];
		unsigned int index = entry->pos / 4, shift = (entry->pos & 2) * 8;
		u32 orig = image->baseline[index], first, second;
		const char *reason = NULL;
		int attempt;

		if (entry->child != child) {
#if defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
			pr_err("station config failed stage=wrong-owner bus=%u offset=%x\n",
			       child, entry->pos);
#endif
			return -EIO;
		}
		for (attempt = 0; attempt < 2; attempt++) {
			if (attempt)
				ret = -EIO;
			if (!shiba_config_sample(child, index * 4, &first, true) ||
			    !shiba_config_sample(child, index * 4, &second, true)) {
				reason = reason ?: "sample";
				continue;
			}
			if (first != second) {
				reason = reason ?: "unstable";
				continue;
			}
			if (first == orig)
				break;
			if (first != entry->target) {
				reason = reason ?: "foreign";
				continue;
			}
			if (entry->restores >= 2) {
				reason = reason ?: "exhausted";
				continue;
			}
			entry->restores++;
			shiba_config_store(child, entry->pos, entry->width, orig >> shift);
			shiba_config.undos++;
			if (!shiba_config_sample(child, index * 4, &first, true)) {
				reason = reason ?: "readback";
				continue;
			}
			if (first == orig)
				break;
			reason = reason ?: (first == entry->target ? "dropped" : "changed");
		}
#if defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
		/* Report the first failure only after the existing retry. */
		if (reason)
			pr_err("station config failed stage=%s bus=%u offset=%x\n",
			       reason, child, entry->pos);
#endif
		if (attempt == 2) {
			pr_err("PCI config restore failed bus %u offset %x\n", child, entry->pos);
			return -EIO;
		}
		image->words[index] = orig;
		shiba_config.depth--;
	}
#if defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (shiba_config.pme)
		pr_err("station config failed stage=pme bus=%u\n", shiba_config.pme_child);
#endif
	return shiba_config.pme ? -EAGAIN : ret;
}

#endif
