/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_WLAN_ROOT_SCAN_H
#define SHIBA_WLAN_ROOT_SCAN_H

/* Temporary PCI functions have no MMIO in their bus or device data.
 * Only the scanner may consult a live route, and only until stop.
 */
struct shiba_phy_io;
static struct shiba_phy_io *shiba_live_io;
static bool shiba_decode_pending(const struct shiba_phy_io *regs);
static int shiba_live_read(struct shiba_phy_io *regs, bool child, u32 offset, u32 *value);

struct shiba_root_image {
	u32 words[PCI_CFG_SPACE_SIZE / sizeof(u32)];
	u32 baseline[PCI_CFG_SPACE_SIZE / sizeof(u32)];
	u32 overlay[PCI_CFG_SPACE_SIZE / sizeof(u32)];
	struct pci_bus *bus;
	struct task_struct *owner;
	unsigned int reads;
	unsigned int writes;
	bool ready;
	bool stopping;
	bool failed;
	bool removed;
};

static struct shiba_root_image shiba_root, shiba_ep;

#include "shiba-wlan-live-config.h"

static bool shiba_root_word(int offset)
{
	switch (offset) {
	case 0 ... 0x44:
	case 0x50:
	case 0x70 ... 0x80:
	case 0x8c:
	case 0x94 ... 0xa0:
		return true;
	default:
		return false;
	}
}

/* Capture the idle bridge or the verified, active CFG0 route.
 * Exclude MSI message registers, Root Status and all extended space.
 */
static int shiba_root_capture(void __iomem *dbi, u32 buses)
{
	u32 *words = shiba_root.words;
	unsigned int pass, i;

	shiba_root.ready = false;
	shiba_ep.ready = false;
	if (buses && buses != 0x00010100)
		return -EINVAL;
	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < ARRAY_SIZE(shiba_root.words); i++) {
			u32 value;

			if (!shiba_root_word(i * 4))
				continue;
			value = readl(dbi + i * 4);
			if (value == ~0U || (pass && words[i] != value))
				return -EAGAIN;
			words[i] = value;
		}
	}
	if (words[0] != 0xa5a5144d || words[1] != 0x00100000 || words[2] != 1 ||
	    words[3] != 0x00010000 || words[4] != 4 || words[5] || words[6] != buses || words[7] ||
	    words[8] || words[9] != 0x00010001 || words[10] || words[11] || words[12] ||
	    words[13] != 0x40 || words[14] || words[15] != 0x1ff ||
	    words[0x40 / 4] != 0xc9c35001 || words[0x44 / 4] != 8 ||
	    words[0x50 / 4] != 0x008a7005 || words[0x70 / 4] != 0x00420010 ||
	    words[0x8c / 4] != 0x00010000)
		return -ENODEV;

	/* Match the private class view without writing the DBI override. */
	words[2] |= PCI_CLASS_BRIDGE_PCI_NORMAL << 8;
	shiba_root.ready = true;
	return 0;
}

static int shiba_root_snapshot(void __iomem *dbi)
{
	return shiba_root_capture(dbi, 0);
}

static bool shiba_ep_word(int offset)
{
	switch (offset) {
	case 0 ... 0x24:
	case 0x2c ... 0x34:
	case 0x3c:
	case 0x48:
	case 0x4c:
	case 0x58:
	case 0x68:
	case 0xac ... 0xbc:
	case 0xd0 ... 0xd8:
		return true;
	default:
		return false;
	}
}

/* Use the same guarded single-dword reader as the existing CFG0 test.
 * Neither the MSI address nor the vendor capability body is needed.
 */
static int shiba_ep_snapshot(void *ctx, int (*read_word)(void *, u32, u32 *))
{
	u32 *w = shiba_ep.words;
	unsigned int pass, i;

	shiba_ep.ready = false;
	if (!shiba_root.ready || shiba_root.words[6] != 0x00010100)
		return -ENODATA;
	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < ARRAY_SIZE(shiba_ep.words); i++) {
			u32 value;
			int ret;

			if (!shiba_ep_word(i * 4))
				continue;
			ret = read_word(ctx, i * 4, &value);
			if (ret)
				return ret;
			if (value == ~0U || (pass && w[i] != value))
				return -EAGAIN;
			w[i] = value;
		}
	}
	if (w[0] != 0x444414e4 || w[1] != 0x00100000 || w[2] != 0x02800003 || w[3] ||
	    w[4] != 4 || w[5] || w[6] != 4 || w[7] || w[8] != 0xc || w[9] ||
	    w[11] != 0x439814e4 || w[12] || w[13] != 0x48 || w[15] != 0x100 ||
	    w[0x48 / 4] != 0xfe035801 || (w[0x4c / 4] & 0xffff) != 0x4108 ||
	    w[0x58 / 4] != 0x008a6805 || w[0x68 / 4] != 0x0038ac09 ||
	    w[0xac / 4] != 0x00020010 || w[0xb0 / 4] != 0x10008f82 ||
	    (w[0xb4 / 4] & 0xffff) != 0x2c10 || w[0xb8 / 4] != 0x0046f813 ||
	    w[0xbc / 4] != 0x10110000 || w[0xd0 / 4] != 0x0009081f ||
	    (w[0xd4 / 4] & 0xffff))
		return -ENODEV;
	shiba_ep.ready = true;
	return 0;
}

static struct shiba_root_image *
shiba_scan_access(struct pci_bus *bus, unsigned int devfn, int pos, int size)
{
	struct shiba_root_image *image;
	bool child;

	if (READ_ONCE(shiba_root.owner) != current || shiba_root.failed || !bus)
		return NULL;
	child = bus == shiba_ep.bus;
	image = child ? &shiba_ep : &shiba_root;
	if (bus != image->bus)
		return NULL;
	if (devfn || pos < 0 || (size != 1 && size != 2 && size != 4) ||
	    (pos & (size - 1)) || !(child ? shiba_ep_word(pos & ~3) : shiba_root_word(pos & ~3))) {
		shiba_root.failed = true;
		pr_err("PCI scan refused bus %u function %x offset %x width %d\n",
		       bus->number, devfn, pos, size);
		return NULL;
	}
	return image;
}

static int shiba_root_read(struct pci_bus *bus, unsigned int devfn, int pos, int size, u32 *value)
{
	struct shiba_root_image *image = shiba_scan_access(bus, devfn, pos, size);
	unsigned int index = pos / 4;
	u32 word;

	*value = ~0U;
	if (!image)
		return PCIBIOS_DEVICE_NOT_FOUND;
	if (++image->reads > 512) {
		shiba_root.failed = true;
		return PCIBIOS_DEVICE_NOT_FOUND;
	}
	word = image->words[index];
	if (shiba_config.active) {
		if (!shiba_config_read(image, index * 4, &word)) {
			shiba_root.failed = true;
			pr_err("PCI config read failed bus %u offset %x\n", bus->number, pos);
			return PCIBIOS_DEVICE_NOT_FOUND;
		}
	} else if (shiba_live_io) {
		u32 raw;

		if (shiba_live_read(shiba_live_io, image == &shiba_ep, index * 4, &raw) ||
		    raw != image->baseline[index]) {
			shiba_root.failed = true;
			pr_err("PCI scan lost live match bus %u offset %x\n", bus->number, pos);
			return PCIBIOS_DEVICE_NOT_FOUND;
		}
		/* Supply live data except for the virtual bridge class
		 * and words changed by the RAM-only write callbacks.
		 */
		word = (raw & ~image->overlay[index]) | (word & image->overlay[index]);
	}
	*value = (word >> (8 * (pos & 3))) & (~0U >> (32 - 8 * size));
	return PCIBIOS_SUCCESSFUL;
}

/* Use the same exact sequence for RAM replay and live configuration.
 * The last request belongs to pci_stop_dev(), endpoint first.
 */
static int shiba_root_write(struct pci_bus *bus, unsigned int devfn, int pos, int size, u32 value)
{
	static const struct shiba_request {
		u8 pos;
		u8 size;
		u32 value;
		u32 result;
	} root[] = {
		{ 0x8c, 2, 0x10, 0x10 },
		{ 0x04, 2, 0x400, 0x400 }, { 0x04, 2, 0, 0 },
		{ 0x10, 4, ~0U, 0xfff00004 }, { 0x10, 4, 4, 4 },
		{ 0x14, 4, ~0U, ~0U }, { 0x14, 4, 0, 0 },
		{ 0x38, 4, 0xfffff800, 0xffff0000 }, { 0x38, 4, 0, 0 },
		{ 0x1c, 2, 0xe0f0, 0xe0f0 }, { 0x1c, 2, 0, 0 },
		{ 0x28, 4, ~0U, ~0U }, { 0x28, 4, 0, 0 },
		{ 0x3e, 2, 2, 2 },
		{ 0x44, 2, 0x8008, 8 }, { 0x44, 2, 0x8008, 8 },
	};
	static const struct shiba_request ep[] = {
		{ 0x04, 2, 0x400, 0x400 }, { 0x04, 2, 0, 0 },
		{ 0x10, 4, ~0U, 0xffff0004 }, { 0x10, 4, 4, 4 },
		{ 0x14, 4, ~0U, ~0U }, { 0x14, 4, 0, 0 },
		{ 0x18, 4, ~0U, 0xffc00004 }, { 0x18, 4, 4, 4 },
		{ 0x1c, 4, ~0U, ~0U }, { 0x1c, 4, 0, 0 },
		{ 0x20, 4, ~0U, 0xfff0000c }, { 0x20, 4, 0xc, 0xc },
		{ 0x24, 4, ~0U, ~0U }, { 0x24, 4, 0, 0 },
		{ 0x30, 4, 0xfffff800, 0 }, { 0x30, 4, 0, 0 },
		{ 0xbc, 2, 0, 0 },
		{ 0x4c, 2, 0xc008, 0x4008 }, { 0x4c, 2, 0xc008, 0x4008 },
	};
	struct shiba_root_image *image = shiba_scan_access(bus, devfn, pos, size);
	const struct shiba_request *requests;
	unsigned int n, count;
	u32 *word, mask, shift;

	if (!image)
		return PCIBIOS_SET_FAILED;
	requests = image == &shiba_ep ? ep : root;
	count = image == &shiba_ep ? ARRAY_SIZE(ep) : ARRAY_SIZE(root);
	n = image->writes;
	if (n >= count || shiba_root.stopping != (n + 1 == count) ||
	    (image == &shiba_root && shiba_ep.bus && shiba_ep.writes != ARRAY_SIZE(ep)) ||
	    requests[n].pos != pos || requests[n].size != size || requests[n].value != value) {
		shiba_root.failed = true;
		pr_err("PCI scan refused bus %u write %u offset %x width %d\n",
		       bus->number, n + 1, pos, size);
		return PCIBIOS_SET_FAILED;
	}
	if (shiba_config.active) {
		if (!shiba_config_write(image, pos, size, value, requests[n].result)) {
			shiba_root.failed = true;
			pr_err("PCI config write failed bus %u write %u offset %x\n",
			       bus->number, n + 1, pos);
			return PCIBIOS_SET_FAILED;
		}
	} else {
		shift = 8 * (pos & 3);
		mask = size == 2 ? 0xffff : ~0U;
		word = &image->words[pos / 4];
		*word = (*word & ~(mask << shift)) | (requests[n].result << shift);
		image->overlay[pos / 4] |= mask << shift;
	}
	image->writes++;
	return PCIBIOS_SUCCESSFUL;
}

static void shiba_scan_removed(struct pci_bus *bus)
{
	if (bus == shiba_ep.bus && !shiba_root.removed && !shiba_ep.removed)
		shiba_ep.removed = true;
	else if (bus == shiba_root.bus && !shiba_root.removed &&
		 (!shiba_ep.bus || shiba_ep.removed))
		shiba_root.removed = true;
	else
		shiba_root.failed = true;
}

static struct pci_ops shiba_root_ops = {
	.read = shiba_root_read,
	.write = shiba_root_write,
	.remove_bus = shiba_scan_removed,
};

/* Re-read all captured fields before using the layout and after stop.
 * The only persistent change allowed during the claims is PME disable.
 */
static bool shiba_config_verify(bool child, bool claims)
{
	struct shiba_root_image *image = child ? &shiba_ep : &shiba_root;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(image->words); i++) {
		unsigned int off = i * 4;
		u32 word, want = image->baseline[i];

		if (!(child ? shiba_ep_word(off) : shiba_root_word(off)))
			continue;
		if (!child && off == PCI_CLASS_REVISION)
			want |= PCI_CLASS_BRIDGE_PCI_NORMAL << 8;
		if (child && claims && off == 0x4c)
			want &= ~PCI_PM_CTRL_PME_ENABLE;
		if (!shiba_config_read(image, off, &word) || word != want) {
#if defined(CONFIG_SHIBA_RAM_WLAN_STATION) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
			pr_err("station config verification failed bus=%u offset=%x\n", child, off);
#endif
			return false;
		}
	}
	return true;
}

/* Suppress resourceN before device_add() creates sysfs attributes.
 * Never affect a function outside these temporary buses.
 */
static void shiba_scan_no_mmap(struct pci_dev *dev)
{
	if (READ_ONCE(shiba_root.owner) == current && dev->bus == shiba_ep.bus &&
	    dev->bus->ops == &shiba_root_ops)
		dev->non_mappable_bars = 1;
}
DECLARE_PCI_FIXUP_HEADER(0x14e4, 0x4444, shiba_scan_no_mmap);

#ifdef CONFIG_SHIBA_WLAN_CLIENT
/* pci_scan_single_device() creates mmap attributes before returning.
 * Hide the port's internal BAR before we can validate its sizing.
 */
static void shiba_port_no_mmap(struct pci_dev *dev)
{
	if (READ_ONCE(shiba_root.owner) == current && dev->bus == shiba_root.bus &&
	    dev->bus->ops == &shiba_root_ops && !dev->devfn)
		dev->non_mappable_bars = 1;
}
DECLARE_PCI_FIXUP_HEADER(0x144d, 0xa5a5, shiba_port_no_mmap);
#endif

static int shiba_scan_child(struct pci_bus *bus, struct pci_dev *port, int domain, bool claim)
{
	struct pci_bus *child;
	struct pci_dev *dev;

	if (pci_find_bus(domain, 1))
		return -EBUSY;
	child = pci_add_new_bus(bus, port, 1);
	if (!child) {
		/* pci_alloc_child_bus sets this before device_register(). */
		port->subordinate = NULL;
		return -ENODEV;
	}
	shiba_ep.bus = child;
	if (shiba_root.failed || child->parent != bus || child->self != port ||
	    port->subordinate != child || pci_find_bus(domain, 1) != child ||
	    !(child->bus_flags & PCI_BUS_FLAGS_NO_EXTCFG) ||
	    !(child->bus_flags & PCI_BUS_FLAGS_NO_MSI))
		return -EIO;
	dev = pci_scan_single_device(child, 0);
	if (!dev || shiba_root.failed || shiba_ep.writes != 18 ||
	    !device_is_registered(&dev->dev) || dev->driver || dev->subordinate ||
	    dev->vendor != 0x14e4 || dev->device != 0x4444 ||
	    dev->subsystem_vendor != 0x14e4 || dev->subsystem_device != 0x4398 ||
	    dev->class != 0x028000 || dev->revision != 3 ||
	    dev->hdr_type != PCI_HEADER_TYPE_NORMAL || dev->cfg_size != PCI_CFG_SPACE_SIZE ||
	    dev->pcie_cap != 0xac || dev->pm_cap != 0x48 || dev->msi_cap != 0x58 ||
	    dev->current_state != PCI_D0 || dev->broken_intx_masking ||
	    pci_resource_len(dev, 0) != 0x10000 || pci_resource_len(dev, 2) != 0x400000 ||
	    pci_resource_len(dev, 4) != 0x100000 || pci_resource_len(dev, PCI_ROM_RESOURCE))
		return -EIO;
	if (shiba_config.active && (shiba_config.stores[1] != 18 ||
				    shiba_config.depth != 1 || !shiba_config_verify(true, true)))
		return -EIO;
	return claim ? shiba_claim_layout(port, dev, shiba_live_io) : 0;
}

/* Scan only function zero. Never enable driver binding. The snapshot
 * caller runs after isolation. The live caller takes the rescan lock
 * before both device locks and keeps the route up through stop.
 */
static int shiba_scan_locked(struct shiba_phy_io *regs, bool claim)
{
	struct pci_host_bridge *host;
	struct pci_bus *bus;
	struct pci_dev *dev;
	bool paired = shiba_ep.ready;
	LIST_HEAD(resources);
	int domain, ret = -EIO;

	shiba_config = (struct shiba_config_state) { .active = shiba_direct_config(regs) };
	if (!shiba_root.ready || paired != !!shiba_root.words[6] ||
	    (regs && !paired) || (claim && !regs) || (shiba_config.active && !claim))
		return -ENODATA;
	shiba_root.ready = false;
	shiba_ep.ready = false;
	if (claim) {
		ret = request_resource(&iomem_resource, &shiba_aperture);
		if (ret)
			return ret;
		pci_add_resource(&resources, &shiba_aperture);
		if (list_empty(&resources)) {
			ret = -ENOMEM;
			goto release;
		}
		ret = -EIO;
	}
	bus = pci_create_root_bus(NULL, 0, &shiba_root_ops, NULL, &resources);
	if (!bus) {
		pci_free_resource_list(&resources);
		ret = -ENODEV;
		goto release;
	}
	if (regs) {
		memcpy(shiba_root.baseline, shiba_root.words, sizeof(shiba_root.words));
		shiba_root.baseline[2] = 1; /* Raw class and revision, checked at capture. */
		shiba_root.overlay[2] = 0xffffff00;
		memcpy(shiba_ep.baseline, shiba_ep.words, sizeof(shiba_ep.words));
		shiba_live_io = regs;
	}
	host = to_pci_host_bridge(bus->bridge);
	domain = pci_domain_nr(bus);
	host->native_ltr = 0;
	bus->bus_flags |= PCI_BUS_FLAGS_NO_EXTCFG | PCI_BUS_FLAGS_NO_MSI;
	shiba_root.bus = bus;
	WRITE_ONCE(shiba_root.owner, current);
	dev = pci_scan_single_device(bus, 0);
	/* SERR and RRS were enabled during scanning. Restore both
	 * before the live child route and memory layout checks.
	 */
	if (shiba_config.active && (shiba_config_restore(false) || shiba_config.stores[0] != 14 ||
				    shiba_config.undos != 2 || !shiba_config_verify(false, false)))
		shiba_root.failed = true;
	if (dev && !shiba_root.failed && shiba_root.writes == 15 &&
	    device_is_registered(&dev->dev) && !dev->driver && !dev->subordinate &&
	    dev->vendor == 0x144d && dev->device == 0xa5a5 &&
	    dev->class == PCI_CLASS_BRIDGE_PCI_NORMAL && dev->revision == 1 &&
	    dev->hdr_type == PCI_HEADER_TYPE_BRIDGE && dev->cfg_size == PCI_CFG_SPACE_SIZE &&
	    dev->pcie_cap == 0x70 && dev->pm_cap == 0x40 && dev->msi_cap == 0x50 &&
	    dev->current_state == PCI_D0 && dev->config_rrs_sv && !dev->broken_intx_masking &&
	    pci_resource_len(dev, 0) == 0x100000 &&
	    pci_resource_len(dev, PCI_ROM_RESOURCE) == 0x10000)
		ret = paired ? shiba_scan_child(bus, dev, domain, claim) : 0;
	shiba_root.stopping = true;
	pci_stop_root_bus(bus);
	if (shiba_config.active && (shiba_config_restore(true) || shiba_config.undos != 3 ||
				    !shiba_config_verify(true, false) ||
				    !shiba_config_verify(false, false)))
		shiba_root.failed = true;
	WRITE_ONCE(shiba_root.owner, NULL);
	shiba_live_io = NULL;
	pci_remove_root_bus(bus);
	shiba_ep.bus = NULL;
	shiba_root.bus = NULL;
	pci_free_host_bridge(host);
	if (pci_find_bus(domain, 0) || shiba_root.failed || !shiba_root.removed ||
	    shiba_root.writes != 16 || (paired && (pci_find_bus(domain, 1) ||
						  !shiba_ep.removed || shiba_ep.writes != 19)))
		ret = -EIO;
	if (ret)
		pr_err("PCI scan failed reads=%u/%u writes=%u/%u rejected=%d\n",
		       shiba_root.reads, shiba_ep.reads, shiba_root.writes, shiba_ep.writes,
		       shiba_root.failed);
	else if (regs)
		goto release;
	else if (paired)
		pr_info("EP scan id=444414e4 class=02800003 cfg=256 reads=%u/%u setup=15/18 stop=ep/root buses=1/0 hw_writes=0 removed=1\n",
			shiba_root.reads, shiba_ep.reads);
	else
		pr_info("Root scan id=a5a5144d class=06040001 cfg=256 reads=%u setup=15 stop=1 hw_writes=0 removed=1\n",
			shiba_root.reads);
release:
	/* Keep the exclusive parent until reboot if either command
	 * could still decode memory after both close attempts.
	 */
	if (claim && shiba_decode_pending(regs)) {
		pr_err("PCI memory decode unconfirmed, keeping aperture until reboot\n");
		return -EIO;
	}
	if (claim && (shiba_aperture.child || shiba_aperture.parent != &iomem_resource ||
		      release_resource(&shiba_aperture) || shiba_aperture.parent))
		return -EIO;
	return ret;
}

static int shiba_root_enumerate(void)
{
	int ret;

	pci_lock_rescan_remove();
	ret = shiba_scan_locked(NULL, false);
	pci_unlock_rescan_remove();
	return ret;
}

#endif /* SHIBA_WLAN_ROOT_SCAN_H */
