/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_WLAN_ROOT_SCAN_H
#define SHIBA_WLAN_ROOT_SCAN_H

/* One-shot scan of the captured Type 1 function. No register mapping,
 * parent device, firmware node or downstream path survives into PCI.
 * A bus reference held past removal must not refer to a stack object.
 */
struct shiba_root_image {
	u32 words[PCI_CFG_SPACE_SIZE / sizeof(u32)];
	struct pci_bus *bus;
	struct task_struct *owner;
	unsigned int reads;
	unsigned int writes;
	bool ready;
	bool stopping;
	bool failed;
};

static struct shiba_root_image shiba_root;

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

/* Called with the measured idle bridge header and all windows disabled.
 * Exclude MSI message registers, Root Status and all extended space.
 */
static int shiba_root_snapshot(void __iomem *dbi)
{
	u32 *words = shiba_root.words;
	unsigned int pass, i;

	shiba_root.ready = false;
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
	    words[3] != 0x00010000 || words[4] != 4 || words[5] || words[6] || words[7] ||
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

static bool shiba_root_access(struct pci_bus *bus, unsigned int devfn, int pos, int size)
{
	if (READ_ONCE(shiba_root.owner) != current || shiba_root.failed ||
	    bus != shiba_root.bus)
		return false;
	if (devfn || pos < 0 || (size != 1 && size != 2 && size != 4) ||
	    (pos & (size - 1)) || !shiba_root_word(pos & ~3)) {
		shiba_root.failed = true;
		pr_err("Root scan refused function %x offset %x width %d\n", devfn, pos, size);
		return false;
	}
	return true;
}

static int shiba_root_read(struct pci_bus *bus, unsigned int devfn, int pos, int size, u32 *value)
{
	*value = ~0U;
	if (!shiba_root_access(bus, devfn, pos, size))
		return PCIBIOS_DEVICE_NOT_FOUND;
	if (++shiba_root.reads > 512) {
		shiba_root.failed = true;
		return PCIBIOS_DEVICE_NOT_FOUND;
	}
	*value = (shiba_root.words[pos / 4] >> (8 * (pos & 3))) & (~0U >> (32 - 8 * size));
	return PCIBIOS_SUCCESSFUL;
}

/* The first 14 writes were verified on silicon. Model size masks and
 * both PME acknowledgements in RAM. The last one belongs to pci_stop_dev().
 */
static int shiba_root_write(struct pci_bus *bus, unsigned int devfn, int pos, int size, u32 value)
{
	static const struct {
		u8 pos;
		u8 size;
		u32 value;
		u32 result;
	} requests[] = {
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
	unsigned int n = shiba_root.writes;
	u32 *word, mask, shift;

	if (!shiba_root_access(bus, devfn, pos, size))
		return PCIBIOS_SET_FAILED;
	if (n >= ARRAY_SIZE(requests) || shiba_root.stopping != (n == 15) ||
	    requests[n].pos != pos || requests[n].size != size || requests[n].value != value) {
		shiba_root.failed = true;
		pr_err("Root scan refused write %u offset %x width %d\n", n + 1, pos, size);
		return PCIBIOS_SET_FAILED;
	}
	shift = 8 * (pos & 3);
	mask = size == 2 ? 0xffff : ~0U;
	word = &shiba_root.words[pos / 4];
	*word = (*word & ~(mask << shift)) | (requests[n].result << shift);
	shiba_root.writes++;
	return PCIBIOS_SUCCESSFUL;
}

static struct pci_ops shiba_root_ops = {
	.read = shiba_root_read,
	.write = shiba_root_write,
};

/* Run after unmapping DBI, restoring isolation and dropping the UFS
 * and port locks. Do not add devices for binding or scan any child bus.
 */
static int shiba_root_enumerate(void)
{
	struct pci_host_bridge *host;
	struct pci_bus *bus;
	struct pci_dev *dev;
	LIST_HEAD(resources);
	int domain, ret = -EIO;

	if (!shiba_root.ready)
		return -ENODATA;
	shiba_root.ready = false;
	pci_lock_rescan_remove();
	bus = pci_create_root_bus(NULL, 0, &shiba_root_ops, NULL, &resources);
	if (!bus) {
		ret = -ENODEV;
		goto unlock;
	}
	host = to_pci_host_bridge(bus->bridge);
	domain = pci_domain_nr(bus);
	host->native_ltr = 0;
	bus->bus_flags |= PCI_BUS_FLAGS_NO_EXTCFG | PCI_BUS_FLAGS_NO_MSI;
	shiba_root.bus = bus;
	WRITE_ONCE(shiba_root.owner, current);
	dev = pci_scan_single_device(bus, 0);
	if (dev && !shiba_root.failed && shiba_root.writes == 15 &&
	    device_is_registered(&dev->dev) && !dev->driver && !dev->subordinate &&
	    dev->vendor == 0x144d && dev->device == 0xa5a5 &&
	    dev->class == PCI_CLASS_BRIDGE_PCI_NORMAL && dev->revision == 1 &&
	    dev->hdr_type == PCI_HEADER_TYPE_BRIDGE && dev->cfg_size == PCI_CFG_SPACE_SIZE &&
	    dev->pcie_cap == 0x70 && dev->pm_cap == 0x40 && dev->msi_cap == 0x50 &&
	    dev->current_state == PCI_D0 && dev->config_rrs_sv && !dev->broken_intx_masking &&
	    pci_resource_len(dev, 0) == 0x100000 &&
	    pci_resource_len(dev, PCI_ROM_RESOURCE) == 0x10000)
		ret = 0;
	shiba_root.stopping = true;
	pci_stop_root_bus(bus);
	WRITE_ONCE(shiba_root.owner, NULL);
	shiba_root.bus = NULL;
	pci_remove_root_bus(bus);
	pci_free_host_bridge(host);
	if (pci_find_bus(domain, 0) || shiba_root.failed || shiba_root.writes != 16)
		ret = -EIO;
	if (ret)
		pr_err("Root scan failed reads=%u writes=%u rejected=%d\n",
		       shiba_root.reads, shiba_root.writes, shiba_root.failed);
	else
		pr_info("Root scan id=a5a5144d class=06040001 cfg=256 reads=%u setup=15 stop=1 hw_writes=0 removed=1\n",
			shiba_root.reads);
unlock:
	pci_unlock_rescan_remove();
	return ret;
}

#endif /* SHIBA_WLAN_ROOT_SCAN_H */
