/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_WLAN_RUNTIME_H
#define SHIBA_WLAN_RUNTIME_H

/*
 * Runtime-only CFG0 policy. The initial scan, BAR programming and final
 * undo retain their separate owners. All callbacks below run under
 * pci_lock. Never recurse into PCI helpers or acquire sleeping locks.
 */
#define SHIBA_EP_PMCSR   0x4c
#define SHIBA_EP_CTL     0x5a
#define SHIBA_EP_LO      0x5c
#define SHIBA_EP_HI      0x60
#define SHIBA_EP_DATA    0x64
#define SHIBA_EP_OFF     0x008a
#define SHIBA_EP_ON      (SHIBA_EP_OFF | PCI_MSI_FLAGS_ENABLE)
#define SHIBA_EP_INTX    (PCI_COMMAND_MEMORY | PCI_COMMAND_INTX_DISABLE)
#define SHIBA_EP_RUNNING (SHIBA_EP_INTX | PCI_COMMAND_MASTER)
#define SHIBA_PORT_ON    (PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER)
#define SHIBA_EP_CTO     (BIT(16) | BIT(2))

/* The normal BAR registers stay fixed. These vendor offsets select
 * pages within the chip. Save only fields actually modified by DHD.
 */
static const u8 shiba_ep_saved[] = {
	SHIBA_EP_LO, SHIBA_EP_HI, SHIBA_EP_DATA,
	0x70, 0x74, 0x78, 0x80, 0x84, 0x88, 0x8c, 0x94,
};

static bool shiba_runtime_owned(struct shiba_host *h)
{
	struct pci_dev *ep = smp_load_acquire(&h->client);

	return ep && !READ_ONCE(h->quarantined) &&
	       READ_ONCE(ep->driver) == h->client_driver;
}

static bool shiba_runtime_readable(unsigned int off)
{
	switch (off) {
	case SHIBA_EP_LO:
	case SHIBA_EP_HI:
	case SHIBA_EP_DATA:
	case 0x70:
	case 0x74:
	case 0x78:
	case 0x80 ... 0x94:
	case 0xdc: /* Link Control 2, read-only */
		return true;
	default:
		return false;
	}
}

/* EROM2 core/router and wrapper address classes from docs/wlan-pcie.md.
 * The two GCI node pointers immediately follow the wrapper slave span.
 * Never derive host MMIO addresses from these endpoint selectors.
 */
static bool shiba_runtime_page(u32 page)
{
	return !(page & 0xfff) &&
	       ((page >= 0x18000000 && page < 0x1800e000) ||
		(page >= 0x18010000 && page < 0x18020000) ||
		(page >= 0x18080000 && page < 0x180e3000) ||
		(page >= 0x18400000 && page < 0x1853d000));
}

/* A BAR1/BAR2 window can straddle the beginning or end of a region.
 * Accept only naturally aligned windows intersecting these local ranges.
 * Exclude the PCIe outbound and Bluetooth address spaces.
 */
static bool shiba_runtime_memory(u32 page, u32 size)
{
	if (page & (size - 1))
		return false;
	return page < 0x006a0000 || page == 0x18000000 || page == 0x18400000 ||
	       page == 0x18500000 || page == 0x1a000000 ||
	       (page >= 0x1c000000 && page < 0x20000000) ||
	       (page >= 0xe7800000 && page < 0xe9800000);
}

static bool shiba_runtime_vendor(int pos, u32 val)
{
	switch (pos) {
	case 0x70: /* WIN2 */
	case 0x78: /* CORE2_WIN2 */
	case 0x74: /* CORE2_WIN */
		return !val || shiba_runtime_page(val);
	case 0x80: /* BAR0_WIN */
		return shiba_runtime_page(val);
	case 0x84: /* BAR1_WIN */
		return shiba_runtime_memory(val, SZ_4M);
	case 0x8c: /* BAR2_WIN */
		return shiba_runtime_memory(val, SZ_1M);
	case 0x88: /* ARMCA7 BAR coherent access, no reset or power requests */
		return val == SHIBA_SPROM_RESET || val == (SHIBA_SPROM_RESET | 0x300);
	case 0x94:
		return !val || val == BIT(2) || val == SHIBA_EP_CTO;
	default:
		return false;
	}
}

static bool shiba_runtime_receiver(struct shiba_host *h)
{
	struct dw_pcie_rp *pp = &h->msi.pci.pp;
	void __iomem *dbi = h->link.regs.bridge;

	return READ_ONCE(h->msi.armed) && pp->irq_domain &&
	       pp->msi_data == 0x60ffe000 && readl(dbi + PCIE_MSI_ADDR_LO) == pp->msi_data &&
	       !readl(dbi + PCIE_MSI_ADDR_HI) &&
	       readl(dbi + PCIE_MSI_INTR0_ENABLE) == SHIBA_MSI_VECTOR;
}

static bool shiba_runtime_vector(struct shiba_host *h)
{
	void __iomem *cfg = h->link.regs.cfg;

	return shiba_runtime_receiver(h) && test_bit(0, h->msi.pci.pp.msi_irq_in_use) &&
	       readl(cfg + SHIBA_EP_LO) == h->msi.pci.pp.msi_data &&
	       !readl(cfg + SHIBA_EP_HI) && !readw(cfg + SHIBA_EP_DATA);
}

static bool shiba_runtime_dma(struct shiba_host *h)
{
	struct device *dev = &h->client->dev;

	return dev->dma_mask && *dev->dma_mask == DMA_BIT_MASK(36) &&
	       dev->coherent_dma_mask == DMA_BIT_MASK(36);
}

/* Linux enables the port first. Enabling the endpoint's BME additionally
 * requires a live, unmasked vector. Only one bit can change per write.
 */
static bool shiba_runtime_command(struct shiba_host *h, bool ep, u16 old, u32 val)
{
	void __iomem *dbi = h->link.regs.bridge;
	void __iomem *cfg = h->link.regs.cfg;
	u16 ctl = readw(cfg + SHIBA_EP_CTL);

	if (!ep) {
		if (val == PCI_COMMAND_MEMORY)
			return old == SHIBA_PORT_ON &&
			       !(readw(cfg + PCI_COMMAND) & PCI_COMMAND_MASTER);
		return old == PCI_COMMAND_MEMORY && val == SHIBA_PORT_ON &&
		       !h->fault && !READ_ONCE(h->draining) &&
		       shiba_runtime_receiver(h) && shiba_runtime_dma(h) &&
		       ctl == SHIBA_EP_OFF && readw(cfg + PCI_COMMAND) == PCI_COMMAND_MEMORY;
	}
	if (old == SHIBA_EP_RUNNING)
		return val == SHIBA_EP_INTX;
	if (IS_ENABLED(CONFIG_SHIBA_WLAN_CLIENT_PREFLIGHT) && (val & PCI_COMMAND_MASTER))
		return false;
	if (old == SHIBA_EP_INTX && val == PCI_COMMAND_MEMORY)
		return ctl == SHIBA_EP_OFF;
	if (h->fault || READ_ONCE(h->draining) || readw(dbi + PCI_COMMAND) != SHIBA_PORT_ON)
		return false;
	if (old == PCI_COMMAND_MEMORY)
		return val == SHIBA_EP_INTX && ctl == SHIBA_EP_OFF && shiba_runtime_vector(h);
	return old == SHIBA_EP_INTX && val == SHIBA_EP_RUNNING &&
	       ctl == SHIBA_EP_ON && shiba_runtime_dma(h) && shiba_runtime_vector(h) &&
	       !(readl(dbi + PCIE_MSI_INTR0_MASK) & SHIBA_MSI_VECTOR);
}

static u32 shiba_runtime_get(void __iomem *p, int size)
{
	return size == 2 ? readw(p) : readl(p);
}

static bool shiba_runtime_put(void __iomem *p, int size, u32 val)
{
	if (size == 2)
		writew(val, p);
	else
		writel(val, p);
	return shiba_runtime_get(p, size) == val;
}

/* Track changes before issuing a store to handle a dropped write or a
 * failed readback. Do not write status dwords, including PCI_COMMAND.
 */
static bool shiba_runtime_save(struct shiba_host *h, int pos, int size, u32 val)
{
	void __iomem *addr = h->link.regs.cfg + pos;
	unsigned int i;
	u32 old;

	static_assert(ARRAY_SIZE(shiba_ep_saved) == ARRAY_SIZE(h->undo));
	for (i = 0; i < ARRAY_SIZE(shiba_ep_saved); i++)
		if (pos == shiba_ep_saved[i])
			break;
	if (i == ARRAY_SIZE(shiba_ep_saved))
		return false;
	old = shiba_runtime_get(addr, size);
	if ((size == 4 && old == U32_MAX) || (size == 2 && old == 0xffff))
		return false;
	if (h->undo[i].dirty && old != h->undo[i].last)
		return false;
	if (old == val)
		return true;
	if (!h->undo[i].dirty) {
		h->undo[i].old = old;
		h->undo[i].dirty = true;
	}
	h->undo[i].last = val;
	return shiba_runtime_put(addr, size, val);
}

/* No extended config writes, speed or link policy changes, FLR, ASPM,
 * PME enables, BAR relocation, PCIe capability rewrites or generic RMW.
 */
static int shiba_runtime_write(struct shiba_host *h, bool ep, int pos, int size, u32 val)
{
	struct shiba_phy_io *r = &h->link.regs;
	void __iomem *base = ep ? r->cfg : r->bridge;
	u32 old;
	bool ok;

	if (!shiba_runtime_owned(h) || !shiba_host_connected(r))
		return PCIBIOS_DEVICE_NOT_FOUND;
	if ((!ep && pos != PCI_COMMAND) || (size != 2 && size != 4) ||
	    (pos & (size - 1)) || (size == 2 && val > 0xffff))
		return PCIBIOS_SET_FAILED;

	switch (pos) {
	case PCI_COMMAND:
		if (size != 2 || !shiba_runtime_command(h, ep, readw(base + pos), val))
			return PCIBIOS_SET_FAILED;
		if (ep && val == SHIBA_EP_RUNNING)
			WRITE_ONCE(h->master_attempted, true);
		ok = shiba_runtime_put(base + pos, 2, val);
		break;
	case SHIBA_EP_PMCSR:
		/* DHD acknowledges PMESTATUS by rewriting the PMCSR dword.
		 * Preserve the high half. D0, PME disabled throughout.
		 */
		old = readl(base + pos);
		if ((old & 0x7fff) != 0x4008 ||
		    val != ((size == 4 ? old : (u16)old) | PCI_PM_CTRL_PME_STATUS))
			return PCIBIOS_SET_FAILED;
		if (old & PCI_PM_CTRL_PME_STATUS)
			writew((u16)old, base + pos);
		ok = readl(base + pos) == (old & ~PCI_PM_CTRL_PME_STATUS);
		break;
	case SHIBA_EP_CTL:
		old = readw(base + pos);
		if (size != 2 || (old != SHIBA_EP_OFF && old != SHIBA_EP_ON) ||
		    (val != SHIBA_EP_OFF && val != SHIBA_EP_ON) ||
		    (val == SHIBA_EP_ON && (h->fault || READ_ONCE(h->draining) ||
					    !shiba_runtime_vector(h) ||
					    readw(base + PCI_COMMAND) != SHIBA_EP_INTX)) ||
		    (val == SHIBA_EP_OFF && (readw(base + PCI_COMMAND) & PCI_COMMAND_MASTER)))
			return PCIBIOS_SET_FAILED;
		ok = old == val || shiba_runtime_put(base + pos, 2, val);
		break;
	case SHIBA_EP_LO:
	case SHIBA_EP_HI:
	case SHIBA_EP_DATA:
		if (size != (pos == SHIBA_EP_DATA ? 2 : 4) ||
		    readw(base + SHIBA_EP_CTL) != SHIBA_EP_OFF ||
		    readw(base + PCI_COMMAND) & PCI_COMMAND_MASTER ||
		    !shiba_runtime_receiver(h) ||
		    (val && (pos != SHIBA_EP_LO || val != h->msi.pci.pp.msi_data)))
			return PCIBIOS_SET_FAILED;
		ok = shiba_runtime_save(h, pos, size, val);
		break;
	case 0x90: /* W1C only, no legacy mailbox interrupts. */
		if (size != 4 || !val || (val & ~SHIBA_EP_CTO) ||
		    (readl(base + pos) & val) != val)
			return PCIBIOS_SET_FAILED;
		writel(val, base + pos);
		ok = !(readl(base + pos) & val);
		break;
	default:
		if (size != 4 || !shiba_runtime_vendor(pos, val))
			return PCIBIOS_SET_FAILED;
		ok = shiba_runtime_save(h, pos, size, val);
	}
	if (!ok || !shiba_host_connected(r)) {
		h->fault = true;
		return PCIBIOS_SET_FAILED;
	}
	return PCIBIOS_SUCCESSFUL;
}

/* With PCI callbacks closed, verify DMA/interrupt shutdown, unwind the
 * mutable fields in reverse order and restore the BAR0 ChipCommon view.
 */
static int shiba_runtime_restore(struct shiba_host *h)
{
	struct shiba_phy_io *r = &h->link.regs;
	unsigned int i = ARRAY_SIZE(shiba_ep_saved);

	if (!h->client)
		return 0;
	if (!shiba_host_connected(r) ||
	    readw(r->cfg + PCI_COMMAND) != PCI_COMMAND_MEMORY ||
	    readw(r->bridge + PCI_COMMAND) != PCI_COMMAND_MEMORY ||
	    readw(r->cfg + SHIBA_EP_CTL) != SHIBA_EP_OFF)
		return -EIO;
	while (i--) {
		u8 off = shiba_ep_saved[i];
		int size = off == SHIBA_EP_DATA ? 2 : 4;
		void __iomem *addr = r->cfg + off;
		u32 val;

		if (!h->undo[i].dirty)
			continue;
		if (!shiba_host_connected(r))
			return -EIO;
		val = shiba_runtime_get(addr, size);
		if (val != h->undo[i].old &&
		    (val != h->undo[i].last ||
		     !shiba_runtime_put(addr, size, h->undo[i].old))) {
#if defined(CONFIG_SHIBA_RAM_WLAN_STATION) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
			pr_err("station runtime restore failed offset=%x changed=%u\n",
			       off, val != h->undo[i].last);
#endif
			return -EIO;
		}
		h->undo[i].dirty = false;
	}
	return h->fault ? -EIO : 0;
}
#endif
