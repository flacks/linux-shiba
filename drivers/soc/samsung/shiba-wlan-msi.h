/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_WLAN_MSI_H
#define SHIBA_WLAN_MSI_H

#include <linux/bitmap.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irqdomain.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include "../../pci/controller/dwc/pcie-designware.h"

/* Channel 1 has one combined level-high interrupt. The ELBI MSI event
 * is edge latched. Neither the INTx events nor link events belong here.
 */
#define SHIBA_MSI_HWIRQ		471
#define SHIBA_MSI_IRQ2		0x008
#define SHIBA_MSI_IRQ2_EN	0x018
#define SHIBA_MSI_RISING	BIT(17)
#define SHIBA_MSI_VECTOR	BIT(0)

/* Embed in the retained host. Only the host lifecycle thread may start
 * and stop it. Keep the controller powered and DBI/ELBI mapped throughout.
 */
struct shiba_wlan_msi {
	struct dw_pcie pci;
	void __iomem *elbi;
	u32 old_lo, old_hi, old_mask;
	bool armed;
	bool event;
};

/* The eight receiver banks share one target address. Check every
 * enable register before taking ownership or restoring the target.
 */
static bool shiba_msi_idle(void __iomem *dbi)
{
	unsigned int i;

	for (i = 0; i < MAX_MSI_CTRLS; i++)
		if (readl(dbi + PCIE_MSI_INTR0_ENABLE + i * MSI_REG_CTRL_BLOCK_SIZE))
			return false;
	return true;
}

static bool shiba_msi_ready(struct shiba_wlan_msi *msi)
{
	void __iomem *dbi = msi->pci.dbi_base;
	unsigned int i;

	if (readl(dbi) != 0xa5a5144d || !shiba_msi_idle(dbi))
		return false;
	for (i = 0; i < MAX_MSI_CTRLS; i++)
		if (readl(dbi + PCIE_MSI_INTR0_STATUS + i * MSI_REG_CTRL_BLOCK_SIZE))
			return false;
	return !(readl(msi->elbi + SHIBA_MSI_IRQ2_EN) & SHIBA_MSI_RISING) &&
	       !(readl(msi->elbi + SHIBA_MSI_IRQ2) & SHIBA_MSI_RISING);
}

/* For RW fields only. Never write a full ELBI status word. */
static bool shiba_msi_update(void __iomem *addr, u32 bit, bool on)
{
	u32 before = readl(addr);
	u32 after = on ? before | bit : before & ~bit;

	if (before == U32_MAX && bit == SHIBA_MSI_RISING)
		return false;
	if (before != after)
		writel(after, addr);
	return readl(addr) == after;
}

static irqreturn_t shiba_wlan_msi_irq(int irq, void *data)
{
	struct shiba_wlan_msi *msi = data;
	struct dw_pcie_rp *pp = &msi->pci.pp;
	void __iomem *dbi = msi->pci.dbi_base;
	u32 status, mask;

	if (!READ_ONCE(msi->armed) ||
	    !(readl(msi->elbi + SHIBA_MSI_IRQ2_EN) & SHIBA_MSI_RISING))
		return IRQ_NONE;
	status = readl(msi->elbi + SHIBA_MSI_IRQ2);
	if (status == U32_MAX || !(status & SHIBA_MSI_RISING))
		return IRQ_NONE;

	WRITE_ONCE(msi->event, true);
	writel(SHIBA_MSI_RISING, msi->elbi + SHIBA_MSI_IRQ2);
	/* The DW irq chip acknowledges the vector, including before SMP
	 * redirection. Never hold pp->lock across nested dispatch.
	 */
	if (irq_find_mapping(pp->irq_domain, 0) &&
	    (readl(dbi + PCIE_MSI_INTR0_STATUS) & SHIBA_MSI_VECTOR) &&
	    !(readl(dbi + PCIE_MSI_INTR0_MASK) & SHIBA_MSI_VECTOR))
		dw_handle_msi_irq(pp);

	/* Re-arm the edge for a message that arrived during dispatch.
	 * Preserve the Linux mask if the endpoint disabled its IRQ.
	 */
	guard(raw_spinlock)(&pp->lock);
	mask = pp->irq_mask[0];
	if (msi->armed && !(mask & SHIBA_MSI_VECTOR) &&
	    readl(dbi + PCIE_MSI_INTR0_MASK) == mask) {
		writel(mask | SHIBA_MSI_VECTOR, dbi + PCIE_MSI_INTR0_MASK);
		writel(mask, dbi + PCIE_MSI_INTR0_MASK);
		readl(dbi + PCIE_MSI_INTR0_MASK);
	}
	return IRQ_HANDLED;
}

static bool shiba_msi_replace(void __iomem *addr, u32 old, u32 value)
{
	u32 current_value = readl(addr);

	if (current_value == value)
		return true;
	if (current_value != old)
		return false;
	writel(value, addr);
	return readl(addr) == value;
}

static bool shiba_msi_restore(struct shiba_wlan_msi *msi)
{
	void __iomem *dbi = msi->pci.dbi_base;
	u32 target = msi->pci.pp.msi_data;
	u32 lo, hi;

	if (readl(dbi) != 0xa5a5144d || !shiba_msi_idle(dbi))
		return false;
	lo = readl(dbi + PCIE_MSI_ADDR_LO);
	hi = readl(dbi + PCIE_MSI_ADDR_HI);
	if ((lo != target && lo != msi->old_lo) || (hi && hi != msi->old_hi))
		return false;
	return shiba_msi_replace(dbi + PCIE_MSI_ADDR_HI, 0, msi->old_hi) &&
	       shiba_msi_replace(dbi + PCIE_MSI_ADDR_LO, target, msi->old_lo) &&
	       shiba_msi_update(dbi + PCIE_MSI_INTR0_MASK, SHIBA_MSI_VECTOR,
				msi->old_mask & SHIBA_MSI_VECTOR);
}

/* In the receiver-only profile the command and MSI controls must
 * remain exactly as published. The masked vector must never fire.
 */
static bool shiba_wlan_msi_check(struct shiba_wlan_msi *msi, struct pci_dev *ep)
{
	struct dw_pcie_rp *pp = &msi->pci.pp;
	struct pci_dev *port = ep->bus->self;
	struct irq_domain *domain = pp->irq_domain;
	void __iomem *dbi = msi->pci.dbi_base;
	unsigned int i;
	u16 val;

	if (!msi->armed || !domain || READ_ONCE(msi->event) ||
	    !port || dev_get_msi_domain(&ep->dev) != domain ||
	    dev_get_msi_domain(&ep->bus->dev) != domain ||
	    dev_get_msi_domain(&port->dev) != domain ||
	    dev_get_msi_domain(&port->bus->dev) != domain ||
	    !(ep->bus->bus_flags & PCI_BUS_FLAGS_NO_MSI) ||
	    !(port->bus->bus_flags & PCI_BUS_FLAGS_NO_MSI) ||
	    ep->msi_cap != 0x58 || port->msi_cap != 0x50 ||
	    pci_read_config_word(ep, PCI_COMMAND, &val) || val != PCI_COMMAND_MEMORY ||
	    pci_read_config_word(port, PCI_COMMAND, &val) || val != PCI_COMMAND_MEMORY ||
	    pci_read_config_word(ep, ep->msi_cap + PCI_MSI_FLAGS, &val) || val != 0x008a ||
	    pci_read_config_word(port, port->msi_cap + PCI_MSI_FLAGS, &val) || val != 0x008a ||
	    test_bit(0, pp->msi_irq_in_use) || irq_find_mapping(domain, 0) ||
	    readl(dbi + PCIE_MSI_ADDR_LO) != pp->msi_data ||
	    readl(dbi + PCIE_MSI_ADDR_HI) ||
	    readl(dbi + PCIE_MSI_INTR0_MASK) != (msi->old_mask | SHIBA_MSI_VECTOR) ||
	    !(readl(msi->elbi + SHIBA_MSI_IRQ2_EN) & SHIBA_MSI_RISING) ||
	    readl(msi->elbi + SHIBA_MSI_IRQ2) & SHIBA_MSI_RISING)
		return false;

	for (i = 0; i < MAX_MSI_CTRLS; i++) {
		u32 off = i * MSI_REG_CTRL_BLOCK_SIZE;

		if (readl(dbi + PCIE_MSI_INTR0_ENABLE + off) != (i ? 0 : SHIBA_MSI_VECTOR) ||
		    readl(dbi + PCIE_MSI_INTR0_STATUS + off))
			return false;
	}
	return true;
}

/* Stop nested delivery before freeing a child vector or its domain.
 * The ELBI parent is shared. Never disable the complete line.
 */
static int shiba_wlan_msi_gate(struct shiba_wlan_msi *msi)
{
	struct dw_pcie_rp *pp = &msi->pci.pp;
	void __iomem *dbi = msi->pci.dbi_base;
	unsigned int attempt;
	int ret = 0;

	/* Retry a lost store once, but never report a clean shutdown after
	 * a failed readback. The shared line must remain usable by peers.
	 */
	scoped_guard(raw_spinlock_irqsave, &pp->lock) {
		WRITE_ONCE(msi->armed, false);
		for (attempt = 0; attempt < 2; attempt++) {
			bool gated = shiba_msi_update(msi->elbi + SHIBA_MSI_IRQ2_EN,
						     SHIBA_MSI_RISING, false);
			bool disabled = shiba_msi_update(dbi + PCIE_MSI_INTR0_ENABLE,
							SHIBA_MSI_VECTOR, false);

			if (gated && disabled)
				break;
			ret = -EIO;
		}
	}
	return ret;
}

/* Call after endpoint IRQ/vector release and PCI bus removal. A live
 * mapping still needs the domain and DBI access for its mask/ack paths.
 */
static int shiba_wlan_msi_stop(struct shiba_wlan_msi *msi)
{
	struct dw_pcie_rp *pp = &msi->pci.pp;
	void __iomem *dbi = msi->pci.dbi_base;
	int ret;

	if (!pp->irq_domain)
		return 0;
	if (test_bit(0, pp->msi_irq_in_use) || irq_find_mapping(pp->irq_domain, 0))
		return -EBUSY;

	ret = shiba_wlan_msi_gate(msi);
	/* free_irq() waits for our handler before the domain disappears. */
	free_irq(pp->irq, msi);
	dw_pcie_free_msi(pp);
	pp->irq_domain = NULL;
	if (!shiba_msi_restore(msi)) {
		shiba_msi_restore(msi);
		ret = -EIO;
	}
	if (!shiba_msi_ready(msi) ||
	    (!IS_ENABLED(CONFIG_SHIBA_WLAN_CLIENT) && READ_ONCE(msi->event)) ||
	    readl(dbi + PCIE_MSI_ADDR_LO) != msi->old_lo ||
	    readl(dbi + PCIE_MSI_ADDR_HI) != msi->old_hi ||
	    readl(dbi + PCIE_MSI_INTR0_MASK) != msi->old_mask)
		return -EIO;
	return ret;
}

/* The parent owns the complete channel 1 resources and supplies their
 * retained mappings. Register the host bus with &pdev->dev as its parent
 * only after this succeeds. Leave the endpoint to request one MSI.
 */
static int shiba_wlan_msi_start(struct platform_device *pdev, struct shiba_wlan_msi *msi,
				void __iomem *dbi, void __iomem *elbi)
{
	struct device_node *np = pdev->dev.of_node;
	struct dw_pcie_rp *pp = &msi->pci.pp;
	struct resource *cfg, *ctrl, *bridge;
	struct irq_data *irqdata;
	u32 channel, split;
	int ret;

	if (pp->irq_domain)
		return -EBUSY;
	if (!np || IS_ERR_OR_NULL(dbi) || IS_ERR_OR_NULL(elbi) || !pci_msi_enabled() ||
	    of_property_read_u32(np, "ch-num", &channel) || channel != 1 ||
	    of_property_match_string(np, "use-msi", "true") ||
	    (of_property_present(np, "separated-msi") &&
	     (of_property_read_u32(np, "separated-msi", &split) || split)) ||
	    of_property_present(np, "msi-parent") || of_property_present(np, "msi-map"))
		return -ENODEV;

	cfg = platform_get_resource_byname(pdev, IORESOURCE_MEM, "config");
	ctrl = platform_get_resource_byname(pdev, IORESOURCE_MEM, "elbi");
	bridge = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dbi");
	if (!cfg || cfg->start != 0x60ffe000 || resource_size(cfg) != 0x2000 ||
	    !ctrl || ctrl->start != 0x13120000 || resource_size(ctrl) != 0x2000 ||
	    !bridge || bridge->start != 0x13400000 || resource_size(bridge) != 0x381000)
		return -EINVAL;
	if (irq_find_matching_host(np, DOMAIN_BUS_PCI_MSI))
		return -EBUSY;

	*msi = (struct shiba_wlan_msi) {};
	msi->pci.dev = &pdev->dev;
	msi->pci.dbi_base = dbi;
	msi->elbi = elbi;
	pp->irq = platform_get_irq(pdev, 0);
	if (pp->irq < 0)
		return pp->irq;
	irqdata = irq_get_irq_data(pp->irq);
	if (!irqdata || irqd_to_hwirq(irqdata) != SHIBA_MSI_HWIRQ ||
	    irq_get_trigger_type(pp->irq) != IRQ_TYPE_LEVEL_HIGH)
		return -EINVAL;

	/* The integrated receiver terminates writes to the config aperture
	 * address before AXI. No DMA buffer or endpoint BAR is used.
	 */
	raw_spin_lock_init(&pp->lock);
	pp->cfg0_base = cfg->start;
	pp->use_imsi_rx = true;
	pp->msi_irq[0] = -ENODEV; /* Shared ELBI handler owns IRQ index 0. */
	pp->num_vectors = MAX_MSI_IRQS_PER_CTRL;
	bitmap_set(pp->msi_irq_in_use, 1, pp->num_vectors - 1);

	if (!shiba_msi_ready(msi))
		return -EBUSY;
	msi->old_lo = readl(dbi + PCIE_MSI_ADDR_LO);
	msi->old_hi = readl(dbi + PCIE_MSI_ADDR_HI);
	msi->old_mask = readl(dbi + PCIE_MSI_INTR0_MASK);

	ret = dw_pcie_msi_host_init(pp);
	if (ret)
		return ret;
	pp->irq_mask[0] = msi->old_mask | SHIBA_MSI_VECTOR;
	ret = request_irq(pp->irq, shiba_wlan_msi_irq, IRQF_SHARED | IRQF_TRIGGER_HIGH |
			  IRQF_NO_THREAD, "shiba-wlan-msi", msi);
	if (ret)
		goto free_domain;
	if (pp->msi_data != cfg->start || !shiba_msi_ready(msi) ||
	    readl(dbi + PCIE_MSI_ADDR_LO) != msi->old_lo ||
	    readl(dbi + PCIE_MSI_ADDR_HI) != msi->old_hi ||
	    readl(dbi + PCIE_MSI_INTR0_MASK) != msi->old_mask) {
		ret = -EBUSY;
		free_irq(pp->irq, msi);
		goto free_domain;
	}

	/* dw_pcie_msi_init() enables all 32 messages. Enable only vector
	 * zero and keep it masked until request_irq() on the child.
	 */
	if (!shiba_msi_update(dbi + PCIE_MSI_INTR0_MASK, SHIBA_MSI_VECTOR, true) ||
	    !shiba_msi_replace(dbi + PCIE_MSI_ADDR_LO, msi->old_lo, pp->msi_data) ||
	    !shiba_msi_replace(dbi + PCIE_MSI_ADDR_HI, msi->old_hi, 0) ||
	    !shiba_msi_replace(dbi + PCIE_MSI_INTR0_ENABLE, 0, SHIBA_MSI_VECTOR) ||
	    readl(dbi + PCIE_MSI_INTR0_STATUS))
		goto unwind;
	WRITE_ONCE(msi->armed, true);
	if (!shiba_msi_update(elbi + SHIBA_MSI_IRQ2_EN, SHIBA_MSI_RISING, true))
		goto unwind;
	return 0;

unwind:
	if (shiba_wlan_msi_stop(msi))
		dev_err(&pdev->dev, "MSI setup rollback failed\n");
	return -EIO;

free_domain:
	dw_pcie_free_msi(pp);
	pp->irq_domain = NULL;
	return ret;
}

#endif /* SHIBA_WLAN_MSI_H */
