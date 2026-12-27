/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_WLAN_CLAIM_H
#define SHIBA_WLAN_CLAIM_H

/* A static parent outlives references to the temporary host bridge. */
static struct resource shiba_aperture = {
	.name = "shiba-wlan-claim",
	.start = 0x60000000,
	.end = 0x605fffff,
	.flags = IORESOURCE_MEM | IORESOURCE_BUSY | IORESOURCE_EXCLUSIVE,
};

struct shiba_phy_io;
static int shiba_match_bars(struct shiba_phy_io *regs, struct pci_dev *dev);

/* The match tests program the three low BAR words. The owned layout
 * and decode tests also cycle the bridge and translation window. Only
 * the ChipCommon test maps a BAR, privately and within the claims.
 */
static int shiba_claim_window(struct pci_dev *port, struct pci_dev *dev,
			      struct shiba_phy_io *regs, bool retain)
{
	static const struct {
		int index;
		u32 start;
		u32 size;
	} plan[] = {
		{ PCI_BRIDGE_MEM_WINDOW, 0x60000000, 0x600000 },
		{ 2, 0x60000000, 0x400000 },
		{ 0, 0x60400000, 0x010000 },
		{ 4, 0x60500000, 0x100000 },
	};
	struct resource *window = pci_resource_n(port, PCI_BRIDGE_MEM_WINDOW);
	struct resource saved[ARRAY_SIZE(plan)];
	unsigned int i, count = 0;
	int ret = -EINVAL;

	if (!dev->non_mappable_bars || port->subordinate != dev->bus ||
	    dev->bus->resource[1] != window || window->flags || window->start || window->end ||
	    shiba_aperture.parent != &iomem_resource || shiba_aperture.child)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(plan); i++) {
		struct pci_dev *owner = i ? dev : port;
		struct resource *parent = i ? window : &shiba_aperture;
		struct resource *r = pci_resource_n(owner, plan[i].index);

		ret = -EINVAL;
		if (r->parent || r->child || r->sibling)
			break;
		if (i && (r->start || resource_size(r) != plan[i].size ||
			  resource_type(r) != IORESOURCE_MEM || !(r->flags & IORESOURCE_MEM_64) ||
			  (r->flags & (IORESOURCE_DISABLED | IORESOURCE_BUSY |
				       IORESOURCE_WINDOW)) ||
			  !!(r->flags & IORESOURCE_PREFETCH) != (plan[i].index == 4)))
			break;

		saved[count++] = *r;
		r->start = plan[i].start;
		r->end = r->start + plan[i].size - 1;
		r->flags = i ? r->flags & ~IORESOURCE_UNSET : IORESOURCE_MEM | IORESOURCE_WINDOW;
		if (pci_find_parent_resource(owner, r) != parent)
			break;
		ret = pci_claim_resource(owner, plan[i].index);
		if (ret)
			break;
		if (r->parent != parent || r->child || r->start != plan[i].start ||
		    resource_size(r) != plan[i].size) {
			ret = -EIO;
			break;
		}
	}

	if (!ret && (shiba_aperture.child != window || window->sibling ||
		     window->child != pci_resource_n(dev, 2) ||
		     pci_resource_n(dev, 2)->sibling != pci_resource_n(dev, 0) ||
		     pci_resource_n(dev, 0)->sibling != pci_resource_n(dev, 4) ||
		     pci_resource_n(dev, 4)->sibling))
		ret = -EIO;
	if (!ret && retain)
		return 0;
	if (!ret)
		ret = shiba_match_bars(regs, dev);

	/* Restore even a failed claim. PCI may have set IORESOURCE_UNSET.
	 * Leave attached resources for PCI teardown on a release failure.
	 */
	while (count) {
		struct pci_dev *owner;
		struct resource *r;

		i = --count;
		owner = i ? dev : port;
		r = pci_resource_n(owner, plan[i].index);
		if (r->child || (r->parent && pci_release_resource(owner, plan[i].index)) ||
		    r->parent)
			return -EIO;
		*r = saved[i];
	}
	return shiba_aperture.child ? -EIO : ret;
}

static int shiba_claim_layout(struct pci_dev *port, struct pci_dev *dev,
			      struct shiba_phy_io *regs)
{
	return shiba_claim_window(port, dev, regs, false);
}

#endif
