/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_WLAN_DMA_H
#define SHIBA_WLAN_DMA_H

#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>

/*
 * Only exercise the host DMA API. The endpoint never learns an address.
 * Binding this driver makes the PCI core apply the host's OF DMA settings
 * before probe. Do not enable the device (that would master its bridge).
 */
#define SHIBA_DMA_MASK DMA_BIT_MASK(36)

static bool shiba_dma_topology(struct device *dev, struct device_node *np)
{
	struct device_node *mmu __free(device_node) =
		of_find_node_by_path("/sysmmu@131C0000");
	const char *prop;

	/* Reject a different firmware DMA layout, including an unsupported
	 * supplier. OF may continue after parsing errors in forced PCI setup.
	 */
	return np && np->parent == of_root && shiba_wlan_port(np) &&
	       mmu && of_device_is_compatible(mmu, "samsung,pcie-sysmmu") &&
	       !of_property_read_string(mmu, "status", &prop) && !strcmp(prop, "disabled") &&
	       !of_property_read_string(np, "use-sysmmu", &prop) &&
	       !strcmp(prop, "disabled") &&
	       !of_property_read_string(np, "use-cache-coherency", &prop) &&
	       !strcmp(prop, "false") &&
	       !of_property_present(np, "dma-ranges") &&
	       !of_property_present(of_root, "dma-ranges") &&
	       !of_property_present(np, "memory-region") &&
	       !of_property_present(np, "iommus") &&
	       !of_property_present(np, "iommu-map") &&
	       !of_property_present(np, "s2mpu") &&
	       !of_property_present(np, "s2mpus") &&
	       !of_dma_is_coherent(np) && !dev_is_dma_coherent(dev) &&
	       !device_iommu_mapped(dev) && !dev->dma_range_map &&
	       !dev->bus_dma_limit && !get_dma_ops(dev);
}

static bool shiba_dma_idle(struct pci_dev *ep)
{
	struct pci_dev *port = ep->bus->self;
	u16 cmd;

	return !ep->is_busmaster && !port->is_busmaster &&
	       !pci_is_enabled(ep) && !pci_is_enabled(port) &&
	       !pci_dev_msi_enabled(ep) && !pci_dev_msi_enabled(port) &&
	       !pci_read_config_word(port, PCI_COMMAND, &cmd) &&
	       cmd == PCI_COMMAND_MEMORY &&
	       !pci_read_config_word(ep, PCI_COMMAND, &cmd) &&
	       cmd == PCI_COMMAND_MEMORY;
}

#ifdef CONFIG_SHIBA_WLAN_DMA_PREFLIGHT
static int shiba_dma_width(dma_addr_t addr, unsigned int *bits)
{
	/* A zero DMA address cannot be distinguished from a DHD map error. */
	if (!addr || addr > SHIBA_DMA_MASK - (PAGE_SIZE - 1) ||
	    !IS_ALIGNED(addr, PAGE_SIZE))
		return -ERANGE;
	*bits = fls64(addr + PAGE_SIZE - 1);
	return 0;
}

static int shiba_dma_ring(struct device *dev, unsigned int *bits)
{
	dma_addr_t addr;
	void *buf;
	int ret;

	buf = dma_alloc_coherent(dev, PAGE_SIZE, &addr, GFP_KERNEL | __GFP_NORETRY);
	if (!buf)
		return -ENOMEM;
	ret = shiba_dma_width(addr, bits);
	if (!ret) {
		memset(buf, 0x5a, PAGE_SIZE);
		dma_wmb();
		if (memchr_inv(buf, 0x5a, PAGE_SIZE))
			ret = -EIO;
	}
	dma_free_coherent(dev, PAGE_SIZE, buf, addr);
	return ret;
}

static int shiba_dma_packet(struct device *dev, enum dma_data_direction dir,
			    unsigned int *bits)
{
	void *buf __free(kfree) = kmalloc(PAGE_SIZE, GFP_KERNEL | __GFP_NORETRY);
	dma_addr_t addr;
	int ret;

	if (!buf)
		return -ENOMEM;
	memset(buf, 0xa5, PAGE_SIZE);
	addr = dma_map_single(dev, buf, PAGE_SIZE, dir);
	if (dma_mapping_error(dev, addr))
		return -EIO;
	ret = shiba_dma_width(addr, bits);
	if (!ret && !dma_need_sync(dev, addr))
		ret = -EIO;
	if (!ret) {
		dma_sync_single_for_cpu(dev, addr, PAGE_SIZE, dir);
		if (memchr_inv(buf, 0xa5, PAGE_SIZE))
			ret = -EIO;
		dma_sync_single_for_device(dev, addr, PAGE_SIZE, dir);
	}
	dma_unmap_single(dev, addr, PAGE_SIZE, dir);
	if (!ret && memchr_inv(buf, 0xa5, PAGE_SIZE))
		ret = -EIO;
	return ret;
}

static bool shiba_dma_masks(struct device *dev, u64 mask)
{
	return dev->dma_mask && *dev->dma_mask == mask && dev->coherent_dma_mask == mask;
}

static int shiba_dma_preflight(struct pci_dev *ep)
{
	struct device *dev = &ep->dev;
	unsigned int ram = 0, ring = 0, tx = 0, rx = 0;
	int ret, restore_ring, restore_stream;

	if (!shiba_dma_masks(dev, DMA_BIT_MASK(32)) || !shiba_dma_idle(ep))
		return -EBUSY;

	ret = dma_set_mask(dev, SHIBA_DMA_MASK);
	if (!ret)
		ret = dma_set_coherent_mask(dev, SHIBA_DMA_MASK);
	if (!ret && (!shiba_dma_masks(dev, SHIBA_DMA_MASK) ||
		     dma_addressing_limited(dev) || dma_max_mapping_size(dev) < PAGE_SIZE))
		ret = -ERANGE;
	if (!ret) {
		ram = fls64(dma_get_required_mask(dev));
		if (!ram || ram > 36)
			ret = -ERANGE;
	}
	if (!ret)
		ret = shiba_dma_ring(dev, &ring);
	if (!ret)
		ret = shiba_dma_packet(dev, DMA_TO_DEVICE, &tx);
	/* DHD also uses receive buffers for packet fetch. */
	if (!ret)
		ret = shiba_dma_packet(dev, DMA_BIDIRECTIONAL, &rx);

	restore_ring = dma_set_coherent_mask(dev, DMA_BIT_MASK(32));
	restore_stream = dma_set_mask(dev, DMA_BIT_MASK(32));
	if (restore_ring || restore_stream || !shiba_dma_masks(dev, DMA_BIT_MASK(32))) {
		/* Leave no mappings live. Retry an incomplete restore once and
		 * report a failed preflight even if both masks now read back.
		 */
		restore_ring = dma_set_coherent_mask(dev, DMA_BIT_MASK(32));
		restore_stream = dma_set_mask(dev, DMA_BIT_MASK(32));
		if (restore_ring || restore_stream || !shiba_dma_masks(dev, DMA_BIT_MASK(32)))
			dev_err(dev, "DMA mask restore failed\n");
		ret = -EIO;
	}
	if (!shiba_dma_idle(ep))
		return -EIO;
	if (!ret)
		dev_info(dev, "preflight mask=36 ram=%u coherent=%u tx=%u rx=%u sync=2 restored=32 master=0\n",
			 ram, ring, tx, rx);
	return ret;
}

/* h->lock serializes probe with link teardown. Consume a failed attempt
 * too. Only the RAM test can enumerate a second time after a clean stop.
 */
static bool shiba_dma_begin(struct shiba_host *h, struct pci_dev *ep)
{
#ifdef CONFIG_SHIBA_RAM_WLAN_RESOURCES
	if (h->ram_stops != (unsigned int)h->ram_restarted ||
	    h->ram_attempts != h->ram_stops || h->ram_passes != h->ram_stops ||
	    h->msg_owner || h->msg_failed || !shiba_dma_topology(&ep->dev, h->link.port->of_node))
		return false;
	h->ram_attempts++;
#else
	static bool attempted;

	if (attempted || !shiba_dma_topology(&ep->dev, h->link.port->of_node))
		return false;
	attempted = true;
#endif
	return true;
}

static int shiba_dma_probe(struct pci_dev *ep, const struct pci_device_id *id)
{
	struct shiba_host *h;
	struct device *parent;
	int ret = -ENODEV;

	/* driver_override can match an arbitrary function. Only trust the
	 * private host data after confirming the platform driver and ops.
	 */
	if (!device_has_driver_override(&ep->dev) || ep->bus->ops != &shiba_host_ops ||
	    ep->devfn || ep->vendor != 0x14e4 || ep->device != 0x4444 ||
	    ep->subsystem_vendor != 0x14e4 || ep->subsystem_device != 0x4398 ||
	    ep->class != 0x028000 || ep->revision != 3 || !ep->bus->self)
		return -ENODEV;
	parent = pci_find_host_bridge(ep->bus)->dev.parent;
	if (!parent || parent->driver != &shiba_host_driver.driver)
		return -ENODEV;
	h = dev_get_drvdata(parent);
	if (!h || h != ep->bus->sysdata)
		return -ENODEV;

	/* Host teardown takes this lock before locking the endpoint. */
	if (!mutex_trylock(&h->lock))
		return -EBUSY;
	if (h->online && !h->closing && h->child == ep->bus &&
	    h->root == ep->bus->self->bus && h->root->ops == &shiba_host_ops &&
	    h->link.port == parent && !ep->bus->self->driver && shiba_dma_begin(h, ep)) {
		ret = shiba_dma_preflight(ep);
#ifdef CONFIG_SHIBA_WLAN_MSI_PREFLIGHT
		if (!ret)
			ret = shiba_msg_cycle(h, ep);
		if (!ret && !shiba_dma_idle(ep))
			ret = -EIO;
		if (ret)
			dev_err(&ep->dev, "masked vector preflight failed (%d)\n", ret);
#ifdef CONFIG_SHIBA_RAM_WLAN_RESOURCES
		else
			h->ram_passes++;
#endif
#endif
	}
	mutex_unlock(&h->lock);
	return ret;
}

/* No ID table. Bind only by explicit override after checking chip_id. */
static struct pci_driver shiba_dma_driver = {
	.name = "shiba-wlan-dma",
	.probe = shiba_dma_probe,
};
builtin_pci_driver(shiba_dma_driver);
#endif /* CONFIG_SHIBA_WLAN_DMA_PREFLIGHT */

#endif
