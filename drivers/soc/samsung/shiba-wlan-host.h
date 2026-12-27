/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_WLAN_HOST_H
#define SHIBA_WLAN_HOST_H

#include <linux/reboot.h>

#ifdef CONFIG_SHIBA_WLAN_MSI
#include "shiba-wlan-msi.h"
#endif

/*
 * One fixed, soldered endpoint. Bring up the link only on request, after
 * the encrypted root is available. This first host profile supports
 * inspection with MEM enabled. No bus mastering or endpoint MSI.
 */
struct shiba_host {
	struct shiba_wlan_link link;
#ifdef CONFIG_SHIBA_WLAN_MSI
	struct shiba_wlan_msi msi;
#ifdef CONFIG_SHIBA_WLAN_MSI_PREFLIGHT
	struct task_struct *msg_owner;
	bool msg_failed;
#endif
#endif
	struct mutex lock;
	struct notifier_block reboot;
	struct pci_bus *root;
	struct pci_bus *child;
	struct shiba_route layout;
	unsigned int bars;
	unsigned int staged;
	bool reserved;
	bool bridge;
	bool atu;
	bool selector;
	bool online;
	bool closing;
};

/* The setup and stop paths use the same bounded config transactions as
 * the live scanner. Only switch to these ops after both decoders agree.
 * pci_bus_set_ops() serializes the change against all config users.
 */
static bool shiba_host_connected(struct shiba_phy_io *r)
{
	return readl(r->elbi + SHIBA_APP_LTSSM_ENABLE) == 1 &&
	       (readl(r->elbi + SHIBA_RDLH_LINKUP) & 0x3f) == SHIBA_TRAIN_L0 &&
	       !(readl(r->elbi + SHIBA_PM_DSTATE) & 3) &&
	       readl(r->bridge + PCI_PRIMARY_BUS) == SHIBA_CFG_BUSES &&
	       readl(r->bridge + PCI_MEMORY_BASE) == SHIBA_BRIDGE_MEMORY &&
	       readl(r->outbound + 4) == BIT(31) &&
	       readl(r->outbound + 0x204) == BIT(31);
}

#ifdef CONFIG_SHIBA_WLAN_MSI_PREFLIGHT
#include "shiba-wlan-msi-preflight.h"
#endif

static int shiba_host_read(struct pci_bus *bus, unsigned int devfn, int pos,
			   int size, u32 *val)
{
	struct shiba_host *h = bus->sysdata;
	struct shiba_phy_io *r = &h->link.regs;
	bool child = bus == h->child;
	void __iomem *base = child ? r->cfg : r->bridge;
	unsigned int off = pos & ~3;
	u32 word;

	*val = ~0U;
	if ((!child && bus != h->root) || devfn)
		return PCIBIOS_DEVICE_NOT_FOUND;
	if ((size != 1 && size != 2 && size != 4) || (pos & (size - 1)) ||
	    off >= PCI_CFG_SPACE_SIZE)
		return PCIBIOS_BAD_REGISTER_NUMBER;
	/* The initial profile can expose only the standard header and
	 * the already qualified capability registers.
	 */
	if (off >= PCI_STD_HEADER_SIZEOF &&
	    !(child ? shiba_ep_word(off) : shiba_root_word(off)))
		return PCIBIOS_BAD_REGISTER_NUMBER;
	if (!shiba_host_connected(r))
		return PCIBIOS_DEVICE_NOT_FOUND;
	word = readl(base + off);
	if (!shiba_host_connected(r))
		return PCIBIOS_DEVICE_NOT_FOUND;
	if (!child && off == PCI_CLASS_REVISION) {
		if (word != 1)
			return PCIBIOS_DEVICE_NOT_FOUND;
		word |= PCI_CLASS_BRIDGE_PCI_NORMAL << 8;
	}
	*val = (word >> (8 * (pos & 3))) & (~0U >> (8 * (4 - size)));
	return PCIBIOS_SUCCESSFUL;
}

static int shiba_host_write(struct pci_bus *bus, unsigned int devfn, int pos,
			    int size, u32 val)
{
#ifdef CONFIG_SHIBA_WLAN_MSI_PREFLIGHT
	struct shiba_host *h = bus->sysdata;

	if (bus == h->child && !devfn && READ_ONCE(h->msg_owner) == current)
		return shiba_msg_write(h, pos, size, val);
#endif
	return PCIBIOS_SET_FAILED;
}

static struct pci_ops shiba_host_ops = {
	.read = shiba_host_read,
	.write = shiba_host_write,
	.remove_bus = shiba_scan_removed,
};

static const unsigned int shiba_window_index[] = { 2, 4, 5 };
static const u32 shiba_window_value[] = { 0x60000000, 0x605fffff, 0x60000000 };

/* Keep the template matching the hardware at each step. Mark attempted
 * stores even if the immediate readback fails. No 32-bit command writes.
 */
static int shiba_host_map(struct shiba_host *h, struct pci_dev *dev)
{
	struct shiba_phy_io *r = &h->link.regs;
	struct shiba_train_trace *t = &h->link.trace.train;
	void __iomem *base = r->cfg + PCI_BASE_ADDRESS_0;
	unsigned int i;
	int ret;

	h->layout = shiba_route_idle;
	ret = shiba_assign_check(r, t, 0, NULL, NULL);
	if (!ret)
		ret = shiba_cfg_pair(r, t, t->selector);
	if (ret || t->selector[0] != SHIBA_BAR0_RESET || t->selector[1] != SHIBA_SPROM_RESET)
		return ret ?: -EBUSY;

	h->selector = true;
	r->bar0_page = SHIBA_CHIPCOMMON;
	writel(SHIBA_CHIPCOMMON, r->cfg + SHIBA_BAR0_WIN);
	ret = shiba_cfg_pair(r, t, t->selector);
	if (ret || t->selector[0] != SHIBA_CHIPCOMMON || t->selector[1] != SHIBA_SPROM_RESET)
		return ret ?: -EIO;

	for (i = 0; i < ARRAY_SIZE(shiba_bar_targets); i++) {
		u32 value = shiba_bar_targets[i];

		if (pci_resource_start(dev, i * 2) != (value & PCI_BASE_ADDRESS_MEM_MASK))
			return -EINVAL;
		h->bars++;
		writel(value, base + 8 * i);
		ret = shiba_assign_check(r, t, h->bars, NULL, NULL);
		if (ret)
			return ret;
	}

	r->layout_test = true;
	ret = shiba_atu_pair(r, &h->layout);
	if (ret)
		return ret;
	h->bridge = true;
	h->layout.mem[0] = SHIBA_BRIDGE_MEMORY;
	writel(SHIBA_BRIDGE_MEMORY, r->bridge + PCI_MEMORY_BASE);
	ret = shiba_atu_pair(r, &h->layout);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(shiba_window_index); i++) {
		unsigned int index = shiba_window_index[i];
		u32 value = shiba_window_value[i];

		h->staged++;
		h->layout.windows[0][index] = value;
		writel(value, r->outbound + 0x200 + 4 * index);
		ret = shiba_atu_check(r, &h->layout);
		if (ret)
			return ret;
	}
	h->atu = true;
	ret = shiba_atu_enable(r, &h->layout);
	if (ret)
		return ret;
	ret = shiba_assign_check(r, t, h->bars, NULL, &h->layout);
	if (ret)
		return ret;
	r->decode_pending = true;
	h->layout.endpoint_decode = true;
	writew(PCI_COMMAND_MEMORY, r->cfg + PCI_COMMAND);
	ret = shiba_assign_check(r, t, h->bars, NULL, &h->layout);
	if (ret)
		return ret;
	r->bridge_decode = true;
	writew(PCI_COMMAND_MEMORY, r->bridge + PCI_COMMAND);
	return shiba_assign_check(r, t, h->bars, NULL, &h->layout);
}

static int shiba_host_identity(struct shiba_host *h)
{
	struct shiba_phy_io *r = &h->link.regs;
	struct shiba_train_trace *t = &h->link.trace.train;
	int ret;

	ret = shiba_assign_check(r, t, h->bars, NULL, &h->layout);
	if (ret)
		return ret;
	r->bar0 = ioremap(SHIBA_BAR0_BASE, sizeof(u32));
	if (!r->bar0)
		return -ENOMEM;
	ret = shiba_bar0_read(r, t, &h->layout);
	iounmap(r->bar0);
	r->bar0 = NULL;
	return ret ?: (r->chipid == 0x60034398 ? 0 : -ENODEV);
}

static int shiba_host_close(struct shiba_host *h)
{
	struct shiba_phy_io *r = &h->link.regs;
	struct shiba_train_trace *t = &h->link.trace.train;
	bool idle = false;
	int ret;

	if (!r->decode_pending)
		return 0;
	ret = shiba_decode_close_bridge(r, &h->layout, &idle);
	if (ret)
		return ret;
	idle = false;
	ret = shiba_assign_check(r, t, h->bars, &idle, &h->layout);
	if (ret)
		return ret;
	if (!idle)
		writew(0, r->cfg + PCI_COMMAND);
	h->layout.endpoint_decode = false;
	ret = shiba_assign_check(r, t, h->bars, NULL, &h->layout);
	if (!ret)
		r->decode_pending = false;
	else
		h->layout.endpoint_decode = true;
	return ret;
}

static int shiba_host_unmap(struct shiba_host *h)
{
	struct shiba_phy_io *r = &h->link.regs;
	struct shiba_train_trace *t = &h->link.trace.train;
	int ret, err, first;

	first = shiba_host_close(h);
	ret = first;
	if (ret)
		ret = shiba_host_close(h);
	if (h->atu) {
		err = shiba_atu_disable(r, &h->layout);
		if (err) {
			first = first ?: err;
			err = shiba_atu_disable(r, &h->layout);
		}
		if (err)
			return err;
		h->atu = false;
	}
	if (ret)
		return ret;
	while (h->staged) {
		unsigned int i = h->staged - 1;
		u32 index = shiba_window_index[i];

		ret = shiba_atu_undo(r, r->outbound + 0x200 + index * 4,
				     shiba_window_value[i], shiba_cfg_idle[index]);
		if (ret)
			return ret;
		h->layout.windows[0][index] = shiba_cfg_idle[index];
		h->staged--;
	}
	if (h->bridge) {
		ret = shiba_atu_undo(r, r->bridge + PCI_MEMORY_BASE, SHIBA_BRIDGE_MEMORY, 0);
		if (ret)
			return ret;
		h->layout.mem[0] = 0;
		h->bridge = false;
		ret = shiba_atu_pair(r, &h->layout);
		if (ret)
			return ret;
	}
	r->layout_test = false;
	while (h->bars) {
		unsigned int i = 2 * (h->bars - 1);
		bool idle = false;

		ret = shiba_assign_check(r, t, h->bars, &idle, NULL);
		if (ret)
			return ret;
		if (!idle)
			writel(t->header[4 + i], r->cfg + PCI_BASE_ADDRESS_0 + 4 * i);
		ret = shiba_assign_check(r, t, h->bars - 1, NULL, NULL);
		if (ret)
			return ret;
		h->bars--;
	}
	if (h->selector) {
		ret = shiba_cfg_pair(r, t, t->selector);
		if (ret || t->selector[1] != SHIBA_SPROM_RESET)
			return ret ?: -EIO;
		if (t->selector[0] != SHIBA_CHIPCOMMON)
			return -EBUSY;
		writel(SHIBA_BAR0_RESET, r->cfg + SHIBA_BAR0_WIN);
		ret = shiba_cfg_pair(r, t, t->selector);
		if (ret || t->selector[0] != SHIBA_BAR0_RESET ||
		    t->selector[1] != SHIBA_SPROM_RESET)
			return ret ?: -EIO;
		h->selector = false;
	}
	return first;
}

/* Check the original tree on each external read. A userspace remove of
 * the function alone can leave the child bus present without its BARs.
 */
static int shiba_host_check(struct shiba_host *h)
{
	struct pci_dev *dev;
	struct resource *window;
	unsigned int i;
	int ret = -ENODEV;

	if (shiba_ep.removed || shiba_root.removed)
		return -ENODEV;
	dev = pci_get_slot(h->child, 0);
	if (!dev)
		return -ENODEV;
	if (!dev->non_mappable_bars || dev->driver || !h->child->self ||
	    h->child->self->driver)
		goto out;
	window = pci_resource_n(h->child->self, PCI_BRIDGE_MEM_WINDOW);
	if (window->parent != &shiba_aperture || window->start != 0x60000000 ||
	    window->end != 0x605fffff)
		goto out;
	for (i = 0; i < ARRAY_SIZE(shiba_bar_targets); i++) {
		struct resource *r = pci_resource_n(dev, 2 * i);

		if (r->parent != window || r->child ||
		    r->start != (shiba_bar_targets[i] & PCI_BASE_ADDRESS_MEM_MASK))
			goto out;
	}
#ifdef CONFIG_SHIBA_WLAN_MSI
	if (!shiba_wlan_msi_check(&h->msi, dev))
		goto out;
#endif
	ret = shiba_host_identity(h);
out:
	pci_dev_put(dev);
	return ret;
}

/* Called with the rescan lock held. The bus references survive
 * independent sysfs removal. Never dereference a removed pci_dev.
 */
static int shiba_host_remove_bus(struct shiba_host *h)
{
	struct pci_host_bridge *bridge = to_pci_host_bridge(h->root->bridge);
	int ret;

	/* Quiesce any device users before closing either decoder. The
	 * published configuration ops refuse all writes, including the
	 * redundant PME acknowledgment from pci_stop_dev().
	 */
	shiba_root.stopping = true;
	if (h->online) {
		pci_stop_root_bus(h->root);
		pci_bus_set_ops(h->root, &shiba_root_ops);
		pci_bus_set_ops(h->child, &shiba_root_ops);
		put_device(&h->child->dev);
	}
	ret = shiba_host_unmap(h);
	if (!h->online)
		pci_stop_root_bus(h->root);
	h->online = false;
	if (shiba_config.depth && shiba_config_restore(shiba_config.changes[0].child))
		ret = -EIO;
	if (!ret && (shiba_root.failed || !shiba_config_verify(false, false) ||
		     !shiba_config_verify(true, false)))
		ret = -EIO;
	WRITE_ONCE(shiba_root.owner, NULL);
	shiba_live_io = NULL;
	pci_remove_root_bus(h->root);
	pci_free_host_bridge(bridge);
	h->child = NULL;
	h->root = NULL;
	shiba_ep.bus = NULL;
	shiba_root.bus = NULL;
	return ret;
}

/* Enumerate only 00:00.0 and 01:00.0. The fixed child bus
 * numbering and route must be in place before creating the child.
 */
static int shiba_host_enumerate(struct device *parent, struct shiba_host *h)
{
	struct shiba_phy_io *r = &h->link.regs;
	struct pci_dev *port, *ep;
	LIST_HEAD(resources);
	int ret, domain;

	ret = shiba_scan_capture(r);
	if (ret)
		return ret;
	ret = request_resource(&iomem_resource, &shiba_aperture);
	if (ret)
		return ret;
	h->reserved = true;
	pci_add_resource(&resources, &shiba_aperture);
	if (list_empty(&resources))
		return -ENOMEM;

	h->root = pci_create_root_bus(parent, 0, &shiba_root_ops, h, &resources);
	if (!h->root) {
		pci_free_resource_list(&resources);
		return -ENODEV;
	}
	domain = pci_domain_nr(h->root);
	to_pci_host_bridge(h->root->bridge)->native_ltr = 0;
	h->root->bus_flags |= PCI_BUS_FLAGS_NO_EXTCFG | PCI_BUS_FLAGS_NO_MSI;
	r->owned_chipid_test = true;
	shiba_root.bus = h->root;
	shiba_live_io = r;
	shiba_config.active = true;
	memcpy(shiba_root.baseline, shiba_root.words, sizeof(shiba_root.words));
	shiba_root.baseline[2] = 1;
	memcpy(shiba_ep.baseline, shiba_ep.words, sizeof(shiba_ep.words));
	WRITE_ONCE(shiba_root.owner, current);
	if (!pci_bus_insert_busn_res(h->root, 0, 1))
		return -EBUSY;

	port = pci_scan_single_device(h->root, 0);
	if (shiba_config_restore(false) || !port || shiba_root.failed ||
	    shiba_config.stores[0] != 14 || shiba_config.undos != 2 ||
	    !shiba_config_verify(false, false) || shiba_root.writes != 15 ||
	    !device_is_registered(&port->dev) || port->vendor != 0x144d || port->device != 0xa5a5 ||
	    port->driver ||
	    port->class != PCI_CLASS_BRIDGE_PCI_NORMAL || port->subordinate)
		return -EIO;
	ret = shiba_scan_child(h->root, port, domain, false);
	if (ret)
		return ret;
	h->child = shiba_ep.bus;
	if (!pci_bus_insert_busn_res(h->child, 1, 1))
		return -EBUSY;
	ep = pci_get_slot(h->child, 0);
	if (!ep)
		return -ENODEV;
	ret = shiba_claim_window(port, ep, r, true);
	if (!ret)
		ret = shiba_host_map(h, ep);
	if (!ret)
		ret = shiba_host_identity(h);
	pci_dev_put(ep);
	if (ret)
		return ret;

	WRITE_ONCE(shiba_root.owner, NULL);
	get_device(&h->child->dev);
	pci_bus_set_ops(h->root, &shiba_host_ops);
	pci_bus_set_ops(h->child, &shiba_host_ops);
	h->online = true;
	pci_bus_add_devices(h->root);
	return shiba_host_check(h);
}

static bool shiba_host_active(struct shiba_host *h)
{
#ifdef CONFIG_SHIBA_WLAN_MSI
	if (h->msi.pci.pp.irq_domain)
		return true;
#endif
	return h->online;
}

static int shiba_host_stop(struct shiba_host *h)
{
	int ret = 0, err;

	if (h->root) {
		pci_lock_rescan_remove();
		ret = shiba_host_remove_bus(h);
		pci_unlock_rescan_remove();
	}
#ifdef CONFIG_SHIBA_WLAN_MSI
	/* Device removal releases vectors before domain teardown. Keep
	 * DBI and ELBI mapped through the last interrupt synchronization.
	 */
	if (h->msi.pci.pp.irq_domain) {
		err = shiba_wlan_msi_stop(&h->msi);
		if (h->msi.pci.pp.irq_domain)
			return err ?: -EBUSY;
		if (!err)
			dev_info(h->link.port, "MSI receiver stopped hwirq=471 mapped=0 restored=1\n");
		ret = ret ?: err;
	}
#endif
	err = shiba_wlan_link_stop(&h->link);
	if (err)
		return err;
	/* Do not free the aperture before the port is fully powered down. */
	if (h->reserved) {
		if (shiba_aperture.child || release_resource(&shiba_aperture))
			return -EBUSY;
		h->reserved = false;
	}
	return ret;
}

static int shiba_host_start(struct device *dev, struct shiba_host *h)
{
	static atomic_t started = ATOMIC_INIT(0);
	int ret, err;

	if (h->closing)
		return -ESHUTDOWN;
	if (!IS_ENABLED(CONFIG_PCIEASPM) || pcie_aspm_support_enabled())
		return -EOPNOTSUPP;
	if (atomic_xchg(&started, 1))
		return -EALREADY;
	ret = shiba_wlan_link_start(to_platform_device(dev), &h->link);
	if (ret)
		return ret;
#ifdef CONFIG_SHIBA_WLAN_MSI
	/* PCI discovers the MSI domain when the host bridge is registered. */
	ret = shiba_wlan_msi_start(to_platform_device(dev), &h->msi,
				   h->link.regs.bridge, h->link.regs.elbi);
	if (ret)
		goto cleanup;
#endif
	pci_lock_rescan_remove();
	ret = shiba_host_enumerate(dev, h);
	if (ret && h->root) {
		err = shiba_host_remove_bus(h);
		if (err)
			dev_err(dev, "PCI cleanup failed (%d)\n", err);
	}
	pci_unlock_rescan_remove();
#ifdef CONFIG_SHIBA_WLAN_MSI
	if (!ret)
		dev_info(dev, "MSI receiver ready hwirq=471 target=60ffe000 domains=4 masked=1 mapped=0\n");
cleanup:
#endif
	if (ret) {
		err = shiba_host_stop(h);
		if (err)
			dev_err(dev, "link cleanup failed (%d)\n", err);
	} else {
		dev_info(dev, "BCM4398 online, PCI memory enabled, bus mastering disabled\n");
	}
	return ret;
}

/* Serialize external controls with shutdown without taking the device
 * lock in a sysfs callback. A stop always leaves the one-shot consumed.
 */
static ssize_t link_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t len)
{
	struct shiba_host *h = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&h->lock);
	if (sysfs_streq(buf, "start"))
		ret = shiba_host_start(dev, h);
	else if (sysfs_streq(buf, "stop") && shiba_host_active(h))
		ret = shiba_host_stop(h);
	else
		return -EINVAL;
	if (ret) {
		dev_err(dev, "link transition failed (%d)\n", ret);
		return ret;
	}
	return len;
}
static DEVICE_ATTR_WO(link);

static ssize_t chip_id_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct shiba_host *h = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&h->lock);
	if (!h->online)
		return -ENODEV;
	pci_lock_rescan_remove();
	ret = shiba_host_check(h);
	pci_unlock_rescan_remove();
	if (ret)
		return ret;
	return sysfs_emit(buf, "%08x\n", h->link.regs.chipid);
}
static DEVICE_ATTR_ADMIN_RO(chip_id);

static struct attribute *shiba_host_attrs[] = {
	&dev_attr_link.attr,
	&dev_attr_chip_id.attr,
	NULL,
};
ATTRIBUTE_GROUPS(shiba_host);

static void shiba_host_shutdown(struct platform_device *pdev)
{
	struct shiba_host *h = platform_get_drvdata(pdev);
	int ret;

	guard(mutex)(&h->lock);
	h->closing = true;
	if (shiba_host_active(h)) {
		ret = shiba_host_stop(h);
		if (ret)
			dev_err(&pdev->dev, "channel 1 shutdown failed (%d)\n", ret);
	}
}

/* The UFS supplier can shut down before an older platform device,
 * despite an active runtime PM reference. Quiesce before device_shutdown()
 * and after ordinary priority-zero PCI client reboot callbacks.
 */
static int shiba_host_reboot(struct notifier_block *nb, unsigned long event, void *data)
{
	struct shiba_host *h = container_of(nb, struct shiba_host, reboot);

	guard(mutex)(&h->lock);
	h->closing = true;
	if (shiba_host_active(h) && shiba_host_stop(h))
		pr_err("PCI host cleanup failed before reboot\n");
	return NOTIFY_DONE;
}

static int shiba_host_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct shiba_host *h;

	if (!of_machine_is_compatible("google,ZUMA SHIBA") ||
	    !dev->of_node || !shiba_wlan_port(dev->of_node) || !shiba_wlan_resources(pdev) ||
	    of_property_count_strings(dev->of_node, "pinctrl-names") != 1 ||
	    of_property_match_string(dev->of_node, "pinctrl-names", "active") != 0)
		return -ENODEV;
	h = devm_kzalloc(dev, sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	mutex_init(&h->lock);
	platform_set_drvdata(pdev, h);
	h->reboot.notifier_call = shiba_host_reboot;
	h->reboot.priority = -1;
	return devm_register_reboot_notifier(dev, &h->reboot);
}

static struct platform_driver shiba_host_driver = {
	.probe = shiba_host_probe,
	.remove = shiba_host_shutdown,
	.shutdown = shiba_host_shutdown,
	.driver = {
		.name = "shiba-wlan-host",
		.suppress_bind_attrs = true,
		.dev_groups = shiba_host_groups,
	},
};

/* Both inherited PCIe controllers advertise the same compatible.
 * Bind only by explicit driver_override on channel 1 after boot. An
 * OF match would apply pin and PM defaults before probe on channel 0.
 */
builtin_platform_driver(shiba_host_driver);

#ifdef CONFIG_SHIBA_WLAN_DMA_PREFLIGHT
#include "shiba-wlan-dma.h"
#endif

#endif
