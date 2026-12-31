/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_WLAN_HOST_H
#define SHIBA_WLAN_HOST_H

#if defined(CONFIG_SHIBA_UFS_FREEZER_TEST) || defined(CONFIG_SHIBA_RAM_WLAN_COMPARE)
#include <linux/capability.h>
#include <linux/delay.h>
#include <linux/freezer.h>
#include <linux/soc/samsung/shiba-noirq.h>
#include <linux/soc/samsung/shiba-ufs.h>
#include <linux/suspend.h>
#endif
#include <linux/reboot.h>
#ifdef CONFIG_SHIBA_WLAN_CLIENT
#include <linux/shiba-wlan-client.h>
#endif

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
#ifdef CONFIG_SHIBA_WLAN_CLIENT
	struct pci_dev *client;
	struct pci_driver *client_driver;
	struct {
		u32 old, last;
		bool dirty;
	} undo[11];
	bool fault;
	bool draining;
	bool master_attempted;
	bool quarantined;
#ifdef CONFIG_SHIBA_WLAN_CLIENT_PREFLIGHT
	bool attached;
#elif defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	bool radio_irq;
	bool radio_drained;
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
#ifdef CONFIG_SHIBA_PHOSH_FREEZER_TEST
	bool freeze_attempted;
#endif
#if defined(CONFIG_SHIBA_PHOSH_THAW_PCIE_TEST) || defined(CONFIG_SHIBA_PHOSH_WIFI_RESUME_TEST)
	bool phosh_pcie_ready;
#endif
#if defined(CONFIG_SHIBA_RAM_WLAN_TEST) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	unsigned int ram_stops;
#endif
#if defined(CONFIG_SHIBA_WLAN_FREEZER_TEST) || defined(CONFIG_SHIBA_RAM_WLAN_COMPARE)
	unsigned int thawed;
#endif
#ifdef CONFIG_SHIBA_RAM_WLAN_TEST
	unsigned int ram_prepares;
#endif
#if defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	unsigned int ram_restarted;
	bool ram_failed;
#elif defined(CONFIG_SHIBA_RAM_WLAN_RESTART)
	bool ram_restarted;
#endif
#if defined(CONFIG_SHIBA_RAM_WLAN_RESOURCES) || defined(CONFIG_SHIBA_RAM_WLAN_ATTACH) || \
	defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	unsigned int ram_attempts;
	unsigned int ram_passes;
#endif
};

#if defined(CONFIG_SHIBA_WLAN_CLIENT_PREFLIGHT) || defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || \
	defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
/* One soldered device and one synchronous activation per enumeration. */
static bool shiba_client_released;
#endif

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
#ifdef CONFIG_SHIBA_WLAN_CLIENT
#include "shiba-wlan-runtime.h"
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
	bool allowed;

	*val = ~0U;
	if ((!child && bus != h->root) || devfn)
		return PCIBIOS_DEVICE_NOT_FOUND;
	if ((size != 1 && size != 2 && size != 4) || (pos & (size - 1)) ||
	    off >= PCI_CFG_SPACE_SIZE)
		return PCIBIOS_BAD_REGISTER_NUMBER;
	/* The initial profile can expose only the standard header and
	 * the already qualified capability registers.
	 */
	allowed = off < PCI_STD_HEADER_SIZEOF ||
		  (child ? shiba_ep_word(off) : shiba_root_word(off));
#ifdef CONFIG_SHIBA_WLAN_CLIENT
	if (!allowed && child && shiba_runtime_owned(h))
		allowed = shiba_runtime_readable(off);
#endif
	if (!allowed)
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
#ifdef CONFIG_SHIBA_WLAN_CLIENT
	struct shiba_host *h = bus->sysdata;

	if (devfn || (bus != h->root && bus != h->child))
		return PCIBIOS_DEVICE_NOT_FOUND;
	return shiba_runtime_write(h, bus == h->child, pos, size, val);
#else
	return PCIBIOS_SET_FAILED;
#endif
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

/* Use only the existing observations. Do not resample live PCI state
 * or expose register values in the station test's serial log.
 */
static int shiba_stop_error(const char *stage, int err)
{
#if defined(CONFIG_SHIBA_RAM_WLAN_STATION) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	pr_err("station stop failed stage=%s error=%d\n", stage, err);
#else
	(void)stage;
#endif
	return err;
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
		return shiba_stop_error("bridge-close", ret);
	idle = false;
	ret = shiba_assign_check(r, t, h->bars, &idle, &h->layout);
	if (ret)
		return shiba_stop_error("endpoint-check", ret);
	if (!idle)
		writew(0, r->cfg + PCI_COMMAND);
	h->layout.endpoint_decode = false;
	ret = shiba_assign_check(r, t, h->bars, NULL, &h->layout);
	if (!ret)
		r->decode_pending = false;
	else
		h->layout.endpoint_decode = true;
	return ret ? shiba_stop_error("endpoint-close", ret) : 0;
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
			shiba_stop_error("atu-disable", err);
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
			return shiba_stop_error("atu-window", ret);
		h->layout.windows[0][index] = shiba_cfg_idle[index];
		h->staged--;
	}
	if (h->bridge) {
		ret = shiba_atu_undo(r, r->bridge + PCI_MEMORY_BASE, SHIBA_BRIDGE_MEMORY, 0);
		if (ret)
			return shiba_stop_error("bridge-window", ret);
		h->layout.mem[0] = 0;
		h->bridge = false;
		ret = shiba_atu_pair(r, &h->layout);
		if (ret)
			return shiba_stop_error("bridge-readback", ret);
	}
	r->layout_test = false;
	while (h->bars) {
		unsigned int i = 2 * (h->bars - 1);
		bool idle = false;

		ret = shiba_assign_check(r, t, h->bars, &idle, NULL);
		if (ret)
			return shiba_stop_error("bar-check", ret);
		if (!idle)
			writel(t->header[4 + i], r->cfg + PCI_BASE_ADDRESS_0 + 4 * i);
		ret = shiba_assign_check(r, t, h->bars - 1, NULL, NULL);
		if (ret)
			return shiba_stop_error("bar-restore", ret);
		h->bars--;
	}
	if (h->selector) {
		ret = shiba_cfg_pair(r, t, t->selector);
		if (ret || t->selector[1] != SHIBA_SPROM_RESET)
			return shiba_stop_error("selector-check", ret ?: -EIO);
		if (t->selector[0] != SHIBA_CHIPCOMMON)
			return shiba_stop_error("selector-busy", -EBUSY);
		writel(SHIBA_BAR0_RESET, r->cfg + SHIBA_BAR0_WIN);
		ret = shiba_cfg_pair(r, t, t->selector);
		if (ret || t->selector[0] != SHIBA_BAR0_RESET ||
		    t->selector[1] != SHIBA_SPROM_RESET)
			return shiba_stop_error("selector-restore", ret ?: -EIO);
		h->selector = false;
	}
	return first;
}

/* Check the original tree on each external read. A userspace remove of
 * the function alone can leave the child bus present without its BARs.
 */
static int shiba_host_check(struct shiba_host *h, struct pci_dev *claimant)
{
	struct pci_dev *dev;
	struct resource *window;
	unsigned int i;
	int ret = -ENODEV;

#ifdef CONFIG_SHIBA_WLAN_CLIENT
	if (h->client)
		return -EBUSY;
#endif
	if (shiba_ep.removed || shiba_root.removed)
		return -ENODEV;
	dev = pci_get_slot(h->child, 0);
	if (!dev)
		return -ENODEV;
	if (!dev->non_mappable_bars || (claimant ? dev != claimant : !!dev->driver) ||
	    !h->child->self ||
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

	/* Quiesce any device users before closing either decoder. */
	shiba_root.stopping = true;
	if (h->online) {
#ifdef CONFIG_SHIBA_WLAN_CLIENT
		if (READ_ONCE(h->quarantined))
			return -EBUSY;
#endif
		pci_stop_root_bus(h->root);
#ifdef CONFIG_SHIBA_WLAN_CLIENT
		/* ->remove may have just discovered a stuck master. */
		if (READ_ONCE(h->quarantined))
			return -EBUSY;
#endif
		pci_bus_set_ops(h->root, &shiba_root_ops);
		pci_bus_set_ops(h->child, &shiba_root_ops);
		put_device(&h->child->dev);
	}
#ifdef CONFIG_SHIBA_WLAN_CLIENT
	ret = shiba_runtime_restore(h);
	if (ret)
		shiba_stop_error("runtime", ret);
	/* pci_stop_root_bus() waited for remove. With a master attempt,
	 * quiesce either completed the DMA drain or quarantined the host
	 * above. Require clean MSI and selector teardown as well.
	 */
	shiba_config.client_drained = !IS_ENABLED(CONFIG_SHIBA_WLAN_CLIENT_PREFLIGHT) &&
				      !ret && h->online && h->client &&
				      h->master_attempted && h->draining;
	pci_dev_put(h->client);
	h->client = NULL;
	h->client_driver = NULL;
	if (shiba_host_unmap(h))
		ret = -EIO;
#else
	ret = shiba_host_unmap(h);
#endif
	if (!h->online)
		pci_stop_root_bus(h->root);
	h->online = false;
	if (shiba_config.depth && shiba_config_restore(shiba_config.changes[0].child))
		ret = shiba_stop_error("config-restore", -EIO);
	if (!ret) {
		if (shiba_root.failed)
			ret = shiba_stop_error("root-fault", -EIO);
		else if (!shiba_config_verify(false, false))
			ret = shiba_stop_error("root-verify", -EIO);
		else if (!shiba_config_verify(true, false))
			ret = shiba_stop_error("endpoint-verify", -EIO);
	}
	shiba_config.client_drained = false;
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
#ifdef CONFIG_SHIBA_WLAN_CLIENT
	/* The internal DBI aperture isn't a CPU-visible BAR. Linux would
	 * otherwise reject enable_device(port) for an unclaimed BAR0.
	 * Only discard the exact unassigned sizing result in software.
	 */
	{
		struct resource *bar = pci_resource_n(port, 0);

		if (!port->non_mappable_bars || bar->parent || bar->child ||
		    bar->sibling || bar->start || resource_size(bar) != SZ_1M ||
		    resource_type(bar) != IORESOURCE_MEM ||
		    !(bar->flags & IORESOURCE_MEM_64))
			return -EINVAL;
		*bar = (struct resource) {};
	}
#endif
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
	return shiba_host_check(h, NULL);
}

static bool shiba_host_active(struct shiba_host *h)
{
#ifdef CONFIG_SHIBA_WLAN_MSI
	if (h->msi.pci.pp.irq_domain)
		return true;
#endif
	return h->online;
}

#ifdef CONFIG_SHIBA_PHOSH_WIFI_ENDURANCE_TEST
#define SHIBA_PHOSH_IDLE_CYCLES 30U
#else
#define SHIBA_PHOSH_IDLE_CYCLES 3U
#endif

#if defined(CONFIG_SHIBA_RAM_WLAN_TEST) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST) || \
	defined(CONFIG_SHIBA_PHOSH_THAW_PCIE_TEST)
#ifdef CONFIG_SHIBA_PHOSH_WIFI_CYCLES_TEST
#define SHIBA_RAM_LINK_CYCLES (SHIBA_PHOSH_IDLE_CYCLES + 1U)
#elif defined(CONFIG_SHIBA_PHOSH_WIFI_RESUME_TEST)
#define SHIBA_RAM_LINK_CYCLES 2U
#elif defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
#define SHIBA_RAM_LINK_CYCLES 8U
#endif

/* No clock or MMIO access from .prepare. The shared UFS supplier may
 * enter device sleep as soon as the preparation pass completes.
 */
static bool shiba_ram_host_off(struct shiba_host *h)
{
#if defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (h->ram_failed || h->ram_restarted >= SHIBA_RAM_LINK_CYCLES)
		return false;
#endif
#if defined(CONFIG_SHIBA_RAM_WLAN_RESOURCES) || defined(CONFIG_SHIBA_RAM_WLAN_ATTACH) || \
	defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	/* Check after teardown, even on a skipped or failed preflight. */
	if (h->ram_passes != 1U + h->ram_restarted || h->ram_attempts != h->ram_passes)
		return false;
#endif
#ifdef CONFIG_SHIBA_RAM_WLAN_RESOURCES
	if (h->msg_owner || h->msg_failed)
		return false;
#endif
#if defined(CONFIG_SHIBA_RAM_WLAN_ATTACH) || defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || \
	defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (h->client || h->client_driver || h->fault || h->quarantined ||
	    !h->draining || !READ_ONCE(shiba_client_released) || h->msi.armed)
		return false;
#if defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (!h->master_attempted || !h->radio_drained || !h->radio_irq || !h->msi.event)
		return false;
#else
	if (h->master_attempted || !h->attached || h->msi.event)
		return false;
#endif
#endif
	return IS_ENABLED(CONFIG_SHIBA_WLAN_MSI) && !h->closing && !shiba_host_active(h) &&
	       !h->root && !h->child && !h->reserved && !h->bridge && !h->atu && !h->selector &&
	       !h->staged && !h->bars && !h->link.port && !h->link.ufs && !h->link.stop_error &&
	       h->link.attempted && h->link.regs.retained == BIT(10) &&
	       !h->link.regs.uncertain && !shiba_live_io && !shiba_root.owner &&
	       !shiba_root.bus && !shiba_ep.bus && !shiba_config.depth &&
	       !shiba_aperture.parent && !shiba_aperture.child;
}

#ifdef CONFIG_SHIBA_PHOSH_THAW_PCIE_TEST
static bool shiba_phosh_host_idle(struct device *dev, struct shiba_host *h);

static bool shiba_phosh_host_stopped(struct device *dev, struct shiba_host *h)
{
	u32 word;

#ifdef CONFIG_SHIBA_PHOSH_THAW_WIFI_TEST
	/* A failed DMA drain pins the host and prevents this checkpoint. */
	if (!h->master_attempted || !h->draining || !h->msi.event)
		return false;
#else
	if (h->master_attempted || h->msi.event)
		return false;
#endif
	return shiba_ram_host_off(h) && !h->client && !h->client_driver &&
	       !h->fault && !h->quarantined && !h->msi.armed &&
	       !irq_find_matching_host(dev->of_node, DOMAIN_BUS_PCI_MSI) &&
	       !shiba_wlan_check(to_platform_device(dev), &word) &&
	       word == (SHIBA_PHY_ISOLATED | BIT(10));
}
#else
static bool shiba_ram_host_idle(struct device *dev, struct shiba_host *h)
{
	u32 word;

#ifdef CONFIG_SHIBA_RAM_WLAN_COMPARE
	if (h->ram_prepares || !shiba_ram_wakes_ready())
		return false;
#endif
#if defined(CONFIG_SHIBA_RAM_WLAN_RESOURCES) || defined(CONFIG_SHIBA_RAM_WLAN_ATTACH) || \
	defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (h->ram_passes != h->ram_stops)
		return false;
#endif
	return h->ram_stops && shiba_ram_host_off(h) &&
	       !irq_find_matching_host(dev->of_node, DOMAIN_BUS_PCI_MSI) &&
	       !shiba_wlan_check(to_platform_device(dev), &word) &&
	       word == (SHIBA_PHY_ISOLATED | BIT(10));
}
#endif
#endif

static int shiba_host_stop(struct shiba_host *h)
{
	int ret = 0, err;

	if (h->root) {
		pci_lock_rescan_remove();
		ret = shiba_host_remove_bus(h);
		pci_unlock_rescan_remove();
		if (h->root)
			return ret ?: -EBUSY;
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

static int shiba_host_train(struct device *dev, struct shiba_host *h)
{
	int ret, err;

	ret = shiba_wlan_link_start(to_platform_device(dev), &h->link);
	if (ret)
		goto out;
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
out:
#if defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (ret)
		h->ram_failed = true;
#endif
	return ret;
}

static int shiba_host_start(struct device *dev, struct shiba_host *h)
{
	static atomic_t started = ATOMIC_INIT(0);

#ifdef CONFIG_SHIBA_PHOSH_THAW_PCIE_TEST
	/* Only the same binding that completed the final thaw may start. */
	if (!h->phosh_pcie_ready)
		return -EOPNOTSUPP;
	h->phosh_pcie_ready = false;
	if (!shiba_phosh_host_idle(dev, h))
		return -EBUSY;
#elif defined(CONFIG_SHIBA_PHOSH_FREEZER_TEST) && !defined(CONFIG_SHIBA_PHOSH_WIFI_RESUME_TEST)
	if (of_machine_is_compatible("google,ZUMA SHIBA"))
		return -EOPNOTSUPP;
#endif
	if (h->closing)
		return -ESHUTDOWN;
	if (!IS_ENABLED(CONFIG_PCIEASPM) || pcie_aspm_support_enabled())
		return -EOPNOTSUPP;
	if (atomic_xchg(&started, 1))
		return -EALREADY;
#ifdef CONFIG_SHIBA_PHOSH_THAW_PCIE_TEST
	dev_info(dev, "phosh PCIe start after thaw\n");
#endif
	return shiba_host_train(dev, h);
}

#if defined(CONFIG_SHIBA_RAM_WLAN_RESTART) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
/* All tests consume the cold-start latch and keep the PMU request.
 * Require a completed thaw or the regular RAM suspend sequence.
 */
static int shiba_host_restart(struct device *dev, struct shiba_host *h)
{
#ifdef CONFIG_SHIBA_RAM_WLAN_INTERLEAVE
	/* Restart after wakes 1 and 2, then finish the batch after wake 3. */
	unsigned int expected = h->ram_stops < 3 ? h->ram_stops : 3;
#endif

#if defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (h->ram_restarted >= SHIBA_RAM_LINK_CYCLES - 1)
		return -EBUSY;
#else
	if (h->ram_restarted)
		return -EBUSY;
#endif
	if (h->ram_stops != 1U + h->ram_restarted)
		return -EBUSY;
#ifdef CONFIG_SHIBA_PHOSH_WIFI_RESUME_TEST
	/* The freezer drops h->lock while the host must remain off. */
	if (!h->phosh_pcie_ready)
		return -EBUSY;
#elif defined(CONFIG_SHIBA_WLAN_FREEZER_TEST) || defined(CONFIG_SHIBA_RAM_WLAN_COMPARE)
	if (h->thawed != h->ram_stops)
		return -EBUSY;
#elif defined(CONFIG_SHIBA_RAM_WLAN_INTERLEAVE)
	/* The devices and platform controls each account for one prepare. */
	if (h->ram_prepares != 2 + expected || !shiba_ram_wakes_ready(expected, false))
		return -EBUSY;
#elif defined(CONFIG_SHIBA_RAM_WLAN_RESTART)
	if (h->ram_prepares != 5 || !shiba_ram_wakes_ready())
		return -EBUSY;
#endif
	if (pcie_aspm_support_enabled() || !shiba_ram_host_idle(dev, h))
		return -EBUSY;

	/* Consume the attempt before clearing any previous proof or training. */
#ifdef CONFIG_SHIBA_PHOSH_WIFI_RESUME_TEST
	h->phosh_pcie_ready = false;
	dev_info(dev, "phosh Wi-Fi restart after thaw\n");
#endif
	h->ram_restarted = h->ram_stops;
#if defined(CONFIG_SHIBA_RAM_WLAN_ATTACH) || defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || \
	defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	/* Only a verified stop can rearm the client. The old MSI handler
	 * and PCI devices are gone. Require fresh evidence on the new bus.
	 */
	h->draining = false;
#if defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	h->master_attempted = false;
	h->radio_drained = false;
	h->radio_irq = false;
#else
	h->attached = false;
#endif
	WRITE_ONCE(shiba_client_released, false);
#endif
	pci_lock_rescan_remove();
	memset(&shiba_root, 0, sizeof(shiba_root));
	memset(&shiba_ep, 0, sizeof(shiba_ep));
	memset(&shiba_config, 0, sizeof(shiba_config));
	pci_unlock_rescan_remove();
	memset(&h->layout, 0, sizeof(h->layout));
	memset(&h->link, 0, sizeof(h->link));
	h->link.regs.retained = BIT(10);
	return shiba_host_train(dev, h);
}
#endif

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
#if defined(CONFIG_SHIBA_RAM_WLAN_RESTART) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	else if (sysfs_streq(buf, "restart"))
		ret = shiba_host_restart(dev, h);
#endif
	else if (sysfs_streq(buf, "stop") && shiba_host_active(h)) {
#if defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
		/* PCI removal can itself unbind a client. Still clean up,
		 * but never count this as a completed radio shutdown.
		 */
		bool released = READ_ONCE(shiba_client_released);
#endif

		ret = shiba_host_stop(h);
#ifdef CONFIG_SHIBA_PHOSH_THAW_PCIE_TEST
		if (!ret && !shiba_phosh_host_stopped(dev, h))
			ret = -EIO;
		if (!ret)
			dev_info(dev, "phosh PCIe stopped after thaw\n");
#endif
#if defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
		if (!ret && !released)
			ret = -EBUSY;
#endif
#if defined(CONFIG_SHIBA_RAM_WLAN_TEST) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
		if (!ret && !shiba_ram_host_off(h))
			ret = -EBUSY;
#if defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
		/* A retry may finish physical cleanup but cannot earn a pass. */
		if (!ret && h->ram_stops != h->ram_restarted)
			ret = -EBUSY;
		if (ret)
			h->ram_failed = true;
#endif
		if (!ret)
			h->ram_stops++;
#if defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
		if (!ret)
			dev_info(dev, "radio cycle=%u irq=1 drained=1 restored=1\n", h->ram_stops);
#endif
#endif
	} else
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
	ret = shiba_host_check(h, NULL);
	pci_unlock_rescan_remove();
	if (ret)
		return ret;
	return sysfs_emit(buf, "%08x\n", h->link.regs.chipid);
}
static DEVICE_ATTR_ADMIN_RO(chip_id);

#if defined(CONFIG_SHIBA_RAM_WLAN_TEST) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
static ssize_t ram_idle_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct shiba_host *h = dev_get_drvdata(dev);

	guard(mutex)(&h->lock);
	if (!shiba_ram_host_idle(dev, h))
		return -EIO;
	return sysfs_emit(buf, "%u\n", h->ram_stops);
}
static DEVICE_ATTR_RO(ram_idle);
#endif

#if defined(CONFIG_SHIBA_UFS_FREEZER_TEST) || defined(CONFIG_SHIBA_RAM_WLAN_COMPARE)
/*
 * The installed-root test runs the powered UFS callbacks directly.
 * The RAM comparison only holds the freezer. Neither enters system sleep.
 * The timeout applies separately to userspace, OOM and kernel work.
 */
static int shiba_freeze_tasks(void)
{
	int ret;

	if (system_state != SYSTEM_RUNNING || pm_freezing || pm_nosig_freezing ||
	    READ_ONCE(freeze_timeout_msecs) != 2000)
		return -EBUSY;

	ret = freeze_processes();
	if (ret)
		return ret; /* Already thawed by freeze_processes(). */

	ret = freeze_kernel_threads();
	if (!ret) {
#ifdef CONFIG_SHIBA_RAM_WLAN_COMPARE
		msleep(6000);
#else
		ret = shiba_ufs_check_freeze();
#ifdef CONFIG_SHIBA_PHOSH_METER_LONG_TEST
		if (!ret)
			ret = shiba_cl0_before_thaw();
#endif
#endif
	}
	/* On error freeze_kernel_threads() only thaws kernel work. */
	thaw_processes();
	return ret;
}

#ifdef CONFIG_SHIBA_PHOSH_FREEZER_TEST
/* Require the same idle state on both sides of the freezer. */
static bool shiba_phosh_host_idle(struct device *dev, struct shiba_host *h)
{
#ifdef CONFIG_SHIBA_PHOSH_WIFI_CYCLES_TEST
	return !h->phosh_pcie_ready && h->ram_stops == h->ram_restarted + 1 &&
	       shiba_ram_host_idle(dev, h);
#elif defined(CONFIG_SHIBA_PHOSH_WIFI_RESUME_TEST)
	return h->ram_stops == 1 && !h->ram_restarted && shiba_ram_host_idle(dev, h);
#else
	u32 word;

	return !h->closing && !shiba_host_active(h) && !h->link.attempted &&
	       !h->link.port && !h->link.ufs && !h->root && !h->child &&
	       !h->client && !h->master_attempted && !h->fault && !h->quarantined &&
	       !irq_find_matching_host(dev->of_node, DOMAIN_BUS_PCI_MSI) &&
	       !shiba_wlan_check(to_platform_device(dev), &word) && word == SHIBA_PHY_ISOLATED;
#endif
}
#endif

#if defined(CONFIG_SHIBA_PHOSH_WIFI_CYCLES_TEST) && defined(CONFIG_SHIBA_PHOSH_CALLBACKS_TEST)
/* Only the synchronous freezer can select the wake source for this pass. */
static bool shiba_key_requested;

bool shiba_phosh_power_requested(void)
{
	lockdep_assert_held(&system_transition_mutex);
	return shiba_key_requested;
}
#endif

static ssize_t freezer_test_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t len)
{
	struct shiba_host *h = dev_get_drvdata(dev);
	int ret = -EBUSY;
#ifdef CONFIG_SHIBA_PHOSH_IDLE_CYCLES_TEST
	/* Boot-wide, serialized by system_transition_mutex even on rebind. */
	static unsigned int next_cycle = 1;
	unsigned int cycle;
#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
	bool power;
#endif
#endif

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
#ifdef CONFIG_SHIBA_PHOSH_IDLE_CYCLES_TEST
#ifdef CONFIG_SHIBA_PHOSH_CALLBACKS_TEST
	power = !IS_ENABLED(CONFIG_SHIBA_PHOSH_METER_TEST) &&
		len == sizeof("freeze-1-power") && buf[len - 1] == '\n' &&
		sysfs_streq(buf, "freeze-1-power");
	if (power) {
		cycle = 1;
	} else
#endif
	{
		/* Accept only canonical decimal numbers with a final newline. */
		if ((len != 9 && len != 10) || memcmp(buf, "freeze-", 7) ||
		    buf[len - 1] != '\n' || buf[7] < '1' || buf[7] > '9')
			return -EINVAL;
		cycle = buf[7] - '0';
		if (len == 10) {
			if (buf[8] < '0' || buf[8] > '9')
				return -EINVAL;
			cycle = 10 * cycle + (buf[8] - '0');
		}
		if (cycle > SHIBA_PHOSH_IDLE_CYCLES)
			return -EINVAL;
	}
#else
	if (len != 7 || memcmp(buf, "freeze\n", 7))
		return -EINVAL;
#endif
	if (!mutex_trylock(&system_transition_mutex))
		return -EBUSY;

#ifdef CONFIG_SHIBA_PHOSH_FREEZER_TEST
	mutex_lock(&h->lock);
	if (h->freeze_attempted || !shiba_phosh_host_idle(dev, h))
		goto out;
#ifdef CONFIG_SHIBA_PHOSH_IDLE_CYCLES_TEST
	if (cycle != next_cycle)
		goto out;
#ifdef CONFIG_SHIBA_PHOSH_WIFI_CYCLES_TEST
	if (cycle != h->ram_stops)
		goto out;
#endif
	next_cycle = 0;
	dev_info(dev, "phosh idle cycle=%u begin\n", cycle);
#endif
	h->freeze_attempted = true;
	mutex_unlock(&h->lock);

	dev_info(dev, "phosh freezer begin host idle\n");
#if defined(CONFIG_SHIBA_PHOSH_WIFI_CYCLES_TEST) && defined(CONFIG_SHIBA_PHOSH_CALLBACKS_TEST)
	shiba_key_requested = power;
#endif
	ret = shiba_freeze_tasks();
#if defined(CONFIG_SHIBA_PHOSH_WIFI_CYCLES_TEST) && defined(CONFIG_SHIBA_PHOSH_CALLBACKS_TEST)
	shiba_key_requested = false;
#endif

	mutex_lock(&h->lock);
	if (!ret && !shiba_phosh_host_idle(dev, h))
		ret = -EIO;
#ifdef CONFIG_SHIBA_PHOSH_WIFI_CYCLES_TEST
	/* The host mutex was dropped. Check the same stop before rearming. */
	if (!ret && cycle != h->ram_stops)
		ret = -EIO;
#endif
#ifdef CONFIG_SHIBA_PHOSH_IDLE_CYCLES_TEST
	if (!ret && cycle < SHIBA_PHOSH_IDLE_CYCLES) {
		next_cycle = cycle + 1;
		h->freeze_attempted = false;
	}
#endif
	if (!ret)
		dev_info(dev, "phosh freezer thawed host idle\n");
#if defined(CONFIG_SHIBA_PHOSH_THAW_PCIE_TEST) || defined(CONFIG_SHIBA_PHOSH_WIFI_RESUME_TEST)
	if (!ret && (IS_ENABLED(CONFIG_SHIBA_PHOSH_WIFI_CYCLES_TEST) ||
		     cycle == SHIBA_PHOSH_IDLE_CYCLES))
		h->phosh_pcie_ready = true;
#endif
#else
	/*
	 * Do not hold the driver lock across the freezer. The transition
	 * mutex excludes reboot and another test. Until thawed advances,
	 * the consumed cold start and the restart gate keep the host off.
	 */
	mutex_lock(&h->lock);
	if (h->ram_stops >= SHIBA_RAM_LINK_CYCLES ||
	    h->thawed != h->ram_restarted || h->ram_stops != h->thawed + 1 ||
	    !shiba_ram_host_idle(dev, h))
		goto out;
	mutex_unlock(&h->lock);

	ret = shiba_freeze_tasks();

	mutex_lock(&h->lock);
	if (!ret && !shiba_ram_host_idle(dev, h))
		ret = -EIO;
	if (ret) {
		h->ram_failed = true;
	} else {
		h->thawed++;
		dev_info(dev, "task freezer cycle=%u thawed host idle\n", h->thawed);
	}
#endif
out:
	mutex_unlock(&h->lock);
	mutex_unlock(&system_transition_mutex);
	return ret ? ret : (ssize_t)len;
}
static DEVICE_ATTR_WO(freezer_test);
#endif

static struct attribute *shiba_host_attrs[] = {
#if defined(CONFIG_SHIBA_UFS_FREEZER_TEST) || defined(CONFIG_SHIBA_RAM_WLAN_COMPARE)
	&dev_attr_freezer_test.attr,
#endif
#if defined(CONFIG_SHIBA_RAM_WLAN_TEST) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	&dev_attr_ram_idle.attr,
#endif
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

#if defined(CONFIG_SHIBA_WLAN_CLIENT) || defined(CONFIG_SHIBA_RAM_WLAN_TEST)
static int shiba_host_prepare(struct device *dev)
{
	struct shiba_host *h = dev_get_drvdata(dev);

	guard(mutex)(&h->lock);
#ifdef CONFIG_SHIBA_RAM_WLAN_TEST
#ifdef CONFIG_SHIBA_RAM_WLAN_INTERLEAVE
	/* The first stop covers both device controls and the first wake.
	 * Subsequent prepares each need a new, fully drained enumeration.
	 */
	unsigned int expected = h->ram_prepares < 3 ? 0 : h->ram_prepares - 2;

	if (h->ram_prepares >= 5 || h->ram_stops != 1 + expected ||
	    h->ram_restarted != expected || !shiba_ram_wakes_ready(expected, true))
		return -EBUSY;
#else
	if (!shiba_ram_s2idle_active() || h->ram_stops != 1 || h->ram_prepares >= 5)
		return -EBUSY;
#endif
	if (!shiba_ram_host_off(h))
		return -EBUSY;
	pr_info("shiba-ram-wlan: prepare=%u off\n", ++h->ram_prepares);
	return 0;
#else
	return shiba_host_active(h) ? -EBUSY : 0;
#endif
}

static const struct dev_pm_ops shiba_host_pm = {
	.prepare = shiba_host_prepare,
};
#endif

static struct platform_driver shiba_host_driver = {
	.probe = shiba_host_probe,
	.remove = shiba_host_shutdown,
	.shutdown = shiba_host_shutdown,
	.driver = {
		.name = "shiba-wlan-host",
#if defined(CONFIG_SHIBA_WLAN_CLIENT) || defined(CONFIG_SHIBA_RAM_WLAN_TEST)
		.pm = &shiba_host_pm,
#endif
		.suppress_bind_attrs = true,
		.dev_groups = shiba_host_groups,
	},
};

/* Both inherited PCIe controllers advertise the same compatible.
 * Bind only by explicit driver_override on channel 1 after boot. An
 * OF match would apply pin and PM defaults before probe on channel 0.
 */
builtin_platform_driver(shiba_host_driver);

#if defined(CONFIG_SHIBA_WLAN_DMA_PREFLIGHT) || defined(CONFIG_SHIBA_WLAN_CLIENT)
#include "shiba-wlan-dma.h"
#endif

#ifdef CONFIG_SHIBA_WLAN_CLIENT
#include "shiba-wlan-quiesce.h"

/* The only caller is the built-in pcieh probe, with device_lock(ep).
 * Host teardown holds h->lock before taking that lock. Never wait for
 * h->lock here. A failed registration consumes this one-shot as well.
 */
int shiba_wlan_client_begin(struct pci_dev *ep)
{
	struct shiba_host *h;
	struct pci_dev *port = ep->bus->self;
	struct device *parent;
	int ret = -ENODEV;

	if (IS_ENABLED(CONFIG_SHIBA_PHOSH_THAW_PCIE_TEST) &&
	    !IS_ENABLED(CONFIG_SHIBA_PHOSH_THAW_WIFI_TEST))
		return -EOPNOTSUPP;
	if (ep->bus->ops != &shiba_host_ops || !port || ep->devfn ||
	    !ep->driver || strcmp(ep->driver->name, "pcieh") ||
	    ep->vendor != 0x14e4 || ep->device != 0x4444 ||
	    ep->subsystem_vendor != 0x14e4 || ep->subsystem_device != 0x4398 ||
	    ep->class != 0x028000 || ep->revision != 3)
		return -ENODEV;
	parent = pci_find_host_bridge(ep->bus)->dev.parent;
	if (!parent || parent->driver != &shiba_host_driver.driver)
		return -ENODEV;
	h = dev_get_drvdata(parent);
	if (!h || h != ep->bus->sysdata)
		return -ENODEV;
	if (!mutex_trylock(&h->lock))
		return -EBUSY;
	if (!h->online || h->closing || h->client || h->draining || h->child != ep->bus ||
	    h->root != port->bus || h->root->ops != &shiba_host_ops ||
	    !ep->dev.dma_mask || *ep->dev.dma_mask != SHIBA_DMA_MASK ||
	    ep->dev.coherent_dma_mask != SHIBA_DMA_MASK ||
	    !shiba_dma_topology(&ep->dev, parent->of_node) || !shiba_dma_idle(ep))
		goto unlock;
#if defined(CONFIG_SHIBA_RAM_WLAN_ATTACH) || defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || \
	defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (h->ram_stops != (unsigned int)h->ram_restarted ||
	    h->ram_attempts != h->ram_stops || h->ram_passes != h->ram_stops ||
	    READ_ONCE(shiba_client_released))
		goto unlock;
#if defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (h->ram_failed || h->ram_restarted >= SHIBA_RAM_LINK_CYCLES)
		goto unlock;
#endif
#if defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (h->master_attempted || h->radio_drained || h->radio_irq)
		goto unlock;
#else
	if (h->attached)
		goto unlock;
#endif
	h->ram_attempts++;
#endif
	ret = shiba_host_check(h, ep);
	if (ret)
		goto unlock;

	h->client_driver = ep->driver;
	smp_store_release(&h->client, pci_dev_get(ep));
	h->root->bus_flags &= ~PCI_BUS_FLAGS_NO_MSI;
	h->child->bus_flags &= ~PCI_BUS_FLAGS_NO_MSI;
#ifdef CONFIG_SHIBA_PHOSH_THAW_WIFI_TEST
	dev_info(parent, "phosh Wi-Fi client accepted after thaw\n");
#endif
unlock:
	mutex_unlock(&h->lock);
	return ret;
}

/* End dispatch before freeing the child vector. Even in quarantine
 * the MSI descriptors must be removed before devres releases the
 * per-device domain. No access to endpoint BARs or config here.
 */
void shiba_wlan_client_block_irq(struct pci_dev *ep)
{
	struct shiba_host *h = ep->bus->sysdata;

	if (h->client != ep)
		return;
	if (shiba_wlan_msi_gate(&h->msi))
		h->fault = true;
	synchronize_irq(h->msi.pci.pp.irq);
}

#if defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
/* Only the child's successful ISR reports delivery. The ELBI latch
 * alone also fires when the sole vector is masked during teardown.
 */
void shiba_wlan_client_irq(struct pci_dev *ep)
{
	struct shiba_host *h = ep->bus->sysdata;

	if (ep->bus->ops == &shiba_host_ops && h->client == ep &&
	    READ_ONCE(h->master_attempted) && !READ_ONCE(h->draining) &&
	    READ_ONCE(h->msi.armed) && READ_ONCE(h->msi.event))
		WRITE_ONCE(h->radio_irq, true);
}
#elif defined(CONFIG_SHIBA_WLAN_CLIENT_PREFLIGHT)
bool shiba_wlan_client_attached(struct pci_dev *ep)
{
	struct shiba_host *h = ep->bus->sysdata;
	struct dw_pcie_rp *pp = &h->msi.pci.pp;
	struct shiba_phy_io *r = &h->link.regs;
	u16 cmd, ctl;

	if (h->client != ep || h->master_attempted || h->fault ||
	    !shiba_runtime_owned(h) || !shiba_host_connected(r) ||
	    !pci_is_enabled(ep) || ep->is_busmaster || !ep->msi_enabled ||
	    !ep->irq || irq_find_mapping(pp->irq_domain, 0) != ep->irq ||
	    !shiba_runtime_vector(h) || READ_ONCE(h->msi.event) ||
	    (readl(r->bridge + PCIE_MSI_INTR0_MASK) & SHIBA_MSI_VECTOR) ||
	    pci_read_config_word(ep->bus->self, PCI_COMMAND, &cmd) ||
	    cmd != SHIBA_PORT_ON ||
	    pci_read_config_word(ep, PCI_COMMAND, &cmd) || cmd != SHIBA_EP_INTX ||
	    pci_read_config_word(ep, SHIBA_EP_CTL, &ctl) || ctl != SHIBA_EP_ON)
		return false;
	h->attached = true;
	return true;
}
#endif

#if defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
/*
 * The radio can latch a PME during disconnect even with PME disabled.
 * Clear only a pending endpoint event while the driver still owns CFG0.
 * After unbind, rollback must still reject a new event on either bus.
 */
static bool shiba_ram_ack_pme(struct shiba_host *h, struct pci_dev *ep)
{
	u32 saved = shiba_ep.baseline[SHIBA_EP_PMCSR / 4];
	u32 expected = saved & ~PCI_PM_CTRL_PME_ENABLE;
	u32 pm;

	if (!shiba_runtime_owned(h) || (u16)saved != 0x4108 ||
	    pci_read_config_dword(ep, SHIBA_EP_PMCSR, &pm) ||
	    (pm & ~PCI_PM_CTRL_PME_STATUS) != expected)
		return false;
	if (!(pm & PCI_PM_CTRL_PME_STATUS))
		return true;

	/* PMESTATUS is W1C. Leave the adjacent data fields untouched. */
	if (pci_write_config_word(ep, SHIBA_EP_PMCSR, (u16)pm) ||
	    pci_read_config_dword(ep, SHIBA_EP_PMCSR, &pm) || pm != expected)
		return false;
	pr_info("station endpoint PME acknowledged cycle=%u\n", h->ram_stops + 1);
	return true;
}
#endif

#if defined(CONFIG_SHIBA_WLAN_CLIENT_PREFLIGHT) || defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || \
	defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
static void shiba_client_check_release(struct shiba_host *h, struct pci_dev *ep)
{
	struct dw_pcie_rp *pp = &h->msi.pci.pp;
	void __iomem *dbi = h->link.regs.bridge;
	u16 ctl;

#if defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (!h->master_attempted || !h->radio_drained ||
	    !READ_ONCE(h->radio_irq) || !READ_ONCE(h->msi.event))
		return;
#else
	if (!h->attached || h->master_attempted || READ_ONCE(h->msi.event))
		return;
#endif
	if (h->fault || !h->draining || READ_ONCE(h->msi.armed) ||
	    test_bit(0, pp->msi_irq_in_use) || irq_find_mapping(pp->irq_domain, 0) ||
	    readl(dbi + PCIE_MSI_INTR0_ENABLE) || readl(dbi + PCIE_MSI_INTR0_STATUS) ||
	    !(readl(dbi + PCIE_MSI_INTR0_MASK) & SHIBA_MSI_VECTOR) ||
	    !shiba_dma_idle(ep) || pci_read_config_word(ep, SHIBA_EP_CTL, &ctl) ||
	    ctl != SHIBA_EP_OFF)
		return;
#if defined(CONFIG_SHIBA_RAM_WLAN_ATTACH) || defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || \
	defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
#if defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (h->ram_failed || h->ram_stops != h->ram_restarted ||
	    h->ram_restarted >= SHIBA_RAM_LINK_CYCLES)
		return;
#endif
	if (h->ram_attempts != h->ram_stops + 1 || h->ram_passes != h->ram_stops)
		return;
#if defined(CONFIG_SHIBA_RAM_WLAN_REPEAT) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	if (!shiba_ram_ack_pme(h, ep)) {
		h->ram_failed = true;
		pr_err("station endpoint PME check failed cycle=%u\n", h->ram_stops + 1);
		return;
	}
#endif
	h->ram_passes++;
#endif
	WRITE_ONCE(shiba_client_released, true);
}

bool shiba_wlan_client_released(void)
{
	return READ_ONCE(shiba_client_released);
}
#endif

/* Called from failed probe and remove before the PCI core drops the
 * endpoint driver pointer. The PCI core leaves its port enabled.
 */
void shiba_wlan_client_end(struct pci_dev *ep)
{
	struct shiba_host *h = ep->bus->sysdata;
	struct pci_dev *port = ep->bus->self;

	if (ep->bus->ops != &shiba_host_ops || h->client != ep || READ_ONCE(h->quarantined))
		return;
	pci_clear_master(ep);
	pci_clear_master(port);
	if (pci_is_enabled(port))
		pci_disable_device(port);
	h->root->bus_flags |= PCI_BUS_FLAGS_NO_MSI;
	h->child->bus_flags |= PCI_BUS_FLAGS_NO_MSI;
#if defined(CONFIG_SHIBA_WLAN_CLIENT_PREFLIGHT) || defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || \
	defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
	shiba_client_check_release(h, ep);
#endif
}
#endif

#endif
