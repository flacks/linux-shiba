/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_WLAN_QUIESCE_H
#define SHIBA_WLAN_QUIESCE_H

/* The kernel's pci_clear_master() updates software even when config
 * writes fail. Retry once, and require the hardware readback.
 */
static bool shiba_master_off(struct pci_dev *dev, u16 expected)
{
	unsigned int i;
	u16 cmd;

	for (i = 0; i < 2; i++) {
		pci_clear_master(dev);
		if (!pci_read_config_word(dev, PCI_COMMAND, &cmd) && cmd == expected)
			return true;
	}
	return false;
}

/* A verified command read also flushes posted writes from the CPU.
 * TRPND covers PCIe non-posted requests. The Linux wait helper does
 * not report individual config access failures, so re-read both.
 */
static bool shiba_endpoint_drain(struct pci_dev *ep)
{
	u16 status, cmd;

	if (!shiba_master_off(ep, SHIBA_EP_INTX) ||
	    !pci_is_pcie(ep) || pci_pcie_cap(ep) != 0xac ||
	    !pci_wait_for_pending_transaction(ep) ||
	    pcie_capability_read_word(ep, PCI_EXP_DEVSTA, &status) ||
	    (status & PCI_EXP_DEVSTA_TRPND) ||
	    pci_read_config_word(ep, PCI_COMMAND, &cmd) || cmd != SHIBA_EP_INTX)
		return false;
	dma_rmb();
	return true;
}

/* Containment only. Never free potentially live DMA just because
 * PERST# reads low. No EP config, BAR, iATU or PHY cleanup after this.
 */
static int shiba_fault_reset(struct shiba_host *h)
{
	struct shiba_phy_io *r = &h->link.regs;
	int ret, i;

	for (i = 0; i < 2; i++) {
		ret = gpiod_set_raw_value_cansleep(r->perst, 0);
		if (!ret)
			ret = shiba_wlan_low(r->perst, GPIO_LINE_DIRECTION_OUT);
		if (!ret)
			break;
	}
	if (ret)
		return ret;
	usleep_range(15000, 17000);
	ret = shiba_wlan_low(r->perst, GPIO_LINE_DIRECTION_OUT);
	if (!ret)
		ret = shiba_train_stop(r, &h->link.trace.train);
	return ret;
}

/* Probe failure, remove and shutdown all run under device_lock(ep).
 * h->lock cannot be taken here: the platform stop path can hold it
 * across pci_stop_root_bus(). The first config access serializes with
 * any write already past the draining check under pci_lock.
 */
bool shiba_wlan_client_quiesce(struct pci_dev *ep, bool idle)
{
	struct shiba_host *h = ep->bus->sysdata;
	bool drained;
	u16 cmd;
	int reset = -ENODATA;

	if (ep->bus->ops != &shiba_host_ops || h->client != ep ||
	    !shiba_runtime_owned(h))
		return false;
	WRITE_ONCE(h->draining, true);
	/* Pair with the config lock even if we never tried to master. */
	pci_read_config_word(ep, PCI_COMMAND, &cmd);
	if (!READ_ONCE(h->master_attempted))
		return true;

	drained = shiba_endpoint_drain(ep);
	if (drained && shiba_master_off(ep->bus->self, PCI_COMMAND_MEMORY) && idle) {
#if defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
		h->radio_drained = true;
#endif
		return true;
	}

	/* Close config and retain the host, parent domain and DHD DMA.
	 * The offline config ops admit only the initial scan owner, which
	 * cannot exist during client operation. A reboot is required.
	 */
	WRITE_ONCE(h->quarantined, true);
	pci_bus_set_ops(h->child, &shiba_root_ops);
	pci_bus_set_ops(h->root, &shiba_root_ops);
	if (idle && !drained)
		reset = shiba_fault_reset(h);
	dev_crit(&ep->dev, "WLAN pinned until reboot: idle=%d drained=%d reset=%d\n",
		 idle, drained, reset);
	return false;
}
#endif
