/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SHIBA_WLAN_CLIENT_H
#define SHIBA_WLAN_CLIENT_H

struct pci_dev;

int shiba_wlan_client_begin(struct pci_dev *ep);
bool shiba_wlan_client_quiesce(struct pci_dev *ep, bool idle);
void shiba_wlan_client_block_irq(struct pci_dev *ep);
#ifdef CONFIG_SHIBA_WLAN_CLIENT_PREFLIGHT
bool shiba_wlan_client_attached(struct pci_dev *ep);
#elif defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
void shiba_wlan_client_irq(struct pci_dev *ep);
#endif
#if defined(CONFIG_SHIBA_WLAN_CLIENT_PREFLIGHT) || defined(CONFIG_SHIBA_RAM_WLAN_RADIO) || \
	defined(CONFIG_SHIBA_WLAN_AWAKE_TEST)
bool shiba_wlan_client_released(void);
#endif
void shiba_wlan_client_end(struct pci_dev *ep);

#endif
