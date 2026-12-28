/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SHIBA_SKB_PATH_H
#define _LINUX_SHIBA_SKB_PATH_H

#include <linux/slab.h>
#include <linux/sizes.h>

/* Only Shiba task-freezer builds with ordinary per-CPU sheaves. */
#if !defined(CONFIG_SLUB_DEBUG) && (defined(CONFIG_SHIBA_WLAN_FREEZER_TEST) || \
	defined(CONFIG_SHIBA_RAM_WLAN_COMPARE))
#define SHIBA_SKB_PATH
void *shiba_skb_head_noprof(gfp_t flags, int node, unsigned long caller,
			    kmalloc_token_t token);
#endif
#endif
