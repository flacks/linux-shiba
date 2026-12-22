# SPDX-License-Identifier: GPL-2.0-only
ccflags-y += -I$(src) -DCONFIG_TRUSTY_IRQ=1

obj-y += trusty-core.o trusty-virtio.o trusty-ipc.o
obj-$(CONFIG_SHIBA_KEYMINT_TEST) += shiba-keymint-log.o
trusty-core-y := trusty.o trusty-mem.o trusty-sched-share.o trusty-smc-arm64.o trusty-irq.o
obj-$(CONFIG_SHIBA_UFS_TRUSTY_READ) += shiba-storage.o
