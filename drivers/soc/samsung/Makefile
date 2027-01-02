# SPDX-License-Identifier: GPL-2.0

obj-$(CONFIG_SHIBA_APM_CLOCK_SNAPSHOT) += shiba-apm-clock-snapshot.o
obj-$(CONFIG_SHIBA_ACPM_SNAPSHOT) += shiba-acpm-snapshot.o
obj-$(CONFIG_SHIBA_ACPM_INVENTORY) += shiba-acpm-inventory.o
obj-$(CONFIG_SHIBA_HSI2C11_ADAPTER) += shiba-hsi2c11-adapter.o
obj-$(CONFIG_SHIBA_HSI0_CLOCK_SNAPSHOT) += shiba-hsi0-clock-snapshot.o
obj-$(CONFIG_SHIBA_HSI2C11_SNAPSHOT) += shiba-hsi2c11-snapshot.o
obj-$(CONFIG_SHIBA_DISPLAY_HANDOFF_PROBE) += shiba-display-handoff-probe.o
obj-$(CONFIG_SHIBA_STOCK_SIMPLEFB) += shiba-stock-simplefb.o
obj-$(CONFIG_SHIBA_DSIM_BRIGHTNESS) += shiba-dsim-brightness.o
obj-$(CONFIG_SHIBA_SPI_ADAPTER) += shiba-spi-adapter.o shiba-spi20-clock.o
obj-$(CONFIG_SHIBA_PERIC1_CLOCK_SNAPSHOT) += shiba-peric1-clock-snapshot.o
obj-$(CONFIG_SHIBA_BOOT_WDT_DIAGNOSTICS) += shiba-boot-wdt-diagnostics.o
obj-$(CONFIG_SHIBA_BOOT_WDT_HANDOFF) += shiba-boot-wdt-handoff.o
obj-$(CONFIG_SHIBA_RAM_S2IDLE_TEST) += shiba-ram-s2idle.o
obj-$(CONFIG_SHIBA_RAM_CORE8_TEST) += shiba-core8.o
obj-$(CONFIG_SHIBA_RAM_ACPM_READ) += shiba-ram-acpm.o
obj-$(CONFIG_SHIBA_RAM_ACPM_MFD) += shiba-ram-acpm.o
ifeq ($(CONFIG_SHIBA_RAM_TOUCH_INPUT),y)
obj-y += shiba-ram-input.o
else
obj-$(CONFIG_SHIBA_RAM_TOUCH_CONSUMER) += shiba-ram-consumer.o
endif

obj-$(CONFIG_EXYNOS_ASV_ARM)	+= exynos5422-asv.o
obj-$(CONFIG_EXYNOS_CHIPID)	+= exynos_chipid.o
exynos_chipid-y			+= exynos-chipid.o exynos-asv.o

obj-$(CONFIG_EXYNOS_USI)	+= exynos-usi.o

obj-$(CONFIG_EXYNOS_PMU)	+= exynos_pmu.o
exynos_pmu-y			+= exynos-pmu.o gs101-pmu.o

obj-$(CONFIG_EXYNOS_PMU_ARM_DRIVERS)	+= exynos3250-pmu.o exynos4-pmu.o \
					exynos5250-pmu.o exynos5420-pmu.o
obj-$(CONFIG_EXYNOS_REGULATOR_COUPLER) += exynos-regulator-coupler.o

obj-$(CONFIG_SAMSUNG_PM_CHECK)	+= s3c-pm-check.o
obj-$(CONFIG_SHIBA_PHOSH_WFI_TEST) += shiba-wfi.o
obj-$(CONFIG_SHIBA_PHOSH_RATE_TEST) += shiba-rate-snapshot.o
obj-$(CONFIG_SHIBA_MAILBOX_HANDOFF)	+= shiba-mailbox-handoff.o
obj-$(CONFIG_SHIBA_PMIC_ID)	+= shiba-pmic-id.o
obj-$(CONFIG_SHIBA_PMIC_RAILS_READ) += shiba-pmic-id.o
obj-$(CONFIG_SHIBA_PMIC_LDO19_REWRITE) += shiba-pmic-id.o
obj-$(CONFIG_SHIBA_USB_RECONNECT) += shiba-tcpm.o
obj-$(CONFIG_SHIBA_PHOSH_GPU_METER_TEST) += shiba-rail-meter.o
obj-$(CONFIG_SHIBA_PHOSH_MAIN_METER_TEST) += shiba-rail-meter.o
obj-$(CONFIG_SHIBA_USB_HANDOFF) += shiba-usb-handoff.o
obj-$(CONFIG_SHIBA_WLAN_PCIE_SNAPSHOT) += shiba-wlan-pcie-snapshot.o
# UFS needs the secure PMU fixup before platform population. USB runs
# first when present. On serial-only boots the watchdog provides it.
ifdef CONFIG_SHIBA_RAM_UFS_TEST
obj-$(CONFIG_SHIBA_WDT_CORE_HANDOFF) += shiba-watchdog-core.o
obj-$(CONFIG_SHIBA_UFS_HANDOFF) += shiba-ufs-handoff.o
else
obj-$(CONFIG_SHIBA_UFS_HANDOFF) += shiba-ufs-handoff.o
obj-$(CONFIG_SHIBA_WDT_CORE_HANDOFF) += shiba-watchdog-core.o
endif
obj-$(CONFIG_SHIBA_TOUCH_PROBE) += shiba-touch-probe.o
