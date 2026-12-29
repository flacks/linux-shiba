/* SPDX-License-Identifier: GPL-2.0-only */
/* Isolated Shiba RAM init. Check the ordinary device PM callbacks in order. */
#include <linux/soc/samsung/shiba.h>

static bool dwc3_shiba_idle(struct dwc3 *dwc)
{
	return of_machine_is_compatible("google,ZUMA SHIBA") &&
		dwc->dev->of_node &&
		!strcmp(of_node_full_name(dwc->dev->of_node),
			"/shiba-usb-handoff/usb@11210000") &&
		dwc->dr_mode == USB_DR_MODE_PERIPHERAL &&
		dwc->current_dr_role == DWC3_GCTL_PRTCAP_DEVICE &&
		dwc->num_usb2_ports == 1 && dwc->usb2_generic_phy[0] &&
		dwc->gadget && dwc->gadget->max_speed == USB_SPEED_HIGH &&
		dwc->gadget->speed == USB_SPEED_UNKNOWN && !dwc->gadget_driver &&
		!dwc->connected && !dwc->pullups_connected && !dwc->softconnect &&
		pm_runtime_active(dwc->dev);
}

static int dwc3_shiba_suspend(struct dwc3 *dwc)
{
	int ret;

	/* Devices and platform controls, followed by three timer wakes. */
	if (!shiba_ram_s2idle_active() || dwc->shiba_suspended ||
	    dwc->shiba_cycles >= 5 || !dwc3_shiba_idle(dwc))
		return -EBUSY;

	ret = dwc3_pm_suspend(dwc);
	if (ret)
		return ret;

	dwc->shiba_suspended = true;
	dwc->shiba_cycles++;
	pr_info("shiba-ram-usb: suspend cycle=%u\n", dwc->shiba_cycles);
	return 0;
}

static int dwc3_shiba_resume(struct dwc3 *dwc)
{
	int ret;

	/* Bring the hardware back even when the test must report failure. */
	ret = dwc3_pm_resume(dwc);
	if (ret)
		return ret;
	if (!shiba_ram_s2idle_active() || !dwc->shiba_suspended ||
	    !dwc3_shiba_idle(dwc))
		return -EIO;

	dwc->shiba_suspended = false;
	pr_info("shiba-ram-usb: resume cycle=%u\n", dwc->shiba_cycles);
	return 0;
}
