/* SPDX-License-Identifier: GPL-2.0-only */
/* Isolated Shiba RAM init. Check the ordinary device PM callbacks in order. */
#include <linux/soc/samsung/shiba.h>

static bool dwc3_shiba_controller(struct dwc3 *dwc)
{
	return of_machine_is_compatible("google,ZUMA SHIBA") &&
		dwc->dev->of_node &&
		!strcmp(of_node_full_name(dwc->dev->of_node),
			"/shiba-usb-handoff/usb@11210000") &&
		dwc->dr_mode == USB_DR_MODE_PERIPHERAL &&
		dwc->current_dr_role == DWC3_GCTL_PRTCAP_DEVICE &&
		dwc->num_usb2_ports == 1 && dwc->usb2_generic_phy[0] &&
		dwc->gadget && dwc->gadget->max_speed == USB_SPEED_HIGH &&
		pm_runtime_active(dwc->dev);
}

#ifdef CONFIG_SHIBA_RAM_USB_LOOPBACK
#define SHIBA_UDC_LOG "shiba-ram-usb: loopback "

static bool dwc3_shiba_zero(struct dwc3 *dwc)
{
	return dwc->gadget_driver && dwc->gadget_driver->function &&
		!strcmp(dwc->gadget_driver->function, "zero");
}
#elif defined(CONFIG_SHIBA_RAM_USB_RNDIS)
#define SHIBA_UDC_LOG "shiba-ram-usb: rndis "

static bool dwc3_shiba_rndis(struct dwc3 *dwc)
{
	/* The RAM init creates only g1, with one RNDIS function. */
	return dwc->gadget_driver && dwc->gadget_driver->function &&
		!strcmp(dwc->gadget_driver->function, "g1") &&
		dwc->gadget_driver->driver.name &&
		!strcmp(dwc->gadget_driver->driver.name, "configfs-gadget.g1");
}
#else
#define SHIBA_UDC_LOG "shiba-ram-usb: "
#endif

static bool dwc3_shiba_ready(struct dwc3 *dwc)
{
	if (!dwc3_shiba_controller(dwc))
		return false;
#ifdef CONFIG_SHIBA_RAM_USB_LOOPBACK
	/* Gadget Zero may register before or after the platform probe. */
	if (dwc->gadget_driver)
		return dwc3_shiba_zero(dwc);
#endif
	return dwc->gadget->speed == USB_SPEED_UNKNOWN && !dwc->gadget_driver &&
		!dwc->connected && !dwc->pullups_connected && !dwc->softconnect;
}

static bool dwc3_shiba_session(struct dwc3 *dwc, bool entering __maybe_unused)
{
#if defined(CONFIG_SHIBA_RAM_USB_LOOPBACK) || defined(CONFIG_SHIBA_RAM_USB_RNDIS)
	if (!dwc3_shiba_controller(dwc) || !dwc->pullups_connected || !dwc->softconnect)
		return false;
#ifdef CONFIG_SHIBA_RAM_USB_RNDIS
	if (!dwc3_shiba_rndis(dwc))
		return false;
#else
	if (!dwc3_shiba_zero(dwc))
		return false;
#endif

	/* Enumeration after resume is asynchronous. PID 1 waits for the
	 * host to configure the device and checks the binding again.
	 */
	return !entering || (dwc->connected && dwc->gadget->speed == USB_SPEED_HIGH &&
			     dwc->gadget->state == USB_STATE_CONFIGURED);
#else
	return dwc3_shiba_ready(dwc);
#endif
}

static int dwc3_shiba_suspend(struct dwc3 *dwc)
{
	int ret;

	/* Devices and platform controls, followed by three timer wakes. */
	if (!shiba_ram_s2idle_active() || dwc->shiba_suspended ||
	    dwc->shiba_cycles >= 5 || !dwc3_shiba_session(dwc, true))
		return -EBUSY;

	ret = dwc3_pm_suspend(dwc);
	if (ret)
		return ret;

	dwc->shiba_suspended = true;
	dwc->shiba_cycles++;
	pr_info(SHIBA_UDC_LOG "suspend cycle=%u\n", dwc->shiba_cycles);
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
	    !dwc3_shiba_session(dwc, false))
		return -EIO;

	dwc->shiba_suspended = false;
	pr_info(SHIBA_UDC_LOG "resume cycle=%u\n", dwc->shiba_cycles);
	return 0;
}
