/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef CLK_SHIBA_HSI0_STATE_H
#define CLK_SHIBA_HSI0_STATE_H

#include <dt-bindings/clock/google,shiba-hsi0-usb2.h>
#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/math64.h>
#include <linux/types.h>

#define SHIBA_HSI0_GATE_COUNT	11
#define SHIBA_HSI0_GATE_MASK	(BIT(28) | BIT(21) | BIT(20))
#define SHIBA_HSI0_GATE_HELD	(BIT(21) | BIT(20))

struct shiba_hsi0_clock_state {
	u32 pll[2];
	u32 mux_alt;
	u32 mux_noc;
	u32 mux_ref;
	u32 div_usb;
	u32 div_eusb;
	u32 qch[5];
	u32 gate[SHIBA_HSI0_GATE_COUNT];
};

/* CAL ra_get_gate: manual uses CG_VAL; automatic uses inverted HWACG. */
static inline bool shiba_hsi0_gate_on(u32 value)
{
	return (value & BIT(21)) &&
		((value & BIT(20)) || !(value & BIT(28)));
}

/* Only the captured ALT/NOC and integer PLL_USB/div reference routes. */
static inline int shiba_hsi0_clock_rates(const struct shiba_hsi0_clock_state *s,
					 unsigned long oscillator, unsigned long alt,
					 unsigned long rates[SHIBA_HSI0_USB2_CLOCK_COUNT])
{
	u32 con = s->pll[0], m, p, shift;
	u64 vco;
	unsigned int i;

	if (!oscillator || !alt)
		return -EINVAL;
	if ((s->mux_alt | s->mux_noc | s->mux_ref | s->div_usb | s->div_eusb) & BIT(16))
		return -EAGAIN;
	if (!(s->mux_alt & BIT(4)) || !(s->mux_noc & BIT(0)) || (s->mux_ref & BIT(0)))
		return -EOPNOTSUPP;
	if ((con & (BIT(31) | BIT(29))) != (BIT(31) | BIT(29)) || s->pll[1])
		return -EOPNOTSUPP;
	m = (con >> 16) & 0x3ff;
	p = (con >> 8) & 0x3f;
	shift = con & 7;
	/* FRD_4312_RPLL reference and VCO bounds, before any multiplication. */
	if (m < 8 || !p || shift > 6 ||
	    oscillator < 4000000UL * p || oscillator > 13000000UL * p)
		return -EINVAL;
	vco = div_u64((u64)oscillator * m, p);
	if (vco < 650000000 || vco > 3300000000ULL)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(s->qch); i++)
		if ((s->qch[i] & 7) != 2)
			return -EOPNOTSUPP;
	for (i = 0; i < ARRAY_SIZE(s->gate); i++)
		if (!shiba_hsi0_gate_on(s->gate[i]))
			return -EOPNOTSUPP;

	rates[SHIBA_HSI0_USB2_REF] = div_u64(vco >> shift, (s->div_usb & 63) + 1);
	rates[SHIBA_HSI0_USB2_LINK] = alt;
	rates[SHIBA_HSI0_EUSB_APB] = alt / ((s->div_eusb & 3) + 1);
	rates[SHIBA_HSI0_BUS] = alt;
	if (!rates[SHIBA_HSI0_USB2_REF] || !rates[SHIBA_HSI0_EUSB_APB])
		return -EINVAL;
	return 0;
}

#endif
