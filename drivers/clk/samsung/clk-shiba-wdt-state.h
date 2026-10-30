/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef CLK_SHIBA_WDT_STATE_H
#define CLK_SHIBA_WDT_STATE_H

#include "clk-shiba-peric1-state.h"

#define SHIBA_WDT_SOURCE 0
#define SHIBA_WDT_BUS 1

/* Google soc/gs 057ab18a9cc0: CMU_TOP -> CMU_MISC -> WDT_CLUSTER0. */
struct shiba_wdt_clock_state {
	u32 pll[4][2];
	u32 top_mux;
	u32 top_div;
	u32 top_gate;
	u32 user[2];
	u32 div;
	u32 gate;
	u32 qch;
};

static inline int shiba_wdt_clock_rate(const struct shiba_wdt_clock_state *s,
				     unsigned int path, unsigned long oscillator,
				     unsigned long *result)
{
	static const unsigned int factors[] = { 4, 2, 2, 1 };
	u32 con, parent, m, p, shift;
	u64 rate, vco;

	if (path > SHIBA_WDT_BUS || oscillator != SHIBA_OSC_RATE)
		return -EINVAL;
	if (path == SHIBA_WDT_SOURCE) {
		/* OSCCLK id1 is fin_pll, not the MISC bus parent. */
		*result = oscillator;
		return 0;
	}
	if (!shiba_gate_available(s->gate) || (s->qch & 7) != 2)
		return -EOPNOTSUPP;
	if ((s->user[0] | s->div) & BIT(16))
		return -EAGAIN;
	rate = oscillator;
	if (s->user[0] & BIT(4)) {
		if ((s->top_mux | s->top_div) & BIT(16))
			return -EAGAIN;
		if (!shiba_gate_available(s->top_gate))
			return -EOPNOTSUPP;
		parent = s->top_mux & 3;
		con = s->pll[parent][0];
		if ((con & (BIT(31) | BIT(29))) != (BIT(31) | BIT(29)) ||
		    s->pll[parent][1])
			return -EOPNOTSUPP;
		m = (con >> 16) & 0x3ff;
		p = (con >> 8) & 0x3f;
		shift = con & 7;
		if (m < 8 || !p || shift > 6 ||
		    oscillator < 4000000UL * p || oscillator > 13000000UL * p)
			return -EINVAL;
		vco = div_u64((u64)oscillator * m, p);
		if (vco < 650000000 || vco > 3300000000ULL)
			return -EINVAL;
		rate = div_u64(vco >> shift, factors[parent]);
		rate = div_u64(rate, (s->top_div & 15) + 1);
	}
	/* DIV_CLK_MISC_NOCP is a 3-bit divider, downstream of the user mux. */
	*result = div_u64(rate, (s->div & 7) + 1);
	return 0;
}

#endif
