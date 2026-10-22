/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef CLK_SHIBA_PERIC1_STATE_H
#define CLK_SHIBA_PERIC1_STATE_H

#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/math64.h>
#include <linux/types.h>

#define SHIBA_OSC_RATE	24576000UL
#define SHIBA_IPCLK	0
#define SHIBA_PCLK	1

/* IP, then NOC; PLL order is SHARED0, SHARED2, SHARED3, SPARE. */
struct shiba_peric1_state {
	u32 pll[4][2];
	u32 mux[2];
	u32 div[2];
	u32 gate[2];
	u32 user[2][2];
	u32 usi_div;
	u32 usi_gate[3];
	u32 qch;
};

/* Accept only the firmware-owned, software-requested state seen in probe08. */
static inline bool shiba_gate_available(u32 value)
{
	return (value & (BIT(28) | BIT(21) | BIT(20))) == BIT(21);
}

static inline int shiba_peric1_rate(const struct shiba_peric1_state *s,
				   unsigned int path, unsigned long oscillator,
				   unsigned long *result)
{
	static const unsigned int factors[] = { 4, 2, 2, 1 };
	u32 parent, con, m, p, shift;
	u64 rate, vco;

	if (path > SHIBA_PCLK || oscillator != SHIBA_OSC_RATE)
		return -EINVAL;
	if ((s->qch & 7) != 2 || !shiba_gate_available(s->usi_gate[path]) ||
	    !shiba_gate_available(s->usi_gate[2]))
		return -EOPNOTSUPP;
	if (s->user[path][0] & BIT(16))
		return -EAGAIN;
	rate = oscillator;
	if (s->user[path][0] & BIT(4)) {
		if ((s->mux[path] | s->div[path]) & BIT(16))
			return -EAGAIN;
		if (!shiba_gate_available(s->gate[path]))
			return -EOPNOTSUPP;
		parent = s->mux[path] & 3;
		con = s->pll[parent][0];
		if ((con & (BIT(31) | BIT(29))) != (BIT(31) | BIT(29)) ||
		    s->pll[parent][1])
			return -EOPNOTSUPP;
		m = (con >> 16) & 0x3ff;
		p = (con >> 8) & 0x3f;
		shift = con & 7;
		/* FRD_4312_RPLL: integer M/P/S; qualify its reference/VCO range. */
		if (m < 8 || !p || shift > 6 ||
		    oscillator < 4000000UL * p || oscillator > 13000000UL * p)
			return -EINVAL;
		vco = div_u64((u64)oscillator * m, p);
		if (vco < 650000000 || vco > 3300000000ULL)
			return -EINVAL;
		rate = div_u64(vco >> shift, factors[parent]);
		rate = div_u64(rate, (s->div[path] & 15) + 1);
	}
	if (path == SHIBA_IPCLK) {
		if (s->usi_div & BIT(16))
			return -EAGAIN;
		rate = div_u64(rate, (s->usi_div & 15) + 1);
	}
	*result = rate;
	return 0;
}

#endif
