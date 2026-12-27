/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Shiba one-lane Broadcom PHY test, included only in the USB test kernel.
 * Channel 1 tables and sequencing adapted from pcie-exynos-zuma-rc-cal.c
 * (Google gs 057ab18a9cc0), Copyright (C) 2021 Samsung Electronics Co., Ltd.
 */
#ifndef _SHIBA_WLAN_PMA_H
#define _SHIBA_WLAN_PMA_H

struct shiba_pma_word {
	u32 offset;
	u32 value;
};

/* Preserve the repeated writes to 0x514, 0x688 and 0x644 in this order. */
static const struct shiba_pma_word shiba_pma_config[] = {
	{ 0x0000, 0x88 }, { 0x001c, 0x66 }, { 0x01f4, 0x00 }, { 0x0514, 0x59 },
	{ 0x051c, 0x11 }, { 0x062c, 0x0e }, { 0x0644, 0x22 }, { 0x0688, 0x03 },
	{ 0x06d4, 0x28 }, { 0x0788, 0x64 }, { 0x078c, 0x64 }, { 0x0790, 0x50 },
	{ 0x0794, 0x50 }, { 0x0944, 0x05 }, { 0x0948, 0x05 }, { 0x094c, 0x05 },
	{ 0x0950, 0x05 }, { 0x0590, 0x02 }, { 0x07f8, 0xb0 }, { 0x0730, 0x08 },
	{ 0x0344, 0xc0 }, { 0x0040, 0x04 }, { 0x0204, 0x03 }, { 0x02d4, 0x1f },
	{ 0x0358, 0x10 }, { 0x0018, 0x01 }, { 0x0514, 0x5b }, { 0x0608, 0x0c },
	{ 0x060c, 0x0f }, { 0x0610, 0x0f }, { 0x0614, 0x0f }, { 0x0618, 0x0f },
	{ 0x0510, 0x80 }, { 0x0688, 0x03 }, { 0x0644, 0x23 }, { 0x0624, 0x11 },
	{ 0x0630, 0x0f }, { 0x06d0, 0x53 }, { 0x1140, 0x04 }, { 0x1144, 0x04 },
	{ 0x1148, 0x04 }, { 0x114c, 0x02 }, { 0x1150, 0x00 }, { 0x1154, 0x00 },
	{ 0x1158, 0x00 }, { 0x115c, 0x00 }, { 0x12cc, 0x1c }, { 0x12dc, 0x6c },
	{ 0x130c, 0x29 }, { 0x13b4, 0x2f }, { 0x1a64, 0x05 }, { 0x1a68, 0x05 },
	{ 0x1a84, 0x05 }, { 0x1a88, 0x05 }, { 0x1a98, 0x00 }, { 0x1a9c, 0x00 },
	{ 0x1aa8, 0x07 }, { 0x1ab8, 0x00 }, { 0x1abc, 0x00 }, { 0x1af8, 0x90 },
	{ 0x1b34, 0x03 }, { 0x1bb0, 0x03 }, { 0x1bb4, 0x03 }, { 0x1bc0, 0x06 },
	{ 0x1bc4, 0x06 }, { 0x1be8, 0x01 }, { 0x1bf8, 0x04 }, { 0x1c98, 0x00 },
	{ 0x1ca4, 0x81 }, { 0x1b20, 0x02 }, { 0x1340, 0x23 }, { 0x002c, 0x3c },
};

static const struct shiba_pma_word shiba_pcs_config[] = {
	{ 0x0190, 0x100b0604 }, { 0x0154, 0x700d5 },
	{ 0x0100, 0x16400000 }, { 0x0104, 0x8600000 },
	{ 0x0114, 0x18500000 }, { 0x0124, 0x60700000 },
	{ 0x0174, 0x07 }, { 0x0178, 0x100 },
	{ 0x017c, 0x700 }, { 0x0110, 0x1600202 },
};

static void shiba_pma_program(void __iomem *base, const struct shiba_pma_word *words,
			      unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++)
		writel(words[i].value, base + words[i].offset);
}

/* Only access the three PMA reset outputs by writing them. */
static void shiba_pma_reset(void __iomem *elbi, u32 value, bool release)
{
	writel(value, elbi + 0x1404);
	if (release)
		udelay(10);
	writel(value, elbi + 0x1408);
	writel(value, elbi + 0x1400);
}

static int shiba_pma_wait(const struct shiba_phy_io *regs, u32 offset, u32 mask, u32 *out,
			  bool *poll_timeout)
{
	u32 status;
	int ret;

	ret = shiba_phy_active(regs);
	if (ret)
		return ret;
	usleep_range(10, 20);
	ret = readl_poll_timeout(regs->phy + offset, status,
				 status == ~0U || (status & mask), 10, 100000);
	*poll_timeout = ret == -ETIMEDOUT;
	if (status == ~0U)
		return -EIO;
	*out = status & mask;
	return ret;
}

/* Finish the fixed programming sequence and release reset even on a bad RMW. */
static int shiba_pma_calibrate(const struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t)
{
	u32 val;
	int ret;

	shiba_pma_reset(regs->elbi, 1, false);
	shiba_pma_reset(regs->elbi, 0, false);
	writel(1, regs->elbi + SHIBA_SLV_PEND_SEL_NAK);
	shiba_pma_program(regs->phy, shiba_pma_config, ARRAY_SIZE(shiba_pma_config));
	val = readl(regs->phy + 0x1350);
	if (val != ~0U)
		writel(val | BIT(0), regs->phy + 0x1350);
	shiba_pma_program(regs->pcs, shiba_pcs_config, ARRAY_SIZE(shiba_pcs_config));
	shiba_pma_reset(regs->elbi, 1, true);
	if (val == ~0U || readl(regs->elbi + SHIBA_SLV_PEND_SEL_NAK) != 1)
		return -EIO;

	ret = shiba_pma_wait(regs, SHIBA_PHY_PLL_STATUS, BIT(0), &t->pll, &t->poll_timeout);
	if (!ret)
		ret = shiba_pma_wait(regs, 0x15c0, BIT(4), &t->cdr, &t->poll_timeout);
	if (!ret)
		ret = shiba_pma_wait(regs, 0x140c, BIT(7), &t->offset_done, &t->poll_timeout);
	if (!ret)
		ret = shiba_pma_wait(regs, SHIBA_PHY_PLL_STATUS, BIT(0), &t->pll, &t->poll_timeout);
	return ret;
}

/* Measured on Shiba before reset, after reset and after calibration. */
#define SHIBA_L2_BASE	0x0c00U
#define SHIBA_L2_GATE	(BIT(9) | BIT(8))

static bool shiba_pma_baseline(const struct shiba_pma_settings *s)
{
	return s->l2_gate == SHIBA_L2_BASE && !s->dbi_exit;
}

static int shiba_pma_setting_check(const struct shiba_phy_io *regs, bool l2)
{
	struct shiba_pll_sample s;
	int ret;

	ret = shiba_phy_active(regs);
	if (ret)
		return ret;
	ret = shiba_pll_read(regs->soc, regs->udbg, &s);
	if (ret)
		return ret;
	if (s.control != (SHIBA_PLL_CTRL_GATED | SHIBA_PLL_INIT) ||
	    !(s.status & SHIBA_PLL_LOCK) || s.level != SHIBA_LEVEL_ON ||
	    s.source != (l2 ? SHIBA_SOURCE_PLL : SHIBA_SOURCE_TCXO) ||
	    readl(regs->phy + SHIBA_PHY_INPUT) != (l2 ? SHIBA_INPUT_OPEN : SHIBA_INPUT_CLOSED) ||
	    readl(regs->elbi + SHIBA_SLV_PEND_SEL_NAK) != 1)
		return -EBUSY;
	return 0;
}

/* Even a failed pair needs cleanup. Never overwrite an unexpected live word. */
static int shiba_pma_revert(const struct shiba_phy_io *regs, void __iomem *reg,
			    u32 target, u32 before)
{
	int i;

	for (i = 0; i < 2; i++) {
		if (shiba_phy_active(regs) || readl(reg) != target)
			continue;
		writel(before, reg);
		if (!shiba_phy_active(regs) && readl(reg) == before)
			return i ? -EAGAIN : 0;
	}
	return -EIO;
}

/* One setting per boot. Test ELBI only after restoring TCXO and closing 032c. */
static int shiba_pma_setting_cycle(const struct shiba_phy_io *regs,
				   struct shiba_phy_pll_trace *t, bool l2)
{
	void __iomem *reg = l2 ? regs->udbg + 0x10 : regs->elbi + 0x1078;
	u32 before = l2 ? SHIBA_L2_BASE : 0;
	u32 target = l2 ? before | SHIBA_L2_GATE : 1;
	struct shiba_pma_settings s;
	int ret, restore;

	if (!shiba_pma_baseline(&t->before_reset) || !shiba_pma_baseline(&t->before_cal) ||
	    !shiba_pma_baseline(&t->after_cal))
		return -EBUSY;
	ret = shiba_pma_settings_pair(regs, &s);
	if (ret)
		return ret;
	if (!shiba_pma_baseline(&s))
		return -EBUSY;
	ret = shiba_pma_setting_check(regs, l2);
	if (ret)
		return ret;
	if (shiba_phy_active(regs) || readl(reg) != before)
		return -EIO;

	writel(target, reg);
	ret = shiba_pma_settings_pair(regs, &t->changed);
	if (!ret && (t->changed.l2_gate != (l2 ? target : SHIBA_L2_BASE) ||
		     t->changed.dbi_exit != (l2 ? 0 : target)))
		ret = -EIO;
	if (!ret)
		ret = shiba_pma_setting_check(regs, l2);

	restore = shiba_pma_revert(regs, reg, target, before);
	if (restore) {
		pr_err("PMA %s restore error=%d\n", l2 ? "c710" : "1078", restore);
		return restore;
	}
	restore = shiba_pma_settings_pair(regs, &t->reverted);
	if (restore)
		return restore;
	if (!shiba_pma_baseline(&t->reverted))
		return -EIO;
	return ret ?: shiba_pma_setting_check(regs, l2);
}

#define SHIBA_L2_HELD	(SHIBA_L2_BASE | SHIBA_L2_GATE)

static int shiba_hold_check(const struct shiba_phy_io *regs, bool open,
			    u32 gate, u32 exit, struct shiba_pma_settings *s)
{
	int ret = shiba_pma_settings_pair(regs, s);

	if (ret)
		return ret;
	if (s->l2_gate != gate || s->dbi_exit != exit)
		return -EIO;
	return shiba_pma_setting_check(regs, open);
}

/* Only the L2 change spans the source switch and PHY input closure. */
static int shiba_hold_apply(const struct shiba_phy_io *regs, bool l2, bool *pending,
			    struct shiba_pma_settings *s)
{
	void __iomem *reg = l2 ? regs->udbg + 0x10 : regs->elbi + 0x1078;
	int ret;

	ret = shiba_hold_check(regs, l2, l2 ? SHIBA_L2_BASE : SHIBA_L2_HELD, 0, s);
	if (ret)
		return ret;
	if (shiba_phy_active(regs) || readl(reg) != (l2 ? SHIBA_L2_BASE : 0))
		return -EIO;
	*pending = true;
	writel(l2 ? SHIBA_L2_HELD : 1, reg);
	return shiba_hold_check(regs, l2, SHIBA_L2_HELD, l2 ? 0 : 1, s);
}

/* A partial latch is a failed trial even if we recover the original word. */
static int shiba_hold_release(const struct shiba_phy_io *regs)
{
	void __iomem *reg = regs->udbg + 0x10;
	u32 live;
	int i;

	for (i = 0; i < 2; i++) {
		if (shiba_phy_active(regs))
			continue;
		live = readl(reg);
		if (live == ~0U)
			continue;
		if ((live & ~SHIBA_L2_GATE) != SHIBA_L2_BASE || live == SHIBA_L2_BASE)
			break;
		writel(SHIBA_L2_BASE, reg);
		if (!shiba_phy_active(regs) && readl(reg) == SHIBA_L2_BASE)
			return i || live != SHIBA_L2_HELD ? -EAGAIN : 0;
	}
	return -EIO;
}

static int shiba_pma_state(const struct shiba_phy_io *regs, bool down, bool calibrated)
{
	struct shiba_phy_state s;
	int i, ret;

	for (i = 0; i < 2; i++) {
		ret = shiba_phy_active(regs);
		if (ret)
			return ret;
		ret = shiba_phy_read_state(regs->phy, &s);
		if (ret) {
			pr_err("PMA down=%u sample=%d unreadable\n", down, i);
			return ret;
		}
		if (s.reg_000c != (down ? 0xa : 0) || s.reg_0204 != (calibrated ? 3 : 0) ||
		    s.reg_0208 != (down ? 0xff : 0) || s.reg_0580 != (down ? 0xa : 2) ||
		    s.pll_status != (down ? 0 : shiba_precal_pll(regs))) {
			pr_err("PMA down=%u sample=%d 000c=%x 0204=%x 0208=%x 0580=%x 0a80=%x\n",
			       down, i, s.reg_000c, s.reg_0204, s.reg_0208, s.reg_0580,
			       s.pll_status);
			return -EIO;
		}
	}
	return 0;
}

/* Power down the lane, common logic, bias and internal PLL before stopping UDBG. */
static int shiba_pma_power_down(const struct shiba_phy_io *regs)
{
	void __iomem *phy = regs->phy;
	u32 val = readl(phy + 0x204);

	if (val != ~0U)
		writel(val & ~0xc, phy + 0x204);
	writel(0x2a, phy + 0x1044);
	writel(0xaa, phy + 0x1048);
	writel(0xa8, phy + 0x104c);
	writel(0x80, phy + 0x1050);
	writel(0x0a, phy + 0x185c);
	udelay(1);
	writel(0xff, phy + 0x208);
	udelay(1);
	writel(0x0a, phy + 0x580);
	writel(0xaa, phy + 0x928);
	writel(0x0a, phy + 0x00c);
	usleep_range(50, 100);
	return val == ~0U ? -EIO : 0;
}

/* Reverse only our own change. Treat a retry as a failed experiment. */
static int shiba_pma_restore_nak(const struct shiba_phy_io *regs)
{
	int i;

	for (i = 0; i < 2; i++) {
		if (!shiba_phy_accessible(regs))
			continue;
		if (readl(regs->elbi + SHIBA_SLV_PEND_SEL_NAK) != 1)
			continue;
		writel(0, regs->elbi + SHIBA_SLV_PEND_SEL_NAK);
		if (!readl(regs->elbi + SHIBA_SLV_PEND_SEL_NAK))
			return i ? -EAGAIN : 0;
	}
	return -EIO;
}

/* Observed at the stock channel 1 gate read after initial power-down. */
#define SHIBA_PMA_DOWN_BYPASS	0xc1

/*
 * After power-down, two matching gated snapshots qualify a
 * single level restore. The initial PLL idle check required a zero
 * level. Do not touch PHY, PCS or ELBI, even after a successful restore.
 */
static bool shiba_pma_restore_level(const struct shiba_phy_io *regs,
				    struct shiba_pll_sample *restored)
{
	struct shiba_pll_sample s;
	u32 target = SHIBA_LEVEL_OSC;
	const char *step;
	unsigned int pmu;
	int i, ret;

	for (i = 0; i < 4; i++) {
		if (i & 1)
			usleep_range(10, 20);
		step = "pmu";
		pmu = 0;
		s = (struct shiba_pll_sample){};
		ret = regmap_read(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &pmu);
		if (ret || pmu != (SHIBA_PMA_DOWN_BYPASS | regs->retained))
			goto stop;
		step = "perst";
		ret = shiba_wlan_low(regs->perst, GPIO_LINE_DIRECTION_OUT);
		if (ret)
			goto stop;
		step = "enable";
		ret = shiba_phy_enable(regs);
		if (ret)
			goto stop;
		step = "gate";
		s.control = readl(regs->udbg);
		if (s.control != SHIBA_PLL_CTRL_GATED)
			goto stop;
		step = "status";
		s.status = readl(regs->udbg + 0x34);
		if (s.status)
			goto stop;
		step = "level";
		s.level = readl(regs->soc);
		if (s.level != target)
			goto stop;
		step = "source";
		s.source = readl(regs->soc + 4);
		if (s.source != SHIBA_SOURCE_TCXO)
			goto stop;

		if (i == 1) {
			/* Undo only the bits set by our level startup write. */
			target = s.level & ~SHIBA_LEVEL_ON;
			writel(target, regs->soc);
		}
	}
	*restored = s;
	return true;

stop:
	pr_err("PMA after clear stopped target=%08x sample=%d step=%s error=%d pmu=%08x gate=%08x status=%08x level=%08x source=%08x\n",
	       target, i % 2 + 1, step, ret, pmu, s.control, s.status, s.level, s.source);
	return false;
}

/* Flush the request clear and allow the stock 10 us delay before sampling. */
static bool shiba_pma_clear_request(const struct shiba_phy_io *regs,
				    struct shiba_pll_sample *restored)
{
	void __iomem *udbg = regs->udbg;
	u32 control = readl(udbg);
	u32 after;

	if (control != (SHIBA_PLL_CTRL_GATED | SHIBA_PLL_INIT)) {
		pr_err("PMA shutdown UDBG c700=%08x clear skipped\n", control);
		return false;
	}
	writel(control & ~SHIBA_PLL_INIT, udbg);
	after = readl(udbg);
	udelay(10);
	if (after == SHIBA_PLL_CTRL_GATED && shiba_pma_restore_level(regs, restored))
		return true;
	pr_err("PMA shutdown UDBG c700=%08x/%08x %s\n", control, after,
	       after == SHIBA_PLL_CTRL_GATED ? "cleared" : "unconfirmed");
	return false;
}

static int shiba_pma_check_access(const struct shiba_phy_io *regs,
				  struct shiba_phy_pll_trace *t, bool clear_request)
{
	unsigned int first = ~0U, last = ~0U;
	int ret, retry;

	ret = regmap_read(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &first);
	if (!regs->retain_test && !ret && first == SHIBA_PHY_ACTIVE)
		return 0;

	/* A completed power-down can change status without a software PMU write. */
	usleep_range(1000, 1500);
	retry = regmap_read(regs->map, ZUMA_PHY_CTRL_PCIE_GEN3A_1, &last);
	if (clear_request && !ret && !retry && first == (SHIBA_PMA_DOWN_BYPASS | regs->retained) &&
	    last == first && !shiba_wlan_low(regs->perst, GPIO_LINE_DIRECTION_OUT) &&
	    !shiba_phy_enable(regs) &&
	    shiba_pma_clear_request(regs, &t->down_clocks)) {
		/* Keep the access guard even after a successful clock restore. */
		t->down_clocks_restored = true;
		return -EHOSTDOWN;
	}

	pr_err("PMA shutdown PMU=%08x/%08x errors=%d/%d\n", first, last, ret, retry);
	if (regs->retain_test || retry || last != SHIBA_PHY_ACTIVE)
		return -EHOSTDOWN;
	return -EAGAIN;
}

/*
 * The input is closed and TCXO selected. The caller handles normal PLL
 * shutdown when the PHY stays accessible, including on calibration timeout.
 */
static int shiba_pma_shutdown(const struct shiba_phy_io *regs, struct shiba_phy_pll_trace *t,
			      bool clear_request)
{
	u32 level, gate, source;
	int access, ret = 0;

	/* Return the controller to its inherited state before access may change. */
	if (regs->pcs && shiba_pma_restore_nak(regs))
		ret = -EIO;
	if (shiba_level_shutdown(regs, &level))
		ret = -EIO;
	if (!shiba_phy_accessible(regs)) {
		if (!shiba_phy_accessible(regs))
			return -EIO;
		ret = -EAGAIN;
	}
	level = readl(regs->soc);
	if (level != SHIBA_LEVEL_OSC) {
		ret = -EIO;
		level = readl(regs->soc);
	}
	t->oscillator = level == SHIBA_LEVEL_OSC;
	if (!t->oscillator) {
		pr_err("PMA shutdown skipped with level=%08x\n", level);
		return -EIO;
	}
	if (shiba_pma_power_down(regs))
		ret = -EIO;
	access = shiba_pma_check_access(regs, t, clear_request && !ret);
	if (access == -EHOSTDOWN)
		return access;
	if (access)
		ret = access;
	if (shiba_reset_check(regs)) {
		pr_err("PMA controller recheck failed\n");
		ret = -EIO;
	}
	if (shiba_pma_state(regs, true, !!regs->pcs))
		ret = -EIO;
	if (!shiba_phy_accessible(regs))
		return -EIO;
	gate = readl(regs->phy + SHIBA_PHY_INPUT);
	source = readl(regs->soc + 4);
	if (gate != SHIBA_INPUT_CLOSED || source != SHIBA_SOURCE_TCXO) {
		pr_err("PMA shutdown input=%08x source=%08x\n", gate, source);
		ret = -EIO;
	}
	return ret;
}

#endif
