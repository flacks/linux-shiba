// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only, time-limited model of the Shiba firmware APM boot handoff.
 * Nominal input/layout: Google soc/gs 057ab18a9cc0e318538b419eafc565a7fbe1d320.
 * No physical clock/domain hold, firmware fence or permanent access contract.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/irqflags.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>
#include <linux/soc/samsung/shiba-boot-wdt.h>

#define SHIBA_APM_BOOT_RATE 400000000UL
#define SHIBA_APM_BOOT_WINDOW ((u64)CONFIG_SHIBA_APM_BOOT_CLOCK_WINDOW_MS * NSEC_PER_MSEC)
#define SHIBA_APM_BOOT_GATE_MASK (BIT(20) | BIT(21) | BIT(28))

static const u32 shiba_apm_boot_offsets[] = {
	0x0800, 0x1000, 0x1004, 0x1808, 0x20d4, 0x211c, 0x30c8,
};

struct shiba_apm_boot {
	void __iomem *base;
	const struct clk_hw *parent;
	struct clk_hw hw;
	u64 expires_ns;
	bool ready;
	bool failed;
	u32 fault;
	u32 frozen[ARRAY_SIZE(shiba_apm_boot_offsets)];
};

static int shiba_apm_boot_read(struct shiba_apm_boot *cmu, u32 *state)
{
	unsigned long flags;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(shiba_apm_boot_offsets); i++) {
		/* Exclude ordinary IRQ/preemption delay between check and read. */
		u64 deadline, now;

		local_irq_save(flags);
		now = ktime_get_boottime_ns();
		if (now >= cmu->expires_ns) {
			local_irq_restore(flags);
			return -ETIME;
		}
		deadline = shiba_boot_wdt_deadline_ns();
		if (!deadline) {
			local_irq_restore(flags);
			return -EHOSTDOWN;
		}
		if (deadline <= 5ULL * NSEC_PER_SEC ||
		    now >= deadline - 5ULL * NSEC_PER_SEC) {
			local_irq_restore(flags);
			return -ETIME;
		}
		state[i] = readl(cmu->base + shiba_apm_boot_offsets[i]);
		local_irq_restore(flags);
	}
	return ktime_get_boottime_ns() >= cmu->expires_ns ? -ETIME : 0;
}

static int shiba_apm_boot_sample(struct shiba_apm_boot *cmu, u32 *state)
{
	u32 before[ARRAY_SIZE(shiba_apm_boot_offsets)];
	int ret;

	ret = shiba_apm_boot_read(cmu, before);
	if (ret)
		return ret;
	ret = shiba_apm_boot_read(cmu, state);
	if (ret)
		return ret;
	return memcmp(before, state, sizeof(before)) ? -EAGAIN : 0;
}

static int shiba_apm_boot_supported(const u32 *state)
{
	unsigned int i;

	if ((state[0] & (BIT(28) | BIT(29))) != (BIT(28) | BIT(29)) ||
	    state[1] != 1 || state[2] || state[3] || state[6] != 2)
		return -EINVAL;
	for (i = 4; i <= 5; i++)
		if ((state[i] & SHIBA_APM_BOOT_GATE_MASK) != BIT(21))
			return -EINVAL;
	return 0;
}

static int shiba_apm_boot_check(struct shiba_apm_boot *cmu)
{
	u32 state[ARRAY_SIZE(shiba_apm_boot_offsets)];
	int ret;

	if (!READ_ONCE(cmu->ready))
		return -ENODEV;
	if (READ_ONCE(cmu->failed))
		return -EUCLEAN;
	ret = shiba_apm_boot_sample(cmu, state);
	if (!ret && memcmp(state, cmu->frozen, sizeof(state)))
		ret = -EUCLEAN;
	if (ret) {
		WRITE_ONCE(cmu->fault, -ret);
		WRITE_ONCE(cmu->failed, true);
	}
	return ret;
}

static int shiba_apm_boot_prepare(struct clk_hw *hw)
{
	return shiba_apm_boot_check(container_of(hw, struct shiba_apm_boot, hw));
}

static int shiba_apm_boot_is_enabled(struct clk_hw *hw)
{
	return !shiba_apm_boot_prepare(hw);
}

static unsigned long shiba_apm_boot_recalc(struct clk_hw *hw,
					   unsigned long parent_rate)
{
	struct shiba_apm_boot *cmu = container_of(hw, struct shiba_apm_boot, hw);

	if (parent_rate != SHIBA_APM_BOOT_RATE) {
		WRITE_ONCE(cmu->fault, EUCLEAN);
		WRITE_ONCE(cmu->failed, true);
		return 0;
	}
	return shiba_apm_boot_check(cmu) ? 0 : parent_rate;
}

#ifdef CONFIG_DEBUG_FS
static void shiba_apm_boot_debug_init(struct clk_hw *hw, struct dentry *dentry)
{
	struct shiba_apm_boot *cmu = container_of(hw, struct shiba_apm_boot, hw);

	debugfs_create_u32("boot_fault", 0400, dentry, &cmu->fault);
	debugfs_create_u64("boot_expiry_ns", 0400, dentry, &cmu->expires_ns);
}
#endif

static const struct clk_ops shiba_apm_boot_ops = {
#ifdef CONFIG_DEBUG_FS
	.debug_init = shiba_apm_boot_debug_init,
#endif
	.prepare = shiba_apm_boot_prepare,
	.enable = shiba_apm_boot_prepare,
	.is_enabled = shiba_apm_boot_is_enabled,
	.recalc_rate = shiba_apm_boot_recalc,
};

static int shiba_apm_boot_probe(struct platform_device *pdev)
{
	static const char * const rejected[] = {
		"clocks", "clock-names", "power-domains", "power-domain-names",
		"assigned-clocks", "assigned-clock-parents", "assigned-clock-rates",
		"resets", "reset-names",
	};
	struct device *dev = &pdev->dev;
	struct shiba_apm_boot *cmu;
	struct resource *res;
	struct clk_hw *parent;
	struct clk *test_clock;
	unsigned long rate;
	struct clk_init_data init = {};
	const char *name;
	u64 deadline, now;
	u32 cells;
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("google,ZUMA SHIBA"))
		return -ENODEV;
	if (!dev->of_node || dev->pm_domain ||
	    of_property_read_u32(dev->of_node, "#clock-cells", &cells) || cells)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(rejected); i++)
		if (of_property_present(dev->of_node, rejected[i]))
			return -EINVAL;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x15400000 || resource_size(res) != 0x8000 ||
	    platform_get_resource(pdev, IORESOURCE_MEM, 1))
		return -EINVAL;
	deadline = shiba_boot_wdt_deadline_ns();
	now = ktime_get_boottime_ns();
	if (deadline <= 5ULL * NSEC_PER_SEC ||
	    now >= deadline - 5ULL * NSEC_PER_SEC)
		return -EPROBE_DEFER;
	cmu = devm_kzalloc(dev, sizeof(*cmu), GFP_KERNEL);
	if (!cmu)
		return -ENOMEM;
	cmu->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cmu->base))
		return PTR_ERR(cmu->base);
	cmu->expires_ns = min(ktime_get_boottime_ns() + SHIBA_APM_BOOT_WINDOW,
			      deadline - 5ULL * NSEC_PER_SEC);
	ret = shiba_apm_boot_sample(cmu, cmu->frozen);
	if (ret)
		return ret;
	ret = shiba_apm_boot_supported(cmu->frozen);
	if (ret)
		return ret;
	name = devm_kasprintf(dev, GFP_KERNEL, "%s-nominal-input", dev_name(dev));
	if (!name)
		return -ENOMEM;
	parent = devm_clk_hw_register_fixed_rate(dev, name, NULL, 0,
						 SHIBA_APM_BOOT_RATE);
	if (IS_ERR(parent))
		return PTR_ERR(parent);
	cmu->parent = parent;
	init.name = devm_kasprintf(dev, GFP_KERNEL, "%s-boot-pclk", dev_name(dev));
	if (!init.name)
		return -ENOMEM;
	init.ops = &shiba_apm_boot_ops;
	init.parent_hws = &cmu->parent;
	init.num_parents = 1;
	init.flags = CLK_GET_RATE_NOCACHE | CLK_IGNORE_UNUSED;
	cmu->hw.init = &init;
	/* CCF registration can call recalc_rate. Frozen state must be ready. */
	WRITE_ONCE(cmu->ready, true);
	ret = devm_clk_hw_register(dev, &cmu->hw);
	if (ret)
		return ret;
	test_clock = clk_hw_get_clk(&cmu->hw, NULL);
	if (IS_ERR(test_clock))
		return PTR_ERR(test_clock);
	ret = clk_prepare_enable(test_clock);
	if (!ret) {
		rate = clk_get_rate(test_clock);
		clk_disable_unprepare(test_clock);
		if (rate != SHIBA_APM_BOOT_RATE)
			ret = -EUCLEAN;
	}
	clk_put(test_clock);
	if (ret)
		return ret;
	ret = shiba_apm_boot_prepare(&cmu->hw);
	if (ret)
		return ret;
	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &cmu->hw);
	if (!ret)
		dev_info(dev, "CCF test accepted nominal_hz=%lu expiry_ns=%llu window_ms=%u\n",
			 SHIBA_APM_BOOT_RATE, cmu->expires_ns,
			 CONFIG_SHIBA_APM_BOOT_CLOCK_WINDOW_MS);
	return ret;
}

static const struct of_device_id shiba_apm_boot_match[] = {
	{ .compatible = "google,shiba-apm-boot-clock" },
	{ }
};
MODULE_DEVICE_TABLE(of, shiba_apm_boot_match);

static struct platform_driver shiba_apm_boot_driver = {
	.probe = shiba_apm_boot_probe,
	.driver = {
		.name = "shiba-apm-boot-clock",
		.of_match_table = shiba_apm_boot_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(shiba_apm_boot_driver);

MODULE_DESCRIPTION("Shiba read-only nominal APM clock for bounded boot debugging");
MODULE_LICENSE("GPL");
