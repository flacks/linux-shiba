/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_MFD_S2MPG14_H
#define __LINUX_MFD_S2MPG14_H

#include <linux/array_size.h>
#include <linux/errno.h>
#include <linux/of.h>

/* Register subset for the initial ACPM regulator provider. */
#define S2MPG14_COMMON_CHIPID	0x0b
#define S2MPG14_PMIC_L4CTRL	0x2e
#define S2MPG14_PMIC_L8CTRL	0x32
#define S2MPG14_PMIC_L9CTRL	0x33
#define S2MPG14_PMIC_L19CTRL	0x3d
#define S2MPG14_PMIC_L25CTRL	0x43
#define S2MPG14_PMIC_LDO_CTRL1	0x44

enum s2mpg14_regulator_id {
	S2MPG14_LDO8M,
	S2MPG14_LDO9M,
	S2MPG14_LDO19M,
	S2MPG14_LDO4M,
	S2MPG14_LDO25M,
};

static inline int s2mpg14_regulator_id_from_node(const struct device_node *node, bool stock)
{
	static const struct {
		const char *name;
		const char *stock_name;
	} names[] = {
		[S2MPG14_LDO8M] = { "ldo8m", "LDO8M" },
		[S2MPG14_LDO9M] = { "ldo9m", "LDO9M" },
		[S2MPG14_LDO19M] = { "ldo19m", "LDO19M" },
		[S2MPG14_LDO4M] = { "ldo4m", "LDO4M" },
		[S2MPG14_LDO25M] = { "ldo25m", "LDO25M" },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(names); i++)
		if (of_node_name_eq(node, names[i].name) ||
		    (stock && of_node_name_eq(node, names[i].stock_name)))
			return i;

	return -EINVAL;
}

#endif
