// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * CHUB power/reset sequences for Exynos W920 (s5e5515)
 *
 * Replaces Samsung's cal-if/pmucal layer for the CHUB block. The register
 * sequences are those of drivers/soc/samsung/cal-if/s5e5515/pmucal/
 * pmucal_chub_s5e5515.h of the Galaxy Watch kernel; they are plain PMU
 * register writes and polls, done here through the PMU syscon.
 *
 * Copyright (c) 2020 Samsung Electronics Co., Ltd.
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "chub_compat.h"

enum pmucal_op { PMU_WRITE, PMU_WAIT };

struct pmucal_step {
	enum pmucal_op op;
	const char *name;
	u32 offset;
	u32 mask;
	u32 value;
};

#define W(n, o, m, v)	{ PMU_WRITE, n, o, m, v }
#define P(n, o, m, v)	{ PMU_WAIT, n, o, m, v }

/* offsets inside the PMU (0x12860000) */
static const struct pmucal_step chub_blk_on[] = {
	W("CHUB_OUT",		0x2120, BIT(3), 0),
	W("CHUB_OUT",		0x2120, BIT(4), 0),
	W("CHUB_OUT",		0x2120, BIT(5), BIT(5)),
	W("CHUB_OUT",		0x2120, BIT(7), BIT(7)),
	W("CHUB_OUT",		0x2120, BIT(10), BIT(10)),
	P("CHUB_IN",		0x2124, BIT(2), BIT(2)),
	W("CHUB_OUT",		0x2120, BIT(10), 0),
	W("CHUB_OUT",		0x2120, BIT(6), BIT(6)),
	W("CRTC_CONTROL",	0x073c, BIT(0), BIT(0)),
	W("CHUB_STATUS",	0x2104, BIT(0), BIT(0)),
};

static const struct pmucal_step chub_reset_release_config[] = {
	W("CHUB_CONFIGURATION",	0x2100, BIT(0), BIT(0)),
	P("CHUB_STATUS",	0x2104, BIT(0), BIT(0)),
	W("CHUB_OPTION",	0x210c, BIT(2), 0),
};

static const struct pmucal_step chub_reset_assert[] = {
	W("CHUB_OPTION",	0x210c, BIT(2), BIT(2)),
	W("CHUB_CONFIGURATION",	0x2100, BIT(0), 0),
	P("CHUB_STATUS",	0x2104, BIT(0), 0),
};

static const struct pmucal_step chub_reset_release[] = {
	W("CHUB_CPU_CONFIGURATION", 0x3300, BIT(0), BIT(0)),
	P("CHUB_CPU_STATUS",	0x3304, BIT(0), BIT(0)),
};

static struct regmap *pmu;
static struct device *pmu_dev;

static int pmucal_run(const char *what, const struct pmucal_step *s, int n)
{
	unsigned int val;
	int i, ret;

	if (!pmu)
		return -ENODEV;

	for (i = 0; i < n; i++, s++) {
		if (s->op == PMU_WRITE) {
			ret = regmap_update_bits(pmu, s->offset, s->mask, s->value);
			if (ret)
				goto fail;
			continue;
		}

		ret = regmap_read_poll_timeout(pmu, s->offset, val,
					       (val & s->mask) == s->value,
					       10, 100000);
		if (ret)
			goto fail;
	}

	dev_dbg(pmu_dev, "%s done\n", what);
	return 0;

fail:
	regmap_read(pmu, s->offset, &val);
	dev_err(pmu_dev, "%s: step %d (%s @%#x = %#x, want %#x/%#x) failed: %d\n",
		what, i, s->name, s->offset, val, s->value, s->mask, ret);
	return ret;
}

int chub_pmucal_init(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;

	pmu = syscon_regmap_lookup_by_phandle(np, "samsung,syscon-phandle");
	if (IS_ERR(pmu)) {
		int ret = PTR_ERR(pmu);

		pmu = NULL;
		return dev_err_probe(&pdev->dev, ret, "no PMU syscon\n");
	}
	pmu_dev = &pdev->dev;

	return 0;
}

int cal_chub_on(void)
{
	return pmucal_run("chub on", chub_blk_on, ARRAY_SIZE(chub_blk_on));
}

int cal_chub_reset_assert(void)
{
	return pmucal_run("chub reset assert", chub_reset_assert,
			  ARRAY_SIZE(chub_reset_assert));
}

int cal_chub_reset_release_config(void)
{
	return pmucal_run("chub reset release config",
			  chub_reset_release_config,
			  ARRAY_SIZE(chub_reset_release_config));
}

int cal_chub_reset_release(void)
{
	return pmucal_run("chub reset release", chub_reset_release,
			  ARRAY_SIZE(chub_reset_release));
}

/* of_get_named_gpio() replacement, see chub_compat.h */
int chub_of_get_named_gpio(struct device_node *np, const char *propname, int index)
{
	struct of_phandle_args args;
	struct gpio_device *gdev;
	struct gpio_desc *desc;
	int ret;

	ret = of_parse_phandle_with_args(np, propname, "#gpio-cells", index, &args);
	if (ret)
		return ret;

	gdev = gpio_device_find_by_fwnode(of_fwnode_handle(args.np));
	of_node_put(args.np);
	if (!gdev)
		return -EPROBE_DEFER;

	desc = gpio_device_get_desc(gdev, args.args_count ? args.args[0] : 0);
	ret = IS_ERR(desc) ? PTR_ERR(desc) : desc_to_gpio(desc);
	gpio_device_put(gdev);

	return ret;
}
