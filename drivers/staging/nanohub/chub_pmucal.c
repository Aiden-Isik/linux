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
#include <linux/moduleparam.h>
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

/*
 * Power gates of the CHUB SRAM. Samsung's cal-if writes this once at boot,
 * long before the CHUB driver runs (s5e5515_lpd_sram_cal_data_init(), value
 * for "watch-version" 5 and 6; the Galaxy Watch FE is 6): banks 4 to 6, used
 * by the low power display firmware only, are off, the other ones are on.
 */
#define MEMORY_CTRL_CHUB_OUT	0x3fa0
#define MEMORY_CTRL_CHUB_IN	0x3fa4
#define CHUB_SRAM_BANKS		0xff000070

/*
 * Clearing CHUB_CONFIGURATION makes the PMU ask the APM firmware to power the
 * CHUB down. Its handler first waits, without a time limit, until the CPU of the
 * CHUB signals standby (and the second one too, if it is on). A CPU that was
 * never started does not: the APM then hangs for good, and the PMIC, charger and
 * gauge behind it are out of reach until the SoC is restarted.
 */
#define CHUB_CPU_INT_IN		0x3340
#define CM55_OUT		0x3520
#define CM55_INT_IN		0x3540
#define CPU_STANDBY		BIT(6)

static const struct {
	const char *name;
	u32 offset;
} chub_pmu_state[] = {
	{ "CRTC_CONTROL",		0x073c },
	{ "CHUB_CONFIGURATION",		0x2100 },
	{ "CHUB_STATUS",		0x2104 },
	{ "CHUB_STATES",		0x2108 },
	{ "CHUB_OPTION",		0x210c },
	{ "CHUB_OUT",			0x2120 },
	{ "CHUB_IN",			0x2124 },
	{ "CHUB_CPU_CONFIGURATION",	0x3300 },
	{ "CHUB_CPU_STATUS",		0x3304 },
	{ "CM55_CONFIGURATION",		0x3500 },
	{ "CM55_STATUS",		0x3504 },
	{ "CHUB_CPU_INT_IN",		CHUB_CPU_INT_IN },
	{ "CM55_OUT",			CM55_OUT },
	{ "CM55_INT_IN",		CM55_INT_IN },
	{ "MEMORY_CTRL_CHUB_OUT",	MEMORY_CTRL_CHUB_OUT },
	{ "MEMORY_CTRL_CHUB_IN",	MEMORY_CTRL_CHUB_IN },
};

static bool allow_reset;
module_param(allow_reset, bool, 0444);
MODULE_PARM_DESC(allow_reset, "Allow the reset of the CHUB block, which can hang the APM firmware (default: no)");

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
			/* cal-if writes in any case, not only changed bits */
			ret = regmap_write_bits(pmu, s->offset, s->mask, s->value);
			if (ret)
				goto fail;
			continue;
		}

		ret = regmap_read_poll_timeout(pmu, s->offset, val,
					       (val & s->mask) == s->value,
					       10, 200000);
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

/* PMU registers are always accessible, also with the CHUB block off */
void chub_pmucal_report(void)
{
	unsigned int val;
	int i;

	for (i = 0; pmu && i < ARRAY_SIZE(chub_pmu_state); i++)
		if (!regmap_read(pmu, chub_pmu_state[i].offset, &val))
			dev_info(pmu_dev, "pmu %04x %-22s %08x\n",
				 chub_pmu_state[i].offset,
				 chub_pmu_state[i].name, val);
}

static bool chub_pmu_bit0(u32 offset)
{
	unsigned int val = 0;

	return pmu && !regmap_read(pmu, offset, &val) && (val & BIT(0));
}

bool chub_pmucal_cpu_running(void)
{
	return chub_pmu_bit0(0x3300) || chub_pmu_bit0(0x3304);
}

bool chub_pmucal_reset_allowed(void)
{
	return allow_reset;
}

/* powered already, by an earlier instance of this driver */
bool chub_pmucal_block_powered(void)
{
	return chub_pmu_bit0(0x2100) && chub_pmu_bit0(0x2104);
}

/* off after cal_chub_reset_assert(); SRAM and BAAW must not be accessed then */
bool chub_pmucal_block_configured(void)
{
	return chub_pmu_bit0(0x2100);
}

bool chub_pmucal_cm55_running(void)
{
	return chub_pmu_bit0(0x3500) || chub_pmu_bit0(0x3504);
}

int chub_pmucal_sram_config(void)
{
	return pmu ? regmap_write(pmu, MEMORY_CTRL_CHUB_OUT, CHUB_SRAM_BANKS) : -ENODEV;
}

/*
 * A set bit in MEMORY_CTRL_CHUB_IN is a bank that is off. All of them read as
 * off until the CHUB block has power, so this is for after cal_chub_on() or
 * cal_chub_reset_release_config(). Samsung reads it only when the low power
 * display switches its own bank, with the CHUB running.
 */
int chub_pmucal_sram_wait(void)
{
	unsigned int val;
	int ret;

	if (!pmu)
		return -ENODEV;

	/* the CHUB firmware is in all banks but 4 to 6 */
	ret = regmap_read_poll_timeout(pmu, MEMORY_CTRL_CHUB_IN, val,
				       !(val & 0xff & ~CHUB_SRAM_BANKS),
				       10, 200000);
	if (ret)
		dev_err(pmu_dev, "SRAM banks not on: %#x\n", val);
	return ret;
}

int cal_chub_on(void)
{
	return pmucal_run("chub on", chub_blk_on, ARRAY_SIZE(chub_blk_on));
}

int cal_chub_reset_assert(void)
{
	unsigned int cpu, cm55_on, cm55;
	int ret;

	if (!pmu)
		return -ENODEV;
	if (!allow_reset) {
		dev_warn(pmu_dev, "no reset of the CHUB (allow_reset=0), it stays on until a restart\n");
		return -EPERM;
	}

	ret = regmap_read(pmu, CHUB_CPU_INT_IN, &cpu) ?:
	      regmap_read(pmu, CM55_OUT, &cm55_on) ?:
	      regmap_read(pmu, CM55_INT_IN, &cm55);
	if (ret)
		return ret;
	if (!(cpu & CPU_STANDBY) || ((cm55_on & BIT(0)) && !(cm55 & CPU_STANDBY))) {
		dev_err(pmu_dev, "CPU not in standby (%#x, %#x, %#x), a reset would hang the APM\n",
			cpu, cm55_on, cm55);
		return -EBUSY;
	}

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
