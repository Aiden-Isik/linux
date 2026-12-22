// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Samsung S2MPW03 regulators
 *
 * Descriptor table from Samsung's 5.15 vendor driver
 * (drivers/regulator/samsung/pmic/s2mpw03-regulator.c) and Aiden Isik's
 * s2mps11 based start in lucky7-next.
 *
 * Only regulators that have a node under the PMIC's "regulators" node are
 * registered. Without constraints in that node the regulator core never
 * changes them, so describing a rail is safe; give constraints only for
 * rails whose voltage is known.
 *
 * Copyright (C) 2016 Samsung Electronics
 * Copyright (c) 2026 Aiden Isik <aidenisik+git@member.fsf.org>
 */

#include <linux/mfd/s2mpw03.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

static const struct regulator_ops s2mpw03_ldo_bst_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.is_enabled		= regulator_is_enabled_regmap,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.set_voltage_time_sel	= regulator_set_voltage_time_sel,
};

/*
 * Bucks: the vendor driver fixes the DVS ramp at 6.25 mV/us and does not
 * let the core change it.
 */
static const struct regulator_ops s2mpw03_buck_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.is_enabled		= regulator_is_enabled_regmap,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.set_voltage_time_sel	= regulator_set_voltage_time_sel,
};

#define S2MPW03_LDO(_num, _min, _step, _vsel, _en) {		\
	.name		= "ldo"#_num,				\
	.of_match	= of_match_ptr("ldo"#_num),		\
	.regulators_node = of_match_ptr("regulators"),		\
	.id		= S2MPW03_LDO##_num,			\
	.ops		= &s2mpw03_ldo_bst_ops,			\
	.type		= REGULATOR_VOLTAGE,			\
	.owner		= THIS_MODULE,				\
	.min_uV		= _min,					\
	.uV_step	= _step,				\
	.n_voltages	= S2MPW03_LDO_N_VOLTAGES,		\
	.vsel_reg	= _vsel,				\
	.vsel_mask	= S2MPW03_LDO_VSEL_MASK,		\
	.enable_reg	= _en,					\
	.enable_mask	= S2MPW03_ENABLE_MASK,			\
	.enable_time	= S2MPW03_ENABLE_TIME_LDO,		\
	.ramp_delay	= 12000,				\
}

/* vendor _RANGE_LDO(n) */
#define LDO_R1(n)	S2MPW03_LDO(n, S2MPW03_LDO_MIN4, S2MPW03_LDO_STEP2, \
				    S2MPW03_PMIC_REG_L##n##CTRL,	\
				    S2MPW03_PMIC_REG_L##n##CTRL)
#define LDO_R2(n)	S2MPW03_LDO(n, S2MPW03_LDO_MIN3, S2MPW03_LDO_STEP2, \
				    S2MPW03_PMIC_REG_L##n##CTRL,	\
				    S2MPW03_PMIC_REG_L##n##CTRL)
#define LDO_R3(n)	S2MPW03_LDO(n, S2MPW03_LDO_MIN3, S2MPW03_LDO_STEP1, \
				    S2MPW03_PMIC_REG_L##n##CTRL,	\
				    S2MPW03_PMIC_REG_L##n##CTRL)
#define LDO_R4(n)	S2MPW03_LDO(n, S2MPW03_LDO_MIN1, S2MPW03_LDO_STEP2, \
				    S2MPW03_PMIC_REG_L##n##CTRL,	\
				    S2MPW03_PMIC_REG_L##n##CTRL)
#define LDO_R5(n)	S2MPW03_LDO(n, S2MPW03_LDO_MIN2, S2MPW03_LDO_STEP1, \
				    S2MPW03_PMIC_REG_L##n##CTRL,	\
				    S2MPW03_PMIC_REG_L##n##CTRL)

#define S2MPW03_BUCK(_num, _min, _step, _vsel, _time) {		\
	.name		= "buck"#_num,				\
	.of_match	= of_match_ptr("buck"#_num),		\
	.regulators_node = of_match_ptr("regulators"),		\
	.id		= S2MPW03_BUCK##_num,			\
	.ops		= &s2mpw03_buck_ops,			\
	.type		= REGULATOR_VOLTAGE,			\
	.owner		= THIS_MODULE,				\
	.min_uV		= _min,					\
	.uV_step	= _step,				\
	.n_voltages	= S2MPW03_BUCK_N_VOLTAGES,		\
	.vsel_reg	= _vsel,				\
	.vsel_mask	= S2MPW03_BUCK_VSEL_MASK,		\
	.enable_reg	= S2MPW03_PMIC_REG_B##_num##CTRL,	\
	.enable_mask	= S2MPW03_ENABLE_MASK,			\
	.enable_time	= _time,				\
	.ramp_delay	= 6250,					\
}

#define S2MPW03_BST(_num) {					\
	.name		= "bst"#_num,				\
	.of_match	= of_match_ptr("bst"#_num),		\
	.regulators_node = of_match_ptr("regulators"),		\
	.id		= S2MPW03_BST##_num,			\
	.ops		= &s2mpw03_ldo_bst_ops,			\
	.type		= REGULATOR_VOLTAGE,			\
	.owner		= THIS_MODULE,				\
	.min_uV		= S2MPW03_BST_MIN1,			\
	.uV_step	= S2MPW03_BST_STEP1,			\
	.n_voltages	= S2MPW03_BST_N_VOLTAGES,		\
	.vsel_reg	= S2MPW03_PMIC_REG_BST##_num##CTRL,	\
	.vsel_mask	= S2MPW03_BST_VSEL_MASK,		\
	.enable_reg	= S2MPW03_PMIC_REG_BST##_num##CTRL,	\
	.enable_mask	= S2MPW03_ENABLE_MASK,			\
	.enable_time	= S2MPW03_ENABLE_TIME_BST,		\
}

static const struct regulator_desc s2mpw03_regulators[] = {
	LDO_R3(1),
	LDO_R2(2),
	LDO_R3(3),
	LDO_R2(4),
	LDO_R3(5),
	LDO_R5(6),
	LDO_R3(7),
	LDO_R4(8),
	LDO_R4(9),
	LDO_R1(10),
	LDO_R3(11),
	LDO_R3(12),
	LDO_R2(13),
	LDO_R1(14),
	LDO_R3(15),
	LDO_R1(16),
	LDO_R2(17),
	LDO_R2(18),
	LDO_R1(19),
	LDO_R1(20),
	LDO_R1(21),
	LDO_R2(22),
	LDO_R2(23),
	LDO_R2(24),
	LDO_R1(25),
	LDO_R2(26),
	LDO_R3(27),
	/* LDO28 has separate voltage (CTRL2) and enable (CTRL1) registers */
	S2MPW03_LDO(28, S2MPW03_LDO_MIN1, S2MPW03_LDO_STEP2,
		    S2MPW03_PMIC_REG_L28CTRL2, S2MPW03_PMIC_REG_L28CTRL1),
	LDO_R2(29),
	LDO_R3(30),
	LDO_R1(31),
	LDO_R2(32),
	S2MPW03_BUCK(1, S2MPW03_BUCK_MIN1, S2MPW03_BUCK_STEP1,
		     S2MPW03_PMIC_REG_B1OUT, S2MPW03_ENABLE_TIME_BUCK1),
	S2MPW03_BUCK(2, S2MPW03_BUCK_MIN2, S2MPW03_BUCK_STEP2,
		     S2MPW03_PMIC_REG_B2OUT1, S2MPW03_ENABLE_TIME_BUCK2),
	S2MPW03_BUCK(3, S2MPW03_BUCK_MIN2, S2MPW03_BUCK_STEP2,
		     S2MPW03_PMIC_REG_B3OUT1, S2MPW03_ENABLE_TIME_BUCK3),
	S2MPW03_BUCK(4, S2MPW03_BUCK_MIN1, S2MPW03_BUCK_STEP1,
		     S2MPW03_PMIC_REG_B4OUT1, S2MPW03_ENABLE_TIME_BUCK4),
	S2MPW03_BST(1),
	S2MPW03_BST(2),
};

static_assert(ARRAY_SIZE(s2mpw03_regulators) == S2MPW03_REGULATOR_MAX);

static void s2mpw03_regulator_put_parent(void *owner)
{
	module_put(owner);
}

static int s2mpw03_regulator_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config config = { };
	struct device_node *regs_np;
	struct module *owner;
	struct regmap *regmap;
	int i, ret;

	/*
	 * A consumer keeps this module, but nothing keeps the PMIC driver, and
	 * without that nobody could switch a regulator off again.
	 */
	owner = dev->parent->driver->owner;
	if (!try_module_get(owner))
		return -ENODEV;
	ret = devm_add_action_or_reset(dev, s2mpw03_regulator_put_parent, owner);
	if (ret)
		return ret;

	regmap = dev_get_regmap(dev->parent, S2MPW03_REGMAP_PMIC);
	if (!regmap)
		return dev_err_probe(dev, -ENODEV, "no pmic regmap\n");

	/* regulators live in the parent's (PMIC) DT node */
	device_set_of_node_from_dev(dev, dev->parent);

	regs_np = of_get_child_by_name(dev->of_node, "regulators");
	if (!regs_np) {
		dev_info(dev, "no regulators node, nothing to do\n");
		return 0;
	}

	config.dev = dev;
	config.regmap = regmap;

	for (i = 0; i < ARRAY_SIZE(s2mpw03_regulators); i++) {
		const struct regulator_desc *desc = &s2mpw03_regulators[i];
		struct device_node *np;
		struct regulator_dev *rdev;

		/* register only what the device tree describes */
		np = of_get_child_by_name(regs_np, desc->of_match);
		if (!np)
			continue;
		of_node_put(np);

		rdev = devm_regulator_register(dev, desc, &config);
		if (IS_ERR(rdev)) {
			of_node_put(regs_np);
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "failed to register %s\n",
					     desc->name);
		}
	}

	of_node_put(regs_np);
	return 0;
}

static const struct platform_device_id s2mpw03_regulator_id[] = {
	{ "s2mpw03-regulator" },
	{ }
};
MODULE_DEVICE_TABLE(platform, s2mpw03_regulator_id);

static struct platform_driver s2mpw03_regulator_driver = {
	.driver = {
		.name = "s2mpw03-regulator",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = s2mpw03_regulator_probe,
	.id_table = s2mpw03_regulator_id,
};
module_platform_driver(s2mpw03_regulator_driver);

MODULE_DESCRIPTION("Samsung S2MPW03 regulator driver");
MODULE_LICENSE("GPL");
