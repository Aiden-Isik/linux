// SPDX-License-Identifier: GPL-2.0
//
// Exynos Generic power domain support.
//
// Copyright (c) 2012 Samsung Electronics Co., Ltd.
//		http://www.samsung.com
//
// Implementation of Exynos specific power domain control which is used in
// conjunction with runtime-pm. Support for both device-tree and non-device-tree
// based power domain support is included.

#include <linux/arm-smccc.h>
#include <linux/io.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/pm_domain.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pm_runtime.h>

struct exynos_pm_domain_config {
	/* Value for LOCAL_PWR_CFG and STATUS fields for each domain */
	u32 local_pwr_cfg;
	/* Ask EL3 to save/restore the block's TZPC around power off/on */
	bool tzpc_smc;
	/* Keep the domains powered unless allow_off is set (see below) */
	bool keep_on_default;
};

/*
 * Exynos specific wrapper around the generic power domain
 */
struct exynos_pm_domain {
	void __iomem *base;
	struct generic_pm_domain pd;
	u32 local_pwr_cfg;
	u32 tzpc_smc_addr;
};

/*
 * Exynos5515 (and other recent Exynos parts): after a block was powered
 * down its TZPC (TrustZone protection controller) loses its setting and the
 * block is secure-only until EL3 restores it. Samsung's kernel does that
 * with this SiP call (exynos-pd_el3.c, exynos_pd_tz_save/restore), passing
 * the TZPC address from the "need_smc" property of the stock device tree.
 */
#define SMC_CMD_PREPARE_PD_ONOFF	0x82000410
#define EXYNOS_GET_IN_PD_DOWN		0
#define EXYNOS_WAKEUP_PD_DOWN		1
#define RUNTIME_PM_TZPC_GROUP		2

/*
 * Powering these domains off is untested on hardware: by default they are
 * kept on (always-on genpd). Boot with exynos_pm_domains.allow_off=1 to let
 * genpd switch them off when idle.
 */
static bool allow_off;
module_param(allow_off, bool, 0444);
MODULE_PARM_DESC(allow_off,
		 "Allow powering off domains that are kept on by default (exynos5515)");

static int exynos_pd_tzpc_smc(struct exynos_pm_domain *pd, bool power_on)
{
	struct arm_smccc_res res;

	if (!pd->tzpc_smc_addr)
		return 0;

	arm_smccc_smc(SMC_CMD_PREPARE_PD_ONOFF,
		      power_on ? EXYNOS_WAKEUP_PD_DOWN : EXYNOS_GET_IN_PD_DOWN,
		      pd->tzpc_smc_addr, RUNTIME_PM_TZPC_GROUP, 0, 0, 0, 0, &res);
	if (res.a0) {
		pr_err("Power domain %s: TZPC %s SMC failed: %ld\n",
		       pd->pd.name, power_on ? "restore" : "save", (long)res.a0);
		return -EIO;
	}

	return 0;
}

static int exynos_pd_power(struct generic_pm_domain *domain, bool power_on)
{
	struct exynos_pm_domain *pd;
	void __iomem *base;
	u32 timeout, pwr;
	char *op;

	pd = container_of(domain, struct exynos_pm_domain, pd);
	base = pd->base;

	/* TZPC must be saved while the block is still powered */
	if (!power_on)
		exynos_pd_tzpc_smc(pd, false);

	pwr = power_on ? pd->local_pwr_cfg : 0;
	writel_relaxed(pwr, base);

	/* Wait max 1ms */
	timeout = 10;

	while ((readl_relaxed(base + 0x4) & pd->local_pwr_cfg) != pwr) {
		if (!timeout) {
			op = (power_on) ? "enable" : "disable";
			pr_err("Power domain %s %s failed\n", domain->name, op);
			return -ETIMEDOUT;
		}
		timeout--;
		cpu_relax();
		usleep_range(80, 100);
	}

	/* Not fatal: the error is logged and there is nothing else to try */
	if (power_on)
		exynos_pd_tzpc_smc(pd, true);

	return 0;
}

static int exynos_pd_power_on(struct generic_pm_domain *domain)
{
	return exynos_pd_power(domain, true);
}

static int exynos_pd_power_off(struct generic_pm_domain *domain)
{
	return exynos_pd_power(domain, false);
}

static const struct exynos_pm_domain_config exynos4210_cfg = {
	.local_pwr_cfg		= 0x7,
};

static const struct exynos_pm_domain_config exynos5433_cfg = {
	.local_pwr_cfg		= 0xf,
};

static const struct exynos_pm_domain_config exynos5515_cfg = {
	.local_pwr_cfg		= 0x1,
	.tzpc_smc		= true,
	.keep_on_default	= true,
};

static const struct of_device_id exynos_pm_domain_of_match[] = {
	{
		.compatible = "samsung,exynos4210-pd",
		.data = &exynos4210_cfg,
	}, {
		.compatible = "samsung,exynos5433-pd",
		.data = &exynos5433_cfg,
	}, {
		.compatible = "samsung,exynos5515-pd",
		.data = &exynos5515_cfg,
	},
	{ },
};

static const char *exynos_get_domain_name(struct device *dev,
					  struct device_node *node)
{
	const char *name;

	if (of_property_read_string(node, "label", &name) < 0)
		name = kbasename(node->full_name);
	return devm_kstrdup_const(dev, name, GFP_KERNEL);
}

static int exynos_pd_probe(struct platform_device *pdev)
{
	const struct exynos_pm_domain_config *pm_domain_cfg;
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct of_phandle_args child, parent;
	struct exynos_pm_domain *pd;
	int on, ret;

	pm_domain_cfg = of_device_get_match_data(dev);
	pd = devm_kzalloc(dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;

	pd->pd.name = exynos_get_domain_name(dev, np);
	if (!pd->pd.name)
		return -ENOMEM;

	pd->base = of_iomap(np, 0);
	if (!pd->base)
		return -ENODEV;

	pd->pd.power_off = exynos_pd_power_off;
	pd->pd.power_on = exynos_pd_power_on;
	pd->local_pwr_cfg = pm_domain_cfg->local_pwr_cfg;

	/*
	 * Some Samsung platforms with bootloaders turning on the splash-screen
	 * and handing it over to the kernel, requires the power-domains to be
	 * reset during boot.
	 */
	if (IS_ENABLED(CONFIG_ARM) &&
	    of_device_is_compatible(np, "samsung,exynos4210-pd"))
		exynos_pd_power_off(&pd->pd);

	if (pm_domain_cfg->tzpc_smc)
		of_property_read_u32(np, "samsung,tzpc-smc-addr",
				     &pd->tzpc_smc_addr);

	on = readl_relaxed(pd->base + 0x4) & pd->local_pwr_cfg;

	if (pm_domain_cfg->tzpc_smc)
		dev_info(dev, "%s: %s at boot\n", pd->pd.name, on ? "on" : "off");

	if (pm_domain_cfg->keep_on_default && !allow_off) {
		if (!on) {
			/*
			 * Carry on even if the status bit did not follow: a
			 * failed probe would leave the CMU behind this domain
			 * deferred forever, and its probe is __init.
			 */
			if (exynos_pd_power_on(&pd->pd))
				dev_err(dev, "%s: power on timed out\n",
					pd->pd.name);
			on = 1;
		}
		pd->pd.flags |= GENPD_FLAG_ALWAYS_ON;
		dev_info(dev, "%s: kept on (exynos_pm_domains.allow_off=0)\n",
			 pd->pd.name);
	}

	pm_genpd_init(&pd->pd, NULL, !on);
	ret = of_genpd_add_provider_simple(np, &pd->pd);

	if (ret == 0 && of_parse_phandle_with_args(np, "power-domains",
				      "#power-domain-cells", 0, &parent) == 0) {
		child.np = np;
		child.args_count = 0;

		if (of_genpd_add_subdomain(&parent, &child))
			pr_warn("%pOF failed to add subdomain: %pOF\n",
				parent.np, child.np);
		else
			pr_info("%pOF has as child subdomain: %pOF.\n",
				parent.np, child.np);
	}

	pm_runtime_enable(dev);
	return ret;
}

static struct platform_driver exynos_pd_driver = {
	.probe	= exynos_pd_probe,
	.driver	= {
		.name		= "exynos-pd",
		.of_match_table	= exynos_pm_domain_of_match,
		.suppress_bind_attrs = true,
	}
};

static __init int exynos4_pm_init_power_domain(void)
{
	return platform_driver_register(&exynos_pd_driver);
}
core_initcall(exynos4_pm_init_power_domain);
