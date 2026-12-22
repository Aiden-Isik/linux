// SPDX-License-Identifier: GPL-2.0-only
/*
 * Audio interface clocks inside CMU_DPU of the Samsung Exynos5515.
 *
 * CMU_DPU (0x13800000) feeds the display controller and the ABOX audio
 * block. The display is running when audio is probed, set up by the
 * bootloader or by the display driver, so this driver knows only the four
 * registers that belong to the I2S interface of the codec:
 *
 *   0x0600 [4]    AUDIF user mux    oscclk / dout_cmu_dpu_audif
 *   0x1000 [0]    UAIF0 source      divider / external bit clock
 *   0x1804 [1:0]  codec MCLK divider
 *   0x1808 [9:0]  UAIF0 bit clock divider
 *
 * Nothing is written at probe. The bus clocks (AUD_BUS also carries the
 * display DMA), all gates and the controller option register (automatic clock
 * gating of the whole block) are never written; they are only shown in
 * debugfs, to compare them before and after.
 *
 * This is a driver of its own and not a part of clk-exynos5515.c because the
 * CMU code there is __init and can only bind while the kernel starts.
 *
 * Copyright (c) 2026 Vicy-DE <maier_victor@web.de>
 */

#include <linux/clk-provider.h>
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>

#include <dt-bindings/clock/samsung,exynos5515-cmu.h>

#define CON0_MUX_AUDIF_USER	0x0600
#define CON_MUX_UAIF0		0x1000
#define CON_DIV_MCLK		0x1804
#define CON_DIV_UAIF0		0x1808

#define PMU_DPU_STATUS		0x1d04
#define PMU_DPU_STATUS_ON	BIT(0)

#define NR_CLKS			(CLK_DOUT_DPU_AUD_UAIF0 + 1)

struct dpu_aud_cmu {
	void __iomem *base;
	spinlock_t lock;		/* the clock registers */
	struct debugfs_regset32 regset;
	struct dentry *debugfs;
	struct clk_hw_onecell_data data;
};

/* "disp": belongs to the display, must not change while audio is used */
static const struct debugfs_reg32 dpu_aud_regs[] = {
	{ "disp AUD_BUS_USER",	0x0610 },
	{ "disp BUS_USER",	0x0630 },
	{ "disp OPTION",	0x0800 },
	{ "disp HCHGEN",	0x0840 },
	{ "disp DIV_BUSP",	0x1820 },
	{ "disp GATE_DMA",	0x2018 },
	{ "disp GATE_DPP",	0x201c },
	{ "disp GATE_DECON",	0x205c },
	{ "disp GATE_LH_D",	0x2068 },
	{ "AUDIF_USER",		CON0_MUX_AUDIF_USER },
	{ "AUD_CPU_USER",	0x0620 },
	{ "MUX_UAIF0",		CON_MUX_UAIF0 },
	{ "DIV_MCLK",		CON_DIV_MCLK },
	{ "DIV_UAIF0",		CON_DIV_UAIF0 },
	{ "DIV_CNT",		0x1814 },
	{ "GATE_BCLK_CNT",	0x2000 },
	{ "GATE_BCLK_UAIF0",	0x2004 },
	{ "GATE_AUD_ACLK",	0x203c },
	{ "GATE_MCLK",		0x2050 },
	{ "GATE_GPIO",		0x2064 },
	{ "QCH_AUD_ACLK",	0x3014 },
	{ "QCH_AUD_BCLK0",	0x3018 },
};

static void dpu_aud_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static int dpu_aud_probe(struct platform_device *pdev)
{
	static const struct clk_parent_data audif_user_p[] = {
		{ .fw_name = "oscclk" }, { .fw_name = "audif" },
	};
	struct clk_parent_data uaif0_p[2] = {
		{ }, { .fw_name = "audiocdclk0", .name = "ioclk_audiocdclk0" },
	};
	struct device *dev = &pdev->dev;
	struct dpu_aud_cmu *cmu;
	struct clk_hw **hws, *user;
	struct regmap *pmu;
	struct resource *res;
	unsigned int i;
	u32 val;
	int ret;

	cmu = devm_kzalloc(dev, struct_size(cmu, data.hws, NR_CLKS), GFP_KERNEL);
	if (!cmu)
		return -ENOMEM;
	spin_lock_init(&cmu->lock);
	cmu->data.num = NR_CLKS;
	hws = cmu->data.hws;
	for (i = 0; i < NR_CLKS; i++)
		hws[i] = ERR_PTR(-ENOENT);

	/* registers of a domain without power hang the bus: look there first */
	pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(pmu))
		return dev_err_probe(dev, PTR_ERR(pmu), "no PMU\n");
	ret = regmap_read(pmu, PMU_DPU_STATUS, &val);
	if (ret)
		return ret;
	if (!(val & PMU_DPU_STATUS_ON))
		return dev_err_probe(dev, -ENODEV,
				     "power domain DPU is off (%#x)\n", val);

	/* shared with nobody, but CMU_DPU as a whole has other users: no request */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	cmu->base = devm_ioremap(dev, res->start, resource_size(res));
	if (!cmu->base)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(dpu_aud_regs); i++)
		dev_info(dev, "%-18s %04lx: %08x\n", dpu_aud_regs[i].name,
			 dpu_aud_regs[i].offset,
			 readl(cmu->base + dpu_aud_regs[i].offset));

	user = devm_clk_hw_register_mux_parent_data_table(dev,
			"aud_audif_user", audif_user_p, ARRAY_SIZE(audif_user_p),
			CLK_SET_RATE_NO_REPARENT, cmu->base + CON0_MUX_AUDIF_USER,
			4, 1, 0, NULL, &cmu->lock);
	if (IS_ERR(user))
		return PTR_ERR(user);
	hws[CLK_MOUT_DPU_AUDIF_USER] = user;

	hws[CLK_DOUT_DPU_AUD_MCLK] = devm_clk_hw_register_divider_parent_hw(dev,
			"aud_codec_mclk", user, 0, cmu->base + CON_DIV_MCLK,
			0, 2, CLK_DIVIDER_ROUND_CLOSEST, &cmu->lock);
	if (IS_ERR(hws[CLK_DOUT_DPU_AUD_MCLK]))
		return PTR_ERR(hws[CLK_DOUT_DPU_AUD_MCLK]);

	hws[CLK_DOUT_DPU_AUD_UAIF0] = devm_clk_hw_register_divider_parent_hw(dev,
			"aud_uaif0_bclk", user, 0, cmu->base + CON_DIV_UAIF0,
			0, 10, CLK_DIVIDER_ROUND_CLOSEST, &cmu->lock);
	if (IS_ERR(hws[CLK_DOUT_DPU_AUD_UAIF0]))
		return PTR_ERR(hws[CLK_DOUT_DPU_AUD_UAIF0]);

	uaif0_p[0].hw = hws[CLK_DOUT_DPU_AUD_UAIF0];
	hws[CLK_MOUT_DPU_AUD_UAIF0] = devm_clk_hw_register_mux_parent_data_table(
			dev, "aud_uaif0", uaif0_p, ARRAY_SIZE(uaif0_p),
			CLK_SET_RATE_PARENT | CLK_SET_RATE_NO_REPARENT,
			cmu->base + CON_MUX_UAIF0, 0, 1, 0, NULL, &cmu->lock);
	if (IS_ERR(hws[CLK_MOUT_DPU_AUD_UAIF0]))
		return PTR_ERR(hws[CLK_MOUT_DPU_AUD_UAIF0]);

	cmu->regset.regs = dpu_aud_regs;
	cmu->regset.nregs = ARRAY_SIZE(dpu_aud_regs);
	cmu->regset.base = cmu->base;
	cmu->debugfs = debugfs_create_dir("exynos5515-dpu-aud", NULL);
	debugfs_create_regset32("regs", 0400, cmu->debugfs, &cmu->regset);
	ret = devm_add_action_or_reset(dev, dpu_aud_debugfs_remove, cmu->debugfs);
	if (ret)
		return ret;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, &cmu->data);
}

static const struct of_device_id dpu_aud_of_match[] = {
	{ .compatible = "samsung,exynos5515-cmu-dpu-aud" },
	{ }
};
MODULE_DEVICE_TABLE(of, dpu_aud_of_match);

static struct platform_driver dpu_aud_driver = {
	.probe = dpu_aud_probe,
	.driver = {
		.name = "exynos5515-dpu-aud",
		.of_match_table = dpu_aud_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(dpu_aud_driver);

MODULE_DESCRIPTION("Samsung Exynos5515 audio interface clocks of CMU_DPU");
MODULE_AUTHOR("Vicy-DE <maier_victor@web.de>");
MODULE_LICENSE("GPL");
