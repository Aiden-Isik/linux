// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2026 Aiden Isik <aidenisik+git@member.fsf.org>
 * Author: Aiden Isik <aidenisik+git@member.fsf.org>
 *
 * Common Clock Framework support for Exynos5515 SoC.
 */

#include <linux/clk-provider.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include <dt-bindings/clock/samsung,exynos5515-cmu.h>

#include "clk.h"
#include "clk-exynos-arm64.h"
#include "clk-pll.h"

/* NOTE: Must be equal to the last clock ID increased by one */
#define CLKS_NR_TOP	(CLK_GOUT_CMU_PERI_UART + 1)
#define CLKS_NR_PERI	(CLK_GOUT_PERI_USI00_I2C + 1)
#define CLKS_NR_FSYS	(CLK_GOUT_FSYS_XIU_P_ACLK + 1)
#define CLKS_NR_APM	(CLK_GOUT_APM_TIMER_RTC_CLK + 1)
#define CLKS_NR_CMGP	(CLK_GOUT_CMGP_USI3_PCLK + 1)
#define CLKS_NR_DPU	(CLK_GOUT_DPU_DPU_AXI_ASB_ACLKS + 1)

#define EXYNOS5515_GATE_DBG_OFFSET	0x4000
#define EXYNOS5515_DRCG_EN_OFFSET	0x0104
#define EXYNOS5515_MEMCLK_OFFSET	0x0108

/* ---- CMU_TOP ------------------------------------------------------------- */

/*
 * CMU_TOP:	0x15410000
 * SYSREG_TOP:	0x15430000
 */

/* Register Offset definitions for CMU_TOP */
#define PLL_LOCKTIME_PLL_AUD			0x0000
#define PLL_LOCKTIME_PLL_SHARED0		0x0004
#define PLL_LOCKTIME_PLL_SHARED1		0x0008
#define PLL_CON3_PLL_AUD			0x010c
#define PLL_CON8_PLL_AUD			0x0120
#define PLL_CON9_PLL_AUD			0x0124
#define PLL_CON3_PLL_SHARED0			0x014c
#define PLL_CON8_PLL_SHARED0			0x0160
#define PLL_CON9_PLL_SHARED0			0x0164
#define PLL_CON3_PLL_SHARED1			0x018c
#define PLL_CON8_PLL_SHARED1			0x01a0
#define PLL_CON9_PLL_SHARED1			0x01a4
#define CMU_CMU_TOP_CONTROLLER_OPTION		0x0800
#define CLK_CON_MUX_MUX_CLKCMU_APM_BUS		0x1000
#define CLK_CON_MUX_MUX_CLKCMU_CORE_BUS		0x1004
#define CLK_CON_MUX_MUX_CLKCMU_CORE_SSS		0x1008
#define CLK_CON_MUX_MUX_CLKCMU_CPUCL0_BUSP	0x100c
#define CLK_CON_MUX_MUX_CLKCMU_CPUCL0_CPU	0x1010
#define CLK_CON_MUX_MUX_CLKCMU_CPUCL0_DBG	0x1014
#define CLK_CON_MUX_MUX_CLKCMU_DPU_AUDIF	0x1018
#define CLK_CON_MUX_MUX_CLKCMU_DPU_AUD_BUS	0x101c
#define CLK_CON_MUX_MUX_CLKCMU_DPU_AUD_CPU	0x1020
#define CLK_CON_MUX_MUX_CLKCMU_DPU_BUS		0x1024
#define CLK_CON_MUX_MUX_CLKCMU_FSYS_BUS		0x1028
#define CLK_CON_MUX_MUX_CLKCMU_FSYS_MMC_CARD	0x102c
#define CLK_CON_MUX_MUX_CLKCMU_FSYS_MMC_EMBD	0x1030
#define CLK_CON_MUX_MUX_CLKCMU_FSYS_USB20DRD	0x1034
#define CLK_CON_MUX_MUX_CLKCMU_G3D_BUS		0x1038
#define CLK_CON_MUX_MUX_CLKCMU_MFC_BUS		0x103c
#define CLK_CON_MUX_MUX_CLKCMU_MIF_BUSP		0x1040
#define CLK_CON_MUX_MUX_CLKCMU_MIF_SWITCH	0x1044
#define CLK_CON_MUX_MUX_CLKCMU_MODEM_SHARED1	0x1048
#define CLK_CON_MUX_MUX_CLKCMU_PERI_BUS		0x104c
#define CLK_CON_MUX_MUX_CLKCMU_PERI_IP		0x1050
#define CLK_CON_MUX_MUX_CLKCMU_PERI_UART	0x1054
#define CLK_CON_MUX_MUX_CMU_CMUREF		0x1058
#define CLK_CON_DIV_AP2CP_SHARED0_PLL_CLK	0x1800
#define CLK_CON_DIV_AP2CP_SHARED1_PLL_CLK	0x1804
#define CLK_CON_DIV_AP2CP_SHARED2_PLL_CLK	0x1808
#define CLK_CON_DIV_CLKCMU_APM_BUS		0x180c
#define CLK_CON_DIV_CLKCMU_CMU_BOOST		0x1810
#define CLK_CON_DIV_CLKCMU_CORE_BUS		0x1814
#define CLK_CON_DIV_CLKCMU_CORE_SSS		0x1818
#define CLK_CON_DIV_CLKCMU_CPUCL0_BUSP		0x181c
#define CLK_CON_DIV_CLKCMU_CPUCL0_CPU		0x1820
#define CLK_CON_DIV_CLKCMU_CPUCL0_DBG		0x1824
#define CLK_CON_DIV_CLKCMU_DPU_AUDIF		0x1828
#define CLK_CON_DIV_CLKCMU_DPU_AUD_BUS		0x182c
#define CLK_CON_DIV_CLKCMU_DPU_AUD_CPU		0x1830
#define CLK_CON_DIV_CLKCMU_DPU_BUS		0x1834
#define CLK_CON_DIV_CLKCMU_FSYS_BUS		0x1838
#define CLK_CON_DIV_CLKCMU_FSYS_MMC_CARD	0x183c
#define CLK_CON_DIV_CLKCMU_FSYS_MMC_EMBD	0x1840
#define CLK_CON_DIV_CLKCMU_FSYS_USB20DRD	0x1844
#define CLK_CON_DIV_CLKCMU_G3D_BUS		0x1848
#define CLK_CON_DIV_CLKCMU_MFC_BUS		0x184c
#define CLK_CON_DIV_CLKCMU_MIF_BUSP		0x1850
#define CLK_CON_DIV_CLKCMU_PERI_BUS		0x1854
#define CLK_CON_DIV_CLKCMU_PERI_IP		0x1858
#define CLK_CON_DIV_CLKCMU_PERI_UART		0x185c
#define CLK_CON_DIV_DIV_CLK_CMU_CMUREF		0x1860
#define CLK_CON_GAT_CLKCMU_MIF_SWITCH		0x2030
#define CLK_CON_GAT_GATE_CLKCMU_APM_BUS		0x2034
#define CLK_CON_GAT_GATE_CLKCMU_CORE_BUS	0x2038
#define CLK_CON_GAT_GATE_CLKCMU_CORE_SSS	0x203c
#define CLK_CON_GAT_GATE_CLKCMU_CPUCL0_BUSP	0x2040
#define CLK_CON_GAT_GATE_CLKCMU_CPUCL0_CPU	0x2044
#define CLK_CON_GAT_GATE_CLKCMU_CPUCL0_DBG	0x2048
#define CLK_CON_GAT_GATE_CLKCMU_DPU_AUDIF	0x204c
#define CLK_CON_GAT_GATE_CLKCMU_DPU_AUD_BUS	0x2050
#define CLK_CON_GAT_GATE_CLKCMU_DPU_AUD_CPU	0x2054
#define CLK_CON_GAT_GATE_CLKCMU_DPU_BUS		0x2058
#define CLK_CON_GAT_GATE_CLKCMU_FSYS_BUS	0x205c
#define CLK_CON_GAT_GATE_CLKCMU_FSYS_MMC_CARD	0x2060
#define CLK_CON_GAT_GATE_CLKCMU_FSYS_MMC_EMBD	0x2064
#define CLK_CON_GAT_GATE_CLKCMU_FSYS_USB20DRD	0x2068
#define CLK_CON_GAT_GATE_CLKCMU_G3D_BUS		0x206c
#define CLK_CON_GAT_GATE_CLKCMU_MFC_BUS		0x2070
#define CLK_CON_GAT_GATE_CLKCMU_MIF_BUSP	0x2074
#define CLK_CON_GAT_GATE_CLKCMU_MODEM_SHARED0	0x2078
#define CLK_CON_GAT_GATE_CLKCMU_MODEM_SHARED1	0x207c
#define CLK_CON_GAT_GATE_CLKCMU_MODEM_SHARED2	0x2080
#define CLK_CON_GAT_GATE_CLKCMU_PERI_BUS	0x2084
#define CLK_CON_GAT_GATE_CLKCMU_PERI_IP		0x2088
#define CLK_CON_GAT_GATE_CLKCMU_PERI_UART	0x208c

static const unsigned long top_clk_regs[] __initconst = {
	PLL_LOCKTIME_PLL_AUD,
	PLL_LOCKTIME_PLL_SHARED0,
	PLL_LOCKTIME_PLL_SHARED1,
	PLL_CON3_PLL_AUD,
	PLL_CON8_PLL_AUD,
	PLL_CON9_PLL_AUD,
	PLL_CON3_PLL_SHARED0,
	PLL_CON8_PLL_SHARED0,
	PLL_CON9_PLL_SHARED0,
	PLL_CON3_PLL_SHARED1,
	PLL_CON8_PLL_SHARED1,
	PLL_CON9_PLL_SHARED1,
	CMU_CMU_TOP_CONTROLLER_OPTION,
	CLK_CON_MUX_MUX_CLKCMU_APM_BUS,
	CLK_CON_MUX_MUX_CLKCMU_CORE_BUS,
	CLK_CON_MUX_MUX_CLKCMU_CORE_SSS,
	CLK_CON_MUX_MUX_CLKCMU_CPUCL0_BUSP,
	CLK_CON_MUX_MUX_CLKCMU_CPUCL0_CPU,
	CLK_CON_MUX_MUX_CLKCMU_CPUCL0_DBG,
	CLK_CON_MUX_MUX_CLKCMU_DPU_AUDIF,
	CLK_CON_MUX_MUX_CLKCMU_DPU_AUD_BUS,
	CLK_CON_MUX_MUX_CLKCMU_DPU_AUD_CPU,
	CLK_CON_MUX_MUX_CLKCMU_DPU_BUS,
	CLK_CON_MUX_MUX_CLKCMU_FSYS_BUS,
	CLK_CON_MUX_MUX_CLKCMU_FSYS_MMC_CARD,
	CLK_CON_MUX_MUX_CLKCMU_FSYS_MMC_EMBD,
	CLK_CON_MUX_MUX_CLKCMU_FSYS_USB20DRD,
	CLK_CON_MUX_MUX_CLKCMU_G3D_BUS,
	CLK_CON_MUX_MUX_CLKCMU_MFC_BUS,
	CLK_CON_MUX_MUX_CLKCMU_MIF_BUSP,
	CLK_CON_MUX_MUX_CLKCMU_MIF_SWITCH,
	CLK_CON_MUX_MUX_CLKCMU_MODEM_SHARED1,
	CLK_CON_MUX_MUX_CLKCMU_PERI_BUS,
	CLK_CON_MUX_MUX_CLKCMU_PERI_IP,
	CLK_CON_MUX_MUX_CLKCMU_PERI_UART,
	CLK_CON_MUX_MUX_CMU_CMUREF,
	CLK_CON_DIV_AP2CP_SHARED0_PLL_CLK,
	CLK_CON_DIV_AP2CP_SHARED1_PLL_CLK,
	CLK_CON_DIV_AP2CP_SHARED2_PLL_CLK,
	CLK_CON_DIV_CLKCMU_APM_BUS,
	CLK_CON_DIV_CLKCMU_CMU_BOOST,
	CLK_CON_DIV_CLKCMU_CORE_BUS,
	CLK_CON_DIV_CLKCMU_CORE_SSS,
	CLK_CON_DIV_CLKCMU_CPUCL0_BUSP,
	CLK_CON_DIV_CLKCMU_CPUCL0_CPU,
	CLK_CON_DIV_CLKCMU_CPUCL0_DBG,
	CLK_CON_DIV_CLKCMU_DPU_AUDIF,
	CLK_CON_DIV_CLKCMU_DPU_AUD_BUS,
	CLK_CON_DIV_CLKCMU_DPU_AUD_CPU,
	CLK_CON_DIV_CLKCMU_DPU_BUS,
	CLK_CON_DIV_CLKCMU_FSYS_BUS,
	CLK_CON_DIV_CLKCMU_FSYS_MMC_CARD,
	CLK_CON_DIV_CLKCMU_FSYS_MMC_EMBD,
	CLK_CON_DIV_CLKCMU_FSYS_USB20DRD,
	CLK_CON_DIV_CLKCMU_G3D_BUS,
	CLK_CON_DIV_CLKCMU_MFC_BUS,
	CLK_CON_DIV_CLKCMU_MIF_BUSP,
	CLK_CON_DIV_CLKCMU_PERI_BUS,
	CLK_CON_DIV_CLKCMU_PERI_IP,
	CLK_CON_DIV_CLKCMU_PERI_UART,
	CLK_CON_DIV_DIV_CLK_CMU_CMUREF,
	CLK_CON_GAT_CLKCMU_MIF_SWITCH,
	CLK_CON_GAT_GATE_CLKCMU_APM_BUS,
	CLK_CON_GAT_GATE_CLKCMU_CORE_BUS,
	CLK_CON_GAT_GATE_CLKCMU_CORE_SSS,
	CLK_CON_GAT_GATE_CLKCMU_CPUCL0_BUSP,
	CLK_CON_GAT_GATE_CLKCMU_CPUCL0_CPU,
	CLK_CON_GAT_GATE_CLKCMU_CPUCL0_DBG,
	CLK_CON_GAT_GATE_CLKCMU_DPU_AUDIF,
	CLK_CON_GAT_GATE_CLKCMU_DPU_AUD_BUS,
	CLK_CON_GAT_GATE_CLKCMU_DPU_AUD_CPU,
	CLK_CON_GAT_GATE_CLKCMU_DPU_BUS,
	CLK_CON_GAT_GATE_CLKCMU_FSYS_BUS,
	CLK_CON_GAT_GATE_CLKCMU_FSYS_MMC_CARD,
	CLK_CON_GAT_GATE_CLKCMU_FSYS_MMC_EMBD,
	CLK_CON_GAT_GATE_CLKCMU_FSYS_USB20DRD,
	CLK_CON_GAT_GATE_CLKCMU_G3D_BUS,
	CLK_CON_GAT_GATE_CLKCMU_MFC_BUS,
	CLK_CON_GAT_GATE_CLKCMU_MIF_BUSP,
	CLK_CON_GAT_GATE_CLKCMU_MODEM_SHARED0,
	CLK_CON_GAT_GATE_CLKCMU_MODEM_SHARED1,
	CLK_CON_GAT_GATE_CLKCMU_MODEM_SHARED2,
	CLK_CON_GAT_GATE_CLKCMU_PERI_BUS,
	CLK_CON_GAT_GATE_CLKCMU_PERI_IP,
	CLK_CON_GAT_GATE_CLKCMU_PERI_UART,
};

static const struct samsung_pll_clock top_pll_clks[] __initconst = {
	PLL(pll_309, CLK_FOUT_AUD_PLL, "fout_aud_pll", "oscclk",
	    PLL_LOCKTIME_PLL_AUD, PLL_CON3_PLL_AUD, NULL),
	PLL(pll_309, CLK_FOUT_SHARED0_PLL, "fout_shared0_pll", "oscclk",
	    PLL_LOCKTIME_PLL_SHARED0, PLL_CON3_PLL_SHARED0, NULL),
	PLL(pll_309, CLK_FOUT_SHARED1_PLL, "fout_shared1_pll", "oscclk",
	    PLL_LOCKTIME_PLL_SHARED1, PLL_CON3_PLL_SHARED1, NULL),
};

/* Parent clock list for CMU_TOP muxes */
PNAME(mout_cmu_cmuref_p)	= { "oscclk",
				    "dout_cmu_cmuref" };

/* Parent clock list for CMU_TOP muxes: for CMU_APM */
PNAME(mout_cmu_apm_bus_p)	= { "dout_shared0_div2",
				    "dout_shared0_div3" };

/* Parent clock list for CMU_TOP muxes: for CMU_CORE */
PNAME(mout_cmu_core_bus_p)	= { "dout_shared0_div2",
				    "dout_shared1_div3",
				    "dout_shared0_div3",
				    "dout_aud_div3" };

PNAME(mout_cmu_core_sss_p)	= { "dout_shared0_div2",
				    "dout_shared1_div3",
				    "dout_shared0_div3",
				    "dout_aud_div3"};

/* Parent clock list for CMU_TOP muxes: for CMU_CPUCL0 */
PNAME(mout_cmu_cpucl0_busp_p)	= { "dout_shared0_div3",
				    "dout_shared0_div4" };

PNAME(mout_cmu_cpucl0_cpu_p)	= { "fout_aud_pll",
				    "dout_shared1_div2",
				    "dout_shared0_div2",
				    "dout_shared1_div3",
				    "dout_aud_div2",
				    "dout_shared0_div3",
				    "dout_shared1_div4",
				    "dout_shared0_div4" };

PNAME(mout_cmu_cpucl0_dbg_p)	= { "dout_shared0_div3",
				    "dout_shared0_div4" };

/* Parent clock list for CMU_TOP muxes: for CMU_DPU */
PNAME(mout_cmu_dpu_audif_p)	= { "dout_aud_div2",
				    "dout_aud_div3" };

PNAME(mout_cmu_dpu_aud_bus_p)	= { "dout_aud_div2",
				    "dout_shared0_div3",
				    "dout_aud_div3",
				    "dout_shared0_div4" };

PNAME(mout_cmu_dpu_aud_cpu_p)	= { "fout_aud_pll",
				    "dout_shared1_div2",
				    "dout_shared0_div2",
				    "dout_shared1_div3",
				    "dout_aud_div2",
				    "dout_shared0_div3",
				    "dout_aud_div3",
				    "dout_aud_div4" };

PNAME(mout_cmu_dpu_bus_p)	= { "dout_shared1_div3",
				    "dout_shared0_div3",
				    "dout_shared0_div4" };

/* Parent clock list for CMU_TOP muxes: for CMU_FSYS */
PNAME(mout_cmu_fsys_bus_p)	= { "dout_shared0_div2",
				    "dout_shared1_div3" };

PNAME(mout_cmu_fsys_mmc_card_p)	= { "oscclk",
				    "dout_shared0_div2",
				    "dout_shared1_div3",
				    "dout_shared0_div3",
				    "dout_aud_div2" };

PNAME(mout_cmu_fsys_mmc_embd_p)	= { "oscclk",
				    "dout_shared0_div2",
				    "dout_shared1_div3",
				    "dout_shared0_div3",
				    "dout_aud_div2" };

PNAME(mout_cmu_fsys_usb20drd_p)	= { "oscclk",
				    "dout_shared0_div4" };

/* Parent clock list for CMU_TOP muxes: for CMU_G3D */
PNAME(mout_cmu_g3d_bus_p)	= { "dout_shared1_div2",
				    "dout_shared0_div2",
				    "dout_shared1_div3",
				    "dout_shared0_div3" };

/* Parent clock list for CMU_TOP muxes: for CMU_MFC */
PNAME(mout_cmu_mfc_bus_p)	= { "dout_shared1_div3",
				    "dout_shared0_div3",
				    "dout_shared1_div4",
				    "dout_shared0_div4" };

/* Parent clock list for CMU_TOP muxes: for CMU_MIF */
PNAME(mout_cmu_mif_busp_p)	= { "dout_shared0_div3",
				    "dout_shared0_div4" };

PNAME(mout_cmu_mif_switch_p)	= { "fout_shared1_pll",
				    "fout_shared0_pll",
				    "dout_shared1_div2",
				    "dout_shared0_div2",
				    "dout_shared1_div3",
				    "dout_shared0_div3",
				    "dout_shared1_div4",
				    "dout_shared0_div4" };

/* Parent clock list for CMU_TOP muxes: for CMU_MODEM */
PNAME(mout_cmu_modem_shared1_p)	= { "dout_shared1_div2",
				    "dout_aud_div2",
				    "dout_shared1_div3",
				    "dout_shared0_div3" };

/* Parent clock list for CMU_TOP muxes: for CMU_PERI */
PNAME(mout_cmu_peri_bus_p)	= { "dout_shared0_div3",
				    "dout_shared0_div4" };

PNAME(mout_cmu_peri_ip_p)	= { "oscclk",
				    "dout_shared0_div4",
				    "dout_shared1_div4",
				    "dout_aud_div3" };

PNAME(mout_cmu_peri_uart_p)	= { "oscclk",
				    "dout_shared0_div4",
				    "dout_shared1_div4",
				    "dout_aud_div3" };

static const struct samsung_mux_clock top_mux_clks[] __initconst = {
	/* APM (Active Power Management) */
	MUX(CLK_MOUT_CMU_APM_BUS, "mout_cmu_apm_bus",
	    mout_cmu_apm_bus_p,
	    CLK_CON_MUX_MUX_CLKCMU_APM_BUS,
	    0, 1),

	/* CMU (Clock Management Unit) */
	MUX(CLK_MOUT_CMU_CMUREF, "mout_cmu_cmuref",
	    mout_cmu_cmuref_p,
	    CLK_CON_MUX_MUX_CMU_CMUREF,
	    0, 1),

	/* CORE */
	MUX(CLK_MOUT_CMU_CORE_BUS, "mout_cmu_core_bus",
	    mout_cmu_core_bus_p,
	    CLK_CON_MUX_MUX_CLKCMU_CORE_BUS,
	    0, 2),
	MUX(CLK_MOUT_CMU_CORE_SSS, "mout_cmu_core_sss",
	    mout_cmu_core_sss_p,
	    CLK_CON_MUX_MUX_CLKCMU_CORE_SSS,
	    0, 2),

	/* CPUCL0 (CPU Cluster 0) */
	MUX(CLK_MOUT_CMU_CPUCL0_BUSP, "mout_cmu_cpucl0_busp",
	    mout_cmu_cpucl0_busp_p,
	    CLK_CON_MUX_MUX_CLKCMU_CPUCL0_BUSP,
	    0, 1),
	MUX(CLK_MOUT_CMU_CPUCL0_CPU, "mout_cmu_cpucl0_cpu",
	    mout_cmu_cpucl0_cpu_p,
	    CLK_CON_MUX_MUX_CLKCMU_CPUCL0_CPU,
	    0, 3),
	MUX(CLK_MOUT_CMU_CPUCL0_DBG, "mout_cmu_cpucl0_dbg",
	    mout_cmu_cpucl0_dbg_p,
	    CLK_CON_MUX_MUX_CLKCMU_CPUCL0_DBG,
	    0, 1),

	/* DPU (Display Processing Unit) */
	MUX(CLK_MOUT_CMU_DPU_AUDIF, "mout_cmu_dpu_audif",
	    mout_cmu_dpu_audif_p,
	    CLK_CON_MUX_MUX_CLKCMU_DPU_AUDIF,
	    0, 1),
	MUX(CLK_MOUT_CMU_DPU_AUD_BUS, "mout_cmu_dpu_aud_bus",
	    mout_cmu_dpu_aud_bus_p,
	    CLK_CON_MUX_MUX_CLKCMU_DPU_AUD_BUS,
	    0, 2),
	MUX(CLK_MOUT_CMU_DPU_AUD_CPU, "mout_cmu_dpu_aud_cpu",
	    mout_cmu_dpu_aud_cpu_p,
	    CLK_CON_MUX_MUX_CLKCMU_DPU_AUD_CPU,
	    0, 3),
	MUX(CLK_MOUT_CMU_DPU_BUS, "mout_cmu_dpu_bus",
	    mout_cmu_dpu_bus_p,
	    CLK_CON_MUX_MUX_CLKCMU_DPU_BUS,
	    0, 2),

	/* FSYS */
	MUX(CLK_MOUT_CMU_FSYS_BUS, "mout_cmu_fsys_bus",
	    mout_cmu_fsys_bus_p,
	    CLK_CON_MUX_MUX_CLKCMU_FSYS_BUS,
	    0, 1),
	MUX(CLK_MOUT_CMU_FSYS_MMC_CARD, "mout_cmu_fsys_mmc_card",
	    mout_cmu_fsys_mmc_card_p,
	    CLK_CON_MUX_MUX_CLKCMU_FSYS_MMC_CARD,
	    0, 3),
	MUX(CLK_MOUT_CMU_FSYS_MMC_EMBD, "mout_cmu_fsys_mmc_embd",
	    mout_cmu_fsys_mmc_embd_p,
	    CLK_CON_MUX_MUX_CLKCMU_FSYS_MMC_EMBD,
	    0, 3),
	MUX(CLK_MOUT_CMU_FSYS_USB20DRD, "mout_cmu_fsys_usb20drd",
	    mout_cmu_fsys_usb20drd_p,
	    CLK_CON_MUX_MUX_CLKCMU_FSYS_USB20DRD,
	    0, 1),

	/* G3D */
	MUX(CLK_MOUT_CMU_G3D_BUS, "mout_cmu_g3d_bus",
	    mout_cmu_g3d_bus_p,
	    CLK_CON_MUX_MUX_CLKCMU_G3D_BUS,
	    0, 2),

	/* MFC */
	MUX(CLK_MOUT_CMU_MFC_BUS, "mout_cmu_mfc_bus",
	    mout_cmu_mfc_bus_p,
	    CLK_CON_MUX_MUX_CLKCMU_MFC_BUS,
	    0, 2),

	/* MIF */
	MUX(CLK_MOUT_CMU_MIF_BUSP, "mout_cmu_mif_busp",
	    mout_cmu_mif_busp_p,
	    CLK_CON_MUX_MUX_CLKCMU_MIF_BUSP,
	    0, 1),
	MUX(CLK_MOUT_CMU_MIF_SWITCH, "mout_cmu_mif_switch",
	    mout_cmu_mif_switch_p,
	    CLK_CON_MUX_MUX_CLKCMU_MIF_SWITCH,
	    0, 3),

	/* MODEM */
	MUX(CLK_MOUT_CMU_MODEM_SHARED1, "mout_cmu_modem_shared1",
	    mout_cmu_modem_shared1_p,
	    CLK_CON_MUX_MUX_CLKCMU_MODEM_SHARED1,
	    0, 2),

	/* PERI */
	MUX(CLK_MOUT_CMU_PERI_BUS, "mout_cmu_peri_bus",
	    mout_cmu_peri_bus_p,
	    CLK_CON_MUX_MUX_CLKCMU_PERI_BUS,
	    0, 1),
	MUX(CLK_MOUT_CMU_PERI_IP, "mout_cmu_peri_ip",
	    mout_cmu_peri_ip_p,
	    CLK_CON_MUX_MUX_CLKCMU_PERI_IP,
	    0, 2),
	MUX(CLK_MOUT_CMU_PERI_UART, "mout_cmu_peri_uart",
	    mout_cmu_peri_uart_p,
	    CLK_CON_MUX_MUX_CLKCMU_PERI_UART,
	    0, 2),
};

static const struct samsung_div_clock top_div_clks[] __initconst = {
	/* APM */
	DIV(CLK_DOUT_CMU_APM_BUS, "dout_cmu_apm_bus",
	    "gout_cmu_apm_bus",
	    CLK_CON_DIV_CLKCMU_APM_BUS,
	    0, 3),

	/* CMU */
	DIV(CLK_DOUT_CMU_CMU_BOOST, "dout_cmu_cmu_boost",
	    "fout_shared0_pll",
	    CLK_CON_DIV_CLKCMU_CMU_BOOST,
	    0, 3),
	DIV(CLK_DOUT_CMU_CMUREF, "dout_cmu_cmuref",
	    "fout_shared0_pll",
	    CLK_CON_DIV_DIV_CLK_CMU_CMUREF,
	    0, 2),

	/* CORE */
	DIV(CLK_DOUT_CMU_CORE_BUS, "dout_cmu_core_bus",
	    "gout_cmu_core_bus",
	    CLK_CON_DIV_CLKCMU_CORE_BUS,
	    0, 4),
	DIV(CLK_DOUT_CMU_CORE_SSS, "dout_cmu_core_sss",
	    "gout_cmu_core_sss",
	    CLK_CON_DIV_CLKCMU_CORE_SSS,
	    0, 4),

	/* CPUCL0 */
	DIV(CLK_DOUT_CMU_CPUCL0_BUSP, "dout_cmu_cpucl0_busp",
	    "gout_cmu_cpucl0_busp",
	    CLK_CON_DIV_CLKCMU_CPUCL0_BUSP,
	    0, 3),
	DIV(CLK_DOUT_CMU_CPUCL0_CPU, "dout_cmu_cpucl0_cpu",
	    "gout_cmu_cpucl0_cpu",
	    CLK_CON_DIV_CLKCMU_CPUCL0_CPU,
	    0, 3),
	DIV(CLK_DOUT_CMU_CPUCL0_DBG, "dout_cmu_cpucl0_dbg",
	    "gout_cmu_cpucl0_dbg",
	    CLK_CON_DIV_CLKCMU_CPUCL0_DBG,
	    0, 3),

	/* DPU */
	DIV(CLK_DOUT_CMU_DPU_AUDIF, "dout_cmu_dpu_audif",
	    "gout_cmu_dpu_audif",
	    CLK_CON_DIV_CLKCMU_DPU_AUDIF,
	    0, 9),
	DIV(CLK_DOUT_CMU_DPU_AUD_BUS, "dout_cmu_dpu_aud_bus",
	    "gout_cmu_dpu_aud_bus",
	    CLK_CON_DIV_CLKCMU_DPU_AUD_BUS,
	    0, 3),
	DIV(CLK_DOUT_CMU_DPU_AUD_CPU, "dout_cmu_dpu_aud_cpu",
	    "gout_cmu_dpu_aud_cpu",
	    CLK_CON_DIV_CLKCMU_DPU_AUD_CPU,
	    0, 3),
	DIV(CLK_DOUT_CMU_DPU_BUS, "dout_cmu_dpu_bus",
	    "gout_cmu_dpu_bus",
	    CLK_CON_DIV_CLKCMU_DPU_BUS,
	    0, 3),

	/* FSYS */
	DIV(CLK_DOUT_CMU_FSYS_BUS, "dout_cmu_fsys_bus",
	    "gout_cmu_fsys_bus",
	    CLK_CON_DIV_CLKCMU_FSYS_BUS,
	    0, 4),
	DIV(CLK_DOUT_CMU_FSYS_MMC_CARD, "dout_cmu_fsys_mmc_card",
	    "gout_cmu_fsys_mmc_card",
	    CLK_CON_DIV_CLKCMU_FSYS_MMC_CARD,
	    0, 9),
	DIV(CLK_DOUT_CMU_FSYS_MMC_EMBD, "dout_cmu_fsys_mmc_embd",
	    "gout_cmu_fsys_mmc_embd",
	    CLK_CON_DIV_CLKCMU_FSYS_MMC_EMBD,
	    0, 9),
	DIV(CLK_DOUT_CMU_FSYS_USB20DRD, "dout_cmu_fsys_usb20drd",
	    "gout_cmu_fsys_usb20drd",
	    CLK_CON_DIV_CLKCMU_FSYS_USB20DRD,
	    0, 4),

	/* G3D */
	DIV(CLK_DOUT_CMU_G3D_BUS, "dout_cmu_g3d_bus",
	    "gout_cmu_g3d_bus",
	    CLK_CON_DIV_CLKCMU_G3D_BUS,
	    0, 3),

	/* MFC */
	DIV(CLK_DOUT_CMU_MFC_BUS, "dout_cmu_mfc_bus",
	    "gout_cmu_mfc_bus",
	    CLK_CON_DIV_CLKCMU_MFC_BUS,
	    0, 4),

	/* MIF */
	DIV(CLK_DOUT_CMU_MIF_BUSP, "dout_cmu_mif_busp",
	    "gout_cmu_mif_busp",
	    CLK_CON_DIV_CLKCMU_MIF_BUSP,
	    0, 3),

	/* PERI */
	DIV(CLK_DOUT_CMU_PERI_BUS, "dout_cmu_peri_bus",
	    "gout_cmu_peri_bus",
	    CLK_CON_DIV_CLKCMU_PERI_BUS,
	    0, 3),
	DIV(CLK_DOUT_CMU_PERI_IP, "dout_cmu_peri_ip",
	    "gout_cmu_peri_ip",
	    CLK_CON_DIV_CLKCMU_PERI_IP,
	    0, 4),
	DIV(CLK_DOUT_CMU_PERI_UART, "dout_cmu_peri_uart",
	    "gout_cmu_peri_uart",
	    CLK_CON_DIV_CLKCMU_PERI_UART,
	    0, 4),

	/* SHARED */
	DIV(CLK_DOUT_AP2CP_SHARED0_PLL, "dout_ap2cp_shared0_pll",
	    "gout_cmu_modem_shared0",
	    CLK_CON_DIV_AP2CP_SHARED0_PLL_CLK,
	    0, 3),
	DIV(CLK_DOUT_AP2CP_SHARED1_PLL, "dout_ap2cp_shared1_pll",
	    "gout_cmu_modem_shared1",
	    CLK_CON_DIV_AP2CP_SHARED1_PLL_CLK,
	    0, 3),
	DIV(CLK_DOUT_AP2CP_SHARED2_PLL, "dout_ap2cp_shared2_pll",
	    "gout_cmu_modem_shared2",
	    CLK_CON_DIV_AP2CP_SHARED2_PLL_CLK,
	    0, 3),
};

static const struct samsung_fixed_factor_clock top_fixed_factor_clks[] __initconst = {
	FFACTOR(CLK_DOUT_SHARED0_DIV2, "dout_shared0_div2", "fout_shared0_pll",
		1, 2, 0),
	FFACTOR(CLK_DOUT_SHARED0_DIV3, "dout_shared0_div3", "fout_shared0_pll",
		1, 3, 0),
	FFACTOR(CLK_DOUT_SHARED0_DIV4, "dout_shared0_div4", "fout_shared0_pll",
		1, 4, 0),
	FFACTOR(CLK_DOUT_SHARED1_DIV2, "dout_shared1_div2", "fout_shared1_pll",
		1, 2, 0),
	FFACTOR(CLK_DOUT_SHARED1_DIV3, "dout_shared1_div3", "fout_shared1_pll",
		1, 3, 0),
	FFACTOR(CLK_DOUT_SHARED1_DIV4, "dout_shared1_div4", "fout_shared1_pll",
		1, 4, 0),
	FFACTOR(CLK_DOUT_AUD_DIV2, "dout_aud_div2", "fout_aud_pll",
		1, 2, 0),
	FFACTOR(CLK_DOUT_AUD_DIV3, "dout_aud_div3", "fout_aud_pll",
		1, 3, 0),
	FFACTOR(CLK_DOUT_AUD_DIV4, "dout_aud_div4", "fout_aud_pll",
		1, 4, 0),
};

static const struct samsung_gate_clock top_gate_clks[] __initconst = {
	/* APM */
	GATE(CLK_GOUT_CMU_APM_BUS, "gout_cmu_apm_bus",
	     "mout_cmu_apm_bus",
	     CLK_CON_GAT_GATE_CLKCMU_APM_BUS,
	     21, 0, 0),

	/* CORE */
	GATE(CLK_GOUT_CMU_CORE_BUS, "gout_cmu_core_bus",
	     "mout_cmu_core_bus",
	     CLK_CON_GAT_GATE_CLKCMU_CORE_BUS,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_CORE_SSS, "gout_cmu_core_sss",
	     "mout_cmu_core_sss",
	     CLK_CON_GAT_GATE_CLKCMU_CORE_SSS,
	     21, 0, 0),

	/* CPUCL0 */
	GATE(CLK_GOUT_CMU_CPUCL0_BUSP, "gout_cmu_cpucl0_busp",
	     "mout_cmu_cpucl0_busp",
	     CLK_CON_GAT_GATE_CLKCMU_CPUCL0_BUSP,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_CPUCL0_CPU, "gout_cmu_cpucl0_cpu",
	     "mout_cmu_cpucl0_cpu",
	     CLK_CON_GAT_GATE_CLKCMU_CPUCL0_CPU,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_CPUCL0_DBG, "gout_cmu_cpucl0_dbg",
	     "mout_cmu_cpucl0_dbg",
	     CLK_CON_GAT_GATE_CLKCMU_CPUCL0_DBG,
	     21, 0, 0),

	/* DPU */
	GATE(CLK_GOUT_CMU_DPU_AUDIF, "gout_cmu_dpu_audif",
	     "mout_cmu_dpu_audif",
	     CLK_CON_GAT_GATE_CLKCMU_DPU_AUDIF,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_DPU_AUD_BUS, "gout_cmu_dpu_aud_bus",
	     "mout_cmu_dpu_aud_bus",
	     CLK_CON_GAT_GATE_CLKCMU_DPU_AUD_BUS,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_DPU_AUD_CPU, "gout_cmu_dpu_aud_cpu",
	     "mout_cmu_dpu_aud_cpu",
	     CLK_CON_GAT_GATE_CLKCMU_DPU_AUD_CPU,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_DPU_BUS, "gout_cmu_dpu_bus",
	     "mout_cmu_dpu_bus",
	     CLK_CON_GAT_GATE_CLKCMU_DPU_BUS,
	     /* feeds the bootloader's display and the registers of BLK_DPU */
	     21, CLK_IS_CRITICAL, 0),

	/* FSYS */
	GATE(CLK_GOUT_CMU_FSYS_BUS, "gout_cmu_fsys_bus",
	     "mout_cmu_fsys_bus",
	     CLK_CON_GAT_GATE_CLKCMU_FSYS_BUS,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_FSYS_MMC_CARD, "gout_cmu_fsys_mmc_card",
	     "mout_cmu_fsys_mmc_card",
	     CLK_CON_GAT_GATE_CLKCMU_FSYS_MMC_CARD,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_FSYS_MMC_EMBD, "gout_cmu_fsys_mmc_embd",
	     "mout_cmu_fsys_mmc_embd",
	     CLK_CON_GAT_GATE_CLKCMU_FSYS_MMC_EMBD,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_FSYS_USB20DRD, "gout_cmu_fsys_usb20drd",
	     "mout_cmu_fsys_usb20drd",
	     CLK_CON_GAT_GATE_CLKCMU_FSYS_USB20DRD,
	     21, 0, 0),

	/* G3D */
	GATE(CLK_GOUT_CMU_G3D_BUS, "gout_cmu_g3d_bus",
	     "mout_cmu_g3d_bus",
	     CLK_CON_GAT_GATE_CLKCMU_G3D_BUS,
	     21, 0, 0),

	/* MFC */
	GATE(CLK_GOUT_CMU_MFC_BUS, "gout_cmu_mfc_bus",
	     "mout_cmu_mfc_bus",
	     CLK_CON_GAT_GATE_CLKCMU_MFC_BUS,
	     21, 0, 0),

	/* MIF */
	GATE(CLK_GOUT_CMU_MIF_SWITCH, "gout_cmu_mif_switch",
	     "mout_cmu_mif_switch",
	     CLK_CON_GAT_CLKCMU_MIF_SWITCH,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_MIF_BUSP, "gout_cmu_mif_busp",
	     "mout_cmu_mif_busp",
	     CLK_CON_GAT_GATE_CLKCMU_MIF_BUSP,
	     21, 0, 0),

	/* MODEM */
	GATE(CLK_GOUT_CMU_MODEM_SHARED0, "gout_cmu_modem_shared0",
	     "fout_shared0_pll",
	     CLK_CON_GAT_GATE_CLKCMU_MODEM_SHARED0,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_MODEM_SHARED1, "gout_cmu_modem_shared1",
	     "mout_cmu_modem_shared1",
	     CLK_CON_GAT_GATE_CLKCMU_MODEM_SHARED1,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_MODEM_SHARED2, "gout_cmu_modem_shared2",
	     "fout_shared0_pll",
	     CLK_CON_GAT_GATE_CLKCMU_MODEM_SHARED2,
	     21, 0, 0),

	/* PERI */
	GATE(CLK_GOUT_CMU_PERI_BUS, "gout_cmu_peri_bus",
	     "mout_cmu_peri_bus",
	     CLK_CON_GAT_GATE_CLKCMU_PERI_BUS,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_PERI_IP, "gout_cmu_peri_ip",
	     "mout_cmu_peri_ip",
	     CLK_CON_GAT_GATE_CLKCMU_PERI_IP,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_PERI_UART, "gout_cmu_peri_uart",
	     "mout_cmu_peri_uart",
	     CLK_CON_GAT_GATE_CLKCMU_PERI_UART,
	     21, 0, 0),
};

static const unsigned long drcg_sysreg[] __initconst = {
	EXYNOS5515_DRCG_EN_OFFSET,
};

static const struct samsung_cmu_info top_cmu_info __initconst = {
	.pll_clks		= top_pll_clks,
	.nr_pll_clks		= ARRAY_SIZE(top_pll_clks),
	.mux_clks		= top_mux_clks,
	.nr_mux_clks		= ARRAY_SIZE(top_mux_clks),
	.div_clks		= top_div_clks,
	.nr_div_clks		= ARRAY_SIZE(top_div_clks),
	.fixed_factor_clks	= top_fixed_factor_clks,
	.nr_fixed_factor_clks	= ARRAY_SIZE(top_fixed_factor_clks),
	.gate_clks		= top_gate_clks,
	.nr_gate_clks		= ARRAY_SIZE(top_gate_clks),
	.nr_clk_ids		= CLKS_NR_TOP,
	.clk_regs		= top_clk_regs,
	.nr_clk_regs		= ARRAY_SIZE(top_clk_regs),
	.sysreg_clk_regs	= drcg_sysreg,
	.nr_sysreg_clk_regs	= ARRAY_SIZE(drcg_sysreg),
	.auto_clock_gate	= true,
	.gate_dbg_offset	= EXYNOS5515_GATE_DBG_OFFSET,
	.option_offset		= CMU_CMU_TOP_CONTROLLER_OPTION,
	.drcg_offset		= EXYNOS5515_DRCG_EN_OFFSET,
};

static void __init exynos5515_cmu_top_init(struct device_node *np)
{
	exynos_arm64_register_cmu(NULL, np, &top_cmu_info);
}

/* Register CMU_TOP early, as it's a dependency for other early domains */
CLK_OF_DECLARE(exynos5515_cmu_top, "samsung,exynos5515-cmu-top",
	       exynos5515_cmu_top_init);

/* ---- CMU_PERI ------------------------------------------------------------ */

/*
 * CMU_PERI:	0x10030000
 * SYSREG_PERI:	0x10020000
 */

#define PLL_CON0_MUX_CLKCMU_PERI_BUS_USER					0x0600
#define PLL_CON1_MUX_CLKCMU_PERI_BUS_USER					0x0604
#define PLL_CON0_MUX_CLKCMU_PERI_IP_USER					0x0610
#define PLL_CON1_MUX_CLKCMU_PERI_IP_USER					0x0614
#define PLL_CON0_MUX_CLKCMU_PERI_UART_USER					0x0620
#define PLL_CON1_MUX_CLKCMU_PERI_UART_USER					0x0624
#define PERI_CMU_PERI_CONTROLLER_OPTION						0x0800
#define CLK_CON_MUX_MUX_CLK_PERI_SPI						0x1000
#define CLK_CON_MUX_MUX_CLK_PERI_USI00_USI					0x1004
#define CLK_CON_DIV_CLKCMU_OTP							0x1800
#define CLK_CON_DIV_DIV_CLK_PERI_I2C_0						0x1804
#define CLK_CON_DIV_DIV_CLK_PERI_I2C_1						0x1808
#define CLK_CON_DIV_DIV_CLK_PERI_I2C_2						0x180c
#define CLK_CON_DIV_DIV_CLK_PERI_I2C_3						0x1810
#define CLK_CON_DIV_DIV_CLK_PERI_SPI						0x1814
#define CLK_CON_DIV_DIV_CLK_PERI_USI00_I2C					0x1818
#define CLK_CON_DIV_DIV_CLK_PERI_USI00_USI					0x181c
#define CLK_CON_GAT_CLK_BLK_PERI_UID_BUSIF_TMU_IPCLKPORT_PCLK			0x2000
#define CLK_CON_GAT_CLK_BLK_PERI_UID_D_TZPC_PERI_IPCLKPORT_PCLK			0x2004
#define CLK_CON_GAT_CLK_BLK_PERI_UID_GPIO_PERI_IPCLKPORT_PCLK			0x2008
#define CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_0_IPCLKPORT_IPCLK			0x200c
#define CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_0_IPCLKPORT_PCLK			0x2010
#define CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_1_IPCLKPORT_IPCLK			0x2014
#define CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_1_IPCLKPORT_PCLK			0x2018
#define CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_2_IPCLKPORT_IPCLK			0x201c
#define CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_2_IPCLKPORT_PCLK			0x2020
#define CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_3_IPCLKPORT_IPCLK			0x2024
#define CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_3_IPCLKPORT_PCLK			0x2028
#define CLK_CON_GAT_CLK_BLK_PERI_UID_MCT_IPCLKPORT_PCLK				0x202c
#define CLK_CON_GAT_CLK_BLK_PERI_UID_OTP_CON_TOP_IPCLKPORT_I_OSCCLK		0x2030
#define CLK_CON_GAT_CLK_BLK_PERI_UID_OTP_CON_TOP_IPCLKPORT_PCLK			0x2034
#define CLK_CON_GAT_CLK_BLK_PERI_UID_PERI_CMU_PERI_IPCLKPORT_PCLK		0x2038
#define CLK_CON_GAT_CLK_BLK_PERI_UID_PWM_MOTOR_IPCLKPORT_I_PCLK_S0		0x203c
#define CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_BUS_IPCLKPORT_CLK	0x2040
#define CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_I2C_0_IPCLKPORT_CLK	0x2044
#define CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_I2C_1_IPCLKPORT_CLK	0x2048
#define CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_I2C_2_IPCLKPORT_CLK	0x204c
#define CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_I2C_3_IPCLKPORT_CLK	0x2050
#define CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_OSCCLK_IPCLKPORT_CLK	0x2054
#define CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_SPI_IPCLKPORT_CLK	0x2058
#define CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_UART_IPCLKPORT_CLK	0x205c
#define CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_USI00_I2C_IPCLKPORT_CLK	0x2060
#define CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_USI00_USI_IPCLKPORT_CLK	0x2064
#define CLK_CON_GAT_CLK_BLK_PERI_UID_SLH_AXI_MI_P_PERI_IPCLKPORT_I_CLK		0x2068
#define CLK_CON_GAT_CLK_BLK_PERI_UID_SYSREG_PERI_IPCLKPORT_PCLK			0x206c
#define CLK_CON_GAT_CLK_BLK_PERI_UID_USI00_I2C_IPCLKPORT_IPCLK			0x2070
#define CLK_CON_GAT_CLK_BLK_PERI_UID_USI00_I2C_IPCLKPORT_PCLK			0x2074
#define CLK_CON_GAT_CLK_BLK_PERI_UID_USI00_USI_IPCLKPORT_IPCLK			0x2078
#define CLK_CON_GAT_CLK_BLK_PERI_UID_USI00_USI_IPCLKPORT_PCLK			0x207c
#define CLK_CON_GAT_CLK_BLK_PERI_UID_USI_SPI_IPCLKPORT_IPCLK			0x2080
#define CLK_CON_GAT_CLK_BLK_PERI_UID_USI_SPI_IPCLKPORT_PCLK			0x2084
#define CLK_CON_GAT_CLK_BLK_PERI_UID_USI_UART_IPCLKPORT_IPCLK			0x2088
#define CLK_CON_GAT_CLK_BLK_PERI_UID_USI_UART_IPCLKPORT_PCLK			0x208c
#define CLK_CON_GAT_CLK_BLK_PERI_UID_WDT0_IPCLKPORT_PCLK			0x2090
#define CLK_CON_GAT_CLK_BLK_PERI_UID_WDT1_IPCLKPORT_PCLK			0x2094
#define CLK_CON_GAT_GATE_CLK_PERI_I2C_0						0x2098
#define CLK_CON_GAT_GATE_CLK_PERI_I2C_1						0x209c
#define CLK_CON_GAT_GATE_CLK_PERI_I2C_2						0x20a0
#define CLK_CON_GAT_GATE_CLK_PERI_I2C_3						0x20a4
#define CLK_CON_GAT_GATE_CLK_PERI_USI00_I2C					0x20a8

static const unsigned long peri_clk_regs[] __initconst = {
	PLL_CON0_MUX_CLKCMU_PERI_BUS_USER,
	PLL_CON1_MUX_CLKCMU_PERI_BUS_USER,
	PLL_CON0_MUX_CLKCMU_PERI_IP_USER,
	PLL_CON1_MUX_CLKCMU_PERI_IP_USER,
	PLL_CON0_MUX_CLKCMU_PERI_UART_USER,
	PLL_CON1_MUX_CLKCMU_PERI_UART_USER,
	PERI_CMU_PERI_CONTROLLER_OPTION,
	CLK_CON_MUX_MUX_CLK_PERI_SPI,
	CLK_CON_MUX_MUX_CLK_PERI_USI00_USI,
	CLK_CON_DIV_CLKCMU_OTP,
	CLK_CON_DIV_DIV_CLK_PERI_I2C_0,
	CLK_CON_DIV_DIV_CLK_PERI_I2C_1,
	CLK_CON_DIV_DIV_CLK_PERI_I2C_2,
	CLK_CON_DIV_DIV_CLK_PERI_I2C_3,
	CLK_CON_DIV_DIV_CLK_PERI_SPI,
	CLK_CON_DIV_DIV_CLK_PERI_USI00_I2C,
	CLK_CON_DIV_DIV_CLK_PERI_USI00_USI,
	CLK_CON_GAT_CLK_BLK_PERI_UID_BUSIF_TMU_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_D_TZPC_PERI_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_GPIO_PERI_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_0_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_0_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_1_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_1_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_2_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_2_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_3_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_3_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_MCT_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_OTP_CON_TOP_IPCLKPORT_I_OSCCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_OTP_CON_TOP_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_PERI_CMU_PERI_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_PWM_MOTOR_IPCLKPORT_I_PCLK_S0,
	CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_BUS_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_I2C_0_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_I2C_1_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_I2C_2_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_I2C_3_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_OSCCLK_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_SPI_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_UART_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_USI00_I2C_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_USI00_USI_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_SLH_AXI_MI_P_PERI_IPCLKPORT_I_CLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_SYSREG_PERI_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_USI00_I2C_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_USI00_I2C_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_USI00_USI_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_USI00_USI_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_USI_SPI_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_USI_SPI_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_USI_UART_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_USI_UART_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_WDT0_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_PERI_UID_WDT1_IPCLKPORT_PCLK,
	CLK_CON_GAT_GATE_CLK_PERI_I2C_0,
	CLK_CON_GAT_GATE_CLK_PERI_I2C_1,
	CLK_CON_GAT_GATE_CLK_PERI_I2C_2,
	CLK_CON_GAT_GATE_CLK_PERI_I2C_3,
	CLK_CON_GAT_GATE_CLK_PERI_USI00_I2C,
};

/* Parent clock list for CMU_PERI muxes */
PNAME(mout_pll_peri_bus_user_p)		= { "oscclk",
					    "mout_cmu_peri_bus" };

PNAME(mout_pll_peri_ip_user_p)		= { "oscclk",
					    "mout_cmu_peri_ip" };

/* Parent clock list for CMU_PERI muxes: for SPI */
PNAME(mout_peri_spi_p)			= { "oscclk",
					    "mout_pll_peri_ip_user" };

/* Parent clock list for CMU_PERI muxes: for UART */
PNAME(mout_pll_peri_uart_user_p)	= { "oscclk",
					    "mout_cmu_peri_uart" };

/* Parent clock list for CMU_PERI muxes: for USI */
PNAME(mout_peri_usi00_usi_p)		= { "oscclk",
					    "mout_pll_peri_ip_user" };

static const struct samsung_mux_clock peri_mux_clks[] __initconst = {
	/* BUS */
	MUX(CLK_MOUT_PLL_PERI_BUS_USER, "mout_pll_peri_bus_user",
	    mout_pll_peri_bus_user_p,
	    PLL_CON0_MUX_CLKCMU_PERI_BUS_USER,
	    4, 1),

	/* IP */
	MUX(CLK_MOUT_PLL_PERI_IP_USER, "mout_pll_peri_ip_user",
	    mout_pll_peri_ip_user_p,
	    PLL_CON0_MUX_CLKCMU_PERI_IP_USER,
	    4, 1),

	/* SPI */
	MUX(CLK_MOUT_PERI_SPI, "mout_peri_spi",
	    mout_peri_spi_p,
	    CLK_CON_MUX_MUX_CLK_PERI_SPI,
	    0, 1),

	/* UART */
	MUX(CLK_MOUT_PLL_PERI_UART_USER, "mout_pll_peri_uart_user",
	    mout_pll_peri_uart_user_p,
	    PLL_CON0_MUX_CLKCMU_PERI_UART_USER,
	    4, 1),

	/* USI (Universal Serial Interface) */
	MUX(CLK_MOUT_PERI_USI00_USI, "mout_peri_usi00_usi",
	    mout_peri_usi00_usi_p,
	    CLK_CON_MUX_MUX_CLK_PERI_USI00_USI,
	    0, 1),
};

static const struct samsung_div_clock peri_div_clks[] __initconst = {
	/* I2C */
	DIV(CLK_DOUT_PERI_I2C_0, "dout_peri_i2c_0",
	    "gout_peri_i2c_0",
	    CLK_CON_DIV_DIV_CLK_PERI_I2C_0,
	    0, 4),
	DIV(CLK_DOUT_PERI_I2C_1, "dout_peri_i2c_1",
	    "gout_peri_i2c_1",
	    CLK_CON_DIV_DIV_CLK_PERI_I2C_1,
	    0, 4),
	DIV(CLK_DOUT_PERI_I2C_2, "dout_peri_i2c_2",
	    "gout_peri_i2c_2",
	    CLK_CON_DIV_DIV_CLK_PERI_I2C_2,
	    0, 4),
	DIV(CLK_DOUT_PERI_I2C_3, "dout_peri_i2c_3",
	    "gout_peri_i2c_3",
	    CLK_CON_DIV_DIV_CLK_PERI_I2C_3,
	    0, 4),

	/* SPI */
	DIV(CLK_DOUT_PERI_SPI, "dout_peri_spi",
	    "mout_peri_spi",
	    CLK_CON_DIV_DIV_CLK_PERI_SPI,
	    0, 5),

	/* USI */
	DIV(CLK_DOUT_PERI_USI00_I2C, "dout_peri_usi00_i2c",
	    "gout_peri_usi00_i2c",
	    CLK_CON_DIV_DIV_CLK_PERI_USI00_I2C,
	    0, 4),
	DIV(CLK_DOUT_PERI_USI00_USI, "dout_peri_usi00_usi",
	    "mout_peri_usi00_usi",
	    CLK_CON_DIV_DIV_CLK_PERI_USI00_USI,
	    0, 5),
};

static const struct samsung_fixed_factor_clock peri_fixed_factor_clks[] __initconst = {
	/* OTP (One-Time Programmable eFuses) */
	FFACTOR(CLK_DOUT_PERI_OTP, "dout_peri_otp", "oscclk",
		1, 8, 0),
};

static const struct samsung_gate_clock peri_gate_clks[] __initconst = {
	/* BUS */
	GATE(CLK_GOUT_PERI_BUSIF_TMU_PCLK, "gout_peri_busif_tmu_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_BUSIF_TMU_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_BUS_CLK, "gout_peri_bus_clk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_BUS_IPCLKPORT_CLK,
	     21, 0, 0),

	/* CMU */
	GATE(CLK_GOUT_PERI_CMU_PCLK, "gout_peri_cmu_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_PERI_CMU_PERI_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* GPIO */
	GATE(CLK_GOUT_PERI_GPIO_PCLK, "gout_peri_gpio_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_GPIO_PERI_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* I2C */
	GATE(CLK_GOUT_PERI_I2C_0_IPCLK, "gout_peri_i2c_0_ipclk",
	     "dout_peri_i2c_0",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_0_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_0_PCLK, "gout_peri_i2c_0_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_1_IPCLK, "gout_peri_i2c_1_ipclk",
	     "dout_peri_i2c_1",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_1_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_1_PCLK, "gout_peri_i2c_1_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_2_IPCLK, "gout_peri_i2c_2_ipclk",
	     "dout_peri_i2c_2",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_2_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_2_PCLK, "gout_peri_i2c_2_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_2_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_3_IPCLK, "gout_peri_i2c_3_ipclk",
	     "dout_peri_i2c_3",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_3_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_3_PCLK, "gout_peri_i2c_3_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_I2C_3_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_0_CLK, "gout_peri_i2c_0_clk",
	     "dout_peri_i2c_0",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_I2C_0_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_1_CLK, "gout_peri_i2c_1_clk",
	     "dout_peri_i2c_1",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_I2C_1_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_2_CLK, "gout_peri_i2c_2_clk",
	     "dout_peri_i2c_2",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_I2C_2_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_3_CLK, "gout_peri_i2c_3_clk",
	     "dout_peri_i2c_3",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_I2C_3_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_0, "gout_peri_i2c_0",
	     "mout_pll_peri_ip_user",
	     CLK_CON_GAT_GATE_CLK_PERI_I2C_0,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_1, "gout_peri_i2c_1",
	     "mout_pll_peri_ip_user",
	     CLK_CON_GAT_GATE_CLK_PERI_I2C_1,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_2, "gout_peri_i2c_2",
	     "mout_pll_peri_ip_user",
	     CLK_CON_GAT_GATE_CLK_PERI_I2C_2,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_I2C_3, "gout_peri_i2c_3",
	     "mout_pll_peri_ip_user",
	     CLK_CON_GAT_GATE_CLK_PERI_I2C_3,
	     21, 0, 0),

	/* MCT (Multi-Core Timer) */
	GATE(CLK_GOUT_PERI_MCT_PCLK, "gout_peri_mct_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_MCT_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* OTP */
	GATE(CLK_GOUT_PERI_OTP_OSCCLK, "gout_peri_otp_oscclk",
	     "oscclk",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_OTP_CON_TOP_IPCLKPORT_I_OSCCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_OTP_PCLK, "gout_peri_otp_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_OTP_CON_TOP_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* OSCCLK */
	GATE(CLK_GOUT_PERI_OSCCLK, "gout_peri_oscclk",
	     "oscclk",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_OSCCLK_IPCLKPORT_CLK,
	     21, 0, 0),

	/* PWM */
	GATE(CLK_GOUT_PERI_PWM_MOTOR_PCLK, "gout_peri_pwm_motor_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_PWM_MOTOR_IPCLKPORT_I_PCLK_S0,
	     21, 0, 0),

	/* SPI */
	GATE(CLK_GOUT_PERI_SPI_CLK, "gout_peri_spi_clk",
	     "dout_peri_spi",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_SPI_IPCLKPORT_CLK,
	     21, 0, 0),

	/* SYSREG */
	GATE(CLK_GOUT_PERI_SYSREG_PCLK, "gout_peri_sysreg_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_SYSREG_PERI_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* TZ */
	GATE(CLK_GOUT_PERI_D_TZPC_PCLK, "gout_peri_d_tzpc_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_D_TZPC_PERI_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* UART */
	GATE(CLK_GOUT_PERI_UART_CLK, "gout_peri_uart_clk",
	     "mout_pll_peri_uart_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_UART_IPCLKPORT_CLK,
	     21, 0, 0),

	/* USI */
	GATE(CLK_GOUT_PERI_USI00_I2C_CLK, "gout_peri_usi00_i2c_clk",
	     "dout_peri_usi00_i2c",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_USI00_I2C_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_USI00_USI_CLK, "gout_peri_usi00_usi_clk",
	     "dout_peri_usi00_usi",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_RSTNSYNC_CLK_PERI_USI00_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_USI00_I2C_IPCLK, "gout_peri_usi00_i2c_ipclk",
	     "dout_peri_usi00_i2c",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_USI00_I2C_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_USI00_I2C_PCLK, "gout_peri_usi00_i2c_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_USI00_I2C_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_USI00_USI_IPCLK, "gout_peri_usi00_usi_ipclk",
	     "dout_peri_usi00_usi",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_USI00_USI_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_USI00_USI_PCLK, "gout_peri_usi00_usi_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_USI00_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_USI_SPI_IPCLK, "gout_peri_usi_spi_ipclk",
	     "dout_peri_spi",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_USI_SPI_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_USI_SPI_PCLK, "gout_peri_usi_spi_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_USI_SPI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_USI_UART_IPCLK, "gout_peri_usi_uart_ipclk",
	     "mout_pll_peri_uart_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_USI_UART_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_USI_UART_PCLK, "gout_peri_usi_uart_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_USI_UART_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_USI00_I2C, "gout_peri_usi00_i2c",
	     "mout_pll_peri_ip_user",
	     CLK_CON_GAT_GATE_CLK_PERI_USI00_I2C,
	     21, 0, 0),

	/* WDT (Watchdog Timer) */
	GATE(CLK_GOUT_PERI_WDT0_PCLK, "gout_peri_wdt0_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_WDT0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERI_WDT1_PCLK, "gout_peri_wdt1_pclk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_WDT1_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* UNKNOWN */
	GATE(CLK_GOUT_PERI_SLH_AXI_MI_P_CLK, "gout_peri_slh_axi_mi_p_clk",
	     "mout_pll_peri_bus_user",
	     CLK_CON_GAT_CLK_BLK_PERI_UID_SLH_AXI_MI_P_PERI_IPCLKPORT_I_CLK,
	     21, 0, 0),
};

static const struct samsung_cmu_info peri_cmu_info __initconst = {
	.mux_clks		= peri_mux_clks,
	.nr_mux_clks		= ARRAY_SIZE(peri_mux_clks),
	.div_clks		= peri_div_clks,
	.nr_div_clks		= ARRAY_SIZE(peri_div_clks),
	.fixed_factor_clks	= peri_fixed_factor_clks,
	.nr_fixed_factor_clks	= ARRAY_SIZE(peri_fixed_factor_clks),
	.gate_clks		= peri_gate_clks,
	.nr_gate_clks		= ARRAY_SIZE(peri_gate_clks),
	.nr_clk_ids		= CLKS_NR_PERI,
	.clk_regs		= peri_clk_regs,
	.nr_clk_regs		= ARRAY_SIZE(peri_clk_regs),
	.sysreg_clk_regs	= drcg_sysreg,
	.nr_sysreg_clk_regs	= ARRAY_SIZE(drcg_sysreg),
	.clk_name		= "bus",
	.auto_clock_gate	= true,
	.gate_dbg_offset	= EXYNOS5515_GATE_DBG_OFFSET,
	.option_offset		= PERI_CMU_PERI_CONTROLLER_OPTION,
	.drcg_offset		= EXYNOS5515_DRCG_EN_OFFSET,
};

static void __init exynos5515_cmu_peri_init(struct device_node *np)
{
	exynos_arm64_register_cmu(NULL, np, &peri_cmu_info);
}

/* Register CMU_PERI early, as it's a dependency for the MCT. */
CLK_OF_DECLARE(exynos5515_cmu_peri, "samsung,exynos5515-cmu-peri",
	       exynos5515_cmu_peri_init);

/* ---- CMU_FSYS ------------------------------------------------------------ */

/*
 * CMU_FSYS:	0x10400000
 * SYSREG_FSYS:	0x10420000
 */

#define PLL_CON0_MUX_CLKCMU_FSYS_BUS_USER						0x0600
#define PLL_CON1_MUX_CLKCMU_FSYS_BUS_USER						0x0604
#define PLL_CON0_MUX_CLKCMU_FSYS_MMC_CARD_USER						0x0610
#define PLL_CON1_MUX_CLKCMU_FSYS_MMC_CARD_USER						0x0614
#define PLL_CON0_MUX_CLKCMU_FSYS_MMC_EMBD_USER						0x0620
#define PLL_CON1_MUX_CLKCMU_FSYS_MMC_EMBD_USER						0x0624
#define PLL_CON0_MUX_CLKCMU_FSYS_USB20DRD_USER						0x0630
#define PLL_CON1_MUX_CLKCMU_FSYS_USB20DRD_USER						0x0634
#define FSYS_CMU_FSYS_CONTROLLER_OPTION							0x0800
#define CLK_CON_GAT_CLK_BLK_FSYS_UID_FSYS_CMU_FSYS_IPCLKPORT_PCLK			0x2000
#define CLK_CON_GAT_CLK_BLK_FSYS_UID_MMC_CARD_IPCLKPORT_SDCLKIN				0x2004
#define CLK_CON_GAT_CLK_BLK_FSYS_UID_MMC_EMBD_IPCLKPORT_SDCLKIN				0x2008
#define CLK_CON_GAT_CLK_BLK_FSYS_UID_RSTNSYNC_CLK_FSYS_OSCCLK_IPCLKPORT_CLK		0x200c
#define CLK_CON_GAT_CLK_BLK_FSYS_UID_USB20DRD_TOP_IPCLKPORT_I_USB20DRD_REF_CLK_50	0x2010
#define CLK_CON_GAT_CLK_BLK_FSYS_UID_USB20DRD_TOP_IPCLKPORT_I_USB20_PHY_REFCLK_26	0x2014
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_D_TZPC_FSYS_IPCLKPORT_PCLK			0x2018
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_GPIO_FSYS_IPCLKPORT_PCLK				0x201c
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_MMC_CARD_IPCLKPORT_I_ACLK				0x2020
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_MMC_EMBD_IPCLKPORT_I_ACLK				0x2024
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_PPMU_FSYS_IPCLKPORT_ACLK				0x2028
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_PPMU_FSYS_IPCLKPORT_PCLK				0x202c
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_RSTNSYNC_CLK_FSYS_BUS_IPCLKPORT_CLK		0x2030
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_SLH_AXI_MI_P_FSYS_IPCLKPORT_I_CLK			0x2034
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_SLH_AXI_SI_D_FSYS_IPCLKPORT_I_CLK			0x2038
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_SYSREG_FSYS_IPCLKPORT_PCLK			0x203c
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_USB20DRD_TOP_IPCLKPORT_ACLK_PHYCTRL_20		0x2040
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_USB20DRD_TOP_IPCLKPORT_BUS_CLK_EARLY		0x2044
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_US_64TO128_FSYS_IPCLKPORT_ACLK			0x2048
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_XIU_D_FSYS_IPCLKPORT_ACLK				0x204c
#define CLK_CON_GAT_GOUT_BLK_FSYS_UID_XIU_P_FSYS_IPCLKPORT_ACLK				0x2050

static const unsigned long fsys_clk_regs[] = {
	PLL_CON0_MUX_CLKCMU_FSYS_BUS_USER,
	PLL_CON1_MUX_CLKCMU_FSYS_BUS_USER,
	PLL_CON0_MUX_CLKCMU_FSYS_MMC_CARD_USER,
	PLL_CON1_MUX_CLKCMU_FSYS_MMC_CARD_USER,
	PLL_CON0_MUX_CLKCMU_FSYS_MMC_EMBD_USER,
	PLL_CON1_MUX_CLKCMU_FSYS_MMC_EMBD_USER,
	PLL_CON0_MUX_CLKCMU_FSYS_USB20DRD_USER,
	PLL_CON1_MUX_CLKCMU_FSYS_USB20DRD_USER,
	FSYS_CMU_FSYS_CONTROLLER_OPTION,
	CLK_CON_GAT_CLK_BLK_FSYS_UID_FSYS_CMU_FSYS_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_FSYS_UID_MMC_CARD_IPCLKPORT_SDCLKIN,
	CLK_CON_GAT_CLK_BLK_FSYS_UID_MMC_EMBD_IPCLKPORT_SDCLKIN,
	CLK_CON_GAT_CLK_BLK_FSYS_UID_RSTNSYNC_CLK_FSYS_OSCCLK_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_FSYS_UID_USB20DRD_TOP_IPCLKPORT_I_USB20DRD_REF_CLK_50,
	CLK_CON_GAT_CLK_BLK_FSYS_UID_USB20DRD_TOP_IPCLKPORT_I_USB20_PHY_REFCLK_26,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_D_TZPC_FSYS_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_GPIO_FSYS_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_MMC_CARD_IPCLKPORT_I_ACLK,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_MMC_EMBD_IPCLKPORT_I_ACLK,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_PPMU_FSYS_IPCLKPORT_ACLK,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_PPMU_FSYS_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_RSTNSYNC_CLK_FSYS_BUS_IPCLKPORT_CLK,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_SLH_AXI_MI_P_FSYS_IPCLKPORT_I_CLK,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_SLH_AXI_SI_D_FSYS_IPCLKPORT_I_CLK,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_SYSREG_FSYS_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_USB20DRD_TOP_IPCLKPORT_ACLK_PHYCTRL_20,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_USB20DRD_TOP_IPCLKPORT_BUS_CLK_EARLY,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_US_64TO128_FSYS_IPCLKPORT_ACLK,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_XIU_D_FSYS_IPCLKPORT_ACLK,
	CLK_CON_GAT_GOUT_BLK_FSYS_UID_XIU_P_FSYS_IPCLKPORT_ACLK,
};

/* Parent clock list for CMU_FSYS muxes */
static const char * const mout_pll_fsys_bus_user_p[] = { "oscclk",
					    "dout_cmu_fsys_bus" };

/* Parent clock list for CMU_FSYS muxes: for MMC */
static const char * const mout_pll_fsys_mmc_card_user_p[] = { "oscclk",
					    "dout_cmu_fsys_mmc_card" };

static const char * const mout_pll_fsys_mmc_embd_user_p[] = { "oscclk",
					    "dout_cmu_fsys_mmc_embd" };

/* Parent clock list for CMU_FSYS muxes: for USB */
static const char * const mout_pll_fsys_usb20drd_user_p[] = { "oscclk",
					    "dout_cmu_fsys_usb20drd" };

static const struct samsung_mux_clock fsys_mux_clks[] = {
	/* BUS */
	MUX(CLK_MOUT_PLL_FSYS_BUS_USER, "mout_pll_fsys_bus_user",
	    mout_pll_fsys_bus_user_p,
	    PLL_CON0_MUX_CLKCMU_FSYS_BUS_USER,
	    4, 1),

	/* MMC */
	MUX(CLK_MOUT_PLL_FSYS_MMC_CARD_USER, "mout_pll_fsys_mmc_card_user",
	    mout_pll_fsys_mmc_card_user_p,
	    PLL_CON0_MUX_CLKCMU_FSYS_MMC_CARD_USER,
	    4, 1),
	MUX(CLK_MOUT_PLL_FSYS_MMC_EMBD_USER, "mout_pll_fsys_mmc_embd_user",
	    mout_pll_fsys_mmc_embd_user_p,
	    PLL_CON0_MUX_CLKCMU_FSYS_MMC_EMBD_USER,
	    4, 1),

	/* USB */
	MUX(CLK_MOUT_PLL_FSYS_USB20DRD_USER, "mout_pll_fsys_usb20drd_user",
	    mout_pll_fsys_usb20drd_user_p,
	    PLL_CON0_MUX_CLKCMU_FSYS_USB20DRD_USER,
	    4, 1),
};

static const struct samsung_gate_clock fsys_gate_clks[] = {
	/* BUS */
	GATE(CLK_GOUT_FSYS_BUS_CLK, "gout_fsys_bus_clk",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_RSTNSYNC_CLK_FSYS_BUS_IPCLKPORT_CLK,
	     21, 0, 0),

	/* CMU */
	GATE(CLK_GOUT_FSYS_CMU_PCLK, "gout_fsys_cmu_pclk",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_CLK_BLK_FSYS_UID_FSYS_CMU_FSYS_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* GPIO */
	GATE(CLK_GOUT_FSYS_GPIO_PCLK, "gout_fsys_gpio_pclk",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_GPIO_FSYS_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* MMC */
	GATE(CLK_GOUT_FSYS_MMC_CARD_SDCLKIN, "gout_fsys_mmc_card_sdclkin",
	     "mout_pll_fsys_mmc_card_user",
	     CLK_CON_GAT_CLK_BLK_FSYS_UID_MMC_CARD_IPCLKPORT_SDCLKIN,
	     21, 0, 0),
	GATE(CLK_GOUT_FSYS_MMC_EMBD_SDCLKIN, "gout_fsys_mmc_embd_sdclkin",
	     "mout_pll_fsys_mmc_embd_user",
	     CLK_CON_GAT_CLK_BLK_FSYS_UID_MMC_EMBD_IPCLKPORT_SDCLKIN,
	     21, 0, 0),
	GATE(CLK_GOUT_FSYS_MMC_CARD_ACLK, "gout_fsys_mmc_card_aclk",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_MMC_CARD_IPCLKPORT_I_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_FSYS_MMC_EMBD_ACLK, "gout_fsys_mmc_embd_aclk",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_MMC_EMBD_IPCLKPORT_I_ACLK,
	     21, 0, 0),

	/* OSCCLK */
	GATE(CLK_GOUT_FSYS_OSCCLK, "gout_fsys_oscclk",
	     "oscclk",
	     CLK_CON_GAT_CLK_BLK_FSYS_UID_RSTNSYNC_CLK_FSYS_OSCCLK_IPCLKPORT_CLK,
	     21, 0, 0),

	/* PMU */
	GATE(CLK_GOUT_FSYS_PPMU_ACLK, "gout_fsys_ppmu_aclk",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_PPMU_FSYS_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_FSYS_PPMU_PCLK, "gout_fsys_ppmu_pclk",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_PPMU_FSYS_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* SYSREG */
	GATE(CLK_GOUT_FSYS_SYSREG_PCLK, "gout_fsys_sysreg_pclk",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_SYSREG_FSYS_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* TZ */
	GATE(CLK_GOUT_FSYS_D_TZPC_PCLK, "gout_fsys_d_tzpc_pclk",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_D_TZPC_FSYS_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* USB */
	GATE(CLK_GOUT_FSYS_USB20DRD_REFCLK,
	     "gout_fsys_usb20drd_refclk",
	     "mout_pll_fsys_usb20drd_user",
	     CLK_CON_GAT_CLK_BLK_FSYS_UID_USB20DRD_TOP_IPCLKPORT_I_USB20DRD_REF_CLK_50,
	     21, 0, 0),
	GATE(CLK_GOUT_FSYS_USB20DRD_PHY_REFCLK,
	     "gout_fsys_usb20drd_phy_refclk",
	     "oscclk",
	     CLK_CON_GAT_CLK_BLK_FSYS_UID_USB20DRD_TOP_IPCLKPORT_I_USB20_PHY_REFCLK_26,
	     21, 0, 0),
	GATE(CLK_GOUT_FSYS_USB20DRD_ACLK_PHYCTRL,
	     "gout_fsys_usb20drd_aclk_phyctrl",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_USB20DRD_TOP_IPCLKPORT_ACLK_PHYCTRL_20,
	     21, 0, 0),
	GATE(CLK_GOUT_FSYS_USB20DRD_BUS_CLK_EARLY,
	     "gout_fsys_usb20drd_bus_clk_early",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_USB20DRD_TOP_IPCLKPORT_BUS_CLK_EARLY,
	     21, 0, 0),

	/* UNKNOWN */
	GATE(CLK_GOUT_FSYS_SLH_AXI_MI_P_CLK, "gout_fsys_slh_axi_mi_p_clk",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_SLH_AXI_MI_P_FSYS_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_FSYS_SLH_AXI_SI_D_CLK, "gout_fsys_slh_axi_si_d_clk",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_SLH_AXI_SI_D_FSYS_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_FSYS_US_64TO128_ACLK, "gout_fsys_us_64to128_aclk",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_US_64TO128_FSYS_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_FSYS_XIU_D_ACLK, "gout_fsys_xiu_d_aclk",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_XIU_D_FSYS_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_FSYS_XIU_P_ACLK, "gout_fsys_xiu_p_aclk",
	     "mout_pll_fsys_bus_user",
	     CLK_CON_GAT_GOUT_BLK_FSYS_UID_XIU_P_FSYS_IPCLKPORT_ACLK,
	     21, 0, 0),
};

static const struct samsung_cmu_info fsys_cmu_info = {
	.mux_clks		= fsys_mux_clks,
	.nr_mux_clks		= ARRAY_SIZE(fsys_mux_clks),
	.gate_clks		= fsys_gate_clks,
	.nr_gate_clks		= ARRAY_SIZE(fsys_gate_clks),
	.nr_clk_ids		= CLKS_NR_FSYS,
	.clk_regs		= fsys_clk_regs,
	.nr_clk_regs		= ARRAY_SIZE(fsys_clk_regs),
	.sysreg_clk_regs	= drcg_sysreg,
	.nr_sysreg_clk_regs	= ARRAY_SIZE(drcg_sysreg),
	.clk_name		= "bus",
	.auto_clock_gate	= true,
	.gate_dbg_offset	= EXYNOS5515_GATE_DBG_OFFSET,
	.option_offset		= FSYS_CMU_FSYS_CONTROLLER_OPTION,
	.drcg_offset		= EXYNOS5515_DRCG_EN_OFFSET,
};

/* ---- CMU_APM ------------------------------------------------------------- */

/*
 * CMU_APM:	0x12800000
 * SYSREG_APM:	0x12820000
 */

/* Register Offset definitions for CMU_APM */
#define OSC_LOCKTIME_RCO_400							0x0000
#define OSC_CON0_RCO_400							0x0100
#define OSC_CON1_RCO_400							0x0104
#define OSC_CON2_RCO_400							0x0108
#define OSC_CON3_RCO_400							0x010c
#define OSC_CON4_RCO_400							0x0110
#define PLL_CON0_MUX_CLKCMU_APM_BUS_USER					0x0600
#define PLL_CON1_MUX_CLKCMU_APM_BUS_USER					0x0604
#define PLL_CON0_MUX_CLKMUX_ALIVE_RCO_I3C_PMIC_USER				0x0610
#define PLL_CON1_MUX_CLKMUX_ALIVE_RCO_I3C_PMIC_USER				0x0614
#define PLL_CON0_MUX_CLK_RCO_APM_USER						0x0630
#define PLL_CON1_MUX_CLK_RCO_APM_USER						0x0634
#define APM_CMU_APM_CONTROLLER_OPTION						0x0800
#define CLK_CON_MUX_MUX_CLKCMU_CHUB_BUS						0x1000
#define CLK_CON_MUX_MUX_CLKCMU_CMGP_PERI					0x1004
#define CLK_CON_MUX_MUX_CLKCMU_VTS_BUS						0x1008
#define CLK_CON_MUX_MUX_CLK_APM_BUS						0x100c
#define CLK_CON_MUX_MUX_CLK_APM_I3C_PMIC					0x1010
#define CLK_CON_MUX_MUX_CLK_APM_TIMER						0x1014
#define CLK_CON_MUX_MUX_CLK_APM_UART_DBGCORE					0x1018
#define CLK_CON_DIV_CLKCMU_CHUB_BUS						0x1800
#define CLK_CON_DIV_CLKCMU_CMGP_PERI						0x1804
#define CLK_CON_DIV_CLKCMU_VTS_BUS						0x1808
#define CLK_CON_DIV_DIV_CLK_APM_BUS						0x180c
#define CLK_CON_DIV_DIV_CLK_APM_I3C_PMIC					0x1810
#define CLK_CON_DIV_DIV_CLK_APM_UART_DBGCORE					0x1814
#define CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_GPIO_ALIVE_IPCLKPORT_PCLK		0x2000
#define CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_PMU_ALIVE_IPCLKPORT_PCLK		0x2004
#define CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_RTC_CHUB_IPCLKPORT_PCLK		0x2008
#define CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_RTC_IPCLKPORT_PCLK			0x200c
#define CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_SYSREG_VGPIO2APM_IPCLKPORT_PCLK	0x2010
#define CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_SYSREG_VGPIO2AP_IPCLKPORT_PCLK	0x2014
#define CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_SYSREG_VGPIO2PMU_IPCLKPORT_PCLK	0x2018
#define CLK_CON_GAT_CLK_BLK_APM_UID_APM_CMU_APM_IPCLKPORT_PCLK			0x201c
#define CLK_CON_GAT_CLK_BLK_APM_UID_D_TZPC_ALIVE_0_IPCLKPORT_PCLK		0x2020
#define CLK_CON_GAT_CLK_BLK_APM_UID_GREBE_APM_IPCLKPORT_HCLK			0x2024
#define CLK_CON_GAT_CLK_BLK_APM_UID_GREBE_DBGCORE_IPCLKPORT_HCLK		0x2028
#define CLK_CON_GAT_CLK_BLK_APM_UID_HW_SCANDUMP_CLKSTOP_CTRL_IPCLKPORT_ACLK	0x202c
#define CLK_CON_GAT_CLK_BLK_APM_UID_I3C_PMIC_IPCLKPORT_I_PCLK			0x2030
#define CLK_CON_GAT_CLK_BLK_APM_UID_I3C_PMIC_IPCLKPORT_I_SCLK			0x2034
#define CLK_CON_GAT_CLK_BLK_APM_UID_INTMEM_ALIVE_IPCLKPORT_ACLK			0x2038
#define CLK_CON_GAT_CLK_BLK_APM_UID_INTMEM_ALIVE_IPCLKPORT_PCLK			0x203c
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_AP_IPCLKPORT_PCLK		0x2040
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_CHUB_IPCLKPORT_PCLK		0x2044
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_CP_IPCLKPORT_PCLK		0x2048
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_GNSS_IPCLKPORT_PCLK		0x204c
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_VTS_IPCLKPORT_PCLK		0x2050
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_WLBT_IPCLKPORT_PCLK		0x2054
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_CHUB_IPCLKPORT_PCLK		0x2058
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_CP_IPCLKPORT_PCLK		0x205c
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_CP_S_IPCLKPORT_PCLK		0x2060
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_DBGCORE_IPCLKPORT_PCLK		0x2064
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_GNSS_IPCLKPORT_PCLK		0x2068
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_WLAN_IPCLKPORT_PCLK		0x206c
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_WPAN_IPCLKPORT_PCLK		0x2070
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_CP_CHUB_IPCLKPORT_PCLK		0x2074
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_CP_GNSS_IPCLKPORT_PCLK		0x2078
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_CP_WLAN_IPCLKPORT_PCLK		0x207c
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_CP_WPAN_IPCLKPORT_PCLK		0x2080
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_GNSS_CHUB_IPCLKPORT_PCLK		0x2084
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_GNSS_WLBT_IPCLKPORT_PCLK		0x2088
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_WLBT_ABOX_IPCLKPORT_PCLK		0x208c
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_WLBT_CHUB0_IPCLKPORT_PCLK		0x2090
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_WLBT_CHUB1_IPCLKPORT_PCLK		0x2094
#define CLK_CON_GAT_CLK_BLK_APM_UID_PMU_INTR_GEN_IPCLKPORT_PCLK			0x2098
#define CLK_CON_GAT_CLK_BLK_APM_UID_ROM_CRC32_HOST_IPCLKPORT_ACLK		0x209c
#define CLK_CON_GAT_CLK_BLK_APM_UID_ROM_CRC32_HOST_IPCLKPORT_PCLK		0x20a0
#define CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_BUS_IPCLKPORT_CLK		0x20a4
#define CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_I3C_PMIC_IPCLKPORT_CLK	0x20a8
#define CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_OSCCLK_RCO_IPCLKPORT_CLK	0x20ac
#define CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_TIMER_IPCLKPORT_CLK	0x20b0
#define CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_UART_DBGCORE_IPCLKPORT_CLK	0x20b4
#define CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_GREBE_APM_IPCLKPORT_CLK	0x20b8
#define CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_GREBE_DBGCORE_IPCLKPORT_CLK	0x20bc
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_CHUB_IPCLKPORT_I_CLK		0x20c0
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_GNSS_IPCLKPORT_I_CLK		0x20c4
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_MODEM_IPCLKPORT_I_CLK		0x20c8
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_VTS_IPCLKPORT_I_CLK		0x20cc
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_WLBT_IPCLKPORT_I_CLK		0x20d0
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_P_ALIVE_IPCLKPORT_I_CLK		0x20d4
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_D_ALIVE_IPCLKPORT_I_CLK		0x20d8
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_G_DBGCORE_IPCLKPORT_I_CLK	0x20dc
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_G_SCAN2DRAM_IPCLKPORT_I_CLK	0x20e0
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_LP_CHUB_IPCLKPORT_I_CLK		0x20e4
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_LP_VTS_IPCLKPORT_I_CLK		0x20e8
#define CLK_CON_GAT_CLK_BLK_APM_UID_SYSREG_APM_IPCLKPORT_PCLK			0x20ec
#define CLK_CON_GAT_CLK_BLK_APM_UID_UART_DBGCORE_IPCLKPORT_IPCLK		0x20f0
#define CLK_CON_GAT_CLK_BLK_APM_UID_UART_DBGCORE_IPCLKPORT_PCLK			0x20f4
#define CLK_CON_GAT_CLK_BLK_APM_UID_WDT_APM_IPCLKPORT_PCLK			0x20f8
#define CLK_CON_GAT_CLK_BLK_APM_UID_WDT_DBGCORE_IPCLKPORT_PCLK			0x20fc
#define CLK_CON_GAT_CLK_BLK_APM_UID_XIU_DP_APM_IPCLKPORT_ACLK			0x2100
#define CLK_CON_GAT_GATE_CLKCMU_CHUB_BUS					0x2104
#define CLK_CON_GAT_GATE_CLKCMU_CMGP_PERI					0x2108
#define CLK_CON_GAT_GATE_CLKCMU_VTS_BUS						0x210c
#define CLK_CON_GAT_GATE_DIV_CLK_APM_BUS					0x2110
#define CLK_CON_GAT_GATE_DIV_CLK_APM_I3C_PMIC					0x2114
#define CLK_CON_GAT_GATE_DIV_CLK_APM_UART_DBGCORE				0x2118
#define CLK_CON_GAT_GOUT_BLK_APM_UID_APBIF_RTC_TOP_IPCLKPORT_PCLK		0x211c
#define CLK_CON_GAT_GOUT_BLK_APM_UID_RSTNSYNC_CLK_APM_TIMER_RTC_IPCLKPORT_CLK	0x2120

static const unsigned long apm_clk_regs[] = {
	OSC_LOCKTIME_RCO_400,
	OSC_CON0_RCO_400,
	OSC_CON1_RCO_400,
	OSC_CON2_RCO_400,
	OSC_CON3_RCO_400,
	OSC_CON4_RCO_400,
	PLL_CON0_MUX_CLKCMU_APM_BUS_USER,
	PLL_CON1_MUX_CLKCMU_APM_BUS_USER,
	PLL_CON0_MUX_CLKMUX_ALIVE_RCO_I3C_PMIC_USER,
	PLL_CON1_MUX_CLKMUX_ALIVE_RCO_I3C_PMIC_USER,
	PLL_CON0_MUX_CLK_RCO_APM_USER,
	PLL_CON1_MUX_CLK_RCO_APM_USER,
	APM_CMU_APM_CONTROLLER_OPTION,
	CLK_CON_MUX_MUX_CLKCMU_CHUB_BUS,
	CLK_CON_MUX_MUX_CLKCMU_CMGP_PERI,
	CLK_CON_MUX_MUX_CLKCMU_VTS_BUS,
	CLK_CON_MUX_MUX_CLK_APM_BUS,
	CLK_CON_MUX_MUX_CLK_APM_I3C_PMIC,
	CLK_CON_MUX_MUX_CLK_APM_TIMER,
	CLK_CON_MUX_MUX_CLK_APM_UART_DBGCORE,
	CLK_CON_DIV_CLKCMU_CHUB_BUS,
	CLK_CON_DIV_CLKCMU_CMGP_PERI,
	CLK_CON_DIV_CLKCMU_VTS_BUS,
	CLK_CON_DIV_DIV_CLK_APM_BUS,
	CLK_CON_DIV_DIV_CLK_APM_I3C_PMIC,
	CLK_CON_DIV_DIV_CLK_APM_UART_DBGCORE,
	CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_GPIO_ALIVE_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_PMU_ALIVE_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_RTC_CHUB_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_RTC_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_SYSREG_VGPIO2APM_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_SYSREG_VGPIO2AP_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_SYSREG_VGPIO2PMU_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_APM_CMU_APM_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_D_TZPC_ALIVE_0_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_GREBE_APM_IPCLKPORT_HCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_GREBE_DBGCORE_IPCLKPORT_HCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_HW_SCANDUMP_CLKSTOP_CTRL_IPCLKPORT_ACLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_I3C_PMIC_IPCLKPORT_I_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_I3C_PMIC_IPCLKPORT_I_SCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_INTMEM_ALIVE_IPCLKPORT_ACLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_INTMEM_ALIVE_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_AP_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_CHUB_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_CP_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_GNSS_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_VTS_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_WLBT_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_CHUB_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_CP_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_CP_S_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_DBGCORE_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_GNSS_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_WLAN_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_WPAN_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_CP_CHUB_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_CP_GNSS_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_CP_WLAN_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_CP_WPAN_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_GNSS_CHUB_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_GNSS_WLBT_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_WLBT_ABOX_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_WLBT_CHUB0_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_WLBT_CHUB1_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_PMU_INTR_GEN_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_ROM_CRC32_HOST_IPCLKPORT_ACLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_ROM_CRC32_HOST_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_BUS_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_I3C_PMIC_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_OSCCLK_RCO_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_TIMER_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_UART_DBGCORE_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_GREBE_APM_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_GREBE_DBGCORE_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_CHUB_IPCLKPORT_I_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_GNSS_IPCLKPORT_I_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_MODEM_IPCLKPORT_I_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_VTS_IPCLKPORT_I_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_WLBT_IPCLKPORT_I_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_P_ALIVE_IPCLKPORT_I_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_D_ALIVE_IPCLKPORT_I_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_G_DBGCORE_IPCLKPORT_I_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_G_SCAN2DRAM_IPCLKPORT_I_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_LP_CHUB_IPCLKPORT_I_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_LP_VTS_IPCLKPORT_I_CLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_SYSREG_APM_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_UART_DBGCORE_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_UART_DBGCORE_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_WDT_APM_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_WDT_DBGCORE_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_APM_UID_XIU_DP_APM_IPCLKPORT_ACLK,
	CLK_CON_GAT_GATE_CLKCMU_CHUB_BUS,
	CLK_CON_GAT_GATE_CLKCMU_CMGP_PERI,
	CLK_CON_GAT_GATE_CLKCMU_VTS_BUS,
	CLK_CON_GAT_GATE_DIV_CLK_APM_BUS,
	CLK_CON_GAT_GATE_DIV_CLK_APM_I3C_PMIC,
	CLK_CON_GAT_GATE_DIV_CLK_APM_UART_DBGCORE,
	CLK_CON_GAT_GOUT_BLK_APM_UID_APBIF_RTC_TOP_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_APM_UID_RSTNSYNC_CLK_APM_TIMER_RTC_IPCLKPORT_CLK,
};

/* Parent clock list for CMU_APM muxes */
static const char * const mout_pll_apm_rco_400_p[] = { "frat_apm_oscclk_rco",
						    "frat_apm_rco_400" };

static const char * const mout_pll_apm_bus_user_p[] = { "frat_apm_oscclk_rco",
						    "mout_cmu_apm_bus" /* TODO: from CMU_TOP, document */};

static const char * const mout_pll_apm_alive_rco_i3c_pmic_user_p[] = { "frat_apm_oscclk_rco",
						    "frat_apm_rco_i3c_pmic" };

static const char * const mout_pll_apm_rco_user_p[] = { "frat_apm_oscclk_rco",
						    "frat_apm_rco" };

static const char * const mout_apm_chub_bus_p[] = { "mout_pll_apm_bus_user",
						    "mout_pll_apm_rco_400" };

static const char * const mout_apm_cmgp_peri_p[] = { "mout_pll_apm_bus_user",
						    "mout_pll_apm_rco_400" };

static const char * const mout_apm_vts_bus_p[] = { "mout_pll_apm_bus_user",
						    "mout_pll_apm_rco_400" };

static const char * const mout_apm_bus_p[] = { "mout_pll_apm_rco_user",
						    "mout_pll_apm_bus_user",
						    "mout_pll_apm_rco_400" };

static const char * const mout_apm_i3c_pmic_p[] = { "dout_apm_i3c_pmic",
						    "mout_pll_apm_alive_rco_i3c_pmic_user" };

static const char * const mout_apm_timer_p[] = { "frat_apm_oscclk_rco",
						    "oscclk" /* TODO: from dt, document */ };

static const char * const mout_apm_uart_dbgcore_p[] = { "frat_apm_oscclk_rco",
						    "mout_apm_bus" };

static const struct samsung_mux_clock apm_mux_clks[] = {
	/* APM */
	MUX(CLK_MOUT_PLL_APM_RCO_USER, "mout_pll_apm_rco_user",
	    mout_pll_apm_rco_user_p,
	    PLL_CON0_MUX_CLK_RCO_APM_USER,
	    4, 1),
	MUX(CLK_MOUT_PLL_APM_BUS_USER, "mout_pll_apm_bus_user",
	    mout_pll_apm_bus_user_p,
	    PLL_CON0_MUX_CLKCMU_APM_BUS_USER,
	    4, 1),
	MUX(CLK_MOUT_APM_BUS, "mout_apm_bus",
	    mout_apm_bus_p,
	    CLK_CON_MUX_MUX_CLK_APM_BUS,
	    0, 2),

	/* CHUB */
	MUX(CLK_MOUT_APM_CHUB_BUS, "mout_apm_chub_bus",
	    mout_apm_chub_bus_p,
	    CLK_CON_MUX_MUX_CLKCMU_CHUB_BUS,
	    0, 1),

	/* CMGP */
	MUX(CLK_MOUT_APM_CMGP_PERI, "mout_apm_cmgp_peri",
	    mout_apm_cmgp_peri_p,
	    CLK_CON_MUX_MUX_CLKCMU_CMGP_PERI,
	    0, 1),

	/* PMIC */
	MUX(CLK_MOUT_PLL_APM_ALIVE_RCO_I3C_PMIC_USER,
	   "mout_pll_apm_alive_rco_i3c_pmic_user",
	    mout_pll_apm_alive_rco_i3c_pmic_user_p,
	    PLL_CON0_MUX_CLKMUX_ALIVE_RCO_I3C_PMIC_USER,
	    4, 1),
	MUX(CLK_MOUT_APM_I3C_PMIC, "mout_apm_i3c_pmic",
	    mout_apm_i3c_pmic_p,
	    CLK_CON_MUX_MUX_CLK_APM_I3C_PMIC,
	    0, 1),

	/* RCO */
	MUX(CLK_MOUT_PLL_APM_RCO_400, "mout_pll_apm_rco_400",
	    mout_pll_apm_rco_400_p,
	    OSC_CON0_RCO_400,
	    4, 1),

	/* TIMER */
	MUX(CLK_MOUT_APM_TIMER, "mout_apm_timer",
	    mout_apm_timer_p,
	    CLK_CON_MUX_MUX_CLK_APM_TIMER,
	    0, 1),

	/* UART */
	MUX(CLK_MOUT_APM_UART_DBGCORE, "mout_apm_uart_dbgcore",
	    mout_apm_uart_dbgcore_p,
	    CLK_CON_MUX_MUX_CLK_APM_UART_DBGCORE,
	    0, 1),

	/* VTS */
	MUX(CLK_MOUT_APM_VTS_BUS, "mout_apm_vts_bus",
	    mout_apm_vts_bus_p,
	    CLK_CON_MUX_MUX_CLKCMU_VTS_BUS,
	    0, 1),
};

static const struct samsung_div_clock apm_div_clks[] = {
	/* APM */
	DIV(CLK_DOUT_APM_BUS, "dout_apm_bus",
	    "gout_apm_bus",
	    CLK_CON_DIV_DIV_CLK_APM_BUS,
	    0, 3),

	/* CHUB */
	DIV(CLK_DOUT_APM_CHUB_BUS, "dout_apm_chub_bus",
	    "gout_apm_chub_bus",
	    CLK_CON_DIV_CLKCMU_CHUB_BUS,
	    0, 3),

	/* CMGP */
	DIV(CLK_DOUT_APM_CMGP_PERI, "dout_apm_cmgp_peri",
	    "gout_apm_cmgp_peri",
	    CLK_CON_DIV_CLKCMU_CMGP_PERI,
	    0, 4),

	/* PMIC */
	DIV(CLK_DOUT_APM_I3C_PMIC, "dout_apm_i3c_pmic",
	    "gout_apm_i3c_pmic",
	    CLK_CON_DIV_DIV_CLK_APM_I3C_PMIC,
	    0, 3),

	/* UART */
	DIV(CLK_DOUT_APM_UART_DBGCORE, "dout_apm_uart_dbgcore",
	    "gout_apm_uart_dbgcore",
	    CLK_CON_DIV_DIV_CLK_APM_UART_DBGCORE,
	    0, 4),

	/* VTS */
	DIV(CLK_DOUT_APM_VTS_BUS, "dout_apm_vts_bus",
	    "gout_apm_vts_bus",
	    CLK_CON_DIV_CLKCMU_VTS_BUS,
	    0, 3),
};

static const struct samsung_fixed_rate_clock apm_fixed_clks[] = {
	FRATE(0, "frat_apm_oscclk_rco", NULL, 0, 24576000),
	FRATE(0, "frat_apm_rco_400", NULL, 0, 393216000),
	FRATE(0, "frat_apm_rtc_alive", NULL, 0, 287000),
	FRATE(0, "frat_apm_rco", NULL, 0, 49152000),
	FRATE(0, "frat_apm_rco_i3c_pmic", NULL, 0, 49152000),
};

static const struct samsung_gate_clock apm_gate_clks[] = {
	/* APBIF (Advanced Peripheral Bus Interface) */
	GATE(CLK_GOUT_APM_APBIF_GPIO_ALIVE_PCLK,
	     "gout_apm_apbif_gpio_alive_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_GPIO_ALIVE_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APBIF_PMU_ALIVE_PCLK,
	     "gout_apm_apbif_pmu_alive_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_PMU_ALIVE_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APBIF_RTC_CHUB_PCLK, "gout_apm_apbif_rtc_chub_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_RTC_CHUB_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APBIF_RTC_PCLK, "gout_apm_apbif_rtc_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_RTC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APBIF_SYSREG_VGPIO2APM_PCLK,
	     "gout_apm_apbif_sysreg_vgpio2apm_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_SYSREG_VGPIO2APM_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APBIF_SYSREG_VGPIO2AP_PCLK,
	     "gout_apm_apbif_sysreg_vgpio2ap_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_SYSREG_VGPIO2AP_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APBIF_SYSREG_VGPIO2PMU_PCLK,
	     "gout_apm_apbif_sysreg_vgpio2pmu_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_SYSREG_VGPIO2PMU_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APBIF_RTC_TOP_PCLK, "gout_apm_apbif_rtc_top_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_APBIF_RTC_TOP_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* APM */
	GATE(CLK_GOUT_APM_PCLK, "gout_apm_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APM_CMU_APM_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_BUS, "gout_apm_bus",
	     "mout_apm_bus",
	     CLK_CON_GAT_GATE_DIV_CLK_APM_BUS,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_BUS_CLK, "gout_apm_bus_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_BUS_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SYSREG_PCLK, "gout_apm_sysreg_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SYSREG_APM_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* AXI (High-Performance Interconnect Protocol) */
	GATE(CLK_GOUT_APM_SLH_AXI_MI_C_CHUB_CLK,
	     "gout_apm_slh_axi_mi_c_chub_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_CHUB_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SLH_AXI_MI_C_GNSS_CLK,
	     "gout_apm_slh_axi_mi_c_gnss_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_GNSS_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SLH_AXI_MI_C_MODEM_CLK,
	     "gout_apm_slh_axi_mi_c_modem_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_MODEM_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SLH_AXI_MI_C_VTS_CLK,
	     "gout_apm_slh_axi_mi_c_vts_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_VTS_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SLH_AXI_MI_C_WLBT_CLK,
	     "gout_apm_slh_axi_mi_c_wlbt_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_C_WLBT_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SLH_AXI_MI_P_ALIVE_CLK,
	     "gout_apm_slh_axi_mi_p_alive_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_P_ALIVE_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SLH_AXI_SI_D_ALIVE_CLK,
	     "gout_apm_slh_axi_si_d_alive_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_D_ALIVE_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SLH_AXI_SI_G_DBGCORE_CLK,
	     "gout_apm_slh_axi_si_g_dbgcore_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_G_DBGCORE_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SLH_AXI_SI_G_SCAN2DRAM_CLK,
	     "gout_apm_slh_axi_si_g_scan2dram_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_G_SCAN2DRAM_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SLH_AXI_SI_LP_CHUB_CLK,
	     "gout_apm_slh_axi_si_lp_chub_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_LP_CHUB_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SLH_AXI_SI_LP_VTS_CLK,
	     "gout_apm_slh_axi_si_lp_vts_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_LP_VTS_IPCLKPORT_I_CLK,
	     21, 0, 0),

	/* CHUB */
	GATE(CLK_GOUT_APM_CHUB_BUS, "gout_apm_chub_bus",
	     "mout_apm_chub_bus",
	     CLK_CON_GAT_GATE_CLKCMU_CHUB_BUS,
	     21, 0, 0),

	/* CMGP */
	GATE(CLK_GOUT_APM_CMGP_PERI, "gout_apm_cmgp_peri",
	     "mout_apm_cmgp_peri",
	     CLK_CON_GAT_GATE_CLKCMU_CMGP_PERI,
	     21, 0, 0),

	/* INTMEM (Interrupt Memory) */
	GATE(CLK_GOUT_APM_INTMEM_ALIVE_ACLK, "gout_apm_intmem_alive_aclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_INTMEM_ALIVE_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_INTMEM_ALIVE_PCLK, "gout_apm_intmem_alive_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_INTMEM_ALIVE_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* MAILBOX */
	GATE(CLK_GOUT_APM_MAILBOX_AP_PCLK, "gout_apm_mailbox_ap_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_AP_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_CHUB_PCLK, "gout_apm_mailbox_chub_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_CHUB_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_CP_PCLK, "gout_apm_mailbox_cp_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_CP_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_GNSS_PCLK, "gout_apm_mailbox_gnss_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_GNSS_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_VTS_PCLK, "gout_apm_mailbox_vts_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_VTS_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_WLBT_PCLK, "gout_apm_mailbox_wlbt_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_WLBT_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_CHUB_PCLK, "gout_apm_mailbox_ap_chub_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_CHUB_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_CP_PCLK, "gout_apm_mailbox_ap_cp_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_CP_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_CP_S_PCLK, "gout_apm_mailbox_ap_cp_s_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_CP_S_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_DBGCORE_PCLK,
	     "gout_apm_mailbox_ap_dbgcore_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_DBGCORE_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_GNSS_PCLK, "gout_apm_mailbox_ap_gnss_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_GNSS_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_WLAN_PCLK, "gout_apm_mailbox_ap_wlan_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_WLAN_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_WPAN_PCLK, "gout_apm_mailbox_ap_wpan_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_WPAN_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_CP_CHUB_PCLK, "gout_apm_mailbox_cp_chub_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_CP_CHUB_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_CP_GNSS_PCLK, "gout_apm_mailbox_cp_gnss_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_CP_GNSS_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_CP_WLAN_PCLK, "gout_apm_mailbox_cp_wlan_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_CP_WLAN_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_CP_WPAN_PCLK, "gout_apm_mailbox_cp_wpan_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_CP_WPAN_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_GNSS_CHUB_PCLK,
	     "gout_apm_mailbox_gnss_chub_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_GNSS_CHUB_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_GNSS_WLBT_PCLK,
	     "gout_apm_mailbox_gnss_wlbt_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_GNSS_WLBT_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_WLBT_ABOX_PCLK,
	     "gout_apm_mailbox_wlbt_abox_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_WLBT_ABOX_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_WLBT_CHUB0_PCLK,
	     "gout_apm_mailbox_wlbt_chub0_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_WLBT_CHUB0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_WLBT_CHUB1_PCLK,
	     "gout_apm_mailbox_wlbt_chub1_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_WLBT_CHUB1_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* OSCCLK */
	GATE(CLK_GOUT_APM_OSCCLK_RCO_CLK, "gout_apm_oscclk_rco_clk",
	     "frat_apm_oscclk_rco",
	     CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_OSCCLK_RCO_IPCLKPORT_CLK,
	     21, 0, 0),

	/* PMU */
	GATE(CLK_GOUT_APM_PMU_INTR_GEN_PCLK, "gout_apm_pmu_intr_gen_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_PMU_INTR_GEN_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* PMIC */
	GATE(CLK_GOUT_APM_I3C_PMIC_PCLK, "gout_apm_i3c_pmic_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_I3C_PMIC_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_I3C_PMIC_SCLK, "gout_apm_i3c_pmic_sclk",
	     "mout_apm_i3c_pmic",
	     CLK_CON_GAT_CLK_BLK_APM_UID_I3C_PMIC_IPCLKPORT_I_SCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_I3C_PMIC_CLK, "gout_apm_i3c_pmic_clk",
	     "mout_apm_i3c_pmic",
	     CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_I3C_PMIC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_I3C_PMIC, "gout_apm_i3c_pmic",
	     "mout_apm_bus",
	     CLK_CON_GAT_GATE_DIV_CLK_APM_I3C_PMIC,
	     21, 0, 0),

	/* TIMER */
	GATE(CLK_GOUT_APM_TIMER_CLK, "gout_apm_timer_clk",
	     "mout_apm_timer",
	     CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_TIMER_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_TIMER_RTC_CLK, "gout_apm_timer_rtc_clk",
	     "frat_apm_rtc_alive",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_RSTNSYNC_CLK_APM_TIMER_RTC_IPCLKPORT_CLK,
	     21, 0, 0),

	/* TZ */
	GATE(CLK_GOUT_APM_D_TZPC_ALIVE_0_PCLK, "gout_apm_d_tzpc_alive_0_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_D_TZPC_ALIVE_0_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* UART */
	GATE(CLK_GOUT_APM_UART_DBGCORE_CLK, "gout_apm_uart_dbgcore_clk",
	     "dout_apm_uart_dbgcore",
	     CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_UART_DBGCORE_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_UART_DBGCORE_IPCLK, "gout_apm_uart_dbgcore_ipclk",
	     "dout_apm_uart_dbgcore",
	     CLK_CON_GAT_CLK_BLK_APM_UID_UART_DBGCORE_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_UART_DBGCORE_PCLK, "gout_apm_uart_dbgcore_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_UART_DBGCORE_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_UART_DBGCORE, "gout_apm_uart_dbgcore",
	     "mout_apm_uart_dbgcore",
	     CLK_CON_GAT_GATE_DIV_CLK_APM_UART_DBGCORE,
	     21, 0, 0),

	/* VTS */
	GATE(CLK_GOUT_APM_VTS_BUS, "gout_apm_vts_bus",
	     "mout_apm_vts_bus",
	     CLK_CON_GAT_GATE_CLKCMU_VTS_BUS,
	     21, 0, 0),

	/* WDT */
	GATE(CLK_GOUT_APM_WDT_PCLK, "gout_apm_wdt_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_WDT_APM_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_WDT_DBGCORE_PCLK, "gout_apm_wdt_dbgcore_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_WDT_DBGCORE_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* UNKNOWN */
	GATE(CLK_GOUT_APM_GREBE_HCLK, "gout_apm_grebe_hclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_GREBE_APM_IPCLKPORT_HCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_GREBE_CLK, "gout_apm_grebe_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_GREBE_APM_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_GREBE_DBGCORE_CLK, "gout_apm_grebe_dbgcore_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_GREBE_DBGCORE_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_GREBE_DBGCORE_HCLK, "gout_apm_grebe_dbgcore_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_GREBE_DBGCORE_IPCLKPORT_HCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_HW_SCANDUMP_CLKSTOP_CTRL_ACLK,
	     "gout_apm_hw_scandump_clkstop_ctrl_aclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_HW_SCANDUMP_CLKSTOP_CTRL_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_ROM_CRC32_HOST_ACLK, "gout_apm_rom_crc32_host_aclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_ROM_CRC32_HOST_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_ROM_CRC32_HOST_PCLK, "gout_apm_rom_crc32_host_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_ROM_CRC32_HOST_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_XIU_DP_ACLK, "clk_gout_apm_xiu_dp_aclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_APM_UID_XIU_DP_APM_IPCLKPORT_ACLK,
	     21, 0, 0),
};

static const struct samsung_cmu_info apm_cmu_info = {
	.mux_clks		= apm_mux_clks,
	.nr_mux_clks		= ARRAY_SIZE(apm_mux_clks),
	.div_clks		= apm_div_clks,
	.nr_div_clks		= ARRAY_SIZE(apm_div_clks),
	.fixed_clks		= apm_fixed_clks,
	.nr_fixed_clks		= ARRAY_SIZE(apm_fixed_clks),
	.gate_clks		= apm_gate_clks,
	.nr_gate_clks		= ARRAY_SIZE(apm_gate_clks),
	.nr_clk_ids		= CLKS_NR_APM,
	.clk_regs		= apm_clk_regs,
	.nr_clk_regs		= ARRAY_SIZE(apm_clk_regs),
	.sysreg_clk_regs	= drcg_sysreg,
	.nr_sysreg_clk_regs	= ARRAY_SIZE(drcg_sysreg),
	.clk_name		= "bus",
	.auto_clock_gate	= true,
	.gate_dbg_offset	= EXYNOS5515_GATE_DBG_OFFSET,
	.option_offset		= APM_CMU_APM_CONTROLLER_OPTION,
	.drcg_offset		= EXYNOS5515_DRCG_EN_OFFSET,
};

/* ---- CMU_CMGP ------------------------------------------------------------- */

/*
 * CMU_CMGP:	0x12b00000
 */

/* Register Offset definitions for CMU_CMGP */
#define CMGP_CMU_CMGP_CONTROLLER_OPTION						0x0800
#define CLK_CON_MUX_CLK_CMGP_ADC						0x1000
#define CLK_CON_MUX_MUX_CLK_CMGP_I2C0						0x1004
#define CLK_CON_MUX_MUX_CLK_CMGP_I2C1						0x1008
#define CLK_CON_MUX_MUX_CLK_CMGP_I2C2						0x100c
#define CLK_CON_MUX_MUX_CLK_CMGP_I2C3						0x1010
#define CLK_CON_MUX_MUX_CLK_CMGP_I2C4						0x1014
#define CLK_CON_MUX_MUX_CLK_CMGP_I2C5						0x1018
#define CLK_CON_MUX_MUX_CLK_CMGP_I2C6						0x101c
#define CLK_CON_MUX_MUX_CLK_CMGP_USI0						0x1020
#define CLK_CON_MUX_MUX_CLK_CMGP_USI1						0x1024
#define CLK_CON_MUX_MUX_CLK_CMGP_USI2						0x1028
#define CLK_CON_MUX_MUX_CLK_CMGP_USI3						0x102c
#define CLK_CON_DIV_DIV_CLK_CMGP_ADC						0x1800
#define CLK_CON_DIV_DIV_CLK_CMGP_I2C0						0x180c
#define CLK_CON_DIV_DIV_CLK_CMGP_I2C1						0x1810
#define CLK_CON_DIV_DIV_CLK_CMGP_I2C2						0x1814
#define CLK_CON_DIV_DIV_CLK_CMGP_I2C3						0x1818
#define CLK_CON_DIV_DIV_CLK_CMGP_I2C4						0x181c
#define CLK_CON_DIV_DIV_CLK_CMGP_I2C5						0x1820
#define CLK_CON_DIV_DIV_CLK_CMGP_I2C6						0x1824
#define CLK_CON_DIV_DIV_CLK_CMGP_USI0						0x1828
#define CLK_CON_DIV_DIV_CLK_CMGP_USI1						0x182c
#define CLK_CON_DIV_DIV_CLK_CMGP_USI2						0x1830
#define CLK_CON_DIV_DIV_CLK_CMGP_USI3						0x1834
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_ADC_CMGP_IPCLKPORT_PCLK_S0			0x200c
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_ADC_CMGP_IPCLKPORT_PCLK_S1			0x2010
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_GPIO_CMGP_IPCLKPORT_PCLK		0x2014
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2CHUB_IPCLKPORT_PCLK	0x2018
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2CP_IPCLKPORT_PCLK	0x201c
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2GNSS_IPCLKPORT_PCLK	0x2020
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2PMU_AP_IPCLKPORT_PCLK	0x2024
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2PMU_CHUB_IPCLKPORT_PCLK	0x2028
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2WLBT_IPCLKPORT_PCLK	0x202c
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_CMGP_CMU_CMGP_IPCLKPORT_PCLK		0x2030
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_D_TZPC_ALIVE_1_IPCLKPORT_PCLK		0x2034
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP0_IPCLKPORT_IPCLK			0x2038
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP0_IPCLKPORT_PCLK			0x203c
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP1_IPCLKPORT_IPCLK			0x2040
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP1_IPCLKPORT_PCLK			0x2044
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP2_IPCLKPORT_IPCLK			0x2048
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP2_IPCLKPORT_PCLK			0x204c
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP3_IPCLKPORT_IPCLK			0x2050
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP3_IPCLKPORT_PCLK			0x2054
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP4_IPCLKPORT_IPCLK			0x2058
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP4_IPCLKPORT_PCLK			0x205c
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP5_IPCLKPORT_IPCLK			0x2060
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP5_IPCLKPORT_PCLK			0x2064
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP6_IPCLKPORT_IPCLK			0x2068
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP6_IPCLKPORT_PCLK			0x206c
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_BUS_IPCLKPORT_CLK	0x2070
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C0_IPCLKPORT_CLK	0x2074
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C1_IPCLKPORT_CLK	0x2078
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C2_IPCLKPORT_CLK	0x207c
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C3_IPCLKPORT_CLK	0x2080
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C4_IPCLKPORT_CLK	0x2084
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C5_IPCLKPORT_CLK	0x2088
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C6_IPCLKPORT_CLK	0x208c
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_OSCCLK_RCO_IPCLKPORT_CLK	0x2090
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_USI0_IPCLKPORT_CLK	0x2094
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_USI1_IPCLKPORT_CLK	0x2098
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_USI2_IPCLKPORT_CLK	0x209c
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_USI3_IPCLKPORT_CLK	0x20a0
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_SYSREG_CMGP_IPCLKPORT_PCLK			0x20a4
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP0_IPCLKPORT_IPCLK			0x20a8
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP0_IPCLKPORT_PCLK			0x20ac
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP1_IPCLKPORT_IPCLK			0x20b0
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP1_IPCLKPORT_PCLK			0x20b4
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP2_IPCLKPORT_IPCLK			0x20b8
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP2_IPCLKPORT_PCLK			0x20bc
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP3_IPCLKPORT_IPCLK			0x20c0
#define CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP3_IPCLKPORT_PCLK			0x20c4

static const unsigned long cmgp_clk_regs[] = {
	CMGP_CMU_CMGP_CONTROLLER_OPTION,
	CLK_CON_MUX_CLK_CMGP_ADC,
	CLK_CON_MUX_MUX_CLK_CMGP_I2C0,
	CLK_CON_MUX_MUX_CLK_CMGP_I2C1,
	CLK_CON_MUX_MUX_CLK_CMGP_I2C2,
	CLK_CON_MUX_MUX_CLK_CMGP_I2C3,
	CLK_CON_MUX_MUX_CLK_CMGP_I2C4,
	CLK_CON_MUX_MUX_CLK_CMGP_I2C5,
	CLK_CON_MUX_MUX_CLK_CMGP_I2C6,
	CLK_CON_MUX_MUX_CLK_CMGP_USI0,
	CLK_CON_MUX_MUX_CLK_CMGP_USI1,
	CLK_CON_MUX_MUX_CLK_CMGP_USI2,
	CLK_CON_MUX_MUX_CLK_CMGP_USI3,
	CLK_CON_DIV_DIV_CLK_CMGP_ADC,
	CLK_CON_DIV_DIV_CLK_CMGP_I2C0,
	CLK_CON_DIV_DIV_CLK_CMGP_I2C1,
	CLK_CON_DIV_DIV_CLK_CMGP_I2C2,
	CLK_CON_DIV_DIV_CLK_CMGP_I2C3,
	CLK_CON_DIV_DIV_CLK_CMGP_I2C4,
	CLK_CON_DIV_DIV_CLK_CMGP_I2C5,
	CLK_CON_DIV_DIV_CLK_CMGP_I2C6,
	CLK_CON_DIV_DIV_CLK_CMGP_USI0,
	CLK_CON_DIV_DIV_CLK_CMGP_USI1,
	CLK_CON_DIV_DIV_CLK_CMGP_USI2,
	CLK_CON_DIV_DIV_CLK_CMGP_USI3,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_ADC_CMGP_IPCLKPORT_PCLK_S0,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_ADC_CMGP_IPCLKPORT_PCLK_S1,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_GPIO_CMGP_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2CHUB_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2CP_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2GNSS_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2PMU_AP_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2PMU_CHUB_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2WLBT_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_CMGP_CMU_CMGP_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_D_TZPC_ALIVE_1_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP0_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP0_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP1_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP1_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP2_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP2_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP3_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP3_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP4_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP4_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP5_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP5_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP6_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP6_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_BUS_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C0_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C1_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C2_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C3_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C4_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C5_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C6_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_OSCCLK_RCO_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_USI0_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_USI1_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_USI2_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_USI3_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_SYSREG_CMGP_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP0_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP0_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP1_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP1_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP2_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP2_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP3_IPCLKPORT_IPCLK,
	CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP3_IPCLKPORT_PCLK,
};

/* Parent clock list for CMU_CMGP muxes: for ADC */
static const char * const mout_cmgp_adc_p[] = { "oscclk", /* TODO: document dependency */
			    "dout_cmgp_adc" };

/* Parent clock list for CMU_CMGP muxes: for I2C */
static const char * const mout_cmgp_i2c0_p[] = { "mout_pll_apm_rco_user", /* TODO: from CMU_APM, document */
			    "dout_apm_cmgp_peri" }; /* TODO: from CMU_APM, document */

static const char * const mout_cmgp_i2c1_p[] = { "mout_pll_apm_rco_user",
			    "dout_apm_cmgp_peri" };

static const char * const mout_cmgp_i2c2_p[] = { "mout_pll_apm_rco_user",
			    "dout_apm_cmgp_peri" };

static const char * const mout_cmgp_i2c3_p[] = { "mout_pll_apm_rco_user",
			    "dout_apm_cmgp_peri" };

static const char * const mout_cmgp_i2c4_p[] = { "mout_pll_apm_rco_user",
			    "dout_apm_cmgp_peri" };

static const char * const mout_cmgp_i2c5_p[] = { "mout_pll_apm_rco_user",
			    "dout_apm_cmgp_peri" };

static const char * const mout_cmgp_i2c6_p[] = { "mout_pll_apm_rco_user",
			    "dout_apm_cmgp_peri" };

/* Parent clock list for CMU_CMGP muxes: for USI */
static const char * const mout_cmgp_usi0_p[] = { "mout_pll_apm_rco_user",
			    "dout_apm_cmgp_peri" };

static const char * const mout_cmgp_usi1_p[] = { "mout_pll_apm_rco_user",
			    "dout_apm_cmgp_peri" };

static const char * const mout_cmgp_usi2_p[] = { "mout_pll_apm_rco_user",
			    "dout_apm_cmgp_peri" };

static const char * const mout_cmgp_usi3_p[] = { "mout_pll_apm_rco_user",
			    "dout_apm_cmgp_peri" };

static const struct samsung_mux_clock cmgp_mux_clks[] = {
	/* ADC */
	MUX(CLK_MOUT_CMGP_ADC, "mout_cmgp_adc",
	    mout_cmgp_adc_p,
	    CLK_CON_MUX_CLK_CMGP_ADC,
	    0, 1),

	/* I2C */
	MUX(CLK_MOUT_CMGP_I2C0, "mout_cmgp_i2c0",
	    mout_cmgp_i2c0_p,
	    CLK_CON_MUX_MUX_CLK_CMGP_I2C0,
	    0, 1),
	MUX(CLK_MOUT_CMGP_I2C1, "mout_cmgp_i2c1",
	    mout_cmgp_i2c1_p,
	    CLK_CON_MUX_MUX_CLK_CMGP_I2C1,
	    0, 1),
	MUX(CLK_MOUT_CMGP_I2C2, "mout_cmgp_i2c2",
	    mout_cmgp_i2c2_p,
	    CLK_CON_MUX_MUX_CLK_CMGP_I2C2,
	    0, 1),
	MUX(CLK_MOUT_CMGP_I2C3, "mout_cmgp_i2c3",
	    mout_cmgp_i2c3_p,
	    CLK_CON_MUX_MUX_CLK_CMGP_I2C3,
	    0, 1),
	MUX(CLK_MOUT_CMGP_I2C4, "mout_cmgp_i2c4",
	    mout_cmgp_i2c4_p,
	    CLK_CON_MUX_MUX_CLK_CMGP_I2C4,
	    0, 1),
	MUX(CLK_MOUT_CMGP_I2C5, "mout_cmgp_i2c5",
	    mout_cmgp_i2c5_p,
	    CLK_CON_MUX_MUX_CLK_CMGP_I2C5,
	    0, 1),
	MUX(CLK_MOUT_CMGP_I2C6, "mout_cmgp_i2c6",
	    mout_cmgp_i2c6_p,
	    CLK_CON_MUX_MUX_CLK_CMGP_I2C6,
	    0, 1),

	/* USI */
	MUX(CLK_MOUT_CMGP_USI0, "mout_cmgp_usi0",
	    mout_cmgp_usi0_p,
	    CLK_CON_MUX_MUX_CLK_CMGP_USI0,
	    0, 1),
	MUX(CLK_MOUT_CMGP_USI1, "mout_cmgp_usi1",
	    mout_cmgp_usi1_p,
	    CLK_CON_MUX_MUX_CLK_CMGP_USI1,
	    0, 1),
	MUX(CLK_MOUT_CMGP_USI2, "mout_cmgp_usi2",
	    mout_cmgp_usi2_p,
	    CLK_CON_MUX_MUX_CLK_CMGP_USI2,
	    0, 1),
	MUX(CLK_MOUT_CMGP_USI3, "mout_cmgp_usi3",
	    mout_cmgp_usi3_p,
	    CLK_CON_MUX_MUX_CLK_CMGP_USI3,
	    0, 1),
};

static const struct samsung_div_clock cmgp_div_clks[] = {
	/* ADC */
	DIV(CLK_DOUT_CMGP_ADC, "dout_cmgp_adc",
	    "dout_apm_cmgp_peri",
	    CLK_CON_DIV_DIV_CLK_CMGP_ADC,
	    0, 4),

	/* I2C */
	DIV(CLK_DOUT_CMGP_I2C0, "dout_cmgp_i2c0",
	    "mout_cmgp_i2c0",
	    CLK_CON_DIV_DIV_CLK_CMGP_I2C0,
	    0, 4),
	DIV(CLK_DOUT_CMGP_I2C1, "dout_cmgp_i2c1",
	    "mout_cmgp_i2c1",
	    CLK_CON_DIV_DIV_CLK_CMGP_I2C1,
	    0, 4),
	DIV(CLK_DOUT_CMGP_I2C2, "dout_cmgp_i2c2",
	    "mout_cmgp_i2c2",
	    CLK_CON_DIV_DIV_CLK_CMGP_I2C2,
	    0, 4),
	DIV(CLK_DOUT_CMGP_I2C3, "dout_cmgp_i2c3",
	    "mout_cmgp_i2c3",
	    CLK_CON_DIV_DIV_CLK_CMGP_I2C3,
	    0, 4),
	DIV(CLK_DOUT_CMGP_I2C4, "dout_cmgp_i2c4",
	    "mout_cmgp_i2c4",
	    CLK_CON_DIV_DIV_CLK_CMGP_I2C4,
	    0, 4),
	DIV(CLK_DOUT_CMGP_I2C5, "dout_cmgp_i2c5",
	    "mout_cmgp_i2c5",
	    CLK_CON_DIV_DIV_CLK_CMGP_I2C5,
	    0, 4),
	DIV(CLK_DOUT_CMGP_I2C6, "dout_cmgp_i2c6",
	    "mout_cmgp_i2c6",
	    CLK_CON_DIV_DIV_CLK_CMGP_I2C6,
	    0, 4),

	/* USI */
	DIV(CLK_DOUT_CMGP_USI0, "dout_cmgp_usi0",
	    "mout_cmgp_usi0",
	    CLK_CON_DIV_DIV_CLK_CMGP_USI0,
	    0, 5),
	DIV(CLK_DOUT_CMGP_USI1, "dout_cmgp_usi1",
	    "mout_cmgp_usi1",
	    CLK_CON_DIV_DIV_CLK_CMGP_USI1,
	    0, 5),
	DIV(CLK_DOUT_CMGP_USI2, "dout_cmgp_usi2",
	    "mout_cmgp_usi2",
	    CLK_CON_DIV_DIV_CLK_CMGP_USI2,
	    0, 5),
	DIV(CLK_DOUT_CMGP_USI3, "dout_cmgp_usi3",
	    "mout_cmgp_usi3",
	    CLK_CON_DIV_DIV_CLK_CMGP_USI3,
	    0, 5),
};

static const struct samsung_fixed_rate_clock cmgp_fixed_clks[] = {
	FRATE(0, "frat_cmgp_oscclk_rco", NULL, 0, 24576000),
};

static const struct samsung_gate_clock cmgp_gate_clks[] = {
	/* ADC */
	GATE(CLK_GOUT_CMGP_ADC_PCLK_S0,
	     "gout_cmgp_adc_pclk_s0",
	     "dout_apm_bus", /* TODO: from CMU_APM, document */
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_ADC_CMGP_IPCLKPORT_PCLK_S0,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_ADC_PCLK_S1,
	     "gout_cmgp_adc_pclk_s1",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_ADC_CMGP_IPCLKPORT_PCLK_S1,
	     21, 0, 0),

	/* BUS */
	GATE(CLK_GOUT_CMGP_BUS_CLK,
	     "gout_cmgp_bus_clk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_BUS_IPCLKPORT_CLK,
	     21, 0, 0),

	/* CMU */
	GATE(CLK_GOUT_CMGP_CMU_PCLK,
	     "gout_cmgp_cmu_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_CMGP_CMU_CMGP_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* GPIO */
	GATE(CLK_GOUT_CMGP_GPIO_PCLK,
	     "gout_cmgp_gpio_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_GPIO_CMGP_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* I2C */
	GATE(CLK_GOUT_CMGP_I2C0_IPCLK,
	     "gout_cmgp_i2c0_ipclk",
	     "dout_cmgp_i2c0",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP0_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C0_PCLK,
	     "gout_cmgp_i2c0_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C1_IPCLK,
	     "gout_cmgp_i2c1_ipclk",
	     "dout_cmgp_i2c1",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP1_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C1_PCLK,
	     "gout_cmgp_i2c1_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C2_IPCLK,
	     "gout_cmgp_i2c2_ipclk",
	     "dout_cmgp_i2c2",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP2_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C2_PCLK,
	     "gout_cmgp_i2c2_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP2_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C3_IPCLK,
	     "gout_cmgp_i2c3_ipclk",
	     "dout_cmgp_i2c3",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP3_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C3_PCLK,
	     "gout_cmgp_i2c3_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP3_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C4_IPCLK,
	     "gout_cmgp_i2c4_ipclk",
	     "dout_cmgp_i2c4",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP4_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C4_PCLK,
	     "gout_cmgp_i2c4_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP4_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C5_IPCLK,
	     "gout_cmgp_i2c5_ipclk",
	     "dout_cmgp_i2c5",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP5_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C5_PCLK,
	     "gout_cmgp_i2c5_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP5_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C6_IPCLK,
	     "gout_cmgp_i2c6_ipclk",
	     "dout_cmgp_i2c6",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP6_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C6_PCLK,
	     "gout_cmgp_i2c6_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_I2C_CMGP6_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C0_CLK,
	     "gout_cmgp_i2c0_clk",
	     "dout_cmgp_i2c0",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C0_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C1_CLK,
	     "gout_cmgp_i2c1_clk",
	     "dout_cmgp_i2c1",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C1_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C2_CLK,
	     "gout_cmgp_i2c2_clk",
	     "dout_cmgp_i2c2",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C2_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C3_CLK,
	     "gout_cmgp_i2c3_clk",
	     "dout_cmgp_i2c3",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C3_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C4_CLK,
	     "gout_cmgp_i2c4_clk",
	     "dout_cmgp_i2c4",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C4_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C5_CLK,
	     "gout_cmgp_i2c5_clk",
	     "dout_cmgp_i2c5",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C5_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_I2C6_CLK,
	     "gout_cmgp_i2c6_clk",
	     "dout_cmgp_i2c6",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_I2C6_IPCLKPORT_CLK,
	     21, 0, 0),

	/* OSCCLK */
	GATE(CLK_GOUT_CMGP_OSCCLK_RCO_CLK,
	     "gout_cmgp_oscclk_rco_clk",
	     "frat_cmgp_oscclk_rco",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_OSCCLK_RCO_IPCLKPORT_CLK,
	     21, 0, 0),

	/* SYSREG */
	GATE(CLK_GOUT_CMGP_SYSREG_CMGP2CHUB_PCLK,
	     "gout_cmgp_sysreg_cmgp2chub_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2CHUB_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_SYSREG_CMGP2CP_PCLK,
	     "gout_cmgp_sysreg_cmgp2cp_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2CP_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_SYSREG_CMGP2GNSS_PCLK,
	     "gout_cmgp_sysreg_cmgp2gnss_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2GNSS_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_SYSREG_CMGP2PMU_AP_PCLK,
	     "gout_cmgp_sysreg_cmgp2pmu_ap_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2PMU_AP_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_SYSREG_CMGP2PMU_CHUB_PCLK,
	     "gout_cmgp_sysreg_cmgp2pmu_chub_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2PMU_CHUB_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_SYSREG_CMGP2WLBT_PCLK,
	     "gout_cmgp_sysreg_cmgp2wlbt_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_APBIF_SYSREG_CMGP2WLBT_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_SYSREG_PCLK,
	     "gout_cmgp_sysreg_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_SYSREG_CMGP_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* TZ */
	GATE(CLK_GOUT_CMGP_D_TZPC_ALIVE_1_PCLK,
	     "gout_cmgp_d_tzpc_alive_1_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_D_TZPC_ALIVE_1_IPCLKPORT_PCLK,
	     21, 0, 0),

	/* USI */
	GATE(CLK_GOUT_CMGP_USI0_CLK,
	     "gout_cmgp_usi0_clk",
	     "dout_cmgp_usi0",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_USI0_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_USI1_CLK,
	     "gout_cmgp_usi1_clk",
	     "dout_cmgp_usi1",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_USI1_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_USI2_CLK,
	     "gout_cmgp_usi2_clk",
	     "dout_cmgp_usi2",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_USI2_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_USI3_CLK,
	     "gout_cmgp_usi3_clk",
	     "dout_cmgp_usi3",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_RSTNSYNC_CLK_CMGP_USI3_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_USI0_IPCLK,
	     "gout_cmgp_usi0_ipclk",
	     "dout_cmgp_usi0",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP0_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_USI0_PCLK,
	     "gout_cmgp_usi0_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_USI1_IPCLK,
	     "gout_cmgp_usi1_ipclk",
	     "dout_cmgp_usi1",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP1_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_USI1_PCLK,
	     "gout_cmgp_usi1_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_USI2_IPCLK,
	     "gout_cmgp_usi2_ipclk",
	     "dout_cmgp_usi2",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP2_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_USI2_PCLK,
	     "gout_cmgp_usi2_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP2_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_USI3_IPCLK,
	     "gout_cmgp_usi3_ipclk",
	     "dout_cmgp_usi3",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP3_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMGP_USI3_PCLK,
	     "gout_cmgp_usi3_pclk",
	     "dout_apm_bus",
	     CLK_CON_GAT_CLK_BLK_CMGP_UID_USI_CMGP3_IPCLKPORT_PCLK,
	     21, 0, 0),
};

static const struct samsung_cmu_info cmgp_cmu_info = {
	.mux_clks		= cmgp_mux_clks,
	.nr_mux_clks		= ARRAY_SIZE(cmgp_mux_clks),
	.div_clks		= cmgp_div_clks,
	.nr_div_clks		= ARRAY_SIZE(cmgp_div_clks),
	.fixed_clks		= cmgp_fixed_clks,
	.nr_fixed_clks		= ARRAY_SIZE(cmgp_fixed_clks),
	.gate_clks		= cmgp_gate_clks,
	.nr_gate_clks		= ARRAY_SIZE(cmgp_gate_clks),
	.nr_clk_ids		= CLKS_NR_CMGP,
	.clk_regs		= cmgp_clk_regs,
	.nr_clk_regs		= ARRAY_SIZE(cmgp_clk_regs),
	.clk_name		= "peri", /* TODO: required for register access? */
	.auto_clock_gate	= true,
	.gate_dbg_offset	= EXYNOS5515_GATE_DBG_OFFSET,
	.option_offset		= CMGP_CMU_CMGP_CONTROLLER_OPTION,
};

/* ---- CMU_DPU ------------------------------------------------------------- */

/*
 * CMU_DPU:	0x13800000
 *
 * Besides the display (DECON/DPP) clocks, CMU_DPU also provides the clocks
 * of the audio subsystem (ABOX, its UAIF interfaces and the codec MCLK).
 */

/* Register Offset definitions for CMU_DPU */
#define PLL_CON0_MUX_CLKCMU_DPU_AUDIF_USER				0x0600
#define PLL_CON1_MUX_CLKCMU_DPU_AUDIF_USER				0x0604
#define PLL_CON0_MUX_CLKCMU_DPU_AUD_BUS_USER				0x0610
#define PLL_CON1_MUX_CLKCMU_DPU_AUD_BUS_USER				0x0614
#define PLL_CON0_MUX_CLKCMU_DPU_AUD_CPU_USER				0x0620
#define PLL_CON1_MUX_CLKCMU_DPU_AUD_CPU_USER				0x0624
#define PLL_CON0_MUX_CLKCMU_DPU_BUS_USER				0x0630
#define PLL_CON1_MUX_CLKCMU_DPU_BUS_USER				0x0634
#define DPU_CMU_DPU_CONTROLLER_OPTION					0x0800
#define CLK_CON_MUX_MUX_CLK_AUD_UAIF0					0x1000
#define CLK_CON_MUX_MUX_CLK_AUD_UAIF1					0x1004
#define CLK_CON_MUX_MUX_CLK_AUD_UAIF2					0x1008
#define CLK_CON_MUX_MUX_CLK_DPU_AUD_CPU_HCH				0x100c
#define CLK_CON_DIV_CLK_DPU_AUD_DMIC					0x1800
#define CLK_CON_DIV_CLK_DPU_AUD_MCLK					0x1804
#define CLK_CON_DIV_DIV_CLK_AUD_UAIF0					0x1808
#define CLK_CON_DIV_DIV_CLK_AUD_UAIF1					0x180c
#define CLK_CON_DIV_DIV_CLK_AUD_UAIF2					0x1810
#define CLK_CON_DIV_DIV_CLK_DPU_AUD_CNT					0x1814
#define CLK_CON_DIV_DIV_CLK_DPU_AUD_CPU_ACLK				0x1818
#define CLK_CON_DIV_DIV_CLK_DPU_AUD_CPU_PCLKDBG				0x181c
#define CLK_CON_DIV_DIV_CLK_DPU_BUSP					0x1820
#define CLK_CON_GAT_CLK_BLK_DPU_UID_AUD_IPCLKPORT_BCLK_CNT		0x2000
#define CLK_CON_GAT_CLK_BLK_DPU_UID_AUD_IPCLKPORT_BCLK_UAIF0		0x2004
#define CLK_CON_GAT_CLK_BLK_DPU_UID_AUD_IPCLKPORT_BCLK_UAIF1		0x2008
#define CLK_CON_GAT_CLK_BLK_DPU_UID_AUD_IPCLKPORT_BCLK_UAIF2		0x200c
#define CLK_CON_GAT_CLK_BLK_DPU_UID_DPU_AXI_ASB_IPCLKPORT_ACLKS		0x2010
#define CLK_CON_GAT_CLK_BLK_DPU_UID_DPU_CMU_DPU_IPCLKPORT_PCLK		0x2014
#define CLK_CON_GAT_CLK_BLK_DPU_UID_DPU_IPCLKPORT_ACLK_DMA		0x2018
#define CLK_CON_GAT_CLK_BLK_DPU_UID_DPU_IPCLKPORT_ACLK_DPP		0x201c
#define CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_CNT_IPCLKPORT_CLK	0x2020
#define CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_UAIF0_IPCLKPORT_CLK	0x2024
#define CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_UAIF1_IPCLKPORT_CLK	0x2028
#define CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_UAIF2_IPCLKPORT_CLK	0x202c
#define CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_OSCCLK_IPCLKPORT_CLK	0x2030
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_AD_APB_DECON0_IPCLKPORT_PCLKM	0x2034
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_AD_APB_SMMU_AUD_NS_IPCLKPORT_PCLKM	0x2038
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_ACLK			0x203c
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_ACLK_IRQ		0x2040
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_CCLK_ASB		0x2044
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_CCLK_CA32		0x2048
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_CCLK_DAP		0x204c
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_DFTMUX_DPU_IPCLKPORT_AUD_CODEC_MCLK	0x2050
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_DMIC_IPCLKPORT_CLK			0x2054
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_DPU_AXI_ASB_IPCLKPORT_ACLKM	0x2058
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_DPU_IPCLKPORT_ACLK_DECON		0x205c
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_D_TZPC_DPU_IPCLKPORT_PCLK		0x2060
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_GPIO_DPU_IPCLKPORT_PCLK		0x2064
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_LH_AXI_SI_D_DPU_IPCLKPORT_I_CLK	0x2068
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_PERI_AXI_ASB_IPCLKPORT_ACLKM	0x206c
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_PPMU_AUD_IPCLKPORT_ACLK		0x2070
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_PPMU_AUD_IPCLKPORT_PCLK		0x2074
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_PPMU_DPU_IPCLKPORT_ACLK		0x2078
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_PPMU_DPU_IPCLKPORT_PCLK		0x207c
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_QE_AUD_IPCLKPORT_ACLK		0x2080
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_QE_AUD_IPCLKPORT_PCLK		0x2084
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_QE_DPU_IPCLKPORT_ACLK		0x2088
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_QE_DPU_IPCLKPORT_PCLK		0x208c
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_CPU_ACLK_IPCLKPORT_CLK	0x2090
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_CPU_CLKIN_IPCLKPORT_CLK	0x2094
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_CPU_PCLKDBG_IPCLKPORT_CLK	0x2098
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_BUSD_AUD_IPCLKPORT_CLK	0x209c
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_BUSD_DPU_IPCLKPORT_CLK	0x20a0
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_BUSP_IPCLKPORT_CLK	0x20a4
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_CPU_SW_RESET_IPCLKPORT_CLK	0x20a8
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_SLH_AXI_MI_P_DPU_IPCLKPORT_I_CLK	0x20ac
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_SYSMMU_AUD_IPCLKPORT_CLK_S1	0x20b0
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_SYSMMU_DPU_IPCLKPORT_CLK_S1	0x20b4
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_SYSREG_DPU_IPCLKPORT_PCLK		0x20b8
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_WDT_AUD_IPCLKPORT_PCLK		0x20bc
#define CLK_CON_GAT_GOUT_BLK_DPU_UID_XIU_D_DPU_IPCLKPORT_ACLK		0x20c0

static const unsigned long dpu_clk_regs[] = {
	PLL_CON0_MUX_CLKCMU_DPU_AUDIF_USER,
	PLL_CON1_MUX_CLKCMU_DPU_AUDIF_USER,
	PLL_CON0_MUX_CLKCMU_DPU_AUD_BUS_USER,
	PLL_CON1_MUX_CLKCMU_DPU_AUD_BUS_USER,
	PLL_CON0_MUX_CLKCMU_DPU_AUD_CPU_USER,
	PLL_CON1_MUX_CLKCMU_DPU_AUD_CPU_USER,
	PLL_CON0_MUX_CLKCMU_DPU_BUS_USER,
	PLL_CON1_MUX_CLKCMU_DPU_BUS_USER,
	DPU_CMU_DPU_CONTROLLER_OPTION,
	CLK_CON_MUX_MUX_CLK_AUD_UAIF0,
	CLK_CON_MUX_MUX_CLK_AUD_UAIF1,
	CLK_CON_MUX_MUX_CLK_AUD_UAIF2,
	CLK_CON_MUX_MUX_CLK_DPU_AUD_CPU_HCH,
	CLK_CON_DIV_CLK_DPU_AUD_DMIC,
	CLK_CON_DIV_CLK_DPU_AUD_MCLK,
	CLK_CON_DIV_DIV_CLK_AUD_UAIF0,
	CLK_CON_DIV_DIV_CLK_AUD_UAIF1,
	CLK_CON_DIV_DIV_CLK_AUD_UAIF2,
	CLK_CON_DIV_DIV_CLK_DPU_AUD_CNT,
	CLK_CON_DIV_DIV_CLK_DPU_AUD_CPU_ACLK,
	CLK_CON_DIV_DIV_CLK_DPU_AUD_CPU_PCLKDBG,
	CLK_CON_DIV_DIV_CLK_DPU_BUSP,
	CLK_CON_GAT_CLK_BLK_DPU_UID_AUD_IPCLKPORT_BCLK_CNT,
	CLK_CON_GAT_CLK_BLK_DPU_UID_AUD_IPCLKPORT_BCLK_UAIF0,
	CLK_CON_GAT_CLK_BLK_DPU_UID_AUD_IPCLKPORT_BCLK_UAIF1,
	CLK_CON_GAT_CLK_BLK_DPU_UID_AUD_IPCLKPORT_BCLK_UAIF2,
	CLK_CON_GAT_CLK_BLK_DPU_UID_DPU_AXI_ASB_IPCLKPORT_ACLKS,
	CLK_CON_GAT_CLK_BLK_DPU_UID_DPU_CMU_DPU_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_DPU_UID_DPU_IPCLKPORT_ACLK_DMA,
	CLK_CON_GAT_CLK_BLK_DPU_UID_DPU_IPCLKPORT_ACLK_DPP,
	CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_CNT_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_UAIF0_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_UAIF1_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_UAIF2_IPCLKPORT_CLK,
	CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_OSCCLK_IPCLKPORT_CLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_AD_APB_DECON0_IPCLKPORT_PCLKM,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_AD_APB_SMMU_AUD_NS_IPCLKPORT_PCLKM,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_ACLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_ACLK_IRQ,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_CCLK_ASB,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_CCLK_CA32,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_CCLK_DAP,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_DFTMUX_DPU_IPCLKPORT_AUD_CODEC_MCLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_DMIC_IPCLKPORT_CLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_DPU_AXI_ASB_IPCLKPORT_ACLKM,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_DPU_IPCLKPORT_ACLK_DECON,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_D_TZPC_DPU_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_GPIO_DPU_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_LH_AXI_SI_D_DPU_IPCLKPORT_I_CLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_PERI_AXI_ASB_IPCLKPORT_ACLKM,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_PPMU_AUD_IPCLKPORT_ACLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_PPMU_AUD_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_PPMU_DPU_IPCLKPORT_ACLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_PPMU_DPU_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_QE_AUD_IPCLKPORT_ACLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_QE_AUD_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_QE_DPU_IPCLKPORT_ACLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_QE_DPU_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_CPU_ACLK_IPCLKPORT_CLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_CPU_CLKIN_IPCLKPORT_CLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_CPU_PCLKDBG_IPCLKPORT_CLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_BUSD_AUD_IPCLKPORT_CLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_BUSD_DPU_IPCLKPORT_CLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_BUSP_IPCLKPORT_CLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_CPU_SW_RESET_IPCLKPORT_CLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_SLH_AXI_MI_P_DPU_IPCLKPORT_I_CLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_SYSMMU_AUD_IPCLKPORT_CLK_S1,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_SYSMMU_DPU_IPCLKPORT_CLK_S1,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_SYSREG_DPU_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_WDT_AUD_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_DPU_UID_XIU_D_DPU_IPCLKPORT_ACLK,
};

/* List of parent clocks for Muxes in CMU_DPU */
static const char * const mout_dpu_audif_user_p[] = { "oscclk", "dout_cmu_dpu_audif" };
static const char * const mout_dpu_aud_bus_user_p[] = { "oscclk", "dout_cmu_dpu_aud_bus" };
static const char * const mout_dpu_aud_cpu_user_p[] = { "oscclk", "dout_cmu_dpu_aud_cpu" };
static const char * const mout_dpu_bus_user_p[] = { "oscclk", "dout_cmu_dpu_bus" };
static const char * const mout_dpu_aud_uaif0_p[] = { "dout_dpu_aud_uaif0", "ioclk_audiocdclk0" };
static const char * const mout_dpu_aud_uaif1_p[] = { "dout_dpu_aud_uaif1", "ioclk_audiocdclk1" };
static const char * const mout_dpu_aud_uaif2_p[] = { "dout_dpu_aud_uaif2", "ioclk_audiocdclk2" };
static const char * const mout_dpu_aud_cpu_hch_p[] = { "mout_dpu_aud_cpu_user", "oscclk" };

/* UAIF bit clock inputs (used when the UAIF is clock consumer) */
static const struct samsung_fixed_rate_clock dpu_fixed_clks[] = {
	FRATE(0, "ioclk_audiocdclk0", NULL, 0, 25000000),
	FRATE(0, "ioclk_audiocdclk1", NULL, 0, 25000000),
	FRATE(0, "ioclk_audiocdclk2", NULL, 0, 25000000),
};

static const struct samsung_mux_clock dpu_mux_clks[] = {
	MUX(CLK_MOUT_DPU_AUDIF_USER, "mout_dpu_audif_user",
	    mout_dpu_audif_user_p, PLL_CON0_MUX_CLKCMU_DPU_AUDIF_USER, 4, 1),
	MUX(CLK_MOUT_DPU_AUD_BUS_USER, "mout_dpu_aud_bus_user",
	    mout_dpu_aud_bus_user_p, PLL_CON0_MUX_CLKCMU_DPU_AUD_BUS_USER, 4, 1),
	MUX(CLK_MOUT_DPU_AUD_CPU_USER, "mout_dpu_aud_cpu_user",
	    mout_dpu_aud_cpu_user_p, PLL_CON0_MUX_CLKCMU_DPU_AUD_CPU_USER, 4, 1),
	MUX(CLK_MOUT_DPU_BUS_USER, "mout_dpu_bus_user",
	    mout_dpu_bus_user_p, PLL_CON0_MUX_CLKCMU_DPU_BUS_USER, 4, 1),
	MUX_F(CLK_MOUT_DPU_AUD_UAIF0, "mout_dpu_aud_uaif0",
	      mout_dpu_aud_uaif0_p, CLK_CON_MUX_MUX_CLK_AUD_UAIF0, 0, 1,
	      CLK_SET_RATE_PARENT, 0),
	MUX_F(CLK_MOUT_DPU_AUD_UAIF1, "mout_dpu_aud_uaif1",
	      mout_dpu_aud_uaif1_p, CLK_CON_MUX_MUX_CLK_AUD_UAIF1, 0, 1,
	      CLK_SET_RATE_PARENT, 0),
	MUX_F(CLK_MOUT_DPU_AUD_UAIF2, "mout_dpu_aud_uaif2",
	      mout_dpu_aud_uaif2_p, CLK_CON_MUX_MUX_CLK_AUD_UAIF2, 0, 1,
	      CLK_SET_RATE_PARENT, 0),
	MUX(CLK_MOUT_DPU_AUD_CPU_HCH, "mout_dpu_aud_cpu_hch",
	    mout_dpu_aud_cpu_hch_p, CLK_CON_MUX_MUX_CLK_DPU_AUD_CPU_HCH, 0, 1),
};

static const struct samsung_div_clock dpu_div_clks[] = {
	DIV(CLK_DOUT_DPU_AUD_DMIC, "dout_dpu_aud_dmic", "mout_dpu_audif_user",
	    CLK_CON_DIV_CLK_DPU_AUD_DMIC, 0, 7),
	DIV(CLK_DOUT_DPU_AUD_MCLK, "dout_dpu_aud_mclk", "mout_dpu_audif_user",
	    CLK_CON_DIV_CLK_DPU_AUD_MCLK, 0, 2),
	DIV(CLK_DOUT_DPU_AUD_UAIF0, "dout_dpu_aud_uaif0", "mout_dpu_audif_user",
	    CLK_CON_DIV_DIV_CLK_AUD_UAIF0, 0, 10),
	DIV(CLK_DOUT_DPU_AUD_UAIF1, "dout_dpu_aud_uaif1", "mout_dpu_audif_user",
	    CLK_CON_DIV_DIV_CLK_AUD_UAIF1, 0, 10),
	DIV(CLK_DOUT_DPU_AUD_UAIF2, "dout_dpu_aud_uaif2", "mout_dpu_audif_user",
	    CLK_CON_DIV_DIV_CLK_AUD_UAIF2, 0, 10),
	DIV(CLK_DOUT_DPU_AUD_CNT, "dout_dpu_aud_cnt", "mout_dpu_audif_user",
	    CLK_CON_DIV_DIV_CLK_DPU_AUD_CNT, 0, 9),
	DIV(CLK_DOUT_DPU_AUD_CPU_ACLK, "dout_dpu_aud_cpu_aclk",
	    "mout_dpu_aud_cpu_hch", CLK_CON_DIV_DIV_CLK_DPU_AUD_CPU_ACLK, 0, 3),
	DIV(CLK_DOUT_DPU_AUD_CPU_PCLKDBG, "dout_dpu_aud_cpu_pclkdbg",
	    "mout_dpu_aud_cpu_hch", CLK_CON_DIV_DIV_CLK_DPU_AUD_CPU_PCLKDBG,
	    0, 3),
	DIV(CLK_DOUT_DPU_BUSP, "dout_dpu_busp", "mout_dpu_bus_user",
	    CLK_CON_DIV_DIV_CLK_DPU_BUSP, 0, 3),
};

static const struct samsung_gate_clock dpu_gate_clks[] = {
	GATE(CLK_GOUT_DPU_AUD_CCLK_ASB, "gout_dpu_aud_cclk_asb",
	     "dout_dpu_aud_cpu_aclk",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_CCLK_ASB, 21, 0, 0),
	GATE(CLK_GOUT_DPU_AUD_CPU_CLKIN, "gout_dpu_aud_cpu_clkin",
	     "mout_dpu_aud_cpu_hch",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_CPU_CLKIN_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_AUD_CPU_PCLKDBG, "gout_dpu_aud_cpu_pclkdbg",
	     "dout_dpu_aud_cpu_pclkdbg",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_CPU_PCLKDBG_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_BUSD_AUD, "gout_dpu_busd_aud",
	     "mout_dpu_aud_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_BUSD_AUD_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_PERI_AXI_ASB_ACLKM, "gout_dpu_peri_axi_asb_aclkm",
	     "mout_dpu_aud_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_PERI_AXI_ASB_IPCLKPORT_ACLKM,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_WDT_AUD_PCLK, "gout_dpu_wdt_aud_pclk",
	     "mout_dpu_aud_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_WDT_AUD_IPCLKPORT_PCLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_OSCCLK, "gout_dpu_oscclk", "oscclk",
	     CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_OSCCLK_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_AUD_CODEC_MCLK, "gout_dpu_aud_codec_mclk",
	     "dout_dpu_aud_mclk",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_DFTMUX_DPU_IPCLKPORT_AUD_CODEC_MCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_DPU_PPMU_AUD_ACLK, "gout_dpu_ppmu_aud_aclk",
	     "mout_dpu_aud_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_PPMU_AUD_IPCLKPORT_ACLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_SYSMMU_AUD_CLK, "gout_dpu_sysmmu_aud_clk",
	     "mout_dpu_aud_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_SYSMMU_AUD_IPCLKPORT_CLK_S1, 21, 0, 0),
	GATE(CLK_GOUT_DPU_BUSD_DPU, "gout_dpu_busd_dpu", "mout_dpu_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_BUSD_DPU_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_BUSP, "gout_dpu_busp", "dout_dpu_busp",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_BUSP_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_PPMU_DPU_ACLK, "gout_dpu_ppmu_dpu_aclk",
	     "mout_dpu_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_PPMU_DPU_IPCLKPORT_ACLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_PPMU_DPU_PCLK, "gout_dpu_ppmu_dpu_pclk",
	     "dout_dpu_busp",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_PPMU_DPU_IPCLKPORT_PCLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_SYSREG_DPU_PCLK, "gout_dpu_sysreg_dpu_pclk",
	     "dout_dpu_busp",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_SYSREG_DPU_IPCLKPORT_PCLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_SLH_AXI_MI_P_DPU_CLK, "gout_dpu_slh_axi_mi_p_dpu_clk",
	     "dout_dpu_busp",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_SLH_AXI_MI_P_DPU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_AUD_CPU_ACLK, "gout_dpu_aud_cpu_aclk",
	     "dout_dpu_aud_cpu_aclk",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_CPU_ACLK_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_LH_AXI_SI_D_DPU_CLK, "gout_dpu_lh_axi_si_d_dpu_clk",
	     "mout_dpu_aud_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_LH_AXI_SI_D_DPU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_SYSMMU_DPU_CLK, "gout_dpu_sysmmu_dpu_clk",
	     "mout_dpu_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_SYSMMU_DPU_IPCLKPORT_CLK_S1, 21, 0, 0),
	GATE(CLK_GOUT_DPU_AUD_CCLK_DAP, "gout_dpu_aud_cclk_dap",
	     "dout_dpu_aud_cpu_pclkdbg",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_CCLK_DAP, 21, 0, 0),
	GATE(CLK_GOUT_DPU_DECON_ACLK, "gout_dpu_decon_aclk",
	     "mout_dpu_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_DPU_IPCLKPORT_ACLK_DECON, 21, 0, 0),
	GATE(CLK_GOUT_DPU_AUD_ACLK, "gout_dpu_aud_aclk", "mout_dpu_aud_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_ACLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_AUD_BCLK_UAIF0, "gout_dpu_aud_bclk_uaif0",
	     "mout_dpu_aud_uaif0",
	     CLK_CON_GAT_CLK_BLK_DPU_UID_AUD_IPCLKPORT_BCLK_UAIF0,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_DPU_AUD_BCLK_UAIF1, "gout_dpu_aud_bclk_uaif1",
	     "mout_dpu_aud_uaif1",
	     CLK_CON_GAT_CLK_BLK_DPU_UID_AUD_IPCLKPORT_BCLK_UAIF1,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_DPU_AUD_UAIF0, "gout_dpu_aud_uaif0", "mout_dpu_aud_uaif0",
	     CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_UAIF0_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_AUD_UAIF1, "gout_dpu_aud_uaif1", "mout_dpu_aud_uaif1",
	     CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_UAIF1_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_AUD_CCLK_CA32, "gout_dpu_aud_cclk_ca32",
	     "mout_dpu_aud_cpu_hch",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_CCLK_CA32, 21, 0, 0),
	GATE(CLK_GOUT_DPU_GPIO_DPU_PCLK, "gout_dpu_gpio_dpu_pclk",
	     "mout_dpu_aud_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_GPIO_DPU_IPCLKPORT_PCLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_AUD_UAIF2, "gout_dpu_aud_uaif2", "mout_dpu_aud_uaif2",
	     CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_UAIF2_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_DECON0_PCLK, "gout_dpu_decon0_pclk",
	     "mout_dpu_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_AD_APB_DECON0_IPCLKPORT_PCLKM,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_DMIC_CLK, "gout_dpu_dmic_clk", "dout_dpu_aud_dmic",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_DMIC_IPCLKPORT_CLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_AUD_BCLK_UAIF2, "gout_dpu_aud_bclk_uaif2",
	     "mout_dpu_aud_uaif2",
	     CLK_CON_GAT_CLK_BLK_DPU_UID_AUD_IPCLKPORT_BCLK_UAIF2,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_DPU_AUD_ACLK_IRQ, "gout_dpu_aud_aclk_irq",
	     "mout_dpu_aud_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_AUD_IPCLKPORT_ACLK_IRQ, 21, 0, 0),
	GATE(CLK_GOUT_DPU_D_TZPC_DPU_PCLK, "gout_dpu_d_tzpc_dpu_pclk",
	     "dout_dpu_busp",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_D_TZPC_DPU_IPCLKPORT_PCLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_SMMU_AUD_NS_PCLK, "gout_dpu_smmu_aud_ns_pclk",
	     "mout_dpu_aud_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_AD_APB_SMMU_AUD_NS_IPCLKPORT_PCLKM,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_CMU_DPU_PCLK, "gout_dpu_cmu_dpu_pclk", "dout_dpu_busp",
	     CLK_CON_GAT_CLK_BLK_DPU_UID_DPU_CMU_DPU_IPCLKPORT_PCLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_CPU_SW_RESET, "gout_dpu_cpu_sw_reset",
	     "mout_dpu_aud_cpu_hch",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_RSTNSYNC_CLK_DPU_CPU_SW_RESET_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_AUD_BCLK_CNT, "gout_dpu_aud_bclk_cnt",
	     "dout_dpu_aud_cnt",
	     CLK_CON_GAT_CLK_BLK_DPU_UID_AUD_IPCLKPORT_BCLK_CNT, 21, 0, 0),
	GATE(CLK_GOUT_DPU_AUD_CNT, "gout_dpu_aud_cnt", "dout_dpu_aud_cnt",
	     CLK_CON_GAT_CLK_BLK_DPU_UID_RSTNSYNC_CLK_DPU_AUD_CNT_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPU_QE_DPU_ACLK, "gout_dpu_qe_dpu_aclk",
	     "mout_dpu_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_QE_DPU_IPCLKPORT_ACLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_QE_DPU_PCLK, "gout_dpu_qe_dpu_pclk", "dout_dpu_busp",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_QE_DPU_IPCLKPORT_PCLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_QE_AUD_ACLK, "gout_dpu_qe_aud_aclk",
	     "mout_dpu_aud_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_QE_AUD_IPCLKPORT_ACLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_QE_AUD_PCLK, "gout_dpu_qe_aud_pclk", "dout_dpu_busp",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_QE_AUD_IPCLKPORT_PCLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_XIU_D_DPU_ACLK, "gout_dpu_xiu_d_dpu_aclk",
	     "mout_dpu_aud_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_XIU_D_DPU_IPCLKPORT_ACLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_DPU_AXI_ASB_ACLKM, "gout_dpu_dpu_axi_asb_aclkm",
	     "mout_dpu_aud_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_DPU_AXI_ASB_IPCLKPORT_ACLKM, 21, 0, 0),
	GATE(CLK_GOUT_DPU_DPP_ACLK, "gout_dpu_dpp_aclk", "mout_dpu_bus_user",
	     CLK_CON_GAT_CLK_BLK_DPU_UID_DPU_IPCLKPORT_ACLK_DPP, 21, 0, 0),
	GATE(CLK_GOUT_DPU_DMA_ACLK, "gout_dpu_dma_aclk", "mout_dpu_bus_user",
	     CLK_CON_GAT_CLK_BLK_DPU_UID_DPU_IPCLKPORT_ACLK_DMA, 21, 0, 0),
	GATE(CLK_GOUT_DPU_PPMU_AUD_PCLK, "gout_dpu_ppmu_aud_pclk",
	     "mout_dpu_aud_bus_user",
	     CLK_CON_GAT_GOUT_BLK_DPU_UID_PPMU_AUD_IPCLKPORT_PCLK, 21, 0, 0),
	GATE(CLK_GOUT_DPU_DPU_AXI_ASB_ACLKS, "gout_dpu_dpu_axi_asb_aclks",
	     "mout_dpu_bus_user",
	     CLK_CON_GAT_CLK_BLK_DPU_UID_DPU_AXI_ASB_IPCLKPORT_ACLKS, 21, 0, 0),
};

static const struct samsung_cmu_info dpu_cmu_info = {
	.mux_clks		= dpu_mux_clks,
	.nr_mux_clks		= ARRAY_SIZE(dpu_mux_clks),
	.div_clks		= dpu_div_clks,
	.nr_div_clks		= ARRAY_SIZE(dpu_div_clks),
	.gate_clks		= dpu_gate_clks,
	.nr_gate_clks		= ARRAY_SIZE(dpu_gate_clks),
	.fixed_clks		= dpu_fixed_clks,
	.nr_fixed_clks		= ARRAY_SIZE(dpu_fixed_clks),
	.nr_clk_ids		= CLKS_NR_DPU,
	.clk_regs		= dpu_clk_regs,
	.nr_clk_regs		= ARRAY_SIZE(dpu_clk_regs),
	.clk_name		= "bus",
	/*
	 * Keep the hardware automatic clock gating, so that gate clocks are
	 * no-ops and the boot-time display (simple-framebuffer) is never
	 * disturbed by clk_disable_unused().
	 */
	.auto_clock_gate	= true,
	.gate_dbg_offset	= EXYNOS5515_GATE_DBG_OFFSET,
	.option_offset		= DPU_CMU_DPU_CONTROLLER_OPTION,
};

/* ---- CMU_G3D ------------------------------------------------------------- */

/*
 * CMU_G3D:	0x14000000
 *
 * The whole block is inside the G3D power domain (pd_g3d), so this CMU is
 * registered with runtime PM: its registers are saved before the domain
 * goes down and restored after it comes back up (the user mux resets to
 * OSCCLK otherwise and the GPU would crawl at 26 MHz).
 *
 * The G3D core clock comes straight from CMU_TOP (dout_cmu_g3d_bus); on the
 * stock firmware its rate is set by ACPM DVFS (ACPM_DVFS_G3D), which mainline
 * does not drive yet, so the device tree assigns a fixed rate.
 *
 * Register offsets from the vendor cmucal (s5e5515 cmucal-sfr.c).
 */

#define PLL_CON0_MUX_CLKCMU_G3D_BUS_USER				0x0600
#define PLL_CON1_MUX_CLKCMU_G3D_BUS_USER				0x0604
#define G3D_CMU_G3D_CONTROLLER_OPTION					0x0800
#define CLK_CON_DIV_DIV_CLK_G3D_BUSP					0x1800
#define CLK_CON_GAT_CLK_BLK_G3D_UID_G3D_CMU_G3D_IPCLKPORT_PCLK		0x2000
#define CLK_CON_GAT_CLK_BLK_G3D_UID_G3D_IPCLKPORT_CLK			0x2004
#define CLK_CON_GAT_GOUT_BLK_G3D_UID_D_TZPC_G3D_IPCLKPORT_PCLK		0x2008
#define CLK_CON_GAT_GOUT_BLK_G3D_UID_G3D_IPCLKPORT_CLK_COREGROUP	0x200c
#define CLK_CON_GAT_GOUT_BLK_G3D_UID_G3D_IPCLKPORT_CLK_STACKS		0x2010
#define CLK_CON_GAT_GOUT_BLK_G3D_UID_GRAY2BIN_G3D_IPCLKPORT_CLK		0x2014
#define CLK_CON_GAT_GOUT_BLK_G3D_UID_LH_AXI_MI_IP_G3D_IPCLKPORT_I_CLK	0x2018
#define CLK_CON_GAT_GOUT_BLK_G3D_UID_LH_AXI_SI_D_G3D_IPCLKPORT_I_CLK	0x201c
#define CLK_CON_GAT_GOUT_BLK_G3D_UID_LH_AXI_SI_IP_G3D_IPCLKPORT_I_CLK	0x2020
#define CLK_CON_GAT_GOUT_BLK_G3D_UID_PPMU_G3D_IPCLKPORT_ACLK		0x2024
#define CLK_CON_GAT_GOUT_BLK_G3D_UID_PPMU_G3D_IPCLKPORT_PCLK		0x2028
#define CLK_CON_GAT_GOUT_BLK_G3D_UID_RSTNSYNC_CLK_G3D_BUSD_IPCLKPORT_CLK	0x202c
#define CLK_CON_GAT_GOUT_BLK_G3D_UID_RSTNSYNC_CLK_G3D_BUSP_IPCLKPORT_CLK	0x2030
#define CLK_CON_GAT_GOUT_BLK_G3D_UID_SLH_AXI_MI_P_G3D_IPCLKPORT_I_CLK	0x2034
#define CLK_CON_GAT_GOUT_BLK_G3D_UID_SYSREG_G3D_IPCLKPORT_PCLK		0x2038

static const unsigned long g3d_clk_regs[] = {
	PLL_CON0_MUX_CLKCMU_G3D_BUS_USER,
	PLL_CON1_MUX_CLKCMU_G3D_BUS_USER,
	G3D_CMU_G3D_CONTROLLER_OPTION,
	CLK_CON_DIV_DIV_CLK_G3D_BUSP,
	CLK_CON_GAT_CLK_BLK_G3D_UID_G3D_CMU_G3D_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_G3D_UID_G3D_IPCLKPORT_CLK,
	CLK_CON_GAT_GOUT_BLK_G3D_UID_D_TZPC_G3D_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_G3D_UID_G3D_IPCLKPORT_CLK_COREGROUP,
	CLK_CON_GAT_GOUT_BLK_G3D_UID_G3D_IPCLKPORT_CLK_STACKS,
	CLK_CON_GAT_GOUT_BLK_G3D_UID_GRAY2BIN_G3D_IPCLKPORT_CLK,
	CLK_CON_GAT_GOUT_BLK_G3D_UID_LH_AXI_MI_IP_G3D_IPCLKPORT_I_CLK,
	CLK_CON_GAT_GOUT_BLK_G3D_UID_LH_AXI_SI_D_G3D_IPCLKPORT_I_CLK,
	CLK_CON_GAT_GOUT_BLK_G3D_UID_LH_AXI_SI_IP_G3D_IPCLKPORT_I_CLK,
	CLK_CON_GAT_GOUT_BLK_G3D_UID_PPMU_G3D_IPCLKPORT_ACLK,
	CLK_CON_GAT_GOUT_BLK_G3D_UID_PPMU_G3D_IPCLKPORT_PCLK,
	CLK_CON_GAT_GOUT_BLK_G3D_UID_RSTNSYNC_CLK_G3D_BUSD_IPCLKPORT_CLK,
	CLK_CON_GAT_GOUT_BLK_G3D_UID_RSTNSYNC_CLK_G3D_BUSP_IPCLKPORT_CLK,
	CLK_CON_GAT_GOUT_BLK_G3D_UID_SLH_AXI_MI_P_G3D_IPCLKPORT_I_CLK,
	CLK_CON_GAT_GOUT_BLK_G3D_UID_SYSREG_G3D_IPCLKPORT_PCLK,
};

/*
 * The vendor PMU sequence (flexpmu_cal_local_s5e5515.h, g3d_off) clears
 * CONTROLLER_OPTION[24] (memory power gating enable) before the domain is
 * switched off. Do the same when the CMU is runtime suspended, which genpd
 * always does before it powers the domain down.
 */
static const struct samsung_clk_reg_dump g3d_suspend_regs[] = {
	{ G3D_CMU_G3D_CONTROLLER_OPTION, 0xf0000000 },
};

/* List of parent clocks for Muxes in CMU_G3D */
static const char * const mout_g3d_bus_user_p[] = { "oscclk", "dout_cmu_g3d_bus" };

static const struct samsung_mux_clock g3d_mux_clks[] = {
	MUX(CLK_MOUT_G3D_BUS_USER, "mout_g3d_bus_user", mout_g3d_bus_user_p,
	    PLL_CON0_MUX_CLKCMU_G3D_BUS_USER, 4, 1),
};

static const struct samsung_div_clock g3d_div_clks[] = {
	DIV(CLK_DOUT_G3D_BUSP, "dout_g3d_busp", "mout_g3d_bus_user",
	    CLK_CON_DIV_DIV_CLK_G3D_BUSP, 0, 3),
};

static const struct samsung_gate_clock g3d_gate_clks[] = {
	GATE(CLK_GOUT_G3D_CMU_G3D_PCLK, "gout_g3d_cmu_g3d_pclk",
	     "dout_g3d_busp",
	     CLK_CON_GAT_CLK_BLK_G3D_UID_G3D_CMU_G3D_IPCLKPORT_PCLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_G3D_CLK, "gout_g3d_clk",
	     "mout_g3d_bus_user",
	     CLK_CON_GAT_CLK_BLK_G3D_UID_G3D_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_G3D_D_TZPC_PCLK, "gout_g3d_d_tzpc_pclk",
	     "dout_g3d_busp",
	     CLK_CON_GAT_GOUT_BLK_G3D_UID_D_TZPC_G3D_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_G3D_CLK_COREGROUP, "gout_g3d_clk_coregroup",
	     "mout_g3d_bus_user",
	     CLK_CON_GAT_GOUT_BLK_G3D_UID_G3D_IPCLKPORT_CLK_COREGROUP,
	     21, 0, 0),
	GATE(CLK_GOUT_G3D_CLK_STACKS, "gout_g3d_clk_stacks",
	     "mout_g3d_bus_user",
	     CLK_CON_GAT_GOUT_BLK_G3D_UID_G3D_IPCLKPORT_CLK_STACKS,
	     21, 0, 0),
	GATE(CLK_GOUT_G3D_GRAY2BIN_CLK, "gout_g3d_gray2bin_clk",
	     "mout_g3d_bus_user",
	     CLK_CON_GAT_GOUT_BLK_G3D_UID_GRAY2BIN_G3D_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_G3D_LH_AXI_MI_IP_CLK, "gout_g3d_lh_axi_mi_ip_clk",
	     "dout_g3d_busp",
	     CLK_CON_GAT_GOUT_BLK_G3D_UID_LH_AXI_MI_IP_G3D_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_G3D_LH_AXI_SI_D_CLK, "gout_g3d_lh_axi_si_d_clk",
	     "mout_g3d_bus_user",
	     CLK_CON_GAT_GOUT_BLK_G3D_UID_LH_AXI_SI_D_G3D_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_G3D_LH_AXI_SI_IP_CLK, "gout_g3d_lh_axi_si_ip_clk",
	     "dout_g3d_busp",
	     CLK_CON_GAT_GOUT_BLK_G3D_UID_LH_AXI_SI_IP_G3D_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_G3D_PPMU_ACLK, "gout_g3d_ppmu_aclk",
	     "mout_g3d_bus_user",
	     CLK_CON_GAT_GOUT_BLK_G3D_UID_PPMU_G3D_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_G3D_PPMU_PCLK, "gout_g3d_ppmu_pclk",
	     "dout_g3d_busp",
	     CLK_CON_GAT_GOUT_BLK_G3D_UID_PPMU_G3D_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_G3D_BUSD_CLK, "gout_g3d_busd_clk",
	     "mout_g3d_bus_user",
	     CLK_CON_GAT_GOUT_BLK_G3D_UID_RSTNSYNC_CLK_G3D_BUSD_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_G3D_BUSP_CLK, "gout_g3d_busp_clk",
	     "dout_g3d_busp",
	     CLK_CON_GAT_GOUT_BLK_G3D_UID_RSTNSYNC_CLK_G3D_BUSP_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_G3D_SLH_AXI_MI_P_CLK, "gout_g3d_slh_axi_mi_p_clk",
	     "dout_g3d_busp",
	     CLK_CON_GAT_GOUT_BLK_G3D_UID_SLH_AXI_MI_P_G3D_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_G3D_SYSREG_PCLK, "gout_g3d_sysreg_pclk",
	     "dout_g3d_busp",
	     CLK_CON_GAT_GOUT_BLK_G3D_UID_SYSREG_G3D_IPCLKPORT_PCLK,
	     21, 0, 0),
};

static const struct samsung_cmu_info g3d_cmu_info = {
	.mux_clks		= g3d_mux_clks,
	.nr_mux_clks		= ARRAY_SIZE(g3d_mux_clks),
	.div_clks		= g3d_div_clks,
	.nr_div_clks		= ARRAY_SIZE(g3d_div_clks),
	.gate_clks		= g3d_gate_clks,
	.nr_gate_clks		= ARRAY_SIZE(g3d_gate_clks),
	.nr_clk_ids		= CLK_GOUT_G3D_SYSREG_PCLK + 1,
	.clk_regs		= g3d_clk_regs,
	.nr_clk_regs		= ARRAY_SIZE(g3d_clk_regs),
	.suspend_regs		= g3d_suspend_regs,
	.nr_suspend_regs	= ARRAY_SIZE(g3d_suspend_regs),
	.clk_name		= "bus",
	.auto_clock_gate	= true,
	.gate_dbg_offset	= EXYNOS5515_GATE_DBG_OFFSET,
	.option_offset		= G3D_CMU_G3D_CONTROLLER_OPTION,
};

/* ----- platform_driver ----- */

static int exynos5515_cmu_probe(struct platform_device *pdev)
{
	const struct samsung_cmu_info *info;
	struct device *dev = &pdev->dev;

	/*
	 * CMUs that sit inside a power domain need runtime PM so that the
	 * clock core keeps the domain up while their registers are touched
	 * and restores them after the domain was down.
	 */
	if (of_property_present(dev->of_node, "power-domains"))
		return exynos_arm64_register_cmu_pm(pdev, true);

	info = of_device_get_match_data(dev);
	exynos_arm64_register_cmu(dev, dev->of_node, info);

	return 0;
}

static int exynos5515_cmu_runtime_suspend(struct device *dev)
{
	/* Only CMUs registered with exynos_arm64_register_cmu_pm() have data */
	if (!dev_get_drvdata(dev))
		return 0;

	return exynos_arm64_cmu_suspend(dev);
}

static int exynos5515_cmu_runtime_resume(struct device *dev)
{
	if (!dev_get_drvdata(dev))
		return 0;

	return exynos_arm64_cmu_resume(dev);
}

static const struct dev_pm_ops exynos5515_cmu_pm_ops = {
	SET_RUNTIME_PM_OPS(exynos5515_cmu_runtime_suspend,
			   exynos5515_cmu_runtime_resume, NULL)
	SET_NOIRQ_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				      pm_runtime_force_resume)
};

static const struct of_device_id exynos5515_cmu_of_match[] = {
	{
		.compatible = "samsung,exynos5515-cmu-fsys",
		.data = &fsys_cmu_info,
	}, {
		.compatible = "samsung,exynos5515-cmu-apm",
		.data = &apm_cmu_info,
	}, {
		.compatible = "samsung,exynos5515-cmu-cmgp",
		.data = &cmgp_cmu_info,
	}, {
		.compatible = "samsung,exynos5515-cmu-dpu",
		.data = &dpu_cmu_info,
	}, {
		.compatible = "samsung,exynos5515-cmu-g3d",
		.data = &g3d_cmu_info,
	}, { },
};

static struct platform_driver exynos5515_cmu_driver = {
	.driver = {
		.name = "exynos5515-cmu",
		.of_match_table = exynos5515_cmu_of_match,
		.suppress_bind_attrs = true,
		.pm = &exynos5515_cmu_pm_ops,
	},
	.probe = exynos5515_cmu_probe,
};

static int __init exynos5515_cmu_init(void)
{
	return platform_driver_register(&exynos5515_cmu_driver);
}

core_initcall(exynos5515_cmu_init);
