/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Glue that lets Samsung's DPU 3.0 CAL for the Exynos5515 (cal_5515:
 * decon_reg.c, dpp_reg.c, dsim_reg.c) build inside the mainline DRM driver.
 *
 * The CAL is register programming code taken from Samsung's 5.15 fbdev
 * driver (drivers/video/fbdev/exynos/dpu30). It addresses its blocks by
 * id and reaches the register bases through the fbdev driver's device
 * structures; here everything is single instance (one DECON, one DSIM,
 * three DPP channels) and the bases live in e5515_cal_regs. The types
 * below are the subset of the fbdev driver's decon.h, dsim.h, dpp.h,
 * format.h and panels/exynos_panel.h that the CAL uses.
 *
 * Copyright (c) 2018-2021 Samsung Electronics Co., Ltd.
 */

#ifndef __E5515_CAL_H__
#define __E5515_CAL_H__

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/printk.h>
#include <linux/types.h>
#include <video/mipi_display.h>

/* ------------------------------------------------------------------ */
/* logging (the fbdev driver had runtime log levels)                    */

#define decon_err(fmt, ...)	pr_err("decon: " fmt, ##__VA_ARGS__)
#define decon_warn(fmt, ...)	pr_warn("decon: " fmt, ##__VA_ARGS__)
#define decon_info(fmt, ...)	pr_info("decon: " fmt, ##__VA_ARGS__)
#define decon_dbg(fmt, ...)	pr_debug("decon: " fmt, ##__VA_ARGS__)
#define dsim_err(fmt, ...)	pr_err("dsim: " fmt, ##__VA_ARGS__)
#define dsim_warn(fmt, ...)	pr_warn("dsim: " fmt, ##__VA_ARGS__)
#define dsim_info(fmt, ...)	pr_info("dsim: " fmt, ##__VA_ARGS__)
#define dsim_dbg(fmt, ...)	pr_debug("dsim: " fmt, ##__VA_ARGS__)
/* polled after every frame, so a lasting error would repeat at 60 Hz */
#define dpp_err(fmt, ...)	pr_err_ratelimited("dpp: " fmt, ##__VA_ARGS__)
#define dpp_warn(fmt, ...)	pr_warn("dpp: " fmt, ##__VA_ARGS__)
#define dpp_info(fmt, ...)	pr_info("dpp: " fmt, ##__VA_ARGS__)
#define dpp_dbg(fmt, ...)	pr_debug("dpp: " fmt, ##__VA_ARGS__)

/* ------------------------------------------------------------------ */
/* register bases                                                       */

#define E5515_MAX_DPP		3	/* 0: VG0, 1: G0, 2: G1 (decon_idma_type) */

struct e5515_cal_regs {
	void __iomem *decon;		/* DECON_F, 0x138c0000 */
	void __iomem *dsim;		/* DSIM0, 0x138d0000 */
	void __iomem *dphy;		/* DPHY M4S0, 0x138e0000 */
	void __iomem *disp_ss;		/* SYSREG_DPU + 0x1000, 0x13861000 */
	void __iomem *dma_com;		/* DPU_DMA common, 0x138a0000 */
	void __iomem *dma[E5515_MAX_DPP];
	void __iomem *dpp[E5515_MAX_DPP];
};

extern struct e5515_cal_regs e5515_cal_regs;

static inline u32 decon_read(u32 id, u32 reg_id)
{
	return readl(e5515_cal_regs.decon + reg_id);
}

static inline u32 decon_read_mask(u32 id, u32 reg_id, u32 mask)
{
	return decon_read(id, reg_id) & mask;
}

static inline void decon_write(u32 id, u32 reg_id, u32 val)
{
	writel(val, e5515_cal_regs.decon + reg_id);
}

static inline void decon_write_mask(u32 id, u32 reg_id, u32 val, u32 mask)
{
	u32 old = decon_read(id, reg_id);

	val = (val & mask) | (old & ~mask);
	decon_write(id, reg_id, val);
}

static inline u32 dsim_read(u32 id, u32 reg_id)
{
	return readl(e5515_cal_regs.dsim + reg_id);
}

static inline u32 dsim_read_mask(u32 id, u32 reg_id, u32 mask)
{
	return dsim_read(id, reg_id) & mask;
}

static inline void dsim_write(u32 id, u32 reg_id, u32 val)
{
	writel(val, e5515_cal_regs.dsim + reg_id);
}

static inline void dsim_write_mask(u32 id, u32 reg_id, u32 val, u32 mask)
{
	u32 old = dsim_read(id, reg_id);

	val = (val & mask) | (old & ~mask);
	dsim_write(id, reg_id, val);
}

static inline u32 dsim_phy_read(u32 id, u32 reg_id)
{
	return readl(e5515_cal_regs.dphy + reg_id);
}

static inline u32 dsim_phy_read_mask(u32 id, u32 reg_id, u32 mask)
{
	return dsim_phy_read(id, reg_id) & mask;
}

static inline void dsim_phy_write(u32 id, u32 reg_id, u32 val)
{
	writel(val, e5515_cal_regs.dphy + reg_id);
}

static inline void dsim_phy_write_mask(u32 id, u32 reg_id, u32 val, u32 mask)
{
	u32 old = dsim_phy_read(id, reg_id);

	val = (val & mask) | (old & ~mask);
	dsim_phy_write(id, reg_id, val);
}

/* note: the vendor *_read_mask helpers of DPP/DMA return val & ~mask */
static inline u32 dpp_read(u32 id, u32 reg_id)
{
	return readl(e5515_cal_regs.dpp[id] + reg_id);
}

static inline void dpp_write(u32 id, u32 reg_id, u32 val)
{
	writel(val, e5515_cal_regs.dpp[id] + reg_id);
}

static inline void dpp_write_mask(u32 id, u32 reg_id, u32 val, u32 mask)
{
	u32 old = dpp_read(id, reg_id);

	val = (val & mask) | (old & ~mask);
	dpp_write(id, reg_id, val);
}

static inline u32 dma_read(u32 id, u32 reg_id)
{
	return readl(e5515_cal_regs.dma[id] + reg_id);
}

static inline void dma_write(u32 id, u32 reg_id, u32 val)
{
	writel(val, e5515_cal_regs.dma[id] + reg_id);
}

static inline void dma_write_mask(u32 id, u32 reg_id, u32 val, u32 mask)
{
	u32 old = dma_read(id, reg_id);

	val = (val & mask) | (old & ~mask);
	dma_write(id, reg_id, val);
}

static inline u32 dma_com_read(u32 id, u32 reg_id)
{
	return readl(e5515_cal_regs.dma_com + reg_id);
}

static inline void dma_com_write(u32 id, u32 reg_id, u32 val)
{
	writel(val, e5515_cal_regs.dma_com + reg_id);
}

/* ------------------------------------------------------------------ */
/* panels/exynos_panel.h                                                */

enum decon_psr_mode {
	DECON_VIDEO_MODE = 0,
	DECON_MIPI_COMMAND_MODE = 1,
	DECON_DP_PSR_MODE = 2,
};

enum type_of_ddi {
	TYPE_OF_SM_DDI = 0,
	TYPE_OF_MAGNA_DDI,
	TYPE_OF_NORMAL_DDI,
};

#define MAX_RES_NUMBER		5
#define HDR_CAPA_NUM		4

struct lcd_res_info {
	unsigned int width;
	unsigned int height;
	unsigned int dsc_en;
	unsigned int dsc_width;
	unsigned int dsc_height;
};

struct lcd_mres_info {
	u32 en;
	u32 number;
	struct lcd_res_info res_info[MAX_RES_NUMBER];
};

struct lcd_hdr_info {
	unsigned int num;
	unsigned int type[HDR_CAPA_NUM];
	unsigned int max_luma;
	unsigned int max_avg_luma;
	unsigned int min_luma;
};

struct stdphy_pms {
	unsigned int p;
	unsigned int m;
	unsigned int s;
	unsigned int k;
};

struct exynos_dsc {
	u32 en;
	u32 cnt;
	u32 slice_num;
	u32 slice_h;
	u32 dec_sw;
	u32 enc_sw;
};

#define MAX_DISPLAY_MODE		4

struct exynos_display_mode {
	unsigned int index;
	unsigned int width;
	unsigned int height;
	unsigned int mm_width;
	unsigned int mm_height;
	unsigned int fps;
	unsigned int group;
};

struct exynos_display_mode_info {
	struct exynos_display_mode mode;
	unsigned int cmd_lp_ref;
	bool dsc_en;
	unsigned int dsc_width;
	unsigned int dsc_height;
	unsigned int dsc_dec_sw;
	unsigned int dsc_enc_sw;
};

struct exynos_panel_info {
	unsigned int id;
	enum decon_psr_mode mode;

	unsigned int vfp;
	unsigned int vbp;
	unsigned int hfp;
	unsigned int hbp;
	unsigned int vsa;
	unsigned int hsa;

	unsigned int xres;
	unsigned int yres;

	unsigned int width;
	unsigned int height;

	unsigned int hs_clk;
	struct stdphy_pms dphy_pms;
	unsigned int esc_clk;

	unsigned int fps;

	struct exynos_dsc dsc;

	enum type_of_ddi ddi_type;
	unsigned int data_lane;
	unsigned int vt_compensation;
	unsigned int mres_mode;
	struct lcd_mres_info mres;
	struct lcd_hdr_info hdr;
	unsigned int bpc;
	unsigned int continuous_underrun_max;

	int display_mode_count;
	unsigned int cur_mode_idx;
	struct exynos_display_mode_info display_mode[MAX_DISPLAY_MODE];
};

/* ------------------------------------------------------------------ */
/* format.h                                                             */

enum decon_pixel_format {
	DECON_PIXEL_FORMAT_ARGB_8888 = 0,
	DECON_PIXEL_FORMAT_ABGR_8888,
	DECON_PIXEL_FORMAT_RGBA_8888,
	DECON_PIXEL_FORMAT_BGRA_8888,
	DECON_PIXEL_FORMAT_XRGB_8888,
	DECON_PIXEL_FORMAT_XBGR_8888,
	DECON_PIXEL_FORMAT_RGBX_8888,
	DECON_PIXEL_FORMAT_BGRX_8888,
	DECON_PIXEL_FORMAT_RGBA_5551,
	DECON_PIXEL_FORMAT_BGRA_5551,
	DECON_PIXEL_FORMAT_ABGR_4444,
	DECON_PIXEL_FORMAT_RGBA_4444,
	DECON_PIXEL_FORMAT_BGRA_4444,
	DECON_PIXEL_FORMAT_RGB_565,
	DECON_PIXEL_FORMAT_BGR_565,
	DECON_PIXEL_FORMAT_ARGB_2101010,
	DECON_PIXEL_FORMAT_ABGR_2101010,
	DECON_PIXEL_FORMAT_RGBA_1010102,
	DECON_PIXEL_FORMAT_BGRA_1010102,
	DECON_PIXEL_FORMAT_NV16,
	DECON_PIXEL_FORMAT_NV61,
	DECON_PIXEL_FORMAT_YVU422_3P,
	DECON_PIXEL_FORMAT_NV12,
	DECON_PIXEL_FORMAT_NV21,
	DECON_PIXEL_FORMAT_NV12M,
	DECON_PIXEL_FORMAT_NV21M,
	DECON_PIXEL_FORMAT_YUV420,
	DECON_PIXEL_FORMAT_YVU420,
	DECON_PIXEL_FORMAT_YUV420M,
	DECON_PIXEL_FORMAT_YVU420M,
	DECON_PIXEL_FORMAT_NV12N,
	DECON_PIXEL_FORMAT_NV12N_10B,
	DECON_PIXEL_FORMAT_NV12M_P010,
	DECON_PIXEL_FORMAT_NV21M_P010,
	DECON_PIXEL_FORMAT_NV12M_S10B,
	DECON_PIXEL_FORMAT_NV21M_S10B,
	DECON_PIXEL_FORMAT_NV16M_P210,
	DECON_PIXEL_FORMAT_NV61M_P210,
	DECON_PIXEL_FORMAT_NV16M_S10B,
	DECON_PIXEL_FORMAT_NV61M_S10B,
	DECON_PIXEL_FORMAT_NV12_P010,
	DECON_PIXEL_FORMAT_NV12M_SBWC_8B,
	DECON_PIXEL_FORMAT_NV12M_SBWC_10B,
	DECON_PIXEL_FORMAT_NV21M_SBWC_8B,
	DECON_PIXEL_FORMAT_NV21M_SBWC_10B,
	DECON_PIXEL_FORMAT_NV12N_SBWC_8B,
	DECON_PIXEL_FORMAT_NV12N_SBWC_10B,
	DECON_PIXEL_FORMAT_MAX,
};

enum dpu_colorspace {
	DPU_COLORSPACE_RGB,
	DPU_COLORSPACE_YUV420,
	DPU_COLORSPACE_YUV422,
};

enum dpp_comp_type {
	COMP_TYPE_NONE = 0,
	COMP_TYPE_AFBC,
	COMP_TYPE_SBWC,
	COMP_TYPE_CSET,
};

struct dpu_fmt {
	const char *name;
	enum decon_pixel_format fmt;
	u32 dma_fmt;
	u32 dpp_fmt;
	u8 bpp;
	u8 padding;
	u8 bpc;
	u8 num_planes;
	u8 num_buffers;
	u8 num_meta_planes;
	u8 len_alpha;
	enum dpu_colorspace cs;
	enum dpp_comp_type ct;
};

#define IS_YUV(f)	((f)->cs != DPU_COLORSPACE_RGB)

/* implemented by the DRM glue for the RGB formats only */
const struct dpu_fmt *dpu_find_fmt_info(enum decon_pixel_format fmt);

/* ------------------------------------------------------------------ */
/* decon.h                                                              */

#define MAX_DECON_WIN		3
#define MAX_PLANE_ADDR_CNT	4
#define MSEC			(1000)
#define SHADOW_UPDATE_TIMEOUT	(300 * 1000) /* 300ms */

struct decon_win_rect {
	int x;
	int y;
	u32 w;
	u32 h;
};

struct decon_frame {
	int x;
	int y;
	u32 w;
	u32 h;
	u32 f_w;
	u32 f_h;
};

enum dpp_rotate {
	DPP_ROT_NORMAL = 0x0,
	DPP_ROT_XFLIP,
	DPP_ROT_YFLIP,
	DPP_ROT_180,
	DPP_ROT_90,
	DPP_ROT_90_XFLIP,
	DPP_ROT_90_YFLIP,
	DPP_ROT_270,
};

enum dpp_csc_eq {
	CSC_STANDARD_SHIFT = 0,
	CSC_BT_601 = 0,
	CSC_BT_709 = 1,
	CSC_BT_2020 = 2,
	CSC_DCI_P3 = 3,
	CSC_BT_601_625 = 4,
	CSC_BT_601_625_UNADJUSTED = 5,
	CSC_BT_601_525 = 6,
	CSC_BT_601_525_UNADJUSTED = 7,
	CSC_BT_2020_CONSTANT_LUMINANCE = 8,
	CSC_BT_470M = 9,
	CSC_FILM = 10,
	CSC_ADOBE_RGB = 11,
	CSC_BT709_C = 12,
	CSC_BT2020_C = 13,
	CSC_DCI_P3_C = 14,
	CSC_STANDARD_UNSPECIFIED = 63,
	CSC_RANGE_SHIFT = 6,
	CSC_RANGE_LIMITED = 0x0,
	CSC_RANGE_FULL = 0x1,
	CSC_RANGE_EXTENDED = 0x2,
	CSC_RANGE_UNSPECIFIED = 7,
	CSC_TRANSFER_SHIFT = 9,
};

enum dpp_hdr_standard {
	DPP_HDR_OFF = 0,
	DPP_HDR_ST2084 = 1,
	DPP_HDR_HLG = 2,
	DPP_TRANSFER_LINEAR = 3,
	DPP_TRANSFER_SRGB = 4,
	DPP_TRANSFER_SMPTE_170M = 5,
	DPP_TRANSFER_GAMMA2_2 = 6,
	DPP_TRANSFER_GAMMA2_6 = 7,
	DPP_TRANSFER_GAMMA2_8 = 8,
};

enum decon_win_alpha_coef {
	BND_COEF_ZERO			= 0x0,
	BND_COEF_ONE			= 0x1,
	BND_COEF_AF			= 0x2,
	BND_COEF_1_M_AF			= 0x3,
	BND_COEF_AB			= 0x4,
	BND_COEF_1_M_AB			= 0x5,
	BND_COEF_PLNAE_ALPHA0		= 0x6,
	BND_COEF_1_M_PLNAE_ALPHA0	= 0x7,
	BND_COEF_PLNAE_ALPHA1		= 0x8,
	BND_COEF_1_M_PLNAE_ALPHA1	= 0x9,
	BND_COEF_ALPHA_MULT		= 0xA,
	BND_COEF_1_M_ALPHA_MULT		= 0xB,
};

enum decon_win_alpha_sel {
	ALPHA_MULT_SRC_SEL_ALPHA0 = 0,
	ALPHA_MULT_SRC_SEL_ALPHA1 = 1,
	ALPHA_MULT_SRC_SEL_AF = 2,
	ALPHA_MULT_SRC_SEL_AB = 3,
};

static inline u32 win_start_pos(int x, int y)
{
	return (((y) & 0x3FFF) << 16) | (((x) & 0x3FFF) << 0);
}

static inline u32 win_end_pos(int x, int y, u32 xres, u32 yres)
{
	return (((y + yres - 1) & 0x3FFF) << 16) |
		(((x + xres - 1) & 0x3FFF) << 0);
}

/* ------------------------------------------------------------------ */
/* dpp.h                                                                */

enum dpp_csc_defs {
	DPP_CSC_BT_601 = 0,
	DPP_CSC_BT_709 = 1,
	DPP_CSC_NARROW = 0,
	DPP_CSC_WIDE = 1,
	CSC_COEF_HARDWIRED = 0,
	CSC_COEF_CUSTOMIZED = 1,
	DPP_CSC_ID_BT_2020 = 0,
	DPP_CSC_ID_DCI_P3 = 2,
	CSC_CUSTOMIZED_START = 4,
};

enum dpp_attr {
	DPP_ATTR_AFBC		= 0,
	DPP_ATTR_BLOCK		= 1,
	DPP_ATTR_FLIP		= 2,
	DPP_ATTR_ROT		= 3,
	DPP_ATTR_CSC		= 4,
	DPP_ATTR_SCALE		= 5,
	DPP_ATTR_HDR		= 6,
	DPP_ATTR_C_HDR		= 7,
	DPP_ATTR_C_HDR10_PLUS	= 8,
	DPP_ATTR_C_WCG		= 9,
	DPP_ATTR_SBWC		= 10,
	DPP_ATTR_HDR10P		= 11,
	DPP_ATTR_WCG		= 12,

	DPP_ATTR_IDMA		= 16,
	DPP_ATTR_ODMA		= 17,
	DPP_ATTR_DPP		= 18,
	DPP_ATTR_WBMUX		= 19,
};

/* ------------------------------------------------------------------ */
/* dsim.h                                                               */

#define DSIM_PIXEL_FORMAT_RGB24		0x3E
#define DSIM_RX_FIFO_MAX_DEPTH		64
#define MAX_DSIM_DATALANE_CNT		2
#define DSIM_PL_FIFO_THRESHOLD		2048

enum {
	DSIM_VBP = 0,
	DSIM_VSYNC,
	DSIM_V_ACTIVE,
	DSIM_VFP,
};

enum {
	DSIM_COLOR_BAR = 0,
	DSIM_GRAY_GRADATION,
	DSIM_USER_DEFINED,
	DSIM_PRB7_RANDOM,
};

enum {
	DSIM_LANE_CLOCK	= (1 << 0),
	DSIM_LANE_DATA0	= (1 << 1),
	DSIM_LANE_DATA1	= (1 << 2),
	DSIM_LANE_DATA2	= (1 << 3),
	DSIM_LANE_DATA3	= (1 << 4),
};

enum {
	MIPI_DSI_ERR_SOT			= (1 << 0),
	MIPI_DSI_ERR_SOT_SYNC			= (1 << 1),
	MIPI_DSI_ERR_EOT_SYNC			= (1 << 2),
	MIPI_DSI_ERR_ESCAPE_MODE_ENTRY_CMD	= (1 << 3),
	MIPI_DSI_ERR_LOW_POWER_TRANSMIT_SYNC	= (1 << 4),
	MIPI_DSI_ERR_HS_RECEIVE_TIMEOUT		= (1 << 5),
	MIPI_DSI_ERR_FALSE_CONTROL		= (1 << 6),
	MIPI_DSI_ERR_ECC_SINGLE_BIT		= (1 << 8),
	MIPI_DSI_ERR_ECC_MULTI_BIT		= (1 << 9),
	MIPI_DSI_ERR_CHECKSUM			= (1 << 10),
	MIPI_DSI_ERR_DATA_TYPE_NOT_RECOGNIZED	= (1 << 11),
	MIPI_DSI_ERR_VCHANNEL_ID_INVALID	= (1 << 12),
	MIPI_DSI_ERR_INVALID_TRANSMIT_LENGTH	= (1 << 13),
	MIPI_DSI_ERR_PROTOCAL_VIOLATION		= (1 << 15),
	MIPI_DSI_ERR_BIT_MASK			= (0x3f3f),
};

enum dsim_state {
	DSIM_STATE_INIT,
	DSIM_STATE_ON,
	DSIM_STATE_DOZE,
	DSIM_STATE_ULPS,
	DSIM_STATE_DOZE_SUSPEND,
	DSIM_STATE_OFF
};

enum dsim_datalane_status {
	DSIM_DATALANE_STATUS_STOPDATA,
	DSIM_DATALANE_STATUS_HSDT,
	DSIM_DATALANE_STATUS_LPDT,
	DSIM_DATALANE_STATUS_TRIGGER,
	DSIM_DATALANE_STATUS_ULPSDATA,
	DSIM_DATALANE_STATUS_SEWCALDATA,
	DSIM_DATALANE_STATUS_BTA
};

struct dsim_pll_param {
	u32 p;
	u32 m;
	u32 s;
	u32 k;
	u32 pll_freq;
};

struct dphy_timing_value {
	u32 bps;
	u32 clk_prepare;
	u32 clk_zero;
	u32 clk_post;
	u32 clk_trail;
	u32 hs_prepare;
	u32 hs_zero;
	u32 hs_trail;
	u32 lpx;
	u32 hs_exit;
	u32 b_dphyctl;
};

/*
 * The CAL looks at a few fields of the fbdev driver's struct dsim_device.
 * The DRM glue owns a single instance of this cut-down version. The panel
 * power/reset hooks the CAL can call are no-ops: the DRM panel driver
 * handles the panel (dsim_reg_init() is always called with panel_ctrl
 * false).
 */
struct dsim_device {
	u32 id;
	enum dsim_state state;
	struct {
		void __iomem *ss_regs;
	} res;
};

extern struct dsim_device e5515_dsim_cal;

static inline struct dsim_device *get_dsim_drvdata(u32 id)
{
	return &e5515_dsim_cal;
}

static inline int dsim_set_panel_power(struct dsim_device *dsim, bool on)
{
	return 0;
}

static inline int dsim_reset_panel(struct dsim_device *dsim)
{
	return 0;
}

#include "regs-decon.h"
#include "regs-dsim.h"
#include "regs-dpp.h"
#include "decon_cal.h"
#include "dsim_cal.h"
#include "dpp_cal.h"

static inline void dsim_to_regs_param(struct dsim_device *dsim,
				      struct dsim_regs *regs)
{
	regs->regs = e5515_cal_regs.dsim;
	regs->ss_regs = e5515_cal_regs.disp_ss;
	regs->phy_regs = e5515_cal_regs.dphy;
	regs->phy_regs_ex = NULL;
}

/* CAL functions without a prototype in the vendor headers */
void dpu_sysreg_dphy_reset(void __iomem *sysreg, u32 dsim_id, u32 rst);
void dsim_reg_set_cmd_ctrl(u32 id, struct exynos_panel_info *lcd_info,
			   struct dsim_clks *clks);
u32 dsim_reg_is_hs_clk_ready(u32 id);
u32 dsim_reg_is_clk_stop(u32 id);
int dsim_reg_wait_hs_clk_ready(u32 id);
int dsim_reg_wait_hs_clk_disable(u32 id);
void dsim_reg_force_dphy_stop_state(u32 id, u32 en);
void dsim_reg_enter_ulps(u32 id, u32 enter);
void dsim_reg_exit_ulps(u32 id, u32 exit);
void dsim_reg_set_num_of_transfer(u32 id, u32 num_of_transfer);
void dsim_reg_set_cm_underrun_lp_ref(u32 id, u32 lp_ref);
void dsim_reg_set_phy_selection(u32 id, u32 sel);
void dsim_reg_enable_per_frame_read(u32 id, u32 en);
void dsim_reg_recovery_process(struct dsim_device *dsim);

#endif /* __E5515_CAL_H__ */
