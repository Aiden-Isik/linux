// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos5515 (Exynos W920) display controller: DRM/KMS driver.
 *
 * One CRTC (DECON_F in MIPI command mode, TE triggered), one primary plane
 * fed by one DPP channel (VG0 by default) and one DSI encoder, bridged to
 * the DSIM driver (e5515_dsim.c) and the panel.
 *
 * The hardware is programmed with Samsung's DPU 3.0 CAL (cal/), following
 * the sequences of Samsung's fbdev driver (drivers/video/fbdev/exynos/dpu30
 * in the 5.15 vendor kernel: decon_core.c, decon_dsi.c, dpp_drv.c). Only
 * what a watch needs is there: no IOMMU (the SysMMU is left in bypass and
 * buffers come from CMA), no vblank interrupt (the commit waits for the
 * shadow registers to be latched and sends the event), no power domain
 * control, no AOD.
 *
 * Bootloader handover: S-Boot leaves DECON, DSIM and the panel running
 * (uniLoader then enables the HW trigger so its framebuffer is shown). The
 * first modeset keeps the link and the panel as they are and only points
 * the plane at a new buffer; disabling the CRTC then does the full power
 * down and the next enable the full vendor init sequence.
 *
 * Copyright (c) 2018-2021 Samsung Electronics Co., Ltd.
 * Copyright (c) 2026 Vicy-DE <maier_victor@web.de>
 */

#include <linux/aperture.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_mode_config.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_of.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "e5515_drv.h"

#define DECON_ID		0
#define DECON_WIN		0	/* the window used for the primary plane */

/* DPP attribute bits from the stock device tree (dpp@0x138A4000 etc.) */
#define DPP_ATTR_VG		0x50016	/* IDMA, DPP, CSC, FLIP, BLOCK */
#define DPP_ATTR_G		0x10006	/* IDMA, FLIP, BLOCK */

/*
 * Leave the HW trigger unmasked after an update (the panel is refreshed
 * from memory at every TE, like the bootloader does) or mask it once the
 * frame went out (vendor PSR behaviour: the panel shows its GRAM until the
 * next commit). PSR saves power but has not been tested.
 */
static bool psr;
module_param(psr, bool, 0644);
MODULE_PARM_DESC(psr, "Mask the TE trigger after each frame (panel self refresh)");

/*
 * Go through the whole probe, log what was found, but stop before anything
 * is written or the simple framebuffer is removed.
 */
static bool dryrun;
module_param(dryrun, bool, 0444);
MODULE_PARM_DESC(dryrun, "Probe without taking the display over (ends with -ENODEV)");

/*
 * By default only a display that the bootloader left running is taken over.
 * Without it nothing is known to work, and the simple framebuffer stays.
 */
static bool cold_init;
module_param(cold_init, bool, 0444);
MODULE_PARM_DESC(cold_init, "Also start when the bootloader left the display off");

struct e5515_cal_regs e5515_cal_regs;

struct e5515_dpu {
	struct drm_device drm;
	struct device *dev;

	struct drm_plane plane;
	struct drm_crtc crtc;
	struct drm_encoder *encoder;
	struct drm_connector *connector;
	struct drm_bridge *bridge;	/* DSIM */

	int dpp_id;			/* decon_idma_type: 0 VG0, 1 G0, 2 G1 */
	unsigned long dpp_attr;
	bool dpp_on;

	bool boot_on;			/* DECON was running at probe */
	bool started;			/* decon_reg_start() since enable */
	bool has_fb;

	struct exynos_panel_info lcd;	/* xres/yres/fps for the CAL */
	struct decon_mode_info psr;
};

static inline struct e5515_dpu *to_dpu(struct drm_device *drm)
{
	return container_of(drm, struct e5515_dpu, drm);
}

/* ---------------------------------------------------------------------- */
/* formats (format.c of the fbdev driver, RGB only)                         */

static const struct dpu_fmt e5515_formats[] = {
	{ .name = "ARGB8888", .fmt = DECON_PIXEL_FORMAT_ARGB_8888,
	  .dma_fmt = IDMA_IMG_FORMAT_BGRA8888, .dpp_fmt = DPP_IMG_FORMAT_ARGB8888,
	  .bpp = 32, .bpc = 8, .num_planes = 1, .num_buffers = 1, .len_alpha = 8 },
	{ .name = "ABGR8888", .fmt = DECON_PIXEL_FORMAT_ABGR_8888,
	  .dma_fmt = IDMA_IMG_FORMAT_RGBA8888, .dpp_fmt = DPP_IMG_FORMAT_ARGB8888,
	  .bpp = 32, .bpc = 8, .num_planes = 1, .num_buffers = 1, .len_alpha = 8 },
	{ .name = "RGBA8888", .fmt = DECON_PIXEL_FORMAT_RGBA_8888,
	  .dma_fmt = IDMA_IMG_FORMAT_ABGR8888, .dpp_fmt = DPP_IMG_FORMAT_ARGB8888,
	  .bpp = 32, .bpc = 8, .num_planes = 1, .num_buffers = 1, .len_alpha = 8 },
	{ .name = "BGRA8888", .fmt = DECON_PIXEL_FORMAT_BGRA_8888,
	  .dma_fmt = IDMA_IMG_FORMAT_ARGB8888, .dpp_fmt = DPP_IMG_FORMAT_ARGB8888,
	  .bpp = 32, .bpc = 8, .num_planes = 1, .num_buffers = 1, .len_alpha = 8 },
	{ .name = "XRGB8888", .fmt = DECON_PIXEL_FORMAT_XRGB_8888,
	  .dma_fmt = IDMA_IMG_FORMAT_BGRX8888, .dpp_fmt = DPP_IMG_FORMAT_ARGB8888,
	  .bpp = 24, .padding = 8, .bpc = 8, .num_planes = 1, .num_buffers = 1 },
	{ .name = "XBGR8888", .fmt = DECON_PIXEL_FORMAT_XBGR_8888,
	  .dma_fmt = IDMA_IMG_FORMAT_RGBX8888, .dpp_fmt = DPP_IMG_FORMAT_ARGB8888,
	  .bpp = 24, .padding = 8, .bpc = 8, .num_planes = 1, .num_buffers = 1 },
	{ .name = "RGBX8888", .fmt = DECON_PIXEL_FORMAT_RGBX_8888,
	  .dma_fmt = IDMA_IMG_FORMAT_XBGR8888, .dpp_fmt = DPP_IMG_FORMAT_ARGB8888,
	  .bpp = 24, .padding = 8, .bpc = 8, .num_planes = 1, .num_buffers = 1 },
	{ .name = "BGRX8888", .fmt = DECON_PIXEL_FORMAT_BGRX_8888,
	  .dma_fmt = IDMA_IMG_FORMAT_XRGB8888, .dpp_fmt = DPP_IMG_FORMAT_ARGB8888,
	  .bpp = 24, .padding = 8, .bpc = 8, .num_planes = 1, .num_buffers = 1 },
	{ .name = "RGB565", .fmt = DECON_PIXEL_FORMAT_RGB_565,
	  .dma_fmt = IDMA_IMG_FORMAT_RGB565, .dpp_fmt = DPP_IMG_FORMAT_ARGB8888,
	  .bpp = 16, .bpc = 5, .num_planes = 1, .num_buffers = 1 },
};

const struct dpu_fmt *dpu_find_fmt_info(enum decon_pixel_format fmt)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(e5515_formats); i++)
		if (e5515_formats[i].fmt == fmt)
			return &e5515_formats[i];

	/* the CAL dereferences the result: never return NULL */
	return &e5515_formats[0];
}

/*
 * Android/Samsung names formats by byte order, DRM by the order in a
 * little-endian word: DECON "BGRA_8888" is DRM ARGB8888 (and its IDMA
 * format is called ARGB8888 again). The bootloader framebuffer is
 * a8r8g8b8 and the vendor fbdev driver uses BGRA_8888 for it.
 */
static const struct {
	u32 drm;
	enum decon_pixel_format decon;
} e5515_drm_formats[] = {
	{ DRM_FORMAT_XRGB8888, DECON_PIXEL_FORMAT_BGRX_8888 },
	{ DRM_FORMAT_ARGB8888, DECON_PIXEL_FORMAT_BGRA_8888 },
	{ DRM_FORMAT_XBGR8888, DECON_PIXEL_FORMAT_RGBX_8888 },
	{ DRM_FORMAT_ABGR8888, DECON_PIXEL_FORMAT_RGBA_8888 },
	{ DRM_FORMAT_RGB565, DECON_PIXEL_FORMAT_RGB_565 },
};

static const u32 e5515_plane_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGB565,
};

static enum decon_pixel_format e5515_decon_format(u32 drm_fmt)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(e5515_drm_formats); i++)
		if (e5515_drm_formats[i].drm == drm_fmt)
			return e5515_drm_formats[i].decon;

	return DECON_PIXEL_FORMAT_BGRX_8888;
}

/* ---------------------------------------------------------------------- */
/* DECON helpers                                                            */

static void e5515_decon_set_lcd(struct e5515_dpu *dpu,
				const struct drm_display_mode *mode)
{
	dpu->lcd.mode = DECON_MIPI_COMMAND_MODE;
	dpu->lcd.xres = mode->hdisplay;
	dpu->lcd.yres = mode->vdisplay;
	dpu->lcd.fps = drm_mode_vrefresh(mode) ?: 60;
}

/* sleeping version of decon_reg_wait_update_done_timeout() */
static int e5515_decon_wait_update_done(struct e5515_dpu *dpu,
					unsigned int timeout_us)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(e5515_cal_regs.decon + SHADOW_REG_UPDATE_REQ,
				 val, !val, 200, timeout_us);
	if (ret)
		drm_warn_once(&dpu->drm,
			      "shadow update not done (0x%08x), no TE from the panel?\n",
			      val);

	return ret;
}

static void e5515_decon_stop(struct e5515_dpu *dpu)
{
	if (!dpu->started && !dpu->boot_on)
		return;

	/* vendor _decon_disable(): stop (per-frame, then instant) and reset */
	if (decon_reg_stop(DECON_ID, 0, &dpu->psr, true, dpu->lcd.fps ?: 60) < 0)
		__decon_dump(DECON_ID, e5515_cal_regs.decon,
			     e5515_cal_regs.decon, false);

	if (dpu->dpp_on) {
		dpp_reg_deinit(dpu->dpp_id, false, dpu->dpp_attr);
		dpu->dpp_on = false;
	}

	dpu->started = false;
	dpu->boot_on = false;
}

static void e5515_decon_log_boot_state(struct e5515_dpu *dpu)
{
	int i = dpu->dpp_id;

	drm_info(&dpu->drm,
		 "DECON: GLOBAL_CONTROL 0x%08x TRIG 0x%08x DATA_PATH0 0x%08x DATA_PATH1 0x%08x OUTFIFO 0x%08x\n",
		 decon_read(DECON_ID, GLOBAL_CONTROL),
		 decon_read(DECON_ID, HW_SW_TRIG_CONTROL),
		 decon_read(DECON_ID, DATA_PATH_CONTROL_0),
		 decon_read(DECON_ID, DATA_PATH_CONTROL_1),
		 decon_read(DECON_ID, OUTFIFO_SIZE_CONTROL_0));
	drm_info(&dpu->drm,
		 "DPP%d: IDMA_IN_CON 0x%08x base 0x%08x src size 0x%08x img size 0x%08x\n",
		 i, dma_read(i, IDMA_IN_CON), dma_read(i, IDMA_IN_BASE_ADDR_Y),
		 dma_read(i, IDMA_SRC_SIZE), dma_read(i, IDMA_IMG_SIZE));
}

/* ---------------------------------------------------------------------- */
/* plane                                                                    */

static int e5515_plane_atomic_check(struct drm_plane *plane,
				    struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;
	struct drm_framebuffer *fb = new_state->fb;
	int ret;

	if (!new_state->crtc || !fb)
		return 0;

	crtc_state = drm_atomic_get_crtc_state(state, new_state->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	/* no scaling on the G channels; keep it simple on VG0 too */
	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  true, true);
	if (ret)
		return ret;

	/* IDMA takes the source width in pixels, not a byte pitch */
	if (fb->pitches[0] % fb->format->cpp[0])
		return -EINVAL;

	return 0;
}

static void e5515_plane_atomic_update(struct drm_plane *plane,
				      struct drm_atomic_commit *state)
{
	struct e5515_dpu *dpu = to_dpu(plane->dev);
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new_state->fb;
	struct decon_window_regs win = { };
	struct dpp_params_info p = { };
	struct drm_rect src;
	dma_addr_t addr;

	if (!fb || !new_state->visible) {
		dpu->has_fb = false;
		return;
	}

	drm_rect_fp_to_int(&src, &new_state->src);
	/* the IDMA applies the source x/y offset itself: base of the buffer */
	addr = drm_fb_dma_get_gem_obj(fb, 0)->dma_addr + fb->offsets[0];

	p.src.x = src.x1;
	p.src.y = src.y1;
	p.src.w = drm_rect_width(&src);
	p.src.h = drm_rect_height(&src);
	p.src.f_w = fb->pitches[0] / fb->format->cpp[0];
	p.src.f_h = fb->height;
	p.dst.x = new_state->dst.x1;
	p.dst.y = new_state->dst.y1;
	p.dst.w = drm_rect_width(&new_state->dst);
	p.dst.h = drm_rect_height(&new_state->dst);
	p.dst.f_w = dpu->lcd.xres;
	p.dst.f_h = dpu->lcd.yres;
	p.rot = DPP_ROT_NORMAL;
	p.hdr = DPP_HDR_OFF;
	p.blend = DECON_BLENDING_NONE;
	p.format = e5515_decon_format(fb->format->format);
	p.addr[0] = addr;
	p.eq_mode = CSC_BT_601 | (CSC_RANGE_LIMITED << CSC_RANGE_SHIFT);
	p.comp_type = COMP_TYPE_NONE;
	p.h_ratio = 1 << 20;
	p.v_ratio = 1 << 20;

	/* vendor dpp_set_config() */
	if (!dpu->dpp_on) {
		dpp_reg_init(dpu->dpp_id, dpu->dpp_attr);
		dpu->dpp_on = true;
	}
	dpp_reg_configure_params(dpu->dpp_id, &p, dpu->dpp_attr);

	/* vendor decon_win_config_to_regs_param() */
	win.wincon = WIN_EN_F(DECON_WIN);
	win.start_pos = win_start_pos(p.dst.x, p.dst.y);
	win.end_pos = win_end_pos(p.dst.x, p.dst.y, p.dst.w, p.dst.h);
	win.pixel_count = p.dst.w * p.dst.h;
	win.whole_w = p.dst.f_w;
	win.whole_h = p.dst.f_h;
	win.offset_x = p.dst.x;
	win.offset_y = p.dst.y;
	win.ch = DPU_DMA2CH(dpu->dpp_id);
	win.plane_alpha = 0xff;
	win.format = p.format;
	win.blend = DECON_BLENDING_NONE;
	decon_reg_set_window_control(DECON_ID, DECON_WIN, &win, false);

	dpu->has_fb = true;
}

static void e5515_plane_atomic_disable(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
	struct e5515_dpu *dpu = to_dpu(plane->dev);

	dpu->has_fb = false;
}

static const struct drm_plane_helper_funcs e5515_plane_helper_funcs = {
	.atomic_check = e5515_plane_atomic_check,
	.atomic_update = e5515_plane_atomic_update,
	.atomic_disable = e5515_plane_atomic_disable,
};

static const struct drm_plane_funcs e5515_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

/* ---------------------------------------------------------------------- */
/* CRTC                                                                     */

static int e5515_crtc_atomic_check(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);

	/* the window must be on whenever DECON runs (see atomic_flush) */
	if (crtc_state->active && !(crtc_state->plane_mask &
				    drm_plane_mask(crtc->primary)))
		drm_dbg_kms(crtc->dev, "no primary plane, showing black\n");

	return 0;
}

static void e5515_crtc_atomic_enable(struct drm_crtc *crtc,
				     struct drm_atomic_commit *state)
{
	struct e5515_dpu *dpu = to_dpu(crtc->dev);
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	struct decon_param p = { };
	int ret;

	e5515_decon_set_lcd(dpu, &crtc_state->adjusted_mode);

	p.psr = dpu->psr;
	p.lcd_info = &dpu->lcd;
	p.nr_windows = MAX_DECON_WIN;
	p.disp_ss_regs = e5515_cal_regs.disp_ss;

	/*
	 * vendor _decon_enable(). If DECON is still running from the
	 * bootloader, decon_reg_init() only refreshes the configuration and
	 * masks the trigger (returns -EBUSY): the next flush restarts it with
	 * our buffer.
	 */
	ret = decon_reg_init(DECON_ID, 0, &p);
	drm_info(crtc->dev, "DECON %s (%ux%u@%u)\n",
		 ret == -EBUSY ? "taken over from the bootloader" : "initialised",
		 dpu->lcd.xres, dpu->lcd.yres, dpu->lcd.fps);

	/* the trigger is masked now: let a frame that is on its way finish */
	if (ret == -EBUSY)
		msleep(20);

	/* interrupts are not used, keep them masked and cleared */
	decon_reg_set_int(DECON_ID, &dpu->psr, 0);

	dpu->started = false;
}

static void e5515_crtc_atomic_disable(struct drm_crtc *crtc,
				      struct drm_atomic_commit *state)
{
	struct e5515_dpu *dpu = to_dpu(crtc->dev);

	/* normally already done by the encoder before the link went down */
	e5515_decon_stop(dpu);

	/* if the CRTC stays on, atomic_flush sends it once DECON runs again */
	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->event && !crtc->state->active) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

static void e5515_crtc_atomic_begin(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct e5515_dpu *dpu = to_dpu(crtc->dev);

	if (!crtc->state->active)
		return;

	/*
	 * vendor __decon_update_regs(): the previous update must have been
	 * latched before the shadow registers are written again; then mask
	 * the trigger while they are being written.
	 */
	if (dpu->started)
		e5515_decon_wait_update_done(dpu, 100000);
	decon_reg_set_trigger(DECON_ID, &dpu->psr, DECON_TRIG_DISABLE);
}

static void e5515_crtc_atomic_flush(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct e5515_dpu *dpu = to_dpu(crtc->dev);
	struct drm_pending_vblank_event *event;
	int i;

	if (!crtc->state->active)
		goto send_event;

	if (!dpu->has_fb) {
		/*
		 * DECON must not be started without a window (vendor
		 * decon_set_black_window()): show a black colour map.
		 */
		struct decon_window_regs win = { };

		win.wincon = WIN_EN_F(DECON_WIN);
		win.start_pos = win_start_pos(0, 0);
		win.end_pos = win_end_pos(0, 0, dpu->lcd.xres, dpu->lcd.yres);
		win.colormap = 0x000000;
		win.ch = DPU_DMA2CH(dpu->dpp_id);
		win.plane_alpha = 0xff;
		win.blend = DECON_BLENDING_NONE;
		decon_reg_set_window_control(DECON_ID, DECON_WIN, &win, true);
	}

	/* only our window: drop whatever else the bootloader had enabled */
	for (i = 0; i < MAX_DECON_WIN; i++)
		if (i != DECON_WIN)
			decon_reg_set_win_enable(DECON_ID, i, 0);

	decon_reg_all_win_shadow_update_req(DECON_ID);

	/* direct on + global update request + trigger unmask */
	if (decon_reg_start(DECON_ID, &dpu->psr) < 0) {
		drm_err(crtc->dev, "DECON did not start\n");
		__decon_dump(DECON_ID, e5515_cal_regs.decon,
			     e5515_cal_regs.decon, false);
	}
	dpu->started = true;
	dpu->boot_on = false;

	/* stand-in for the vblank interrupt: wait until the frame started */
	e5515_decon_wait_update_done(dpu, 100000);

	/* no interrupt handlers: report DMA/DPP configuration errors here */
	if (dpu->dpp_on) {
		idma_reg_get_irq_and_clear(dpu->dpp_id);
		if (test_bit(DPP_ATTR_DPP, &dpu->dpp_attr))
			dpp_reg_get_irq_and_clear(dpu->dpp_id);
	}

	if (psr)
		decon_reg_set_trigger(DECON_ID, &dpu->psr, DECON_TRIG_DISABLE);

send_event:
	spin_lock_irq(&crtc->dev->event_lock);
	event = crtc->state->event;
	crtc->state->event = NULL;
	if (event)
		drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irq(&crtc->dev->event_lock);
}

static const struct drm_crtc_helper_funcs e5515_crtc_helper_funcs = {
	.atomic_check = e5515_crtc_atomic_check,
	.atomic_begin = e5515_crtc_atomic_begin,
	.atomic_flush = e5515_crtc_atomic_flush,
	.atomic_enable = e5515_crtc_atomic_enable,
	.atomic_disable = e5515_crtc_atomic_disable,
};

static const struct drm_crtc_funcs e5515_crtc_funcs = {
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.reset = drm_atomic_helper_crtc_reset,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
};

/* ---------------------------------------------------------------------- */
/* encoder                                                                  */

/*
 * Called between the bridge chain's disable (panel display off) and its
 * post_disable (panel sleep in, DSIM off): DECON stops sending frames
 * before the link goes down, as in the vendor driver.
 */
static void e5515_encoder_atomic_disable(struct drm_encoder *encoder,
					 struct drm_atomic_commit *state)
{
	e5515_decon_stop(to_dpu(encoder->dev));
}

static const struct drm_encoder_helper_funcs e5515_encoder_helper_funcs = {
	.atomic_disable = e5515_encoder_atomic_disable,
};

/* ---------------------------------------------------------------------- */
/* DRM device                                                               */

/*
 * Pitch aligned to 64 bytes: buffers are shared with the GPU (Mesa kmsro
 * allocates its scanout buffers here) and Mali wants aligned rows. The
 * IDMA takes any full width in pixels, so 396 px rows become 400 px.
 */
static int e5515_dumb_create(struct drm_file *file, struct drm_device *drm,
			     struct drm_mode_create_dumb *args)
{
	u32 cpp = DIV_ROUND_UP(args->bpp, 8);

	args->pitch = ALIGN(args->width * cpp, 64);
	args->size = (u64)args->pitch * args->height;

	return drm_gem_dma_dumb_create_internal(file, drm, args);
}

DEFINE_DRM_GEM_DMA_FOPS(e5515_fops);

/*
 * Mesa's kmsro (and its exynos_dri.so) picks the render GPU (panfrost)
 * for any KMS-only device; "exynos" is in its list of known names.
 */
static const struct drm_driver e5515_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &e5515_fops,
	DRM_GEM_DMA_DRIVER_OPS_WITH_DUMB_CREATE(e5515_dumb_create),
	DRM_FBDEV_DMA_DRIVER_OPS,
	.name = "exynos",
	.desc = "Samsung Exynos5515 DPU",
	.major = 1,
	.minor = 0,
};

static const struct drm_mode_config_funcs e5515_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static const struct drm_mode_config_helper_funcs e5515_mode_config_helpers = {
	/* enables before plane updates: DECON is configured before flush */
	.atomic_commit_tail = drm_atomic_helper_commit_tail_rpm,
};

static int e5515_dpu_map_dpp(struct e5515_dpu *dpu,
			     struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	static const char * const dma_names[E5515_MAX_DPP] = {
		"dma-vg0", "dma-g0", "dma-g1" };
	static const char * const dpp_names[E5515_MAX_DPP] = {
		"dpp-vg0", "dpp-g0", "dpp-g1" };
	void __iomem *base;
	u32 id = 0;

	of_property_read_u32(dev->of_node, "samsung,dpp-channel", &id);
	if (id >= E5515_MAX_DPP)
		return dev_err_probe(dev, -EINVAL, "bad DPP channel %u\n", id);
	dpu->dpp_id = id;
	dpu->dpp_attr = id ? DPP_ATTR_G : DPP_ATTR_VG;

	base = devm_platform_ioremap_resource_byname(pdev, "dma-common");
	if (IS_ERR(base))
		return PTR_ERR(base);
	e5515_cal_regs.dma_com = base;

	base = devm_platform_ioremap_resource_byname(pdev, dma_names[id]);
	if (IS_ERR(base))
		return PTR_ERR(base);
	e5515_cal_regs.dma[id] = base;

	base = devm_platform_ioremap_resource_byname(pdev, dpp_names[id]);
	if (IS_ERR(base))
		return PTR_ERR(base);
	e5515_cal_regs.dpp[id] = base;

	return 0;
}

/* echo 1 > /sys/devices/platform/soc@0/138c0000.display-controller/dump */
static ssize_t dump_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct e5515_dpu *dpu = dev_get_drvdata(dev);
	struct dsim_regs regs;

	e5515_decon_log_boot_state(dpu);
	__decon_dump(DECON_ID, e5515_cal_regs.decon, e5515_cal_regs.decon,
		     false);
	__dpp_dump(dpu->dpp_id, e5515_cal_regs.dpp[dpu->dpp_id],
		   e5515_cal_regs.dma[dpu->dpp_id], dpu->dpp_attr);
	dsim_to_regs_param(&e5515_dsim_cal, &regs);
	__dsim_dump(0, &regs);

	return count;
}
static DEVICE_ATTR_WO(dump);

static struct attribute *e5515_decon_attrs[] = {
	&dev_attr_dump.attr,
	NULL
};
ATTRIBUTE_GROUPS(e5515_decon);

static void e5515_put_bridge(void *data)
{
	drm_bridge_put(data);
}

static int e5515_decon_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *dsim_np;
	struct e5515_dpu *dpu;
	struct drm_device *drm;
	void __iomem *base;
	int ret;

	dsim_np = of_parse_phandle(dev->of_node, "samsung,dsim", 0);
	if (!dsim_np)
		return dev_err_probe(dev, -ENODEV, "no samsung,dsim phandle\n");

	dpu = devm_drm_dev_alloc(dev, &e5515_drm_driver, struct e5515_dpu, drm);
	if (IS_ERR(dpu)) {
		of_node_put(dsim_np);
		return PTR_ERR(dpu);
	}
	dpu->dev = dev;
	drm = &dpu->drm;
	platform_set_drvdata(pdev, dpu);

	/* the DSIM bridge appears once the panel attached to the DSI host */
	dpu->bridge = of_drm_find_and_get_bridge(dsim_np);
	of_node_put(dsim_np);
	if (!dpu->bridge)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "waiting for the DSIM bridge (panel)\n");
	ret = devm_add_action_or_reset(dev, e5515_put_bridge, dpu->bridge);
	if (ret)
		return ret;

	base = devm_platform_ioremap_resource_byname(pdev, "decon");
	if (IS_ERR(base))
		return PTR_ERR(base);
	e5515_cal_regs.decon = base;

	ret = e5515_dpu_map_dpp(dpu, pdev);
	if (ret)
		return ret;

	/* normally held by the DSIM already, which also checked the power */
	ret = e5515_hold_bus_clock(dev);
	if (ret)
		return ret;

	/* buffers are scanned out through physical addresses (no SysMMU) */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	dpu->psr.psr_mode = DECON_MIPI_COMMAND_MODE;
	dpu->psr.trig_mode = DECON_HW_TRIG;
	dpu->psr.out_type = DECON_OUT_DSI;
	dpu->psr.dsi_mode = DSI_MODE_SINGLE;
	dpu->lcd.fps = 60;

	dpu->boot_on = decon_reg_get_run_status(DECON_ID);
	e5515_decon_log_boot_state(dpu);

	if (!cold_init && (!dpu->boot_on || !e5515_dsim_link_is_up(dpu->bridge)))
		return dev_err_probe(dev, -ENODEV,
				     "bootloader display not running (DECON %d, link %d), left alone\n",
				     dpu->boot_on,
				     e5515_dsim_link_is_up(dpu->bridge));

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = 16;
	drm->mode_config.min_height = 16;
	drm->mode_config.max_width = 4096;
	drm->mode_config.max_height = 4096;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.funcs = &e5515_mode_config_funcs;
	drm->mode_config.helper_private = &e5515_mode_config_helpers;

	ret = drm_universal_plane_init(drm, &dpu->plane, 1, &e5515_plane_funcs,
				       e5515_plane_formats,
				       ARRAY_SIZE(e5515_plane_formats), NULL,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&dpu->plane, &e5515_plane_helper_funcs);

	ret = drm_crtc_init_with_planes(drm, &dpu->crtc, &dpu->plane, NULL,
					&e5515_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&dpu->crtc, &e5515_crtc_helper_funcs);

	dpu->encoder = drmm_plain_encoder_alloc(drm, NULL, DRM_MODE_ENCODER_DSI,
						NULL);
	if (IS_ERR(dpu->encoder))
		return PTR_ERR(dpu->encoder);
	dpu->encoder->possible_crtcs = drm_crtc_mask(&dpu->crtc);
	drm_encoder_helper_add(dpu->encoder, &e5515_encoder_helper_funcs);

	ret = drm_bridge_attach(dpu->encoder, dpu->bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return dev_err_probe(dev, ret, "failed to attach DSIM bridge\n");

	dpu->connector = drm_bridge_connector_init(drm, dpu->encoder);
	if (IS_ERR(dpu->connector))
		return dev_err_probe(dev, PTR_ERR(dpu->connector),
				     "failed to create connector\n");
	drm_connector_attach_encoder(dpu->connector, dpu->encoder);

	drm_mode_config_reset(drm);

	if (dryrun)
		return dev_err_probe(dev, -ENODEV,
				     "dry run: ready to take over, nothing changed\n");

	/* last thing before registering: take over from simpledrm/simplefb */
	ret = aperture_remove_all_conflicting_devices(e5515_drm_driver.name);
	if (ret)
		return ret;

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;

	drm_client_setup(drm, NULL);

	return 0;
}

static void e5515_decon_remove(struct platform_device *pdev)
{
	struct e5515_dpu *dpu = platform_get_drvdata(pdev);

	drm_dev_unregister(&dpu->drm);
	drm_atomic_helper_shutdown(&dpu->drm);
}

static void e5515_decon_shutdown(struct platform_device *pdev)
{
	struct e5515_dpu *dpu = platform_get_drvdata(pdev);

	drm_atomic_helper_shutdown(&dpu->drm);
}

static int e5515_decon_suspend(struct device *dev)
{
	struct e5515_dpu *dpu = dev_get_drvdata(dev);

	return drm_mode_config_helper_suspend(&dpu->drm);
}

static int e5515_decon_resume(struct device *dev)
{
	struct e5515_dpu *dpu = dev_get_drvdata(dev);

	return drm_mode_config_helper_resume(&dpu->drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(e5515_decon_pm_ops, e5515_decon_suspend,
				e5515_decon_resume);

static const struct of_device_id e5515_decon_of_match[] = {
	{ .compatible = "samsung,exynos5515-decon" },
	{ }
};
MODULE_DEVICE_TABLE(of, e5515_decon_of_match);

struct platform_driver e5515_decon_driver = {
	.probe = e5515_decon_probe,
	.remove = e5515_decon_remove,
	.shutdown = e5515_decon_shutdown,
	.driver = {
		.name = "exynos5515-decon",
		.of_match_table = e5515_decon_of_match,
		.pm = pm_sleep_ptr(&e5515_decon_pm_ops),
		.dev_groups = e5515_decon_groups,
	},
};

static struct platform_driver * const e5515_drivers[] = {
	&e5515_dsim_driver,
	&e5515_decon_driver,
};

static int __init e5515_drm_init(void)
{
	if (drm_firmware_drivers_only())
		return -ENODEV;

	return platform_register_drivers(e5515_drivers,
					 ARRAY_SIZE(e5515_drivers));
}
module_init(e5515_drm_init);

static void __exit e5515_drm_exit(void)
{
	platform_unregister_drivers(e5515_drivers, ARRAY_SIZE(e5515_drivers));
}
module_exit(e5515_drm_exit);

MODULE_DESCRIPTION("Samsung Exynos5515 DECON/DPP/DSIM DRM driver");
MODULE_LICENSE("GPL");
