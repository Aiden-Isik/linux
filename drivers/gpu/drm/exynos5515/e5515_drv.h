/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Samsung Exynos5515 (Exynos W920) display: DECON + DPP + DSIM.
 *
 * DRM front end for Samsung's DPU 3.0 CAL (see cal/). It drives a single
 * DECON in MIPI command mode with HW (TE) trigger, one DPP channel as the
 * primary plane and one DSIM link to a command mode panel.
 */

#ifndef __E5515_DRV_H__
#define __E5515_DRV_H__

#include <linux/mutex.h>
#include <linux/regmap.h>

#include <drm/drm_bridge.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_encoder.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_plane.h>

#include "cal/e5515_cal.h"

struct e5515_dsim {
	struct device *dev;
	struct drm_bridge bridge;
	struct mipi_dsi_host host;
	struct mipi_dsi_device *device;

	struct regmap *pmu;
	u32 phy_iso_offset;

	struct mutex lock;		/* state and command FIFO */
	bool on;			/* link up, commands can be sent */
	bool boot_on;			/* link was left up by the bootloader */
	u32 lanes;			/* DSIM_LANE_* mask incl. clock lane */
	int pl_cnt;			/* bytes queued in the payload FIFO */

	struct exynos_panel_info lcd;
	struct dsim_clks clks;
	struct drm_display_mode mode;
};

/* e5515_dsim.c */
extern struct platform_driver e5515_dsim_driver;
int e5515_hold_bus_clock(struct device *dev);
bool e5515_dsim_link_is_up(struct drm_bridge *bridge);

/* e5515_drm.c */
extern struct platform_driver e5515_decon_driver;

#endif /* __E5515_DRV_H__ */
