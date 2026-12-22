// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S6E36W5X01 DDI with the SDC AMB675TG01 396x396 round AMOLED
 * (Galaxy Watch FE, "watch_fe_small"). MIPI DSI command mode, one lane.
 *
 * The command sequences, the brightness table and the parameter offsets
 * are taken from Samsung's USDM panel driver for this panel
 * (drivers/video/fbdev/samsung/panel/s6e36w5x01/
 * s6e36w5x01_watch_fe_small_panel.h in the 5.15 vendor kernel):
 * PANEL_PRE_INIT_SEQ, PANEL_INIT_SEQ, PANEL_SET_BL_SEQ,
 * PANEL_DISPLAY_ON/OFF_SEQ, PANEL_EXIT_SEQ and PANEL_ALPM_SET_BL/EXIT_SEQ.
 *
 * USDM conventions kept here: one byte packets are DCS short writes,
 * longer ones DCS long writes (also for two bytes), and a packet with a
 * parameter offset is preceded by the "pointing" global parameter command
 * B0 <offset> <register> (DDI_SUPPORT_WRITE_GPARA | DDI_SUPPORT_POINT_GPARA).
 *
 * The power and reset sequence lives in the board DT of the stock
 * firmware, which is not available: it is a guess here (TODO live-dt).
 *
 * Copyright (c) 2016-2023 Samsung Electronics Co., Ltd.
 * Copyright (c) 2026 Vicy-DE <maier_victor@web.de>
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

/*
 * What a blanked backlight (brightness 0, or FBIOBLANK on the fbdev
 * emulation, which is what mce uses to switch the screen off) does:
 * 0 = DCS display off only, the panel keeps running (safe default)
 * 1 = display off and sleep in; unblank runs the vendor sleep-out/init
 *     sequence again (vendor screen-off path, saves more power)
 */
static int blank_sleep;
module_param(blank_sleep, int, 0644);
MODULE_PARM_DESC(blank_sleep, "Blank: 0 = display off, 1 = display off + sleep in");

/*
 * Run the full power-on/init sequence at the first enable even when the
 * bootloader left the panel running.
 */
static bool force_init;
module_param(force_init, bool, 0444);
MODULE_PARM_DESC(force_init, "Re-initialise the panel at the first enable");

/* unprepare: also assert reset and cut the supplies (else only sleep in) */
static bool power_off = true;
module_param(power_off, bool, 0644);
MODULE_PARM_DESC(power_off, "Assert reset and switch supplies off on unprepare");

#define S6E36W5X01_MAX_BRIGHTNESS	255
#define S6E36W5X01_DEF_BRIGHTNESS	128
#define S6E36W5X01_TSET_25C		0x19	/* no panel temperature input */

/* s6e36w5x01.c: smooth dimming needs the panel on for a while */
#define SMOOTH_DIM_DELAY_AFTER_DISPLAYON_MS	500
#define SMOOTH_DIM_DELAY_PREV_BRIGHTNESS_MS	180

enum s6e36w5x01_state {
	S6E36W5X01_OFF,		/* supplies off or reset asserted */
	S6E36W5X01_SLEEP,	/* powered and initialised, sleep in */
	S6E36W5X01_ON,		/* sleep out, initialised */
};

struct s6e36w5x01 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator_bulk_data supplies[2];	/* vddi, vci */
	struct gpio_desc *reset_gpio;
	struct backlight_device *bl;

	struct mutex lock;
	enum s6e36w5x01_state state;
	bool enabled;			/* between drm enable and disable */
	bool display_on;		/* DCS display on sent */
	bool lpm;			/* ALPM (low power) brightness mode */
	ktime_t display_on_time;
	ktime_t last_bl_time;
};

static inline struct s6e36w5x01 *to_s6e36w5x01(struct drm_panel *panel)
{
	return container_of(panel, struct s6e36w5x01, panel);
}

/* ---------------------------------------------------------------------- */
/* command transfer                                                         */

struct s6e36w5x01_seq {
	struct s6e36w5x01 *ctx;
	int err;
};

static int s6e36w5x01_tx(struct s6e36w5x01 *ctx, const u8 *buf, size_t len)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_msg msg = {
		.channel = dsi->channel,
		.type = len == 1 ? MIPI_DSI_DCS_SHORT_WRITE :
				   MIPI_DSI_DCS_LONG_WRITE,
		.tx_buf = buf,
		.tx_len = len,
	};
	ssize_t ret;

	if (!dsi->host || !dsi->host->ops || !dsi->host->ops->transfer)
		return -ENODEV;

	ret = dsi->host->ops->transfer(dsi->host, &msg);

	return ret < 0 ? ret : 0;
}

static void s6e36w5x01_write(struct s6e36w5x01_seq *seq, u8 ofs,
			     const u8 *buf, size_t len)
{
	struct s6e36w5x01 *ctx = seq->ctx;

	if (seq->err)
		return;

	if (ofs) {
		const u8 gpara[3] = { 0xb0, ofs, buf[0] };

		seq->err = s6e36w5x01_tx(ctx, gpara, sizeof(gpara));
		if (seq->err)
			goto err;
	}

	seq->err = s6e36w5x01_tx(ctx, buf, len);
	if (!seq->err)
		return;
err:
	dev_err(&ctx->dsi->dev, "write %02x (offset 0x%02x) failed: %d\n",
		buf[0], ofs, seq->err);
}

#define s6e_write(seq, ofs, ...) do {				\
		static const u8 _d[] = { __VA_ARGS__ };		\
		s6e36w5x01_write(seq, ofs, _d, ARRAY_SIZE(_d));	\
	} while (0)

#define s6e_write_buf(seq, ofs, ...) do {			\
		const u8 _d[] = { __VA_ARGS__ };		\
		s6e36w5x01_write(seq, ofs, _d, ARRAY_SIZE(_d));	\
	} while (0)

static void s6e_msleep(struct s6e36w5x01_seq *seq, unsigned int ms)
{
	if (!seq->err)
		msleep(ms);
}

#define key1_enable(seq)	s6e_write(seq, 0, 0x9f, 0xa5, 0xa5)
#define key1_disable(seq)	s6e_write(seq, 0, 0x9f, 0x5a, 0x5a)
#define key2_enable(seq)	s6e_write(seq, 0, 0xf0, 0x5a, 0x5a)
#define key2_disable(seq)	s6e_write(seq, 0, 0xf0, 0xa5, 0xa5)
#define key3_enable(seq)	s6e_write(seq, 0, 0xfc, 0x5a, 0x5a)
#define key3_disable(seq)	s6e_write(seq, 0, 0xfc, 0xa5, 0xa5)

/* ---------------------------------------------------------------------- */
/* sequences                                                                */

/*
 * s6e36w5x01_watch_fe_small_brt_table: platform level -> WRDISBV. Levels
 * 0..2 map to 0x02, then 1:1 up to 0xff. The 45 HBM steps above 255 are
 * not exposed (they would turn the "maximum" of a backlight slider into
 * the outdoor high brightness mode).
 */
static u8 s6e36w5x01_dbv(int level)
{
	return clamp(level, 2, 255);
}

/* s6e36w5x01_cond_is_smooth_dimming_available() */
static bool s6e36w5x01_smooth_dimming(struct s6e36w5x01 *ctx)
{
	ktime_t now = ktime_get();
	bool ret = false;

	if (!ctx->display_on)
		goto out;
	if (ktime_ms_delta(now, ctx->display_on_time) <
	    SMOOTH_DIM_DELAY_AFTER_DISPLAYON_MS)
		goto out;
	if (ktime_ms_delta(now, ctx->last_bl_time) <
	    SMOOTH_DIM_DELAY_PREV_BRIGHTNESS_MS)
		goto out;
	ret = true;
out:
	ctx->last_bl_time = now;
	return ret;
}

/* s6e36w5x01_watch_fe_small_set_bl_param_cmdtbl, HBM off */
static void s6e36w5x01_set_bl_param(struct s6e36w5x01_seq *seq, int level)
{
	struct s6e36w5x01 *ctx = seq->ctx;

	if (s6e36w5x01_smooth_dimming(ctx))
		s6e_write(seq, 0x05, 0xb1, 0x20);	/* 32 frame dimming */
	s6e_write(seq, 0, 0x53, 0x28);			/* HBM off, smooth */
	s6e_write_buf(seq, 0, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
		      s6e36w5x01_dbv(level));
	s6e_write(seq, 0x1e, 0xfe, 0x3c, 0x00);		/* ACL set */
	s6e_write(seq, 0, 0x55, 0x00);			/* ACL off (HBM: 0x02) */
	s6e_write(seq, 0x1a, 0xb5, 0x06, 0x66, 0x99, 0x09); /* ELVSS temp */
	s6e_write(seq, 0, 0xb5, S6E36W5X01_TSET_25C);	/* TSET */
	s6e_write(seq, 0, 0xf7, 0x0f);			/* gamma update */
}

/* PANEL_PRE_INIT_SEQ: oscillator, sleep out, second PMIC */
static void s6e36w5x01_pre_init(struct s6e36w5x01_seq *seq)
{
	s6e_msleep(seq, 20);
	key1_enable(seq);
	key2_enable(seq);
	key3_enable(seq);

	s6e_write(seq, 0, 0xd0, 0x08);			/* OSC 1 */
	s6e_write(seq, 0x09, 0xd7, 0x4c);		/* OSC 2 */
	s6e_write(seq, 0, 0xfe, 0xb0);			/* OSC 3 */
	s6e_write(seq, 0, 0xfe, 0x30);			/* OSC 4 */

	s6e_write(seq, 0, MIPI_DCS_EXIT_SLEEP_MODE);
	s6e_msleep(seq, 10);
	s6e_write(seq, 0, 0xb5, 0x19, 0xad, 0x3a);	/* second PMIC 1 */
	s6e_write(seq, 0x5f, 0xb5, 0x50);		/* second PMIC 2 */
	s6e_write(seq, 0, 0xf7, 0x0f);			/* gamma update */

	key3_disable(seq);
	key2_disable(seq);
	key1_disable(seq);
	s6e_msleep(seq, 20);
}

/* PANEL_INIT_SEQ */
static void s6e36w5x01_init(struct s6e36w5x01_seq *seq, int level)
{
	key1_enable(seq);
	key2_enable(seq);
	key3_enable(seq);

	s6e_write(seq, 0x05, 0xb1, 0x08);		/* smooth dimming init */
	s6e_write(seq, 0, 0xc5, 0x15, 0x10, 0x50, 0x1d, 0x35, 0x55); /* FFC */

	s6e36w5x01_set_bl_param(seq, level);

	s6e_write(seq, 0, MIPI_DCS_SET_TEAR_ON, 0x00, 0x00);
	s6e_write(seq, 0x07, 0xb9, 0x31, 0x21);		/* TSP vsync */
	s6e_write(seq, 0x1a, 0xef, 0x00);		/* C31 FD off */
	s6e_write(seq, 0, 0xed, 0x04, 0x40, 0x40);	/* ERR_FG set 1 */
	s6e_write(seq, 0x3b, 0xf4, 0x04, 0x00);		/* ERR_FG set 2 */

	key3_disable(seq);
	key2_disable(seq);
	key1_disable(seq);
}

/* PANEL_SET_BL_SEQ */
static int s6e36w5x01_set_brightness(struct s6e36w5x01 *ctx, int level)
{
	struct s6e36w5x01_seq seq = { .ctx = ctx };

	key1_enable(&seq);
	key2_enable(&seq);
	key3_enable(&seq);
	s6e36w5x01_set_bl_param(&seq, level);
	key3_disable(&seq);
	key2_disable(&seq);
	key1_disable(&seq);

	return seq.err;
}

/* PANEL_DISPLAY_ON_SEQ */
static int s6e36w5x01_display_on(struct s6e36w5x01 *ctx)
{
	struct s6e36w5x01_seq seq = { .ctx = ctx };

	key1_enable(&seq);
	s6e_write(&seq, 0, MIPI_DCS_SET_DISPLAY_ON);
	key1_disable(&seq);

	if (!seq.err) {
		ctx->display_on = true;
		ctx->display_on_time = ktime_get();
	}

	return seq.err;
}

/* PANEL_DISPLAY_OFF_SEQ */
static int s6e36w5x01_display_off(struct s6e36w5x01 *ctx)
{
	struct s6e36w5x01_seq seq = { .ctx = ctx };

	key1_enable(&seq);
	s6e_write(&seq, 0, MIPI_DCS_SET_DISPLAY_OFF);
	key1_disable(&seq);

	ctx->display_on = false;

	return seq.err;
}

/* PANEL_EXIT_SEQ (without the register dumps) */
static int s6e36w5x01_sleep_in(struct s6e36w5x01 *ctx)
{
	struct s6e36w5x01_seq seq = { .ctx = ctx };

	key1_enable(&seq);
	key2_enable(&seq);
	key2_disable(&seq);
	s6e_write(&seq, 0, MIPI_DCS_ENTER_SLEEP_MODE);
	s6e_msleep(&seq, 120);
	key1_disable(&seq);

	ctx->display_on = false;

	return seq.err;
}

/* sleep out and init, from SLEEP or from just after reset */
static int s6e36w5x01_sleep_out(struct s6e36w5x01 *ctx)
{
	struct s6e36w5x01_seq seq = { .ctx = ctx };

	s6e36w5x01_pre_init(&seq);
	s6e36w5x01_init(&seq, backlight_get_brightness(ctx->bl));

	return seq.err;
}

/* PANEL_ALPM_SET_BL_SEQ (low brightness, low frequency drive) */
static int s6e36w5x01_lpm_enter(struct s6e36w5x01 *ctx)
{
	struct s6e36w5x01_seq seq = { .ctx = ctx };
	int level = backlight_get_brightness(ctx->bl);

	key1_enable(&seq);
	key2_enable(&seq);
	/* lpm_brt_table: 0x02 up to level 20, 0x15 above */
	s6e_write_buf(&seq, 0, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
		      level <= 20 ? 0x02 : 0x15);
	s6e_write(&seq, 0, 0x60, 0x01);			/* LPM fps */
	s6e_write(&seq, 0, 0xbd, 0x61);			/* LFD on/off */
	s6e_write(&seq, 0x04, 0xbd, 0x00, 0x00, 0x44, 0x00, 0x08); /* LFD freq */
	s6e_write(&seq, 0, 0xf7, 0x0f);			/* gamma update */
	key2_disable(&seq);
	key1_disable(&seq);

	return seq.err;
}

/* PANEL_ALPM_EXIT_SEQ, then normal brightness again */
static int s6e36w5x01_lpm_exit(struct s6e36w5x01 *ctx)
{
	struct s6e36w5x01_seq seq = { .ctx = ctx };

	key1_enable(&seq);
	key2_enable(&seq);
	s6e_write(&seq, 0, 0x60, 0x01);			/* fps */
	s6e_write(&seq, 0, 0xbd, 0x61);			/* LFD on/off */
	s6e_write(&seq, 0x04, 0xbd, 0x02, 0x02, 0x00, 0x00, 0x01); /* LFD freq */
	s6e_write(&seq, 0, 0xf7, 0x0f);			/* gamma update */
	key2_disable(&seq);
	key1_disable(&seq);

	if (seq.err)
		return seq.err;

	return s6e36w5x01_set_brightness(ctx, backlight_get_brightness(ctx->bl));
}

/* ---------------------------------------------------------------------- */
/* power                                                                    */

/*
 * Guessed (TODO live-dt): the stock board DT has the real "panel_power_on",
 * "panel_reset_lp11" and "panel_power_off" sequences. Reset is gpg3-1,
 * active low (panel_0 node of the stock SoC DT).
 */
static int s6e36w5x01_power_on(struct s6e36w5x01 *ctx)
{
	int ret;

	ret = regulator_enable(ctx->supplies[0].consumer);	/* vddi */
	if (ret)
		return ret;
	usleep_range(1000, 2000);
	ret = regulator_enable(ctx->supplies[1].consumer);	/* vci */
	if (ret) {
		regulator_disable(ctx->supplies[0].consumer);
		return ret;
	}
	usleep_range(10000, 11000);

	/* the DSIM link is up (LP-11) at this point: reset pulse */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);

	return 0;
}

static void s6e36w5x01_power_off(struct s6e36w5x01 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	regulator_disable(ctx->supplies[1].consumer);		/* vci */
	usleep_range(1000, 2000);
	regulator_disable(ctx->supplies[0].consumer);		/* vddi */
}

/* ---------------------------------------------------------------------- */
/* drm_panel                                                                */

static int s6e36w5x01_prepare(struct drm_panel *panel)
{
	struct s6e36w5x01 *ctx = to_s6e36w5x01(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret = 0;

	mutex_lock(&ctx->lock);

	switch (ctx->state) {
	case S6E36W5X01_ON:
		/* left running by the bootloader */
		dev_info(dev, "panel already on, skipping init\n");
		goto out;
	case S6E36W5X01_OFF:
		ret = s6e36w5x01_power_on(ctx);
		if (ret) {
			dev_err(dev, "power on failed: %d\n", ret);
			goto out;
		}
		ctx->state = S6E36W5X01_SLEEP;
		fallthrough;
	case S6E36W5X01_SLEEP:
		ret = s6e36w5x01_sleep_out(ctx);
		if (ret) {
			/* drm_panel will not call unprepare: power down here */
			dev_err(dev, "init sequence failed: %d\n", ret);
			s6e36w5x01_power_off(ctx);
			ctx->state = S6E36W5X01_OFF;
			goto out;
		}
		ctx->state = S6E36W5X01_ON;
		ctx->lpm = false;
		break;
	}

out:
	mutex_unlock(&ctx->lock);
	return ret;
}

static int s6e36w5x01_enable(struct drm_panel *panel)
{
	struct s6e36w5x01 *ctx = to_s6e36w5x01(panel);
	int level, ret = 0;

	mutex_lock(&ctx->lock);

	ctx->enabled = true;
	level = backlight_get_brightness(ctx->bl);
	if (level) {
		ret = s6e36w5x01_set_brightness(ctx, level);
		if (!ret)
			ret = s6e36w5x01_display_on(ctx);
	}

	mutex_unlock(&ctx->lock);
	return ret;
}

static int s6e36w5x01_disable(struct drm_panel *panel)
{
	struct s6e36w5x01 *ctx = to_s6e36w5x01(panel);

	mutex_lock(&ctx->lock);

	ctx->enabled = false;
	if (ctx->state == S6E36W5X01_ON)
		s6e36w5x01_display_off(ctx);

	mutex_unlock(&ctx->lock);
	return 0;
}

static int s6e36w5x01_unprepare(struct drm_panel *panel)
{
	struct s6e36w5x01 *ctx = to_s6e36w5x01(panel);

	mutex_lock(&ctx->lock);

	if (ctx->state == S6E36W5X01_ON) {
		s6e36w5x01_sleep_in(ctx);
		ctx->state = S6E36W5X01_SLEEP;
	}

	if (power_off && ctx->state == S6E36W5X01_SLEEP) {
		s6e36w5x01_power_off(ctx);
		ctx->state = S6E36W5X01_OFF;
	}

	mutex_unlock(&ctx->lock);
	return 0;
}

static const struct drm_display_mode s6e36w5x01_mode = {
	/* porches of the s6e36w4x01 lcd_info, only used for timing math */
	.clock = (396 + 1 + 1 + 3) * (396 + 10 + 1 + 6) * 60 / 1000,
	.hdisplay = 396,
	.hsync_start = 396 + 1,
	.hsync_end = 396 + 1 + 1,
	.htotal = 396 + 1 + 1 + 3,
	.vdisplay = 396,
	.vsync_start = 396 + 10,
	.vsync_end = 396 + 10 + 1,
	.vtotal = 396 + 10 + 1 + 6,
	.width_mm = 30,
	.height_mm = 30,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int s6e36w5x01_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector,
						    &s6e36w5x01_mode);
}

static const struct drm_panel_funcs s6e36w5x01_panel_funcs = {
	.prepare = s6e36w5x01_prepare,
	.enable = s6e36w5x01_enable,
	.disable = s6e36w5x01_disable,
	.unprepare = s6e36w5x01_unprepare,
	.get_modes = s6e36w5x01_get_modes,
};

/* ---------------------------------------------------------------------- */
/* backlight                                                                */

static int s6e36w5x01_bl_update_status(struct backlight_device *bl)
{
	struct s6e36w5x01 *ctx = bl_get_data(bl);
	int level = backlight_get_brightness(bl);
	int ret = 0;

	mutex_lock(&ctx->lock);

	/* applied by prepare/enable when the panel is not running */
	if (!ctx->enabled)
		goto out;

	if (!level) {
		/* screen off from mce (fbdev blank) or brightness 0 */
		if (ctx->state == S6E36W5X01_ON) {
			ret = s6e36w5x01_display_off(ctx);
			if (blank_sleep) {
				ret = s6e36w5x01_sleep_in(ctx);
				ctx->state = S6E36W5X01_SLEEP;
			}
		}
		goto out;
	}

	if (ctx->state == S6E36W5X01_SLEEP) {
		ret = s6e36w5x01_sleep_out(ctx);
		if (ret)
			goto out;
		ctx->state = S6E36W5X01_ON;
		ctx->lpm = false;
	}
	if (ctx->state != S6E36W5X01_ON)
		goto out;

	if (ctx->lpm)
		ret = s6e36w5x01_lpm_enter(ctx);
	else
		ret = s6e36w5x01_set_brightness(ctx, level);
	if (!ret && !ctx->display_on)
		ret = s6e36w5x01_display_on(ctx);

out:
	mutex_unlock(&ctx->lock);
	return ret;
}

static const struct backlight_ops s6e36w5x01_bl_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = s6e36w5x01_bl_update_status,
};

/* ---------------------------------------------------------------------- */
/* sysfs: low power (AOD-style) brightness mode, for experiments          */

static ssize_t lpm_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct s6e36w5x01 *ctx = mipi_dsi_get_drvdata(to_mipi_dsi_device(dev));

	return sysfs_emit(buf, "%d\n", ctx->lpm);
}

static ssize_t lpm_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct s6e36w5x01 *ctx = mipi_dsi_get_drvdata(to_mipi_dsi_device(dev));
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	if (ctx->enabled && ctx->state == S6E36W5X01_ON && on != ctx->lpm) {
		ret = on ? s6e36w5x01_lpm_enter(ctx) : s6e36w5x01_lpm_exit(ctx);
		if (!ret)
			ctx->lpm = on;
	} else if (!ctx->enabled) {
		ret = -EBUSY;
	}
	mutex_unlock(&ctx->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(lpm);

static struct attribute *s6e36w5x01_attrs[] = {
	&dev_attr_lpm.attr,
	NULL
};
ATTRIBUTE_GROUPS(s6e36w5x01);

/* ---------------------------------------------------------------------- */
/* driver                                                                   */

static int s6e36w5x01_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = S6E36W5X01_DEF_BRIGHTNESS,
		.max_brightness = S6E36W5X01_MAX_BRIGHTNESS,
		.scale = BACKLIGHT_SCALE_LINEAR,
	};
	struct s6e36w5x01 *ctx;
	bool boot_on;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct s6e36w5x01, panel,
				   &s6e36w5x01_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	mutex_init(&ctx->lock);
	mipi_dsi_set_drvdata(dsi, ctx);

	/* TODO live-dt: 1.8 V I/O and 3.0 V analog supply names */
	ctx->supplies[0].supply = "vddi";
	ctx->supplies[1].supply = "vci";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ctx->supplies),
				      ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	/*
	 * Do not touch the reset line yet: if the bootloader left the panel
	 * running (reset output and deasserted) it is taken over as it is.
	 */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset GPIO\n");

	boot_on = gpiod_get_direction(ctx->reset_gpio) == 0 &&
		  gpiod_get_value_cansleep(ctx->reset_gpio) == 0;
	dev_info(dev, "reset line %s at probe%s\n",
		 boot_on ? "released, panel left on by the bootloader" :
			   "asserted or input, panel off",
		 force_init ? ", full init forced" : "");

	if (boot_on && !force_init) {
		/* keep the rails up: they were enabled by the bootloader */
		ret = regulator_bulk_enable(ARRAY_SIZE(ctx->supplies),
					    ctx->supplies);
		if (ret)
			return dev_err_probe(dev, ret, "failed to enable supplies\n");
		ret = gpiod_direction_output(ctx->reset_gpio, 0);
		ctx->state = S6E36W5X01_ON;
		ctx->display_on = true;
		ctx->display_on_time = ktime_get();
	} else {
		ret = gpiod_direction_output(ctx->reset_gpio, 1);
		ctx->state = S6E36W5X01_OFF;
	}
	if (ret)
		return dev_err_probe(dev, ret, "failed to drive reset GPIO\n");

	dsi->lanes = 1;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/* command mode, non-continuous clock (vendor dsim_reg_set_config) */
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/* the DSI host must be up before prepare() sends the init sequence */
	ctx->panel.prepare_prev_first = true;

	/*
	 * Named after the panel so mce (which takes the first
	 * /sys/class/backlight entry) finds it.
	 */
	ctx->bl = devm_backlight_device_register(dev, "s6e36w5x01", dev, ctx,
						 &s6e36w5x01_bl_ops, &props);
	if (IS_ERR(ctx->bl))
		return dev_err_probe(dev, PTR_ERR(ctx->bl),
				     "failed to register backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	return 0;
}

static void s6e36w5x01_remove(struct mipi_dsi_device *dsi)
{
	struct s6e36w5x01 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id s6e36w5x01_of_match[] = {
	{ .compatible = "samsung,s6e36w5x01" },
	{ }
};
MODULE_DEVICE_TABLE(of, s6e36w5x01_of_match);

static struct mipi_dsi_driver s6e36w5x01_driver = {
	.probe = s6e36w5x01_probe,
	.remove = s6e36w5x01_remove,
	.driver = {
		.name = "panel-samsung-s6e36w5x01",
		.of_match_table = s6e36w5x01_of_match,
		.dev_groups = s6e36w5x01_groups,
	},
};
module_mipi_dsi_driver(s6e36w5x01_driver);

MODULE_DESCRIPTION("DRM driver for the Samsung S6E36W5X01 DSI AMOLED panel");
MODULE_LICENSE("GPL");
