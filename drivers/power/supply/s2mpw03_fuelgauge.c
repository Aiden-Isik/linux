// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Samsung S2MPW03 PMIC fuel gauge driver, registers the "battery" supply.
 *
 * Ported from Samsung's 5.15 vendor kernel of the Galaxy Watch FE
 * (SM-R861, "lucky7"): drivers/battery/fuelgauge/s2mpw03/s2mpw03_fuelgauge.[ch]
 * and the parts of drivers/battery/common/sec_battery.c that turn the raw
 * gauge SOC into the reported capacity (capacity_max scaling, dynamic
 * rescale at full charge, atomic 1 % steps, CONFIG_UI_SOC_PROLONGING=y as
 * in the lucky7 defconfig).
 *
 * Copyright (C) 2021 Samsung Electronics, Inc.
 * Copyright (C) 2022 Samsung Electronics, Inc.
 *
 * The gauge keeps its state while the battery is connected; Samsung's
 * bootloader loads the battery model (and restores it when CONFIG2 bit 4
 * says a previous write was interrupted). The vendor kernel never rewrites
 * the model at probe, so neither does this driver, except when DT provides
 * "fuelgauge,battery_data" and the gauge matches none of its age steps.
 *
 * Register writes at probe (FG block unless noted), all done by the vendor
 * driver at every boot:
 *   INTM    0x03 bit7  = 1     FG_IF_EN, gauge I2C write enable
 *   CONFIG2 0x17 bit6  = 0     \
 *   0x25               = 0x78   |
 *   TOP 0x0d           = 0x40   | "FG clock switching W/A"
 *   (2-3 ms)                    |  (skip with samsung,skip-fg-clock-wa)
 *   0x25               = 0x70   |
 *   TOP 0x0d           = 0x00   |
 *   0x18               = 0x24   |
 *   TOP 0x15           = 0x03  /
 *   only with DT model data that does not match the gauge: CONFIG2 bit4,
 *   0x0b-0x0f, 0x15, 0x19[7:4], 0x28[7:4], 0x2e-0x85, 0xbc-0xd1, CONFIG2
 *   bits 2/3, CONFIG 0x33 (restart), with CHG CTRL1 EN_CHG off meanwhile.
 * At runtime: MONOUT_CFG 0x19 [3:0] = 5 (select current) before each
 * current read, as the vendor does; the clock W/A again (without the last
 * two writes) when VBAT is stuck. Not ported: the trim register (0x26-0x2b)
 * save/restore (writes back the value just read), the fuel alert setup
 * (FG IRQs are not wired up) and the runtime "dumpdone" workarounds (they
 * rewrite trim registers and need the model data).
 *
 * Optional properties of the DT child node "samsung,s2mpw03-fuelgauge"
 * (vendor names, used with the defaults below when absent):
 *   fuelgauge,capacity_max                0.1 %, default 990 (GUESS)
 *   fuelgauge,capacity_max_margin         0.1 %, default 100 (GUESS)
 *   fuelgauge,capacity_min                0.1 %, default 0
 *   fuelgauge,capacity_calculation_type   default 28 = dynamic scale |
 *                                         atomic | skip abnormal (GUESS)
 *   fuelgauge,capacity_full               mAh, default 247 (GUESS)
 *   charge-full-design-microamp-hours     uAh, overrides the above
 *   fuelgauge,voltage_check_count         VBAT stuck polls, default 20
 *   fuelgauge,flag                        bit2 = stuck W/A, default 0x7
 *   fuelgauge,battery_data                u8 array, n * 118 bytes (age steps)
 *   samsung,skip-fg-clock-wa              bool, skip the clock W/A writes
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/mfd/s2mpw03.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

/* FG block registers (vendor s2mpw03_fuelgauge.h) */
#define S2MPW03F_REG_STATUS		0x00
#define S2MPW03F_REG_INTM		0x03
#define S2MPW03F_REG_RVBAT		0x04
#define S2MPW03F_REG_ROCV		0x06
#define S2MPW03F_REG_RSOC		0x08
#define S2MPW03F_REG_RTEMP2		0x0b
#define S2MPW03F_REG_RBATCAP		0x0c
#define S2MPW03F_REG_RZADJ2		0x0f
#define S2MPW03F_REG_IRQ_LVL2		0x15
#define S2MPW03F_REG_CONFIG		0x16
#define S2MPW03F_REG_CONFIG2		0x17
#define S2MPW03F_REG_CLK_WA		0x18	/* undocumented, vendor writes 0x24 */
#define S2MPW03F_REG_MONOUT_CFG		0x19
#define S2MPW03F_REG_CURR		0x1a
#define S2MPW03F_REG_VTL_SHIFT		0x25
#define S2MPW03F_REG_WCURR_SHIFT	0x28
#define S2MPW03F_REG_PARAM1		0x2e
#define S2MPW03F_REG_PARAM2		0xbc

#define INTM_FG_IF_EN			BIT(7)
#define CONFIG_DUMP_DONE		GENMASK(1, 0)
#define CONFIG_RESTART			GENMASK(5, 4)
#define CONFIG2_CHG_I2C_EN		BIT(2)
#define CONFIG2_CHG_I2C			BIT(3)
#define CONFIG2_PARAM_RESTORE		BIT(4)	/* bootloader restores the model */
#define CONFIG2_CLK			BIT(6)	/* vendor: "0x17[6] = 0" */
#define MONOUT_SEL			GENMASK(3, 0)
#define MONOUT_SEL_RCUR			5

/* TOP block registers used by the vendor FG clock workaround */
#define S2MPW03F_TOP_REG_CLK_SW		0x0d
#define S2MPW03F_TOP_REG_CLK		0x15

/* CHG block, to pause charging while the gauge restarts (vendor does) */
#define S2MPW03F_CHG_REG_CTRL1		0x0c
#define S2MPW03F_CHG_EN_CHG		BIT(7)

/* battery model, layout of the vendor "fuelgauge,battery_data" entries */
struct s2mpw03_fg_model {
	u8 table1[5];		/* 0x0b..0x0f */
	u8 table2[3];		/* 0x15, 0x19[7:4], 0x28[7:4] */
	u8 param1[88];		/* 0x2e.. */
	u8 param2[22];		/* 0xbc.. */
} __packed;

/* sec_battery capacity calculation type bits (sb_type.h) */
#define CAPACITY_TYPE_SCALE		BIT(1)
#define CAPACITY_TYPE_DYNAMIC_SCALE	BIT(2)
#define CAPACITY_TYPE_ATOMIC		BIT(3)
#define CAPACITY_TYPE_SKIP_ABNORMAL	BIT(4)

/* "fuelgauge,flag" */
#define FG_FLAG_STUCK_WA		BIT(2)

#define MAX_RAW_SOC			10000	/* 0.01 % units */
#define PROLONG_GOAL_CAPACITY_MAX	990	/* vendor g_capacity_max */
#define AVG_VAL_CNT			5

/* defaults when DT has nothing (TODO live-dt: values of the stock DTB) */
#define S2MPW03F_DEF_CAPACITY_MAX	990	/* GUESS */
#define S2MPW03F_DEF_CAPACITY_MARGIN	100	/* GUESS */
#define S2MPW03F_DEF_CAPACITY_MIN	0	/* GUESS */
#define S2MPW03F_DEF_CALC_TYPE		(CAPACITY_TYPE_DYNAMIC_SCALE | \
					 CAPACITY_TYPE_ATOMIC | \
					 CAPACITY_TYPE_SKIP_ABNORMAL)	/* GUESS */
#define S2MPW03F_DEF_DESIGN_UAH		247000	/* GUESS: SM-R861 247 mAh */
#define S2MPW03F_DEF_V_CHECK		20	/* vendor default */
#define S2MPW03F_DEF_FLAG		0x7	/* vendor default */

#define S2MPW03F_POLL_MS		30000	/* discharging */
#define S2MPW03F_POLL_CHG_MS		10000	/* charging / full */
#define S2MPW03F_FIRST_POLL_MS		2000
#define S2MPW03F_SOC_MIN_INTERVAL_MS	9000	/* atomic steps at most this often */
#define S2MPW03F_RAW_MAX_AGE_MS		5000	/* vendor: VBAT updates every ~4 s */
#define S2MPW03F_CHG_CURRENT_UA		5000	/* fallback "charging" threshold */

#define S2MPW03F_CHARGER_PSY		"s2mpw03-charger"

struct s2mpw03_fg_avg {
	unsigned int cnt;
	int val[AVG_VAL_CNT];
};

struct s2mpw03_fuelgauge {
	struct device *dev;
	struct regmap *fg;
	struct regmap *top;
	struct regmap *chg;
	struct power_supply *psy;
	struct delayed_work work;
	struct mutex lock;
	bool stopping;

	/* platform data */
	int pdata_capacity_max;
	int capacity_max_margin;
	int capacity_min;
	u32 calc_type;
	u32 design_uah;
	u32 v_check;
	u32 flag;
	const struct s2mpw03_fg_model *models;
	int num_models;

	/* measurements */
	bool raw_valid;
	unsigned long raw_time;
	int vbat_uv;
	int ocv_uv;
	int curr_ua;
	u16 vbat_raw;
	u16 stuck_prev;
	u32 stuck_cnt;
	struct s2mpw03_fg_avg vavg;
	struct s2mpw03_fg_avg iavg;

	/* SOC state, vendor naming */
	bool soc_valid;
	unsigned long soc_time;
	int rawsoc;		/* 0.01 % */
	int capacity_max;	/* 0.1 % */
	int capacity_old;	/* %, the reported capacity */
	int raw_capacity;	/* scaled, 0.1 % */
	bool initial_update_of_soc;
	bool sleep_initial_update_of_soc;
	bool capacity_max_conv;
	int g_capacity_max;
	int prev_raw_soc;
	bool is_charging;
	bool is_end_charge;
	int chg_status;		/* charger STATUS, < 0 if unknown */
	int status;		/* reported battery status */
};

static int s2mpw03_fg_write(struct s2mpw03_fuelgauge *fg, unsigned int reg,
			    unsigned int val)
{
	int ret = regmap_write(fg->fg, reg, val);

	if (ret)
		dev_err_ratelimited(fg->dev, "FG 0x%02x write failed: %d\n", reg, ret);
	return ret;
}

static int s2mpw03_fg_update_bits(struct s2mpw03_fuelgauge *fg, unsigned int reg,
				  unsigned int mask, unsigned int val)
{
	int ret = regmap_update_bits(fg->fg, reg, mask, val);

	if (ret)
		dev_err_ratelimited(fg->dev, "FG 0x%02x update failed: %d\n", reg, ret);
	return ret;
}

static int s2mpw03_fg_read(struct s2mpw03_fuelgauge *fg, unsigned int reg,
			   unsigned int *val)
{
	int ret = regmap_read(fg->fg, reg, val);

	if (ret)
		dev_err_ratelimited(fg->dev, "FG 0x%02x read failed: %d\n", reg, ret);
	return ret;
}

static int s2mpw03_fg_bulk_read(struct s2mpw03_fuelgauge *fg, unsigned int reg,
				u8 *buf, size_t len)
{
	int ret = regmap_bulk_read(fg->fg, reg, buf, len);

	if (ret)
		dev_err_ratelimited(fg->dev, "FG 0x%02x read (%zu) failed: %d\n",
				    reg, len, ret);
	return ret;
}

/* 16 bit little endian register pair */
static int s2mpw03_fg_read_word(struct s2mpw03_fuelgauge *fg, unsigned int reg,
				u16 *val)
{
	u8 buf[2];
	int ret;

	ret = s2mpw03_fg_bulk_read(fg, reg, buf, sizeof(buf));
	if (!ret)
		*val = buf[0] | (buf[1] << 8);
	return ret;
}

static void s2mpw03_fg_top_write(struct s2mpw03_fuelgauge *fg, unsigned int reg,
				 unsigned int val)
{
	int ret = regmap_write(fg->top, reg, val);

	if (ret)
		dev_err_ratelimited(fg->dev, "TOP 0x%02x write failed: %d\n", reg, ret);
}

/* vendor "FG Clock Switching W/A" (probe and voltage stuck) */
static void s2mpw03_fg_clock_wa(struct s2mpw03_fuelgauge *fg, bool boot)
{
	if (!fg->top)
		return;

	/* 0x17[6] = 0 */
	s2mpw03_fg_update_bits(fg, S2MPW03F_REG_CONFIG2, CONFIG2_CLK, 0);
	s2mpw03_fg_write(fg, S2MPW03F_REG_VTL_SHIFT, 0x78);
	s2mpw03_fg_top_write(fg, S2MPW03F_TOP_REG_CLK_SW, 0x40);
	usleep_range(2000, 3000);
	s2mpw03_fg_write(fg, S2MPW03F_REG_VTL_SHIFT, 0x70);
	s2mpw03_fg_top_write(fg, S2MPW03F_TOP_REG_CLK_SW, 0x00);

	if (boot) {
		s2mpw03_fg_write(fg, S2MPW03F_REG_CLK_WA, 0x24);
		s2mpw03_fg_top_write(fg, S2MPW03F_TOP_REG_CLK, 0x03);
	}
}

/* vendor s2mpw03_restart_gauging() */
static void s2mpw03_fg_restart(struct s2mpw03_fuelgauge *fg)
{
	unsigned int cfg = 0;

	s2mpw03_fg_update_bits(fg, S2MPW03F_REG_CONFIG2,
			       CONFIG2_CHG_I2C_EN | CONFIG2_CHG_I2C,
			       CONFIG2_CHG_I2C_EN | CONFIG2_CHG_I2C);
	s2mpw03_fg_update_bits(fg, S2MPW03F_REG_CONFIG,
			       CONFIG_DUMP_DONE | CONFIG_RESTART,
			       CONFIG_DUMP_DONE | CONFIG_RESTART);
	s2mpw03_fg_read(fg, S2MPW03F_REG_CONFIG, &cfg);
	dev_info(fg->dev, "gauge restarted, CONFIG 0x%02x\n", cfg);
	msleep(500);
	fg->initial_update_of_soc = true;
}

/* vendor s2mpw03_fg_update_bat_param() write sequence */
static void s2mpw03_fg_write_model(struct s2mpw03_fuelgauge *fg, int step)
{
	const struct s2mpw03_fg_model *m = &fg->models[step];
	unsigned int ctrl1 = 0;
	bool chg_paused = false;
	int i, ret = 0;

	/* vendor: charger off while the model is written and the gauge restarts */
	if (fg->chg && !regmap_read(fg->chg, S2MPW03F_CHG_REG_CTRL1, &ctrl1) &&
	    (ctrl1 & S2MPW03F_CHG_EN_CHG))
		chg_paused = !regmap_update_bits(fg->chg, S2MPW03F_CHG_REG_CTRL1,
						 S2MPW03F_CHG_EN_CHG, 0);

	/* set 0x17[4]: the bootloader restores the model if we stop half way */
	ret = s2mpw03_fg_update_bits(fg, S2MPW03F_REG_CONFIG2, CONFIG2_PARAM_RESTORE,
				     CONFIG2_PARAM_RESTORE);
	for (i = 0; !ret && i < ARRAY_SIZE(m->table1); i++)
		ret = s2mpw03_fg_write(fg, S2MPW03F_REG_RTEMP2 + i, m->table1[i]);
	if (!ret)
		ret = s2mpw03_fg_write(fg, S2MPW03F_REG_IRQ_LVL2, m->table2[0]);
	if (!ret)
		ret = s2mpw03_fg_update_bits(fg, S2MPW03F_REG_MONOUT_CFG, 0xf0,
					     m->table2[1]);
	if (!ret)
		ret = s2mpw03_fg_update_bits(fg, S2MPW03F_REG_WCURR_SHIFT, 0xf0,
					     m->table2[2]);
	for (i = 0; !ret && i < ARRAY_SIZE(m->param1); i++)
		ret = s2mpw03_fg_write(fg, S2MPW03F_REG_PARAM1 + i, m->param1[i]);
	for (i = 0; !ret && i < ARRAY_SIZE(m->param2); i++)
		ret = s2mpw03_fg_write(fg, S2MPW03F_REG_PARAM2 + i, m->param2[i]);

	if (ret) {
		dev_err(fg->dev, "model write failed (%d), left for the bootloader\n", ret);
	} else {
		s2mpw03_fg_update_bits(fg, S2MPW03F_REG_CONFIG2, CONFIG2_PARAM_RESTORE, 0);
		s2mpw03_fg_restart(fg);
	}

	if (chg_paused)
		regmap_update_bits(fg->chg, S2MPW03F_CHG_REG_CTRL1,
				   S2MPW03F_CHG_EN_CHG, S2MPW03F_CHG_EN_CHG);
}

/*
 * Only with DT model data: vendor s2mpw03_fuelgauge_get_age_step() and the
 * comparison of s2mpw03_fg_update_bat_param(). Rewrite only when the gauge
 * matches no age step at all or a model write was interrupted.
 */
static void s2mpw03_fg_check_model(struct s2mpw03_fuelgauge *fg)
{
	const struct s2mpw03_fg_model *m;
	unsigned int cfg2, rzadj2, lvl2;
	u8 cap[2], p[3];
	int i, step = -1;

	if (s2mpw03_fg_bulk_read(fg, S2MPW03F_REG_RBATCAP, cap, sizeof(cap)) ||
	    s2mpw03_fg_read(fg, S2MPW03F_REG_CONFIG2, &cfg2))
		return;

	for (i = 0; i < fg->num_models; i++) {
		if (fg->models[i].table1[1] == cap[0] &&
		    fg->models[i].table1[2] == cap[1]) {
			step = i;
			break;
		}
	}

	if (step >= 0 && !(cfg2 & CONFIG2_PARAM_RESTORE)) {
		m = &fg->models[step];
		if (s2mpw03_fg_bulk_read(fg, S2MPW03F_REG_PARAM1, p, sizeof(p)) ||
		    s2mpw03_fg_read(fg, S2MPW03F_REG_RZADJ2, &rzadj2) ||
		    s2mpw03_fg_read(fg, S2MPW03F_REG_IRQ_LVL2, &lvl2))
			return;
		if (!memcmp(p, m->param1, sizeof(p)) && rzadj2 == m->table1[4] &&
		    lvl2 == m->table2[0]) {
			dev_info(fg->dev, "battery model matches DT age step %d\n", step);
			return;
		}
	}

	if (step < 0)
		step = 0;
	dev_warn(fg->dev, "gauge model differs from DT (RBATCAP %02x%02x, CONFIG2 0x%02x): writing age step %d\n",
		 cap[1], cap[0], cfg2, step);
	s2mpw03_fg_write_model(fg, step);
}

/* VBAT, OCV and current; lock held */
static int s2mpw03_fg_read_raw(struct s2mpw03_fuelgauge *fg)
{
	u16 vbat, ocv, cur;
	int ret;

	ret = s2mpw03_fg_read_word(fg, S2MPW03F_REG_RVBAT, &vbat);
	if (!ret)
		ret = s2mpw03_fg_read_word(fg, S2MPW03F_REG_ROCV, &ocv);
	if (ret)
		return ret;

	/* the upper nibble belongs to the battery model: keep it */
	ret = s2mpw03_fg_update_bits(fg, S2MPW03F_REG_MONOUT_CFG, MONOUT_SEL,
				     MONOUT_SEL_RCUR);
	if (!ret)
		ret = s2mpw03_fg_read_word(fg, S2MPW03F_REG_CURR, &cur);
	if (ret)
		return ret;

	/* mV = raw * 1000 >> 13 */
	fg->vbat_uv = vbat * 15625 / 128;
	fg->ocv_uv = ocv * 15625 / 128;
	/*
	 * mA = raw * 1000 >> 12, register negative while charging (vendor
	 * s2mpw03_get_current()); report positive = charging per the ABI.
	 */
	fg->curr_ua = -(int)(s16)cur * 15625 / 64;
	fg->vbat_raw = vbat;
	fg->raw_time = jiffies;
	fg->raw_valid = true;

	return 0;
}

/* raw SOC in 0.01 %, read until two reads agree (vendor) */
static int s2mpw03_fg_read_rsoc(struct s2mpw03_fuelgauge *fg, int *rsoc)
{
	u16 a = 0, b;
	int i, ret;

	for (i = 0; i < 5; i++) {
		ret = s2mpw03_fg_read_word(fg, S2MPW03F_REG_RSOC, &a);
		if (!ret)
			ret = s2mpw03_fg_read_word(fg, S2MPW03F_REG_RSOC, &b);
		if (ret)
			return ret;
		if (a == b)
			break;
	}

	*rsoc = (s16)a * 10000 / 4096;
	return 0;
}

static void s2mpw03_fg_refresh_raw(struct s2mpw03_fuelgauge *fg)
{
	if (fg->raw_valid &&
	    time_before(jiffies, fg->raw_time + msecs_to_jiffies(S2MPW03F_RAW_MAX_AGE_MS)))
		return;
	s2mpw03_fg_read_raw(fg);
}

static void s2mpw03_fg_avg_add(struct s2mpw03_fg_avg *avg, int val)
{
	avg->val[avg->cnt % AVG_VAL_CNT] = val;
	avg->cnt++;
}

static int s2mpw03_fg_avg_get(const struct s2mpw03_fg_avg *avg)
{
	unsigned int i, n = min_t(unsigned int, avg->cnt, AVG_VAL_CNT);
	s64 sum = 0;

	for (i = 0; i < n; i++)
		sum += avg->val[i];
	return n ? div_s64(sum, n) : 0;
}

/* vendor s2mpw03_check_stuck_wa(), counted per poll */
static void s2mpw03_fg_check_stuck(struct s2mpw03_fuelgauge *fg)
{
	if (!(fg->flag & FG_FLAG_STUCK_WA) || !fg->v_check)
		return;

	if (fg->vbat_raw == fg->stuck_prev) {
		if (++fg->stuck_cnt >= fg->v_check) {
			fg->stuck_cnt = 0;
			dev_warn(fg->dev, "VBAT stuck at 0x%04x, FG clock switching W/A\n",
				 fg->vbat_raw);
			s2mpw03_fg_clock_wa(fg, false);
		}
	} else {
		fg->stuck_cnt = 0;
	}
	fg->stuck_prev = fg->vbat_raw;
}

/* --- capacity, ported from the vendor FG driver (UI_SOC_PROLONGING) --- */

static int s2mpw03_fg_check_capacity_max(struct s2mpw03_fuelgauge *fg,
					 int capacity_max)
{
	int new_capacity_max = capacity_max;

	if (new_capacity_max < fg->pdata_capacity_max - fg->capacity_max_margin - 10) {
		new_capacity_max = fg->pdata_capacity_max - fg->capacity_max_margin;
		dev_info(fg->dev, "set capacity max (%d --> %d)\n",
			 capacity_max, new_capacity_max);
	}

	return min(new_capacity_max, MAX_RAW_SOC / 10);
}

/* raw_soc in 0.1 %, capacity in % */
static void s2mpw03_fg_calculate_dynamic_scale(struct s2mpw03_fuelgauge *fg,
					       int raw_soc, int capacity,
					       bool scale_by_full)
{
	int min_cap = fg->pdata_capacity_max - fg->capacity_max_margin;

	if (capacity > 100 || capacity * 10 < min_cap) {
		dev_dbg(fg->dev, "dynamic scale: invalid capacity %d\n", capacity);
		return;
	}

	if (capacity < 100)
		fg->capacity_max_conv = false;	/* force full sequence */

	if (!fg->is_end_charge && scale_by_full)
		capacity = 100;

	if (raw_soc < min_cap || fg->capacity_max_conv) {
		dev_dbg(fg->dev, "dynamic scale skipped: raw %d min %d conv %d\n",
			raw_soc, min_cap, fg->capacity_max_conv);
		return;
	}

	fg->capacity_max = raw_soc * 100 / (capacity + 1);
	fg->capacity_old = capacity;
	fg->capacity_max = s2mpw03_fg_check_capacity_max(fg, fg->capacity_max);

	dev_info(fg->dev, "capacity_max %d (raw %d, capacity %d, end_charge %d)\n",
		 fg->capacity_max, raw_soc, capacity, fg->is_end_charge);

	if (capacity == 100 && !fg->capacity_max_conv && scale_by_full) {
		fg->capacity_max_conv = true;
		fg->g_capacity_max = PROLONG_GOAL_CAPACITY_MAX;
	}
}

static void s2mpw03_fg_adjust_capacity_max(struct s2mpw03_fuelgauge *fg,
					   int curr_raw_soc)
{
	if (fg->is_charging && fg->capacity_max_conv) {
		int diff = curr_raw_soc - fg->prev_raw_soc;

		if (diff >= 1 && fg->capacity_max < fg->g_capacity_max) {
			fg->capacity_max++;
		} else if (fg->capacity_max >= fg->g_capacity_max ||
			   curr_raw_soc == 1000) {
			fg->g_capacity_max = 0;
			fg->capacity_max_conv = false;
		}
	}
	fg->prev_raw_soc = curr_raw_soc;
}

static int s2mpw03_fg_scaled(struct s2mpw03_fuelgauge *fg, int raw_soc)
{
	if (raw_soc < fg->capacity_min)
		return 0;
	return (raw_soc - fg->capacity_min) * 1000 /
	       max(fg->capacity_max - fg->capacity_min, 1);
}

/* vendor POWER_SUPPLY_PROP_CAPACITY get path; result in capacity_old */
static void s2mpw03_fg_calc_capacity(struct s2mpw03_fuelgauge *fg, int raw_soc)
{
	int val = raw_soc;

	if (fg->calc_type & (CAPACITY_TYPE_SCALE | CAPACITY_TYPE_DYNAMIC_SCALE)) {
		s2mpw03_fg_adjust_capacity_max(fg, raw_soc);
		val = s2mpw03_fg_scaled(fg, raw_soc);
		if (val > 1010) {
			dev_info(fg->dev, "scaled capacity %d\n", val);
			s2mpw03_fg_calculate_dynamic_scale(fg, raw_soc, 100, false);
		}
	}

	val = clamp(val, 0, 1000);
	fg->raw_capacity = val;
	val /= 10;

	/* UI SOC reached 100 % from 99 %, no need to adjust now */
	if (val == 100 && fg->capacity_old < 100 && fg->capacity_max_conv)
		fg->capacity_max_conv = false;

	if (fg->initial_update_of_soc) {
		fg->initial_update_of_soc = false;
		goto out;
	}

	if (fg->sleep_initial_update_of_soc && fg->capacity_old >= val) {
		fg->sleep_initial_update_of_soc = false;
		goto out;
	}

	if (fg->calc_type & CAPACITY_TYPE_ATOMIC) {
		if (fg->capacity_old < val)
			val = fg->capacity_old + 1;
		else if (fg->capacity_old > val)
			val = fg->capacity_old - 1;
	}

	/* keep SOC stable in abnormal status */
	if ((fg->calc_type & CAPACITY_TYPE_SKIP_ABNORMAL) &&
	    !fg->is_charging && fg->capacity_old < val)
		val = fg->capacity_old;
out:
	fg->capacity_old = val;
}

static bool s2mpw03_fg_chg_active(int chg_status)
{
	return chg_status == POWER_SUPPLY_STATUS_CHARGING ||
	       chg_status == POWER_SUPPLY_STATUS_FULL ||
	       chg_status == POWER_SUPPLY_STATUS_NOT_CHARGING;
}

static int s2mpw03_fg_battery_status(struct s2mpw03_fuelgauge *fg, int chg_status)
{
	bool full = fg->soc_valid && fg->capacity_old >= 100;

	switch (chg_status) {
	case POWER_SUPPLY_STATUS_FULL:
		return POWER_SUPPLY_STATUS_FULL;
	case POWER_SUPPLY_STATUS_CHARGING:
		return full ? POWER_SUPPLY_STATUS_FULL : POWER_SUPPLY_STATUS_CHARGING;
	case POWER_SUPPLY_STATUS_NOT_CHARGING:
		return full ? POWER_SUPPLY_STATUS_FULL : POWER_SUPPLY_STATUS_NOT_CHARGING;
	case POWER_SUPPLY_STATUS_DISCHARGING:
		return POWER_SUPPLY_STATUS_DISCHARGING;
	default:
		/* no charger supply: current sign, positive = charging */
		if (fg->raw_valid && fg->curr_ua > S2MPW03F_CHG_CURRENT_UA)
			return full ? POWER_SUPPLY_STATUS_FULL : POWER_SUPPLY_STATUS_CHARGING;
		return POWER_SUPPLY_STATUS_DISCHARGING;
	}
}

/* charger STATUS (hardware state, also on the wireless pad), < 0 if none */
static int s2mpw03_fg_charger_status(void)
{
	union power_supply_propval val = {};
	struct power_supply *psy;
	int ret;

	psy = power_supply_get_by_name(S2MPW03F_CHARGER_PSY);
	if (!psy)
		return -ENODEV;
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_STATUS, &val);
	power_supply_put(psy);
	if (ret)
		return ret;
	if (val.intval == POWER_SUPPLY_STATUS_UNKNOWN)
		return -ENODATA;
	return val.intval;
}

/* one poll; lock held. Returns true if capacity or status changed. */
static bool s2mpw03_fg_poll(struct s2mpw03_fuelgauge *fg, int chg_status)
{
	int old_cap = fg->capacity_old, old_status = fg->status;
	int prev_chg = fg->chg_status;
	bool old_valid = fg->soc_valid, event = false;
	int rsoc, raw_soc;

	if (!s2mpw03_fg_read_raw(fg)) {
		s2mpw03_fg_check_stuck(fg);
		s2mpw03_fg_avg_add(&fg->vavg, fg->vbat_uv);
		s2mpw03_fg_avg_add(&fg->iavg, fg->curr_ua);
	}

	fg->chg_status = chg_status;
	if (chg_status >= 0)
		fg->is_charging = chg_status == POWER_SUPPLY_STATUS_CHARGING ||
				  chg_status == POWER_SUPPLY_STATUS_FULL;
	else
		fg->is_charging = fg->raw_valid &&
				  fg->curr_ua > S2MPW03F_CHG_CURRENT_UA;

	if (!s2mpw03_fg_read_rsoc(fg, &rsoc)) {
		fg->rawsoc = rsoc;
		raw_soc = min(rsoc, MAX_RAW_SOC) / 10;

		if (fg->soc_valid && chg_status >= 0 &&
		    (fg->calc_type & CAPACITY_TYPE_DYNAMIC_SCALE)) {
			/* sec_battery full charge: CHARGE_FULL(capacity) */
			if (chg_status == POWER_SUPPLY_STATUS_FULL &&
			    prev_chg != POWER_SUPPLY_STATUS_FULL) {
				s2mpw03_fg_calculate_dynamic_scale(fg, raw_soc,
								   fg->capacity_old, true);
				event = true;
			}
			/* sec_bat_set_charging_status(DISCHARGING) after full */
			if (chg_status == POWER_SUPPLY_STATUS_DISCHARGING &&
			    s2mpw03_fg_chg_active(prev_chg) &&
			    (fg->status == POWER_SUPPLY_STATUS_FULL ||
			     fg->capacity_old == 100)) {
				s2mpw03_fg_calculate_dynamic_scale(fg, raw_soc,
								   fg->capacity_old, true);
				event = true;
			}
		}

		if (!fg->soc_valid || event ||
		    time_after_eq(jiffies, fg->soc_time +
				  msecs_to_jiffies(S2MPW03F_SOC_MIN_INTERVAL_MS))) {
			s2mpw03_fg_calc_capacity(fg, raw_soc);
			fg->soc_time = jiffies;
			fg->soc_valid = true;
		}
	}

	fg->status = s2mpw03_fg_battery_status(fg, chg_status);
	fg->is_end_charge = fg->status == POWER_SUPPLY_STATUS_FULL;

	dev_dbg(fg->dev, "vbat %d ocv %d uV, curr %d uA, rsoc %d, cap_max %d, capacity %d, chg %d, status %d\n",
		fg->vbat_uv, fg->ocv_uv, fg->curr_ua, fg->rawsoc, fg->capacity_max,
		fg->capacity_old, chg_status, fg->status);

	return fg->status != old_status ||
	       (fg->soc_valid && (!old_valid || fg->capacity_old != old_cap));
}

static void s2mpw03_fg_kick(struct s2mpw03_fuelgauge *fg, unsigned int delay_ms)
{
	if (READ_ONCE(fg->stopping))
		return;
	mod_delayed_work(system_freezable_wq, &fg->work, msecs_to_jiffies(delay_ms));
}

static void s2mpw03_fg_work(struct work_struct *work)
{
	struct s2mpw03_fuelgauge *fg = container_of(to_delayed_work(work),
						    struct s2mpw03_fuelgauge, work);
	int chg_status = s2mpw03_fg_charger_status();	/* not under our lock */
	unsigned int next;
	bool changed;

	mutex_lock(&fg->lock);
	changed = s2mpw03_fg_poll(fg, chg_status);
	next = (fg->status == POWER_SUPPLY_STATUS_CHARGING ||
		fg->status == POWER_SUPPLY_STATUS_FULL) ?
		S2MPW03F_POLL_CHG_MS : S2MPW03F_POLL_MS;
	mutex_unlock(&fg->lock);

	if (changed)
		power_supply_changed(fg->psy);

	if (!READ_ONCE(fg->stopping))
		queue_delayed_work(system_freezable_wq, &fg->work,
				   msecs_to_jiffies(next));
}

static void s2mpw03_fg_external_power_changed(struct power_supply *psy)
{
	/* the charger changed state: re-evaluate the battery status now */
	s2mpw03_fg_kick(power_supply_get_drvdata(psy), 0);
}

static enum power_supply_property s2mpw03_fg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_AVG,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_SCOPE,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static int s2mpw03_fg_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct s2mpw03_fuelgauge *fg = power_supply_get_drvdata(psy);
	int ret = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		/* GUESS: the watch does not run without its battery */
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = POWER_SUPPLY_HEALTH_GOOD;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = fg->design_uah;
		return 0;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "S2MPW03";
		return 0;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Samsung";
		return 0;
	default:
		break;
	}

	mutex_lock(&fg->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = fg->status;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		if (fg->soc_valid)
			val->intval = fg->capacity_old;
		else
			ret = -ENODATA;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		s2mpw03_fg_refresh_raw(fg);
		if (!fg->raw_valid)
			ret = -ENODATA;
		else if (psp == POWER_SUPPLY_PROP_VOLTAGE_NOW)
			val->intval = fg->vbat_uv;
		else if (psp == POWER_SUPPLY_PROP_VOLTAGE_OCV)
			val->intval = fg->ocv_uv;
		else
			val->intval = fg->curr_ua;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_AVG:
		if (fg->vavg.cnt)
			val->intval = s2mpw03_fg_avg_get(&fg->vavg);
		else
			ret = -ENODATA;
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		if (fg->iavg.cnt)
			val->intval = s2mpw03_fg_avg_get(&fg->iavg);
		else
			ret = -ENODATA;
		break;
	default:
		ret = -EINVAL;
		break;
	}
	mutex_unlock(&fg->lock);

	return ret;
}

static const struct power_supply_desc s2mpw03_fg_desc = {
	.name			= "battery",
	.type			= POWER_SUPPLY_TYPE_BATTERY,
	.properties		= s2mpw03_fg_props,
	.num_properties		= ARRAY_SIZE(s2mpw03_fg_props),
	.get_property		= s2mpw03_fg_get_property,
	.external_power_changed	= s2mpw03_fg_external_power_changed,
};

static void s2mpw03_fg_parse_dt(struct s2mpw03_fuelgauge *fg)
{
	struct device *dev = fg->dev;
	u32 v;
	int n;

	fg->pdata_capacity_max = S2MPW03F_DEF_CAPACITY_MAX;
	fg->capacity_max_margin = S2MPW03F_DEF_CAPACITY_MARGIN;
	fg->capacity_min = S2MPW03F_DEF_CAPACITY_MIN;
	fg->calc_type = S2MPW03F_DEF_CALC_TYPE;
	fg->design_uah = S2MPW03F_DEF_DESIGN_UAH;
	fg->v_check = S2MPW03F_DEF_V_CHECK;
	fg->flag = S2MPW03F_DEF_FLAG;

	if (!device_property_read_u32(dev, "fuelgauge,capacity_max", &v) &&
	    v >= 500 && v <= 1000)
		fg->pdata_capacity_max = v;
	if (!device_property_read_u32(dev, "fuelgauge,capacity_min", &v) && v < 500)
		fg->capacity_min = v;
	if (!device_property_read_u32(dev, "fuelgauge,capacity_max_margin", &v) &&
	    v < fg->pdata_capacity_max - fg->capacity_min - 10)
		fg->capacity_max_margin = v;
	device_property_read_u32(dev, "fuelgauge,capacity_calculation_type",
				 &fg->calc_type);
	if (!device_property_read_u32(dev, "fuelgauge,capacity_full", &v) && v)
		fg->design_uah = v * 1000;
	if (!device_property_read_u32(dev, "charge-full-design-microamp-hours", &v) && v)
		fg->design_uah = v;
	device_property_read_u32(dev, "fuelgauge,voltage_check_count", &fg->v_check);
	device_property_read_u32(dev, "fuelgauge,flag", &fg->flag);

	n = device_property_count_u8(dev, "fuelgauge,battery_data");
	if (n > 0 && n % sizeof(struct s2mpw03_fg_model) == 0) {
		u8 *buf = devm_kmalloc(dev, n, GFP_KERNEL);

		if (buf && !device_property_read_u8_array(dev, "fuelgauge,battery_data",
							  buf, n)) {
			fg->models = (const struct s2mpw03_fg_model *)buf;
			fg->num_models = n / sizeof(struct s2mpw03_fg_model);
		}
	} else if (n > 0) {
		dev_warn(dev, "fuelgauge,battery_data: %d bytes is no multiple of %zu, ignored\n",
			 n, sizeof(struct s2mpw03_fg_model));
	}
}

static void s2mpw03_fg_stop(void *data)
{
	struct s2mpw03_fuelgauge *fg = data;

	WRITE_ONCE(fg->stopping, true);
	cancel_delayed_work_sync(&fg->work);
}

static int s2mpw03_fg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = {};
	struct s2mpw03_fuelgauge *fg;
	u8 regs[24];
	int ret, rsoc, raw_soc, chg_status;

	fg = devm_kzalloc(dev, sizeof(*fg), GFP_KERNEL);
	if (!fg)
		return -ENOMEM;

	fg->dev = dev;
	fg->fg = dev_get_regmap(dev->parent, S2MPW03_REGMAP_FG);
	if (!fg->fg)
		return dev_err_probe(dev, -ENODEV, "parent has no fg regmap\n");
	fg->top = dev_get_regmap(dev->parent, S2MPW03_REGMAP_TOP);
	fg->chg = dev_get_regmap(dev->parent, S2MPW03_REGMAP_CHG);

	ret = devm_mutex_init(dev, &fg->lock);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, fg);
	s2mpw03_fg_parse_dt(fg);

	fg->capacity_max = fg->pdata_capacity_max;
	fg->initial_update_of_soc = true;
	fg->chg_status = -ENODATA;
	fg->status = POWER_SUPPLY_STATUS_UNKNOWN;

	/* fuelgauge i2c write enable (vendor: "will be moved to bootloader") */
	s2mpw03_fg_update_bits(fg, S2MPW03F_REG_INTM, INTM_FG_IF_EN, INTM_FG_IF_EN);

	if (device_property_read_bool(dev, "samsung,skip-fg-clock-wa"))
		dev_info(dev, "FG clock W/A skipped by DT\n");
	else if (!fg->top)
		dev_warn(dev, "no top regmap, FG clock W/A skipped\n");
	else
		s2mpw03_fg_clock_wa(fg, true);

	if (fg->num_models)
		s2mpw03_fg_check_model(fg);

	/* register dump for the bench: STATUS .. CONFIG2 */
	if (!s2mpw03_fg_bulk_read(fg, 0x00, regs, 8) &&
	    !s2mpw03_fg_bulk_read(fg, 0x08, regs + 8, 8) &&
	    !s2mpw03_fg_bulk_read(fg, 0x10, regs + 16, 8))
		dev_info(dev, "regs 0x00-0x17: %*ph\n", (int)sizeof(regs), regs);

	chg_status = s2mpw03_fg_charger_status();

	mutex_lock(&fg->lock);
	/* vendor probe: rescale right away if the raw SOC is above capacity_max */
	if (!s2mpw03_fg_read_rsoc(fg, &rsoc)) {
		raw_soc = min(rsoc, MAX_RAW_SOC) / 10;
		if ((fg->calc_type & (CAPACITY_TYPE_SCALE | CAPACITY_TYPE_DYNAMIC_SCALE)) &&
		    raw_soc > fg->capacity_max)
			s2mpw03_fg_calculate_dynamic_scale(fg, raw_soc, 100, false);
	}
	s2mpw03_fg_poll(fg, chg_status);
	dev_info(dev, "vbat %d uV, ocv %d uV, current %d uA, raw soc %d.%02d %%, capacity %d %% (max %d), design %u uAh, %d DT models\n",
		 fg->vbat_uv, fg->ocv_uv, fg->curr_ua, fg->rawsoc / 100,
		 abs(fg->rawsoc % 100), fg->capacity_old, fg->capacity_max,
		 fg->design_uah, fg->num_models);
	mutex_unlock(&fg->lock);

	INIT_DELAYED_WORK(&fg->work, s2mpw03_fg_work);

	cfg.drv_data = fg;
	cfg.fwnode = dev_fwnode(dev);
	fg->psy = devm_power_supply_register(dev, &s2mpw03_fg_desc, &cfg);
	if (IS_ERR(fg->psy))
		return dev_err_probe(dev, PTR_ERR(fg->psy), "power supply register failed\n");

	/* runs before the supply is unregistered */
	ret = devm_add_action_or_reset(dev, s2mpw03_fg_stop, fg);
	if (ret)
		return ret;

	s2mpw03_fg_kick(fg, S2MPW03F_FIRST_POLL_MS);
	return 0;
}

static int s2mpw03_fg_suspend(struct device *dev)
{
	struct s2mpw03_fuelgauge *fg = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&fg->work);
	return 0;
}

static int s2mpw03_fg_resume(struct device *dev)
{
	struct s2mpw03_fuelgauge *fg = dev_get_drvdata(dev);

	/* vendor: let the capacity drop at once after a sleep on battery */
	mutex_lock(&fg->lock);
	fg->sleep_initial_update_of_soc = !fg->is_charging;
	fg->raw_valid = false;
	mutex_unlock(&fg->lock);

	s2mpw03_fg_kick(fg, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(s2mpw03_fg_pm_ops, s2mpw03_fg_suspend, s2mpw03_fg_resume);

static const struct platform_device_id s2mpw03_fg_id[] = {
	{ "s2mpw03-fuelgauge" },
	{ }
};
MODULE_DEVICE_TABLE(platform, s2mpw03_fg_id);

static const struct of_device_id s2mpw03_fg_of_match[] = {
	{ .compatible = "samsung,s2mpw03-fuelgauge" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpw03_fg_of_match);

static struct platform_driver s2mpw03_fg_driver = {
	.driver = {
		.name = "s2mpw03-fuelgauge",
		.of_match_table = s2mpw03_fg_of_match,
		.pm = pm_sleep_ptr(&s2mpw03_fg_pm_ops),
	},
	.probe = s2mpw03_fg_probe,
	.id_table = s2mpw03_fg_id,
};
module_platform_driver(s2mpw03_fg_driver);

MODULE_DESCRIPTION("Samsung S2MPW03 fuel gauge driver");
MODULE_AUTHOR("Samsung Electronics");
MODULE_LICENSE("GPL");
