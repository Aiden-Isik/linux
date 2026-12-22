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
 * bootloader loads the battery model. This driver reads, with one exception:
 * MONOUT_CFG 0x19 [3:0] selects what the monitor register 0x1a shows, and is
 * set to 5 (battery current) if it is not already. The s2mpw03-acpm module
 * refuses that by default (see its fg_monout parameter); without it there is
 * no battery current, everything else works.
 *
 * Not ported, all of it writes to the gauge: the "FG clock switching"
 * workaround at probe and when VBAT is stuck, the trim register save and
 * restore, the battery model, the fuel alert.
 *
 * Optional properties of the DT child node "samsung,s2mpw03-fuelgauge"
 * (vendor names; the defaults are the values of the stock lucky7 DTBO):
 *   fuelgauge,capacity_max                0.1 %, default 1000
 *   fuelgauge,capacity_max_margin         0.1 %, default 130
 *   fuelgauge,capacity_min                0.1 %, signed, default -8
 *   fuelgauge,capacity_calculation_type   default 31
 *   fuelgauge,capacity_full               mAh, default 240
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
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
#include <linux/workqueue.h>

#include "s2mpw03_conv.h"

/* FG block registers (vendor s2mpw03_fuelgauge.h) */
#define S2MPW03F_REG_INTM		0x03
#define S2MPW03F_REG_RVBAT		0x04
#define S2MPW03F_REG_ROCV		0x06
#define S2MPW03F_REG_RSOC		0x08
#define S2MPW03F_REG_RTEMP		0x0a
#define S2MPW03F_REG_CURR		0x1a

/* CHG block */
#define S2MPW03F_CHG_REG_STATUS2	0x09
#define S2MPW03F_CHG_DET_BAT		BIT(7)

/* sec_battery capacity calculation type bits (sb_type.h) */
#define CAPACITY_TYPE_SCALE		BIT(1)
#define CAPACITY_TYPE_DYNAMIC_SCALE	BIT(2)
#define CAPACITY_TYPE_ATOMIC		BIT(3)
#define CAPACITY_TYPE_SKIP_ABNORMAL	BIT(4)

#define MAX_RAW_SOC			10000	/* 0.01 % units */
#define PROLONG_GOAL_CAPACITY_MAX	990	/* vendor g_capacity_max */
#define AVG_VAL_CNT			5

/* stock lucky7 DTBO, node battery/fuelgauge of the S2MPW03 */
#define S2MPW03F_DEF_CAPACITY_MAX	1000
#define S2MPW03F_DEF_CAPACITY_MARGIN	130
#define S2MPW03F_DEF_CAPACITY_MIN	(-8)
#define S2MPW03F_DEF_CALC_TYPE		31
#define S2MPW03F_DEF_DESIGN_UAH		240000

#define S2MPW03F_POLL_MS		30000	/* discharging */
#define S2MPW03F_POLL_CHG_MS		10000	/* charging / full */
#define S2MPW03F_FIRST_POLL_MS		2000
#define S2MPW03F_SOC_MIN_INTERVAL_MS	9000	/* atomic steps at most this often */
#define S2MPW03F_RAW_MAX_AGE_MS		5000	/* vendor: VBAT updates every ~4 s */
#define S2MPW03F_MAX_ERRORS		3	/* then the last values are void */
#define S2MPW03F_CHG_CURRENT_UA		5000	/* fallback "charging" threshold */

#define S2MPW03F_CHARGER_PSY		"s2mpw03-charger"

struct s2mpw03_fg_avg {
	unsigned int cnt;
	int val[AVG_VAL_CNT];
};

struct s2mpw03_fuelgauge {
	struct device *dev;
	struct regmap *fg;
	struct regmap *chg;
	struct power_supply *psy;
	struct delayed_work work;
	struct mutex lock;

	/* platform data */
	int pdata_capacity_max;
	int capacity_max_margin;
	int capacity_min;
	u32 calc_type;
	u32 design_uah;

	/* measurements */
	bool raw_valid;
	unsigned long raw_time;
	unsigned int errors;	/* failed polls in a row */
	int vbat_uv;
	int ocv_uv;
	int temp_c;		/* of the gauge, not of the cell */
	bool present;
	bool curr_valid;
	bool curr_refused;	/* the core does not let us select the current */
	int curr_ua;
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

static int s2mpw03_fg_read(struct s2mpw03_fuelgauge *fg, unsigned int reg,
			   unsigned int *val)
{
	int ret = regmap_read(fg->fg, reg, val);

	if (ret && !fg->errors)	/* once, not on every poll */
		dev_err_ratelimited(fg->dev, "FG 0x%02x read failed: %d\n", reg, ret);
	return ret;
}

static int s2mpw03_fg_bulk_read(struct s2mpw03_fuelgauge *fg, unsigned int reg,
				u8 *buf, size_t len)
{
	int ret = regmap_bulk_read(fg->fg, reg, buf, len);

	if (ret && !fg->errors)	/* once, not on every poll */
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

/*
 * Battery current from the monitor register, if that shows the current.
 * Selecting it is this driver's only write.
 */
static int s2mpw03_fg_read_curr(struct s2mpw03_fuelgauge *fg)
{
	unsigned int cfg;
	u16 cur;
	int ret;

	fg->curr_valid = false;
	ret = s2mpw03_fg_read(fg, S2MPW03_FG_REG_MONOUT_CFG, &cfg);
	if (ret)
		return ret;

	if (FIELD_GET(S2MPW03_FG_MONOUT_SEL, cfg) != S2MPW03_FG_MONOUT_SEL_RCUR) {
		if (fg->curr_refused)
			return 0;
		/* the upper nibble belongs to the battery model: keep it */
		ret = regmap_update_bits(fg->fg, S2MPW03_FG_REG_MONOUT_CFG,
					 S2MPW03_FG_MONOUT_SEL,
					 S2MPW03_FG_MONOUT_SEL_RCUR);
		if (ret == -EPERM) {
			dev_info(fg->dev, "monitor shows input %lu, not the current: no current readings\n",
				 FIELD_GET(S2MPW03_FG_MONOUT_SEL, cfg));
			fg->curr_refused = true;
			return 0;
		}
		/* the register still holds the old quantity: next time */
		return ret;
	}

	ret = s2mpw03_fg_read_word(fg, S2MPW03F_REG_CURR, &cur);
	if (ret)
		return ret;
	fg->curr_ua = s2mpw03_curr_ua(cur);
	fg->curr_valid = true;
	return 0;
}

/* VBAT, OCV, temperature, battery detection and current; lock held */
static int s2mpw03_fg_read_raw(struct s2mpw03_fuelgauge *fg)
{
	unsigned int temp, sts2;
	u16 vbat, ocv;
	int ret;

	ret = s2mpw03_fg_read_word(fg, S2MPW03F_REG_RVBAT, &vbat);
	if (!ret)
		ret = s2mpw03_fg_read_word(fg, S2MPW03F_REG_ROCV, &ocv);
	if (!ret)
		ret = s2mpw03_fg_read(fg, S2MPW03F_REG_RTEMP, &temp);
	if (!ret)
		ret = regmap_read(fg->chg, S2MPW03F_CHG_REG_STATUS2, &sts2);
	if (!ret)
		ret = s2mpw03_fg_read_curr(fg);
	if (ret) {
		if (++fg->errors >= S2MPW03F_MAX_ERRORS) {
			fg->raw_valid = false;
			fg->curr_valid = false;
			fg->soc_valid = false;
			fg->vavg.cnt = 0;
			fg->iavg.cnt = 0;
		}
		return ret;
	}

	fg->errors = 0;
	fg->vbat_uv = s2mpw03_volt_uv(vbat);
	fg->ocv_uv = s2mpw03_volt_uv(ocv);
	fg->temp_c = s2mpw03_temp_c(temp);
	fg->present = sts2 & S2MPW03F_CHG_DET_BAT;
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

	*rsoc = s2mpw03_rsoc(a);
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
		if (!fg->curr_valid)
			return POWER_SUPPLY_STATUS_UNKNOWN;
		if (fg->curr_ua > S2MPW03F_CHG_CURRENT_UA)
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
		s2mpw03_fg_avg_add(&fg->vavg, fg->vbat_uv);
		if (fg->curr_valid)
			s2mpw03_fg_avg_add(&fg->iavg, fg->curr_ua);
	}

	fg->chg_status = chg_status;
	if (chg_status >= 0)
		fg->is_charging = chg_status == POWER_SUPPLY_STATUS_CHARGING ||
				  chg_status == POWER_SUPPLY_STATUS_FULL;
	else
		fg->is_charging = fg->curr_valid &&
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

	return fg->status != old_status || fg->soc_valid != old_valid ||
	       (fg->soc_valid && fg->capacity_old != old_cap);
}

static void s2mpw03_fg_kick(struct s2mpw03_fuelgauge *fg, unsigned int delay_ms)
{
	/* does nothing once s2mpw03_fg_stop() has disabled the work */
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

	queue_delayed_work(system_freezable_wq, &fg->work, msecs_to_jiffies(next));
}

static void s2mpw03_fg_external_power_changed(struct power_supply *psy)
{
	/* the charger changed state: re-evaluate the battery status now */
	s2mpw03_fg_kick(power_supply_get_drvdata(psy), 0);
}

static const enum power_supply_property s2mpw03_fg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_AVG,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_TEMP_AMBIENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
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
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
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
	case POWER_SUPPLY_PROP_TEMP_AMBIENT:
	case POWER_SUPPLY_PROP_PRESENT:
		s2mpw03_fg_refresh_raw(fg);
		if (!fg->raw_valid)
			ret = -ENODATA;
		else if (psp == POWER_SUPPLY_PROP_TEMP_AMBIENT)
			val->intval = fg->temp_c * 10;
		else if (psp == POWER_SUPPLY_PROP_PRESENT)
			val->intval = fg->present;
		else if (psp == POWER_SUPPLY_PROP_VOLTAGE_NOW)
			val->intval = fg->vbat_uv;
		else if (psp == POWER_SUPPLY_PROP_VOLTAGE_OCV)
			val->intval = fg->ocv_uv;
		else if (!fg->curr_valid)
			ret = -ENODATA;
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

	fg->pdata_capacity_max = S2MPW03F_DEF_CAPACITY_MAX;
	fg->capacity_max_margin = S2MPW03F_DEF_CAPACITY_MARGIN;
	fg->capacity_min = S2MPW03F_DEF_CAPACITY_MIN;
	fg->calc_type = S2MPW03F_DEF_CALC_TYPE;
	fg->design_uah = S2MPW03F_DEF_DESIGN_UAH;

	if (!device_property_read_u32(dev, "fuelgauge,capacity_max", &v) &&
	    v >= 500 && v <= 1000)
		fg->pdata_capacity_max = v;
	/* a negative number in the stock device tree */
	if (!device_property_read_u32(dev, "fuelgauge,capacity_min", &v) &&
	    (s32)v > -100 && (s32)v < 100)
		fg->capacity_min = (s32)v;
	if (!device_property_read_u32(dev, "fuelgauge,capacity_max_margin", &v) &&
	    v <= 300)
		fg->capacity_max_margin = v;
	device_property_read_u32(dev, "fuelgauge,capacity_calculation_type",
				 &fg->calc_type);
	if (!device_property_read_u32(dev, "fuelgauge,capacity_full", &v) &&
	    v && v <= 1000)
		fg->design_uah = v * 1000;
}

static void s2mpw03_fg_stop(void *data)
{
	struct s2mpw03_fuelgauge *fg = data;

	disable_delayed_work_sync(&fg->work);
}

static int s2mpw03_fg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = {};
	struct s2mpw03_fuelgauge *fg;
	u8 regs[16];
	int ret, rsoc, raw_soc, chg_status;

	fg = devm_kzalloc(dev, sizeof(*fg), GFP_KERNEL);
	if (!fg)
		return -ENOMEM;

	fg->dev = dev;
	fg->fg = dev_get_regmap(dev->parent, S2MPW03_REGMAP_FG);
	fg->chg = dev_get_regmap(dev->parent, S2MPW03_REGMAP_CHG);
	if (!fg->fg || !fg->chg)
		return dev_err_probe(dev, -ENODEV, "parent has no regmap\n");

	ret = devm_mutex_init(dev, &fg->lock);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, fg);
	s2mpw03_fg_parse_dt(fg);

	fg->capacity_max = fg->pdata_capacity_max;
	fg->initial_update_of_soc = true;
	fg->chg_status = -ENODATA;
	fg->status = POWER_SUPPLY_STATUS_UNKNOWN;

	/*
	 * Log what the bootloader left: INTM .. CONFIG2 and CLK_WA .. CURR.
	 * INT 0x02 is cleared by reading, so leave it alone.
	 */
	ret = s2mpw03_fg_bulk_read(fg, S2MPW03F_REG_INTM, regs, 5);
	if (ret)
		return dev_err_probe(dev, ret, "gauge registers unreadable\n");
	dev_info(dev, "regs 03: %*ph\n", 5, regs);
	if (!s2mpw03_fg_bulk_read(fg, 0x08, regs, 8) &&
	    !s2mpw03_fg_bulk_read(fg, 0x10, regs + 8, 8))
		dev_info(dev, "regs 08: %*ph\n", 16, regs);
	if (!s2mpw03_fg_bulk_read(fg, 0x18, regs, 4) &&
	    !s2mpw03_fg_bulk_read(fg, 0x25, regs + 4, 7))
		dev_info(dev, "regs 18: %*ph, 25: %*ph\n", 4, regs, 7, regs + 4);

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
	dev_info(dev, "vbat %d uV, ocv %d uV, current %d uA (%svalid), %d C, raw soc %d.%02d %%, capacity %d %% (max %d), design %u uAh\n",
		 fg->vbat_uv, fg->ocv_uv, fg->curr_ua, fg->curr_valid ? "" : "not ",
		 fg->temp_c, fg->rawsoc / 100, abs(fg->rawsoc % 100),
		 fg->capacity_old, fg->capacity_max, fg->design_uah);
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

static const struct of_device_id s2mpw03_fg_of_match[] = {
	{ .compatible = "samsung,s2mpw03-fuelgauge" },
	{ }
};
/* Bring-up: no MODULE_DEVICE_TABLE() on purpose, load by hand only */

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
