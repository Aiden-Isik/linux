// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Samsung S2MPW03 PMIC charger driver.
 *
 * Register layout from Samsung's 5.15 vendor kernel of the Galaxy Watch FE
 * (SM-R861, "lucky7"): drivers/battery/charger/s2mpw03/s2mpw03_charger.[ch].
 * The Samsung battery framework (sec_battery, sb_vote) is not ported.
 *
 * Copyright (C) 2015 Samsung Electronics
 * Developed by Nguyen Tien Dat <tiendat.nt@samsung.com>
 *
 * The bootloader leaves the charger running with its own settings. This
 * driver has two modes, chosen when the module is loaded:
 *
 * manage=0 (default): monitor. Reads the status registers, writes nothing.
 *
 * manage=1: supervise the charging the bootloader set up. Writes, all in the
 * CHG block, all read back:
 *   CTRL2 0x0d [5:0]              float voltage, only to lower it to the cap
 *   CTRL3 0x0e bit1, CTRL8 0x13 [6:4], CTRL4 0x0f [3:1]
 *                                 charge current, only to lower it to the cap
 *   CTRL1 0x0c bit7               EN_CHG
 * EN_CHG is switched off
 *   - when a status register, the battery voltage or the battery temperature
 *     cannot be read or makes no sense, or no battery is detected,
 *   - below 15 degrees Celsius, or above temp_pause (default 43.5) until it
 *     is down to temp_resume (default 42.5),
 *   - after 10 minutes, if there is no temperature sensor, its driver is not
 *     loaded or its value has never changed: latched until the charger input
 *     goes away,
 *   - when the charger's or the software's safety timer expired, or a
 *     register did not take the value written: latched until the charger
 *     input goes away,
 *   - after 8 minutes of top-off at full voltage (stock second full stage);
 *     on again when the battery fell 100 mV below the float voltage,
 *   - on request, "inhibit-charge" in charge_behaviour, until "auto" or until
 *     the charger input goes away.
 *
 * The temperature comes from the thermistor at the cell, IIO channel
 * "battery-temp". The gauge has a temperature register too, but on the watch it
 * always reads 25 degrees, and the stock kernel does not use it either.
 *
 * EN_CHG is switched on only to end one of these pauses. A charger the
 * bootloader left disabled stays disabled, unless enable=1. When the driver
 * goes (module removal, restart, power off) in a pause, it checks all of this
 * once more and switches EN_CHG on again unless there is a fault. After a crash
 * in a pause it stays off, and only enable=1 brings it back for sure.
 *
 * Never written: watchdog, top-off timer, manual reset, input voltage
 * regulation, top-off current, IN2BAT, ship mode, OTP and trim registers.
 *
 * charge_behaviour is readable only while the driver is able to stop charging.
 * It writes EN_CHG once when it is loaded, with the value it has, to find out.
 *
 * With read_only=1 in the s2mpw03-acpm module, manage=1 is a dry run: the
 * core logs and refuses the writes. With chg_switch=1 there, EN_CHG alone can
 * be written. Voltage and current then stay as the bootloader left them, and
 * charging stops if they are above the highest values of the stock device tree.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/device.h>
#include <linux/iio/consumer.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/mfd/s2mpw03.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#include "s2mpw03_conv.h"

static bool manage;
module_param(manage, bool, 0444);
MODULE_PARM_DESC(manage, "Supervise charging: enforce the caps, stop on doubt (default: 0, only monitor)");

static bool enable;
module_param(enable, bool, 0444);
MODULE_PARM_DESC(enable, "With manage=1, also enable charging if the bootloader left it off (default: 0)");

/* In 1/10 degrees. The highest pause limit stays 1 degree below 45. */
#define S2MPW03C_PAUSE_MAX		440
#define S2MPW03C_RESUME_MIN		200
#define S2MPW03C_PAUSE_DIFF_MIN		10
#define S2MPW03C_PAUSE_DEFAULT		435
#define S2MPW03C_RESUME_DEFAULT		425

static int temp_pause = S2MPW03C_PAUSE_DEFAULT;
static int temp_resume = S2MPW03C_RESUME_DEFAULT;
static bool temp_limits_set;	/* checked at probe, from then on at every write */

static bool s2mpw03c_temp_limits_ok(int pause, int resume)
{
	return pause <= S2MPW03C_PAUSE_MAX && resume >= S2MPW03C_RESUME_MIN &&
	       resume <= pause - S2MPW03C_PAUSE_DIFF_MIN;
}

/*
 * Both limits have to fit together. When the module is loaded they come one
 * after the other, so probe looks at them. Called with the parameter lock.
 */
static int s2mpw03c_set_temp_limit(const char *val, const struct kernel_param *kp)
{
	int ret, new;

	ret = kstrtoint(val, 0, &new);
	if (ret)
		return ret;
	if (temp_limits_set &&
	    !(kp->arg == &temp_pause ? s2mpw03c_temp_limits_ok(new, temp_resume) :
				       s2mpw03c_temp_limits_ok(temp_pause, new)))
		return -EINVAL;
	WRITE_ONCE(*(int *)kp->arg, new);
	return 0;
}

static const struct kernel_param_ops s2mpw03c_temp_limit_ops = {
	.set = s2mpw03c_set_temp_limit,
	.get = param_get_int,
};

module_param_cb(temp_pause, &s2mpw03c_temp_limit_ops, &temp_pause, 0644);
__MODULE_PARM_TYPE(temp_pause, "int");
MODULE_PARM_DESC(temp_pause, "With manage=1, stop charging above this battery temperature in 0.1 C (default: 435, at most 440)");
module_param_cb(temp_resume, &s2mpw03c_temp_limit_ops, &temp_resume, 0644);
__MODULE_PARM_TYPE(temp_resume, "int");
MODULE_PARM_DESC(temp_resume, "... and go on at this one (default: 425, 200 up to 10 below temp_pause)");

/* CHG block registers */
#define S2MPW03C_REG_STATUS1		0x08
#define S2MPW03C_REG_STATUS2		0x09
#define S2MPW03C_REG_STATUS3		0x0a
#define S2MPW03C_REG_STATUS4		0x0b
#define S2MPW03C_REG_CTRL1		S2MPW03_CHG_REG_CTRL1
#define S2MPW03C_REG_CTRL2		0x0d
#define S2MPW03C_REG_CTRL3		0x0e
#define S2MPW03C_REG_CTRL4		0x0f
#define S2MPW03C_REG_CTRL5		0x10
#define S2MPW03C_REG_CTRL8		0x13
#define S2MPW03C_REG_CTRL12		0x17

/* snapshot of STATUS1 .. CTRL12, read with two 8 byte bulk reads */
#define S2MPW03C_SNAP_FIRST		S2MPW03C_REG_STATUS1
#define S2MPW03C_SNAP_LEN		(S2MPW03C_REG_CTRL12 - S2MPW03C_SNAP_FIRST + 1)
#define S2MPW03C_BULK_MAX		8
#define SNAP(s, reg)			((s)[(reg) - S2MPW03C_SNAP_FIRST])

#define STATUS1_CHG_DONE		BIT(1)
#define STATUS1_TOP_OFF			BIT(2)
#define STATUS1_PRE_CHG			BIT(3)
#define STATUS1_CIN2BAT			BIT(5)
#define STATUS1_CHGVINOVP		BIT(6)
#define STATUS1_ACOK			BIT(7)
#define STATUS2_TMROUT			BIT(2)
#define STATUS2_DET_BAT			BIT(7)
#define STATUS3_CV_OK			BIT(6)
#define CTRL1_EN_CHG			S2MPW03_CHG_CTRL1_EN_CHG

/* FG block register read for the supervision */
#define S2MPW03C_FG_REG_RVBAT		0x04

/*
 * Caps. The stock device tree has a float voltage of 4420 mV for a new cell
 * and lowers it in steps to 4310 mV after 1000 cycles. The number of cycles
 * is not known here, so use the lowest one. 130 mA is the stock default
 * charging current (default_charging_current).
 */
#define S2MPW03C_CV_CAP_DEFAULT_UV	4310000
#define S2MPW03C_CC_CAP_DEFAULT_UA	130000
/* highest values of the stock device tree: DT caps above are refused */
#define S2MPW03C_CV_CAP_MAX_UV		4420000
#define S2MPW03C_CC_CAP_MAX_UA		240000

/*
 * In 1/1000 degrees. Stock normal range is 15 .. 42 degrees; for the upper end
 * see temp_pause. No battery changes by more than STEP_MAX within one poll.
 */
#define S2MPW03C_TEMP_MIN		15000
#define S2MPW03C_TEMP_MIN_RESUME	17000
#define S2MPW03C_TEMP_STEP_MAX		10000

/* outside of this the reading (or the battery) is broken; stock cisd: 4450 */
#define S2MPW03C_VBAT_MIN_UV		2500000
#define S2MPW03C_VBAT_MAX_UV		4450000

/*
 * Time spent charging, without the pauses. Stock: 12600 s at 169 mA, longer in
 * proportion if the charger gets less. Here the running system takes most of
 * the current, about 55 mA reach the battery.
 */
#define S2MPW03C_CHG_TIME_S		21600
#define S2MPW03C_RECHG_TIME_S		7500	/* stock recharging time */
#define S2MPW03C_NO_TEMP_TIME_S		600	/* without a working sensor */
#define S2MPW03C_TOPOFF_TIME_S		480	/* stock second full stage */
#define S2MPW03C_RECHG_DROP_UV		100000	/* stock 4420 -> 4320 */
#define S2MPW03C_HOLD_S			60	/* pause at least this long */

#define S2MPW03C_POLL_MS		5000

enum s2mpw03c_stop {
	STOP_NONE,
	STOP_FULL,
	STOP_USER,
	/* faults, cleared when the reason is gone */
	STOP_READ,
	STOP_NO_BATTERY,
	STOP_VBAT,
	STOP_TEMP,
	STOP_COLD,
	STOP_HOT,
	/* latched until the input goes away */
	STOP_LATCHED,
	STOP_HW_TIMER = STOP_LATCHED,
	STOP_SW_TIMER,
	STOP_NO_TEMP,
	STOP_VERIFY,
};

static const char * const s2mpw03c_stop_name[] = {
	[STOP_NONE] = "none",
	[STOP_FULL] = "battery full",
	[STOP_USER] = "on request",
	[STOP_READ] = "registers unreadable",
	[STOP_NO_BATTERY] = "no battery detected",
	[STOP_VBAT] = "battery voltage out of range",
	[STOP_TEMP] = "battery temperature unreadable",
	[STOP_COLD] = "too cold",
	[STOP_HOT] = "too hot",
	[STOP_HW_TIMER] = "charger safety timer expired",
	[STOP_SW_TIMER] = "software safety timer expired",
	[STOP_NO_TEMP] = "time limit without a working temperature sensor",
	[STOP_VERIFY] = "register did not take the value",
};

struct s2mpw03_charger {
	struct device *dev;
	struct regmap *chg;
	struct regmap *pmic;
	struct regmap *fg;
	struct iio_channel *temp_chan;	/* NULL: no sensor */
	bool temp_wait;			/* described, but not there yet */
	struct power_supply *psy;
	struct delayed_work work;
	struct mutex lock;		/* everything below */

	u32 cc_cap_ua;
	u32 cv_cap_uv;

	/* state from the last poll */
	bool valid;
	bool read_failed;
	u8 snap[S2MPW03C_SNAP_LEN];
	bool input;
	int status;
	int health;
	int charge_type;

	/* battery temperature, 1/1000 degrees */
	int temp;
	bool temp_seen;			/* there is a last value */
	bool temp_ok;			/* and it is a good one, from this poll */
	bool temp_moves;		/* not stuck at one value */
	bool hot;			/* was above temp_pause, not yet at temp_resume */
	bool cold;			/* the same at the lower end */

	/* supervision */
	bool boot_en_chg;		/* EN_CHG as the bootloader left it */
	bool paused;			/* we switched EN_CHG off */
	unsigned long paused_since;
	bool inhibit;			/* userspace wants a pause */
	bool full;			/* resting after a full charge */
	bool dry_run;			/* the core refuses to switch EN_CHG */
	bool caps_refused;		/* ... to lower voltage and current */
	enum s2mpw03c_stop stop;
	unsigned long stop_since;
	unsigned long chg_since;	/* start of this charge */
	unsigned int chg_time_s;
	unsigned long topoff_since;
	bool topoff;
};

/* report a read error once, not on every poll */
static int s2mpw03c_read_result(struct s2mpw03_charger *chg, int ret)
{
	if (ret && !chg->read_failed)
		dev_err(chg->dev, "status read failed: %d\n", ret);
	if (ret)
		chg->read_failed = true;
	return ret;
}

/*
 * The driver of the sensor may be missing or come later. Do not wait for it:
 * without this driver nobody would end the charge.
 */
static int s2mpw03c_get_temp_chan(struct s2mpw03_charger *chg)
{
	struct iio_channel *chan = devm_iio_channel_get(chg->dev, "battery-temp");
	int ret = PTR_ERR_OR_ZERO(chan);

	chg->temp_wait = ret == -EPROBE_DEFER;
	if (!ret)
		chg->temp_chan = chan;
	return ret == -ENODEV || ret == -EPROBE_DEFER ? 0 : ret;
}

/*
 * Keep this apart from the reason to stop: another one, like a read error, may
 * come in between and must not end the hysteresis. No good value, no change.
 */
static void s2mpw03c_temp_range(struct s2mpw03_charger *chg)
{
	if (!chg->temp_ok)
		return;
	chg->hot = chg->temp > 100 * (chg->hot ? READ_ONCE(temp_resume) :
						 READ_ONCE(temp_pause));
	chg->cold = chg->temp < (chg->cold ? S2MPW03C_TEMP_MIN_RESUME :
					     S2MPW03C_TEMP_MIN);
}

/*
 * A sensor that always has the same value proves nothing, so remember whether
 * it ever changed. A jump is taken for an error once, the next value counts.
 */
static void s2mpw03c_read_temp(struct s2mpw03_charger *chg)
{
	bool was_ok = chg->temp_ok || !chg->temp_seen;
	int ret, temp, step;

	if (chg->temp_wait) {
		ret = s2mpw03c_get_temp_chan(chg);
		if (ret)
			dev_err(chg->dev, "battery temperature sensor: %d\n", ret);
		else if (chg->temp_chan)
			dev_info(chg->dev, "battery temperature sensor found\n");
	}
	if (!chg->temp_chan)
		return;

	ret = iio_read_channel_processed(chg->temp_chan, &temp);
	if (ret < 0) {
		if (was_ok)
			dev_err(chg->dev, "battery temperature unreadable: %d\n", ret);
		chg->temp_ok = false;
		chg->temp_seen = true;
		return;
	}

	step = chg->temp_ok ? temp - chg->temp : 0;
	chg->temp = temp;
	chg->temp_seen = true;
	chg->temp_ok = abs(step) <= S2MPW03C_TEMP_STEP_MAX;
	if (!chg->temp_ok)
		dev_warn(chg->dev, "battery temperature jumped by %d to %d mC\n",
			 step, temp);
	else if (step && !chg->temp_moves) {
		dev_info(chg->dev, "battery temperature sensor works, %d mC\n", temp);
		chg->temp_moves = true;
	}
	s2mpw03c_temp_range(chg);
}

static int s2mpw03c_read_snap(struct s2mpw03_charger *chg, u8 *snap)
{
	int ret;

	ret = regmap_bulk_read(chg->chg, S2MPW03C_SNAP_FIRST, snap,
			       S2MPW03C_BULK_MAX);
	if (!ret)
		ret = regmap_bulk_read(chg->chg,
				       S2MPW03C_SNAP_FIRST + S2MPW03C_BULK_MAX,
				       snap + S2MPW03C_BULK_MAX,
				       S2MPW03C_SNAP_LEN - S2MPW03C_BULK_MAX);
	return s2mpw03c_read_result(chg, ret);
}

static int s2mpw03c_snap_cv(const u8 *snap)
{
	return s2mpw03_cv_uv(SNAP(snap, S2MPW03C_REG_CTRL2));
}

static int s2mpw03c_snap_cc(const u8 *snap)
{
	return s2mpw03_cc_ua(SNAP(snap, S2MPW03C_REG_CTRL3),
			     SNAP(snap, S2MPW03C_REG_CTRL4),
			     SNAP(snap, S2MPW03C_REG_CTRL8));
}

/*
 * Write a field and check it. When the core refuses the write (and logs it),
 * this is a dry run: note that and carry on as if it had worked.
 */
static int s2mpw03c_set(struct s2mpw03_charger *chg, unsigned int reg,
			unsigned int mask, unsigned int val)
{
	unsigned int now;
	int ret;

	ret = regmap_update_bits(chg->chg, reg, mask, val);
	if (ret == -EPERM) {
		if (reg != S2MPW03C_REG_CTRL1) {
			chg->caps_refused = true;
		} else {
			if (!chg->dry_run)
				dev_warn(chg->dev, "writes are refused, this is a dry run\n");
			chg->dry_run = true;
		}
		return 0;
	}
	if (!ret)
		ret = regmap_read(chg->chg, reg, &now);
	if (ret) {
		dev_err_ratelimited(chg->dev, "write 0x%02x failed: %d\n", reg, ret);
		return ret;
	}
	if ((now & mask) != val) {
		dev_err(chg->dev, "0x%02x reads 0x%02x after writing 0x%02x mask 0x%02x\n",
			reg, now, val, mask);
		return -EBADE;
	}
	return 0;
}

/* Lower voltage and current to the caps, never raise them. */
static int s2mpw03c_enforce_caps(struct s2mpw03_charger *chg, const u8 *snap)
{
	int cv = s2mpw03c_snap_cv(snap), cc = s2mpw03c_snap_cc(snap);
	int ret;

	/* Asked once is enough. Watch for values nobody can have wanted. */
	if (chg->caps_refused)
		return cv > S2MPW03C_CV_CAP_MAX_UV || cc > S2MPW03C_CC_CAP_MAX_UA ?
		       -EPERM : 0;

	if (cv > chg->cv_cap_uv) {
		dev_info(chg->dev, "float voltage %d uV, lowering to %u\n",
			 cv, chg->cv_cap_uv);
		ret = s2mpw03c_set(chg, S2MPW03C_REG_CTRL2, S2MPW03_CTRL2_CV_SEL,
				   FIELD_PREP(S2MPW03_CTRL2_CV_SEL,
					      s2mpw03_cv_sel(chg->cv_cap_uv)));
		if (ret)
			return ret;
	}

	if (cc > chg->cc_cap_ua) {
		struct s2mpw03_cc_sel sel = s2mpw03_cc_find(chg->cc_cap_ua);

		dev_info(chg->dev, "charge current %d uA, lowering to %u\n",
			 cc, chg->cc_cap_ua);
		/* vendor order: additional current off, base, additional on */
		ret = s2mpw03c_set(chg, S2MPW03C_REG_CTRL3, S2MPW03_CTRL3_ADD_ON, 0);
		if (!ret)
			ret = s2mpw03c_set(chg, S2MPW03C_REG_CTRL8, S2MPW03_CTRL8_CC_SEL,
					   FIELD_PREP(S2MPW03_CTRL8_CC_SEL, sel.base));
		if (!ret && sel.add)
			ret = s2mpw03c_set(chg, S2MPW03C_REG_CTRL4, S2MPW03_CTRL4_T_ADD,
					   FIELD_PREP(S2MPW03_CTRL4_T_ADD, sel.add - 1));
		if (!ret && sel.add)
			ret = s2mpw03c_set(chg, S2MPW03C_REG_CTRL3, S2MPW03_CTRL3_ADD_ON,
					   S2MPW03_CTRL3_ADD_ON);
		if (ret)
			return ret;
	}
	return 0;
}

static bool s2mpw03c_expired(unsigned long since, unsigned int seconds)
{
	return time_after_eq(jiffies, since + seconds * HZ);
}

static void s2mpw03c_new_charge(struct s2mpw03_charger *chg, unsigned int seconds)
{
	chg->chg_since = jiffies;
	chg->paused_since = jiffies;
	chg->chg_time_s = seconds;
	chg->topoff = false;
	chg->full = false;
}

/* top-off current reached at full voltage, or the charger is done by itself */
static bool s2mpw03c_topoff(const u8 *snap)
{
	u8 s1 = SNAP(snap, S2MPW03C_REG_STATUS1);

	return (s1 & STATUS1_CHG_DONE) ||
	       ((s1 & STATUS1_TOP_OFF) &&
		(SNAP(snap, S2MPW03C_REG_STATUS3) & STATUS3_CV_OK));
}

/* Is there a reason not to charge right now? */
static enum s2mpw03c_stop s2mpw03c_check(struct s2mpw03_charger *chg, const u8 *snap)
{
	unsigned int limit = chg->chg_time_s;
	int vbat;
	u8 v[2];

	if (chg->stop >= STOP_LATCHED)
		return chg->stop;

	if (regmap_bulk_read(chg->fg, S2MPW03C_FG_REG_RVBAT, v, sizeof(v)))
		return STOP_READ;
	vbat = s2mpw03_volt_uv(v[0] | v[1] << 8);

	if (!(SNAP(snap, S2MPW03C_REG_STATUS2) & STATUS2_DET_BAT))
		return STOP_NO_BATTERY;
	if (vbat < S2MPW03C_VBAT_MIN_UV || vbat > S2MPW03C_VBAT_MAX_UV)
		return STOP_VBAT;
	if (chg->temp_chan) {
		if (!chg->temp_ok)
			return STOP_TEMP;
		if (chg->cold)
			return STOP_COLD;
		if (chg->hot)
			return STOP_HOT;
	}

	if (SNAP(snap, S2MPW03C_REG_STATUS2) & STATUS2_TMROUT)
		return STOP_HW_TIMER;

	if (chg->inhibit)
		return STOP_USER;

	if (chg->full)
		return vbat > s2mpw03c_snap_cv(snap) - S2MPW03C_RECHG_DROP_UV ?
		       STOP_FULL : STOP_NONE;

	if (SNAP(snap, S2MPW03C_REG_CTRL1) & CTRL1_EN_CHG) {
		if (!chg->temp_moves)
			limit = min(limit, S2MPW03C_NO_TEMP_TIME_S);
		if (s2mpw03c_expired(chg->chg_since, limit))
			return chg->temp_moves ? STOP_SW_TIMER : STOP_NO_TEMP;

		if (s2mpw03c_topoff(snap)) {
			if (!chg->topoff)
				chg->topoff_since = jiffies;
			chg->topoff = true;
			if (s2mpw03c_expired(chg->topoff_since, S2MPW03C_TOPOFF_TIME_S))
				return STOP_FULL;
		} else {
			chg->topoff = false;
		}
	}
	return STOP_NONE;
}

static void s2mpw03c_set_stop(struct s2mpw03_charger *chg, enum s2mpw03c_stop stop)
{
	if (stop == chg->stop)
		return;
	dev_info(chg->dev, "charging: %s%s\n",
		 stop ? "stop, " : "no reason to stop any more",
		 stop ? s2mpw03c_stop_name[stop] : "");
	if (stop == STOP_FULL)
		chg->full = true;
	else if (stop == STOP_NONE && chg->full)
		s2mpw03c_new_charge(chg, S2MPW03C_RECHG_TIME_S);
	chg->stop = stop;
	chg->stop_since = jiffies;
}

/* Switch charging off; repeated on every poll until it worked. */
static void s2mpw03c_pause(struct s2mpw03_charger *chg)
{
	int ret = s2mpw03c_set(chg, S2MPW03C_REG_CTRL1, CTRL1_EN_CHG, 0);

	if (!ret) {
		if (!chg->paused)
			chg->paused_since = jiffies;
		chg->paused = !chg->dry_run;
	} else {
		dev_crit_ratelimited(chg->dev, "CANNOT STOP CHARGING (%d), remove the charger\n",
				     ret);
	}
}

/*
 * manage=1, lock held, input present. snap is NULL when the status registers
 * could not be read.
 */
static void s2mpw03c_supervise(struct s2mpw03_charger *chg, const u8 *snap)
{
	enum s2mpw03c_stop stop;
	bool changed;

	stop = snap ? s2mpw03c_check(chg, snap) :
	       chg->stop >= STOP_LATCHED ? chg->stop : STOP_READ;

	/* in a dry run once is enough for the log */
	if (snap && !chg->dry_run && s2mpw03c_enforce_caps(chg, snap) &&
	    stop < STOP_LATCHED)
		stop = STOP_VERIFY;

	/* no quick on/off cycles */
	if (stop == STOP_NONE && chg->stop != STOP_NONE &&
	    !s2mpw03c_expired(chg->stop_since, S2MPW03C_HOLD_S))
		stop = chg->stop;

	changed = stop != chg->stop;
	s2mpw03c_set_stop(chg, stop);
	if (chg->dry_run && !changed)
		return;

	if (stop != STOP_NONE) {
		if (!snap || (SNAP(snap, S2MPW03C_REG_CTRL1) & CTRL1_EN_CHG))
			s2mpw03c_pause(chg);
		return;
	}

	if (!(SNAP(snap, S2MPW03C_REG_CTRL1) & CTRL1_EN_CHG) &&
	    (chg->paused || enable)) {
		if (chg->paused)
			/* the timer counts the time spent charging */
			chg->chg_since += jiffies - chg->paused_since;
		else
			s2mpw03c_new_charge(chg, S2MPW03C_CHG_TIME_S);
		if (s2mpw03c_set(chg, S2MPW03C_REG_CTRL1, CTRL1_EN_CHG, CTRL1_EN_CHG)) {
			s2mpw03c_set_stop(chg, STOP_VERIFY);
			s2mpw03c_pause(chg);
		} else {
			dev_info(chg->dev, "charging enabled\n");
			chg->paused = false;
		}
	}
}

/* vendor s2mpw03_get_charging_status() and s2mpw03_get_charging_health() */
static void s2mpw03c_eval(struct s2mpw03_charger *chg, const u8 *snap, bool input)
{
	u8 s1 = SNAP(snap, S2MPW03C_REG_STATUS1);
	bool en = SNAP(snap, S2MPW03C_REG_CTRL1) & CTRL1_EN_CHG;

	if (!input)
		chg->status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (chg->stop == STOP_FULL || s2mpw03c_topoff(snap))
		chg->status = POWER_SUPPLY_STATUS_FULL;
	else if (en && (s1 & STATUS1_CIN2BAT))
		chg->status = POWER_SUPPLY_STATUS_CHARGING;
	else
		chg->status = POWER_SUPPLY_STATUS_NOT_CHARGING;

	if (SNAP(snap, S2MPW03C_REG_STATUS2) & STATUS2_TMROUT)
		chg->health = POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	else if (s1 & STATUS1_ACOK)
		chg->health = POWER_SUPPLY_HEALTH_GOOD;
	else if ((s1 & STATUS1_CHGVINOVP) && (s1 & STATUS1_CIN2BAT))
		chg->health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else
		chg->health = POWER_SUPPLY_HEALTH_UNKNOWN;

	if (chg->status != POWER_SUPPLY_STATUS_CHARGING)
		chg->charge_type = POWER_SUPPLY_CHARGE_TYPE_NONE;
	else if (s1 & STATUS1_PRE_CHG)
		chg->charge_type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
	else
		chg->charge_type = POWER_SUPPLY_CHARGE_TYPE_FAST;
}

/* One poll. Returns true if something userspace sees changed. */
static bool s2mpw03c_update(struct s2mpw03_charger *chg)
{
	int old_status, old_health, old_type;
	bool old_valid, old_input, input;
	u8 snap[S2MPW03C_SNAP_LEN];
	unsigned int pmic_sts1;

	guard(mutex)(&chg->lock);

	old_valid = chg->valid;
	old_input = chg->input;
	old_status = chg->status;
	old_health = chg->health;
	old_type = chg->charge_type;

	s2mpw03c_read_temp(chg);
	if (s2mpw03c_read_snap(chg, snap) ||
	    s2mpw03c_read_result(chg, regmap_read(chg->pmic, S2MPW03_PMIC_REG_STATUS1,
						  &pmic_sts1))) {
		/* is the input there? Assume so, charging unwatched is worse */
		chg->valid = false;
		if (manage)
			s2mpw03c_supervise(chg, NULL);
		return old_valid;
	}
	chg->read_failed = false;

	/*
	 * It is not known if ACOK stays on without EN_CHG. In a pause trust the
	 * PMIC alone, or the pause would end itself and nothing would resume.
	 */
	input = !(pmic_sts1 & S2MPW03_STATUS1_ACOKB) &&
		(chg->paused || (SNAP(snap, S2MPW03C_REG_STATUS1) & STATUS1_ACOK));

	if (input != old_input) {
		s2mpw03c_new_charge(chg, S2MPW03C_CHG_TIME_S);
		chg->inhibit = false;
		chg->hot = false;
		chg->cold = false;
		s2mpw03c_temp_range(chg);
		s2mpw03c_set_stop(chg, STOP_NONE);
	}

	if (manage && input) {
		s2mpw03c_supervise(chg, snap);
		if (s2mpw03c_read_snap(chg, snap)) {
			chg->valid = false;
			s2mpw03c_supervise(chg, NULL);
			return old_valid;
		}
	}

	memcpy(chg->snap, snap, sizeof(chg->snap));
	chg->input = input;
	s2mpw03c_eval(chg, snap, input);
	chg->valid = true;

	if (!old_valid || input != old_input || chg->status != old_status)
		dev_info(chg->dev,
			 "input %d, status %d (STATUS1-4 %*ph, CTRL1 0x%02x, PMIC STATUS1 0x%02x)\n",
			 input, chg->status, 4, snap,
			 SNAP(snap, S2MPW03C_REG_CTRL1), pmic_sts1);

	return !old_valid || input != old_input || chg->status != old_status ||
	       chg->health != old_health || chg->charge_type != old_type;
}

static void s2mpw03c_work(struct work_struct *work)
{
	struct s2mpw03_charger *chg = container_of(to_delayed_work(work),
						   struct s2mpw03_charger, work);

	if (s2mpw03c_update(chg))
		power_supply_changed(chg->psy);

	queue_delayed_work(system_freezable_wq, &chg->work,
			   msecs_to_jiffies(S2MPW03C_POLL_MS));
}

static const enum power_supply_property s2mpw03c_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

/* cached state only, no traffic to the PMIC */
static int s2mpw03c_get_property(struct power_supply *psy,
				 enum power_supply_property psp,
				 union power_supply_propval *val)
{
	struct s2mpw03_charger *chg = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "S2MPW03";
		return 0;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Samsung";
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = chg->cc_cap_ua;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = chg->cv_cap_uv;
		return 0;
	default:
		break;
	}

	guard(mutex)(&chg->lock);
	/* the wireless receiver driver relies on this: readable = supervised */
	if (psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR && (!manage || chg->dry_run))
		return -ENODATA;
	if (psp == POWER_SUPPLY_PROP_TEMP) {
		if (!chg->temp_ok)
			return -ENODATA;
		val->intval = chg->temp / 100;
		return 0;
	}
	if (!chg->valid)
		return -ENODATA;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = chg->input;
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = chg->status;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = chg->health;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = chg->charge_type;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		val->intval = chg->inhibit ? POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE :
					     POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		val->intval = s2mpw03c_snap_cc(chg->snap);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		val->intval = s2mpw03c_snap_cv(chg->snap);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		val->intval = s2mpw03_term_ua(SNAP(chg->snap, S2MPW03C_REG_CTRL5));
		return 0;
	default:
		return -EINVAL;
	}
}

/* the next poll, started here, does the rest */
static int s2mpw03c_set_property(struct power_supply *psy,
				 enum power_supply_property psp,
				 const union power_supply_propval *val)
{
	struct s2mpw03_charger *chg = power_supply_get_drvdata(psy);

	if (psp != POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR)
		return -EINVAL;
	if (!manage)
		return -EOPNOTSUPP;
	/* the core lets the behaviours through that we did not announce */
	if (val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO &&
	    val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)
		return -EINVAL;

	scoped_guard(mutex, &chg->lock)
		chg->inhibit = val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	mod_delayed_work(system_freezable_wq, &chg->work, 0);
	return 0;
}

static int s2mpw03c_property_is_writeable(struct power_supply *psy,
					  enum power_supply_property psp)
{
	return manage && psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR;
}

/* the gauge derives the battery status from ours */
static char *s2mpw03c_supplied_to[] = { "battery" };

static const struct power_supply_desc s2mpw03c_desc = {
	.name			= "s2mpw03-charger",
	.type			= POWER_SUPPLY_TYPE_USB,
	.properties		= s2mpw03c_props,
	.num_properties		= ARRAY_SIZE(s2mpw03c_props),
	.charge_behaviours	= BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
				  BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.get_property		= s2mpw03c_get_property,
	.set_property		= s2mpw03c_set_property,
	.property_is_writeable	= s2mpw03c_property_is_writeable,
};

static u32 s2mpw03c_cap(struct device *dev, const char *prop, u32 def, u32 min, u32 max)
{
	u32 v;

	if (device_property_read_u32(dev, prop, &v))
		return def;
	if (v < min || v > max) {
		dev_warn(dev, "%s = %u out of range, using %u\n", prop, v, def);
		return def;
	}
	return v;
}

/* Wrong limits must not keep the driver from watching the charger. */
static void s2mpw03c_check_temp_limits(struct device *dev)
{
	kernel_param_lock(THIS_MODULE);
	if (!s2mpw03c_temp_limits_ok(temp_pause, temp_resume)) {
		dev_err(dev, "temp_pause=%d temp_resume=%d refused, using %d and %d\n",
			temp_pause, temp_resume, S2MPW03C_PAUSE_DEFAULT,
			S2MPW03C_RESUME_DEFAULT);
		temp_pause = S2MPW03C_PAUSE_DEFAULT;
		temp_resume = S2MPW03C_RESUME_DEFAULT;
	}
	temp_limits_set = true;
	kernel_param_unlock(THIS_MODULE);
}

static int s2mpw03c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = {};
	struct s2mpw03_charger *chg;
	u8 snap[S2MPW03C_SNAP_LEN];
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	chg->chg = dev_get_regmap(dev->parent, S2MPW03_REGMAP_CHG);
	chg->pmic = dev_get_regmap(dev->parent, S2MPW03_REGMAP_PMIC);
	chg->fg = dev_get_regmap(dev->parent, S2MPW03_REGMAP_FG);
	if (!chg->chg || !chg->pmic || !chg->fg)
		return dev_err_probe(dev, -ENODEV, "parent has no regmap\n");

	s2mpw03c_check_temp_limits(dev);
	ret = s2mpw03c_get_temp_chan(chg);
	if (ret)
		return dev_err_probe(dev, ret, "battery temperature sensor\n");

	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, chg);

	chg->cc_cap_ua = s2mpw03c_cap(dev, "constant-charge-current-max-microamp",
				      S2MPW03C_CC_CAP_DEFAULT_UA,
				      S2MPW03_CC_MIN_UA, S2MPW03C_CC_CAP_MAX_UA);
	chg->cv_cap_uv = s2mpw03c_cap(dev, "constant-charge-voltage-max-microvolt",
				      S2MPW03C_CV_CAP_DEFAULT_UV,
				      S2MPW03_CV_MIN_UV, S2MPW03C_CV_CAP_MAX_UV);

	ret = s2mpw03c_read_snap(chg, snap);
	if (ret)
		return dev_err_probe(dev, ret, "charger registers unreadable\n");
	chg->boot_en_chg = SNAP(snap, S2MPW03C_REG_CTRL1) & CTRL1_EN_CHG;
	s2mpw03c_new_charge(chg, S2MPW03C_CHG_TIME_S);

	dev_info(dev, "bootloader: charging %s, %d uV, %d uA, top-off %d uA, battery %sdetected\n",
		 chg->boot_en_chg ? "on" : "off", s2mpw03c_snap_cv(snap),
		 s2mpw03c_snap_cc(snap),
		 s2mpw03_term_ua(SNAP(snap, S2MPW03C_REG_CTRL5)),
		 SNAP(snap, S2MPW03C_REG_STATUS2) & STATUS2_DET_BAT ? "" : "NOT ");
	dev_info(dev, "regs 08: %*ph\n", 8, snap);
	dev_info(dev, "regs 10: %*ph\n", 8, snap + 8);
	dev_info(dev, "mode: %s, caps %u uV %u uA, pause at %d, resume at %d (0.1 C)\n",
		 manage ? "MANAGE" : "monitor only", chg->cv_cap_uv, chg->cc_cap_ua,
		 temp_pause, temp_resume);

	/* Is writing allowed? Find out now, not when charging has to stop. */
	if (manage) {
		ret = s2mpw03c_set(chg, S2MPW03C_REG_CTRL1, CTRL1_EN_CHG,
				   chg->boot_en_chg ? CTRL1_EN_CHG : 0);
		if (ret)
			return dev_err_probe(dev, ret, "charging cannot be controlled\n");
	}

	if (!chg->temp_chan)
		dev_warn(dev, "no battery temperature sensor%s%s\n",
			 chg->temp_wait ? " yet" : "",
			 manage ? ", charging is limited to 10 minutes" : "");

	INIT_DELAYED_WORK(&chg->work, s2mpw03c_work);

	cfg.drv_data = chg;
	cfg.fwnode = dev_fwnode(dev);
	cfg.supplied_to = s2mpw03c_supplied_to;
	cfg.num_supplicants = ARRAY_SIZE(s2mpw03c_supplied_to);
	chg->psy = devm_power_supply_register(dev, &s2mpw03c_desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy), "power supply register failed\n");

	queue_delayed_work(system_freezable_wq, &chg->work, 0);
	return 0;
}

/*
 * Module removal, restart and power off: nobody watches the charger from here
 * on. The next stage (bootloader, charging while off) may rely on EN_CHG, so
 * switch it on again, but not if there is a fault. Look again: without charger
 * input the last check can be long ago. The vendor driver enables charging on
 * shutdown in any case.
 */
static void s2mpw03c_remove(struct platform_device *pdev)
{
	struct s2mpw03_charger *chg = platform_get_drvdata(pdev);
	u8 snap[S2MPW03C_SNAP_LEN];
	enum s2mpw03c_stop stop;

	/* the supply is still there and must not start it again */
	disable_delayed_work_sync(&chg->work);
	guard(mutex)(&chg->lock);
	if (!chg->paused || !(chg->boot_en_chg || enable))
		return;
	s2mpw03c_read_temp(chg);
	stop = s2mpw03c_read_snap(chg, snap) ? STOP_READ : s2mpw03c_check(chg, snap);
	if (stop > STOP_USER)
		dev_warn(chg->dev, "charging stays off: %s\n", s2mpw03c_stop_name[stop]);
	else if (!s2mpw03c_set(chg, S2MPW03C_REG_CTRL1, CTRL1_EN_CHG, CTRL1_EN_CHG))
		dev_info(chg->dev, "charging enabled again\n");
}

static int s2mpw03c_suspend(struct device *dev)
{
	struct s2mpw03_charger *chg = dev_get_drvdata(dev);

	/* the supervision does not run while suspended */
	if (manage && (chg->input || !chg->valid))
		return -EBUSY;
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(s2mpw03c_pm_ops, s2mpw03c_suspend, NULL);

static const struct platform_device_id s2mpw03c_id[] = {
	{ "s2mpw03-charger" },
	{ }
};

static const struct of_device_id s2mpw03c_of_match[] = {
	{ .compatible = "samsung,s2mpw03-charger" },
	{ }
};
/* Bring-up: no MODULE_DEVICE_TABLE() on purpose, load by hand only */

static struct platform_driver s2mpw03c_driver = {
	.driver = {
		.name = "s2mpw03-charger",
		.of_match_table = s2mpw03c_of_match,
		.pm = pm_sleep_ptr(&s2mpw03c_pm_ops),
	},
	.probe = s2mpw03c_probe,
	.remove = s2mpw03c_remove,
	.shutdown = s2mpw03c_remove,
	.id_table = s2mpw03c_id,
};
module_platform_driver(s2mpw03c_driver);

MODULE_DESCRIPTION("Samsung S2MPW03 charger driver");
MODULE_LICENSE("GPL");
