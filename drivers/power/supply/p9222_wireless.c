// SPDX-License-Identifier: GPL-2.0-only
/*
 * IDT P9222 Qi wireless power receiver - "is the watch on the pad" driver
 * that also kicks the receiver's watchdog, reduced from Samsung's
 * p9222_charger.c (Android 5.15 kernel of the Galaxy Watch FE, SM-R861).
 *
 * Copyright (C) 2015 Samsung Electronics
 * Yeongmi Ha <yeongmi86.ha@samsung.com>
 *
 * The P9222 is powered from the receive coil only: off the pad it does not
 * answer on I2C at all, so failing transfers are the normal case. Every
 * power-up starts with the defaults of its OTP firmware: watchdog on (flag
 * register 0), Vout 5.0 V, AP mode 0.
 *
 * By default the driver only reads, and the pad stops the power about 150 s
 * after placing and does not start again until the watch is lifted or the pad
 * loses its mains. Three writes of the vendor's driver can be switched on:
 *   kick_ms=10000  watchdog kick, bit 7 of the command register. Alone it is
 *                  not enough, the pad stopped after 162 s.
 *   rx_id=0x56     packet that tells the pad the id of the watch. With both
 *                  the pad stayed on for 10 minutes, the length of the test.
 *   ap_mode=       lower output voltage, less heat in the receiver and in the
 *                  charger. The vendor uses 0x10 until it knows the pad, then
 *                  0x02 and from 88 % on 0x11. Written once per setting, as
 *                  soon as the id of the pad is known, and set back to 0 if
 *                  the output is not low after 5 s. Lasts until the receiver
 *                  loses its power; a change of the setting is tried at once.
 *   vbat_mon=1     with ap_mode: battery voltage monitoring (flag bit 7) first.
 *                  Without it 0x11 was stored but changed nothing.
 *   vrect_set=1    with ap_mode: Vrect setting 9 first, as the vendor.
 * Nothing else is written. Other flags, interrupts, current limit and the enable pin
 * are left alone.
 *
 * It is not known whether the charging still ends without kicks once the id
 * has been sent, so protecting the battery is the job of the charger driver.
 * Before every write it has to be there: input online, charge_behaviour "auto"
 * (it has a value only while the driver supervises and can switch the charging
 * off) and a battery temperature. All writes also stop at the limits for
 * temperature and charge level and after a longest time, then until the watch
 * has left the pad.
 *
 *   wireless-charger@61 {
 *       compatible = "idt,p9222";
 *       reg = <0x61>;
 *       det-gpios = <&gpa0 3 GPIO_ACTIVE_LOW>;          low = field present
 *       interrupts-extended = <&gpa0 7 IRQ_TYPE_EDGE_FALLING>;
 *       enable-gpios = <&gpg5 0 GPIO_ACTIVE_LOW>;       high = receiver off
 *   };
 *
 * ONLINE is "the chip answers on I2C and reports its output up" (status bit
 * or Vout ADC > 1 V). det-gpios and the interrupt only trigger a check.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

/* Registers: 16-bit address (big endian on the wire), 8-bit data. */
#define P9222_CHIP_ID_L_REG		0x00	/* 0x00..0x07: id, rev, cust, OTP fw */
#define P9222_STATUS_L_REG		0x34	/* vendor P9222_INT_STATUS_L_REG */
#define P9222_STAT_VOUT			BIT(7)	/* Vout on */
#define P9222_ADC_VOUT_REG		0x3c	/* 16 bit LE, mV */
#define P9222_ADC_VRECT_REG		0x40	/* 16 bit LE, mV */
#define P9222_ADC_IOUT_REG		0x44	/* 16 bit LE, mA */
#define P9222_COMMAND_REG		0x4e
#define P9222_CMD_SS_WATCHDOG		BIT(7)	/* kick */
#define P9222_CMD_SEND_RX_DATA		BIT(0)	/* send the packet below */
#define P9222_PACKET_HEADER_REG		0x50
#define P9222_HEADER_AFC_CONF		0x28
#define P9222_RX_DATA_COM_REG		0x51
#define P9222_RX_DATA_COM_RX_ID		0x0e
#define P9222_RX_DATA_VALUE0_REG	0x52
#define P9222_TX_DATA_REG		0x58	/* 0x01 = TX id follows */
#define P9222_TX_DATA_TX_ID		0x01
#define P9222_WPC_FLAG_REG		0x80
#define P9222_WATCHDOG_DIS		BIT(5)
#define P9222_VBAT_MONITORING		BIT(7)
#define P9222_VRECT_SET_REG		0x3f
#define P9222_VRECT_SET_VENDOR		9
#define P9222_VBAT_REG			0x88	/* 16 bit LE, mV, 0 without monitoring */
#define P9222_VBAT_DIFF_MV		100
#define P9222_VBAT_WAIT_MS		8000	/* the gauge follows late */
#define P9222_AP_MODE_REG		0x9a
#define P9222_AP_MODE_DEFAULT		0x00	/* 5.0 V, Vrect up to 6.0 V */
#define P9222_AP_MODE_TX_ID		0x56	/* the only pad it is used with */
#define P9222_AP_MODE_DELAY_MS		1000
#define P9222_AP_MODE_VOUT_MIN_MV	4900	/* only from the normal 5.0 V */
#define P9222_AP_MODE_VOUT_MAX_MV	5200

#define P9222_CHARGER			"s2mpw03-charger"
#define P9222_KICK_TRIES		3
#define P9222_CHIP_ID			0x9222
#define P9222_VOUT_MIN_MV		1000	/* vendor VOUT_MIN_LEVEL */
#define P9222_FAST_POLL_MS		500
#define P9222_FAST_WINDOW_MS		6000	/* vendor: Vout settles ~1.5 s */
#define P9222_OFF_MISSES		2	/* debounce going offline */
#define P9222_DET_MISMATCH_WARN		3

static unsigned int poll_ms = 5000;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "Slow poll interval in ms (default 5000, min 500)");

/* vendor: with every run of its battery monitor, 10 s awake, 20 s asleep */
static unsigned int kick_ms;
module_param(kick_ms, uint, 0644);
MODULE_PARM_DESC(kick_ms, "Interval of the watchdog kick in ms (stock 10000, default 0 = never kick)");

/* vendor: "p9222,rx_id", sent 29 times, every 500 ms, once the TX id is known */
static unsigned int rx_id;
module_param(rx_id, uint, 0644);
MODULE_PARM_DESC(rx_id, "Id to send to the pad after placing (stock 0x56, default 0 = never send)");

static unsigned int rx_id_count = 29;
module_param(rx_id_count, uint, 0644);
MODULE_PARM_DESC(rx_id_count, "How often to send the id (default 29)");

static unsigned int ap_mode;
module_param(ap_mode, uint, 0644);
MODULE_PARM_DESC(ap_mode, "Output voltage mode: 0x11 = 4.7 V, 0x10 = 4.6 V, 0x02 = battery + 0.3 V (default 0 = 5.0 V)");

static bool vbat_mon;
module_param(vbat_mon, bool, 0644);
MODULE_PARM_DESC(vbat_mon, "Before ap_mode: let the receiver watch the battery voltage (default N)");

static bool vrect_set;
module_param(vrect_set, bool, 0644);
MODULE_PARM_DESC(vrect_set, "Before ap_mode: write the vendor's Vrect setting 9, go on if vbat_mon reads wrong (default N)");

static int ap_result;
module_param(ap_result, int, 0644);	/* a script clears it before a new setting */
MODULE_PARM_DESC(ap_result, "Since placing: 0 = nothing tried, 1 = ap_mode works, else the error");

static unsigned int kick_max_min = 60;
module_param(kick_max_min, uint, 0644);
MODULE_PARM_DESC(kick_max_min, "Stop kicking after so many minutes on the pad (default 60)");

static unsigned int kick_max_soc = 80;
module_param(kick_max_soc, uint, 0644);
MODULE_PARM_DESC(kick_max_soc, "Stop kicking at this charge level in % (default 80)");

static int kick_temp_min = 150, kick_temp_max = 420;
module_param(kick_temp_min, int, 0644);
MODULE_PARM_DESC(kick_temp_min, "Stop kicking below this temperature in 0.1 C (default 150)");
module_param(kick_temp_max, int, 0644);
MODULE_PARM_DESC(kick_temp_max, "Stop kicking above this temperature in 0.1 C (default 420)");

struct p9222_ap_mode {
	u8 mode;
	u16 vout_min, vout_max;		/* mV, 5 s after the write */
	bool needs_vbat;
};

struct p9222_wpc {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct gpio_desc *det_gpio;
	struct gpio_desc *en_gpio;
	int det_irq;
	int int_irq;
	bool det_wake;

	bool id_ok;
	bool kick_stopped;		/* until the watch leaves the pad */
	bool unsupervised;		/* no writes, logged */
	unsigned long online_since;	/* jiffies */
	unsigned long next_kick;	/* jiffies */
	unsigned int kicks;
	u8 tx_id;			/* 0 = not known */
	unsigned int rx_ids;		/* packets sent or tried */
	unsigned long next_rx_id;	/* jiffies */
	unsigned int ap_tried;		/* setting that was tried since placing */
	u8 ap_now;			/* ap mode in the chip, set by us */
	/* a change that is under way */
	enum {
		P9222_AP_IDLE,
		P9222_AP_WAIT_VBAT,	/* monitoring on, waits for its value */
		P9222_AP_CHECK_1S,	/* mode written */
		P9222_AP_CHECK_5S,
	} ap_step;
	const struct p9222_ap_mode *ap_m;
	bool ap_vbat, ap_vrect;
	u8 ap_flags;			/* to put back */
	unsigned long ap_since;		/* jiffies */

	struct delayed_work work;
	unsigned long fast_until;	/* jiffies */
	unsigned int misses;
	bool online;
	bool id_logged;
	unsigned int det_mismatch;
	bool det_warned;
};

static int p9222_read_u16(struct p9222_wpc *chip, unsigned int reg,
			  unsigned int *val)
{
	u8 buf[2];
	int ret;

	/* One transfer with auto increment, like vendor p9222_reg_read_bytes */
	ret = regmap_bulk_read(chip->regmap, reg, buf, sizeof(buf));
	if (ret)
		return ret;

	*val = get_unaligned_le16(buf);
	return 0;
}

/* True if the chip answers and its output is on. */
static bool p9222_output_up(struct p9222_wpc *chip)
{
	unsigned int stat, vout = 0;
	int ret;

	ret = regmap_read(chip->regmap, P9222_STATUS_L_REG, &stat);
	if (ret) {
		dev_dbg_ratelimited(chip->dev, "no answer (%d), off the pad?\n",
				    ret);
		return false;
	}

	if (stat & P9222_STAT_VOUT)
		return true;

	/* the status bit may lag behind the output */
	if (!p9222_read_u16(chip, P9222_ADC_VOUT_REG, &vout) &&
	    vout > P9222_VOUT_MIN_MV)
		return true;

	dev_dbg_ratelimited(chip->dev, "chip answers, output off (stat 0x%02x Vout %u mV)\n",
			    stat, vout);
	return false;
}

static int p9222_supply_get(const char *name, enum power_supply_property psp,
			    int *val)
{
	struct power_supply *psy = power_supply_get_by_name(name);
	union power_supply_propval v = {};
	int ret;

	if (!psy)
		return -ENODEV;
	ret = power_supply_get_property(psy, psp, &v);
	power_supply_put(psy);
	*val = v.intval;
	return ret;
}

/*
 * Does the charger driver look after the battery? Asked before every write and
 * not latched: it may come later than we do, or miss a single temperature.
 */
static bool p9222_supervised(struct p9222_wpc *chip)
{
	int behaviour, temp, ret;

	ret = p9222_supply_get(P9222_CHARGER, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
			       &behaviour);
	if (!ret && behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO)
		ret = -EPERM;
	if (!ret)
		ret = p9222_supply_get(P9222_CHARGER, POWER_SUPPLY_PROP_TEMP, &temp);

	if (!!ret != chip->unsupervised) {
		chip->unsupervised = ret;
		if (ret)
			dev_warn(chip->dev, "charger does not supervise the battery (%d), no writes\n",
				 ret);
		else
			dev_info(chip->dev, "charger supervises the battery\n");
	}
	return !ret;
}

/* Reason to end the charging, or NULL */
static const char *p9222_stop_reason(struct p9222_wpc *chip, int *val)
{
	*val = 0;
	if (!chip->id_ok)
		return "unknown chip";
	if (time_after(jiffies, chip->online_since +
		       READ_ONCE(kick_max_min) * 60UL * HZ))
		return "longest time reached";
	*val = p9222_supply_get("battery", POWER_SUPPLY_PROP_CAPACITY, val) ?: *val;
	if (*val < 0)
		return "charge level not readable";
	if (*val >= READ_ONCE(kick_max_soc))
		return "charge level reached";
	/* readable, or p9222_supervised() had said no */
	if (p9222_supply_get(P9222_CHARGER, POWER_SUPPLY_PROP_TEMP, val))
		return "temperature not readable";
	if (*val < READ_ONCE(kick_temp_min) || *val > READ_ONCE(kick_temp_max))
		return "temperature out of range";
	return NULL;
}

/*
 * Commands are written by the one work item only, so they cannot overlap. The
 * receiver clears a bit when it is done: wait for that before the next one.
 */
static int p9222_wait_idle(struct p9222_wpc *chip)
{
	unsigned int cmd;
	int i, ret;

	for (i = 0; i < 8; i++) {
		ret = regmap_read(chip->regmap, P9222_COMMAND_REG, &cmd);
		if (ret)
			return ret;
		if (!cmd)
			return 0;
		msleep(50);
	}
	dev_warn(chip->dev, "command register stays at 0x%02x\n", cmd);
	return -EBUSY;
}

/* Is there something to look after, and may we? */
static bool p9222_may_write(struct p9222_wpc *chip)
{
	const char *why;
	int val;

	if (chip->kick_stopped)
		return false;

	/* no input at the charger yet, or no charger driver: nothing to keep */
	if (p9222_supply_get(P9222_CHARGER, POWER_SUPPLY_PROP_ONLINE, &val) ||
	    !val)
		return false;

	if (!p9222_supervised(chip))
		return false;

	why = p9222_stop_reason(chip, &val);
	if (why) {
		chip->kick_stopped = true;
		dev_warn(chip->dev, "stopped after %u kicks, %u ids: %s (%d)\n",
			 chip->kicks, chip->rx_ids, why, val);
		return false;
	}
	return true;
}

/* Tell the pad who we are. Nothing in this packet sets anything here. */
static void p9222_send_rx_id(struct p9222_wpc *chip)
{
	unsigned int id = READ_ONCE(rx_id), after = 0xff;
	int ret;

	if (!id || id > 0xff || !chip->tx_id ||
	    chip->rx_ids >= READ_ONCE(rx_id_count) ||
	    time_before(jiffies, chip->next_rx_id) || !p9222_may_write(chip))
		return;

	chip->next_rx_id = jiffies + msecs_to_jiffies(450);
	chip->rx_ids++;
	ret = p9222_wait_idle(chip);
	if (!ret)
		ret = regmap_write(chip->regmap, P9222_PACKET_HEADER_REG,
				   P9222_HEADER_AFC_CONF);
	if (!ret)
		ret = regmap_write(chip->regmap, P9222_RX_DATA_COM_REG,
				   P9222_RX_DATA_COM_RX_ID);
	if (!ret)
		ret = regmap_write(chip->regmap, P9222_RX_DATA_VALUE0_REG, id);
	if (!ret)
		ret = regmap_write(chip->regmap, P9222_COMMAND_REG,
				   P9222_CMD_SEND_RX_DATA);
	if (ret) {
		dev_warn(chip->dev, "id packet %u failed: %d\n", chip->rx_ids, ret);
		return;
	}
	if (chip->rx_ids <= 3 || chip->rx_ids == READ_ONCE(rx_id_count)) {
		msleep(100);
		ret = regmap_read(chip->regmap, P9222_COMMAND_REG, &after);
		dev_info(chip->dev, "id packet %u (0x%02x) sent, command register after 100 ms: 0x%02x (%d)\n",
			 chip->rx_ids, id, after, ret);
	}
}

/*
 * Kick the watchdog. The register takes commands only: the receiver clears a
 * bit when it has carried the command out, and other bits end the power
 * transfer or toggle the output. So bit 7 is written alone, without the
 * vendor's read-modify-write, which could repeat a pending command.
 */
static void p9222_kick_watchdog(struct p9222_wpc *chip)
{
	unsigned int ms = READ_ONCE(kick_ms), after = 0;
	int i, ret;

	if (!ms || time_before(jiffies, chip->next_kick) || !p9222_may_write(chip))
		return;

	for (i = 1; i <= P9222_KICK_TRIES; i++) {
		ret = p9222_wait_idle(chip);
		if (!ret)
			ret = regmap_write(chip->regmap, P9222_COMMAND_REG,
					   P9222_CMD_SS_WATCHDOG);
		if (!ret)
			break;
		dev_warn(chip->dev, "watchdog kick failed, try %d: %d\n", i, ret);
		msleep(100);
	}
	if (ret)
		return;		/* again with the next poll */

	/* a little early, so that the poll at 10 s does not just miss it */
	chip->next_kick = jiffies + msecs_to_jiffies(ms - ms / 20);
	if (chip->kicks++ < 3) {
		msleep(250);
		ret = regmap_read(chip->regmap, P9222_COMMAND_REG, &after);
		dev_info(chip->dev, "watchdog kick %u, command register after 250 ms: 0x%02x (%d)\n",
			 chip->kicks, after, ret);
	}
}

static const struct p9222_ap_mode p9222_ap_modes[] = {
	{ 0x02, 4050, 4800, true },	/* battery + 0.3 V, at least 4.2 V */
	{ 0x10, 4400, 4900, false },	/* 4.6 V */
	{ 0x11, 4500, 4900, false },	/* 4.7 V */
};

/* Back to 5.0 V, in reverse order */
static void p9222_ap_undo(struct p9222_wpc *chip, unsigned int flags)
{
	int ret, ret2;

	ret = regmap_write(chip->regmap, P9222_AP_MODE_REG,
			   P9222_AP_MODE_DEFAULT);
	ret2 = regmap_write(chip->regmap, P9222_WPC_FLAG_REG, flags);
	chip->ap_now = P9222_AP_MODE_DEFAULT;
	dev_info(chip->dev, "ap mode back to 0x00 (%d), flags 0x%02x (%d)\n",
		 ret, flags, ret2);
}

static void p9222_ap_end(struct p9222_wpc *chip, int ret)
{
	const struct p9222_ap_mode *m = chip->ap_m;

	chip->ap_step = P9222_AP_IDLE;
	if (ret)
		p9222_ap_undo(chip, chip->ap_flags);
	else
		chip->ap_now = m->mode;
	dev_info(chip->dev, "ap mode 0x%02x (vbat_mon %d, vrect_set %d): %s (%d)\n",
		 m->mode, chip->ap_vbat, chip->ap_vrect, ret ? "no" : "works", ret);
	WRITE_ONCE(ap_result, ret ?: 1);
}

/* Vrect setting and battery voltage monitoring, as the vendor before any mode */
static int p9222_ap_prepare(struct p9222_wpc *chip)
{
	unsigned int now;
	int ret = 0;

	if (chip->ap_vrect)
		ret = regmap_write(chip->regmap, P9222_VRECT_SET_REG,
				   P9222_VRECT_SET_VENDOR);
	if (ret || !chip->ap_vbat)
		return ret ?: chip->ap_m->needs_vbat ? -EINVAL : 0;

	ret = regmap_write(chip->regmap, P9222_WPC_FLAG_REG,
			   chip->ap_flags | P9222_VBAT_MONITORING);
	if (!ret)
		ret = regmap_read(chip->regmap, P9222_WPC_FLAG_REG, &now);
	if (!ret && now != (chip->ap_flags | P9222_VBAT_MONITORING))
		ret = -EIO;
	return ret;
}

/* Does the receiver report the battery voltage that the gauge measures? */
static bool p9222_vbat_fits(struct p9222_wpc *chip, bool last)
{
	unsigned int raw = 0;
	int uv = 0, ret;
	bool ok;

	ret = p9222_supply_get("battery", POWER_SUPPLY_PROP_VOLTAGE_NOW, &uv);
	if (!ret)
		ret = p9222_read_u16(chip, P9222_VBAT_REG, &raw);
	ok = !ret && abs((int)raw - uv / 1000) <= P9222_VBAT_DIFF_MV;
	if (ok || last)
		dev_info(chip->dev, "battery voltage: receiver %u mV, gauge %d mV (%d)\n",
			 raw, uv / 1000, ret);
	return ok;
}

static int p9222_ap_write(struct p9222_wpc *chip)
{
	unsigned int now;
	int ret;

	ret = regmap_write(chip->regmap, P9222_AP_MODE_REG, chip->ap_m->mode);
	if (!ret)
		ret = regmap_read(chip->regmap, P9222_AP_MODE_REG, &now);
	if (!ret && now != chip->ap_m->mode) {
		dev_warn(chip->dev, "ap mode reads 0x%02x\n", now);
		ret = -EIO;
	}
	chip->ap_since = jiffies;
	return ret;
}

/* The next step of a change that is under way */
static void p9222_ap_continue(struct p9222_wpc *chip)
{
	const struct p9222_ap_mode *m = chip->ap_m;
	unsigned int vout, vrect;
	bool late;
	int ret;

	switch (chip->ap_step) {
	case P9222_AP_WAIT_VBAT:
		late = time_after(jiffies, chip->ap_since +
				  msecs_to_jiffies(P9222_VBAT_WAIT_MS));
		if (!p9222_vbat_fits(chip, late)) {
			if (!late)
				return;
			if (m->needs_vbat || !chip->ap_vrect) {
				p9222_ap_end(chip, -ERANGE);
				return;
			}
		}
		ret = p9222_ap_write(chip);
		if (ret)
			p9222_ap_end(chip, ret);
		else
			chip->ap_step = P9222_AP_CHECK_1S;
		return;
	case P9222_AP_CHECK_1S:
	case P9222_AP_CHECK_5S:
		ret = p9222_read_u16(chip, P9222_ADC_VOUT_REG, &vout);
		if (!ret)
			ret = p9222_read_u16(chip, P9222_ADC_VRECT_REG, &vrect);
		if (ret) {
			p9222_ap_end(chip, ret);
			return;
		}
		if (vout > P9222_AP_MODE_VOUT_MAX_MV) {
			p9222_ap_end(chip, -EOVERFLOW);
			return;
		}
		late = chip->ap_step == P9222_AP_CHECK_5S;
		if (time_before(jiffies, chip->ap_since +
				msecs_to_jiffies(late ? 5000 : 1000)))
			return;
		dev_info(chip->dev, "ap mode 0x%02x: after %d s Vout %u mV, Vrect %u mV\n",
			 m->mode, late ? 5 : 1, vout, vrect);
		if (!late)
			chip->ap_step = P9222_AP_CHECK_5S;
		else
			p9222_ap_end(chip, vout >= m->vout_min &&
				     vout < m->vout_max ? 0 : -ERANGE);
		return;
	default:
		return;
	}
}

/*
 * Lower the output voltage. Only known values, once per setting and time on the
 * pad, only from the default mode with a normal output or from a mode set here.
 * After a failure everything is put back. As the vendor, right after the id of
 * the pad is known; the output has to be up for a second.
 */
static void p9222_set_ap_mode(struct p9222_wpc *chip)
{
	unsigned int mode = READ_ONCE(ap_mode), old, vout, flags, key;
	const struct p9222_ap_mode *m = NULL;
	bool vbat = READ_ONCE(vbat_mon), vrect = READ_ONCE(vrect_set);
	int i, ret;

	if (chip->ap_step != P9222_AP_IDLE) {
		p9222_ap_continue(chip);
		return;
	}

	key = mode | vbat << 8 | vrect << 9;
	if (chip->ap_tried == key || (!mode && !chip->ap_now))
		return;
	for (i = 0; i < ARRAY_SIZE(p9222_ap_modes); i++)
		if (p9222_ap_modes[i].mode == mode)
			m = &p9222_ap_modes[i];
	if ((mode && !m) || chip->tx_id != P9222_AP_MODE_TX_ID ||
	    time_before(jiffies, chip->online_since +
			msecs_to_jiffies(P9222_AP_MODE_DELAY_MS)) ||
	    !p9222_may_write(chip))
		return;

	/* nothing written yet, so a failed read may be repeated */
	if (p9222_wait_idle(chip) ||
	    regmap_read(chip->regmap, P9222_AP_MODE_REG, &old) ||
	    regmap_read(chip->regmap, P9222_WPC_FLAG_REG, &flags) ||
	    p9222_read_u16(chip, P9222_ADC_VOUT_REG, &vout))
		return;

	chip->ap_tried = key;
	if (old != chip->ap_now || (flags & ~(P9222_WATCHDOG_DIS | P9222_VBAT_MONITORING)) ||
	    (!old && ((flags & P9222_VBAT_MONITORING) ||
		      vout < P9222_AP_MODE_VOUT_MIN_MV)) ||
	    vout > P9222_AP_MODE_VOUT_MAX_MV) {
		dev_warn(chip->dev, "ap mode left at 0x%02x (flags 0x%02x, Vout %u mV)\n",
			 old, flags, vout);
		WRITE_ONCE(ap_result, -EPERM);
		return;
	}

	WRITE_ONCE(ap_result, 0);
	chip->ap_flags = flags & ~P9222_VBAT_MONITORING;
	if (!m) {
		p9222_ap_undo(chip, chip->ap_flags);
		WRITE_ONCE(ap_result, 1);
		return;
	}
	chip->ap_m = m;
	chip->ap_vbat = vbat;
	chip->ap_vrect = vrect;
	ret = p9222_ap_prepare(chip);
	chip->ap_since = jiffies;
	if (!ret && vbat) {
		chip->ap_step = P9222_AP_WAIT_VBAT;
		return;
	}
	if (!ret)
		ret = p9222_ap_write(chip);
	if (ret)
		p9222_ap_end(chip, ret);
	else
		chip->ap_step = P9222_AP_CHECK_1S;
}

static void p9222_went_online(struct p9222_wpc *chip)
{
	unsigned int vout = 0, vrect = 0, flag = 0;
	u8 id[8], tx[2] = {};

	if (!chip->id_logged &&
	    !regmap_bulk_read(chip->regmap, P9222_CHIP_ID_L_REG, id, sizeof(id))) {
		dev_info(chip->dev,
			 "chip id 0x%04x rev 0x%02x customer 0x%02x OTP fw %04x.%04x\n",
			 get_unaligned_le16(&id[0]), id[2], id[3],
			 get_unaligned_le16(&id[4]), get_unaligned_le16(&id[6]));
		chip->id_ok = get_unaligned_le16(&id[0]) == P9222_CHIP_ID;
		chip->id_logged = true;
	}

	chip->online_since = jiffies;
	chip->next_kick = jiffies;
	chip->kick_stopped = false;
	chip->unsupervised = false;
	chip->kicks = 0;
	chip->rx_ids = 0;
	chip->next_rx_id = jiffies;
	chip->ap_tried = 0;
	chip->ap_now = P9222_AP_MODE_DEFAULT;
	chip->ap_step = P9222_AP_IDLE;
	WRITE_ONCE(ap_result, 0);

	p9222_read_u16(chip, P9222_ADC_VOUT_REG, &vout);
	p9222_read_u16(chip, P9222_ADC_VRECT_REG, &vrect);
	regmap_read(chip->regmap, P9222_WPC_FLAG_REG, &flag);
	regmap_bulk_read(chip->regmap, P9222_TX_DATA_REG, tx, sizeof(tx));
	chip->tx_id = tx[0] == P9222_TX_DATA_TX_ID ? tx[1] : 0;
	dev_info(chip->dev, "on wireless charger (Vout %u mV, Vrect %u mV, TX id 0x%02x, watchdog %s)\n",
		 vout, vrect, chip->tx_id,
		 flag & P9222_WATCHDOG_DIS ? "off" : "on");
}

/* Debug aid only: warn once if det-gpios persistently disagrees. */
static void p9222_check_det(struct p9222_wpc *chip)
{
	int det;

	if (!chip->det_gpio || chip->det_warned ||
	    time_before(jiffies, READ_ONCE(chip->fast_until)))
		return;

	det = gpiod_get_value_cansleep(chip->det_gpio);
	if (det < 0)
		return;

	if (!!det == chip->online) {
		chip->det_mismatch = 0;
		return;
	}

	if (++chip->det_mismatch < P9222_DET_MISMATCH_WARN)
		return;

	chip->det_warned = true;
	dev_warn(chip->dev,
		 "det-gpios says %s but chip output is %s: check det-gpios (vendor: low = on pad) and reg\n",
		 det ? "on pad" : "off pad", chip->online ? "up" : "down/no answer");
}

static void p9222_work(struct work_struct *work)
{
	struct p9222_wpc *chip = container_of(to_delayed_work(work),
					      struct p9222_wpc, work);
	bool changed = false;
	unsigned int delay;

	if (p9222_output_up(chip)) {
		chip->misses = 0;
		if (!chip->online) {
			p9222_went_online(chip);
			WRITE_ONCE(chip->online, true);
			changed = true;
		}
		p9222_set_ap_mode(chip);
		p9222_send_rx_id(chip);
		p9222_kick_watchdog(chip);
	} else if (chip->online && ++chip->misses >= P9222_OFF_MISSES) {
		chip->misses = 0;
		WRITE_ONCE(chip->online, false);
		changed = true;
		dev_info(chip->dev, "left wireless charger after %u s, %u kicks, %u ids\n",
			 jiffies_to_msecs(jiffies - chip->online_since) / 1000,
			 chip->kicks, chip->rx_ids);
	}

	if (changed)
		power_supply_changed(chip->psy);

	p9222_check_det(chip);

	if (chip->misses || chip->ap_step != P9222_AP_IDLE ||
	    time_before(jiffies, READ_ONCE(chip->fast_until)) ||
	    (chip->online && !chip->kick_stopped && READ_ONCE(rx_id) &&
	     chip->tx_id && chip->rx_ids < READ_ONCE(rx_id_count)))
		delay = P9222_FAST_POLL_MS;
	else
		delay = max(READ_ONCE(poll_ms), P9222_FAST_POLL_MS);

	/* queue_, not mod_: keep an immediate kick that raced with us */
	queue_delayed_work(system_freezable_wq, &chip->work,
			   msecs_to_jiffies(delay));
}

static void p9222_kick(struct p9222_wpc *chip)
{
	WRITE_ONCE(chip->fast_until,
		   jiffies + msecs_to_jiffies(P9222_FAST_WINDOW_MS));
	mod_delayed_work(system_freezable_wq, &chip->work, 0);
}

/* Both det and chip INT: no I2C here, the (freezable) work does it. */
static irqreturn_t p9222_irq(int irq, void *data)
{
	p9222_kick(data);
	return IRQ_HANDLED;
}

static enum power_supply_property p9222_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static int p9222_get_property(struct power_supply *psy,
			      enum power_supply_property psp,
			      union power_supply_propval *val)
{
	struct p9222_wpc *chip = power_supply_get_drvdata(psy);
	bool online = READ_ONCE(chip->online);
	unsigned int raw;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = online;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		if (!online) {
			val->intval = 0;
			return 0;
		}
		if (p9222_read_u16(chip, P9222_ADC_VOUT_REG, &raw))
			return -ENODATA;
		val->intval = raw * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (!online) {
			val->intval = 0;
			return 0;
		}
		/* vendor reports this raw as mA (its "ibuck" sysfs subtracts 12) */
		if (p9222_read_u16(chip, P9222_ADC_IOUT_REG, &raw))
			return -ENODATA;
		val->intval = raw * 1000;
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "P9222";
		return 0;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "IDT";
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc p9222_psy_desc = {
	.name = "p9222-wireless",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = p9222_props,
	.num_properties = ARRAY_SIZE(p9222_props),
	.get_property = p9222_get_property,
};

static char *p9222_supplied_to[] = {
	P9222_CHARGER,
	"battery",
};

static const struct regmap_config p9222_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0xffff,
	.cache_type = REGCACHE_NONE,
};

/* Optional GPIO: a broken/missing one must not stop the driver. */
static struct gpio_desc *p9222_get_gpio(struct device *dev, const char *con,
					enum gpiod_flags flags)
{
	struct gpio_desc *desc = devm_gpiod_get_optional(dev, con, flags);

	if (!IS_ERR(desc))
		return desc;

	if (PTR_ERR(desc) == -EPROBE_DEFER)
		return desc;

	dev_warn(dev, "ignoring %s-gpios: %pe\n", con, desc);
	return NULL;
}

static int p9222_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config cfg = {};
	struct p9222_wpc *chip;
	int irq, ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = dev;
	i2c_set_clientdata(client, chip);

	chip->regmap = devm_regmap_init_i2c(client, &p9222_regmap_config);
	if (IS_ERR(chip->regmap))
		return dev_err_probe(dev, PTR_ERR(chip->regmap),
				     "failed to init regmap\n");

	/* WPC_EN, high = receiver off. The bootloader leaves it driven low. */
	chip->en_gpio = p9222_get_gpio(dev, "enable", GPIOD_ASIS);
	if (IS_ERR(chip->en_gpio))
		return PTR_ERR(chip->en_gpio);
	if (chip->en_gpio && gpiod_get_raw_value_cansleep(chip->en_gpio))
		dev_warn(dev, "enable-gpios is high, the receiver is off\n");

	chip->det_gpio = p9222_get_gpio(dev, "det", GPIOD_IN);
	if (IS_ERR(chip->det_gpio))
		return PTR_ERR(chip->det_gpio);

	cfg.drv_data = chip;
	cfg.fwnode = dev_fwnode(dev);
	cfg.supplied_to = p9222_supplied_to;
	cfg.num_supplicants = ARRAY_SIZE(p9222_supplied_to);

	chip->psy = devm_power_supply_register(dev, &p9222_psy_desc, &cfg);
	if (IS_ERR(chip->psy))
		return dev_err_probe(dev, PTR_ERR(chip->psy),
				     "failed to register power supply\n");

	/* After the psy (cancelled before it goes), before the IRQs */
	ret = devm_delayed_work_autocancel(dev, &chip->work, p9222_work);
	if (ret)
		return ret;

	if (chip->det_gpio) {
		unsigned long both = IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING;

		irq = gpiod_to_irq(chip->det_gpio);
		if (irq > 0) {
			ret = devm_request_any_context_irq(dev, irq, p9222_irq, both,
							   "p9222-det", chip);
			if (ret < 0)
				dev_warn(dev, "det irq %d: %d, polling\n", irq, ret);
			else
				chip->det_irq = irq;
		} else {
			dev_warn(dev, "det-gpios has no irq (%d), polling\n", irq);
		}
	}

	if (client->irq > 0) {
		/*
		 * Forced falling edge: the interrupt is not acknowledged and
		 * the line stays low, so it comes once per power-up.
		 */
		ret = devm_request_any_context_irq(dev, client->irq, p9222_irq,
						   IRQF_TRIGGER_FALLING,
						   "p9222-int", chip);
		if (ret < 0)
			dev_warn(dev, "int irq %d: %d, polling\n", client->irq, ret);
		else
			chip->int_irq = client->irq;
	}

	/* Putting the watch on the pad wakes it, as on the vendor kernel */
	if (chip->det_irq > 0) {
		ret = devm_device_init_wakeup(dev);
		if (ret)
			dev_warn(dev, "cannot enable wakeup: %d\n", ret);
	}

	dev_info(dev, "det %s (irq %d), int irq %d, enable %s, poll %u ms, kick every %u ms\n",
		 chip->det_gpio ? "gpio" : "none", chip->det_irq,
		 chip->int_irq, chip->en_gpio ? "gpio" : "none", poll_ms,
		 kick_ms);

	p9222_kick(chip);
	return 0;
}

static int p9222_suspend(struct device *dev)
{
	struct p9222_wpc *chip = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&chip->work);

	if (chip->det_irq > 0 && device_may_wakeup(dev))
		chip->det_wake = !enable_irq_wake(chip->det_irq);

	return 0;
}

static int p9222_resume(struct device *dev)
{
	struct p9222_wpc *chip = dev_get_drvdata(dev);

	if (chip->det_wake) {
		disable_irq_wake(chip->det_irq);
		chip->det_wake = false;
	}

	/* we may have been put on / taken off the pad while asleep */
	p9222_kick(chip);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(p9222_pm_ops, p9222_suspend, p9222_resume);

static const struct of_device_id p9222_of_match[] = {
	{ .compatible = "idt,p9222" },
	{ .compatible = "p9222,i2c" },	/* Samsung vendor DT */
	{ }
};
MODULE_DEVICE_TABLE(of, p9222_of_match);

static const struct i2c_device_id p9222_i2c_id[] = {
	{ "p9222" },
	{ "p9222-charger" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, p9222_i2c_id);

static struct i2c_driver p9222_driver = {
	.driver = {
		.name = "p9222-wireless",
		.of_match_table = p9222_of_match,
		.pm = pm_sleep_ptr(&p9222_pm_ops),
	},
	.probe = p9222_probe,
	.id_table = p9222_i2c_id,
};
module_i2c_driver(p9222_driver);

MODULE_DESCRIPTION("IDT P9222 wireless power receiver (online detection)");
MODULE_AUTHOR("Samsung Electronics");
MODULE_LICENSE("GPL");
