// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Samsung S2MPW03 PMIC charger driver, including the RID (resistor ID)
 * cable detection that Samsung's vendor kernel does in its "MUIC" helper.
 *
 * Ported from Samsung's 5.15 vendor kernel of the Galaxy Watch FE
 * (SM-R861, "lucky7"): drivers/battery/charger/s2mpw03/s2mpw03_charger.[ch]
 * and drivers/battery/charger/s2mpw03/s2mpw03_muic.c. The Samsung battery
 * framework (sec_battery, sb_vote, muic_notifier) is not ported. This driver
 * programs the charger on its own and exposes a plain power_supply.
 *
 * Copyright (C) 2015 Samsung Electronics
 * Developed by Nguyen Tien Dat <tiendat.nt@samsung.com>
 *
 * Power supply "s2mpw03-charger", type USB (for mce and usb-moded):
 *   online  charger input valid (PMIC STATUS1 ACOKB low and CHG STATUS1
 *           ACOK set) and the "p9222-wireless" supply is not online. The
 *           wireless receiver feeds the same charger input, so this split
 *           lets userspace tell wired USB (test pads) from the pad.
 *   status  real charge state of the charger. It does NOT follow the
 *           wired/wireless split: the fuel gauge driver reads it to build
 *           the battery status, also on the wireless pad.
 *   health, charge_type, constant_charge_current(_max),
 *   constant_charge_voltage(_max), charge_term_current.
 *   The three settings are writable (clamped to the *_max limits).
 *   There is no input current limit register in the vendor driver, so no
 *   input_current_limit property.
 *
 * Optional properties of the DT child node "samsung,s2mpw03-charger"
 * (the driver works without a node, with the defaults below):
 *   constant-charge-current-max-microamp  fast charge current to program,
 *        also the limit for sysfs writes. Default: keep what the bootloader
 *        left in the chip, lowered to 250000 if it is above that (GUESS).
 *   constant-charge-voltage-max-microvolt  float voltage to program, also
 *        the sysfs limit. Range 4050000..4450000. Default: keep the chip's
 *        value, lowered to 4400000 if it is above that (GUESS).
 *   battery,chg_float_voltage  vendor name of the above, in mV.
 *   charge-term-current-microamp  top-off (EOC) current, 10000..60000.
 *        Default: keep the chip's value.
 *
 * Register writes (CHG block), at probe and again on every charger input
 * attach (sec_battery reprograms the charger on every cable attach too):
 *   CTRL11 0x16 bit6   = 1  NO_TIMEOUT_30M_TM, top-off timer off (vendor init)
 *   CTRL8  0x13 bit0   = 0  charger watchdog off (vendor init; nothing would
 *                           kick it and charging would stop)
 *   CTRL7  0x12 bit3   = 1  MRST_EN, manual reset enable (vendor init)
 *   CTRL5  0x10 [3:2]  = 2  MIVR 4.6 V (vendor, on every charging cable)
 *   CTRL2  0x0d [5:0]       float voltage: only from DT/sysfs or the cap
 *   CTRL8 [6:4], CTRL3 bit1, CTRL4 [3:1]  fast charge current: same
 *   CTRL5  0x10 [7:4]       top-off current: only from DT/sysfs
 *   CTRL1  0x0c bit7   = 1  EN_CHG
 * At runtime: CTRL1 EN_CHG off/100 ms/on when the fast charge timer expired
 * (vendor tmrout ISR), EN_CHG on if it is found off while input is present,
 * EN_CHG on at remove/shutdown (vendor shutdown). OTP/trim registers, the
 * ship mode registers and CHG_SET4 (IN2BAT) are never written.
 *
 * Interrupts are optional: every IRQ only schedules the poll work, which
 * reads the status registers every 5 s anyway.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/mfd/s2mpw03.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

/* CHG block registers (vendor s2mpw03_charger.h) */
#define S2MPW03C_REG_STATUS1		0x08
#define S2MPW03C_REG_STATUS2		0x09
#define S2MPW03C_REG_STATUS3		0x0a
#define S2MPW03C_REG_STATUS4		0x0b
#define S2MPW03C_REG_CTRL1		0x0c
#define S2MPW03C_REG_CTRL2		0x0d
#define S2MPW03C_REG_CTRL3		0x0e
#define S2MPW03C_REG_CTRL4		0x0f
#define S2MPW03C_REG_CTRL5		0x10
#define S2MPW03C_REG_CTRL7		0x12
#define S2MPW03C_REG_CTRL8		0x13
#define S2MPW03C_REG_CTRL11		0x16
#define S2MPW03C_REG_CTRL12		0x17

/* snapshot of STATUS1 .. CTRL12, read with two 8 byte bulk reads */
#define S2MPW03C_SNAP_FIRST		S2MPW03C_REG_STATUS1
#define S2MPW03C_SNAP_LEN		(S2MPW03C_REG_CTRL12 - S2MPW03C_SNAP_FIRST + 1)
#define S2MPW03C_BULK_MAX		8
#define SNAP(s, reg)			((s)[(reg) - S2MPW03C_SNAP_FIRST])

/* STATUS1 */
#define STATUS1_RE_CHG			BIT(0)
#define STATUS1_CHG_DONE		BIT(1)
#define STATUS1_TOP_OFF			BIT(2)
#define STATUS1_PRE_CHG			BIT(3)
#define STATUS1_CHG_STS			BIT(4)
#define STATUS1_CIN2BAT			BIT(5)
#define STATUS1_CHGVINOVP		BIT(6)
#define STATUS1_ACOK			BIT(7)
/* STATUS2 */
#define STATUS2_TMROUT			BIT(2)
#define STATUS2_A2D_CHGINOK		BIT(6)
#define STATUS2_DET_BAT			BIT(7)
/* STATUS3 */
#define STATUS3_CV_OK			BIT(6)
/* STATUS4: RID detection */
#define STATUS4_JIGON			BIT(0)
#define STATUS4_RID_ATTACH		BIT(1)
#define STATUS4_FACT_LEAKAGE		BIT(2)
#define STATUS4_UART_BOOT_ON		BIT(3)	/* 619k */
#define STATUS4_UART_BOOT_OFF		BIT(4)	/* 523k */
#define STATUS4_USB_BOOT_ON		BIT(5)	/* 301k */
#define STATUS4_USB_BOOT_OFF		BIT(6)	/* 255k */
#define STATUS4_UART_CABLE		BIT(7)	/* 150k, vendor: USB */
#define STATUS4_RID_USB			(STATUS4_UART_CABLE | STATUS4_USB_BOOT_ON | \
					 STATUS4_USB_BOOT_OFF)
#define STATUS4_RID_UART		(STATUS4_UART_BOOT_ON | STATUS4_UART_BOOT_OFF)
/* CTRL1 */
#define CTRL1_EN_CHG			BIT(7)
/* CTRL2 */
#define CTRL2_CV_SEL			GENMASK(5, 0)
/* CTRL3 */
#define CTRL3_FORCED_ADD_ON		BIT(1)
/* CTRL4 */
#define CTRL4_T_ADD			GENMASK(3, 1)
/* CTRL5 */
#define CTRL5_EOC_I_SEL			GENMASK(7, 4)
#define CTRL5_IVR_V_SEL			GENMASK(3, 2)
/* CTRL7 */
#define CTRL7_MRST_EN			BIT(3)
/* CTRL8 */
#define CTRL8_WDT_EN			BIT(0)
#define CTRL8_CC_SEL			GENMASK(6, 4)
/* CTRL11 */
#define CTRL11_NO_TIMEOUT_30M_TM	BIT(6)

/* MIVR (CTRL5 IVR_V_SEL): 0 = 4.2 V, 1 = 4.4 V, 2 = 4.6 V, 3 = 4.8 V */
#define S2MPW03C_MIVR_4600MV		2

/* float voltage: 4.05 V + n * 12.5 mV, vendor clamps to 4.05 .. 4.45 V */
#define S2MPW03C_CV_MIN_UV		4050000
#define S2MPW03C_CV_MAX_UV		4450000
#define S2MPW03C_CV_STEP_UV		12500

/* fast charge: base current plus "additional" (n + 1) / 8 of it */
static const int s2mpw03c_cc_base_ma[8] = { 35, 75, 150, 175, 200, 250, 300, 350 };
#define S2MPW03C_CC_MIN_UA		35000
#define S2MPW03C_CC_MAX_UA		700000

/* top-off (EOC) current table of the vendor driver (0..11, above: 60 mA) */
static const int s2mpw03c_eoc_ma[12] = { 10, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60 };
#define S2MPW03C_EOC_MIN_UA		10000
#define S2MPW03C_EOC_MAX_UA		60000

/*
 * Safety caps applied when no value is given in DT: SM-R861 has a 247 mAh
 * Li-ion cell (3.85-3.88 V nominal). GUESS: ~1C and 4.40 V. The real values
 * come from the board DT of the vendor kernel, which is not available.
 */
#define S2MPW03C_CC_LIMIT_DEFAULT_UA	250000	/* GUESS / TODO live-dt */
#define S2MPW03C_CV_LIMIT_DEFAULT_UV	4400000	/* GUESS / TODO live-dt */

#define S2MPW03C_POLL_MS		5000	/* GUESS: no IRQ may ever arrive */
#define S2MPW03C_FIRST_POLL_MS		1000
#define S2MPW03C_IRQ_DEBOUNCE_MS	100	/* vendor: 0..150 ms */
#define S2MPW03C_OVP_DEBOUNCE		3	/* vendor HEALTH_DEBOUNCE_CNT */

#define S2MPW03C_WIRELESS_PSY		"p9222-wireless"

struct s2mpw03_charger {
	struct device *dev;
	struct regmap *chg;
	struct regmap *pmic;
	struct power_supply *psy;
	struct delayed_work work;
	struct mutex lock;
	bool stopping;

	/* requested settings, 0 = keep the chip's value */
	u32 cc_ua;
	u32 cv_uv;
	u32 term_ua;
	/* safety caps / sysfs write limits */
	u32 cc_limit_ua;
	u32 cv_limit_uv;

	/* state from the last successful poll */
	bool valid;
	u8 snap[S2MPW03C_SNAP_LEN];
	bool input;
	bool wireless;
	bool online;
	int status;
	int health;
	int charge_type;
	int ovp_cnt;
	bool tmrout_handled;

	unsigned long irq_kick;
	int irq_acokf;
	int irq_acokr;
	bool wake_acokf;
	bool wake_acokr;
};

static const char * const s2mpw03c_irq_names[] = {
	"acokr", "acokf", "chgvin", "chgvinovp", "rechg", "chgdone", "topoff",
	"chgsts", "tmrout", "batdet", "jigon", "rid-attach", "usb-boot-on",
	"usb-boot-off", "uart-boot-on", "uart-boot-off", "uart-cable",
};

static char *s2mpw03c_supplied_to[] = {
	"battery",
};

static int s2mpw03c_update_bits(struct s2mpw03_charger *chg, unsigned int reg,
				unsigned int mask, unsigned int val)
{
	int ret = regmap_update_bits(chg->chg, reg, mask, val);

	if (ret)
		dev_err_ratelimited(chg->dev, "CHG 0x%02x update failed: %d\n",
				    reg, ret);
	return ret;
}

static int s2mpw03c_read(struct s2mpw03_charger *chg, unsigned int reg,
			 unsigned int *val)
{
	int ret = regmap_read(chg->chg, reg, val);

	if (ret)
		dev_err_ratelimited(chg->dev, "CHG 0x%02x read failed: %d\n",
				    reg, ret);
	return ret;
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
	if (ret)
		dev_err_ratelimited(chg->dev, "CHG status read failed: %d\n", ret);
	return ret;
}

/* register <-> value conversions (vendor formulas) */
static int s2mpw03c_cv_uv(u8 ctrl2)
{
	return S2MPW03C_CV_MIN_UV + FIELD_GET(CTRL2_CV_SEL, ctrl2) * S2MPW03C_CV_STEP_UV;
}

static int s2mpw03c_cc_ua(u8 ctrl3, u8 ctrl4, u8 ctrl8)
{
	int fcc = s2mpw03c_cc_base_ma[FIELD_GET(CTRL8_CC_SEL, ctrl8)];

	if (ctrl3 & CTRL3_FORCED_ADD_ON)
		fcc += fcc * (FIELD_GET(CTRL4_T_ADD, ctrl4) + 1) * 1000 / 8000;
	return fcc * 1000;
}

static int s2mpw03c_term_ua(u8 ctrl5)
{
	unsigned int idx = FIELD_GET(CTRL5_EOC_I_SEL, ctrl5);

	return s2mpw03c_eoc_ma[min_t(unsigned int, idx, 11)] * 1000;
}

/* lock held for all the setters */
static void s2mpw03c_set_cv(struct s2mpw03_charger *chg, u32 uv)
{
	unsigned int sel;

	uv = clamp_t(u32, uv, S2MPW03C_CV_MIN_UV, S2MPW03C_CV_MAX_UV);
	sel = (uv - S2MPW03C_CV_MIN_UV) / S2MPW03C_CV_STEP_UV;
	dev_dbg(chg->dev, "float voltage %u uV (sel 0x%02x)\n", uv, sel);
	s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL2, CTRL2_CV_SEL,
			     FIELD_PREP(CTRL2_CV_SEL, sel));
}

/*
 * Vendor s2mpw03_make_current_table() + s2mpw03_find_current_data(): the
 * largest reachable current <= request (at least 35 mA); on equal values
 * the higher base current without "additional" path wins.
 */
static void s2mpw03c_set_cc(struct s2mpw03_charger *chg, u32 ua)
{
	int target = ua / 1000, best = -1, best_sel = 0, best_add = 0;
	int sel, add, cur;

	for (sel = 0; sel < ARRAY_SIZE(s2mpw03c_cc_base_ma); sel++) {
		for (add = 0; add <= 8; add++) {
			cur = s2mpw03c_cc_base_ma[sel] +
			      s2mpw03c_cc_base_ma[sel] * 1000 * add / 8000;
			if (cur <= target && cur >= best) {
				best = cur;
				best_sel = sel;
				best_add = add;
			}
		}
	}
	if (best < 0) {
		best = s2mpw03c_cc_base_ma[0];
		best_sel = 0;
		best_add = 0;
	}

	dev_dbg(chg->dev, "fast charge current %d mA (sel %d, add %d)\n",
		best, best_sel, best_add);

	/* vendor order: additional path off, base current, then add */
	s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL3, CTRL3_FORCED_ADD_ON, 0);
	s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL8, CTRL8_CC_SEL,
			     FIELD_PREP(CTRL8_CC_SEL, best_sel));
	if (best_add) {
		s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL4, CTRL4_T_ADD,
				     FIELD_PREP(CTRL4_T_ADD, best_add - 1));
		s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL3, CTRL3_FORCED_ADD_ON,
				     CTRL3_FORCED_ADD_ON);
	}
}

static void s2mpw03c_set_term(struct s2mpw03_charger *chg, u32 ua)
{
	unsigned int ma = ua / 1000, sel;

	if (ma < 10)
		sel = 0;
	else if (ma > 60)
		sel = 0x0b;
	else
		sel = ma / 5 - 1;
	dev_dbg(chg->dev, "top-off current %u mA (sel 0x%x)\n", ma, sel);
	s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL5, CTRL5_EOC_I_SEL,
			     FIELD_PREP(CTRL5_EOC_I_SEL, sel));
}

static void s2mpw03c_apply_cv(struct s2mpw03_charger *chg)
{
	unsigned int ctrl2;
	int cur;

	if (chg->cv_uv) {
		s2mpw03c_set_cv(chg, chg->cv_uv);
		return;
	}
	if (s2mpw03c_read(chg, S2MPW03C_REG_CTRL2, &ctrl2))
		return;
	cur = s2mpw03c_cv_uv(ctrl2);
	if (cur > chg->cv_limit_uv) {
		dev_warn(chg->dev, "float voltage %d uV above cap, lowering to %u uV\n",
			 cur, chg->cv_limit_uv);
		s2mpw03c_set_cv(chg, chg->cv_limit_uv);
	}
}

static void s2mpw03c_apply_cc(struct s2mpw03_charger *chg)
{
	unsigned int ctrl3, ctrl4, ctrl8;
	int cur;

	if (chg->cc_ua) {
		s2mpw03c_set_cc(chg, chg->cc_ua);
		return;
	}
	if (s2mpw03c_read(chg, S2MPW03C_REG_CTRL3, &ctrl3) ||
	    s2mpw03c_read(chg, S2MPW03C_REG_CTRL4, &ctrl4) ||
	    s2mpw03c_read(chg, S2MPW03C_REG_CTRL8, &ctrl8))
		return;
	cur = s2mpw03c_cc_ua(ctrl3, ctrl4, ctrl8);
	if (cur > chg->cc_limit_ua) {
		dev_warn(chg->dev, "charge current %d uA above cap, lowering to %u uA\n",
			 cur, chg->cc_limit_ua);
		s2mpw03c_set_cc(chg, chg->cc_limit_ua);
	}
}

/* vendor s2mpw03_chg_init() + what sec_battery sets on cable attach */
static void s2mpw03c_init_hw(struct s2mpw03_charger *chg)
{
	/* top-off timer disable 0x16[6] = 1 */
	s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL11, CTRL11_NO_TIMEOUT_30M_TM,
			     CTRL11_NO_TIMEOUT_30M_TM);
	/* watchdog timer disable */
	s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL8, CTRL8_WDT_EN, 0);
	/* manual reset enable */
	s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL7, CTRL7_MRST_EN, CTRL7_MRST_EN);
	/* input voltage regulation 4.6 V (vendor ENABLE_MIVR) */
	s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL5, CTRL5_IVR_V_SEL,
			     FIELD_PREP(CTRL5_IVR_V_SEL, S2MPW03C_MIVR_4600MV));

	s2mpw03c_apply_cv(chg);
	s2mpw03c_apply_cc(chg);
	if (chg->term_ua)
		s2mpw03c_set_term(chg, chg->term_ua);

	s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL1, CTRL1_EN_CHG, CTRL1_EN_CHG);
}

static bool s2mpw03c_wireless_online(void)
{
	union power_supply_propval val = {};
	struct power_supply *wpc;
	int ret;

	wpc = power_supply_get_by_name(S2MPW03C_WIRELESS_PSY);
	if (!wpc)
		return false;
	ret = power_supply_get_property(wpc, POWER_SUPPLY_PROP_ONLINE, &val);
	power_supply_put(wpc);

	return !ret && val.intval > 0;
}

static const char *s2mpw03c_rid_name(u8 sts4)
{
	/* same priority as vendor s2mpw03_check_muic_attached_dev() */
	if (sts4 & STATUS4_UART_CABLE)
		return "150k (USB/UART cable, vendor: USB)";
	if (sts4 & STATUS4_USB_BOOT_ON)
		return "301k (JIG USB ON)";
	if (sts4 & STATUS4_USB_BOOT_OFF)
		return "255k (JIG USB OFF)";
	if (sts4 & STATUS4_UART_BOOT_ON)
		return "619k (JIG UART ON)";
	if (sts4 & STATUS4_UART_BOOT_OFF)
		return "523k (JIG UART OFF)";
	if (sts4 & STATUS4_FACT_LEAKAGE)
		return "factory leakage";
	if (sts4 & (STATUS4_RID_ATTACH | STATUS4_JIGON))
		return "unknown";
	return "open";
}

static void s2mpw03c_log_cable(struct s2mpw03_charger *chg, bool input,
			       bool wireless, u8 sts1, u8 sts4, int pmic_sts1)
{
	const char *cable;

	if (input) {
		if (sts4 & STATUS4_RID_USB)
			cable = "USB (RID)";
		else if (sts4 & STATUS4_RID_UART)
			cable = "UART jig with VBUS";
		else if (wireless)
			cable = "wireless pad";
		else
			cable = "VBUS without RID (USB/TA)";
	} else if (sts4 & (STATUS4_RID_USB | STATUS4_RID_UART)) {
		cable = "jig without VBUS";
	} else {
		cable = "none";
	}

	dev_info(chg->dev,
		 "cable: %s, RID %s (CHG STATUS1 0x%02x STATUS4 0x%02x, PMIC STATUS1 0x%02x)\n",
		 cable, s2mpw03c_rid_name(sts4), sts1, sts4, pmic_sts1);
}

/*
 * Read the hardware, handle attach / timer expiry and update the cached
 * state. Returns true if a property userspace cares about changed.
 */
static bool s2mpw03c_update(struct s2mpw03_charger *chg)
{
	bool wireless = s2mpw03c_wireless_online();	/* never under our lock */
	u8 snap[S2MPW03C_SNAP_LEN];
	unsigned int pmic_sts1 = 0;
	bool pmic_ok, input, online, changed = false;
	u8 s1, s2, s3, s4, ctrl1;
	int status, health, ctype;

	mutex_lock(&chg->lock);

	if (s2mpw03c_read_snap(chg, snap))
		goto out;

	pmic_ok = !regmap_read(chg->pmic, S2MPW03_PMIC_REG_STATUS1, &pmic_sts1);
	if (!pmic_ok)
		dev_err_ratelimited(chg->dev, "PMIC STATUS1 read failed\n");

	s1 = SNAP(snap, S2MPW03C_REG_STATUS1);
	s4 = SNAP(snap, S2MPW03C_REG_STATUS4);

	/* ACOKB is active low; without it fall back to the charger's ACOK */
	input = (s1 & STATUS1_ACOK) &&
		(!pmic_ok || !(pmic_sts1 & S2MPW03_STATUS1_ACOKB));

	if (!chg->valid || s4 != SNAP(chg->snap, S2MPW03C_REG_STATUS4) ||
	    input != chg->input || wireless != chg->wireless)
		s2mpw03c_log_cable(chg, input, wireless, s1, s4,
				   pmic_ok ? (int)pmic_sts1 : -1);

	/* input attached: (re)program, like sec_battery on cable attach */
	if (input && chg->valid && !chg->input) {
		s2mpw03c_init_hw(chg);
		if (s2mpw03c_read_snap(chg, snap))
			goto out;
	}

	s1 = SNAP(snap, S2MPW03C_REG_STATUS1);
	s2 = SNAP(snap, S2MPW03C_REG_STATUS2);
	s3 = SNAP(snap, S2MPW03C_REG_STATUS3);
	s4 = SNAP(snap, S2MPW03C_REG_STATUS4);
	ctrl1 = SNAP(snap, S2MPW03C_REG_CTRL1);

	/* fast charge timer expired: vendor s2mpw03_tmrout_isr() */
	if (input && (s2 & STATUS2_TMROUT)) {
		if (!chg->tmrout_handled) {
			dev_warn(chg->dev, "fast charge timer expired, restarting charging\n");
			s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL1, CTRL1_EN_CHG, 0);
			msleep(100);
			s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL1, CTRL1_EN_CHG,
					     CTRL1_EN_CHG);
			ctrl1 |= CTRL1_EN_CHG;
			chg->tmrout_handled = true;
		}
	} else {
		chg->tmrout_handled = false;
	}

	/* nobody else manages EN_CHG here: keep charging enabled on input */
	if (input && !(ctrl1 & CTRL1_EN_CHG)) {
		dev_warn_ratelimited(chg->dev, "charging was disabled, enabling it\n");
		if (!s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL1, CTRL1_EN_CHG,
					  CTRL1_EN_CHG))
			ctrl1 |= CTRL1_EN_CHG;
	}
	SNAP(snap, S2MPW03C_REG_CTRL1) = ctrl1;

	/*
	 * Vendor s2mpw03_get_charging_status(): FULL on TOP_OFF + CV_OK,
	 * CHARGING on input. CHG_DONE (only after the 30 min top-off timer,
	 * which is disabled) is reported as FULL here, not NOT_CHARGING. GUESS
	 */
	if (!input)
		status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if ((s1 & STATUS1_TOP_OFF) && (s3 & STATUS3_CV_OK))
		status = POWER_SUPPLY_STATUS_FULL;
	else if (s1 & STATUS1_CHG_DONE)
		status = POWER_SUPPLY_STATUS_FULL;
	else if (!(ctrl1 & CTRL1_EN_CHG))
		status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	else
		status = POWER_SUPPLY_STATUS_CHARGING;

	/* vendor s2mpw03_get_charging_health(), with a working debounce */
	if (s1 & STATUS1_ACOK) {
		chg->ovp_cnt = 0;
		health = POWER_SUPPLY_HEALTH_GOOD;
	} else if ((s1 & STATUS1_CHGVINOVP) && (s1 & STATUS1_CIN2BAT)) {
		if (chg->ovp_cnt < S2MPW03C_OVP_DEBOUNCE)
			chg->ovp_cnt++;
		health = chg->ovp_cnt >= S2MPW03C_OVP_DEBOUNCE ?
			 POWER_SUPPLY_HEALTH_OVERVOLTAGE : POWER_SUPPLY_HEALTH_GOOD;
	} else {
		chg->ovp_cnt = 0;
		health = POWER_SUPPLY_HEALTH_GOOD;
	}

	if (status == POWER_SUPPLY_STATUS_CHARGING || status == POWER_SUPPLY_STATUS_FULL)
		ctype = (s1 & STATUS1_PRE_CHG) ? POWER_SUPPLY_CHARGE_TYPE_TRICKLE :
						 POWER_SUPPLY_CHARGE_TYPE_FAST;
	else
		ctype = POWER_SUPPLY_CHARGE_TYPE_NONE;

	online = input && !wireless;

	if (!chg->valid || status != chg->status)
		dev_info(chg->dev, "status %d -> %d (STATUS1-4 %*ph, CTRL1 0x%02x)\n",
			 chg->valid ? chg->status : -1, status, 4, snap, ctrl1);

	changed = !chg->valid || online != chg->online || status != chg->status ||
		  health != chg->health || ctype != chg->charge_type;

	memcpy(chg->snap, snap, sizeof(chg->snap));
	chg->input = input;
	chg->wireless = wireless;
	chg->online = online;
	chg->status = status;
	chg->health = health;
	chg->charge_type = ctype;
	chg->valid = true;
out:
	mutex_unlock(&chg->lock);
	return changed;
}

static void s2mpw03c_kick(struct s2mpw03_charger *chg, unsigned int delay_ms)
{
	if (READ_ONCE(chg->stopping))
		return;
	mod_delayed_work(system_freezable_wq, &chg->work,
			 msecs_to_jiffies(delay_ms));
}

static void s2mpw03c_work(struct work_struct *work)
{
	struct s2mpw03_charger *chg = container_of(to_delayed_work(work),
						   struct s2mpw03_charger, work);

	if (s2mpw03c_update(chg))
		power_supply_changed(chg->psy);

	/* does not shorten a quicker run already queued by an IRQ */
	if (!READ_ONCE(chg->stopping))
		queue_delayed_work(system_freezable_wq, &chg->work,
				   msecs_to_jiffies(S2MPW03C_POLL_MS));
}

static irqreturn_t s2mpw03c_irq(int irq, void *data)
{
	struct s2mpw03_charger *chg = data;

	dev_dbg(chg->dev, "irq %d\n", irq);
	pm_wakeup_event(chg->dev, 1000);

	/* shorten the poll delay, but never keep pushing it out in an IRQ storm */
	if (time_after(jiffies, READ_ONCE(chg->irq_kick) +
		       msecs_to_jiffies(S2MPW03C_IRQ_DEBOUNCE_MS))) {
		WRITE_ONCE(chg->irq_kick, jiffies);
		s2mpw03c_kick(chg, S2MPW03C_IRQ_DEBOUNCE_MS);
	}

	return IRQ_HANDLED;
}

static void s2mpw03c_external_power_changed(struct power_supply *psy)
{
	/* e.g. the wireless receiver, if it lists us in its supplied_to */
	s2mpw03c_kick(power_supply_get_drvdata(psy), 0);
}

static enum power_supply_property s2mpw03c_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static int s2mpw03c_get_property(struct power_supply *psy,
				 enum power_supply_property psp,
				 union power_supply_propval *val)
{
	struct s2mpw03_charger *chg = power_supply_get_drvdata(psy);
	int ret = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "S2MPW03";
		return 0;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Samsung";
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = chg->cc_limit_ua;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = chg->cv_limit_uv;
		return 0;
	default:
		break;
	}

	/* cached state only: no IPC and no calls into other supplies here */
	mutex_lock(&chg->lock);
	if (!chg->valid) {
		ret = -ENODATA;
		goto out;
	}

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = chg->online;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = chg->status;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = chg->health;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = chg->charge_type;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		val->intval = s2mpw03c_cc_ua(SNAP(chg->snap, S2MPW03C_REG_CTRL3),
					     SNAP(chg->snap, S2MPW03C_REG_CTRL4),
					     SNAP(chg->snap, S2MPW03C_REG_CTRL8));
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		val->intval = s2mpw03c_cv_uv(SNAP(chg->snap, S2MPW03C_REG_CTRL2));
		break;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		val->intval = s2mpw03c_term_ua(SNAP(chg->snap, S2MPW03C_REG_CTRL5));
		break;
	default:
		ret = -EINVAL;
		break;
	}
out:
	mutex_unlock(&chg->lock);
	return ret;
}

static int s2mpw03c_set_property(struct power_supply *psy,
				 enum power_supply_property psp,
				 const union power_supply_propval *val)
{
	struct s2mpw03_charger *chg = power_supply_get_drvdata(psy);
	u32 v;

	if (val->intval <= 0)
		return -EINVAL;
	v = val->intval;

	mutex_lock(&chg->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		chg->cc_ua = clamp_t(u32, v, S2MPW03C_CC_MIN_UA, chg->cc_limit_ua);
		s2mpw03c_set_cc(chg, chg->cc_ua);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		chg->cv_uv = clamp_t(u32, v, S2MPW03C_CV_MIN_UV, chg->cv_limit_uv);
		s2mpw03c_set_cv(chg, chg->cv_uv);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		chg->term_ua = clamp_t(u32, v, S2MPW03C_EOC_MIN_UA, S2MPW03C_EOC_MAX_UA);
		s2mpw03c_set_term(chg, chg->term_ua);
		break;
	default:
		mutex_unlock(&chg->lock);
		return -EINVAL;
	}
	mutex_unlock(&chg->lock);

	/* refresh the cached register snapshot */
	s2mpw03c_kick(chg, 0);
	return 0;
}

static int s2mpw03c_property_is_writeable(struct power_supply *psy,
					  enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return 1;
	default:
		return 0;
	}
}

static const struct power_supply_desc s2mpw03c_desc = {
	.name			= "s2mpw03-charger",
	.type			= POWER_SUPPLY_TYPE_USB,
	.properties		= s2mpw03c_props,
	.num_properties		= ARRAY_SIZE(s2mpw03c_props),
	.get_property		= s2mpw03c_get_property,
	.set_property		= s2mpw03c_set_property,
	.property_is_writeable	= s2mpw03c_property_is_writeable,
	.external_power_changed	= s2mpw03c_external_power_changed,
};

static void s2mpw03c_parse_dt(struct s2mpw03_charger *chg)
{
	struct device *dev = chg->dev;
	u32 v, cv = 0;

	chg->cc_limit_ua = S2MPW03C_CC_LIMIT_DEFAULT_UA;
	chg->cv_limit_uv = S2MPW03C_CV_LIMIT_DEFAULT_UV;

	if (!device_property_read_u32(dev, "constant-charge-current-max-microamp", &v)) {
		chg->cc_ua = clamp_t(u32, v, S2MPW03C_CC_MIN_UA, S2MPW03C_CC_MAX_UA);
		chg->cc_limit_ua = chg->cc_ua;
	}

	if (!device_property_read_u32(dev, "constant-charge-voltage-max-microvolt", &v))
		cv = v;
	else if (!device_property_read_u32(dev, "battery,chg_float_voltage", &v))
		cv = v * 1000;	/* vendor property, mV */
	if (cv) {
		chg->cv_uv = clamp_t(u32, cv, S2MPW03C_CV_MIN_UV, S2MPW03C_CV_MAX_UV);
		chg->cv_limit_uv = chg->cv_uv;
	}

	if (!device_property_read_u32(dev, "charge-term-current-microamp", &v))
		chg->term_ua = clamp_t(u32, v, S2MPW03C_EOC_MIN_UA, S2MPW03C_EOC_MAX_UA);
}

static void s2mpw03c_stop(void *data)
{
	struct s2mpw03_charger *chg = data;

	WRITE_ONCE(chg->stopping, true);
	cancel_delayed_work_sync(&chg->work);
}

static int s2mpw03c_request_irqs(struct s2mpw03_charger *chg,
				 struct platform_device *pdev)
{
	struct device *dev = chg->dev;
	int i, irq, ret, n = 0;

	for (i = 0; i < ARRAY_SIZE(s2mpw03c_irq_names); i++) {
		const char *name = s2mpw03c_irq_names[i];

		irq = platform_get_irq_byname_optional(pdev, name);
		if (irq == -EPROBE_DEFER)
			return irq;
		if (irq <= 0)
			continue;

		ret = devm_request_threaded_irq(dev, irq, NULL, s2mpw03c_irq,
						IRQF_ONESHOT,
						devm_kasprintf(dev, GFP_KERNEL,
							       "s2mpw03-chg-%s", name),
						chg);
		if (ret) {
			dev_warn(dev, "IRQ %s (%d) request failed: %d\n", name, irq, ret);
			continue;
		}
		n++;

		if (!strcmp(name, "acokf"))
			chg->irq_acokf = irq;
		else if (!strcmp(name, "acokr"))
			chg->irq_acokr = irq;
	}

	dev_info(dev, "%d IRQs, polling every %d ms\n", n, S2MPW03C_POLL_MS);
	return 0;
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
	if (!chg->chg || !chg->pmic)
		return dev_err_probe(dev, -ENODEV, "parent has no chg/pmic regmap\n");

	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, chg);
	s2mpw03c_parse_dt(chg);

	/* register dump of what the bootloader left, for the bench */
	if (!s2mpw03c_read_snap(chg, snap))
		dev_info(dev, "regs 0x08-0x17: %*ph, CV %d uV, CC %d uA, EOC %d uA, battery %sdetected\n",
			 S2MPW03C_SNAP_LEN, snap,
			 s2mpw03c_cv_uv(SNAP(snap, S2MPW03C_REG_CTRL2)),
			 s2mpw03c_cc_ua(SNAP(snap, S2MPW03C_REG_CTRL3),
					SNAP(snap, S2MPW03C_REG_CTRL4),
					SNAP(snap, S2MPW03C_REG_CTRL8)),
			 s2mpw03c_term_ua(SNAP(snap, S2MPW03C_REG_CTRL5)),
			 (SNAP(snap, S2MPW03C_REG_STATUS2) & STATUS2_DET_BAT) ? "" : "not ");

	mutex_lock(&chg->lock);
	s2mpw03c_init_hw(chg);
	mutex_unlock(&chg->lock);

	s2mpw03c_update(chg);

	INIT_DELAYED_WORK(&chg->work, s2mpw03c_work);
	chg->irq_kick = jiffies - HZ;

	cfg.drv_data = chg;
	cfg.fwnode = dev_fwnode(dev);
	cfg.supplied_to = s2mpw03c_supplied_to;
	cfg.num_supplicants = ARRAY_SIZE(s2mpw03c_supplied_to);
	chg->psy = devm_power_supply_register(dev, &s2mpw03c_desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy), "power supply register failed\n");

	/* runs before the supply is unregistered, after the IRQs are freed */
	ret = devm_add_action_or_reset(dev, s2mpw03c_stop, chg);
	if (ret)
		return ret;

	ret = s2mpw03c_request_irqs(chg, pdev);
	if (ret)
		return ret;

	ret = devm_device_init_wakeup(dev);
	if (ret)
		dev_warn(dev, "wakeup init failed: %d\n", ret);

	mutex_lock(&chg->lock);
	dev_info(dev, "probed: CV %d uV (cap %u), CC %d uA (cap %u), EOC %d uA, online %d status %d\n",
		 s2mpw03c_cv_uv(SNAP(chg->snap, S2MPW03C_REG_CTRL2)), chg->cv_limit_uv,
		 s2mpw03c_cc_ua(SNAP(chg->snap, S2MPW03C_REG_CTRL3),
				SNAP(chg->snap, S2MPW03C_REG_CTRL4),
				SNAP(chg->snap, S2MPW03C_REG_CTRL8)), chg->cc_limit_ua,
		 s2mpw03c_term_ua(SNAP(chg->snap, S2MPW03C_REG_CTRL5)),
		 chg->online, chg->valid ? chg->status : -1);
	mutex_unlock(&chg->lock);

	s2mpw03c_kick(chg, S2MPW03C_FIRST_POLL_MS);
	return 0;
}

/* vendor shutdown: leave charging enabled for off-mode / bootloader */
static void s2mpw03c_enable_on_exit(struct s2mpw03_charger *chg)
{
	s2mpw03c_stop(chg);
	mutex_lock(&chg->lock);
	s2mpw03c_update_bits(chg, S2MPW03C_REG_CTRL1, CTRL1_EN_CHG, CTRL1_EN_CHG);
	mutex_unlock(&chg->lock);
}

static void s2mpw03c_remove(struct platform_device *pdev)
{
	s2mpw03c_enable_on_exit(platform_get_drvdata(pdev));
}

static void s2mpw03c_shutdown(struct platform_device *pdev)
{
	s2mpw03c_enable_on_exit(platform_get_drvdata(pdev));
}

static int s2mpw03c_suspend(struct device *dev)
{
	struct s2mpw03_charger *chg = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&chg->work);

	/* wake up on charger plug/unplug if the IRQ chain supports it */
	if (device_may_wakeup(dev)) {
		chg->wake_acokf = chg->irq_acokf > 0 && !enable_irq_wake(chg->irq_acokf);
		chg->wake_acokr = chg->irq_acokr > 0 && !enable_irq_wake(chg->irq_acokr);
	}
	return 0;
}

static int s2mpw03c_resume(struct device *dev)
{
	struct s2mpw03_charger *chg = dev_get_drvdata(dev);

	if (chg->wake_acokf)
		disable_irq_wake(chg->irq_acokf);
	if (chg->wake_acokr)
		disable_irq_wake(chg->irq_acokr);
	chg->wake_acokf = false;
	chg->wake_acokr = false;

	s2mpw03c_kick(chg, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(s2mpw03c_pm_ops, s2mpw03c_suspend, s2mpw03c_resume);

static const struct platform_device_id s2mpw03c_id[] = {
	{ "s2mpw03-charger" },
	{ }
};
MODULE_DEVICE_TABLE(platform, s2mpw03c_id);

static const struct of_device_id s2mpw03c_of_match[] = {
	{ .compatible = "samsung,s2mpw03-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpw03c_of_match);

static struct platform_driver s2mpw03c_driver = {
	.driver = {
		.name = "s2mpw03-charger",
		.of_match_table = s2mpw03c_of_match,
		.pm = pm_sleep_ptr(&s2mpw03c_pm_ops),
	},
	.probe = s2mpw03c_probe,
	.remove = s2mpw03c_remove,
	.shutdown = s2mpw03c_shutdown,
	.id_table = s2mpw03c_id,
};
module_platform_driver(s2mpw03c_driver);

MODULE_DESCRIPTION("Samsung S2MPW03 charger driver");
MODULE_AUTHOR("Samsung Electronics");
MODULE_LICENSE("GPL");
