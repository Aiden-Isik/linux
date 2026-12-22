// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Samsung S2MPW03 PMIC core, accessed through the Exynos ACPM firmware.
 *
 * On Exynos5515 the PMIC hangs off an I3C bus owned by the APM
 * co-processor. Register accesses are ACPM IPC messages; the "type" field
 * selects the PMIC block (top, pmic, charger, fuel gauge).
 *
 * The first bring-up on real hardware needs to be free of side effects:
 *   read_only=1   (default) only read requests are sent to the firmware, with
 *                 one exception on power off, see below.
 *                 A write is logged with its value and refused with -EPERM.
 *                 The interrupt registers cannot be read either, reading
 *                 clears them.
 *   fg_monout=1   as above, except for one field: FG MONOUT_CFG 0x19 [3:0],
 *                 which selects what the monitor register shows. The gauge
 *                 driver needs it to read the battery current.
 *   chg_switch=1  as above, except for one bit: CHG CTRL1 0x0c bit 7, charging
 *                 on or off. The charger driver needs it to supervise.
 *   ldo20=1      as above, except for the supply of the vibration motor: PMIC
 *                 0x3f, from 0x30 (off, 3.0 V) to 0xf0 (on, 3.0 V) and back.
 *                 If the register holds anything else it is left alone.
 *   ldo24=1       the same for the supply of the sensors: PMIC 0x43, from 0x2c
 *                 (off, 1.8 V) to 0xec (on, 1.8 V, as stock) and back.
 *   read_only=0   writes are passed on (and logged).
 *
 * The PMIC interrupt is not used: its mask registers stay as the bootloader
 * left them and the cells poll. The RTC has no cell (its vendor driver writes to
 * the PMIC at probe), the regulators have one only with ldo20=1 or ldo24=1.
 *
 * SMPL (power up again after a short loss of power) and WTSR (after a watchdog
 * reset) live in the RTC block, register 0x01. Samsung's RTC driver switches
 * both off when the system goes down. If they stay on, the PMIC can start the
 * system again right after a power off: the SM-R861 came back after 14 s, with
 * WTSR as the power-on source. So clear both enable bits right before the
 * power is cut, on power off only, not on restart. This is a PMIC write that
 * read_only does not stop; poweroff_clear_smpl=0 does.
 *
 * Ported from Samsung's 5.15 vendor driver (drivers/mfd/samsung/pmic/
 * s2mpw03_core.c); the ACPM regmap bus follows drivers/mfd/sec-acpm.c.
 *
 * Copyright (C) 2016 Samsung Electronics
 * Copyright 2020 Google Inc
 * Copyright 2025 Linaro Ltd.
 */

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/jiffies.h>
#include <linux/mfd/core.h>
#include <linux/mfd/s2mpw03.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/string_choices.h>

#define ACPM_ADDR_BITS		8
#define ACPM_MAX_BULK_DATA	8

/* "acpm-ipc-channel" of s2mpw03mfd@1f in the stock lucky7 DTBO */
#define S2MPW03_DEFAULT_ACPM_CHAN	2

/* give up on the PMIC after this many failed transfers in a row */
#define S2MPW03_MAX_ERRORS		3
/* with writes enabled something may depend on us: try again this often */
#define S2MPW03_RETRY_S			10

static bool read_only = true;
module_param(read_only, bool, 0444);
MODULE_PARM_DESC(read_only, "Refuse (and log) every PMIC register write (default: 1)");

static bool fg_monout;
module_param(fg_monout, bool, 0444);
MODULE_PARM_DESC(fg_monout,
		 "With read_only=1, still allow the fuel gauge monitor select 0x19[3:0] (default: 0)");

static bool chg_switch;
module_param(chg_switch, bool, 0444);
MODULE_PARM_DESC(chg_switch,
		 "With read_only=1, still allow to switch charging on and off, CHG 0x0c bit 7 (default: 0)");

static bool ldo20;
module_param(ldo20, bool, 0444);
MODULE_PARM_DESC(ldo20,
		 "Offer LDO20 (vibration motor) as a regulator and, with read_only=1, still allow to switch it: PMIC 0x3f between 0x30 and 0xf0 (default: 0)");

static bool ldo24;
module_param(ldo24, bool, 0444);
MODULE_PARM_DESC(ldo24,
		 "Offer LDO24 (sensors) as a regulator and, with read_only=1, still allow to switch it: PMIC 0x43 between 0x2c and 0xec (default: 0)");

/* Supplies that may be switched in read-only mode, each between two values */
static const struct s2mpw03_switch {
	const char *name;
	const bool *allowed;
	u8 reg;
	u8 off;
	u8 on;
} s2mpw03_switches[] = {
	{ "LDO20", &ldo20, S2MPW03_PMIC_REG_L20CTRL, S2MPW03_LDO20_OFF, S2MPW03_LDO20_ON },
	{ "LDO24", &ldo24, S2MPW03_PMIC_REG_L24CTRL, S2MPW03_LDO24_OFF, S2MPW03_LDO24_ON },
};

static bool poweroff_clear_smpl = true;
module_param(poweroff_clear_smpl, bool, 0444);
MODULE_PARM_DESC(poweroff_clear_smpl,
		 "On power off, clear the SMPL and WTSR enable bits (RTC 0x01 [7:6]), also with read_only=1 (default: 1)");

static bool dump_regs = true;
module_param(dump_regs, bool, 0444);
MODULE_PARM_DESC(dump_regs, "Log PMIC registers at probe (bring-up aid)");

struct s2mpw03_dev;

struct s2mpw03_acpm_bus {
	struct s2mpw03_dev *s2m;
	const char *name;
	u8 speedy_channel;
	u8 type;
};

struct s2mpw03_dev {
	struct device *dev;
	struct acpm_handle *acpm;
	unsigned int acpm_chan_id;

	struct mutex bus_lock;		/* one PMIC transfer at a time */
	unsigned int errors;		/* failed transfers in a row */
	bool dead;			/* gave up, no more transfers */
	unsigned long retry_at;		/* ... until then, if writes are enabled */
	bool powering_off;		/* in the power off handler */

	bool src_valid;			/* the next two were read at probe */
	unsigned int pwronsrc;
	unsigned int offsrc;

	struct regmap *top;
	struct regmap *pmic;
	struct regmap *rtc;
};

/* ---------------------------------------------------------------------- */
/* ACPM regmap bus (same scheme as drivers/mfd/sec-acpm.c)                 */
/* ---------------------------------------------------------------------- */

/* Does a driver switch something that it has to be able to switch off again? */
static bool s2mpw03_must_retry(void)
{
	return !read_only || chg_switch || ldo20 || ldo24;
}

/*
 * bus_lock held. Count errors in a row, stop talking to a PMIC that is gone.
 * For good in read-only mode. If the charger or a supply may be switched,
 * leaving them alone for ever is worse than a retry.
 */
static int s2mpw03_bus_result(struct s2mpw03_dev *s2m, int ret)
{
	if (!ret) {
		if (s2m->dead)
			dev_info(s2m->dev, "the PMIC answers again\n");
		s2m->dead = false;
		s2m->errors = 0;
		return 0;
	}

	if (!s2m->dead && ++s2m->errors >= S2MPW03_MAX_ERRORS) {
		s2m->dead = true;
		s2m->retry_at = jiffies + S2MPW03_RETRY_S * HZ;
		if (!s2mpw03_must_retry())
			dev_err(s2m->dev,
				"%u failed transfers in a row (last: %d), giving up until the module is reloaded\n",
				s2m->errors, ret);
		else
			dev_err(s2m->dev,
				"%u failed transfers in a row (last: %d), one try every %u s from now on\n",
				s2m->errors, ret, S2MPW03_RETRY_S);
	}
	return ret;
}

/* bus_lock held. False if this transfer may go out. */
static bool s2mpw03_bus_dead(struct s2mpw03_dev *s2m)
{
	if (!s2m->dead)
		return false;
	if (!s2mpw03_must_retry() || time_before(jiffies, s2m->retry_at))
		return true;
	s2m->retry_at = jiffies + S2MPW03_RETRY_S * HZ;
	return false;
}

/*
 * The INT registers (0x00-0x03 of the PMIC and charger blocks, 0x02 of the
 * gauge) are clear on read, so reading them changes the PMIC state.
 */
static bool s2mpw03_is_int_reg(u8 type, unsigned int reg)
{
	switch (type) {
	case S2MPW03_TYPE_PMIC:
	case S2MPW03_TYPE_CHG:
		return reg <= S2MPW03_PMIC_REG_INT4;
	case S2MPW03_TYPE_FG:
		return reg == S2MPW03_FG_REG_INT;
	default:
		return false;
	}
}

static bool s2mpw03_range_has_int_reg(u8 type, unsigned int reg, size_t n)
{
	while (n--)
		if (s2mpw03_is_int_reg(type, reg++))
			return true;
	return false;
}

/* The writes that can be allowed in read-only mode, see the top comment */
static bool s2mpw03_is_smpl_clear(const struct s2mpw03_dev *s2m, u8 type,
				  unsigned int reg, unsigned int mask,
				  unsigned int val)
{
	return s2m->powering_off && type == S2MPW03_TYPE_RTC &&
	       reg == S2MPW03_RTC_REG_WTSR_SMPL && !val &&
	       !(mask & ~(S2MPW03_RTC_WTSR_EN | S2MPW03_RTC_SMPL_EN));
}

static bool s2mpw03_is_monout_select(u8 type, unsigned int reg, unsigned int mask)
{
	return type == S2MPW03_TYPE_FG && reg == S2MPW03_FG_REG_MONOUT_CFG &&
	       !(mask & ~S2MPW03_FG_MONOUT_SEL);
}

static bool s2mpw03_is_chg_switch(u8 type, unsigned int reg, unsigned int mask)
{
	return type == S2MPW03_TYPE_CHG && reg == S2MPW03_CHG_REG_CTRL1 &&
	       mask == S2MPW03_CHG_CTRL1_EN_CHG;
}

static const struct s2mpw03_switch *
s2mpw03_find_switch(u8 type, unsigned int reg, unsigned int mask, unsigned int val)
{
	if (type != S2MPW03_TYPE_PMIC || mask != S2MPW03_ENABLE_MASK ||
	    (val && val != S2MPW03_ENABLE_MASK))
		return NULL;
	for (int i = 0; i < ARRAY_SIZE(s2mpw03_switches); i++)
		if (*s2mpw03_switches[i].allowed && s2mpw03_switches[i].reg == reg)
			return &s2mpw03_switches[i];
	return NULL;
}

/*
 * bus_lock held. Writes the whole register, so that nothing but the two known
 * values can get there, and only if one of them is there already.
 */
static int s2mpw03_switch_supply(struct s2mpw03_acpm_bus *ctx,
				 const struct s2mpw03_switch *sw, bool on)
{
	const u8 reg = sw->reg;
	const u8 val = on ? sw->on : sw->off;
	struct s2mpw03_dev *s2m = ctx->s2m;
	const struct acpm_pmic_ops *ops = &s2m->acpm->ops->pmic;
	u8 now;
	int ret;

	ret = s2mpw03_bus_result(s2m, ops->read_reg(s2m->acpm, s2m->acpm_chan_id,
						    ctx->type, reg,
						    ctx->speedy_channel, &now));
	if (ret)
		return ret;
	if (now != sw->on && now != sw->off) {
		dev_err_ratelimited(s2m->dev,
				    "%s not switched %s: 0x%02x is 0x%02x\n",
				    sw->name, str_on_off(on), reg, now);
		return -EPERM;
	}
	if (now == val)
		return 0;

	dev_info(s2m->dev, "write %s 0x%02x = 0x%02x\n", ctx->name, reg, val);
	ret = s2mpw03_bus_result(s2m, ops->write_reg(s2m->acpm, s2m->acpm_chan_id,
						     ctx->type, reg,
						     ctx->speedy_channel, val));
	if (!ret)
		ret = s2mpw03_bus_result(s2m, ops->read_reg(s2m->acpm,
							    s2m->acpm_chan_id,
							    ctx->type, reg,
							    ctx->speedy_channel,
							    &now));
	if (!ret && now != val)
		ret = -EIO;
	if (!ret)
		return 0;

	dev_err(s2m->dev, "%s not switched %s: %d\n", sw->name,
		str_on_off(on), ret);
	/* it may be on all the same, and nobody would switch it off */
	if (on)
		s2mpw03_bus_result(s2m, ops->write_reg(s2m->acpm, s2m->acpm_chan_id,
						       ctx->type, reg,
						       ctx->speedy_channel,
						       sw->off));
	return ret;
}

static int s2mpw03_acpm_bus_write(void *context, const void *data, size_t count)
{
	struct s2mpw03_acpm_bus *ctx = context;
	struct s2mpw03_dev *s2m = ctx->s2m;
	const struct acpm_pmic_ops *ops = &s2m->acpm->ops->pmic;
	size_t val_count = count - BITS_TO_BYTES(ACPM_ADDR_BITS);
	const u8 *d = data;
	int ret;

	if (val_count < 1 || val_count > ACPM_MAX_BULK_DATA)
		return -EINVAL;

	if (read_only) {
		dev_info(s2m->dev, "read-only: not written: %s 0x%02x = %*ph\n",
			 ctx->name, d[0], (int)val_count, &d[1]);
		return -EPERM;
	}

	guard(mutex)(&s2m->bus_lock);
	if (s2mpw03_bus_dead(s2m))
		return -EIO;

	dev_info(s2m->dev, "write %s 0x%02x = %*ph\n", ctx->name, d[0],
		 (int)val_count, &d[1]);
	if (val_count == 1)
		ret = ops->write_reg(s2m->acpm, s2m->acpm_chan_id, ctx->type,
				     d[0], ctx->speedy_channel, d[1]);
	else
		ret = ops->bulk_write(s2m->acpm, s2m->acpm_chan_id, ctx->type,
				      d[0], ctx->speedy_channel, val_count,
				      &d[1]);
	return s2mpw03_bus_result(s2m, ret);
}

static int s2mpw03_acpm_bus_read(void *context, const void *reg_buf,
				 size_t reg_size, void *val_buf,
				 size_t val_size)
{
	struct s2mpw03_acpm_bus *ctx = context;
	struct s2mpw03_dev *s2m = ctx->s2m;
	const struct acpm_pmic_ops *ops = &s2m->acpm->ops->pmic;
	const u8 *r = reg_buf;
	int ret;

	if (reg_size != BITS_TO_BYTES(ACPM_ADDR_BITS) || !val_size ||
	    val_size > ACPM_MAX_BULK_DATA)
		return -EINVAL;

	if (read_only && s2mpw03_range_has_int_reg(ctx->type, r[0], val_size)) {
		dev_info(s2m->dev, "read-only: not read (clears on read): %s 0x%02x\n",
			 ctx->name, r[0]);
		return -EPERM;
	}

	guard(mutex)(&s2m->bus_lock);
	if (s2mpw03_bus_dead(s2m))
		return -EIO;

	if (val_size == 1)
		ret = ops->read_reg(s2m->acpm, s2m->acpm_chan_id, ctx->type,
				    r[0], ctx->speedy_channel, val_buf);
	else
		ret = ops->bulk_read(s2m->acpm, s2m->acpm_chan_id, ctx->type,
				     r[0], ctx->speedy_channel, val_size,
				     val_buf);
	return s2mpw03_bus_result(s2m, ret);
}

static int s2mpw03_acpm_bus_update_bits(void *context, unsigned int reg,
					unsigned int mask, unsigned int val)
{
	struct s2mpw03_acpm_bus *ctx = context;
	struct s2mpw03_dev *s2m = ctx->s2m;
	const struct acpm_pmic_ops *ops = &s2m->acpm->ops->pmic;
	bool monout = s2mpw03_is_monout_select(ctx->type, reg, mask);
	const struct s2mpw03_switch *sw = s2mpw03_find_switch(ctx->type, reg, mask, val);
	int ret;

	if (read_only && !sw && !(fg_monout && monout) &&
	    !(chg_switch && s2mpw03_is_chg_switch(ctx->type, reg, mask)) &&
	    !s2mpw03_is_smpl_clear(s2m, ctx->type, reg, mask, val)) {
		dev_info_ratelimited(s2m->dev,
				     "read-only: not written: %s 0x%02x mask 0x%02x = 0x%02x\n",
				     ctx->name, reg, mask, val);
		return -EPERM;
	}

	guard(mutex)(&s2m->bus_lock);
	if (s2mpw03_bus_dead(s2m))
		return -EIO;
	if (sw)
		return s2mpw03_switch_supply(ctx, sw, val);

	/* the gauge driver selects its input before every current reading */
	if (!monout)
		dev_info(s2m->dev, "write %s 0x%02x mask 0x%02x = 0x%02x\n",
			 ctx->name, reg, mask, val);
	ret = ops->update_reg(s2m->acpm, s2m->acpm_chan_id, ctx->type,
			      reg & 0xff, ctx->speedy_channel, val, mask);
	return s2mpw03_bus_result(s2m, ret);
}

static const struct regmap_bus s2mpw03_acpm_regmap_bus = {
	.write = s2mpw03_acpm_bus_write,
	.read = s2mpw03_acpm_bus_read,
	.reg_update_bits = s2mpw03_acpm_bus_update_bits,
	.max_raw_read = ACPM_MAX_BULK_DATA,
	.max_raw_write = ACPM_MAX_BULK_DATA,
};

/* keeps regmap's debugfs dump away from the clear-on-read registers */
static bool s2mpw03_precious_int(struct device *dev, unsigned int reg)
{
	return reg <= S2MPW03_PMIC_REG_INT4;
}

static bool s2mpw03_precious_fg_int(struct device *dev, unsigned int reg)
{
	return reg == S2MPW03_FG_REG_INT;
}

/*
 * No register cache: every access goes to the chip, as in the vendor driver.
 * Fine for bring-up; a cache can come later.
 */
#define S2MPW03_REGMAP_CFG(_name, ...)			\
	{						\
		.name = _name,				\
		.reg_bits = ACPM_ADDR_BITS,		\
		.val_bits = 8,				\
		.cache_type = REGCACHE_NONE,		\
		__VA_ARGS__				\
	}

static const struct regmap_config s2mpw03_regmap_cfg[] = {
	S2MPW03_REGMAP_CFG(S2MPW03_REGMAP_TOP, .max_register = 0xff),
	S2MPW03_REGMAP_CFG(S2MPW03_REGMAP_RTC, .max_register = S2MPW03_RTC_REG_MAX),
	S2MPW03_REGMAP_CFG(S2MPW03_REGMAP_PMIC, .max_register = 0xff,
			   .precious_reg = s2mpw03_precious_int),
	S2MPW03_REGMAP_CFG(S2MPW03_REGMAP_CHG, .max_register = 0xff,
			   .precious_reg = s2mpw03_precious_int),
	S2MPW03_REGMAP_CFG(S2MPW03_REGMAP_FG, .max_register = 0xff,
			   .precious_reg = s2mpw03_precious_fg_int),
};

static const u8 s2mpw03_regmap_type[] = {
	S2MPW03_TYPE_TOP,
	S2MPW03_TYPE_RTC,
	S2MPW03_TYPE_PMIC,
	S2MPW03_TYPE_CHG,
	S2MPW03_TYPE_FG,
};

static struct regmap *s2mpw03_regmap_init(struct s2mpw03_dev *s2m, int idx)
{
	struct device *dev = s2m->dev;
	struct s2mpw03_acpm_bus *ctx;
	struct regmap *map;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return ERR_PTR(-ENOMEM);

	ctx->s2m = s2m;
	ctx->name = s2mpw03_regmap_cfg[idx].name;
	ctx->speedy_channel = 0;	/* vendor MAIN_CHANNEL */
	ctx->type = s2mpw03_regmap_type[idx];

	/* devm_regmap_init() also attaches the map to dev by name */
	map = devm_regmap_init(dev, &s2mpw03_acpm_regmap_bus, ctx,
			       &s2mpw03_regmap_cfg[idx]);
	if (IS_ERR(map))
		dev_err(dev, "regmap %s: %pe\n", s2mpw03_regmap_cfg[idx].name,
			map);
	return map;
}

/* ---------------------------------------------------------------------- */
/* Child devices                                                           */
/* ---------------------------------------------------------------------- */

static const struct mfd_cell s2mpw03_devs[] = {
	MFD_CELL_OF("s2mpw03-fuelgauge", NULL, NULL, 0, 0,
		    "samsung,s2mpw03-fuelgauge"),
	MFD_CELL_OF("s2mpw03-charger", NULL, NULL, 0, 0,
		    "samsung,s2mpw03-charger"),
	MFD_CELL_OF("s2mpw03-power-key", NULL, NULL, 0, 0,
		    "samsung,s2mpw03-power-key"),
};

/* registers what the "regulators" node describes */
static const struct mfd_cell s2mpw03_regulator_devs[] = {
	MFD_CELL_NAME("s2mpw03-regulator"),
};

/* Log a register range (not the INT registers, reading clears them) */
static int s2mpw03_dump(struct s2mpw03_dev *s2m, struct regmap *map,
			const char *name, int first, int last)
{
	u8 buf[ACPM_MAX_BULK_DATA];
	int reg, n, ret;

	for (reg = first; reg <= last; reg += n) {
		n = min_t(int, last - reg + 1, sizeof(buf) - reg % sizeof(buf));
		ret = regmap_bulk_read(map, reg, buf, n);
		if (ret)
			return ret;
		dev_info(s2m->dev, "%s %02x: %*ph\n", name, reg, n, buf);
	}
	return 0;
}

/*
 * Why the system was switched on and off the last time, and whether the PMIC
 * may switch it on again by itself. Names from the stock device tree. Reading
 * does not clear these; the stock kernel clears OFFSRC by writing 0, so that
 * old bits can still be set there.
 */
static void s2mpw03_log_power_state(struct s2mpw03_dev *s2m)
{
	static const char * const on_src[8] = {
		"PWRON", "JIGONB", "ACOKB", "MRST", "ALARM0", "ALARM1", "SMPL", "WTSR"
	};
	static const char * const off_src[8] = {
		"RSVD0", "TSD", "TIMEOUT", "LDO2OK", "PWRHOLD", "WTSR_TOUT", "SMPL_TOUT", "UVLOB"
	};
	char on_names[64] = "", off_names[64] = "";
	unsigned int on, off, rtc;
	int i;

	if (regmap_read(s2m->pmic, S2MPW03_PMIC_REG_PWRONSRC, &on) ||
	    regmap_read(s2m->pmic, S2MPW03_PMIC_REG_OFFSRC, &off) ||
	    regmap_read(s2m->rtc, S2MPW03_RTC_REG_WTSR_SMPL, &rtc)) {
		dev_warn(s2m->dev, "power on/off state unreadable\n");
		return;
	}

	s2m->pwronsrc = on;
	s2m->offsrc = off;
	s2m->src_valid = true;

	for (i = 0; i < 8; i++) {
		if (on & BIT(i)) {
			strlcat(on_names, " ", sizeof(on_names));
			strlcat(on_names, on_src[i], sizeof(on_names));
		}
		if (off & BIT(i)) {
			strlcat(off_names, " ", sizeof(off_names));
			strlcat(off_names, off_src[i], sizeof(off_names));
		}
	}
	dev_info(s2m->dev, "PWRONSRC 0x%02x:%s, OFFSRC 0x%02x:%s\n", on, on_names,
		 off, off_names);
	dev_info(s2m->dev, "RTC 0x01 = 0x%02x: SMPL %s, WTSR %s\n", rtc,
		 rtc & S2MPW03_RTC_SMPL_EN ? "on" : "off",
		 rtc & S2MPW03_RTC_WTSR_EN ? "on" : "off");
}

/* As read at probe, for userspace: is this a start by the charger input? */
static ssize_t pwronsrc_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct s2mpw03_dev *s2m = dev_get_drvdata(dev);

	return s2m->src_valid ? sysfs_emit(buf, "0x%02x\n", s2m->pwronsrc) : -ENODATA;
}
static DEVICE_ATTR_RO(pwronsrc);

static ssize_t offsrc_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct s2mpw03_dev *s2m = dev_get_drvdata(dev);

	return s2m->src_valid ? sysfs_emit(buf, "0x%02x\n", s2m->offsrc) : -ENODATA;
}
static DEVICE_ATTR_RO(offsrc);

static struct attribute *s2mpw03_attrs[] = {
	&dev_attr_pwronsrc.attr,
	&dev_attr_offsrc.attr,
	NULL
};
ATTRIBUTE_GROUPS(s2mpw03);

/*
 * The last step that may sleep before the power is cut. Drivers have been shut
 * down already, their polling may still be there.
 */
static int s2mpw03_power_off_prepare(struct sys_off_data *data)
{
	const unsigned int mask = S2MPW03_RTC_WTSR_EN | S2MPW03_RTC_SMPL_EN;
	struct s2mpw03_dev *s2m = data->cb_data;
	unsigned int val;
	int ret;

	s2m->powering_off = true;
	ret = regmap_update_bits(s2m->rtc, S2MPW03_RTC_REG_WTSR_SMPL, mask, 0);
	if (!ret)
		ret = regmap_read(s2m->rtc, S2MPW03_RTC_REG_WTSR_SMPL, &val);
	s2m->powering_off = false;

	if (ret)
		dev_err(s2m->dev, "SMPL/WTSR not cleared: %d\n", ret);
	else if (val & mask)
		dev_err(s2m->dev, "SMPL/WTSR still on: 0x%02x\n", val);
	else
		dev_info(s2m->dev, "SMPL and WTSR off (RTC 0x01 = 0x%02x)\n", val);
	return NOTIFY_DONE;
}

static int s2mpw03_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct s2mpw03_dev *s2m;
	unsigned int id, id2;
	int i, ret;

	s2m = devm_kzalloc(dev, sizeof(*s2m), GFP_KERNEL);
	if (!s2m)
		return -ENOMEM;
	s2m->dev = dev;
	mutex_init(&s2m->bus_lock);
	platform_set_drvdata(pdev, s2m);

	dev_info(dev, "mode: %s%s%s%s%s\n",
		 read_only ? "READ-ONLY" : "WRITES ENABLED",
		 read_only && fg_monout ? " except FG monitor select" : "",
		 read_only && chg_switch ? " except charging on/off" : "",
		 read_only && ldo20 ? " except LDO20 on/off" : "",
		 read_only && ldo24 ? " except LDO24 on/off" : "");

	/* The PMIC node is a child of the ACPM node, as for s2mpg10 */
	s2m->acpm = devm_acpm_get_by_node(dev, dev->parent->of_node);
	if (IS_ERR(s2m->acpm))
		return dev_err_probe(dev, PTR_ERR(s2m->acpm),
				     "failed to get ACPM handle\n");

	s2m->acpm_chan_id = S2MPW03_DEFAULT_ACPM_CHAN;
	of_property_read_u32(dev->of_node, "samsung,acpm-ipc-channel",
			     &s2m->acpm_chan_id);

	for (i = 0; i < ARRAY_SIZE(s2mpw03_regmap_cfg); i++) {
		struct regmap *map = s2mpw03_regmap_init(s2m, i);

		if (IS_ERR(map))
			return PTR_ERR(map);
		if (s2mpw03_regmap_type[i] == S2MPW03_TYPE_TOP)
			s2m->top = map;
		else if (s2mpw03_regmap_type[i] == S2MPW03_TYPE_PMIC)
			s2m->pmic = map;
		else if (s2mpw03_regmap_type[i] == S2MPW03_TYPE_RTC)
			s2m->rtc = map;
	}

	ret = regmap_read(s2m->top, S2MPW03_TOP_REG_PMICID, &id);
	if (!ret)
		ret = regmap_read(s2m->top, S2MPW03_TOP_REG_PMICID, &id2);
	if (ret)
		return dev_err_probe(dev, ret,
				     "no answer on ACPM channel %u (wrong samsung,acpm-ipc-channel?)\n",
				     s2m->acpm_chan_id);
	if (id != id2)
		return dev_err_probe(dev, -ENODEV, "PMICID not stable: 0x%02x, 0x%02x\n",
				     id, id2);
	/* a bus without a chip reads all zeroes or all ones; so can an early rev */
	if (id == 0x00 || id == 0xff) {
		u8 probe[ACPM_MAX_BULK_DATA];

		ret = regmap_bulk_read(s2m->pmic, S2MPW03_PMIC_REG_INT1M, probe,
				       sizeof(probe));
		if (ret)
			return dev_err_probe(dev, ret, "PMIC block read failed\n");
		if (!memchr_inv(probe, id, sizeof(probe)))
			return dev_err_probe(dev, -ENODEV,
					     "all registers read 0x%02x, no PMIC there\n",
					     id);
	}
	dev_info(dev, "S2MPW03 rev 0x%x otp 0x%x (PMICID 0x%02x) on ACPM channel %u\n",
		 (id & S2MPW03_PMICID_REV_MASK) >> 4,
		 id & S2MPW03_PMICID_OTP_MASK, id, s2m->acpm_chan_id);

	if (dump_regs) {
		ret = s2mpw03_dump(s2m, s2m->top, "top", S2MPW03_TOP_REG_INTSRC,
				   S2MPW03_TOP_REG_INTSRC_MASK);
		if (!ret)
			ret = s2mpw03_dump(s2m, s2m->pmic, "pmic",
					   S2MPW03_PMIC_REG_INT1M,
					   S2MPW03_PMIC_REG_LDO_CTRL2);
		if (ret)
			return dev_err_probe(dev, ret, "register dump failed\n");
	}

	s2mpw03_log_power_state(s2m);

	if (poweroff_clear_smpl) {
		ret = devm_register_sys_off_handler(dev, SYS_OFF_MODE_POWER_OFF_PREPARE,
						    SYS_OFF_PRIO_DEFAULT,
						    s2mpw03_power_off_prepare, s2m);
		if (ret)
			return dev_err_probe(dev, ret, "no power off handler\n");
		dev_info(dev, "SMPL and WTSR will be cleared on power off\n");
	}

	ret = devm_mfd_add_devices(dev, PLATFORM_DEVID_NONE, s2mpw03_devs,
				   ARRAY_SIZE(s2mpw03_devs), NULL, 0, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add MFD cells\n");

	if (ldo20 || ldo24) {
		ret = devm_mfd_add_devices(dev, PLATFORM_DEVID_NONE,
					   s2mpw03_regulator_devs,
					   ARRAY_SIZE(s2mpw03_regulator_devs),
					   NULL, 0, NULL);
		if (ret)
			return dev_err_probe(dev, ret, "failed to add the regulator cell\n");
	}

	return 0;
}

static const struct of_device_id s2mpw03_of_match[] = {
	{ .compatible = "samsung,s2mpw03-pmic" },
	{ }
};
/* Bring-up: no MODULE_DEVICE_TABLE() on purpose, load by hand only */

static struct platform_driver s2mpw03_driver = {
	.driver = {
		.name = "s2mpw03-acpm",
		.of_match_table = s2mpw03_of_match,
		.dev_groups = s2mpw03_groups,
	},
	.probe = s2mpw03_probe,
};
module_platform_driver(s2mpw03_driver);

MODULE_DESCRIPTION("Samsung S2MPW03 PMIC core (ACPM)");
MODULE_LICENSE("GPL");
