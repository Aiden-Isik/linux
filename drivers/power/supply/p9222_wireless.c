// SPDX-License-Identifier: GPL-2.0-only
/*
 * IDT P9222 Qi wireless power receiver - "is the watch on the pad" driver
 * with optional care for the receiver's watchdog, reduced from Samsung's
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
 * By default the driver only reads. Output voltage and current are never
 * touched: no AP mode, Vout or FOD writes, no packets to the pad.
 *
 * watchdog=kick does what Samsung's driver does (enable the watchdog, set the
 * kick bit about every 10 s), watchdog=off what Samsung's bootloader does.
 * With "kick" a hanging system or a suspend ends the kicks.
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
#define P9222_INT_L_REG			0x36	/* pending interrupts, 0x37 = high */
#define P9222_ADC_VOUT_REG		0x3c	/* 16 bit LE, mV */
#define P9222_ADC_VRECT_REG		0x40	/* 16 bit LE, mV */
#define P9222_ADC_IOUT_REG		0x44	/* 16 bit LE, mA */
#define P9222_COMMAND_REG		0x4e
#define P9222_CMD_CLEAR_INT		BIT(5)
#define P9222_CMD_SS_WATCHDOG		BIT(7)	/* kick */
#define P9222_INT_CLEAR_L_REG		0x56	/* 0x57 = high */
#define P9222_INT_CLEAR_H_REG		0x57
#define P9222_TX_DATA_REG		0x58	/* 0x01 = TX id follows */
#define P9222_TX_DATA_TX_ID		0x01
#define P9222_WPC_FLAG_REG		0x80
#define P9222_WATCHDOG_DIS		BIT(5)

#define P9222_KICK_MS			10000	/* vendor: 10 s awake, 20 s asleep */
#define P9222_VOUT_MIN_MV		1000	/* vendor VOUT_MIN_LEVEL */
#define P9222_FAST_POLL_MS		500
#define P9222_FAST_WINDOW_MS		6000	/* vendor: Vout settles ~1.5 s */
#define P9222_OFF_MISSES		2	/* debounce going offline */
#define P9222_DET_MISMATCH_WARN		3

static unsigned int poll_ms = 5000;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "Slow poll interval in ms (default 5000, min 500)");

/* "none" (default): no write to the receiver at all */
static char *watchdog = "none";
module_param(watchdog, charp, 0444);
MODULE_PARM_DESC(watchdog, "Receiver watchdog: none (read only, default), kick, off");

enum p9222_wd { P9222_WD_NONE, P9222_WD_KICK, P9222_WD_OFF };

static const char * const p9222_wd_names[] = {
	[P9222_WD_NONE] = "none",
	[P9222_WD_KICK] = "kick",
	[P9222_WD_OFF] = "off",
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

	enum p9222_wd wd;
	unsigned long next_kick;	/* jiffies */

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

/*
 * Read and clear pending chip interrupts so INT goes high again, as the
 * vendor's p9222_wpc_irq_thread() does (it then sets CMD_CLEAR_INT and
 * polls for it to self-clear; we do not wait, the next poll repeats this).
 */
static void p9222_ack_int(struct p9222_wpc *chip)
{
	u8 src[2];
	int ret;

	ret = regmap_bulk_read(chip->regmap, P9222_INT_L_REG, src, sizeof(src));
	if (ret || !(src[0] | src[1]))
		return;

	dev_dbg(chip->dev, "interrupt source 0x%02x%02x\n", src[1], src[0]);

	fsleep(5000);	/* vendor: msleep(5) */
	regmap_write(chip->regmap, P9222_INT_CLEAR_L_REG, src[0]);
	regmap_write(chip->regmap, P9222_INT_CLEAR_H_REG, src[1]);
	regmap_write_bits(chip->regmap, P9222_COMMAND_REG,
			  P9222_CMD_CLEAR_INT, P9222_CMD_CLEAR_INT);
}

/*
 * The receiver loses its registers with the field, so this runs on every
 * power-up and the bit is checked again with every kick.
 */
static void p9222_care(struct p9222_wpc *chip, bool first)
{
	unsigned int want = chip->wd == P9222_WD_OFF ? P9222_WATCHDOG_DIS : 0;
	int ret;

	if (chip->wd == P9222_WD_NONE ||
	    (!first && time_before(jiffies, chip->next_kick)))
		return;

	/* writes only if the bit differs */
	ret = regmap_update_bits(chip->regmap, P9222_WPC_FLAG_REG,
				 P9222_WATCHDOG_DIS, want);
	if (!ret && chip->wd == P9222_WD_KICK)
		ret = regmap_write_bits(chip->regmap, P9222_COMMAND_REG,
					P9222_CMD_SS_WATCHDOG,
					P9222_CMD_SS_WATCHDOG);
	if (ret) {
		dev_dbg_ratelimited(chip->dev, "watchdog: %d\n", ret);
		return;		/* again with the next poll */
	}

	/* a little early, so that the poll at 10 s does not just miss it */
	chip->next_kick = jiffies + msecs_to_jiffies(P9222_KICK_MS - 500);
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
		chip->id_logged = true;
	}

	p9222_care(chip, true);

	p9222_read_u16(chip, P9222_ADC_VOUT_REG, &vout);
	p9222_read_u16(chip, P9222_ADC_VRECT_REG, &vrect);
	regmap_read(chip->regmap, P9222_WPC_FLAG_REG, &flag);
	regmap_bulk_read(chip->regmap, P9222_TX_DATA_REG, tx, sizeof(tx));
	dev_info(chip->dev, "on wireless charger (Vout %u mV, Vrect %u mV, TX id 0x%02x, watchdog %s, care: %s)\n",
		 vout, vrect, tx[0] == P9222_TX_DATA_TX_ID ? tx[1] : 0,
		 flag & P9222_WATCHDOG_DIS ? "off" : "on", p9222_wd_names[chip->wd]);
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
		} else {
			p9222_care(chip, false);
		}
		if (chip->int_irq > 0 && chip->wd != P9222_WD_NONE)
			p9222_ack_int(chip);
	} else if (chip->online && ++chip->misses >= P9222_OFF_MISSES) {
		chip->misses = 0;
		WRITE_ONCE(chip->online, false);
		changed = true;
		dev_info(chip->dev, "left wireless charger\n");
	}

	if (changed)
		power_supply_changed(chip->psy);

	p9222_check_det(chip);

	if (chip->misses || time_before(jiffies, READ_ONCE(chip->fast_until)))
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
	"s2mpw03-charger",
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

	ret = match_string(p9222_wd_names, ARRAY_SIZE(p9222_wd_names), watchdog);
	if (ret < 0)
		return dev_err_probe(dev, ret, "watchdog=%s is unknown\n", watchdog);
	chip->wd = ret;

	chip->dev = dev;
	i2c_set_clientdata(client, chip);

	chip->regmap = devm_regmap_init_i2c(client, &p9222_regmap_config);
	if (IS_ERR(chip->regmap))
		return dev_err_probe(dev, PTR_ERR(chip->regmap),
				     "failed to init regmap\n");

	/*
	 * WPC_EN, high = receiver off. The bootloader leaves it driven low and
	 * that is the only level used here: it is taken as it is, and only a
	 * pin that is not a low output is set, as the vendor's probe does.
	 */
	chip->en_gpio = p9222_get_gpio(dev, "enable", GPIOD_ASIS);
	if (IS_ERR(chip->en_gpio))
		return PTR_ERR(chip->en_gpio);
	if (chip->en_gpio && (gpiod_get_direction(chip->en_gpio) ||
			      gpiod_get_raw_value_cansleep(chip->en_gpio))) {
		dev_warn(dev, "enable-gpios was not driven low\n");
		if (chip->wd != P9222_WD_NONE &&
		    gpiod_direction_output_raw(chip->en_gpio, 0))
			dev_warn(dev, "cannot drive enable-gpios low\n");
	}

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
		 * Forced falling edge (vendor): the handler defers the I2C
		 * ack to the work, a level trigger would storm meanwhile.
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

	dev_info(dev, "det %s (irq %d), int irq %d, enable %s, poll %u ms, watchdog %s\n",
		 chip->det_gpio ? "gpio" : "none", chip->det_irq,
		 chip->int_irq, chip->en_gpio ? "gpio" : "none", poll_ms,
		 p9222_wd_names[chip->wd]);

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
