// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Samsung S2MPW03 RTC
 *
 * Ported from Samsung's 5.15 vendor driver
 * (drivers/rtc/samsung/pmic/rtc-s2mpw03.c).
 *
 * Copyright (C) 2013-2016 Samsung Electronics Co., Ltd
 */

#include <linux/bcd.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/mfd/s2mpw03.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/regmap.h>
#include <linux/rtc.h>

/* register layout of the S2MPW03 RTC block, binary mode */
enum {
	RTC_SEC = 0,
	RTC_MIN,
	RTC_HOUR,
	RTC_WEEKDAY,
	RTC_DATE,
	RTC_MONTH,
	RTC_YEAR,
	NR_RTC_CNT_REGS,
};

/* S2MPW03_RTC_REG_CTRL */
#define MODEL24_MASK		BIT(1)
/* S2MPW03_RTC_REG_UPDATE */
#define RTC_RUDR_MASK		BIT(0)	/* time/alarm registers -> buffer */
#define RTC_WUDR_MASK		BIT(1)	/* buffer -> time */
#define RTC_FREEZE_MASK		BIT(2)
#define RTC_AUDR_MASK		BIT(4)	/* buffer -> alarm */
/* hour register */
#define HOUR_PM_MASK		BIT(6)
/* alarm registers */
#define ALARM_ENABLE_MASK	BIT(7)

struct s2mpw03_rtc {
	struct device *dev;
	struct regmap *rtc;
	struct regmap *pmic;
	struct rtc_device *rtc_dev;
	struct mutex lock;
	int irq;
	bool alarm_enabled;
	u8 update_reg;
};

enum s2mpw03_rtc_op {
	S2MPW03_RTC_READ,
	S2MPW03_RTC_WRITE_TIME,
	S2MPW03_RTC_WRITE_ALARM,
};

static void s2mpw03_data_to_tm(const u8 *data, struct rtc_time *tm)
{
	tm->tm_sec = data[RTC_SEC] & 0x7f;
	tm->tm_min = data[RTC_MIN] & 0x7f;
	tm->tm_hour = data[RTC_HOUR] & 0x1f;
	tm->tm_wday = (data[RTC_WEEKDAY] & 0x7f) ?
		      __fls(data[RTC_WEEKDAY] & 0x7f) : 0;
	tm->tm_mday = data[RTC_DATE] & 0x1f;
	tm->tm_mon = (data[RTC_MONTH] & 0x0f) - 1;
	tm->tm_year = (data[RTC_YEAR] & 0x7f) + 100;
	tm->tm_yday = 0;
	tm->tm_isdst = 0;
}

static int s2mpw03_tm_to_data(const struct rtc_time *tm, u8 *data)
{
	if (tm->tm_year < 100 || tm->tm_year > 227)
		return -EINVAL;

	data[RTC_SEC] = tm->tm_sec;
	data[RTC_MIN] = tm->tm_min;
	data[RTC_HOUR] = tm->tm_hour;
	if (tm->tm_hour >= 12)
		data[RTC_HOUR] |= HOUR_PM_MASK;
	data[RTC_WEEKDAY] = BIT(tm->tm_wday);
	data[RTC_DATE] = tm->tm_mday;
	data[RTC_MONTH] = tm->tm_mon + 1;
	data[RTC_YEAR] = tm->tm_year - 100;
	return 0;
}

static int s2mpw03_rtc_update(struct s2mpw03_rtc *info,
			      enum s2mpw03_rtc_op op)
{
	u8 data;
	int ret;

	switch (op) {
	case S2MPW03_RTC_READ:
		data = RTC_RUDR_MASK;
		break;
	case S2MPW03_RTC_WRITE_TIME:
		data = RTC_WUDR_MASK;
		break;
	case S2MPW03_RTC_WRITE_ALARM:
		data = RTC_AUDR_MASK;
		break;
	default:
		return -EINVAL;
	}

	ret = regmap_write(info->rtc, S2MPW03_RTC_REG_UPDATE,
			   data | info->update_reg);
	if (ret)
		dev_err(info->dev, "failed to write update reg: %d\n", ret);
	else
		usleep_range(1000, 1200);	/* vendor: 1 ms */

	return ret;
}

static int s2mpw03_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct s2mpw03_rtc *info = dev_get_drvdata(dev);
	u8 data[NR_RTC_CNT_REGS];
	int ret;

	mutex_lock(&info->lock);
	ret = s2mpw03_rtc_update(info, S2MPW03_RTC_READ);
	if (!ret)
		ret = regmap_bulk_read(info->rtc, S2MPW03_RTC_REG_SEC, data,
				       NR_RTC_CNT_REGS);
	mutex_unlock(&info->lock);
	if (ret)
		return ret;

	s2mpw03_data_to_tm(data, tm);
	dev_dbg(dev, "read time %ptR\n", tm);
	return 0;
}

static int s2mpw03_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct s2mpw03_rtc *info = dev_get_drvdata(dev);
	u8 data[NR_RTC_CNT_REGS];
	int ret;

	ret = s2mpw03_tm_to_data(tm, data);
	if (ret)
		return ret;

	dev_dbg(dev, "set time %ptR\n", tm);

	mutex_lock(&info->lock);
	ret = regmap_bulk_write(info->rtc, S2MPW03_RTC_REG_SEC, data,
				NR_RTC_CNT_REGS);
	if (!ret)
		ret = s2mpw03_rtc_update(info, S2MPW03_RTC_WRITE_TIME);
	mutex_unlock(&info->lock);

	return ret;
}

static int s2mpw03_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct s2mpw03_rtc *info = dev_get_drvdata(dev);
	u8 data[NR_RTC_CNT_REGS];
	unsigned int val;
	int ret;

	mutex_lock(&info->lock);
	ret = s2mpw03_rtc_update(info, S2MPW03_RTC_READ);
	if (!ret)
		ret = regmap_bulk_read(info->rtc, S2MPW03_RTC_REG_A0SEC, data,
				       NR_RTC_CNT_REGS);
	if (ret)
		goto out;

	s2mpw03_data_to_tm(data, &alrm->time);
	alrm->enabled = info->alarm_enabled;
	alrm->pending = 0;

	ret = regmap_read(info->pmic, S2MPW03_PMIC_REG_STATUS2, &val);
	if (!ret && (val & S2MPW03_STATUS2_RTCA0E))
		alrm->pending = 1;
out:
	mutex_unlock(&info->lock);
	return ret;
}

static void s2mpw03_rtc_set_alarm_enable(struct s2mpw03_rtc *info,
					 bool enabled)
{
	if (enabled && !info->alarm_enabled) {
		info->alarm_enabled = true;
		enable_irq(info->irq);
	} else if (!enabled && info->alarm_enabled) {
		info->alarm_enabled = false;
		disable_irq(info->irq);
	}
}

static int s2mpw03_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct s2mpw03_rtc *info = dev_get_drvdata(dev);
	u8 data[NR_RTC_CNT_REGS];
	int ret, i;

	ret = s2mpw03_tm_to_data(&alrm->time, data);
	if (ret)
		return ret;

	dev_dbg(dev, "set alarm %ptR enabled %d\n", &alrm->time,
		alrm->enabled);

	mutex_lock(&info->lock);

	/* First disable the alarm (vendor "alarm_check" path) */
	ret = regmap_bulk_write(info->rtc, S2MPW03_RTC_REG_A0SEC, data,
				NR_RTC_CNT_REGS);
	if (!ret)
		ret = s2mpw03_rtc_update(info, S2MPW03_RTC_WRITE_ALARM);
	if (ret)
		goto out;

	/*
	 * Match on everything but the weekday: the vendor notes the alarm
	 * does not fire when the weekday does not fit the date.
	 */
	for (i = 0; i < NR_RTC_CNT_REGS; i++)
		if (i != RTC_WEEKDAY)
			data[i] |= ALARM_ENABLE_MASK;

	ret = regmap_bulk_write(info->rtc, S2MPW03_RTC_REG_A0SEC, data,
				NR_RTC_CNT_REGS);
	if (!ret)
		ret = s2mpw03_rtc_update(info, S2MPW03_RTC_WRITE_ALARM);
	if (ret)
		goto out;

	s2mpw03_rtc_set_alarm_enable(info, alrm->enabled);
out:
	mutex_unlock(&info->lock);
	return ret;
}

static int s2mpw03_rtc_alarm_irq_enable(struct device *dev,
					unsigned int enabled)
{
	struct s2mpw03_rtc *info = dev_get_drvdata(dev);

	mutex_lock(&info->lock);
	s2mpw03_rtc_set_alarm_enable(info, enabled);
	mutex_unlock(&info->lock);
	return 0;
}

static irqreturn_t s2mpw03_rtc_alarm_irq(int irq, void *data)
{
	struct s2mpw03_rtc *info = data;

	dev_dbg(info->dev, "alarm irq\n");
	rtc_update_irq(info->rtc_dev, 1, RTC_IRQF | RTC_AF);
	return IRQ_HANDLED;
}

static const struct rtc_class_ops s2mpw03_rtc_ops = {
	.read_time = s2mpw03_rtc_read_time,
	.set_time = s2mpw03_rtc_set_time,
	.read_alarm = s2mpw03_rtc_read_alarm,
	.set_alarm = s2mpw03_rtc_set_alarm,
	.alarm_irq_enable = s2mpw03_rtc_alarm_irq_enable,
};

static int s2mpw03_rtc_init_reg(struct s2mpw03_rtc *info)
{
	unsigned int update_val, ctrl_val, capsel_val;
	int ret;

	ret = regmap_read(info->rtc, S2MPW03_RTC_REG_UPDATE, &update_val);
	if (ret)
		return ret;

	/* keep the other bits (e.g. wake enable) of the update register */
	info->update_reg = update_val & ~(RTC_WUDR_MASK | RTC_FREEZE_MASK |
					  RTC_RUDR_MASK | RTC_AUDR_MASK);
	ret = regmap_write(info->rtc, S2MPW03_RTC_REG_UPDATE,
			   info->update_reg);
	if (ret)
		return ret;

	s2mpw03_rtc_update(info, S2MPW03_RTC_READ);

	ret = regmap_read(info->rtc, S2MPW03_RTC_REG_CTRL, &ctrl_val);
	if (ret)
		return ret;
	ret = regmap_read(info->rtc, S2MPW03_RTC_REG_CAPSEL, &capsel_val);
	if (ret)
		return ret;

	dev_info(info->dev, "CTRL 0x%02x CAPSEL 0x%02x UPDATE 0x%02x\n",
		 ctrl_val, capsel_val, update_val);

	/* Already set up (by the bootloader / Android): leave it alone */
	if ((ctrl_val & MODEL24_MASK) && ((capsel_val & 0xf0) == 0xf0))
		return 0;

	/* RTC was reset: binary mode, 24 hour mode */
	dev_warn(info->dev, "RTC was reset, initialising\n");
	ret = regmap_write(info->rtc, S2MPW03_RTC_REG_CTRL, MODEL24_MASK);
	if (ret)
		return ret;
	ret = s2mpw03_rtc_update(info, S2MPW03_RTC_WRITE_ALARM);
	if (ret)
		return ret;

	return regmap_write(info->rtc, S2MPW03_RTC_REG_CAPSEL,
			    capsel_val | 0xf0);
}

static int s2mpw03_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct s2mpw03_rtc *info;
	int ret;

	info = devm_kzalloc(dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	info->dev = dev;
	mutex_init(&info->lock);
	platform_set_drvdata(pdev, info);

	info->rtc = dev_get_regmap(dev->parent, S2MPW03_REGMAP_RTC);
	info->pmic = dev_get_regmap(dev->parent, S2MPW03_REGMAP_PMIC);
	if (!info->rtc || !info->pmic)
		return dev_err_probe(dev, -ENODEV, "no regmap\n");

	info->irq = platform_get_irq_byname(pdev, "alarm");
	if (info->irq < 0)
		return info->irq;

	ret = s2mpw03_rtc_init_reg(info);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init RTC\n");

	info->rtc_dev = devm_rtc_allocate_device(dev);
	if (IS_ERR(info->rtc_dev))
		return PTR_ERR(info->rtc_dev);

	info->rtc_dev->ops = &s2mpw03_rtc_ops;
	info->rtc_dev->range_min = RTC_TIMESTAMP_BEGIN_2000;
	info->rtc_dev->range_max = mktime64(2127, 12, 31, 23, 59, 59);

	ret = devm_request_threaded_irq(dev, info->irq, NULL,
					s2mpw03_rtc_alarm_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"rtc-alarm0", info);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request alarm irq\n");

	/* The alarm wakes the watch: forwarded by the MFD to its parent */
	device_init_wakeup(dev, true);
	ret = dev_pm_set_wake_irq(dev, info->irq);
	if (ret)
		dev_warn(dev, "failed to set wake irq: %d\n", ret);

	return devm_rtc_register_device(info->rtc_dev);
}

static void s2mpw03_rtc_remove(struct platform_device *pdev)
{
	dev_pm_clear_wake_irq(&pdev->dev);
}

static const struct platform_device_id s2mpw03_rtc_id[] = {
	{ "s2mpw03-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(platform, s2mpw03_rtc_id);

static const struct of_device_id s2mpw03_rtc_of_match[] = {
	{ .compatible = "samsung,s2mpw03-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpw03_rtc_of_match);

static struct platform_driver s2mpw03_rtc_driver = {
	.driver = {
		.name = "s2mpw03-rtc",
		.of_match_table = s2mpw03_rtc_of_match,
	},
	.probe = s2mpw03_rtc_probe,
	.remove = s2mpw03_rtc_remove,
	.id_table = s2mpw03_rtc_id,
};
module_platform_driver(s2mpw03_rtc_driver);

MODULE_DESCRIPTION("Samsung S2MPW03 RTC driver");
MODULE_LICENSE("GPL");
