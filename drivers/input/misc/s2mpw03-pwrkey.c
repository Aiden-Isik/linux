// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Samsung S2MPW03 power key
 *
 * Based on Samsung's 5.15 vendor driver
 * (drivers/input/keyboard/samsung/pmic/s2mpw03_key.c). That one uses the
 * PWRONR (pressed) and PWRONF (released) interrupts. Here the PMIC interrupt
 * is not used, enabling it takes PMIC writes, so the key is polled: STATUS1
 * bit 0 is read ten times per second while the input device is open. This
 * driver writes nothing.
 *
 * Consequences: a press shorter than the poll interval can be missed, and the
 * key cannot wake the system from suspend.
 *
 * The bit is set while the key is pressed: it reads 0 on a watch at rest, and
 * the vendor's reboot code waits for it to become 0 before it cuts the power
 * (s2mpw03_read_pwron_status()).
 *
 * Copyright (C) 2016 Samsung Electronics
 */

#include <linux/device.h>
#include <linux/input.h>
#include <linux/mfd/s2mpw03.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

/* also the minimum: every poll is a message to the firmware */
#define S2MPW03_PWRKEY_POLL_MS		100
#define S2MPW03_PWRKEY_POLL_MAX_MS	1000

/* release the key when the PMIC has not answered this often in a row */
#define S2MPW03_PWRKEY_MAX_ERRORS	3

struct s2mpw03_pwrkey {
	struct device *dev;
	struct regmap *pmic;
	u32 code;
	unsigned int errors;
};

static void s2mpw03_pwrkey_poll(struct input_dev *input)
{
	struct s2mpw03_pwrkey *key = input_get_drvdata(input);
	bool pressed = false;
	unsigned int sts;
	int ret;

	ret = regmap_read(key->pmic, S2MPW03_PMIC_REG_STATUS1, &sts);
	if (ret) {
		if (!key->errors)
			dev_err(key->dev, "status read failed: %d\n", ret);
		/* a key that hangs would be taken for a long press */
		if (key->errors < S2MPW03_PWRKEY_MAX_ERRORS &&
		    ++key->errors < S2MPW03_PWRKEY_MAX_ERRORS)
			return;
	} else {
		key->errors = 0;
		pressed = sts & S2MPW03_STATUS1_PWRON;
	}

	/* the input core drops reports that change nothing */
	input_report_key(input, key->code, pressed);
	input_sync(input);
}

static int s2mpw03_pwrkey_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct s2mpw03_pwrkey *key;
	struct input_dev *input;
	unsigned int sts;
	int ret;

	key = devm_kzalloc(dev, sizeof(*key), GFP_KERNEL);
	if (!key)
		return -ENOMEM;

	key->dev = dev;
	key->pmic = dev_get_regmap(dev->parent, S2MPW03_REGMAP_PMIC);
	if (!key->pmic)
		return dev_err_probe(dev, -ENODEV, "parent has no regmap\n");

	key->code = KEY_POWER;
	device_property_read_u32(dev, "linux,code", &key->code);

	ret = regmap_read(key->pmic, S2MPW03_PMIC_REG_STATUS1, &sts);
	if (ret)
		return dev_err_probe(dev, ret, "PMIC status unreadable\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	input->name = "s2mpw03-power-key";
	input->phys = "s2mpw03-power-key/input0";
	input->id.bustype = BUS_HOST;
	input_set_capability(input, EV_KEY, key->code);
	input_set_drvdata(input, key);

	ret = input_setup_polling(input, s2mpw03_pwrkey_poll);
	if (ret)
		return ret;
	input_set_poll_interval(input, S2MPW03_PWRKEY_POLL_MS);
	input_set_min_poll_interval(input, S2MPW03_PWRKEY_POLL_MS);
	input_set_max_poll_interval(input, S2MPW03_PWRKEY_POLL_MAX_MS);

	ret = input_register_device(input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input\n");

	dev_info(dev, "PMIC STATUS1 0x%02x: key %s\n", sts,
		 sts & S2MPW03_STATUS1_PWRON ? "pressed" : "released");
	return 0;
}

static const struct platform_device_id s2mpw03_pwrkey_id[] = {
	{ "s2mpw03-power-key" },
	{ }
};

static const struct of_device_id s2mpw03_pwrkey_of_match[] = {
	{ .compatible = "samsung,s2mpw03-power-key" },
	{ }
};
/* Bring-up: no MODULE_DEVICE_TABLE() on purpose, load by hand only */

static struct platform_driver s2mpw03_pwrkey_driver = {
	.driver = {
		.name = "s2mpw03-power-key",
		.of_match_table = s2mpw03_pwrkey_of_match,
	},
	.probe = s2mpw03_pwrkey_probe,
	.id_table = s2mpw03_pwrkey_id,
};
module_platform_driver(s2mpw03_pwrkey_driver);

MODULE_DESCRIPTION("Samsung S2MPW03 power key driver");
MODULE_LICENSE("GPL");
