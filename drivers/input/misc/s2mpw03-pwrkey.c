// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Samsung S2MPW03 power key
 *
 * Based on Samsung's 5.15 vendor driver
 * (drivers/input/keyboard/samsung/pmic/s2mpw03_key.c): the PMIC raises
 * PWRONR when the key is pressed and PWRONF when it is released.
 *
 * Copyright (C) 2016 Samsung Electronics
 */

#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/mfd/s2mpw03.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/pm_wakeirq.h>

struct s2mpw03_pwrkey {
	struct device *dev;
	struct input_dev *input;
	unsigned int code;
	bool pressed;
};

static void s2mpw03_pwrkey_report(struct s2mpw03_pwrkey *key, bool pressed)
{
	if (pressed == key->pressed) {
		/*
		 * An edge got lost (e.g. both edges while suspended): emit the
		 * missing opposite event so userspace sees a full press.
		 */
		input_report_key(key->input, key->code, !pressed);
		input_sync(key->input);
	}

	key->pressed = pressed;
	input_report_key(key->input, key->code, pressed);
	input_sync(key->input);

	/* let userspace (mce) handle the event before suspending again */
	pm_wakeup_event(key->dev, 500);
}

static irqreturn_t s2mpw03_pwrkey_press_irq(int irq, void *data)
{
	s2mpw03_pwrkey_report(data, true);
	return IRQ_HANDLED;
}

static irqreturn_t s2mpw03_pwrkey_release_irq(int irq, void *data)
{
	struct s2mpw03_pwrkey *key = data;

	if (!key->pressed) {
		/* press edge missed (woken up by the press): full click */
		s2mpw03_pwrkey_report(key, true);
	}
	s2mpw03_pwrkey_report(key, false);
	return IRQ_HANDLED;
}

static int s2mpw03_pwrkey_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct s2mpw03_pwrkey *key;
	int irq_press, irq_release, ret;

	key = devm_kzalloc(dev, sizeof(*key), GFP_KERNEL);
	if (!key)
		return -ENOMEM;

	key->dev = dev;
	key->code = KEY_POWER;
	if (dev->of_node)
		of_property_read_u32(dev->of_node, "linux,code", &key->code);

	irq_press = platform_get_irq_byname(pdev, "pwronr");
	if (irq_press < 0)
		return irq_press;
	irq_release = platform_get_irq_byname(pdev, "pwronf");
	if (irq_release < 0)
		return irq_release;

	key->input = devm_input_allocate_device(dev);
	if (!key->input)
		return -ENOMEM;

	key->input->name = "s2mpw03-power-key";
	key->input->phys = "s2mpw03-power-key/input0";
	key->input->id.bustype = BUS_HOST;
	input_set_capability(key->input, EV_KEY, key->code);
	input_set_drvdata(key->input, key);

	ret = devm_request_threaded_irq(dev, irq_press, NULL,
					s2mpw03_pwrkey_press_irq,
					IRQF_ONESHOT, "s2mpw03-pwronr", key);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request pwronr\n");

	ret = devm_request_threaded_irq(dev, irq_release, NULL,
					s2mpw03_pwrkey_release_irq,
					IRQF_ONESHOT, "s2mpw03-pwronf", key);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request pwronf\n");

	ret = input_register_device(key->input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input\n");

	device_init_wakeup(dev, true);
	ret = dev_pm_set_wake_irq(dev, irq_press);
	if (ret)
		dev_warn(dev, "failed to set wake irq: %d\n", ret);

	platform_set_drvdata(pdev, key);
	return 0;
}

static void s2mpw03_pwrkey_remove(struct platform_device *pdev)
{
	dev_pm_clear_wake_irq(&pdev->dev);
}

static const struct platform_device_id s2mpw03_pwrkey_id[] = {
	{ "s2mpw03-power-key" },
	{ }
};
MODULE_DEVICE_TABLE(platform, s2mpw03_pwrkey_id);

static const struct of_device_id s2mpw03_pwrkey_of_match[] = {
	{ .compatible = "samsung,s2mpw03-power-key" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpw03_pwrkey_of_match);

static struct platform_driver s2mpw03_pwrkey_driver = {
	.driver = {
		.name = "s2mpw03-power-key",
		.of_match_table = s2mpw03_pwrkey_of_match,
	},
	.probe = s2mpw03_pwrkey_probe,
	.remove = s2mpw03_pwrkey_remove,
	.id_table = s2mpw03_pwrkey_id,
};
module_platform_driver(s2mpw03_pwrkey_driver);

MODULE_DESCRIPTION("Samsung S2MPW03 power key driver");
MODULE_LICENSE("GPL");
