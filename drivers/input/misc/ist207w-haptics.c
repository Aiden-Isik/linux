// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * HiDeep IST207W LRA/ERM haptic driver (Samsung Galaxy Watch FE)
 *
 * Force feedback (memless rumble) front end for the vibration motor driver
 * Samsung's kernel calls "ist207w_motor" (drivers/vibrator/hideep/ist207w).
 * The register programming follows that driver; Samsung's sec_vibrator
 * sysfs/HAL glue is replaced by an input device, which is what AsteroidOS'
 * ngfd (ffmemless plugin) drives.
 *
 * The haptic block appears to share the chip with the IST207W touch
 * controller: Samsung's touch driver calls a motor "reset handler" after it
 * resets the controller. This driver therefore re-checks its configuration
 * before each effect and re-initialises the block when it was lost.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define IST_REG_MODE_00			0x00
#define IST_REG_MODE_01			0x01
#define IST_REG_AP_COMM_EN		0x02
#define IST_REG_COMM_FLAG		0x0f
#define IST_REG_SOFT_EN			0x10
#define IST_REG_STRENGTH		0x11
#define IST_REG_ADC_SAMPLING_TIME	0x12
#define IST_REG_MODE_13			0x13
#define IST_REG_OVER_DRV		0x14
#define IST_REG_SEARCH_DRV_RATIO3	0x1c
#define IST_REG_DRV_FREQ_H		0x1f
#define IST_REG_DRV_FREQ_L		0x20
#define IST_REG_RESO_FREQ_H		0x21
#define IST_REG_RESO_FREQ_L		0x22

#define MODE_00_I2C_DRIVE		0x05
#define MODE_00_STOP			0x00

#define MODE_01_MASK			0x1b
#define MODE_01_SHIFT_DRV_MODE		4
#define MODE_01_SHIFT_NBREAK_EN		3
#define MODE_01_DEFAULT_PGA_BEMP_GAIN	0x02

#define MODE_13_MASK			0xf9
#define MODE_13_SHIFT_ERM_NLRA		0

#define SOFT_DISABLE			0x00
#define SOFT_ENABLE			0x01

#define STRENGTH_MASK			0x7f
#define OVER_DRV_SHIFT_EN		7

#define IST_MOTOR_CLK			25000000
/* defaults from Samsung's driver; the stock DT values are unknown */
#define IST_DEFAULT_FREQ_DHZ		2050	/* 205.0 Hz, TODO live-dt */
#define IST_DEFAULT_STRENGTH		0x56
#define IST_DEFAULT_ADC_SAMPLING	0x86

struct ist207w_haptics {
	struct i2c_client *client;
	struct regmap *regmap;
	struct input_dev *input;
	struct gpio_desc *en_gpio;
	struct regulator *vdd;
	struct work_struct work;
	struct mutex lock;

	bool erm;
	bool closed_loop;
	bool brake;
	u32 freq_dhz;
	u32 strength;
	u32 adc_sampling;
	u32 soft_en_delay_ms;
	u32 overdrive_num;
	u32 *init_regs;
	int num_init_regs;

	u16 level;		/* requested magnitude 0..0xffff */
	bool running;
	bool initialised;
	bool suspended;
};

static const struct regmap_config ist207w_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
	.cache_type = REGCACHE_NONE,
};

static int ist207w_write_freq(struct ist207w_haptics *h)
{
	u32 freq_reg = (IST_MOTOR_CLK * 10ULL) / (h->freq_dhz << 4);
	int ret;

	ret = regmap_write(h->regmap, IST_REG_DRV_FREQ_H, freq_reg >> 8);
	ret = ret ?: regmap_write(h->regmap, IST_REG_DRV_FREQ_L, freq_reg & 0xff);
	ret = ret ?: regmap_write(h->regmap, IST_REG_RESO_FREQ_H, freq_reg >> 8);
	ret = ret ?: regmap_write(h->regmap, IST_REG_RESO_FREQ_L, freq_reg & 0xff);

	return ret;
}

/* ist207w_motor_platform_init() of Samsung's driver */
static int ist207w_hw_init(struct ist207w_haptics *h)
{
	struct device *dev = &h->client->dev;
	unsigned int val;
	int i, ret;

	/* the controller firmware signals readiness with a zero flag */
	for (i = 0; i < 300; i++) {
		ret = regmap_read(h->regmap, IST_REG_COMM_FLAG, &val);
		if (!ret && val == 0)
			break;
		usleep_range(10000, 11000);
	}
	if (i == 300) {
		dev_err(dev, "controller not ready (flag %#x, ret %d)\n", val, ret);
		return ret ?: -ETIMEDOUT;
	}

	ret = regmap_write(h->regmap, IST_REG_SOFT_EN, SOFT_ENABLE);
	if (ret)
		return ret;
	if (h->soft_en_delay_ms)
		msleep(h->soft_en_delay_ms);

	ret = regmap_write(h->regmap, IST_REG_AP_COMM_EN, 0x01);

	val = (h->closed_loop << MODE_01_SHIFT_DRV_MODE) |
	      ((h->brake ? 0 : 1) << MODE_01_SHIFT_NBREAK_EN) |
	      MODE_01_DEFAULT_PGA_BEMP_GAIN;
	ret = ret ?: regmap_update_bits(h->regmap, IST_REG_MODE_01,
					MODE_01_MASK, val);
	ret = ret ?: regmap_write(h->regmap, IST_REG_ADC_SAMPLING_TIME,
				  h->adc_sampling);
	ret = ret ?: regmap_update_bits(h->regmap, IST_REG_MODE_13, MODE_13_MASK,
					h->erm << MODE_13_SHIFT_ERM_NLRA);
	ret = ret ?: regmap_write(h->regmap, IST_REG_SEARCH_DRV_RATIO3, 0x33);
	ret = ret ?: ist207w_write_freq(h);

	for (i = 0; !ret && i < h->num_init_regs; i++)
		ret = regmap_write(h->regmap, h->init_regs[2 * i],
				   h->init_regs[2 * i + 1]);

	ret = ret ?: regmap_write(h->regmap, IST_REG_AP_COMM_EN, 0x00);
	ret = ret ?: regmap_write(h->regmap, IST_REG_SOFT_EN, SOFT_DISABLE);
	if (ret) {
		dev_err(dev, "init failed: %d\n", ret);
		return ret;
	}

	h->initialised = true;

	return 0;
}

/* the touch driver may have reset the shared chip: check and redo init */
static int ist207w_ensure_init(struct ist207w_haptics *h)
{
	unsigned int val;

	if (h->initialised &&
	    !regmap_read(h->regmap, IST_REG_ADC_SAMPLING_TIME, &val) &&
	    val == h->adc_sampling)
		return 0;

	h->initialised = false;

	return ist207w_hw_init(h);
}

static int ist207w_run(struct ist207w_haptics *h)
{
	u8 strength = h->strength * h->level / 0xffff;
	int ret;

	ret = regmap_write(h->regmap, IST_REG_SOFT_EN, SOFT_ENABLE);
	if (ret)
		return ret;
	if (h->soft_en_delay_ms)
		msleep(h->soft_en_delay_ms);

	if (h->overdrive_num) {
		ret = regmap_write(h->regmap, IST_REG_OVER_DRV,
				   (1 << OVER_DRV_SHIFT_EN) |
				   (h->overdrive_num & 0x7f));
		if (ret)
			return ret;
	}

	ret = regmap_write(h->regmap, IST_REG_STRENGTH, strength & STRENGTH_MASK);
	if (ret)
		return ret;

	if (!h->running) {
		gpiod_set_value_cansleep(h->en_gpio, 1);
		ret = regmap_write(h->regmap, IST_REG_MODE_00, MODE_00_I2C_DRIVE);
		if (ret)
			return ret;
		h->running = true;
	}

	return 0;
}

static void ist207w_stop(struct ist207w_haptics *h)
{
	if (!h->running)
		return;

	regmap_write(h->regmap, IST_REG_MODE_00, MODE_00_STOP);
	gpiod_set_value_cansleep(h->en_gpio, 0);
	regmap_write(h->regmap, IST_REG_SOFT_EN, SOFT_DISABLE);
	h->running = false;
}

static void ist207w_work(struct work_struct *work)
{
	struct ist207w_haptics *h = container_of(work, struct ist207w_haptics,
						 work);
	int ret;

	guard(mutex)(&h->lock);

	if (h->suspended)
		return;

	if (!h->level) {
		ist207w_stop(h);
		return;
	}

	if (!h->running) {
		ret = ist207w_ensure_init(h);
		if (ret)
			return;
	}

	ret = ist207w_run(h);
	if (ret)
		dev_err_ratelimited(&h->client->dev, "failed to start: %d\n", ret);
}

static int ist207w_play_effect(struct input_dev *dev, void *data,
			       struct ff_effect *effect)
{
	struct ist207w_haptics *h = input_get_drvdata(dev);
	u16 level = effect->u.rumble.strong_magnitude;

	if (!level)
		level = effect->u.rumble.weak_magnitude;

	h->level = level;
	schedule_work(&h->work);

	return 0;
}

static void ist207w_close(struct input_dev *dev)
{
	struct ist207w_haptics *h = input_get_drvdata(dev);

	cancel_work_sync(&h->work);
	guard(mutex)(&h->lock);
	h->level = 0;
	ist207w_stop(h);
}

static int ist207w_parse_props(struct ist207w_haptics *h)
{
	struct device *dev = &h->client->dev;
	const char *s;
	int n;

	/* Samsung's property names are accepted too */
	if (!device_property_read_string(dev, "hideep,motor-type", &s) ||
	    !device_property_read_string(dev, "ist207w_motor,motor-type", &s))
		h->erm = !strcmp(s, "ERM");

	if (!device_property_read_string(dev, "hideep,loop-type", &s) ||
	    !device_property_read_string(dev, "ist207w_motor,loop-type", &s))
		h->closed_loop = !strcmp(s, "closed");

	h->brake = device_property_read_bool(dev, "hideep,brake") ||
		   device_property_read_bool(dev, "ist207w_motor,break-on");

	h->freq_dhz = IST_DEFAULT_FREQ_DHZ;
	if (device_property_read_u32(dev, "hideep,frequency-dhz", &h->freq_dhz))
		device_property_read_u32(dev, "ist207w_motor,frequency", &h->freq_dhz);
	if (!h->freq_dhz)
		h->freq_dhz = IST_DEFAULT_FREQ_DHZ;

	h->strength = IST_DEFAULT_STRENGTH;
	if (device_property_read_u32(dev, "hideep,strength", &h->strength))
		device_property_read_u32(dev, "ist207w_motor,strength", &h->strength);
	h->strength &= STRENGTH_MASK;

	h->adc_sampling = IST_DEFAULT_ADC_SAMPLING;
	if (device_property_read_u32(dev, "hideep,adc-sampling-time", &h->adc_sampling))
		device_property_read_u32(dev, "ist207w_motor,adc-sampling-time",
					 &h->adc_sampling);

	if (device_property_read_u32(dev, "hideep,soft-en-delay-ms", &h->soft_en_delay_ms))
		device_property_read_u32(dev, "ist207w_motor,soft-en-delay-ms",
					 &h->soft_en_delay_ms);

	if (device_property_read_u32(dev, "hideep,overdrive-num", &h->overdrive_num))
		device_property_read_u32(dev, "ist207w_motor,overdrive-num",
					 &h->overdrive_num);

	n = device_property_count_u32(dev, "ist207w_motor,regs-init");
	if (n > 0 && !(n & 1)) {
		h->init_regs = devm_kcalloc(dev, n, sizeof(u32), GFP_KERNEL);
		if (!h->init_regs)
			return -ENOMEM;
		device_property_read_u32_array(dev, "ist207w_motor,regs-init",
					       h->init_regs, n);
		h->num_init_regs = n / 2;
	}

	dev_info(dev, "%s, %s loop, %u.%u Hz, strength %#x\n",
		 h->erm ? "ERM" : "LRA", h->closed_loop ? "closed" : "open",
		 h->freq_dhz / 10, h->freq_dhz % 10, h->strength);

	return 0;
}

static void ist207w_disable_vdd(void *data)
{
	regulator_disable(data);
}

static int ist207w_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ist207w_haptics *h;
	unsigned int val;
	int error;

	h = devm_kzalloc(dev, sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;

	h->client = client;
	mutex_init(&h->lock);
	INIT_WORK(&h->work, ist207w_work);
	i2c_set_clientdata(client, h);

	error = ist207w_parse_props(h);
	if (error)
		return error;

	h->regmap = devm_regmap_init_i2c(client, &ist207w_regmap_config);
	if (IS_ERR(h->regmap))
		return PTR_ERR(h->regmap);

	h->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(h->vdd)) {
		if (PTR_ERR(h->vdd) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(h->vdd), "vdd supply\n");
		h->vdd = NULL;
	} else {
		error = regulator_enable(h->vdd);
		if (error)
			return dev_err_probe(dev, error, "failed to enable vdd\n");
		error = devm_add_action_or_reset(dev, ist207w_disable_vdd, h->vdd);
		if (error)
			return error;
	}

	h->en_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(h->en_gpio))
		return dev_err_probe(dev, PTR_ERR(h->en_gpio), "enable gpio\n");

	/* presence check, read only (as Samsung's probe does) */
	error = regmap_read(h->regmap, IST_REG_ADC_SAMPLING_TIME, &val);
	if (error)
		return dev_err_probe(dev, error, "no IST207W haptics at %#04x\n",
				     client->addr);
	dev_info(dev, "ADC sampling time register %#x\n", val);

	error = ist207w_hw_init(h);
	if (error)
		return dev_err_probe(dev, error, "hardware init failed\n");

	h->input = devm_input_allocate_device(dev);
	if (!h->input)
		return -ENOMEM;

	h->input->name = "ist207w-haptics";
	h->input->id.bustype = BUS_I2C;
	h->input->close = ist207w_close;
	input_set_drvdata(h->input, h);
	input_set_capability(h->input, EV_FF, FF_RUMBLE);

	error = input_ff_create_memless(h->input, NULL, ist207w_play_effect);
	if (error)
		return dev_err_probe(dev, error, "ff-memless setup failed\n");

	error = input_register_device(h->input);
	if (error)
		return dev_err_probe(dev, error, "input registration failed\n");

	return 0;
}

static void ist207w_remove(struct i2c_client *client)
{
	struct ist207w_haptics *h = i2c_get_clientdata(client);

	cancel_work_sync(&h->work);
	guard(mutex)(&h->lock);
	ist207w_stop(h);
}

static int ist207w_suspend(struct device *dev)
{
	struct ist207w_haptics *h = dev_get_drvdata(dev);

	cancel_work_sync(&h->work);
	guard(mutex)(&h->lock);
	h->suspended = true;
	ist207w_stop(h);

	return 0;
}

static int ist207w_resume(struct device *dev)
{
	struct ist207w_haptics *h = dev_get_drvdata(dev);

	guard(mutex)(&h->lock);
	h->suspended = false;

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ist207w_pm_ops, ist207w_suspend, ist207w_resume);

static const struct i2c_device_id ist207w_id[] = {
	{ "ist207w-haptics" },
	{ "ist207w_motor" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ist207w_id);

static const struct of_device_id ist207w_of_match[] = {
	{ .compatible = "hideep,ist207w-haptics" },
	{ }
};
MODULE_DEVICE_TABLE(of, ist207w_of_match);

static struct i2c_driver ist207w_haptics_driver = {
	.driver = {
		.name = "ist207w-haptics",
		.of_match_table = ist207w_of_match,
		.pm = pm_sleep_ptr(&ist207w_pm_ops),
	},
	.id_table = ist207w_id,
	.probe = ist207w_probe,
	.remove = ist207w_remove,
};
module_i2c_driver(ist207w_haptics_driver);

MODULE_DESCRIPTION("HiDeep IST207W haptic motor driver (force feedback)");
MODULE_LICENSE("GPL");
