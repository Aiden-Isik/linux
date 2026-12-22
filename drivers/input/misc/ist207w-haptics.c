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
 * The haptic block probably shares the chip with the IST207W touch
 * controller, whose driver may reset it. This driver therefore re-checks its
 * configuration before each effect and re-initialises the block when it was
 * lost.
 *
 * The chip drives the motor until it is told to stop, and no time limit of
 * its own is known. So the driver never lets the motor run longer than
 * max_pulse_ms, repeats a stop that failed, and stops the motor on errors,
 * suspend, shutdown and removal.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/jiffies.h>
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
#define IST_REG_SEARCH_DRV_RATIO3	0x1c
#define IST_REG_DRV_FREQ_H		0x1f
#define IST_REG_DRV_FREQ_L		0x20
#define IST_REG_RESO_FREQ_H		0x21
#define IST_REG_RESO_FREQ_L		0x22
/* table written from the device tree (hideep,regs-init), and nothing else */
#define IST_REG_TABLE_FIRST		0x30
#define IST_REG_TABLE_LAST		0x43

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

#define IST_MOTOR_CLK			25000000
/* values of the stock device tree; its strength is also the upper limit */
#define IST_DEFAULT_FREQ_DHZ		2100	/* 210.0 Hz */
#define IST_MAX_STRENGTH		0x4c
#define IST_DEFAULT_ADC_SAMPLING	0x86
/* limits of Samsung's vibrator core */
#define IST_MIN_FREQ_DHZ		1200
#define IST_MAX_FREQ_DHZ		3500
#define IST_MAX_PULSE_MS		10000

#define IST_READY_TRIES_PROBE		300
#define IST_READY_TRIES_PLAY		10
#define IST_STOP_TRIES			5
#define IST_STOP_RETRY_MS		100

static unsigned int max_pulse_ms = IST_MAX_PULSE_MS;
module_param(max_pulse_ms, uint, 0444);
MODULE_PARM_DESC(max_pulse_ms, "Longest time the motor may run without a pause (1 to 10000 ms, default 10000)");

struct ist207w_haptics {
	struct i2c_client *client;
	struct regmap *regmap;
	struct input_dev *input;
	struct gpio_desc *en_gpio;
	struct regulator *vdd;
	struct work_struct work;
	struct delayed_work limit_work;	/* time limit, and repeated stop */
	struct mutex lock;		/* protects the chip and the state below */

	bool erm;
	bool closed_loop;
	bool brake;
	u32 freq_dhz;
	u32 strength;
	u32 adc_sampling;
	u32 soft_en_delay_ms;
	u32 *init_regs;
	int num_init_regs;

	u16 level;		/* requested magnitude 0..0xffff, no lock */
	bool gap;		/* a stop was requested since the last work, no lock */

	bool running;		/* the motor runs, or may run */
	bool stopping;		/* a stop failed and is being repeated */
	bool expired;		/* time limit reached, wait for a stop request */
	unsigned long deadline;
	bool initialised;
	bool suspended;
};

static const struct regmap_config ist207w_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
	.cache_type = REGCACHE_NONE,
};

static u32 ist207w_freq_reg(struct ist207w_haptics *h)
{
	return IST_MOTOR_CLK * 10 / (h->freq_dhz << 4);
}

static int ist207w_write_freq(struct ist207w_haptics *h)
{
	u32 freq_reg = ist207w_freq_reg(h);
	int ret;

	ret = regmap_write(h->regmap, IST_REG_DRV_FREQ_H, freq_reg >> 8);
	ret = ret ?: regmap_write(h->regmap, IST_REG_DRV_FREQ_L, freq_reg & 0xff);
	ret = ret ?: regmap_write(h->regmap, IST_REG_RESO_FREQ_H, freq_reg >> 8);
	ret = ret ?: regmap_write(h->regmap, IST_REG_RESO_FREQ_L, freq_reg & 0xff);

	return ret;
}

/* ist207w_motor_platform_init() of Samsung's driver */
static int ist207w_hw_init(struct ist207w_haptics *h, int tries)
{
	struct device *dev = &h->client->dev;
	unsigned int val = 0;
	int i, ret;

	/* the controller firmware signals readiness with a zero flag */
	for (i = 0; i < tries; i++) {
		ret = regmap_read(h->regmap, IST_REG_COMM_FLAG, &val);
		if (!ret && val == 0)
			break;
		usleep_range(10000, 11000);
	}
	if (i == tries) {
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
		regmap_write(h->regmap, IST_REG_AP_COMM_EN, 0x00);
		regmap_write(h->regmap, IST_REG_SOFT_EN, SOFT_DISABLE);
		return ret;
	}

	h->initialised = true;

	return 0;
}

/* the touch driver may have reset the shared chip: check and redo init */
static int ist207w_ensure_init(struct ist207w_haptics *h)
{
	u32 freq_reg = ist207w_freq_reg(h);
	unsigned int val;

	if (h->initialised &&
	    !regmap_read(h->regmap, IST_REG_ADC_SAMPLING_TIME, &val) &&
	    val == h->adc_sampling &&
	    !regmap_read(h->regmap, IST_REG_DRV_FREQ_H, &val) &&
	    val == freq_reg >> 8 &&
	    !regmap_read(h->regmap, IST_REG_DRV_FREQ_L, &val) &&
	    val == (freq_reg & 0xff))
		return 0;

	h->initialised = false;

	return ist207w_hw_init(h, IST_READY_TRIES_PLAY);
}

/*
 * Stops the motor. If the chip does not take the command, the motor counts as
 * running and limit_work tries again until it does.
 */
static int ist207w_stop(struct ist207w_haptics *h)
{
	int i, ret;

	if (!h->running)
		return 0;

	for (i = 0; i < IST_STOP_TRIES; i++) {
		ret = regmap_write(h->regmap, IST_REG_MODE_00, MODE_00_STOP);
		if (!ret)
			break;
		usleep_range(1000, 2000);
	}
	gpiod_set_value_cansleep(h->en_gpio, 0);
	regmap_write(h->regmap, IST_REG_SOFT_EN, SOFT_DISABLE);

	if (ret) {
		dev_err_ratelimited(&h->client->dev,
				    "failed to stop the motor: %d\n", ret);
		h->stopping = true;
		h->deadline = jiffies;
		mod_delayed_work(system_highpri_wq, &h->limit_work,
				 msecs_to_jiffies(IST_STOP_RETRY_MS));
		return ret;
	}

	h->running = false;
	h->stopping = false;
	cancel_delayed_work(&h->limit_work);

	return 0;
}

static int ist207w_run(struct ist207w_haptics *h, u16 level)
{
	u8 strength = h->strength * level / 0xffff;
	int ret;

	ret = regmap_write(h->regmap, IST_REG_SOFT_EN, SOFT_ENABLE);
	if (ret)
		goto err_stop;
	if (h->soft_en_delay_ms)
		msleep(h->soft_en_delay_ms);

	ret = regmap_write(h->regmap, IST_REG_STRENGTH, strength);
	if (ret)
		goto err_stop;

	if (!h->running) {
		/* the limit counts from the start; a new level does not extend it */
		h->running = true;
		h->deadline = jiffies + msecs_to_jiffies(max_pulse_ms);
		mod_delayed_work(system_highpri_wq, &h->limit_work,
				 msecs_to_jiffies(max_pulse_ms));

		gpiod_set_value_cansleep(h->en_gpio, 1);
		ret = regmap_write(h->regmap, IST_REG_MODE_00, MODE_00_I2C_DRIVE);
		if (ret)
			goto err_stop;
	}

	return 0;

err_stop:
	/* the chip may have taken a command that was reported as failed */
	h->running = true;
	ist207w_stop(h);
	return ret;
}

static void ist207w_limit_work(struct work_struct *work)
{
	struct ist207w_haptics *h = container_of(to_delayed_work(work),
						 struct ist207w_haptics,
						 limit_work);

	guard(mutex)(&h->lock);

	/* a new pulse may have started while this waited for the lock */
	if (!h->running || time_before(jiffies, h->deadline))
		return;

	if (!h->stopping) {
		dev_warn_ratelimited(&h->client->dev,
				     "stopping the motor at the time limit\n");
		h->expired = true;
	}
	ist207w_stop(h);
}

static void ist207w_work(struct work_struct *work)
{
	struct ist207w_haptics *h = container_of(work, struct ist207w_haptics,
						 work);
	bool gap;
	u16 level;
	int ret;

	guard(mutex)(&h->lock);

	if (h->suspended)
		return;

	gap = xchg(&h->gap, false);
	level = READ_ONCE(h->level);
	if (gap || !level)
		h->expired = false;
	if (gap || !level || h->stopping) {
		if (ist207w_stop(h))
			return;
	}
	if (!level || h->expired)
		return;

	if (!h->running) {
		ret = ist207w_ensure_init(h);
		if (ret)
			return;
		/* that can take a while: is the effect still wanted? */
		level = READ_ONCE(h->level);
		if (!level)
			return;
	}

	ret = ist207w_run(h, level);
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

	WRITE_ONCE(h->level, level);
	if (!level)
		WRITE_ONCE(h->gap, true);
	queue_work(system_highpri_wq, &h->work);

	return 0;
}

static void ist207w_close(struct input_dev *dev)
{
	struct ist207w_haptics *h = input_get_drvdata(dev);

	cancel_work_sync(&h->work);
	guard(mutex)(&h->lock);
	WRITE_ONCE(h->level, 0);
	h->expired = false;
	ist207w_stop(h);
}

/* last stop: after this no work runs any more */
static void ist207w_teardown(void *data)
{
	struct ist207w_haptics *h = data;

	disable_work_sync(&h->work);
	disable_delayed_work_sync(&h->limit_work);
	guard(mutex)(&h->lock);
	if (ist207w_stop(h))
		dev_crit(&h->client->dev, "the motor may still be running\n");
}

static int ist207w_parse_props(struct ist207w_haptics *h)
{
	struct device *dev = &h->client->dev;
	const char *s;
	int i, n;

	if (!device_property_read_string(dev, "hideep,motor-type", &s))
		h->erm = !strcmp(s, "ERM");
	if (!device_property_read_string(dev, "hideep,loop-type", &s))
		h->closed_loop = !strcmp(s, "closed");
	h->brake = device_property_read_bool(dev, "hideep,brake");

	h->freq_dhz = IST_DEFAULT_FREQ_DHZ;
	device_property_read_u32(dev, "hideep,frequency-dhz", &h->freq_dhz);
	if (h->freq_dhz < IST_MIN_FREQ_DHZ || h->freq_dhz > IST_MAX_FREQ_DHZ)
		return dev_err_probe(dev, -EINVAL, "bad frequency %u\n", h->freq_dhz);

	h->strength = IST_MAX_STRENGTH;
	device_property_read_u32(dev, "hideep,strength", &h->strength);
	if (h->strength > IST_MAX_STRENGTH) {
		dev_warn(dev, "strength %#x limited to %#x\n", h->strength,
			 IST_MAX_STRENGTH);
		h->strength = IST_MAX_STRENGTH;
	}

	h->adc_sampling = IST_DEFAULT_ADC_SAMPLING;
	device_property_read_u32(dev, "hideep,adc-sampling-time", &h->adc_sampling);
	if (h->adc_sampling > 0xff)
		return dev_err_probe(dev, -EINVAL, "bad ADC sampling time\n");

	device_property_read_u32(dev, "hideep,soft-en-delay-ms", &h->soft_en_delay_ms);
	if (h->soft_en_delay_ms > 100)
		return dev_err_probe(dev, -EINVAL, "bad soft enable delay\n");

	n = device_property_count_u32(dev, "hideep,regs-init");
	if (n > 0) {
		h->init_regs = devm_kcalloc(dev, n, sizeof(u32), GFP_KERNEL);
		if (!h->init_regs)
			return -ENOMEM;
		device_property_read_u32_array(dev, "hideep,regs-init",
					       h->init_regs, n);
		for (i = 0; i < n; i += 2)
			if ((n & 1) || h->init_regs[i] < IST_REG_TABLE_FIRST ||
			    h->init_regs[i] > IST_REG_TABLE_LAST ||
			    h->init_regs[i + 1] > 0x7f)
				return dev_err_probe(dev, -EINVAL, "bad regs-init\n");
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
	INIT_DELAYED_WORK(&h->limit_work, ist207w_limit_work);
	max_pulse_ms = clamp(max_pulse_ms, 1U, IST_MAX_PULSE_MS);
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

	/* the stock device tree has a pin called motor_en, but does not drive it */
	h->en_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(h->en_gpio))
		return dev_err_probe(dev, PTR_ERR(h->en_gpio), "enable gpio\n");

	/* presence check, read only (as Samsung's probe does) */
	error = regmap_read(h->regmap, IST_REG_ADC_SAMPLING_TIME, &val);
	if (error)
		return dev_err_probe(dev, error, "no IST207W haptics at %#04x\n",
				     client->addr);
	dev_info(dev, "ADC sampling time register %#x\n", val);

	/* runs before vdd goes off and after the input device is gone */
	error = devm_add_action_or_reset(dev, ist207w_teardown, h);
	if (error)
		return error;

	/* left running by whoever used the chip before? */
	error = regmap_read(h->regmap, IST_REG_MODE_00, &val);
	if (error)
		return dev_err_probe(dev, error, "mode register\n");
	if (val != MODE_00_STOP) {
		dev_warn(dev, "mode register %#x, stopping the motor\n", val);
		guard(mutex)(&h->lock);
		h->running = true;
		error = ist207w_stop(h);
		if (error)
			return error;
	}

	error = ist207w_hw_init(h, IST_READY_TRIES_PROBE);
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

static void ist207w_shutdown(struct i2c_client *client)
{
	ist207w_teardown(i2c_get_clientdata(client));
}

static int ist207w_suspend(struct device *dev)
{
	struct ist207w_haptics *h = dev_get_drvdata(dev);
	int ret;

	cancel_work_sync(&h->work);
	guard(mutex)(&h->lock);
	ret = ist207w_stop(h);
	h->suspended = !ret;

	return ret;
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
	.shutdown = ist207w_shutdown,
};
module_i2c_driver(ist207w_haptics_driver);

MODULE_DESCRIPTION("HiDeep IST207W haptic motor driver (force feedback)");
MODULE_LICENSE("GPL");
