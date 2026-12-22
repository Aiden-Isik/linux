// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiDeep IST207W touchscreen with touch bezel (Samsung Galaxy Watch FE)
 *
 * The IST207W speaks a variant of the HiDeep "protocol 2.0" that the
 * generic hideep driver does not handle: 12 byte touch records with a
 * bezel angle, wheel events in the touch report, register reads that need
 * a stop condition and a short pause between the address write and the
 * data read, and no flash information (DWZ) the generic driver insists on.
 * The firmware is already in the controller's flash; this driver never
 * writes it.
 *
 * Based on drivers/input/touchscreen/hideep.c and on Samsung's ist207wq
 * driver (drivers/input/touchscreen/hideep/ist207wq in the Galaxy Watch
 * kernel source):
 * Copyright (C) 2012 Hideep, Inc.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#define IST207W_TS_NAME			"HiDeep IST207W Touchscreen"
#define IST207W_BEZEL_NAME		"HiDeep IST207W Bezel"

/* register map (16 bit addresses, little endian on the wire) */
#define IST207W_INFO_ADDR		0x0000	/* integrity magic */
#define IST207W_VR_INFO_ADDR		0x0006
#define IST207W_RES_X_ADDR		0x0028
#define IST207W_EVENT_COUNT_ADDR	0x0240	/* touch count, fw state */
#define IST207W_TOUCH_DATA_ADDR		0x0242

#define IST207W_RESET_CMD		0x9800
#define IST207W_BEZEL_ENABLE_CMD	0x9817

#define IST207W_INTEGRITY_PASS		0x98aa
#define IST207W_INTEGRITY_FAIL		0xfa11

#define IST207W_MT_MAX			2

/* interrupts in a row without an event before the handler slows down */
#define IST207W_IDLE_IRQS_MAX		50

/* touch record flag bits */
#define IST207W_FLAG_RELEASED		BIT(4)
#define IST207W_FLAG_WHEEL_CW		BIT(6)
#define IST207W_FLAG_WHEEL_CCW		BIT(7)

/* touch record types */
#define IST207W_TYPE_FINGER		0x01
#define IST207W_TYPE_PALM		0x04
#define IST207W_TYPE_WHEEL		0x06

struct ist207w_event {
	__le16 x;
	__le16 y;
	__le16 z;
	u8 w;
	u8 flag;
	u8 type;
	u8 index;
	__le16 angle;
} __packed;

static bool bezel = true;
module_param(bezel, bool, 0644);
MODULE_PARM_DESC(bezel, "Enable the touch bezel (rotary) at probe/resume");

static bool bezel_invert;
module_param(bezel_invert, bool, 0644);
MODULE_PARM_DESC(bezel_invert, "Report clockwise bezel turns as negative REL_WHEEL");

struct ist207w_ts {
	struct i2c_client *client;
	struct input_dev *input;
	struct input_dev *bezel;
	struct touchscreen_properties prop;

	struct gpio_desc *reset_gpio;
	struct regulator *vdd;
	struct regulator *vid;

	struct mutex i2c_lock;
	bool bezel_enabled;
	unsigned int idle_irqs;

	u16 release_ver;
	u16 product_code;
	u16 ic_code;

	struct ist207w_event events[IST207W_MT_MAX];
	u8 xfer[2 + 16];
};

/*
 * The controller needs a stop and ~200us between the address write and the
 * data read (Samsung's driver does it this way); a repeated start is not
 * what it was tested with.
 */
static int ist207w_read(struct ist207w_ts *ts, u16 addr, void *buf, u16 len)
{
	struct i2c_client *client = ts->client;
	__le16 reg = cpu_to_le16(addr);
	int retry, ret = -EIO;

	guard(mutex)(&ts->i2c_lock);

	for (retry = 0; retry < 3; retry++) {
		ret = i2c_master_send(client, (const char *)&reg, sizeof(reg));
		if (ret != sizeof(reg))
			goto again;

		usleep_range(200, 250);

		ret = i2c_master_recv(client, buf, len);
		if (ret == len)
			return 0;
again:
		if (ret >= 0)
			ret = -EIO;
		usleep_range(1000, 1500);
	}

	return ret;
}

static int ist207w_write(struct ist207w_ts *ts, u16 addr, const void *buf,
			 u16 len)
{
	int ret;

	if (len > sizeof(ts->xfer) - 2)
		return -EINVAL;

	guard(mutex)(&ts->i2c_lock);

	put_unaligned_le16(addr, ts->xfer);
	memcpy(&ts->xfer[2], buf, len);

	ret = i2c_master_send(ts->client, ts->xfer, len + 2);
	if (ret < 0)
		return ret;

	return ret == len + 2 ? 0 : -EIO;
}

static int ist207w_set_bezel(struct ist207w_ts *ts, bool on)
{
	u8 val = on;
	int error;

	error = ist207w_write(ts, IST207W_BEZEL_ENABLE_CMD, &val, 1);
	if (error) {
		dev_warn(&ts->client->dev, "failed to %s bezel: %d\n",
			 on ? "enable" : "disable", error);
		return error;
	}

	usleep_range(12000, 13000);
	ts->bezel_enabled = on;

	return 0;
}

static void ist207w_hw_reset(struct ist207w_ts *ts)
{
	if (ts->reset_gpio) {
		/* logical 1 = reset asserted (the line is active low) */
		gpiod_set_value_cansleep(ts->reset_gpio, 0);
		usleep_range(1000, 1500);
		gpiod_set_value_cansleep(ts->reset_gpio, 1);
		msleep(20);
		gpiod_set_value_cansleep(ts->reset_gpio, 0);
	} else {
		u8 cmd = 0x01;

		/* software reset, may fail if the controller is wedged */
		ist207w_write(ts, IST207W_RESET_CMD, &cmd, 1);
	}

	/* the firmware needs about 150ms to boot */
	msleep(150);
}

static int ist207w_power_on(struct ist207w_ts *ts)
{
	int error;

	if (ts->vid) {
		error = regulator_enable(ts->vid);
		if (error)
			return error;
	}

	if (ts->vdd) {
		error = regulator_enable(ts->vdd);
		if (error) {
			if (ts->vid)
				regulator_disable(ts->vid);
			return error;
		}
	}

	usleep_range(5000, 6000);
	ist207w_hw_reset(ts);

	return 0;
}

static void ist207w_power_off(void *data)
{
	struct ist207w_ts *ts = data;

	if (ts->reset_gpio)
		gpiod_set_value_cansleep(ts->reset_gpio, 1);

	if (ts->vdd)
		regulator_disable(ts->vdd);
	if (ts->vid)
		regulator_disable(ts->vid);
}

static int ist207w_check_integrity(struct ist207w_ts *ts)
{
	struct device *dev = &ts->client->dev;
	__le16 magic;
	int i, error = -ENODEV;

	for (i = 0; i < 5; i++) {
		error = ist207w_read(ts, IST207W_INFO_ADDR, &magic, sizeof(magic));
		if (error) {
			dev_dbg(dev, "magic read failed: %d\n", error);
			msleep(50);
			continue;
		}

		switch (le16_to_cpu(magic)) {
		case IST207W_INTEGRITY_PASS:
			return 0;
		case IST207W_INTEGRITY_FAIL:
			dev_warn(dev, "firmware integrity check failed, resetting\n");
			ist207w_hw_reset(ts);
			break;
		default:
			dev_dbg(dev, "unexpected magic %#06x\n", le16_to_cpu(magic));
			msleep(100);
			break;
		}
		error = -EIO;
	}

	return error;
}

static void ist207w_read_info(struct ist207w_ts *ts)
{
	struct device *dev = &ts->client->dev;
	u8 vr[0x4c - IST207W_VR_INFO_ADDR];
	int error;

	error = ist207w_read(ts, IST207W_VR_INFO_ADDR, vr, sizeof(vr));
	if (error) {
		dev_warn(dev, "failed to read version info: %d\n", error);
		return;
	}

	/* offsets relative to 0x0006, see struct vr_info_t in Samsung's driver */
	ts->release_ver = get_unaligned_le16(&vr[0x10 - 0x06]);
	ts->product_code = get_unaligned_le16(&vr[0x1a - 0x06]);
	ts->ic_code = get_unaligned_le16(&vr[0x1c - 0x06]);

	dev_info(dev, "IST207W: release %#06x product %#06x ic %#06x, %ux%u nodes, %ux%u\n",
		 ts->release_ver, ts->product_code, ts->ic_code,
		 vr[0x20 - 0x06], vr[0x21 - 0x06],
		 get_unaligned_le16(&vr[0x28 - 0x06]),
		 get_unaligned_le16(&vr[0x2a - 0x06]));
}

static void ist207w_release_all(struct ist207w_ts *ts)
{
	int i;

	for (i = 0; i < IST207W_MT_MAX; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_inactive(ts->input);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void ist207w_report_wheel(struct ist207w_ts *ts,
				 const struct ist207w_event *ev)
{
	int step;

	if (ev->flag & IST207W_FLAG_WHEEL_CW)
		step = 1;
	else if (ev->flag & IST207W_FLAG_WHEEL_CCW)
		step = -1;
	else
		return;

	if (bezel_invert)
		step = -step;

	/* a bezel turn cancels any finger contact, as on stock */
	ist207w_release_all(ts);

	if (!ts->bezel)
		return;

	input_report_rel(ts->bezel, REL_WHEEL, step);
	input_report_rel(ts->bezel, REL_WHEEL_HI_RES, step * 120);
	input_report_abs(ts->bezel, ABS_MISC,
			 (le16_to_cpu(ev->angle) - 1) * 2);
	input_sync(ts->bezel);
}

/* returns the number of touch records handled, 0 if there was nothing to do */
static int ist207w_handle_events(struct ist207w_ts *ts)
{
	struct device *dev = &ts->client->dev;
	u8 count[2];
	int n, i, error;

	error = ist207w_read(ts, IST207W_EVENT_COUNT_ADDR, count, sizeof(count));
	if (error) {
		dev_err_ratelimited(dev, "failed to read event count: %d\n", error);
		return 0;
	}

	n = count[0];
	if (n == 0)
		return 0;
	if (n > IST207W_MT_MAX) {
		dev_dbg(dev, "bogus event count %d (state %#04x)\n", n, count[1]);
		return 0;
	}

	error = ist207w_read(ts, IST207W_TOUCH_DATA_ADDR, ts->events,
			     n * sizeof(ts->events[0]));
	if (error) {
		dev_err_ratelimited(dev, "failed to read events: %d\n", error);
		return 0;
	}

	for (i = 0; i < n; i++) {
		const struct ist207w_event *ev = &ts->events[i];
		int slot = ev->index & 0x0f;
		bool down = !(ev->flag & IST207W_FLAG_RELEASED);

		switch (ev->type) {
		case IST207W_TYPE_FINGER:
			if (slot >= IST207W_MT_MAX)
				break;
			input_mt_slot(ts->input, slot);
			input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, down);
			if (down) {
				touchscreen_report_pos(ts->input, &ts->prop,
						       le16_to_cpu(ev->x),
						       le16_to_cpu(ev->y), true);
				input_report_abs(ts->input, ABS_MT_PRESSURE,
						 le16_to_cpu(ev->z));
				input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR,
						 ev->w);
			}
			break;
		case IST207W_TYPE_WHEEL:
			ist207w_report_wheel(ts, ev);
			break;
		case IST207W_TYPE_PALM:
			/* stock turns the screen off on a palm cover; ignored */
			if (slot < IST207W_MT_MAX) {
				input_mt_slot(ts->input, slot);
				input_mt_report_slot_inactive(ts->input);
			}
			break;
		default:
			dev_dbg(dev, "ignoring touch type %#04x\n", ev->type);
			break;
		}
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return n;
}

static irqreturn_t ist207w_irq(int irq, void *handle)
{
	struct ist207w_ts *ts = handle;

	if (ist207w_handle_events(ts) > 0) {
		ts->idle_irqs = 0;
		return IRQ_HANDLED;
	}

	/*
	 * The interrupt is level triggered: a line that is stuck low (no
	 * power, controller hung or in reset) would keep a CPU busy for ever.
	 */
	if (ts->idle_irqs < IST207W_IDLE_IRQS_MAX) {
		if (++ts->idle_irqs == IST207W_IDLE_IRQS_MAX)
			dev_warn(&ts->client->dev,
				 "interrupt active without events, polling slowly\n");
	} else {
		msleep(100);
	}

	return IRQ_HANDLED;
}

static int ist207w_init_input(struct ist207w_ts *ts)
{
	struct device *dev = &ts->client->dev;
	__le16 res[2];
	int error;

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	ts->input->name = IST207W_TS_NAME;
	ts->input->phys = "hideep-ist207w/input0";
	ts->input->id.bustype = BUS_I2C;
	input_set_drvdata(ts->input, ts);

	input_set_capability(ts->input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(ts->input, EV_ABS, ABS_MT_POSITION_Y);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0, 65535, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->prop);

	if (!ts->prop.max_x || !ts->prop.max_y) {
		/* resolution as the firmware reports it, 396x396 on lucky7 */
		if (!ist207w_read(ts, IST207W_RES_X_ADDR, res, sizeof(res)) &&
		    le16_to_cpu(res[0]) && le16_to_cpu(res[1])) {
			ts->prop.max_x = le16_to_cpu(res[0]) - 1;
			ts->prop.max_y = le16_to_cpu(res[1]) - 1;
		} else {
			ts->prop.max_x = 395;
			ts->prop.max_y = 395;
		}
		input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0,
				     ts->prop.max_x, 0, 0);
		input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0,
				     ts->prop.max_y, 0, 0);
	}

	error = input_mt_init_slots(ts->input, IST207W_MT_MAX,
				    INPUT_MT_DIRECT);
	if (error)
		return error;

	error = input_register_device(ts->input);
	if (error)
		return error;

	if (!device_property_read_bool(dev, "hideep,bezel"))
		return 0;

	ts->bezel = devm_input_allocate_device(dev);
	if (!ts->bezel)
		return -ENOMEM;

	ts->bezel->name = IST207W_BEZEL_NAME;
	ts->bezel->phys = "hideep-ist207w/input1";
	ts->bezel->id.bustype = BUS_I2C;
	input_set_capability(ts->bezel, EV_REL, REL_WHEEL);
	input_set_capability(ts->bezel, EV_REL, REL_WHEEL_HI_RES);
	/*
	 * Absolute bezel position in half detents: the lucky7 panel has 30
	 * detents of 12 degrees (stock: hideep,model_num = 5).
	 */
	input_set_abs_params(ts->bezel, ABS_MISC, 0, 59, 0, 0);

	return input_register_device(ts->bezel);
}

static ssize_t version_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct ist207w_ts *ts = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%04x\n", ts->release_ver);
}
static DEVICE_ATTR_RO(version);

static ssize_t product_code_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct ist207w_ts *ts = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%04x %04x\n", ts->product_code, ts->ic_code);
}
static DEVICE_ATTR_RO(product_code);

static ssize_t bezel_enable_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct ist207w_ts *ts = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", ts->bezel_enabled);
}

static ssize_t bezel_enable_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct ist207w_ts *ts = dev_get_drvdata(dev);
	bool on;
	int error;

	error = kstrtobool(buf, &on);
	if (error)
		return error;

	error = ist207w_set_bezel(ts, on);

	return error ?: count;
}
static DEVICE_ATTR_RW(bezel_enable);

static struct attribute *ist207w_attrs[] = {
	&dev_attr_version.attr,
	&dev_attr_product_code.attr,
	&dev_attr_bezel_enable.attr,
	NULL
};
ATTRIBUTE_GROUPS(ist207w);

static int ist207w_get_supply(struct device *dev, const char *id,
			      struct regulator **reg)
{
	*reg = devm_regulator_get_optional(dev, id);
	if (IS_ERR(*reg)) {
		if (PTR_ERR(*reg) != -ENODEV)
			return PTR_ERR(*reg);
		*reg = NULL;
	}

	return 0;
}

static int ist207w_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ist207w_ts *ts;
	unsigned long irqflags;
	int error;

	if (client->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "missing irq\n");

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	mutex_init(&ts->i2c_lock);
	i2c_set_clientdata(client, ts);

	/* supplies are optional: without them the rails must be on already */
	error = ist207w_get_supply(dev, "vdd", &ts->vdd);
	if (error)
		return dev_err_probe(dev, error, "vdd supply\n");
	error = ist207w_get_supply(dev, "vid", &ts->vid);
	if (error)
		return dev_err_probe(dev, error, "vid supply\n");

	ts->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio), "reset gpio\n");

	error = ist207w_power_on(ts);
	if (error)
		return dev_err_probe(dev, error, "power on failed\n");

	error = devm_add_action_or_reset(dev, ist207w_power_off, ts);
	if (error)
		return error;

	error = ist207w_check_integrity(ts);
	if (error)
		return dev_err_probe(dev, error,
				     "no IST207W firmware answering at %#04x\n",
				     client->addr);

	ist207w_read_info(ts);

	error = ist207w_init_input(ts);
	if (error)
		return dev_err_probe(dev, error, "input setup failed\n");

	if (ts->bezel && bezel)
		ist207w_set_bezel(ts, true);

	irqflags = IRQF_ONESHOT;
	if (!irq_get_trigger_type(client->irq))
		irqflags |= IRQF_TRIGGER_LOW;

	error = devm_request_threaded_irq(dev, client->irq, NULL, ist207w_irq,
					  irqflags, client->name, ts);
	if (error)
		return dev_err_probe(dev, error, "failed to request irq\n");

	device_init_wakeup(dev, false);

	return 0;
}

static int ist207w_suspend(struct device *dev)
{
	struct ist207w_ts *ts = dev_get_drvdata(dev);

	disable_irq(ts->client->irq);
	ist207w_release_all(ts);
	/* holding the controller in reset is its lowest power state */
	if (ts->reset_gpio)
		gpiod_set_value_cansleep(ts->reset_gpio, 1);

	return 0;
}

static int ist207w_resume(struct device *dev)
{
	struct ist207w_ts *ts = dev_get_drvdata(dev);

	ist207w_hw_reset(ts);
	if (ist207w_check_integrity(ts))
		dev_warn(dev, "controller did not come back after resume\n");
	if (ts->bezel && bezel)
		ist207w_set_bezel(ts, true);
	enable_irq(ts->client->irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ist207w_pm_ops, ist207w_suspend, ist207w_resume);

static const struct i2c_device_id ist207w_i2c_id[] = {
	{ "hideep_ist207w" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ist207w_i2c_id);

static const struct of_device_id ist207w_of_match[] = {
	{ .compatible = "hideep,ist207w" },
	{ }
};
MODULE_DEVICE_TABLE(of, ist207w_of_match);

static struct i2c_driver ist207w_driver = {
	.driver = {
		.name = "hideep_ist207w",
		.dev_groups = ist207w_groups,
		.of_match_table = ist207w_of_match,
		.pm = pm_sleep_ptr(&ist207w_pm_ops),
	},
	.id_table = ist207w_i2c_id,
	.probe = ist207w_probe,
};
module_i2c_driver(ist207w_driver);

MODULE_DESCRIPTION("HiDeep IST207W touchscreen and touch bezel driver");
MODULE_LICENSE("GPL");
