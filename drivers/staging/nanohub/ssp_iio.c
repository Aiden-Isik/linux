// SPDX-License-Identifier: GPL-2.0-or-later
/*
 *  Copyright (C) 2015, Samsung Electronics Co. Ltd. All Rights Reserved.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 *
 * SSP sensor data to userspace, mainline version.
 *
 * Samsung's ssp_iio.c fed the Android sensor HAL through IIO devices with
 * one opaque "timestamp" channel per sensor and a private kfifo. Here every
 * sensor that has a mainline IIO channel type becomes an ordinary IIO
 * device with *_raw and *_scale attributes, which is what sensorfw's
 * iioadaptor (and iio_info, iio_readdev for polling) expect:
 *
 *   ssp-accel     in_accel_{x,y,z}_raw        in_accel_scale    (m/s^2)
 *   ssp-gyro      in_anglvel_{x,y,z}_raw      in_anglvel_scale  (rad/s)
 *   ssp-magn      in_magn_{x,y,z}_raw         in_magn_scale     (gauss)
 *   ssp-light     in_illuminance_raw          in_illuminance_scale (lux)
 *   ssp-pressure  in_pressure_raw             in_pressure_scale (kPa)
 *   ssp-hrm       in_intensity_heartrate_raw  (beats per minute)
 *
 * Reading a *_raw attribute switches the sensor on in the hub and waits up to
 * 1.5 s for its first good sample (not for the heart rate, which reads as the
 * last one known, possibly 0); a sensor nobody read for ssp_iio_idle_ms is
 * switched off again. A value is never older than 1.5 s, except the light,
 * which the hub reports only when it changes. The hub's scontext
 * (Samsung library) channel and the HAL file manager are not exposed; the
 * file manager reads calibration files directly instead (see below).
 */
#include <linux/fs.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/slab.h>

#include "ssp.h"
#include "ssp_iio.h"
#include "ssp_data.h"
#include "ssp_scontext.h"
#include "ssp_type_define.h"

static unsigned int ssp_iio_idle_ms = 10000;
module_param(ssp_iio_idle_ms, uint, 0644);
MODULE_PARM_DESC(ssp_iio_idle_ms,
		 "Switch a sensor off after this many ms without reads (0: never)");

static unsigned int ssp_iio_delay_ms = 66;
module_param(ssp_iio_delay_ms, uint, 0644);
MODULE_PARM_DESC(ssp_iio_delay_ms, "Sampling period requested from the hub");

static bool ssp_efs_write;
module_param(ssp_efs_write, bool, 0644);
MODULE_PARM_DESC(ssp_efs_write,
		 "Let the hub write calibration files (stock: /efs/FactoryApp)");

struct ssp_iio_desc {
	const char *name;
	int type;			/* SSP sensor type */
	const struct iio_chan_spec *channels;
	int num_channels;
	int scale_int;
	int scale_nano;
	unsigned int settle_ms;		/* values are not good before */
};

#define SSP_IIO_TIMEOUT_MS	1500
#define SSP_PRESSURE_MIN	(260 * 4096)	/* range of the LPS22 */
#define SSP_PRESSURE_MAX	(1260 * 4096)

/* per sensor type, outlives the IIO devices: samples come at any time */
struct ssp_iio_state {
	unsigned long since;		/* switched on, jiffies */
	unsigned long last;		/* last good sample, jiffies */
	unsigned int bad;		/* samples dropped since then */
	bool valid;
};

static struct ssp_iio_state ssp_iio_states[SENSOR_MAX];

struct ssp_iio_priv {
	struct ssp_data *data;
	const struct ssp_iio_desc *desc;
	struct mutex lock;
	struct delayed_work idle_work;
	bool on;
};

#define SSP_AXIS(_type, _axis) {					\
	.type = _type,							\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.address = IIO_MOD_##_axis - IIO_MOD_X,				\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
}

static const struct iio_chan_spec ssp_accel_channels[] = {
	SSP_AXIS(IIO_ACCEL, X), SSP_AXIS(IIO_ACCEL, Y), SSP_AXIS(IIO_ACCEL, Z),
};

static const struct iio_chan_spec ssp_gyro_channels[] = {
	SSP_AXIS(IIO_ANGL_VEL, X), SSP_AXIS(IIO_ANGL_VEL, Y),
	SSP_AXIS(IIO_ANGL_VEL, Z),
};

static const struct iio_chan_spec ssp_magn_channels[] = {
	SSP_AXIS(IIO_MAGN, X), SSP_AXIS(IIO_MAGN, Y), SSP_AXIS(IIO_MAGN, Z),
};

static const struct iio_chan_spec ssp_light_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
};

static const struct iio_chan_spec ssp_pressure_channels[] = {
	{
		.type = IIO_PRESSURE,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
};

static const struct iio_chan_spec ssp_hrm_channels[] = {
	{
		/* there is no heart rate channel type in IIO */
		.type = IIO_INTENSITY,
		.extend_name = "heartrate",
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	},
};

/*
 * Scales. TODO verify on the watch: accelerometer 4096 LSB/g is the
 * factory driver's MAX_ACCEL_1G (9.7 m/s^2 seen); gyroscope assumed at +-2000 dps
 * (16.4 LSB/dps, Samsung's watch HALs use 2000/32768 dps/LSB); compass
 * assumed in AK09918 units (0.15 uT/LSB); pressure LPS2x 4096 LSB/hPa.
 */
static const struct ssp_iio_desc ssp_iio_descs[] = {
	{ "ssp-accel", ACCELEROMETER_SENSOR, ssp_accel_channels,
	  ARRAY_SIZE(ssp_accel_channels), 0, 2394202 },	/* 9.80665/4096 */
	{ "ssp-gyro", GYROSCOPE_SENSOR, ssp_gyro_channels,
	  ARRAY_SIZE(ssp_gyro_channels), 0, 1065264,	/* pi/180/16.384 */
	  400 },	/* up to 0.5 rad/s at rest right after the start */
	{ "ssp-magn", GEOMAGNETIC_CALIB_SENSOR, ssp_magn_channels,
	  ARRAY_SIZE(ssp_magn_channels), 0, 1500000 },	/* 0.15 uT */
	{ "ssp-light", LIGHT_SENSOR, ssp_light_channels,
	  ARRAY_SIZE(ssp_light_channels), 1, 0,
	  600 },	/* 0 until the first conversion is done */
	{ "ssp-pressure", PRESSURE_SENSOR, ssp_pressure_channels,
	  ARRAY_SIZE(ssp_pressure_channels), 0, 24414 },	/* 1/40960 kPa */
	{ "ssp-hrm", HRM_LIB_SENSOR, ssp_hrm_channels,
	  ARRAY_SIZE(ssp_hrm_channels), 1, 0 },
};

static int ssp_iio_set_enable(struct ssp_iio_priv *priv, bool on)
{
	struct ssp_data *data = priv->data;
	int type = priv->desc->type;
	int ret;

	/* the hub forgets everything when it is restarted */
	if (priv->on && !(atomic64_read(&data->aSensorEnable) & BIT_ULL(type)))
		priv->on = false;
	if (priv->on == on)
		return 0;

	if (on) {
		data->reportedData[type] = false;
		ssp_iio_states[type].bad = 0;
		ssp_iio_states[type].since = jiffies;
		/* .since before .valid, for ssp_iio_ready() */
		smp_store_release(&ssp_iio_states[type].valid, false);
	}
	ret = ssp_enable_sensor_type(data, type, on,
				     (int64_t)ssp_iio_delay_ms * NSEC_PER_MSEC);
	if (ret) {
		dev_warn_ratelimited(&data->indio_devs[type]->dev,
				     "failed to %s sensor %d: %d\n",
				     on ? "enable" : "disable", type, ret);
		return ret;
	}
	priv->on = on;
	return 0;
}

static void ssp_iio_idle_work(struct work_struct *work)
{
	struct ssp_iio_priv *priv = container_of(to_delayed_work(work),
						 struct ssp_iio_priv, idle_work);

	guard(mutex)(&priv->lock);
	ssp_iio_set_enable(priv, false);
}

/* is there a sample that can be handed out? */
static bool ssp_iio_ready(struct ssp_data *data, const struct ssp_iio_desc *desc)
{
	struct ssp_iio_state *st = &ssp_iio_states[desc->type];
	unsigned long settled = st->since + msecs_to_jiffies(desc->settle_ms);
	unsigned long last;

	if (!smp_load_acquire(&st->valid))	/* pairs with ssp_iio_good_sample() */
		return false;
	/* on change only: in the dark there is no second sample after the 0 */
	if (desc->type == LIGHT_SENSOR)
		return data->lux || time_after_eq(jiffies, settled);
	last = READ_ONCE(st->last);
	return time_after_eq(last, settled) &&
	       time_before(jiffies, last + msecs_to_jiffies(SSP_IIO_TIMEOUT_MS));
}

static int ssp_iio_read_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int *val, int *val2, long mask)
{
	struct ssp_iio_priv *priv = iio_priv(indio_dev);
	struct ssp_data *data = priv->data;
	const struct ssp_iio_desc *desc = priv->desc;
	struct sensor_value *v = &data->buf[desc->type];
	bool ready;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		*val = desc->scale_int;
		*val2 = desc->scale_nano;
		return IIO_VAL_INT_PLUS_NANO;
	case IIO_CHAN_INFO_RAW:
		break;
	default:
		return -EINVAL;
	}

	scoped_guard(mutex, &priv->lock) {
		ret = ssp_iio_set_enable(priv, true);
		if (ret)
			return ret;
		if (ssp_iio_idle_ms)
			mod_delayed_work(system_percpu_wq, &priv->idle_work,
					 msecs_to_jiffies(ssp_iio_idle_ms));
	}

	/* just switched on: wait for the first sample (heart rate needs longer) */
	if (desc->type != HRM_LIB_SENSOR &&
	    read_poll_timeout(ssp_iio_ready, ready, ready, 10000,
			      SSP_IIO_TIMEOUT_MS * USEC_PER_MSEC, false,
			      data, desc)) {
		guard(mutex)(&priv->lock);
		ssp_iio_set_enable(priv, false);	/* the next read tries again */
		return -ETIMEDOUT;
	}

	switch (desc->type) {
	case ACCELEROMETER_SENSOR:
	case GYROSCOPE_SENSOR:
		*val = chan->address == 0 ? v->x : chan->address == 1 ? v->y : v->z;
		break;
	case GEOMAGNETIC_CALIB_SENSOR:
		/* HOFL bit of the AK09918: field too strong, values are wrong */
		if (v->calib_status)
			return -EOVERFLOW;
		*val = v->calib_data[chan->address];
		break;
	case LIGHT_SENSOR:
		*val = data->lux;
		break;
	case PRESSURE_SENSOR:
		*val = v->pressure[0];
		break;
	case HRM_LIB_SENSOR:
		*val = v->hr;
		break;
	default:
		return -EINVAL;
	}

	return IIO_VAL_INT;
}

static const struct iio_info ssp_iio_info = {
	.read_raw = ssp_iio_read_raw,
};

#ifdef CONFIG_SENSORS_SSP_LIGHT_SENSOR
#define OPT3007_REG_EXPONENT(n)		((n) >> 12)
#define OPT3007_REG_MANTISSA(n)		((n) & 0xfff)
#define SWAP16(s) (((s) & 0xFF) << 8 | (((s) >> 8) & 0xff))
static void report_light_data_iio(struct ssp_data *data, int type,
				  struct sensor_value *lightdata)
{
#if defined(CONFIG_SENSORS_SSP_LUCKY)
	u16 mantissa;
	u8 exponent;
	u16 swap_data;

	swap_data = SWAP16(lightdata->rdata);

	exponent = (u8)(OPT3007_REG_EXPONENT(swap_data));
	mantissa = (u16)(OPT3007_REG_MANTISSA(swap_data));

	data->buf[LIGHT_SENSOR].rdata = swap_data;
	data->buf[LIGHT_SENSOR].gain = lightdata->gain;
	data->lux = light_get_lux(data, mantissa, exponent);
#else
	data->lux = lightdata->rdata;
#endif
}
#endif

#ifdef CONFIG_SENSORS_SSP_PRESSURE_SENSOR
static void report_pressure_data_iio(struct ssp_data *data, int type,
				     struct sensor_value *predata)
{
	data->buf[PRESSURE_SENSOR].pressure[0] =
		predata->pressure[0] - data->iPressureCal;
	data->buf[PRESSURE_SENSOR].pressure[1] = predata->pressure[1];
	data->buf[PRESSURE_SENSOR].pressure[2] = data->sealevelpressure;
}
#endif

static void ssp_iio_good_sample(int type)
{
	WRITE_ONCE(ssp_iio_states[type].last, jiffies);
	/* the value and .last before .valid, for ssp_iio_ready() */
	smp_store_release(&ssp_iio_states[type].valid, true);
}

void report_sensor_data(struct ssp_data *data, int type,
			struct sensor_value *event)
{
	int i;

	if (!(data->info[type].enable))
		return;

	/* the hub sends zeros between the good samples */
	if (type == PRESSURE_SENSOR &&
	    (event->pressure[0] < SSP_PRESSURE_MIN ||
	     event->pressure[0] > SSP_PRESSURE_MAX)) {
		if (ssp_iio_states[type].bad++ < 3)
			ssp_infof("pressure %d, temperature %d dropped",
				  event->pressure[0], event->pressure[1]);
		return;
	}

	if (type == PRESSURE_SENSOR) {
		report_pressure_data_iio(data, type, event);
	} else if (type == LIGHT_SENSOR) {
		report_light_data_iio(data, type, event);
	} else if (type == HRM_ECG_LIB_SENSOR) {
		for (i = 0 ; i < HRM_ECG_LIB_DATA_SIZE ; i++)
			data->buf[HRM_ECG_LIB_SENSOR].ecg_data_value[i] =
				event->ecg_data_value[i];
	} else {
		memcpy(&data->buf[type], (char *)event,
		       data->info[type].report_data_len);
	}
	data->buf[type].timestamp = event->timestamp;
	ssp_iio_good_sample(type);

	print_report_debug(data, event, type);
}

void report_meta_data(struct ssp_data *data, struct sensor_value *s)
{
	ssp_infof("what: %d, sensor: %d", s->meta_data.what, s->meta_data.sensor);
}

/* scontext (Samsung sensor libraries) has no consumer here */
void report_scontext_data(struct ssp_data *data, char *data_buf, u32 length)
{
	ssp_dbg("[SSP] scontext data dropped (%u bytes)\n", length);
}

void report_scontext_big_data(struct ssp_data *data, char *data_buf, u32 length)
{
	ssp_dbg("[SSP] scontext big data dropped (%u bytes)\n", length);
}

void report_scontext_notice_data(struct ssp_data *data, char notice)
{
	if (notice == MSG2SSP_AP_STATUS_RESET)
		ssp_infof("reset (%d)", data->reset_type);
	else
		ssp_errf("invalid notice(0x%x)", notice);
}

void report_sensorhub_data(struct ssp_data *data, char *buf)
{
	ssp_infof();
}

/*
 * The hub reads its calibration files through the Android HAL ("file
 * manager"). Without that HAL the files are read directly: mount the stock
 * EFS partition on /efs (read only) to give the hub its factory
 * calibration. Writing is off unless ssp_efs_write=1.
 */
int file_manager_read(struct ssp_data *data, char *filename, char *buf,
		      int size, long long pos)
{
	struct file *filp;
	loff_t off = pos;
	ssize_t ret;

	filp = filp_open(filename, O_RDONLY, 0);
	if (IS_ERR(filp)) {
		ssp_infof("%s: %ld", filename, PTR_ERR(filp));
		return PTR_ERR(filp);
	}

	ret = kernel_read(filp, buf, size, &off);
	filp_close(filp, NULL);
	ssp_infof("%s: read %zd", filename, ret);

	return ret;
}

int file_manager_write(struct ssp_data *data, char *filename, char *buf,
		       int size, long long pos)
{
	struct file *filp;
	loff_t off = pos;
	ssize_t ret;

	if (!ssp_efs_write) {
		ssp_infof("%s: not written (ssp_efs_write=0)", filename);
		return -EROFS;
	}

	filp = filp_open(filename, O_WRONLY | O_CREAT, 0660);
	if (IS_ERR(filp))
		return PTR_ERR(filp);

	ret = kernel_write(filp, buf, size, &off);
	filp_close(filp, NULL);

	return ret;
}

static void ssp_iio_release(struct ssp_data *data, int type)
{
	struct iio_dev *indio_dev = data->indio_devs[type];
	struct ssp_iio_priv *priv;

	if (!indio_dev)
		return;

	priv = iio_priv(indio_dev);
	iio_device_unregister(indio_dev);
	cancel_delayed_work_sync(&priv->idle_work);
	iio_device_free(indio_dev);
	data->indio_devs[type] = NULL;
}

int initialize_indio_dev(struct device *dev, struct ssp_data *data)
{
	const struct ssp_iio_desc *desc;
	struct ssp_iio_priv *priv;
	struct iio_dev *indio_dev;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(ssp_iio_descs); i++) {
		desc = &ssp_iio_descs[i];

		indio_dev = iio_device_alloc(dev, sizeof(*priv));
		if (!indio_dev)
			return -ENOMEM;

		priv = iio_priv(indio_dev);
		priv->data = data;
		priv->desc = desc;
		mutex_init(&priv->lock);
		INIT_DELAYED_WORK(&priv->idle_work, ssp_iio_idle_work);

		indio_dev->name = desc->name;
		indio_dev->info = &ssp_iio_info;
		indio_dev->channels = desc->channels;
		indio_dev->num_channels = desc->num_channels;
		indio_dev->modes = INDIO_DIRECT_MODE;

		ret = iio_device_register(indio_dev);
		if (ret) {
			ssp_err("fail to register %s: %d", desc->name, ret);
			iio_device_free(indio_dev);
			continue;
		}
		data->indio_devs[desc->type] = indio_dev;
	}

	return SUCCESS;
}

void remove_indio_dev(struct ssp_data *data)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(ssp_iio_descs); i++)
		ssp_iio_release(data, ssp_iio_descs[i].type);
}
