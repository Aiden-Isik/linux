// SPDX-License-Identifier: GPL-2.0-only
/*
 * ASoC driver for the AUD9001X audio codec block of the Samsung S2MPW03
 * PMIC (speaker class-D amplifier with boost, two digital microphone
 * inputs), used with the Exynos5515 (Exynos W920).
 *
 * Copyright (c) 2022 Samsung Electronics Co. Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * Ported to mainline: the codec registers are reached through the ACPM
 * (APM firmware) PMIC interface instead of Samsung's acpm_mfd API, the
 * device is a platform device instead of an i2c client on the fake
 * "acpm-mfd-bus", and the ABOX MCLK hook became a clock.
 *
 * The codec is a part of the PMIC that also holds the charger and the supply
 * of the whole system, so every register write goes through one function
 * with these rules:
 *   read_only=1   (default) no write is sent. Each one is logged with its
 *                 value and refused with -EPERM. The interrupt registers are
 *                 not read either, reading clears them.
 *   read_only=0   only the codec block (type 0x03, registers of Samsung's
 *                 driver) and these bits of the PMIC block (type 0x01):
 *                   0x45 [7:6]  LDO26, supply of the codec
 *                   0x25 [7:6]  BST2, supply of the speaker amplifier, only
 *                               with allow_bst2=1
 *                   0xa8 [7:6]  microphone bias, only with allow_dmic_bias=1
 *                 Anything else is refused. Charger and fuel gauge are other
 *                 blocks (0x04, 0x05) and cannot be reached from here.
 * The value found before the first write to a register is kept and written
 * back when the driver is removed.
 */
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <sound/core.h>
#include <sound/initval.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#include "aud9001x.h"

#define AUD9001X_SAMPLE_RATE_48KHZ	48000
#define AUD9001X_SAMPLE_RATE_192KHZ	192000

/* S2MPW03 PMIC regulator control registers: bits [7:6] = 0b11 means "on" */
#define S2MPW03_REG_ENABLE_MASK		0xc0
#define S2MPW03_BST2CTRL		0x25	/* [2:0]: 4.5 V + n * 0.1 V */
#define S2MPW03_BST_VSEL_MASK		0x07
#define S2MPW03_L26CTRL			0x45	/* [5:0]: 0.7 V + n * 25 mV */
#define S2MPW03_LDO_VSEL_MASK		0x3f

/* voltage ranges of the stock device tree: 1.6..1.95 V and 4.9..5.1 V */
#define LDO26_VSEL_MIN			36
#define LDO26_VSEL_MAX			50
#define BST2_VSEL_MIN			4
#define BST2_VSEL_MAX			6

/* 0x51, 0x52: 0.5 dB per step, 0x54 = 0 dB, higher values are quieter */
#define DVOL_0DB			0x54

/* give up on the PMIC after this many failed transfers in a row */
#define AUD9001X_MAX_ERRORS		3

static bool read_only = true;
module_param(read_only, bool, 0444);
MODULE_PARM_DESC(read_only, "Refuse (and log) every PMIC and codec register write (default: 1)");

static bool allow_bst2;
module_param(allow_bst2, bool, 0444);
MODULE_PARM_DESC(allow_bst2, "With read_only=0: switch PMIC BST2 (speaker amplifier supply) on while playing (default: 0)");

static bool allow_dmic_bias;
module_param(allow_dmic_bias, bool, 0444);
MODULE_PARM_DESC(allow_dmic_bias, "With read_only=0: switch the microphone bias of the PMIC on while recording (default: 0)");

static bool restore = true;
module_param(restore, bool, 0444);
MODULE_PARM_DESC(restore, "Write the original register values back when the driver is removed (default: 1)");

static bool dump;
module_param(dump, bool, 0444);
MODULE_PARM_DESC(dump, "Read and log all codec registers and the three PMIC registers at probe (default: 0)");

static unsigned int dac_vol = 0x90;
module_param(dac_vol, uint, 0444);
MODULE_PARM_DESC(dac_vol, "Initial DAC volume register, 0x54 = 0 dB, 0.5 dB quieter per step (default: 0x90, -30 dB)");

static int aud9001x_disable(struct device *dev);
static int aud9001x_enable(struct device *dev);

static inline void aud9001x_usleep(unsigned int u_sec)
{
	usleep_range(u_sec, u_sec + 10);
}

static bool aud9001x_writeable_register(struct device *dev, unsigned int reg);

/* io_lock held. Count errors in a row, stop talking to a PMIC that is gone. */
static int aud9001x_io_result(struct aud9001x_priv *aud9001x, int ret)
{
	if (!ret) {
		aud9001x->errors = 0;
		return 0;
	}

	if (++aud9001x->errors >= AUD9001X_MAX_ERRORS && !aud9001x->dead) {
		aud9001x->dead = true;
		dev_err(aud9001x->dev,
			"%u failed transfers in a row (last: %d), giving up until the module is reloaded\n",
			aud9001x->errors, ret);
	}
	return ret;
}

/* clear on read, like the interrupt registers of the other PMIC blocks */
static bool aud9001x_precious_register(struct device *dev, unsigned int reg)
{
	return reg >= AUD9001X_01_IRQ1 && reg <= AUD9001X_04_IRQ4;
}

/* io_lock held */
static int __aud9001x_pmic_read_reg(struct aud9001x_priv *aud9001x, u8 slave,
				    u8 reg, u8 *dest)
{
	const struct acpm_pmic_ops *ops = &aud9001x->acpm->ops->pmic;
	int ret;

	if (aud9001x->dead)
		return -EIO;

	ret = ops->read_reg(aud9001x->acpm, aud9001x->acpm_chan_id, slave, reg,
			    aud9001x->speedy_chan, dest);
	if (ret)
		dev_err_ratelimited(aud9001x->dev,
				    "acpm read %#x:%#x failed: %d\n",
				    slave, reg, ret);

	return aud9001x_io_result(aud9001x, ret);
}

static int aud9001x_pmic_read_reg(struct aud9001x_priv *aud9001x, u8 slave,
				  u8 reg, u8 *dest)
{
	if (read_only && slave == CODEC_ADDR &&
	    aud9001x_precious_register(aud9001x->dev, reg)) {
		dev_info(aud9001x->dev,
			 "read-only: not read (clears on read): codec 0x%02x\n", reg);
		return -EPERM;
	}

	guard(mutex)(&aud9001x->io_lock);
	return __aud9001x_pmic_read_reg(aud9001x, slave, reg, dest);
}

/* The complete list of what this driver may ever write, see the top comment */
static bool aud9001x_write_allowed(struct aud9001x_priv *aud9001x, u8 slave,
				   u8 reg, u8 value, u8 mask)
{
	switch (slave) {
	case CODEC_ADDR:
		/* never louder than 0 dB, the speaker has no protection here */
		if ((reg == AUD9001X_51_DVOLL || reg == AUD9001X_52_DVOLR) &&
		    value < DVOL_0DB && !aud9001x->restoring)
			return false;
		return aud9001x_writeable_register(NULL, reg);
	case PMIC_ADDR:
		if (mask & ~S2MPW03_REG_ENABLE_MASK)
			return false;
		return reg == S2MPW03_L26CTRL ||
		       (reg == S2MPW03_BST2CTRL && allow_bst2) ||
		       (reg == PMIC_DMIC_BIAS_REG && allow_dmic_bias);
	default:
		return false;
	}
}

/*
 * io_lock held. Remember what the register was before our first write; no
 * write without knowing the way back.
 */
static int aud9001x_save_reg(struct aud9001x_priv *aud9001x, u8 slave, u8 reg,
			     u8 mask)
{
	struct aud9001x_saved *s;
	unsigned int i;
	u8 val;
	int ret;

	for (i = 0; i < aud9001x->nr_saved; i++) {
		s = &aud9001x->saved[i];
		if (s->slave == slave && s->reg == reg) {
			s->mask |= mask;
			return 0;
		}
	}
	if (aud9001x->nr_saved == ARRAY_SIZE(aud9001x->saved))
		return -ENOSPC;

	ret = __aud9001x_pmic_read_reg(aud9001x, slave, reg, &val);
	if (ret)
		return ret;

	aud9001x->saved[aud9001x->nr_saved++] = (struct aud9001x_saved) {
		.slave = slave, .reg = reg, .mask = mask, .val = val,
	};
	dev_info(aud9001x->dev, "before first write: %s 0x%02x = 0x%02x\n",
		 slave == CODEC_ADDR ? "codec" : "pmic", reg, val);
	return 0;
}

/* The only function that writes. mask 0xff: the whole register. */
static int aud9001x_pmic_update_reg(struct aud9001x_priv *aud9001x, u8 slave,
				    u8 reg, u8 value, u8 mask)
{
	const struct acpm_pmic_ops *ops = &aud9001x->acpm->ops->pmic;
	const char *name = slave == CODEC_ADDR ? "codec" : "pmic";
	u8 old;
	int ret;

	if (!aud9001x_write_allowed(aud9001x, slave, reg, value, mask)) {
		dev_warn(aud9001x->dev,
			 "not allowed, not written: %s 0x%02x mask 0x%02x = 0x%02x\n",
			 name, reg, mask, value);
		return -EPERM;
	}
	if (read_only) {
		dev_info(aud9001x->dev,
			 "read-only: not written: %s 0x%02x mask 0x%02x = 0x%02x\n",
			 name, reg, mask, value);
		return -EPERM;
	}

	guard(mutex)(&aud9001x->io_lock);
	if (aud9001x->dead)
		return -EIO;

	ret = aud9001x_save_reg(aud9001x, slave, reg, mask);
	if (ret) {
		dev_err(aud9001x->dev, "%s 0x%02x: old value unknown (%d), not written\n",
			name, reg, ret);
		return ret;
	}

	/* no write for a register that holds the value already */
	ret = __aud9001x_pmic_read_reg(aud9001x, slave, reg, &old);
	if (ret)
		return ret;
	if (!((old ^ value) & mask))
		return 0;

	dev_info(aud9001x->dev, "write %s 0x%02x mask 0x%02x = 0x%02x\n",
		 name, reg, mask, value);
	if (mask == 0xff)
		ret = ops->write_reg(aud9001x->acpm, aud9001x->acpm_chan_id,
				     slave, reg, aud9001x->speedy_chan, value);
	else
		ret = ops->update_reg(aud9001x->acpm, aud9001x->acpm_chan_id,
				      slave, reg, aud9001x->speedy_chan, value,
				      mask);
	if (ret)
		dev_err_ratelimited(aud9001x->dev,
				    "acpm write %#x:%#x failed: %d\n",
				    slave, reg, ret);

	return aud9001x_io_result(aud9001x, ret);
}

/*
 * Switch a PMIC supply on, but only if the voltage that is set there already
 * is one of the stock range; the voltage itself is never written.
 */
static int aud9001x_supply_on(struct aud9001x_priv *aud9001x, u8 reg,
			      u8 vsel_mask, u8 min, u8 max)
{
	u8 val;
	int ret;

	ret = aud9001x_pmic_read_reg(aud9001x, PMIC_ADDR, reg, &val);
	if (ret)
		return ret;
	if ((val & vsel_mask) < min || (val & vsel_mask) > max) {
		dev_err(aud9001x->dev,
			"pmic 0x%02x = 0x%02x: voltage outside of the stock range, not switched on\n",
			reg, val);
		return -ERANGE;
	}
	if ((val & S2MPW03_REG_ENABLE_MASK) == S2MPW03_REG_ENABLE_MASK) {
		dev_dbg(aud9001x->dev, "pmic 0x%02x = 0x%02x: is on\n", reg, val);
		return 0;
	}

	return aud9001x_pmic_update_reg(aud9001x, PMIC_ADDR, reg,
					S2MPW03_REG_ENABLE_MASK,
					S2MPW03_REG_ENABLE_MASK);
}

/* put the enable bits back to what they were before aud9001x_supply_on() */
static void aud9001x_supply_back(struct aud9001x_priv *aud9001x, u8 reg)
{
	unsigned int i;

	for (i = 0; i < aud9001x->nr_saved; i++) {
		struct aud9001x_saved *s = &aud9001x->saved[i];

		if (s->slave == PMIC_ADDR && s->reg == reg) {
			aud9001x_pmic_update_reg(aud9001x, PMIC_ADDR, reg,
						 s->val & s->mask, s->mask);
			return;
		}
	}
}

/* Undo: all registers back to the values before the first write, last first */
static void aud9001x_restore_regs(void *data)
{
	struct aud9001x_priv *aud9001x = data;
	unsigned int bad = 0, n = aud9001x->nr_saved;
	int i;

	if (!n)
		return;
	if (!restore) {
		dev_warn(aud9001x->dev, "restore=0: %u registers stay changed\n", n);
		return;
	}

	if (clk_prepare_enable(aud9001x->mclk))
		dev_warn(aud9001x->dev, "no mclk while restoring\n");
	aud9001x->restoring = true;
	for (i = n - 1; i >= 0; i--) {
		struct aud9001x_saved *s = &aud9001x->saved[i];
		u8 val;

		if (aud9001x_pmic_update_reg(aud9001x, s->slave, s->reg,
					     s->val & s->mask, s->mask) ||
		    aud9001x_pmic_read_reg(aud9001x, s->slave, s->reg, &val) ||
		    ((val ^ s->val) & s->mask)) {
			dev_err(aud9001x->dev, "%s 0x%02x NOT back at 0x%02x\n",
				s->slave == CODEC_ADDR ? "codec" : "pmic",
				s->reg, s->val);
			bad++;
		}
	}
	aud9001x->restoring = false;
	clk_disable_unprepare(aud9001x->mclk);
	dev_info(aud9001x->dev, "%u of %u registers are back at their old value\n",
		 n - bad, n);
}

static int aud9001x_reg_hw_write(void *context, unsigned int reg,
		unsigned int value)
{
	struct aud9001x_priv *aud9001x = context;

	return aud9001x_pmic_update_reg(aud9001x, CODEC_ADDR, (u8)reg,
					(u8)value, 0xff);
}

static int aud9001x_reg_hw_read(void *context, unsigned int reg,
		unsigned int *value)
{
	struct aud9001x_priv *aud9001x = context;
	u8 val = 0;
	int ret;

	ret = aud9001x_pmic_read_reg(aud9001x, CODEC_ADDR, (u8)reg, &val);
	*value = val;

	return ret;
}

static const struct regmap_bus aud9001x_bus = {
	.reg_write = aud9001x_reg_hw_write,
	.reg_read = aud9001x_reg_hw_read,
};

/*
 * Return value:
 * true: if the register value cannot be cached, hence we have to read from the
 * hardware directly
 * false: if the register value can be read from cache
 */
static bool aud9001x_volatile_register(struct device *dev, unsigned int reg)
{
	/**
	 * For all the registers for which we want to restore the value during
	 * regcache_sync operation, we need to return true here. For registers
	 * whose value need not be cached and restored should return false here.
	 *
	 * For the time being, let us cache the value of all registers other
	 * than the IRQ pending and IRQ status registers.
	 */
	switch (reg) {
	case AUD9001X_01_IRQ1 ... AUD9001X_04_IRQ4:
	case AUD9001X_60_IRQ_SENSOR:
	case AUD9001X_67_CED_CHK1 ... AUD9001X_69_CED_CHK3:
	case AUD9001X_80_PDB_ACC1 ... AUD9001X_81_PDB_ACC2:
	case AUD9001X_94_BST_CTL:
		return true;
	default:
		return false;
	}
}

/*
 * Return value:
 * true: if the register value can be read
 * flase: if the register cannot be read
 */
static bool aud9001x_readable_register(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case AUD9001X_01_IRQ1 ... AUD9001X_0F_IO_CTRL1:
	case AUD9001X_10_PD_REF ... AUD9001X_1D_SV_DA:
	case AUC9001X_2B_AVC_Para40:
	case AUD9001X_32_VOL_SPK ... AUD9001X_36_CTRL_SPK:
	case AUD9001X_40_PD ... AUD9001X_4C_AVOLR1_SUB:
	case AUD9001X_50_DAC1 ... AUD9001X_54_AVC1:
	case AUD9001X_60_IRQ_SENSOR:
	case AUD9001X_67_CED_CHK1 ... AUD9001X_69_CED_CHK3:
	case AUD9001X_6C_SW_RESERV:
	case AUD9001X_71_CLK2_COD ... AUD9001X_77_CHOP_DA:
	case AUD9001X_80_PDB_ACC1 ... AUD9001X_81_PDB_ACC2:
	case AUD9001X_92_BOOST_HR0 ... AUD9001X_9F_BGC4_2:
	case AUD9001X_B0_CTR_SPK_MU1 ... AUD9001X_B2_CTR_SPK_MU3:
	case AUD9001X_F2_AVC_PARA18 ... AUD9001X_F3_AVC_PARA19:
	case AUD9001X_F9_AVC_PARA25 ... AUD9001X_FC_AVC_PARA28:
		return true;
	default:
		return false;
	}
}

static bool aud9001x_writeable_register(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case AUD9001X_01_IRQ1 ... AUD9001X_0F_IO_CTRL1:
	case AUD9001X_10_PD_REF ... AUD9001X_1D_SV_DA:
	case AUC9001X_2B_AVC_Para40:
	case AUD9001X_32_VOL_SPK ... AUD9001X_36_CTRL_SPK:
	case AUD9001X_40_PD ... AUD9001X_4C_AVOLR1_SUB:
	case AUD9001X_50_DAC1 ... AUD9001X_54_AVC1:
	case AUD9001X_6C_SW_RESERV:
	case AUD9001X_71_CLK2_COD ... AUD9001X_77_CHOP_DA:
	case AUD9001X_80_PDB_ACC1 ... AUD9001X_81_PDB_ACC2:
	case AUD9001X_92_BOOST_HR0 ... AUD9001X_94_BST_CTL:
	case AUD9001X_97_VBAT_M0 ... AUD9001X_99_TEST_VBAT:
	case AUD9001X_9D_BGC4_0 ... AUD9001X_9F_BGC4_2:
	case AUD9001X_B0_CTR_SPK_MU1 ... AUD9001X_B2_CTR_SPK_MU3:
	case AUD9001X_F2_AVC_PARA18 ... AUD9001X_F3_AVC_PARA19:
	case AUD9001X_F9_AVC_PARA25 ... AUD9001X_FC_AVC_PARA28:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config aud9001x_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.name = "aud9001x",
	.max_register = AUD9001X_MAX_REGISTER,
	.readable_reg = aud9001x_readable_register,
	.writeable_reg = aud9001x_writeable_register,
	.volatile_reg = aud9001x_volatile_register,
	.precious_reg = aud9001x_precious_register,
	.use_single_read = true,
	.use_single_write = true,
	.cache_type = REGCACHE_MAPLE,
};


/*
 * aud9001x_adc_digital_mute() - Set ADC digital Mute
 *
 * @codec: SoC audio codec device
 * @channel: Digital mute control for ADC channel
 * @on: mic mute is true, mic unmute is false
 *
 * Desc: When ADC path turn on, analog block noise can be recorded.
 * For remove this, ADC path was muted always except that it was used.
 */
static void aud9001x_adc_digital_mute(struct aud9001x_priv *aud9001x, bool on)
{
	struct device *dev = aud9001x->dev;

	mutex_lock(&aud9001x->adc_mute_lock);

	if (on)
		regmap_update_bits(aud9001x->regmap, AUD9001X_46_ADC1,
				ADC1_MUTE_AD1_EN_MASK, ADC1_MUTE_AD1_EN_MASK);
	else
		regmap_update_bits(aud9001x->regmap, AUD9001X_46_ADC1,
				ADC1_MUTE_AD1_EN_MASK, 0);

	mutex_unlock(&aud9001x->adc_mute_lock);

	dev_dbg(dev, "%s called, %s work done.\n", __func__, on ? "Mute" : "Unmute");
}

/*
 * DAC(Rx) functions
 */
/*
 * aud9001x_dac_soft_mute() - Set DAC soft mute
 *
 * @codec: SoC audio codec device
 * @channel: Soft mute control for DAC channel
 * @on: dac mute is true, dac unmute is false
 *
 * Desc: When DAC path turn on, analog block noise can be played.
 * For remove this, DAC path was muted always except that it was used.
 */
static void aud9001x_dac_soft_mute(struct aud9001x_priv *aud9001x, bool on)
{
	struct device *dev = aud9001x->dev;

	if (on)
		regmap_update_bits(aud9001x->regmap, AUD9001X_50_DAC1,
				DAC1_SFMU_DA_MASK, DAC1_SFMU_DA_MASK);
	else
		regmap_update_bits(aud9001x->regmap, AUD9001X_50_DAC1,
				DAC1_SFMU_DA_MASK, 0);

	dev_dbg(dev, "%s called, %s work done.\n", __func__, on ? "Mute" : "Unmute");
}

static void aud9001x_adc_mute_work(struct work_struct *work)
{
	struct aud9001x_priv *aud9001x =
		container_of(work, struct aud9001x_priv, adc_mute_work.work);
	unsigned int chop_val;

	regmap_read(aud9001x->regmap, AUD9001X_6C_SW_RESERV, &chop_val);
	dev_dbg(aud9001x->dev, "%s called, chop: 0x%02X\n", __func__, chop_val);

	if (aud9001x->capture_on)
		aud9001x_adc_digital_mute(aud9001x, false);
}

static void aud9001x_chk_clk(struct aud9001x_priv *aud9001x)
{
	unsigned int lrclk, bclk, temp;

	regmap_read(aud9001x->regmap, AUD9001X_67_CED_CHK1, &temp);
	regmap_read(aud9001x->regmap, AUD9001X_68_CED_CHK2, &lrclk);
	regmap_read(aud9001x->regmap, AUD9001X_69_CED_CHK3, &bclk);

	lrclk += ((temp & 0xF) << 8);
	/* useful on bring-up: shows whether ABOX drives BCLK/LRCLK */
	dev_info(aud9001x->dev, "%s called, LRCLK: 0x%04X, BCLK: 0x%02X\n",
			__func__, lrclk, bclk);
}

static int dvmid_ev(struct snd_soc_dapm_widget *w,
		struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *codec = snd_soc_dapm_to_component(w->dapm);
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);

	dev_dbg(codec->dev, "%s called, event = %d\n", __func__, event);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		break;
	case SND_SOC_DAPM_POST_PMU:
		/* DMIC Clock Pre-Disable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				DMIC_CLK0_EN_MASK | DMIC_CLK1_EN_MASK, 0);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		/* DMIC Clock Pre-Disable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				DMIC_CLK0_EN_MASK | DMIC_CLK1_EN_MASK, 0);
		break;
	case SND_SOC_DAPM_POST_PMD:
		break;
	}

	return 0;
}

/*
 * DMIC bias supplies live in the PMIC part of S2MPW03. Samsung's driver only
 * exposes them as plain controls ("DMIC Bias1/2") which the Android HAL sets;
 * here they are also DAPM supplies of the DMIC paths so that recording works
 * without any mixer setup.
 */
static int dmic_bias_ev(struct snd_soc_dapm_widget *w,
		struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *codec = snd_soc_dapm_to_component(w->dapm);
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);
	u8 mask = w->shift ? DMIC_BIAS2_EN_MASK : DMIC_BIAS1_EN_MASK;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		aud9001x_pmic_update_reg(aud9001x, PMIC_ADDR,
				PMIC_DMIC_BIAS_REG, mask, mask);
		break;
	case SND_SOC_DAPM_POST_PMD:
		aud9001x_pmic_update_reg(aud9001x, PMIC_ADDR,
				PMIC_DMIC_BIAS_REG, 0, mask);
		break;
	}

	return 0;
}

static int dmic1_pga_ev(struct snd_soc_dapm_widget *w,
		struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *codec = snd_soc_dapm_to_component(w->dapm);
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);

	dev_dbg(codec->dev, "%s called, event = %d\n", __func__, event);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* DMIC1 IO Enable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_0F_IO_CTRL1,
				IO_CTRL1_DMIC_DATA1_IO_EN | IO_CTRL1_DMIC_CLK1_IO_TN,
				IO_CTRL1_DMIC_DATA1_IO_EN | IO_CTRL1_DMIC_CLK1_IO_TN);

		/* DMIC Clock Gating Enable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				PDB_ADCDIG_MASK, PDB_ADCDIG_MASK);
		break;
	case SND_SOC_DAPM_POST_PMU:
		/* DMIC1 Clock Enable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				DMIC_CLK0_EN_MASK, DMIC_CLK0_EN_MASK);

		/* Recording Digital Reset */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				RSTB_DAT_AD_MASK, 0);
		aud9001x_usleep(1000);
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				RSTB_DAT_AD_MASK, RSTB_DAT_AD_MASK);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		/* DMIC1 Clock Disable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				DMIC_CLK0_EN_MASK, 0);
		break;
	case SND_SOC_DAPM_POST_PMD:
		/* DMIC Clock Gating Disable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				PDB_ADCDIG_MASK, 0);

		/* DMIC1 IO Disable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_0F_IO_CTRL1,
				IO_CTRL1_DMIC_DATA1_IO_EN | IO_CTRL1_DMIC_CLK1_IO_TN, 0);
		break;
	}

	return 0;
}

static int dmic2_pga_ev(struct snd_soc_dapm_widget *w,
		struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *codec = snd_soc_dapm_to_component(w->dapm);
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);

	dev_dbg(codec->dev, "%s called, event = %d\n", __func__, event);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* DMIC2 IO Enable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_0F_IO_CTRL1,
				IO_CTRL1_DMIC_DATA2_IO_EN | IO_CTRL1_DMIC_CLK2_IO_TN,
				IO_CTRL1_DMIC_DATA2_IO_EN | IO_CTRL1_DMIC_CLK2_IO_TN);

		/* DMIC Clock Gating Enable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				PDB_ADCDIG_MASK, PDB_ADCDIG_MASK);
		break;
	case SND_SOC_DAPM_POST_PMU:
		/* DMIC2 Clock Enable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				DMIC_CLK1_EN_MASK, DMIC_CLK1_EN_MASK);

		/* Recording Digital Reset */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				RSTB_DAT_AD_MASK, 0);
		aud9001x_usleep(1000);
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				RSTB_DAT_AD_MASK, RSTB_DAT_AD_MASK);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		/* DMIC2 Clock Disable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				DMIC_CLK1_EN_MASK, 0);
		break;
	case SND_SOC_DAPM_POST_PMD:
		/* DMIC Clock Gating Disable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				PDB_ADCDIG_MASK, 0);

		/* DMIC2 IO Disable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_0F_IO_CTRL1,
				IO_CTRL1_DMIC_DATA2_IO_EN | IO_CTRL1_DMIC_CLK2_IO_TN, 0);
		break;
	}

	return 0;
}

static int adc_ev(struct snd_soc_dapm_widget *w,
		struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *codec = snd_soc_dapm_to_component(w->dapm);
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);

	dev_dbg(codec->dev, "%s called, event = %d\n", __func__, event);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		aud9001x_chk_clk(aud9001x);
		break;
	case SND_SOC_DAPM_POST_PMU:
		cancel_delayed_work(&aud9001x->adc_mute_work);
		queue_delayed_work(aud9001x->adc_mute_wq, &aud9001x->adc_mute_work,
				msecs_to_jiffies(aud9001x->dmic_delay));
		break;
	case SND_SOC_DAPM_PRE_PMD:
		aud9001x_adc_digital_mute(aud9001x, true);
		break;
	case SND_SOC_DAPM_POST_PMD:
		break;
	}

	return 0;
}

static int dac_ev(struct snd_soc_dapm_widget *w,
		struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *codec = snd_soc_dapm_to_component(w->dapm);
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);

	dev_dbg(codec->dev, "%s called, event = %d\n", __func__, event);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* DCT Clock Invert */
		regmap_update_bits(aud9001x->regmap, AUD9001X_72_CLK3_COD,
				CLK_DA_INV_MASK, CLK_DA_INV_MASK);
		break;
	case SND_SOC_DAPM_POST_PMU:
		/*
		 * Samsung's driver writes 0xA8 to AUD9001X_DB_CTRL_SPKS1 here
		 * ("Cap Init"), but 0xDB is not in its writeable register list,
		 * so regmap always rejected that write. Keep the known-good
		 * behaviour and do not write it.
		 */
		break;
	case SND_SOC_DAPM_PRE_PMD:
		break;
	case SND_SOC_DAPM_POST_PMD:
		break;
	}

	return 0;
}

static int spkdrv_ev(struct snd_soc_dapm_widget *w,
		struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *codec = snd_soc_dapm_to_component(w->dapm);
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);
	int ret = 0;

	dev_dbg(codec->dev, "%s called, event = %d\n", __func__, event);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		if (aud9001x->vdd2 && aud9001x->regulator_count2 == 0) {
			ret = regulator_enable(aud9001x->vdd2);
			if (ret)
				dev_err(codec->dev, "%s enable vdd2: %d\n",
						__func__, ret);
			else
				aud9001x->regulator_count2 = 1;
			aud9001x_usleep(1000);
		} else if (!aud9001x->vdd2) {
			/* "vdd_codec" of the stock device tree is BST2 */
			aud9001x_supply_on(aud9001x, S2MPW03_BST2CTRL,
					   S2MPW03_BST_VSEL_MASK,
					   BST2_VSEL_MIN, BST2_VSEL_MAX);
			aud9001x_usleep(1000);
		}
		/* Boost Control Enable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_94_BST_CTL,
				BOOST_CTRL_EN_MASK, BOOST_CTRL_EN_MASK);
		regmap_update_bits(aud9001x->regmap, AUD9001X_94_BST_CTL,
				CTBV_BST_PRESET_MASK, 0);

		/* Digital clock Gating Enable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				PDB_DACDIG_MASK, PDB_DACDIG_MASK);

		aud9001x_chk_clk(aud9001x);
		break;
	case SND_SOC_DAPM_POST_PMU:
		/* SPK APW On */
		regmap_update_bits(aud9001x->regmap, AUD9001X_18_PWAUTO_DA,
				APW_SPK_MASK, APW_SPK_MASK);

		/* SPK AMP delay */
		msleep(105);

		/* DCT Pre-Charge Off */
		regmap_update_bits(aud9001x->regmap, AUD9001X_14_PD_DA1,
				EN_DCT_PREQ_MASK, 0);

		/* Playback Digital Reset */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				RSTB_DAT_DA_MASK, 0);
		aud9001x_usleep(1000);
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				RSTB_DAT_DA_MASK, RSTB_DAT_DA_MASK);

		/* DAC Unmute */
		aud9001x_dac_soft_mute(aud9001x, false);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		/* DAC Mute */
		aud9001x_dac_soft_mute(aud9001x, true);

		/* SPK APW Off */
		regmap_update_bits(aud9001x->regmap, AUD9001X_18_PWAUTO_DA,
				APW_SPK_MASK, 0);

		aud9001x_usleep(1000);

		/* DCT Pre-Charge On */
		regmap_update_bits(aud9001x->regmap, AUD9001X_14_PD_DA1,
				EN_DCT_PREQ_MASK, EN_DCT_PREQ_MASK);
		break;
	case SND_SOC_DAPM_POST_PMD:
		/* Digital clock Gating Disable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_40_PD,
				PDB_DACDIG_MASK, 0);

		/* Boost Control Disable */
		regmap_update_bits(aud9001x->regmap, AUD9001X_94_BST_CTL,
				BOOST_CTRL_EN_MASK, 0);
		regmap_update_bits(aud9001x->regmap, AUD9001X_94_BST_CTL,
				CTBV_BST_PRESET_MASK, CTBV_BST_PRESET_MASK);
		if (aud9001x->vdd2 && aud9001x->regulator_count2 == 1) {
			aud9001x->regulator_count2 = 0;
			regulator_disable(aud9001x->vdd2);
		} else if (!aud9001x->vdd2) {
			aud9001x_supply_back(aud9001x, S2MPW03_BST2CTRL);
		}
		break;
	}

	return 0;
}

/*
 * aud9001x_dvol_adc_dac_tlv
 *
 * Map as per data-sheet:
 * 0x00 ~ 0xE0 : +42dB to -70dB, step 0.5dB
 * 0xE1 ~ 0xE5 : -72dB to -80dB, step 2dB
 * 0xE6 : -82.4dB
 * 0xE7 ~ 0xE9 : -84.3dB to -96.3dB, step 6dB
 *
 * When the map is in descending order, we need to set the invert bit
 * and arrange the map in ascending order. The offsets are calculated as
 * (max - offset).
 *
 * offset_in_table = max - offset_actual;
 *
 * DAC_DAL, reg(0x51), shift(0), width(8), invert(1), max(0xE9)
 * DAC_DAR, reg(0x52), shift(0), width(8), invert(1), max(0xE9)
 */
static const DECLARE_TLV_DB_RANGE(aud9001x_dvol_adc_dac_tlv,
	0x00, 0x02, TLV_DB_SCALE_ITEM(-9630, 600, 0),
	0x03, 0x03, TLV_DB_SCALE_ITEM(-8240, 0, 0),
	0x04, 0x09, TLV_DB_SCALE_ITEM(-8000, 200, 0),
	0x0A, 0xE9, TLV_DB_SCALE_ITEM(-6950, 50, 0)
);

/*
 * aud9001x_dvol_dmic_tlv
 *
 * Map as per data-sheet:
 * 0x00 ~ 0x0F : +0 to 7.5 level, step 0.5 level
 *
 */
static const DECLARE_TLV_DB_RANGE(aud9001x_dvol_dmic_tlv,
	0x00, 0x0F, TLV_DB_SCALE_ITEM(-750, 50, 0)
);

/*
 * aud9001x_ng_threshold_tlv
 * 0x00 ~ 0x81 : 0 to 130 level, step 1 level
 *
 * Threshold = tlv - 130dB
 */
static const DECLARE_TLV_DB_RANGE(aud9001x_ng_threshold_tlv,
	0x00, 0x82, TLV_DB_SCALE_ITEM(-13000, 100, 0)
);

/*
 * aud9001x_ng_lvl_tlv
 * 0x00 ~ 0xE9 : 0 to 233 level, step 1 level
 */
static const DECLARE_TLV_DB_RANGE(aud9001x_ng_lvl_tlv,
	0x00, 0xE9, TLV_DB_SCALE_ITEM(0, 100, 0)
);

/* The register reaches +42 dB; nothing above 0 dB gets as far as the cache */
static int aud9001x_dvol_put(struct snd_kcontrol *kcontrol,
		struct snd_ctl_elem_value *ucontrol)
{
	long *value = ucontrol->value.integer.value;

	if (value[0] > DA_DVOL_MAXNUM - DVOL_0DB ||
	    value[1] > DA_DVOL_MAXNUM - DVOL_0DB)
		return -EINVAL;

	return snd_soc_put_volsw(kcontrol, ucontrol);
}

static int dmic_bias_get(struct snd_kcontrol *kcontrol,
		struct snd_ctl_elem_value *ucontrol, u8 mask)
{
	struct snd_soc_component *codec = snd_kcontrol_chip(kcontrol);
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);
	u8 dmic_bias = 0;

	aud9001x_pmic_read_reg(aud9001x, PMIC_ADDR, PMIC_DMIC_BIAS_REG,
			       &dmic_bias);
	ucontrol->value.integer.value[0] = !!(dmic_bias & mask);

	return 0;
}

static int dmic_bias_put(struct snd_kcontrol *kcontrol,
		struct snd_ctl_elem_value *ucontrol, u8 mask)
{
	struct snd_soc_component *codec = snd_kcontrol_chip(kcontrol);
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);
	int value = ucontrol->value.integer.value[0];

	aud9001x_pmic_update_reg(aud9001x, PMIC_ADDR, PMIC_DMIC_BIAS_REG,
				 value ? mask : 0, mask);

	dev_dbg(codec->dev, "%s: dmic bias %#x : %s\n", __func__, mask,
			(value) ? "on" : "off");

	return 0;
}

static int dmic_bias1_get(struct snd_kcontrol *kcontrol,
		struct snd_ctl_elem_value *ucontrol)
{
	return dmic_bias_get(kcontrol, ucontrol, DMIC_BIAS1_EN_MASK);
}

static int dmic_bias1_put(struct snd_kcontrol *kcontrol,
		struct snd_ctl_elem_value *ucontrol)
{
	return dmic_bias_put(kcontrol, ucontrol, DMIC_BIAS1_EN_MASK);
}

static int dmic_bias2_get(struct snd_kcontrol *kcontrol,
		struct snd_ctl_elem_value *ucontrol)
{
	return dmic_bias_get(kcontrol, ucontrol, DMIC_BIAS2_EN_MASK);
}

static int dmic_bias2_put(struct snd_kcontrol *kcontrol,
		struct snd_ctl_elem_value *ucontrol)
{
	return dmic_bias_put(kcontrol, ucontrol, DMIC_BIAS2_EN_MASK);
}

/*
 * aud9001x_adc_dat_src - I2S channel input data selection
 *
 * Map as per data-sheet:
 * 00 : ADC Left Channel Data
 * 01 : ADC Right Channel Data
 * 10 : Not used
 * 11 : Fuel-gauge output data
 *
 * SEL_ADC0 : reg(0x44), shift(0), width(2)
 * SEL_ADC1 : reg(0x44), shift(2), width(2)
 * SEL_ADC2 : reg(0x44), shift(4), width(2)
 * SEL_ADC3 : reg(0x44), shift(6), width(2)
 */

static const char * const aud9001x_adc_dat_src[] = {
	"ADCL", "ADCR", "Zero", "FGDATA"
};

static SOC_ENUM_SINGLE_DECL(aud9001x_adc_dat_enum0, AUD9001X_44_IF1_FORM4,
		SEL_ADC0_SHIFT, aud9001x_adc_dat_src);

static SOC_ENUM_SINGLE_DECL(aud9001x_adc_dat_enum1, AUD9001X_44_IF1_FORM4,
		SEL_ADC1_SHIFT, aud9001x_adc_dat_src);

static SOC_ENUM_SINGLE_DECL(aud9001x_adc_dat_enum2, AUD9001X_44_IF1_FORM4,
		SEL_ADC2_SHIFT, aud9001x_adc_dat_src);

static SOC_ENUM_SINGLE_DECL(aud9001x_adc_dat_enum3, AUD9001X_44_IF1_FORM4,
		SEL_ADC3_SHIFT, aud9001x_adc_dat_src);

static int dmic_delay_get(struct snd_kcontrol *kcontrol,
		struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *codec = snd_kcontrol_chip(kcontrol);
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);

	ucontrol->value.integer.value[0] = aud9001x->dmic_delay;

	return 0;
}

static int dmic_delay_put(struct snd_kcontrol *kcontrol,
		struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *codec = snd_kcontrol_chip(kcontrol);
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);
	int value = ucontrol->value.integer.value[0];

	aud9001x->dmic_delay = value;

	return 0;
}

static const char * const aud9001x_hpf_sel_text[] = {
	"HPF-238Hz", "HPF-200Hz", "HPF-100Hz", "HPF-15Hz"
};

static SOC_ENUM_SINGLE_DECL(aud9001x_hpf_sel_enum, AUD9001X_46_ADC1,
		ADC1_HPF_SEL1_SHIFT, aud9001x_hpf_sel_text);

static const char * const aud9001x_hpf_channel_text[] = {
	"Off", "On"
};

static SOC_ENUM_SINGLE_DECL(aud9001x_hpf_channel_enum, AUD9001X_46_ADC1,
		ADC1_HPF_EN1_SHIFT, aud9001x_hpf_channel_text);

/*
 * mono_mix_mode
 *
 * Selecting the Mode of Mono Mixer (inside DAC block)
 */
static const char * const aud9001x_mono_mix_mode_text[] = {
	"Disable", "R", "L", "LR-Invert",
	"(L+R)/2", "L+R"
};

static SOC_ENUM_SINGLE_DECL(aud9001x_mono_mix_mode_enum, AUD9001X_50_DAC1,
		DAC1_MONOMIX_SHIFT, aud9001x_mono_mix_mode_text);

/*
 * aud9001x_dac_dat_src - I2S channel input data selection
 *
 * Map as per data-sheet:
 * 00 : DAC1 Output Data
 * 01 : DAC2 Output Data
 * 10 : DAC3 Output Data
 * 11 : DAT4 Output Data
 *
 * SEL_DAC0 : reg(0x45), shift(0), width(2)
 * SEL_DAC1 : reg(0x45), shift(4), width(2)
 */

static const char * const aud9001x_dac_dat_src[] = {
	"DAC1", "DAC2", "DAC3", "DAC4"
};

static SOC_ENUM_SINGLE_DECL(aud9001x_dac_dat_enum0, AUD9001X_45_IF1_FORM5,
		SEL_DAC0_SHIFT, aud9001x_dac_dat_src);

static SOC_ENUM_SINGLE_DECL(aud9001x_dac_dat_enum1, AUD9001X_45_IF1_FORM5,
		SEL_DAC1_SHIFT, aud9001x_dac_dat_src);

static int codec_enable_get(struct snd_kcontrol *kcontrol,
		struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *codec = snd_kcontrol_chip(kcontrol);
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);

	ucontrol->value.integer.value[0] = !(aud9001x->is_suspend);

	return 0;
}

static int codec_enable_put(struct snd_kcontrol *kcontrol,
		struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *codec = snd_kcontrol_chip(kcontrol);
	int value = ucontrol->value.integer.value[0];

	if (value)
		aud9001x_enable(codec->dev);
	else
		aud9001x_disable(codec->dev);

	dev_dbg(codec->dev, "%s: codec enable : %s\n", __func__,
			(value) ? "on" : "off");

	return 0;
}

static int noise_gate_get(struct snd_kcontrol *kcontrol,
		struct snd_ctl_elem_value *ucontrol, unsigned int mask)
{
	struct snd_soc_component *codec = snd_kcontrol_chip(kcontrol);
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);
	unsigned int val;

	regmap_read(aud9001x->regmap, AUD9001X_FC_AVC_PARA28, &val);
	ucontrol->value.integer.value[0] = !!(val & mask);

	return 0;
}

static int noise_gate_put(struct snd_kcontrol *kcontrol,
		struct snd_ctl_elem_value *ucontrol, unsigned int mask)
{
	struct snd_soc_component *codec = snd_kcontrol_chip(kcontrol);
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);
	int value = ucontrol->value.integer.value[0];

	regmap_update_bits(aud9001x->regmap, AUD9001X_FC_AVC_PARA28,
			mask, value ? mask : 0);

	return 0;
}

#define AUD9001X_NG_ACCESSORS(name, mask)				\
static int noise_gate_##name##_get(struct snd_kcontrol *kcontrol,	\
		struct snd_ctl_elem_value *ucontrol)			\
{									\
	return noise_gate_get(kcontrol, ucontrol, mask);		\
}									\
static int noise_gate_##name##_put(struct snd_kcontrol *kcontrol,	\
		struct snd_ctl_elem_value *ucontrol)			\
{									\
	return noise_gate_put(kcontrol, ucontrol, mask);		\
}

AUD9001X_NG_ACCESSORS(adcc, PARA28_NG_EN_ADCC_MASK)
AUD9001X_NG_ACCESSORS(adcr, PARA28_NG_EN_ADCR_MASK)
AUD9001X_NG_ACCESSORS(adcl, PARA28_NG_EN_ADCL_MASK)
AUD9001X_NG_ACCESSORS(rcv, PARA28_NG_EN_RCV_MASK)

/*
 * struct snd_kcontrol_new aud9001x_snd_control
 *
 * Every distinct bit-fields within the CODEC SFR range may be considered
 * as a control elements. Such control elements are defined here.
 *
 * Depending on the access mode of these registers, different macros are
 * used to define these control elements.
 *
 * SOC_ENUM: 1-to-1 mapping between bit-field value and provided text
 * SOC_SINGLE: Single register, value is a number
 * SOC_SINGLE_TLV: Single register, value corresponds to a TLV scale
 * SOC_SINGLE_TLV_EXT: Above + custom get/set operation for this value
 * SOC_SINGLE_RANGE_TLV: Register value is an offset from minimum value
 * SOC_DOUBLE: Two bit-fields are updated in a single register
 * SOC_DOUBLE_R: Two bit-fields in 2 different registers are updated
 */

/*
 * All the data goes into aud9001x_snd_controls.
 * All path inter-connections goes into aud9001x_dapm_routes
 */
static const struct snd_kcontrol_new aud9001x_snd_controls[] = {
	/*
	 * ADC(Tx) path control
	 */
	SOC_SINGLE_TLV("ADC Left Gain", AUD9001X_4B_AVOLL1_SUB,
			AD_DVOL_SHIFT,
			AD_DVOL_MAXNUM, 1, aud9001x_dvol_adc_dac_tlv),

	SOC_SINGLE_TLV("ADC Right Gain", AUD9001X_4C_AVOLR1_SUB,
			AD_DVOL_SHIFT,
			AD_DVOL_MAXNUM, 1, aud9001x_dvol_adc_dac_tlv),

	SOC_SINGLE_TLV("DMIC Gain", AUD9001X_4A_DMIC_CTR2,
			DMIC_GAIN_SHIFT,
			DMIC_GAIN_LEVEL_7_5, 0, aud9001x_dvol_dmic_tlv),

	SOC_SINGLE_EXT("DMIC Bias1", SND_SOC_NOPM, 0, 1, 0,
			dmic_bias1_get, dmic_bias1_put),

	SOC_SINGLE_EXT("DMIC Bias2", SND_SOC_NOPM, 0, 1, 0,
			dmic_bias2_get, dmic_bias2_put),

	SOC_ENUM("ADC DAT Mux0", aud9001x_adc_dat_enum0),

	SOC_ENUM("ADC DAT Mux1", aud9001x_adc_dat_enum1),

	SOC_ENUM("ADC DAT Mux2", aud9001x_adc_dat_enum2),

	SOC_ENUM("ADC DAT Mux3", aud9001x_adc_dat_enum3),

	SOC_SINGLE_EXT("DMIC delay", SND_SOC_NOPM, 0, 1000, 0,
			dmic_delay_get, dmic_delay_put),

	/*
	 * HPF Tuning Control
	 */
	SOC_ENUM("HPF Tuning", aud9001x_hpf_sel_enum),

	SOC_ENUM("HPF Center", aud9001x_hpf_channel_enum),

	/*
	 * DAC(Rx) path control
	 */
	SOC_DOUBLE_R_EXT_TLV("DAC Gain", AUD9001X_51_DVOLL, AUD9001X_52_DVOLR,
			DA_DVOL_SHIFT,
			DA_DVOL_MAXNUM, 1, snd_soc_get_volsw, aud9001x_dvol_put,
			aud9001x_dvol_adc_dac_tlv),

	SOC_ENUM("MonoMix Mode", aud9001x_mono_mix_mode_enum),

	SOC_ENUM("DAC DAT Mux0", aud9001x_dac_dat_enum0),

	SOC_ENUM("DAC DAT Mux1", aud9001x_dac_dat_enum1),

	/*
	 * Noise Gate control
	 */
	SOC_SINGLE_EXT("NoiseGate ADCL", SND_SOC_NOPM, 0, 1, 0,
			noise_gate_adcl_get, noise_gate_adcl_put),
	SOC_SINGLE_EXT("NoiseGate ADCR", SND_SOC_NOPM, 0, 1, 0,
			noise_gate_adcr_get, noise_gate_adcr_put),
	SOC_SINGLE_EXT("NoiseGate ADCC", SND_SOC_NOPM, 0, 1, 0,
			noise_gate_adcc_get, noise_gate_adcc_put),
	SOC_SINGLE_EXT("NoiseGate RCV", SND_SOC_NOPM, 0, 1, 0,
			noise_gate_rcv_get, noise_gate_rcv_put),

	SOC_SINGLE_TLV("NG Threshold", AUD9001X_F9_AVC_PARA25,
			AVC_ADC_Channel_MUTE_LVL_SHIFT,
			ADC_NG_THRESHOLD_MAX, 0, aud9001x_ng_threshold_tlv),

	SOC_SINGLE_TLV("NG Level", AUD9001X_FA_AVC_PARA26,
			AVC_ADC_NOISE_GATE_LVL_SHIFT,
			ADC_NG_LVL_MAX, 0, aud9001x_ng_lvl_tlv),

	/*
	 * Codec control
	 */
	SOC_SINGLE_EXT("Codec Enable", SND_SOC_NOPM, 0, 1, 0,
			codec_enable_get, codec_enable_put),
};

/* DMIC1 DMIC1 L [6:4] */
static const char * const aud9001x_dmicl_src1[] = {
	"Zero Data1", "Zero Data2", "Zero Data3", "Not Use",
	"DMIC1L ADCL", "DMIC1R ADCL", "DMIC2L ADCL", "DMIC2R ADCL"
};

/* DMIC1 DMIC1 R [2:0] */
static const char * const aud9001x_dmicr_src1[] = {
	"Zero Data1", "Zero Data2", "Zero Data3", "Not Use",
	"DMIC1L ADCR", "DMIC1R ADCR", "DMIC2L ADCR", "DMIC2R ADCR"
};

static SOC_ENUM_SINGLE_DECL(aud9001x_dmicl_enum1, AUD9001X_49_DMIC_CTR1,
		SEL_DMIC_1L_SHIFT, aud9001x_dmicl_src1);

static SOC_ENUM_SINGLE_DECL(aud9001x_dmicr_enum1, AUD9001X_49_DMIC_CTR1,
		SEL_DMIC_1R_SHIFT, aud9001x_dmicr_src1);

static const struct snd_kcontrol_new aud9001x_dmicl_mux1 =
		SOC_DAPM_ENUM("DMICL Mux1", aud9001x_dmicl_enum1);

static const struct snd_kcontrol_new aud9001x_dmicr_mux1 =
		SOC_DAPM_ENUM("DMICR Mux1", aud9001x_dmicr_enum1);

static const struct snd_kcontrol_new spk_on[] = {
	SOC_DAPM_SINGLE("SPK On", AUD9001X_6C_SW_RESERV,
			EN_SPK_SHIFT, 1, 0),
};

static const struct snd_kcontrol_new dmic1_on[] = {
	SOC_DAPM_SINGLE("DMIC1 On", AUD9001X_6C_SW_RESERV,
			EN_DMIC1_SHIFT, 1, 0),
};

static const struct snd_kcontrol_new dmic2_on[] = {
	SOC_DAPM_SINGLE("DMIC2 On", AUD9001X_6C_SW_RESERV,
			EN_DMIC2_SHIFT, 1, 0),
};

/*
 * Samsung's driver also has an "AIF2" DAI whose ADC/DAC widgets reuse the
 * names "ADC"/"DAC"; the duplicates are dropped here, only AIF (UAIF0) is
 * wired on the watch.
 */
static const struct snd_soc_dapm_widget aud9001x_dapm_widgets[] = {
	/*
	 * ADC(Tx) dapm widget
	 */
	SND_SOC_DAPM_INPUT("IN1L"),
	SND_SOC_DAPM_INPUT("IN2L"),

	SND_SOC_DAPM_SUPPLY("DVMID", SND_SOC_NOPM, 0, 0, dvmid_ev,
			SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_SUPPLY("DMIC1 BIAS", SND_SOC_NOPM, 0, 0, dmic_bias_ev,
			SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("DMIC2 BIAS", SND_SOC_NOPM, 1, 0, dmic_bias_ev,
			SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_PGA_E("DMIC1_PGA", SND_SOC_NOPM, 0, 0, NULL, 0, dmic1_pga_ev,
			SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("DMIC2_PGA", SND_SOC_NOPM, 0, 0, NULL, 0, dmic2_pga_ev,
			SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_SWITCH("DMIC1", SND_SOC_NOPM, 0, 0, dmic1_on),
	SND_SOC_DAPM_SWITCH("DMIC2", SND_SOC_NOPM, 0, 0, dmic2_on),

	SND_SOC_DAPM_MUX("DMICL Mux1", SND_SOC_NOPM, 0, 0, &aud9001x_dmicl_mux1),
	SND_SOC_DAPM_MUX("DMICR Mux1", SND_SOC_NOPM, 0, 0, &aud9001x_dmicr_mux1),

	SND_SOC_DAPM_ADC_E("ADC", "AIF Capture", SND_SOC_NOPM, 0, 0, adc_ev,
			SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),

	/*
	 * DAC(Rx) dapm widget
	 */
	SND_SOC_DAPM_SWITCH("SPK", SND_SOC_NOPM, 0, 0, spk_on),

	SND_SOC_DAPM_OUT_DRV_E("SPKDRV", SND_SOC_NOPM, 0, 0, NULL, 0, spkdrv_ev,
			SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_DAC_E("DAC", "AIF Playback", SND_SOC_NOPM, 0, 0, dac_ev,
			SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_OUTPUT("SPKOUTLN"),
};

static const struct snd_soc_dapm_route aud9001x_dapm_routes[] = {
	/*
	 * ADC(Tx) dapm route
	 */

	{"DMIC1_PGA", NULL, "IN1L"},
	{"DMIC1_PGA", NULL, "DVMID"},
	{"DMIC1_PGA", NULL, "DMIC1 BIAS"},
	{"DMIC1", "DMIC1 On", "DMIC1_PGA"},

	{"DMIC2_PGA", NULL, "IN2L"},
	{"DMIC2_PGA", NULL, "DVMID"},
	{"DMIC2_PGA", NULL, "DMIC2 BIAS"},
	{"DMIC2", "DMIC2 On", "DMIC2_PGA"},

	{"DMICL Mux1", "DMIC1L ADCL", "DMIC1"},
	{"DMICL Mux1", "DMIC1R ADCL", "DMIC1"},
	{"DMICL Mux1", "DMIC2L ADCL", "DMIC2"},
	{"DMICL Mux1", "DMIC2R ADCL", "DMIC2"},

	{"DMICR Mux1", "DMIC1L ADCR", "DMIC1"},
	{"DMICR Mux1", "DMIC1R ADCR", "DMIC1"},
	{"DMICR Mux1", "DMIC2L ADCR", "DMIC2"},
	{"DMICR Mux1", "DMIC2R ADCR", "DMIC2"},

	{"ADC", NULL, "DMICL Mux1"},
	{"ADC", NULL, "DMICR Mux1"},

	{"AIF Capture", NULL, "ADC"},

	/*
	 * DAC(Rx) dapm route
	 */
	{"DAC", NULL, "AIF Playback"},

	{"SPKDRV", NULL, "DAC"},
	{"SPK", "SPK On", "SPKDRV"},
	{"SPKOUTLN", NULL, "SPK"},
};

static int aud9001x_dai_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct snd_soc_component *codec = dai->component;

	dev_dbg(codec->dev, "%s called. fmt: %d\n", __func__, fmt);

	return 0;
}

static int aud9001x_dai_startup(struct snd_pcm_substream *substream,
		struct snd_soc_dai *dai)
{
	struct snd_soc_component *codec = dai->component;

	dev_dbg(codec->dev, "(%s) %s completed\n",
			substream->stream ? "C" : "P", __func__);

	return 0;
}

static void aud9001x_dai_shutdown(struct snd_pcm_substream *substream,
		struct snd_soc_dai *dai)
{
	struct snd_soc_component *codec = dai->component;
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);

	dev_dbg(codec->dev, "(%s) %s completed\n",
			substream->stream ? "C" : "P", __func__);

	if (substream->stream)
		aud9001x->capture_on = false;
	else
		aud9001x->playback_on = false;
}


static int aud9001x_dai_hw_free(struct snd_pcm_substream *substream,
		struct snd_soc_dai *dai)
{
	struct snd_soc_component *codec = dai->component;

	dev_dbg(codec->dev, "(%s) %s completed\n",
			substream->stream ? "C" : "P", __func__);

	return 0;
}

/*
 * playback_hw_params() - Register setting for playback
 *
 * @codec: SoC audio codec device
 * @cur_aifrate: current sample rate
 *
 * Desc: Set codec register related sample rate format before playback.
 */
static void playback_hw_params(struct snd_soc_component *codec,
		unsigned int cur_aifrate)
{
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);

	dev_dbg(codec->dev, "%s called. priv_aif: %d, cur_aif %d\n",
			__func__, aud9001x->playback_aifrate, cur_aifrate);

	aud9001x->playback_on = true;
}

/*
 * capture_hw_params() - Register setting for capture
 *
 * @codec: SoC audio codec device
 * @cur_aifrate: current sample rate
 *
 * Desc: Set codec register related sample rate format before capture.
 */
static void capture_hw_params(struct snd_soc_component *codec,
		unsigned int cur_aifrate)
{
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);

	dev_dbg(codec->dev, "%s called. priv_aif: %d, cur_aif %d\n",
			__func__, aud9001x->capture_aifrate, cur_aifrate);
	aud9001x->capture_on = true;

	aud9001x_adc_digital_mute(aud9001x, true);
}

static int aud9001x_dai_hw_params(struct snd_pcm_substream *substream,
		struct snd_pcm_hw_params *params,
		struct snd_soc_dai *dai)
{
	struct snd_soc_component *codec = dai->component;
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);
	unsigned int cur_aifrate, width, channels;

	cur_aifrate = params_rate(params);
	width = params_width(params);
	channels = params_channels(params);

	dev_info(codec->dev, "(%s) %s called. aifrate: %d, width: %d, channels: %d\n",
			substream->stream ? "C" : "P", __func__, cur_aifrate, width, channels);

	switch (width) {
	case BIT_RATE_16:
		/* I2S 16bit setting */
		regmap_update_bits(aud9001x->regmap, AUD9001X_42_IF1_FORM2,
				I2S1_DL_MASK, I2S1_DL_16BIT << I2S1_DL_SHIFT);

		/* I2S 32fs setting */
		regmap_update_bits(aud9001x->regmap, AUD9001X_43_IF1_FORM3,
				I2S1_XFS_MASK, I2S1_XFS_32FS << I2S1_XFS_SHIFT);
		break;
	case BIT_RATE_24:
		/* I2S 24bit setting */
		regmap_update_bits(aud9001x->regmap, AUD9001X_42_IF1_FORM2,
				I2S1_DL_MASK, I2S1_DL_24BIT << I2S1_DL_SHIFT);

		/* I2S 48fs setting */
		regmap_update_bits(aud9001x->regmap, AUD9001X_43_IF1_FORM3,
				I2S1_XFS_MASK, I2S1_XFS_48FS << I2S1_XFS_SHIFT);
		break;
	case BIT_RATE_32:
		/* I2S 32bit setting */
		regmap_update_bits(aud9001x->regmap, AUD9001X_42_IF1_FORM2,
				I2S1_DL_MASK, I2S1_DL_32BIT << I2S1_DL_SHIFT);

		/* I2S 64fs setting */
		regmap_update_bits(aud9001x->regmap, AUD9001X_43_IF1_FORM3,
				I2S1_XFS_MASK, I2S1_XFS_64FS << I2S1_XFS_SHIFT);
		break;
	default:
		dev_err(codec->dev, "%s: bit rate error!\n", __func__);
		/* I2S 16bit setting */
		regmap_update_bits(aud9001x->regmap, AUD9001X_42_IF1_FORM2,
				I2S1_DL_MASK, I2S1_DL_16BIT << I2S1_DL_SHIFT);

		/* I2S 32fs setting */
		regmap_update_bits(aud9001x->regmap, AUD9001X_43_IF1_FORM3,
				I2S1_XFS_MASK, I2S1_XFS_32FS << I2S1_XFS_SHIFT);
		break;
	}

	if (substream->stream)
		capture_hw_params(codec, cur_aifrate);
	else
		playback_hw_params(codec, cur_aifrate);

	return 0;
}

static const struct snd_soc_dai_ops aud9001x_dai_ops = {
	.set_fmt = aud9001x_dai_set_fmt,
	.startup = aud9001x_dai_startup,
	.shutdown = aud9001x_dai_shutdown,
	.hw_params = aud9001x_dai_hw_params,
	.hw_free = aud9001x_dai_hw_free,
};

#define AUD9001X_RATES		SNDRV_PCM_RATE_8000_192000

#define AUD9001X_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE |		\
		SNDRV_PCM_FMTBIT_S20_3LE |	\
		SNDRV_PCM_FMTBIT_S24_LE |	\
		SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver aud9001x_dai[] = {
	{
		.name = "aud9001x-aif",
		.id = 1,
		.playback = {
			.stream_name = "AIF Playback",
			.channels_min = 1,
			.channels_max = 8,
			.rates = AUD9001X_RATES,
			.formats = AUD9001X_FORMATS,
		},
		.capture = {
			.stream_name = "AIF Capture",
			.channels_min = 1,
			.channels_max = 8,
			.rates = AUD9001X_RATES,
			.formats = AUD9001X_FORMATS,
		},
		.ops = &aud9001x_dai_ops,
		.symmetric_rate = 1,
	},
};

static void aud9001x_parse_dt(struct aud9001x_priv *aud9001x)
{
	struct device *dev = aud9001x->dev;
	unsigned int dmic_osr;
	int ret;

	/* DMIC Clk */
	ret = of_property_read_u32(dev->of_node, "dmic-clk", &dmic_osr);
	if (!ret) {
		if (dmic_osr == AUD9001X_DMIC_CLK_1_536MHZ)
			aud9001x->dmic_osr = OSR32; // 32*fs (@48kHz, 1.536 Mhz)
		else if (dmic_osr == AUD9001X_DMIC_CLK_3_072MHZ)
			aud9001x->dmic_osr = OSR64; // 64*fs (@48kHz, 3.072Mhz)
	}

	dev_dbg(dev, "Property 'dmic-clk' %u", aud9001x->dmic_osr);
}

/*
 * aud9001x_codec_initialize : To be called if f/w update fails
 *
 * In case the firmware is not present or corrupt, we should still be able to
 * run the codec with decent parameters. This values are updated as per the
 * latest stable firmware.
 *
 * The values provided in this function are hard-coded register values, and we
 * need not update these values as per bit-fields.
 */
static void aud9001x_register_initialize(void *context)
{
	struct snd_soc_component *codec = (struct snd_soc_component *)context;
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);
	int ret;

	dev_dbg(codec->dev, "%s called, setting defaults\n", __func__);

	ret = pm_runtime_resume_and_get(codec->dev);
	if (ret < 0)
		dev_err(codec->dev, "runtime resume failed: %d\n", ret);

	regmap_write(aud9001x->regmap, AUD9001X_80_PDB_ACC1, 0x02);
	aud9001x_usleep(15000);

	/* DCT pre-charge On */
	regmap_write(aud9001x->regmap, AUD9001X_14_PD_DA1, 0x20);

	/* IO Setting for DMIC */
	regmap_write(aud9001x->regmap, AUD9001X_0F_IO_CTRL1, 0x00);
	regmap_write(aud9001x->regmap, AUD9001X_40_PD, 0x58);

	/* I2S interface setting */
	regmap_write(aud9001x->regmap, AUD9001X_41_IF1_FORM1, 0x00);
	regmap_write(aud9001x->regmap, AUD9001X_42_IF1_FORM2, 0x10);
	regmap_write(aud9001x->regmap, AUD9001X_43_IF1_FORM3, 0x20);
	regmap_write(aud9001x->regmap, AUD9001X_44_IF1_FORM4, 0xE4);
	regmap_write(aud9001x->regmap, AUD9001X_45_IF1_FORM5, 0x10);

	/* DMIC control setting */
	regmap_write(aud9001x->regmap, AUD9001X_49_DMIC_CTR1, 0x46);
	regmap_write(aud9001x->regmap, AUD9001X_4A_DMIC_CTR2,
		     0x20 | aud9001x->dmic_osr << DMIC_OSR_SHIFT);

	/* ADC digital volume setting */
	regmap_write(aud9001x->regmap, AUD9001X_4B_AVOLL1_SUB, 0x54);
	regmap_write(aud9001x->regmap, AUD9001X_4C_AVOLR1_SUB, 0x54);

	/* SPK Init */
	regmap_update_bits(aud9001x->regmap, AUD9001X_72_CLK3_COD,
			CLK_DA_INV_MASK, CLK_DA_INV_MASK);
	/* AUD9001X_DB_CTRL_SPKS1 is not writeable, see dac_ev() */
	regmap_update_bits(aud9001x->regmap, AUD9001X_18_PWAUTO_DA,
			FAST_CHG_MASK, FAST_CHG_1 << FAST_CHG_SHIFT);

	/* AVC LR Setting */
	regmap_update_bits(aud9001x->regmap, AUC9001X_2B_AVC_Para40,
			MUTE_CH_SEL_MASK, MUTE_CH_SEL_L_AND_R << MUTE_CH_SEL_SHIFT);

	/* DAC digital volume setting */
	regmap_write(aud9001x->regmap, AUD9001X_51_DVOLL, dac_vol);
	regmap_write(aud9001x->regmap, AUD9001X_52_DVOLR, dac_vol);

	/* DAC, ADC digital mute */
	regmap_write(aud9001x->regmap, AUD9001X_50_DAC1, 0x02);
	regmap_write(aud9001x->regmap, AUD9001X_46_ADC1, 0x0D);

	/*
	 * Path switches on by default (the Android HAL sets them through the
	 * mixer): speaker and both digital microphones.
	 */
	regmap_update_bits(aud9001x->regmap, AUD9001X_6C_SW_RESERV,
			EN_SPK_MASK | EN_DMIC1_MASK | EN_DMIC2_MASK,
			EN_SPK_MASK | EN_DMIC1_MASK | EN_DMIC2_MASK);

	/* All boot time hardware access is done. Put the device to sleep. */
	pm_runtime_put_sync(codec->dev);
}

static int aud9001x_codec_probe(struct snd_soc_component *codec)
{
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);
	struct snd_soc_dapm_context *dapm = snd_soc_component_to_dapm(codec);

	dev_dbg(codec->dev, "Codec Driver Probe: (%s).\n", __func__);
	aud9001x->codec = codec;

	msleep(20);

	aud9001x_parse_dt(aud9001x);

	aud9001x_register_initialize(codec);

	/* it should be modify to move machine driver */
	snd_soc_dapm_ignore_suspend(dapm, "SPKOUTLN");
	snd_soc_dapm_ignore_suspend(dapm, "IN1L");
	snd_soc_dapm_ignore_suspend(dapm, "IN2L");
	snd_soc_dapm_ignore_suspend(dapm, "AIF Playback");
	snd_soc_dapm_ignore_suspend(dapm, "AIF Capture");
	snd_soc_dapm_sync(dapm);

	dev_info(codec->dev, "Codec Probe Done.\n");
	aud9001x->is_probe_done = true;

	return 0;
}

static void aud9001x_regulators_enable(struct aud9001x_priv *aud9001x)
{
	int ret = 0;

	/*
	 * Without a regulator driver for the PMIC: switch LDO26 on here. It
	 * stays on until the driver is removed.
	 */
	if (!aud9001x->vdd) {
		if (!aud9001x_supply_on(aud9001x, S2MPW03_L26CTRL,
					S2MPW03_LDO_VSEL_MASK,
					LDO26_VSEL_MIN, LDO26_VSEL_MAX)) {
			aud9001x_usleep(1000);
		} else if (!read_only && !aud9001x->dead) {
			/* no codec write without its supply */
			dev_err(aud9001x->dev, "no LDO26, giving up\n");
			aud9001x->dead = true;
		}
		return;
	}

	if (aud9001x->regulator_count == 0) {
		ret = regulator_enable(aud9001x->vdd);
		if (ret) {
			dev_err(aud9001x->dev, "vdd enable failed: %d\n", ret);
			return;
		}
		aud9001x->regulator_count = 1;
		aud9001x_usleep(1000);
		dev_dbg(aud9001x->dev, "%s vdd\n", __func__);
	}
}

static void aud9001x_regulators_disable(struct aud9001x_priv *aud9001x)
{
	if (aud9001x->vdd && aud9001x->regulator_count == 1) {
		aud9001x->regulator_count = 0;
		regulator_disable(aud9001x->vdd);
		dev_dbg(aud9001x->dev, "%s vdd\n", __func__);
	}
}

static void aud9001x_codec_remove(struct snd_soc_component *codec)
{
	struct aud9001x_priv *aud9001x = snd_soc_component_get_drvdata(codec);

	dev_dbg(codec->dev, "(*) %s called\n", __func__);

	cancel_delayed_work_sync(&aud9001x->adc_mute_work);
	aud9001x_regulators_disable(aud9001x);
}

static const struct snd_soc_component_driver soc_codec_dev_aud9001x = {
	.name = "aud9001x",
	.probe = aud9001x_codec_probe,
	.remove = aud9001x_codec_remove,
	.controls = aud9001x_snd_controls,
	.num_controls = ARRAY_SIZE(aud9001x_snd_controls),
	.dapm_widgets = aud9001x_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(aud9001x_dapm_widgets),
	.dapm_routes = aud9001x_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(aud9001x_dapm_routes),
	.use_pmdown_time = false,
	.idle_bias_on = false,
};

/*
 * Find the ACPM IPC node: "samsung,acpm-ipc" phandle, else the parent node
 * if it is the ACPM node, else any node with an "*-acpm-ipc" compatible.
 * The latter keeps this independent of the label used by the PMIC/ACPM
 * port for Exynos5515.
 */
static struct device_node *aud9001x_find_acpm(struct device *dev)
{
	struct device_node *np;
	const char *compat;
	struct property *prop;

	np = of_parse_phandle(dev->of_node, "samsung,acpm-ipc", 0);
	if (np)
		return np;

	np = of_get_parent(dev->of_node);
	if (np) {
		of_property_for_each_string(np, "compatible", prop, compat)
			if (strstr(compat, "acpm-ipc"))
				return np;
		of_node_put(np);
	}

	for_each_node_with_property(np, "compatible") {
		if (!of_device_is_available(np))
			continue;
		of_property_for_each_string(np, "compatible", prop, compat)
			if (strstr(compat, "-acpm-ipc"))
				return np;
	}

	return NULL;
}

static struct regulator *aud9001x_get_supply(struct device *dev,
					     const char *name)
{
	struct regulator *reg;

	reg = devm_regulator_get_optional(dev, name);
	if (IS_ERR(reg)) {
		if (PTR_ERR(reg) == -EPROBE_DEFER)
			return reg;
		dev_warn(dev, "no %s supply (%ld)\n", name, PTR_ERR(reg));
		return NULL;
	}

	return reg;
}

/* What the hardware holds before the driver does anything; reads only */
static void aud9001x_dump(struct aud9001x_priv *aud9001x)
{
	static const u8 pmic[] = {
		S2MPW03_L26CTRL, S2MPW03_BST2CTRL, PMIC_DMIC_BIAS_REG
	};
	unsigned int reg;
	u8 val;

	for (reg = 0; reg < ARRAY_SIZE(pmic); reg++)
		if (!aud9001x_pmic_read_reg(aud9001x, PMIC_ADDR, pmic[reg], &val))
			dev_info(aud9001x->dev, "dump pmic 0x%02x = 0x%02x\n",
				 pmic[reg], val);

	for (reg = 0; reg <= AUD9001X_MAX_REGISTER; reg++) {
		if (!aud9001x_readable_register(aud9001x->dev, reg) ||
		    aud9001x_precious_register(aud9001x->dev, reg))
			continue;
		if (!aud9001x_pmic_read_reg(aud9001x, CODEC_ADDR, reg, &val))
			dev_info(aud9001x->dev, "dump codec 0x%02x = 0x%02x\n",
				 reg, val);
	}
}

static int aud9001x_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct aud9001x_priv *aud9001x;
	struct device_node *acpm_np;
	u32 val;
	int ret;

	aud9001x = devm_kzalloc(dev, sizeof(*aud9001x), GFP_KERNEL);
	if (!aud9001x)
		return -ENOMEM;

	aud9001x->dev = dev;
	aud9001x->is_suspend = false;
	aud9001x->is_probe_done = false;
	aud9001x->playback_on = false;
	aud9001x->capture_on = false;
	aud9001x->regulator_count = 0;
	aud9001x->regulator_count2 = 0;
	aud9001x->playback_aifrate = 0;
	aud9001x->capture_aifrate = 0;
	aud9001x->dmic_delay = 200;
	/* Default DMIC Clk */
	aud9001x->dmic_osr = OSR64;
	mutex_init(&aud9001x->adc_mute_lock);
	mutex_init(&aud9001x->io_lock);

	if (dac_vol < DVOL_0DB || dac_vol > 0xff)
		return dev_err_probe(dev, -EINVAL, "dac_vol: 0x54 to 0xff\n");

	dev_info(dev, "mode: %s%s%s\n",
		 read_only ? "READ-ONLY" : "WRITES ENABLED",
		 !read_only && allow_bst2 ? ", BST2" : "",
		 !read_only && allow_dmic_bias ? ", microphone bias" : "");

	platform_set_drvdata(pdev, aud9001x);

	acpm_np = aud9001x_find_acpm(dev);
	if (!acpm_np)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "no ACPM IPC node (needs the S2MPW03/ACPM port)\n");

	aud9001x->acpm = devm_acpm_get_by_node(dev, acpm_np);
	of_node_put(acpm_np);
	if (IS_ERR(aud9001x->acpm))
		return dev_err_probe(dev, PTR_ERR(aud9001x->acpm),
				     "failed to get ACPM handle\n");

	/* "acpm-ipc-channel" of aud9001x@03 in the stock DTBO */
	aud9001x->acpm_chan_id = 2;
	of_property_read_u32(dev->of_node, "samsung,acpm-chan-id",
			     &aud9001x->acpm_chan_id);
	val = 0;
	of_property_read_u32(dev->of_node, "samsung,speedy-channel", &val);
	aud9001x->speedy_chan = val;

	aud9001x->vdd = aud9001x_get_supply(dev, "vdd_ldo26");
	if (IS_ERR(aud9001x->vdd))
		return PTR_ERR(aud9001x->vdd);

	aud9001x->vdd2 = aud9001x_get_supply(dev, "vdd_codec");
	if (IS_ERR(aud9001x->vdd2))
		return PTR_ERR(aud9001x->vdd2);

	aud9001x->mclk = devm_clk_get_optional(dev, "mclk");
	if (IS_ERR(aud9001x->mclk))
		return dev_err_probe(dev, PTR_ERR(aud9001x->mclk),
				     "failed to get mclk\n");

	aud9001x->regmap = devm_regmap_init(dev, &aud9001x_bus, aud9001x,
					    &aud9001x_regmap);
	if (IS_ERR(aud9001x->regmap))
		return dev_err_probe(dev, PTR_ERR(aud9001x->regmap),
				     "Failed to allocate regmap\n");

	if (dump)
		aud9001x_dump(aud9001x);

	/* registered before the component, so it runs after its last write */
	ret = devm_add_action(dev, aud9001x_restore_regs, aud9001x);
	if (ret)
		return ret;

	/* initialize workqueue */
	INIT_DELAYED_WORK(&aud9001x->adc_mute_work, aud9001x_adc_mute_work);
	aud9001x->adc_mute_wq = devm_alloc_ordered_workqueue(dev, "adc_mute_wq",
							     0);
	if (!aud9001x->adc_mute_wq)
		return -ENOMEM;

	/* the device starts suspended: registers go to the cache only */
	aud9001x->is_suspend = true;
	regcache_cache_only(aud9001x->regmap, true);

	pm_runtime_set_suspended(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = devm_snd_soc_register_component(dev, &soc_codec_dev_aud9001x,
			aud9001x_dai, ARRAY_SIZE(aud9001x_dai));
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to register codec\n");

	dev_info(dev, "AUD9001X via ACPM channel %u, speedy channel %u\n",
		 aud9001x->acpm_chan_id, aud9001x->speedy_chan);

	return 0;
}

/*
 * Bring the registers up to date after the codec was suspended.
 *
 * Samsung's driver reads all registers and writes all of them back here, also
 * the ones it never changes (trimming values from the OTP among them), and a
 * failed read would write a zero. Only registers in the cache are written
 * here: those this driver has set or read before. Without a regulator the
 * supply stays on, then this is needed only after a change while suspended.
 */
static void aud9001x_regmap_sync(struct device *dev)
{
	struct aud9001x_priv *aud9001x = dev_get_drvdata(dev);
	int ret;

	if (read_only)
		return;

	if (aud9001x->vdd)
		regcache_mark_dirty(aud9001x->regmap);
	ret = regcache_sync(aud9001x->regmap);
	if (ret)
		dev_err(dev, "register sync failed: %d\n", ret);
}

static void aud9001x_reg_restore(struct aud9001x_priv *aud9001x)
{
	regmap_update_bits(aud9001x->regmap, AUD9001X_80_PDB_ACC1,
			EN_ACC_CLK_MASK, EN_ACC_CLK_MASK);

	/* Give 15ms delay before storing the otp values */
	aud9001x_usleep(15000);

	if (!aud9001x->is_probe_done) {
		msleep(40);

		aud9001x_regmap_sync(aud9001x->dev);
	} else
		aud9001x_regmap_sync(aud9001x->dev);
}

static int aud9001x_enable(struct device *dev)
{
	struct aud9001x_priv *aud9001x = dev_get_drvdata(dev);
	int ret;

	dev_dbg(dev, "(*) %s\n", __func__);

	/* abox_enable_mclk(true) in Samsung's driver */
	ret = clk_prepare_enable(aud9001x->mclk);
	if (ret)
		dev_err(dev, "failed to enable mclk: %d\n", ret);

	aud9001x_regulators_enable(aud9001x);

	aud9001x->is_suspend = false;

	/* Disable cache_only feature and sync the cache with h/w */
	regcache_cache_only(aud9001x->regmap, false);
	aud9001x_reg_restore(aud9001x);

	return 0;
}

static int aud9001x_disable(struct device *dev)
{
	struct aud9001x_priv *aud9001x = dev_get_drvdata(dev);

	dev_dbg(dev, "(*) %s\n", __func__);

	if (aud9001x->is_suspend)
		return 0;

	aud9001x->is_suspend = true;

	/* As device is going to suspend-state, limit the writes to cache */
	regcache_cache_only(aud9001x->regmap, true);

	aud9001x_regulators_disable(aud9001x);

	clk_disable_unprepare(aud9001x->mclk);

	return 0;
}

static int aud9001x_runtime_resume(struct device *dev)
{
	dev_dbg(dev, "(*) %s\n", __func__);
	aud9001x_enable(dev);

	return 0;
}

static int aud9001x_runtime_suspend(struct device *dev)
{
	dev_dbg(dev, "(*) %s\n", __func__);
	aud9001x_disable(dev);

	return 0;
}

static const struct dev_pm_ops aud9001x_pm = {
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
	RUNTIME_PM_OPS(aud9001x_runtime_suspend, aud9001x_runtime_resume, NULL)
};

static const struct of_device_id aud9001x_of_match[] = {
	{ .compatible = "samsung,aud9001x", },
	{},
};
MODULE_DEVICE_TABLE(of, aud9001x_of_match);

static struct platform_driver aud9001x_driver = {
	.driver = {
		.name = "aud9001x",
		.pm = pm_ptr(&aud9001x_pm),
		.of_match_table = aud9001x_of_match,
	},
	.probe = aud9001x_probe,
};
module_platform_driver(aud9001x_driver);

MODULE_DESCRIPTION("ASoC AUD9001X (S2MPW03 codec) driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:aud9001x");
