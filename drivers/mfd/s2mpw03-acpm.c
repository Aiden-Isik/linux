// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Samsung S2MPW03 PMIC core, accessed through the Exynos ACPM firmware.
 *
 * On Exynos5515 the PMIC hangs off an I3C bus owned by the APM
 * co-processor. Register accesses are ACPM IPC messages; the "type" field
 * selects the PMIC block (top, pmic, rtc, charger, fuel gauge). Interrupts
 * come back as I3C in-band interrupts that the SoC turns into a VGPIO
 * interrupt (SYSREG_VGPIO2AP); the handler clears that, reads the PMIC
 * and charger interrupt registers and dispatches nested interrupts.
 *
 * Ported from Samsung's 5.15 vendor driver (drivers/mfd/samsung/pmic/
 * s2mpw03_core.c, s2mpw03_irq.c); the ACPM regmap bus follows
 * drivers/mfd/sec-acpm.c.
 *
 * Copyright (C) 2016 Samsung Electronics
 * Copyright 2020 Google Inc
 * Copyright 2025 Linaro Ltd.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/mfd/core.h>
#include <linux/mfd/s2mpw03.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define ACPM_ADDR_BITS		8
#define ACPM_MAX_BULK_DATA	8

/*
 * Defaults from Samsung's s2mpw03-regulator.h. The vendor driver ioremaps
 * these fixed addresses; they can be overridden from DT.
 */
#define S2MPW03_VGPIO_RX_MONITOR	(0x12a60000 + 0x2414)
#define S2MPW03_VGPIO2AP_IPEND		(0x12ad0000 + 0x0290)
#define S2MPW03_VGPIO2PMU_IPEND		(0x12ab0000 + 0x0290)

/*
 * ACPM IPC channel the PMIC plugin listens on. Samsung's driver takes it
 * from "acpm-ipc-channel" in the PMIC node of the (unavailable) board
 * DTBO. Channels 0, 1, 4, 5, 7 and 9 are used by other clients in the
 * stock SoC DT; gs101 and older Exynos use 2 for the PMIC.
 */
#define S2MPW03_DEFAULT_ACPM_CHAN	2	/* TODO live-dt */

/*
 * The parent interrupt is a guess until the live DT is known, so poll the
 * interrupt registers as a safety net by default. Once the interrupt is
 * known to work, boot with s2mpw03_acpm.poll_ms=0.
 */
static unsigned int poll_ms = 1000;
module_param(poll_ms, uint, 0444);
MODULE_PARM_DESC(poll_ms,
		 "Poll the interrupt registers every N ms (0: off; forced to 200 without interrupt)");

static bool dump_regs = true;
module_param(dump_regs, bool, 0444);
MODULE_PARM_DESC(dump_regs, "Log PMIC registers at probe (bring-up aid)");

struct s2mpw03_acpm_bus {
	struct acpm_handle *acpm;
	unsigned int acpm_chan_id;
	u8 speedy_channel;
	u8 type;
};

struct s2mpw03_dev {
	struct device *dev;
	struct acpm_handle *acpm;
	unsigned int acpm_chan_id;

	struct regmap *top;
	struct regmap *pmic;
	struct regmap *rtc;
	struct regmap *chg;
	struct regmap *fg;

	int irq;
	struct irq_domain *domain;
	struct mutex irq_lock;		/* irq_chip bus lock */
	struct mutex irq_read_lock;	/* serialises interrupt handling */
	u8 irq_mask_cur[S2MPW03_IRQ_GROUPS];
	u8 irq_mask_hw[S2MPW03_IRQ_GROUPS];

	void __iomem *vgpio_monitor;
	void __iomem *vgpio2ap_pend;
	void __iomem *vgpio2pmu_pend;

	struct delayed_work poll_work;
	unsigned int poll_interval;
};

/* ---------------------------------------------------------------------- */
/* ACPM regmap bus (same scheme as drivers/mfd/sec-acpm.c)                 */
/* ---------------------------------------------------------------------- */

static int s2mpw03_acpm_bus_write(void *context, const void *data, size_t count)
{
	struct s2mpw03_acpm_bus *ctx = context;
	const struct acpm_pmic_ops *ops = &ctx->acpm->ops->pmic;
	size_t val_count = count - BITS_TO_BYTES(ACPM_ADDR_BITS);
	const u8 *d = data;

	if (val_count < 1 || val_count > ACPM_MAX_BULK_DATA)
		return -EINVAL;

	if (val_count == 1)
		return ops->write_reg(ctx->acpm, ctx->acpm_chan_id, ctx->type,
				      d[0], ctx->speedy_channel, d[1]);

	return ops->bulk_write(ctx->acpm, ctx->acpm_chan_id, ctx->type, d[0],
			       ctx->speedy_channel, val_count, &d[1]);
}

static int s2mpw03_acpm_bus_read(void *context, const void *reg_buf,
				 size_t reg_size, void *val_buf,
				 size_t val_size)
{
	struct s2mpw03_acpm_bus *ctx = context;
	const struct acpm_pmic_ops *ops = &ctx->acpm->ops->pmic;
	const u8 *r = reg_buf;

	if (reg_size != BITS_TO_BYTES(ACPM_ADDR_BITS) || !val_size ||
	    val_size > ACPM_MAX_BULK_DATA)
		return -EINVAL;

	if (val_size == 1)
		return ops->read_reg(ctx->acpm, ctx->acpm_chan_id, ctx->type,
				     r[0], ctx->speedy_channel, val_buf);

	return ops->bulk_read(ctx->acpm, ctx->acpm_chan_id, ctx->type, r[0],
			      ctx->speedy_channel, val_size, val_buf);
}

static int s2mpw03_acpm_bus_update_bits(void *context, unsigned int reg,
					unsigned int mask, unsigned int val)
{
	struct s2mpw03_acpm_bus *ctx = context;
	const struct acpm_pmic_ops *ops = &ctx->acpm->ops->pmic;

	return ops->update_reg(ctx->acpm, ctx->acpm_chan_id, ctx->type,
			       reg & 0xff, ctx->speedy_channel, val, mask);
}

static const struct regmap_bus s2mpw03_acpm_regmap_bus = {
	.write = s2mpw03_acpm_bus_write,
	.read = s2mpw03_acpm_bus_read,
	.reg_update_bits = s2mpw03_acpm_bus_update_bits,
	.max_raw_read = ACPM_MAX_BULK_DATA,
	.max_raw_write = ACPM_MAX_BULK_DATA,
};

/*
 * No register cache and no access tables: every access goes to the chip,
 * as in the vendor driver. Fine for bring-up; a cache can come later.
 */
#define S2MPW03_REGMAP_CFG(_name)			\
	{						\
		.name = _name,				\
		.reg_bits = ACPM_ADDR_BITS,		\
		.val_bits = 8,				\
		.max_register = 0xff,			\
		.cache_type = REGCACHE_NONE,		\
	}

static const struct regmap_config s2mpw03_regmap_cfg[] = {
	S2MPW03_REGMAP_CFG(S2MPW03_REGMAP_TOP),
	S2MPW03_REGMAP_CFG(S2MPW03_REGMAP_PMIC),
	S2MPW03_REGMAP_CFG(S2MPW03_REGMAP_RTC),
	S2MPW03_REGMAP_CFG(S2MPW03_REGMAP_CHG),
	S2MPW03_REGMAP_CFG(S2MPW03_REGMAP_FG),
};

static const u8 s2mpw03_regmap_type[] = {
	S2MPW03_TYPE_TOP,
	S2MPW03_TYPE_PMIC,
	S2MPW03_TYPE_RTC,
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

	ctx->acpm = s2m->acpm;
	ctx->acpm_chan_id = s2m->acpm_chan_id;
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
/* Interrupts                                                              */
/* ---------------------------------------------------------------------- */

/* group -> (regmap, mask register) */
static struct regmap *s2mpw03_group_map(struct s2mpw03_dev *s2m, int group)
{
	return group < 3 ? s2m->pmic : s2m->chg;
}

static unsigned int s2mpw03_group_mask_reg(int group)
{
	return group < 3 ? S2MPW03_PMIC_REG_INT1M + group :
			   S2MPW03_CHG_REG_INT1M + (group - 3);
}

static void s2mpw03_irq_bus_lock(struct irq_data *d)
{
	struct s2mpw03_dev *s2m = irq_data_get_irq_chip_data(d);

	mutex_lock(&s2m->irq_lock);
}

static void s2mpw03_irq_bus_sync_unlock(struct irq_data *d)
{
	struct s2mpw03_dev *s2m = irq_data_get_irq_chip_data(d);
	int i, ret;

	for (i = 0; i < S2MPW03_IRQ_GROUPS; i++) {
		if (s2m->irq_mask_cur[i] == s2m->irq_mask_hw[i])
			continue;
		ret = regmap_write(s2mpw03_group_map(s2m, i),
				   s2mpw03_group_mask_reg(i),
				   s2m->irq_mask_cur[i]);
		if (ret)
			dev_err(s2m->dev, "failed to write irq mask %d: %d\n",
				i, ret);
		else
			s2m->irq_mask_hw[i] = s2m->irq_mask_cur[i];
	}

	mutex_unlock(&s2m->irq_lock);
}

static void s2mpw03_irq_mask(struct irq_data *d)
{
	struct s2mpw03_dev *s2m = irq_data_get_irq_chip_data(d);
	irq_hw_number_t hw = irqd_to_hwirq(d);

	s2m->irq_mask_cur[hw / 8] |= BIT(hw % 8);
}

static void s2mpw03_irq_unmask(struct irq_data *d)
{
	struct s2mpw03_dev *s2m = irq_data_get_irq_chip_data(d);
	irq_hw_number_t hw = irqd_to_hwirq(d);

	s2m->irq_mask_cur[hw / 8] &= ~BIT(hw % 8);
}

static struct irq_chip s2mpw03_irq_chip = {
	.name			= "s2mpw03",
	.irq_bus_lock		= s2mpw03_irq_bus_lock,
	.irq_bus_sync_unlock	= s2mpw03_irq_bus_sync_unlock,
	.irq_mask		= s2mpw03_irq_mask,
	.irq_unmask		= s2mpw03_irq_unmask,
	/* the parent interrupt is made a wakeup source in suspend() */
	.flags			= IRQCHIP_SKIP_SET_WAKE,
};

static int s2mpw03_irq_map(struct irq_domain *d, unsigned int virq,
			   irq_hw_number_t hw)
{
	struct s2mpw03_dev *s2m = d->host_data;

	irq_set_chip_data(virq, s2m);
	irq_set_chip_and_handler(virq, &s2mpw03_irq_chip, handle_level_irq);
	irq_set_nested_thread(virq, 1);
	irq_set_noprobe(virq);
	return 0;
}

static const struct irq_domain_ops s2mpw03_irq_domain_ops = {
	.map	= s2mpw03_irq_map,
	.xlate	= irq_domain_xlate_onecell,
};

static void s2mpw03_dispatch(struct s2mpw03_dev *s2m, int group, u8 pending)
{
	unsigned int virq;
	int bit;

	pending &= ~s2m->irq_mask_cur[group];
	for (bit = 0; bit < 8; bit++) {
		if (!(pending & BIT(bit)))
			continue;
		virq = irq_find_mapping(s2m->domain, group * 8 + bit);
		if (virq)
			handle_nested_irq(virq);
	}
}

/*
 * Read and clear the PMIC and charger interrupt registers and run the
 * handlers. Returns true if anything was pending.
 */
static bool s2mpw03_handle_pending(struct s2mpw03_dev *s2m)
{
	u8 pmic[3] = { }, chg[4] = { };
	bool any = false;
	int ret, i;

	mutex_lock(&s2m->irq_read_lock);

	/* INT registers are clear-on-read */
	ret = regmap_bulk_read(s2m->pmic, S2MPW03_PMIC_REG_INT1, pmic,
			       ARRAY_SIZE(pmic));
	if (ret)
		dev_err_ratelimited(s2m->dev, "read PMIC INT: %d\n", ret);

	ret = regmap_bulk_read(s2m->chg, S2MPW03_CHG_REG_INT1, chg,
			       ARRAY_SIZE(chg));
	if (ret)
		dev_err_ratelimited(s2m->dev, "read CHG INT: %d\n", ret);

	for (i = 0; i < ARRAY_SIZE(pmic); i++)
		any |= pmic[i];
	for (i = 0; i < ARRAY_SIZE(chg); i++)
		any |= chg[i];

	if (any)
		dev_dbg(s2m->dev, "INT pmic %*ph chg %*ph\n",
			(int)sizeof(pmic), pmic, (int)sizeof(chg), chg);

	/*
	 * Power key: when both edges were latched, order them by the
	 * current key level like the vendor driver does
	 * (s2mpw03_power_key_detection()). PWRONR = press, PWRONF = release.
	 */
	if ((pmic[0] & 0x3) == 0x3) {
		unsigned int st = S2MPW03_STATUS1_PWRON;

		regmap_read(s2m->pmic, S2MPW03_PMIC_REG_STATUS1, &st);
		if (st & S2MPW03_STATUS1_PWRON) {
			/* press, then release */
			s2mpw03_dispatch(s2m, 0, BIT(1));
			s2mpw03_dispatch(s2m, 0, BIT(0));
		} else {
			/* release, then press */
			s2mpw03_dispatch(s2m, 0, BIT(0));
			s2mpw03_dispatch(s2m, 0, BIT(1));
		}
		pmic[0] &= ~0x3;
	}

	for (i = 0; i < ARRAY_SIZE(pmic); i++)
		if (pmic[i])
			s2mpw03_dispatch(s2m, i, pmic[i]);
	for (i = 0; i < ARRAY_SIZE(chg); i++)
		if (chg[i])
			s2mpw03_dispatch(s2m, 3 + i, chg[i]);

	mutex_unlock(&s2m->irq_read_lock);

	return any;
}

static void s2mpw03_clear_vgpio_pending(struct s2mpw03_dev *s2m)
{
	u32 val;

	/* write-1-to-clear, as in the vendor s2mpw03_pending_clear() */
	if (s2m->vgpio2ap_pend) {
		val = readl(s2m->vgpio2ap_pend);
		writel(val, s2m->vgpio2ap_pend);
	}
	if (s2m->vgpio2pmu_pend) {
		val = readl(s2m->vgpio2pmu_pend);
		writel(val, s2m->vgpio2pmu_pend);
	}
}

static irqreturn_t s2mpw03_irq_thread(int irq, void *data)
{
	struct s2mpw03_dev *s2m = data;
	u32 ibi = 0;

	s2mpw03_clear_vgpio_pending(s2m);

	if (s2m->vgpio_monitor)
		ibi = readl(s2m->vgpio_monitor);
	dev_dbg(s2m->dev, "irq: VGPIO_RX_MONITOR %08x\n", ibi);

	/*
	 * The vendor driver only reads the blocks flagged in
	 * VGPIO_RX_MONITOR byte 0. Its bit meanings are inconsistent
	 * (PMIC = bit 4 but charger = bit 2), so read both blocks every
	 * time: two ACPM round trips.
	 */
	return s2mpw03_handle_pending(s2m) ? IRQ_HANDLED : IRQ_NONE;
}

static void s2mpw03_poll_work(struct work_struct *work)
{
	struct s2mpw03_dev *s2m = container_of(to_delayed_work(work),
					       struct s2mpw03_dev, poll_work);

	s2mpw03_handle_pending(s2m);
	queue_delayed_work(system_freezable_wq, &s2m->poll_work,
			   msecs_to_jiffies(s2m->poll_interval));
}

static void s2mpw03_put_domain(void *data)
{
	struct s2mpw03_dev *s2m = data;
	int i;

	cancel_delayed_work_sync(&s2m->poll_work);
	for (i = 0; i < S2MPW03_IRQ_NR; i++)
		irq_dispose_mapping(irq_find_mapping(s2m->domain, i));
	irq_domain_remove(s2m->domain);
}

static int s2mpw03_irq_init(struct s2mpw03_dev *s2m)
{
	struct device *dev = s2m->dev;
	unsigned int val;
	int i, ret;

	mutex_init(&s2m->irq_lock);
	mutex_init(&s2m->irq_read_lock);

	/* Mask everything, clear stale status */
	for (i = 0; i < S2MPW03_IRQ_GROUPS; i++) {
		s2m->irq_mask_cur[i] = 0xff;
		s2m->irq_mask_hw[i] = 0xff;
		ret = regmap_write(s2mpw03_group_map(s2m, i),
				   s2mpw03_group_mask_reg(i), 0xff);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to mask interrupts\n");
	}
	regmap_write(s2m->pmic, S2MPW03_PMIC_REG_INT4M, 0xff);

	s2m->domain = irq_domain_create_linear(dev_fwnode(dev),
					       S2MPW03_IRQ_NR,
					       &s2mpw03_irq_domain_ops, s2m);
	if (!s2m->domain)
		return -ENOMEM;
	INIT_DELAYED_WORK(&s2m->poll_work, s2mpw03_poll_work);
	ret = devm_add_action_or_reset(dev, s2mpw03_put_domain, s2m);
	if (ret)
		return ret;

	/*
	 * Top level source mask: unmask PMIC and charger, as the vendor
	 * driver does. The vendor also unmasks the codec, which has no
	 * driver here (its interrupts would never be cleared), and never
	 * unmasks the fuel gauge.
	 */
	ret = regmap_read(s2m->top, S2MPW03_TOP_REG_INTSRC_MASK, &val);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read INTSRC_MASK\n");
	dev_info(dev, "INTSRC_MASK was 0x%02x\n", val);
	val = 0xff & ~(S2MPW03_INTSRC_PMIC | S2MPW03_INTSRC_CHG);
	ret = regmap_write(s2m->top, S2MPW03_TOP_REG_INTSRC_MASK, val);
	if (ret)
		return dev_err_probe(dev, ret, "failed to write INTSRC_MASK\n");

	/* Read once to clear whatever the bootloader left */
	s2mpw03_handle_pending(s2m);

	s2m->irq = platform_get_irq_optional(to_platform_device(dev), 0);
	if (s2m->irq > 0) {
		ret = devm_request_threaded_irq(dev, s2m->irq, NULL,
						s2mpw03_irq_thread,
						IRQF_ONESHOT, "s2mpw03", s2m);
		if (ret) {
			dev_err(dev, "failed to request irq %d (%d), polling\n",
				s2m->irq, ret);
			s2m->irq = 0;
		}
	} else {
		s2m->irq = 0;
	}

	s2m->poll_interval = poll_ms;
	if (!s2m->irq && (!s2m->poll_interval || s2m->poll_interval > 200))
		s2m->poll_interval = 200;	/* key presses must not get lost */

	if (s2m->poll_interval) {
		dev_info(dev, "polling interrupt registers every %u ms\n",
			 s2m->poll_interval);
		queue_delayed_work(system_freezable_wq, &s2m->poll_work,
				   msecs_to_jiffies(s2m->poll_interval));
	}

	return 0;
}

/* ---------------------------------------------------------------------- */
/* Child devices                                                           */
/* ---------------------------------------------------------------------- */

static const struct resource s2mpw03_rtc_resources[] = {
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_RTCA0, "alarm"),
};

static const struct resource s2mpw03_key_resources[] = {
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_PWRONR, "pwronr"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_PWRONF, "pwronf"),
};

static const struct resource s2mpw03_chg_resources[] = {
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_ACOKBR, "acokr"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_ACOKBF, "acokf"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_CHGVIN, "chgvin"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_CHGVINOVP, "chgvinovp"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_RECHG, "rechg"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_CHGDONE, "chgdone"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_TOPOFF, "topoff"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_CHGSTS, "chgsts"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_TMROUT, "tmrout"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_BATDET, "batdet"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_JIGON, "jigon"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_RID_ATTACH, "rid-attach"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_USB_BOOT_ON, "usb-boot-on"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_USB_BOOT_OFF, "usb-boot-off"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_UART_BOOT_ON, "uart-boot-on"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_UART_BOOT_OFF, "uart-boot-off"),
	DEFINE_RES_IRQ_NAMED(S2MPW03_IRQ_CHG_UART_CABLE, "uart-cable"),
};

static const struct mfd_cell s2mpw03_devs[] = {
	MFD_CELL_NAME("s2mpw03-regulator"),
	MFD_CELL_OF("s2mpw03-rtc", s2mpw03_rtc_resources, NULL, 0, 0,
		    "samsung,s2mpw03-rtc"),
	MFD_CELL_OF("s2mpw03-power-key", s2mpw03_key_resources, NULL, 0, 0,
		    "samsung,s2mpw03-power-key"),
	MFD_CELL_OF("s2mpw03-charger", s2mpw03_chg_resources, NULL, 0, 0,
		    "samsung,s2mpw03-charger"),
	MFD_CELL_OF("s2mpw03-fuelgauge", NULL, NULL, 0, 0,
		    "samsung,s2mpw03-fuelgauge"),
};

/* ---------------------------------------------------------------------- */

static void __iomem *s2mpw03_map_reg(struct s2mpw03_dev *s2m,
				     const char *prop, u32 def)
{
	u32 addr = def;

	of_property_read_u32(s2m->dev->of_node, prop, &addr);
	if (!addr)
		return NULL;
	return devm_ioremap(s2m->dev, addr, sizeof(u32));
}

static void s2mpw03_dump(struct s2mpw03_dev *s2m)
{
	u8 buf[8];
	int reg;

	for (reg = 0; reg < 0x58; reg += 8) {
		if (regmap_bulk_read(s2m->pmic, reg, buf, sizeof(buf)))
			return;
		dev_info(s2m->dev, "pmic %02x: %*ph\n", reg,
			 (int)sizeof(buf), buf);
	}
}

static int s2mpw03_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct s2mpw03_dev *s2m;
	unsigned int id;
	int i, ret;

	s2m = devm_kzalloc(dev, sizeof(*s2m), GFP_KERNEL);
	if (!s2m)
		return -ENOMEM;
	s2m->dev = dev;
	platform_set_drvdata(pdev, s2m);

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
		switch (s2mpw03_regmap_type[i]) {
		case S2MPW03_TYPE_TOP:
			s2m->top = map;
			break;
		case S2MPW03_TYPE_PMIC:
			s2m->pmic = map;
			break;
		case S2MPW03_TYPE_RTC:
			s2m->rtc = map;
			break;
		case S2MPW03_TYPE_CHG:
			s2m->chg = map;
			break;
		case S2MPW03_TYPE_FG:
			s2m->fg = map;
			break;
		}
	}

	ret = regmap_read(s2m->top, S2MPW03_TOP_REG_PMICID, &id);
	if (ret)
		return dev_err_probe(dev, ret,
				     "no answer on ACPM channel %u (wrong samsung,acpm-ipc-channel?)\n",
				     s2m->acpm_chan_id);
	dev_info(dev, "S2MPW03 rev 0x%x otp 0x%x (PMICID 0x%02x) on ACPM channel %u\n",
		 (id & S2MPW03_PMICID_REV_MASK) >> 4,
		 id & S2MPW03_PMICID_OTP_MASK, id, s2m->acpm_chan_id);

	if (dump_regs)
		s2mpw03_dump(s2m);

	s2m->vgpio_monitor = s2mpw03_map_reg(s2m, "samsung,vgpio-rx-monitor",
					     S2MPW03_VGPIO_RX_MONITOR);
	s2m->vgpio2ap_pend = s2mpw03_map_reg(s2m, "samsung,vgpio2ap-pend",
					     S2MPW03_VGPIO2AP_IPEND);
	s2m->vgpio2pmu_pend = s2mpw03_map_reg(s2m, "samsung,vgpio2pmu-pend",
					      S2MPW03_VGPIO2PMU_IPEND);

	ret = s2mpw03_irq_init(s2m);
	if (ret)
		return ret;

	/* Clear the power-off source like the vendor regulator driver */
	regmap_write(s2m->pmic, S2MPW03_PMIC_REG_OFFSRC, 0);

	ret = devm_mfd_add_devices(dev, PLATFORM_DEVID_NONE, s2mpw03_devs,
				   ARRAY_SIZE(s2mpw03_devs), NULL, 0,
				   s2m->domain);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add MFD cells\n");

	device_init_wakeup(dev, true);

	return 0;
}

static int s2mpw03_suspend(struct device *dev)
{
	struct s2mpw03_dev *s2m = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&s2m->poll_work);
	/* power key, RTC alarm and charger events wake the system */
	if (s2m->irq && device_may_wakeup(dev))
		enable_irq_wake(s2m->irq);
	return 0;
}

static int s2mpw03_resume(struct device *dev)
{
	struct s2mpw03_dev *s2m = dev_get_drvdata(dev);

	if (s2m->irq && device_may_wakeup(dev))
		disable_irq_wake(s2m->irq);
	if (s2m->poll_interval)
		queue_delayed_work(system_freezable_wq, &s2m->poll_work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(s2mpw03_pm_ops, s2mpw03_suspend,
				s2mpw03_resume);

static const struct of_device_id s2mpw03_of_match[] = {
	{ .compatible = "samsung,s2mpw03-pmic" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpw03_of_match);

static struct platform_driver s2mpw03_driver = {
	.driver = {
		.name = "s2mpw03-acpm",
		.of_match_table = s2mpw03_of_match,
		.pm = pm_sleep_ptr(&s2mpw03_pm_ops),
	},
	.probe = s2mpw03_probe,
};
module_platform_driver(s2mpw03_driver);

MODULE_DESCRIPTION("Samsung S2MPW03 PMIC core (ACPM)");
MODULE_LICENSE("GPL");
