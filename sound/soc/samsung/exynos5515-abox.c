// SPDX-License-Identifier: GPL-2.0-only
/*
 * Firmware-less ASoC driver for the ABOX audio subsystem of the Samsung
 * Exynos5515 (Exynos W920) SoC.
 *
 * The register layout and the programming sequences used here are taken
 * from Samsung's ABOX driver (sound/soc/samsung/exynos/abox, ABOX v3.21),
 * Copyright (c) 2018-2022 Samsung Electronics Co. Ltd.
 *
 * Copyright (c) 2026 Vicy-DE <maier_victor@web.de>
 *
 * Samsung's driver boots a Cortex-A32 DSP inside ABOX and lets its
 * firmware program the DMA engines on IPC requests. This driver programs
 * one fixed path directly from Linux instead:
 *
 *   playback: memory -> RDMA0 -> SPUS0 -> SIFSn -> UAIF0 (I2S) -> codec
 *   capture:  codec -> UAIF0 (I2S) -> NSRC0 -> SPUM -> WDMA0 -> memory
 *
 * so neither the DSP firmware nor the ABOX IOMMU are used (the SysMMU is
 * left in its reset/bypass state and the DMA engines see physical
 * addresses). The DMA position is polled with a hrtimer instead of using
 * the ABOX-internal interrupt controller.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/sched/clock.h>
#include <linux/sizes.h>

#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

/* ABOX system registers */
#define ABOX_VERSION			0x0004
#define ABOX_SYSPOWER_CTRL		0x0010
#define ABOX_SYSPOWER_STATUS		0x0014
#define ABOX_DYN_CLOCK_OFF		0x0030
#define ABOX_DYN_CLOCK_OFF1		0x0034
#define ABOX_QCHANNEL_DISABLE		0x0038
#define ABOX_ROUTE_CTRL0		0x0040
#define ABOX_ROUTE_CTRL1		0x0044
#define ABOX_ROUTE_CTRL2		0x0048

/* SPUS (playback stream processing) */
#define ABOX_SPUS_CTRL_FC0		0x0200
#define ABOX_SPUS_CTRL1			0x0204
#define ABOX_SPUS_CTRL2			0x0208
#define ABOX_SPUS_SBANK_RDMA(x)		(0x0220 + 0x4 * (x))
#define ABOX_SPUS_CTRL_SIFS_CNT(x)	(0x0290 + 0x4 * (x))	/* x <= 3 */
#define ABOX_SPUS_LATENCY_CTRL0		0x02a0

/* SPUM (capture stream processing) */
#define ABOX_SPUM_CTRL0			0x0300
#define ABOX_SPUM_SBANK_NSRC(x)		(0x0328 + 0x4 * (x))

/* UAIF (I2S/PCM interfaces) */
#define ABOX_UAIF_CTRL0(x)		(0x0500 + 0x10 * (x))
#define ABOX_UAIF_CTRL1(x)		(0x0504 + 0x10 * (x))
#define ABOX_UAIF_STATUS(x)		(0x050c + 0x10 * (x))

/* DMA engines */
#define ABOX_RDMA_BASE(x)		(0x1000 + 0x100 * (x))
#define ABOX_WDMA_BASE(x)		(0x3000 + 0x100 * (x))
#define DMA_CTRL			0x00
#define DMA_BUF_STR			0x08
#define DMA_BUF_END			0x0c
#define DMA_BUF_OFFSET			0x10
#define DMA_STR_POINT			0x14
#define DMA_VOL_FACTOR			0x18
#define DMA_VOL_CHANGE			0x1c
#define DMA_BIT_CTRL			0x24
#define DMA_STATUS			0x30

#define SYSPOWER_ON			BIT(0)

#define QCHANNEL_BCLK_UAIF(x)		BIT(2 + (x))

#define ROUTE_UAIF_SPK(x)		(GENMASK(3, 0) << (4 * (x)))
#define ROUTE_NSRC(x)			(GENMASK(4, 0) << (5 * (x)))
#define ROUTE_NSRC_UAIF(x)		(0x8 + (x))

#define SPUS_FC_ASRC(x)			BIT(8 * (x))
#define SPUS_FC_OUT(x)			(GENMASK(4, 1) << (8 * (x)))
#define SPUS_FC_IN(x)			(GENMASK(6, 5) << (8 * (x)))
/* SIFS0 = 0x1, SIFSn = n << 1 (see SPUS_OUT() in Samsung's abox_cmpnt.c) */
#define SPUS_FC_OUT_SIFS(n)		((n) ? ((n) << 1) : 0x1)
#define SPUS_CTRL1_MIXP_FORMAT		GENMASK(4, 0)
#define SPUS_CTRL1_SIFS_OUT_SEL(n)	(GENMASK(3, 0) << (12 + 4 * ((n) - 1)))
#define SPUS_CTRL2_STMIX_FORMAT		GENMASK(20, 16)

#define SPUM_NSRC_ASRC(x)		BIT(4 + 4 * (x))
#define SPUM_NSRC_OUT_SIFMS(x)		BIT(4 + 4 * (x) + 3)

#define SBANK_SIZE			GENMASK(29, 20)		/* 16 byte units */
#define SBANK_STR			GENMASK(13, 4)		/* 16 byte units */

#define UAIF_CTRL0_SPK_ENABLE		BIT(0)
#define UAIF_CTRL0_MIC_ENABLE		BIT(1)
#define UAIF_CTRL0_MODE_PROVIDER	BIT(2)
#define UAIF_CTRL0_IRQ_MODE		BIT(3)
#define UAIF_CTRL0_DATA_MODE		BIT(4)
#define UAIF_CTRL1_VALID_END		GENMASK(5, 0)
#define UAIF_CTRL1_VALID_STR		GENMASK(11, 6)
#define UAIF_CTRL1_SBIT_MAX		GENMASK(17, 12)
#define UAIF_CTRL1_SLOT_MAX		GENMASK(20, 18)
#define UAIF_CTRL1_WS_POLAR		BIT(21)
#define UAIF_CTRL1_WS_MODE		BIT(22)
#define UAIF_CTRL1_BCLK_POLARITY	BIT(23)
#define UAIF_CTRL1_FORMAT		GENMASK(28, 24)

#define DMA_CTRL_ENABLE			BIT(0)
#define DMA_CTRL_FORMAT			GENMASK(12, 8)
#define DMA_CTRL_PACKED			BIT(14)
#define DMA_CTRL_FUNC			GENMASK(18, 16)
#define DMA_CTRL_BURST_LEN		GENMASK(22, 19)
#define DMA_BIT_CTRL_DST_WIDTH		GENMASK(17, 16)
#define DMA_STATUS_PROGRESS		BIT(31)
#define DMA_STATUS_OFFSET_CNT		GENMASK(27, 20)
#define DMA_STATUS_BUF_CNT		GENMASK(19, 0)
#define DMA_VOL_UNITY			BIT(23)

/* PMU (Samsung's pmucal "blkpwr_aud" sequence and "samsung,pmu-pad-ret") */
#define PMU_DPU_STATUS			0x1d04
#define PMU_DPU_STATUS_ON		BIT(0)
#define PMU_SPARE_CTRL			0x3d14
#define PMU_SPARE_CTRL_AUD_ON		BIT(6)
#define PMU_AUD_PAD_RET_DEFAULT		0x1d20
#define PMU_AUD_PAD_RET_MASK_DEFAULT	BIT(11)

/* EL3 call to re-apply the TZPC settings of a block after power-on */
#define SMC_CMD_PREPARE_PD_ONOFF	0x82000410
#define EXYNOS_WAKEUP_PD_DOWN		1
#define RUNTIME_PM_TZPC_GROUP		2

#define ABOX_UAIF_ID			0
#define ABOX_RDMA_ID			0
#define ABOX_WDMA_ID			0
#define ABOX_NSRC_ID			0

#define ABOX_RATES			SNDRV_PCM_RATE_48000
#define ABOX_FORMATS			(SNDRV_PCM_FMTBIT_S16_LE | \
					 SNDRV_PCM_FMTBIT_S32_LE)
#define ABOX_BUFFER_BYTES_MAX		SZ_128K
#define ABOX_PERIOD_BYTES_MIN		SZ_256
/* BUF_OFFSET is a 12 bit field in 16 byte units */
#define ABOX_PERIOD_BYTES_MAX		SZ_32K

static unsigned int sifs = 1;
module_param(sifs, uint, 0644);
MODULE_PARM_DESC(sifs, "SIFS used for playback: 0 = through the MIXP mixer, 1-3 = direct (default 1)");

static bool check;
module_param(check, bool, 0444);
MODULE_PARM_DESC(check, "Bring-up: log power state, ABOX and SysMMU registers and stop; writes no register (see also tzpc_restore)");

static bool aud_request;
module_param(aud_request, bool, 0444);
MODULE_PARM_DESC(aud_request, "Ask the APM firmware to power the audio domain. Not needed while the display is on, same domain (default off)");

static bool tzpc_restore = true;
module_param(tzpc_restore, bool, 0444);
MODULE_PARM_DESC(tzpc_restore, "Ask EL3 to restore the DPU/AUD TZPC setup at power-on (default on)");

static bool timer_pointer;
module_param(timer_pointer, bool, 0644);
MODULE_PARM_DESC(timer_pointer, "Debug: derive the DMA position from elapsed time instead of the DMA status register");

static bool sysmmu_disable;
module_param(sysmmu_disable, bool, 0444);
MODULE_PARM_DESC(sysmmu_disable, "Debug: force the ABOX SysMMU to bypass if it is found enabled");

static unsigned int poll_us;
module_param(poll_us, uint, 0644);
MODULE_PARM_DESC(poll_us, "Position poll interval in us (0 = quarter of a period)");

/*
 * Gate clocks kept enabled while the driver is bound, all optional: the block
 * uses automatic clock gating, and its bus clock is shared with the display.
 */
static const char * const abox_gate_clks[] = {
	"aclk", "aclk_irq", "cnt", "uaif0", "bclk_gate", "mclk_gate",
};

struct abox_stream {
	struct abox_lite *abox;
	struct snd_pcm_substream *substream;
	struct hrtimer timer;
	ktime_t interval;
	ktime_t start_time;
	unsigned int base;		/* DMA register block */
	unsigned int period_bytes;
	unsigned int buffer_bytes;
	unsigned int last_period;
	bool running;
	bool warned;
};

struct abox_lite {
	struct device *dev;
	void __iomem *sfr;
	void __iomem *aud_status;
	struct regmap *pmu;
	struct clk_bulk_data clks[6];
	struct clk *bclk;
	struct clk *mclk;
	spinlock_t lock;		/* protects read-modify-write of SFRs */
	unsigned int fmt;
	unsigned int active;		/* bitmask of running streams */
	struct abox_stream st[2];
	struct debugfs_regset32 regset;
	struct dentry *debugfs;
};

static u32 abox_readl(struct abox_lite *abox, unsigned int reg)
{
	return readl(abox->sfr + reg);
}

static void abox_writel(struct abox_lite *abox, unsigned int reg, u32 val)
{
	writel(val, abox->sfr + reg);
}

static void abox_update(struct abox_lite *abox, unsigned int reg, u32 mask,
			u32 val)
{
	unsigned long flags;
	u32 old;

	spin_lock_irqsave(&abox->lock, flags);
	old = readl(abox->sfr + reg);
	writel((old & ~mask) | (val & mask), abox->sfr + reg);
	spin_unlock_irqrestore(&abox->lock, flags);
}

/* Sample format encoding of ABOX: (bytes per sample - 1) << 3 | (channels - 1) */
static u32 abox_format(unsigned int width, unsigned int channels)
{
	return (((width / 8) - 1) << 3) | (channels - 1);
}

/* ------------------------------------------------------------------------ */
/* power and clocks */

static void abox_tzpc_restore(struct abox_lite *abox)
{
	struct arm_smccc_res res;
	u32 addr;

	if (!tzpc_restore)
		return;

	/* "need_smc" of pd-aud in the stock device tree */
	if (of_property_read_u32(abox->dev->of_node, "samsung,tzpc-smc-addr",
				 &addr))
		return;

	arm_smccc_smc(SMC_CMD_PREPARE_PD_ONOFF, EXYNOS_WAKEUP_PD_DOWN, addr,
		      RUNTIME_PM_TZPC_GROUP, 0, 0, 0, 0, &res);
	dev_info(abox->dev, "TZPC restore smc(%#x): %#lx%s\n", addr, res.a0,
		 res.a0 ? " (failed)" : "");
}

static int abox_power_on(struct abox_lite *abox)
{
	struct device *dev = abox->dev;
	u32 pad_ret[2] = { PMU_AUD_PAD_RET_DEFAULT,
			   PMU_AUD_PAD_RET_MASK_DEFAULT };
	u32 val;
	int ret;

	of_property_read_u32_array(dev->of_node, "samsung,pmu-pad-ret",
				   pad_ret, ARRAY_SIZE(pad_ret));

	regmap_read(abox->pmu, PMU_DPU_STATUS, &val);
	dev_info(dev, "power domain DPU/AUD %s (%#x)\n",
		 val & PMU_DPU_STATUS_ON ? "on" : "OFF", val);
	regmap_read(abox->pmu, PMU_SPARE_CTRL, &val);
	dev_info(dev, "PMU SPARE_CTRL %#x, APM AUD_STATUS %#x\n", val,
		 abox->aud_status ? readl(abox->aud_status) : 0);
	regmap_read(abox->pmu, pad_ret[0], &val);
	dev_info(dev, "PMU pad retention %#x: %#x\n", pad_ret[0], val);

	/*
	 * ABOX sits in the DPU power domain. The APM firmware keeps that
	 * domain up for audio once this request bit is set (pmucal aud_on).
	 * While the display is on the domain is up anyway.
	 */
	if (aud_request && !check) {
		regmap_update_bits(abox->pmu, PMU_SPARE_CTRL,
				   PMU_SPARE_CTRL_AUD_ON, PMU_SPARE_CTRL_AUD_ON);

		if (abox->aud_status) {
			ret = readl_poll_timeout(abox->aud_status, val,
						 val & BIT(0), 100, 100000);
			if (ret)
				dev_warn(dev, "APM did not ack AUD on (%#x)\n",
					 val);
		}
	}

	/* without power the first register access would hang the bus */
	ret = regmap_read_poll_timeout(abox->pmu, PMU_DPU_STATUS, val,
				       val & PMU_DPU_STATUS_ON, 100, 100000);
	if (ret)
		return dev_err_probe(dev, -ENODEV,
				     "DPU/AUD power domain is off (%#x)\n", val);

	abox_tzpc_restore(abox);

	if (check)
		return 0;

	/* release the retention of the audio pads (I2S, MCLK) */
	regmap_update_bits(abox->pmu, pad_ret[0], pad_ret[1], pad_ret[1]);

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(abox->clks), abox->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable clocks\n");

	return 0;
}

/*
 * Clock tree of the audio interface, done here instead of with
 * assigned-clocks so that a failure only warns instead of failing probe:
 * AUD_PLL / 2 -> CMU_TOP DPU_AUDIF (73.728 MHz, Samsung's audif rate for
 * uaif-max-div 512) -> CMU_DPU AUDIF_USER -> UAIF0 BCLK divider / MCLK.
 */
static void abox_setup_clocks(struct abox_lite *abox)
{
	struct device *dev = abox->dev;
	struct clk *src, *mux, *div, *user, *uaif_mux;
	u32 audif_rate = 73728000;
	int ret;

	of_property_read_u32(dev->of_node, "samsung,audif-rate", &audif_rate);

	src = devm_clk_get_optional(dev, "audif_src");
	mux = devm_clk_get_optional(dev, "audif_mux");
	div = devm_clk_get_optional(dev, "audif");
	user = devm_clk_get_optional(dev, "audif_user");
	uaif_mux = devm_clk_get_optional(dev, "uaif0_mux");
	if (IS_ERR(src) || IS_ERR(mux) || IS_ERR(div) || IS_ERR(user) ||
	    IS_ERR(uaif_mux)) {
		dev_warn(dev, "audio clock tree incomplete, using boot setup\n");
		return;
	}

	dev_info(dev, "AUD_PLL/2 %lu Hz\n", clk_get_rate(src));

	if (mux && src) {
		ret = clk_set_parent(mux, src);
		if (ret)
			dev_warn(dev, "audif mux: %d\n", ret);
	}
	if (div && src && clk_get_rate(src)) {
		/*
		 * The divider never goes above the requested rate, and the PLL
		 * may be a few Hz off: ask for what the wanted divisor gives.
		 */
		unsigned long rate = clk_get_rate(src);
		unsigned long n = DIV_ROUND_CLOSEST(rate, audif_rate);

		ret = clk_set_rate(div, DIV_ROUND_UP(rate, n ?: 1));
		if (ret)
			dev_warn(dev, "audif rate: %d\n", ret);
	}
	if (user && div) {
		ret = clk_set_parent(user, div);
		if (ret)
			dev_warn(dev, "audif user mux: %d\n", ret);
	}
	if (uaif_mux) {
		ret = clk_set_parent(uaif_mux, abox->bclk);
		if (ret)
			dev_warn(dev, "uaif0 mux: %d\n", ret);
	}

	if (abox->mclk) {
		/* codec master clock, Samsung's abox_uaif_hw_params() */
		ret = clk_set_rate(abox->mclk, 24576000);
		if (ret)
			dev_warn(dev, "mclk set_rate failed: %d\n", ret);
	}

	dev_info(dev, "audif %lu Hz, mclk %lu Hz\n",
		 div ? clk_get_rate(div) : 0,
		 abox->mclk ? clk_get_rate(abox->mclk) : 0);
}

/*
 * The DMA engines use physical addresses, which only works while the ABOX
 * SysMMU is disabled (its reset state). Report its state for bring-up.
 */
static void abox_check_sysmmu(struct abox_lite *abox, void __iomem *sysmmu)
{
	u32 ctrl, cfg, version;

	if (!sysmmu)
		return;

	ctrl = readl(sysmmu + 0x0000);	/* MMU_CTRL */
	cfg = readl(sysmmu + 0x0004);	/* MMU_CFG */
	version = readl(sysmmu + 0x0034);	/* MMU_VERSION */
	dev_info(abox->dev, "SysMMU ctrl %#x cfg %#x version %#x\n", ctrl, cfg,
		 version);

	if (ctrl & BIT(0)) {
		dev_warn(abox->dev, "ABOX SysMMU is enabled, DMA will fault\n");
		if (sysmmu_disable && !check) {
			writel(0, sysmmu + 0x0000);
			dev_warn(abox->dev, "SysMMU ctrl now %#x\n",
				 readl(sysmmu + 0x0000));
		}
	}
}

static void abox_hw_init(struct abox_lite *abox)
{
	struct device *dev = abox->dev;
	u32 val;
	int ret;

	dev_info(dev, "reading ABOX version (SFR access check)\n");
	val = abox_readl(abox, ABOX_VERSION);
	dev_info(dev, "ABOX version %#x\n", val);

	/* register defaults applied by Samsung's driver (abox_soc_321.c) */
	abox_writel(abox, ABOX_DYN_CLOCK_OFF, 0xffffffff);
	abox_writel(abox, ABOX_DYN_CLOCK_OFF1, 0x3fffffff);
	abox_writel(abox, ABOX_SPUS_SBANK_RDMA(ABOX_RDMA_ID),
		    FIELD_PREP(SBANK_SIZE, SZ_512 / 16) |
		    FIELD_PREP(SBANK_STR, 0));
	abox_writel(abox, ABOX_SPUM_SBANK_NSRC(ABOX_NSRC_ID),
		    FIELD_PREP(SBANK_SIZE, SZ_512 / 16) |
		    FIELD_PREP(SBANK_STR, 0));
	abox_writel(abox, ABOX_RDMA_BASE(ABOX_RDMA_ID) + DMA_VOL_FACTOR,
		    DMA_VOL_UNITY);
	abox_writel(abox, ABOX_WDMA_BASE(ABOX_WDMA_ID) + DMA_VOL_FACTOR,
		    DMA_VOL_UNITY);
	abox_writel(abox, ABOX_SPUS_LATENCY_CTRL0, 0);

	/* keep the path to DRAM up (abox_request_dram_on()) */
	abox_update(abox, ABOX_SYSPOWER_CTRL, SYSPOWER_ON, SYSPOWER_ON);
	ret = readl_poll_timeout(abox->sfr + ABOX_SYSPOWER_STATUS, val,
				 val & SYSPOWER_ON, 10, 10000);
	if (ret)
		dev_warn(dev, "DRAM request not acknowledged (%#x)\n", val);

	/*
	 * Keep BCLK/MCLK of UAIF0 running (abox_enable_mclk()): the codec
	 * needs MCLK whenever it is powered, also for register access.
	 */
	abox_update(abox, ABOX_QCHANNEL_DISABLE,
		    QCHANNEL_BCLK_UAIF(ABOX_UAIF_ID),
		    QCHANNEL_BCLK_UAIF(ABOX_UAIF_ID));
}

/* ------------------------------------------------------------------------ */
/* DMA */

static bool abox_dma_progress(struct abox_stream *st)
{
	return abox_readl(st->abox, st->base + DMA_STATUS) &
	       DMA_STATUS_PROGRESS;
}

/* busy-wait up to 10 ms like abox_dma_barrier() */
static void abox_dma_barrier(struct abox_stream *st, bool enable)
{
	u64 timeout = local_clock() + 10 * NSEC_PER_MSEC;

	while (abox_dma_progress(st) != enable) {
		if (local_clock() > timeout) {
			dev_warn_ratelimited(st->abox->dev,
					     "DMA %#x %s timeout\n", st->base,
					     enable ? "enable" : "disable");
			break;
		}
		udelay(10);
	}
}

static unsigned int abox_dma_pos(struct abox_stream *st)
{
	struct snd_pcm_runtime *runtime = st->substream->runtime;
	u32 status, cnt, count;
	unsigned int pos;

	if (timer_pointer) {
		u64 ns = ktime_to_ns(ktime_sub(ktime_get(), st->start_time));
		u64 frames = div_u64(ns * runtime->rate, NSEC_PER_SEC);

		return (unsigned int)do_div(frames, runtime->buffer_size) *
		       frames_to_bytes(runtime, 1);
	}

	status = abox_readl(st->abox, st->base + DMA_STATUS);
	cnt = FIELD_GET(DMA_STATUS_OFFSET_CNT, status);
	count = FIELD_GET(DMA_STATUS_BUF_CNT, status);
	if (count >= st->period_bytes)
		count = 0;
	pos = cnt * st->period_bytes + count;

	return pos % st->buffer_bytes;
}

static enum hrtimer_restart abox_timer_fn(struct hrtimer *timer)
{
	struct abox_stream *st = container_of(timer, struct abox_stream, timer);
	unsigned int period;

	if (!READ_ONCE(st->running))
		return HRTIMER_NORESTART;

	if (!st->warned && !timer_pointer && !abox_dma_progress(st) &&
	    ktime_ms_delta(ktime_get(), st->start_time) > 500) {
		st->warned = true;
		dev_warn(st->abox->dev,
			 "DMA %#x not in progress: ctrl %#x status %#x\n",
			 st->base, abox_readl(st->abox, st->base + DMA_CTRL),
			 abox_readl(st->abox, st->base + DMA_STATUS));
	}

	period = abox_dma_pos(st) / st->period_bytes;
	if (period != st->last_period) {
		st->last_period = period;
		snd_pcm_period_elapsed(st->substream);
	}

	hrtimer_forward_now(timer, st->interval);
	return HRTIMER_RESTART;
}

static void abox_dma_setup(struct abox_stream *st,
			   struct snd_pcm_runtime *runtime)
{
	struct abox_lite *abox = st->abox;
	unsigned int width = snd_pcm_format_physical_width(runtime->format);
	u32 addr = lower_32_bits(runtime->dma_addr);
	u32 ctrl;

	st->buffer_bytes = snd_pcm_lib_buffer_bytes(st->substream);
	st->period_bytes = snd_pcm_lib_period_bytes(st->substream);

	abox_writel(abox, st->base + DMA_BUF_STR, addr);
	abox_writel(abox, st->base + DMA_BUF_END, addr + st->buffer_bytes);
	abox_writel(abox, st->base + DMA_BUF_OFFSET, st->period_bytes);
	abox_writel(abox, st->base + DMA_STR_POINT, addr);
	abox_writel(abox, st->base + DMA_VOL_FACTOR, DMA_VOL_UNITY);
	abox_update(abox, st->base + DMA_BIT_CTRL, DMA_BIT_CTRL_DST_WIDTH,
		    FIELD_PREP(DMA_BIT_CTRL_DST_WIDTH, width / 8 - 1));

	ctrl = abox_readl(abox, st->base + DMA_CTRL);
	ctrl &= ~(DMA_CTRL_ENABLE | DMA_CTRL_FORMAT | DMA_CTRL_PACKED |
		  DMA_CTRL_FUNC | DMA_CTRL_BURST_LEN);
	ctrl |= FIELD_PREP(DMA_CTRL_FORMAT,
			   abox_format(width, runtime->channels));
	ctrl |= FIELD_PREP(DMA_CTRL_BURST_LEN, 0x4);
	abox_writel(abox, st->base + DMA_CTRL, ctrl);

	dev_dbg(abox->dev, "DMA %#x: %#x+%#x period %#x ctrl %#x\n", st->base,
		addr, st->buffer_bytes, st->period_bytes, ctrl);
}

static void abox_dma_start(struct abox_stream *st)
{
	struct snd_pcm_runtime *runtime = st->substream->runtime;
	unsigned long period_us;

	abox_dma_barrier(st, false);
	abox_update(st->abox, st->base + DMA_CTRL, DMA_CTRL_ENABLE,
		    DMA_CTRL_ENABLE);

	period_us = div_u64((u64)runtime->period_size * USEC_PER_SEC,
			    runtime->rate);
	st->interval = us_to_ktime(poll_us ? poll_us :
				   max(period_us / 4, 1000UL));
	st->last_period = 0;
	st->warned = false;
	st->start_time = ktime_get();
	WRITE_ONCE(st->running, true);
	hrtimer_start(&st->timer, st->interval, HRTIMER_MODE_REL);
}

static void abox_dma_stop(struct abox_stream *st)
{
	WRITE_ONCE(st->running, false);
	hrtimer_try_to_cancel(&st->timer);

	abox_dma_barrier(st, true);
	abox_update(st->abox, st->base + DMA_CTRL, DMA_CTRL_ENABLE, 0);
}

/* ------------------------------------------------------------------------ */
/* routing */

static void abox_route_playback(struct abox_lite *abox, u32 format)
{
	unsigned int n = min(sifs, 3U);

	/* RDMA0 -> SPUS0 (no ASRC) -> SIFSn */
	abox_update(abox, ABOX_SPUS_CTRL_FC0,
		    SPUS_FC_IN(ABOX_RDMA_ID) | SPUS_FC_OUT(ABOX_RDMA_ID) |
		    SPUS_FC_ASRC(ABOX_RDMA_ID),
		    SPUS_FC_OUT_SIFS(n) << (8 * ABOX_RDMA_ID + 1));

	if (n) {
		/* SIFSn takes SPUS OUT0 */
		abox_update(abox, ABOX_SPUS_CTRL1, SPUS_CTRL1_SIFS_OUT_SEL(n),
			    ABOX_RDMA_ID << (12 + 4 * (n - 1)));
	}
	/* SIFS0 is the output of the MIXP mixer, set its format anyway */
	abox_update(abox, ABOX_SPUS_CTRL1, SPUS_CTRL1_MIXP_FORMAT,
		    FIELD_PREP(SPUS_CTRL1_MIXP_FORMAT, format));
	abox_update(abox, ABOX_SPUS_CTRL2, SPUS_CTRL2_STMIX_FORMAT,
		    FIELD_PREP(SPUS_CTRL2_STMIX_FORMAT, format));

	/* SIFS paced by the UAIF: no counter (abox_cmpnt_reset_cnt_val()) */
	abox_writel(abox, ABOX_SPUS_CTRL_SIFS_CNT(n), 0);

	/* UAIF0 speaker data from SIFSn (value n + 1) */
	abox_update(abox, ABOX_ROUTE_CTRL0, ROUTE_UAIF_SPK(ABOX_UAIF_ID),
		    (n + 1) << (4 * ABOX_UAIF_ID));
}

static void abox_route_capture(struct abox_lite *abox)
{
	/* UAIF0 mic data -> NSRC0 */
	abox_update(abox, ABOX_ROUTE_CTRL1, ROUTE_NSRC(ABOX_NSRC_ID),
		    ROUTE_NSRC_UAIF(ABOX_UAIF_ID) << (5 * ABOX_NSRC_ID));
	/* NSRC0 -> SIFM0 -> WDMA0, no ASRC */
	abox_update(abox, ABOX_SPUM_CTRL0,
		    SPUM_NSRC_ASRC(ABOX_NSRC_ID) |
		    SPUM_NSRC_OUT_SIFMS(ABOX_NSRC_ID), 0);
}

/* ------------------------------------------------------------------------ */
/* CPU DAI (UAIF0) */

static int abox_dai_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct abox_lite *abox = snd_soc_dai_get_drvdata(dai);

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
	case SND_SOC_DAIFMT_DSP_A:
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_BP_FP:
	case SND_SOC_DAIFMT_BC_FC:
		break;
	default:
		return -EINVAL;
	}

	abox->fmt = fmt;
	return 0;
}

static int abox_dai_hw_params(struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params,
			      struct snd_soc_dai *dai)
{
	struct abox_lite *abox = snd_soc_dai_get_drvdata(dai);
	unsigned int width = params_physical_width(params);
	unsigned int channels = params_channels(params);
	unsigned int rate = params_rate(params);
	unsigned int fmt = abox->fmt;
	u32 format = abox_format(width, channels);
	u32 ctrl0 = 0, ctrl1 = 0;
	int ret;

	/* same mapping as abox_uaif_set_fmt() */
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) == SND_SOC_DAIFMT_DSP_A) {
		ctrl1 |= UAIF_CTRL1_WS_MODE;
		ctrl1 |= FIELD_PREP(UAIF_CTRL1_VALID_STR, width - 1);
		ctrl1 |= FIELD_PREP(UAIF_CTRL1_VALID_END, width - 1);
	}

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		ctrl1 |= UAIF_CTRL1_BCLK_POLARITY;
		break;
	case SND_SOC_DAIFMT_NB_IF:
		ctrl1 |= UAIF_CTRL1_BCLK_POLARITY | UAIF_CTRL1_WS_POLAR;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		break;
	case SND_SOC_DAIFMT_IB_IF:
		ctrl1 |= UAIF_CTRL1_WS_POLAR;
		break;
	}

	ctrl1 |= FIELD_PREP(UAIF_CTRL1_SBIT_MAX, width - 1);
	ctrl1 |= FIELD_PREP(UAIF_CTRL1_SLOT_MAX, channels - 1);
	ctrl1 |= FIELD_PREP(UAIF_CTRL1_FORMAT, format);

	/*
	 * The core turns the clock role around for the CPU side: BP_FP here is
	 * CBC_CFC (codec is the consumer) in the DAI link.
	 */
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) == SND_SOC_DAIFMT_BP_FP)
		ctrl0 |= UAIF_CTRL0_MODE_PROVIDER;	/* ABOX drives BCLK/LRCK */
	ctrl0 |= UAIF_CTRL0_DATA_MODE;

	if (ctrl0 & UAIF_CTRL0_MODE_PROVIDER) {
		ret = clk_set_rate(abox->bclk, rate * channels * width);
		if (ret)
			dev_warn(abox->dev, "bclk set_rate failed: %d\n", ret);
	}

	dev_info(abox->dev, "%s: %u Hz %u bit %u ch, bclk %lu Hz, mclk %lu Hz\n",
		 substream->stream == SNDRV_PCM_STREAM_PLAYBACK ? "P" : "C",
		 rate, width, channels, clk_get_rate(abox->bclk),
		 abox->mclk ? clk_get_rate(abox->mclk) : 0);

	abox_writel(abox, ABOX_UAIF_CTRL1(ABOX_UAIF_ID), ctrl1);
	abox_update(abox, ABOX_UAIF_CTRL0(ABOX_UAIF_ID),
		    UAIF_CTRL0_MODE_PROVIDER | UAIF_CTRL0_DATA_MODE |
		    UAIF_CTRL0_IRQ_MODE, ctrl0);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		abox_route_playback(abox, format);
	else
		abox_route_capture(abox);

	return 0;
}

static int abox_dai_hw_free(struct snd_pcm_substream *substream,
			    struct snd_soc_dai *dai)
{
	struct abox_lite *abox = snd_soc_dai_get_drvdata(dai);
	struct abox_stream *st = &abox->st[substream->stream];
	u32 val;

	hrtimer_cancel(&st->timer);
	/* wait for the DMA to really stop before the buffer goes away */
	if (readl_poll_timeout(abox->sfr + st->base + DMA_STATUS, val,
			       !(val & DMA_STATUS_PROGRESS), 100, 100000))
		dev_warn(abox->dev, "DMA %#x still running\n", st->base);

	return 0;
}

static int abox_dai_trigger(struct snd_pcm_substream *substream, int cmd,
			    struct snd_soc_dai *dai)
{
	struct abox_lite *abox = snd_soc_dai_get_drvdata(dai);
	struct abox_stream *st = &abox->st[substream->stream];
	bool playback = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;
	u32 en = playback ? UAIF_CTRL0_SPK_ENABLE : UAIF_CTRL0_MIC_ENABLE;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		/* Samsung's order: UAIF (BE) enabled before the DMA (FE) */
		abox_update(abox, ABOX_UAIF_CTRL0(ABOX_UAIF_ID), en, en);
		abox_dma_start(st);
		abox->active |= BIT(substream->stream);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		abox_dma_stop(st);
		abox_update(abox, ABOX_UAIF_CTRL0(ABOX_UAIF_ID), en, 0);
		abox->active &= ~BIT(substream->stream);
		dev_dbg(abox->dev, "UAIF0 status %#x\n",
			abox_readl(abox, ABOX_UAIF_STATUS(ABOX_UAIF_ID)));
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct snd_soc_dai_ops abox_dai_ops = {
	.set_fmt	= abox_dai_set_fmt,
	.hw_params	= abox_dai_hw_params,
	.hw_free	= abox_dai_hw_free,
	.trigger	= abox_dai_trigger,
};

static struct snd_soc_dai_driver abox_dai_drv = {
	.name = "abox-uaif0",
	.playback = {
		.stream_name	= "UAIF0 Playback",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= ABOX_RATES,
		.formats	= ABOX_FORMATS,
	},
	.capture = {
		.stream_name	= "UAIF0 Capture",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= ABOX_RATES,
		.formats	= ABOX_FORMATS,
	},
	.ops = &abox_dai_ops,
	.symmetric_rate = 1,
	.symmetric_channels = 1,
	.symmetric_sample_bits = 1,
};

/* ------------------------------------------------------------------------ */
/* PCM (component) */

static const struct snd_pcm_hardware abox_pcm_hw = {
	.info			= SNDRV_PCM_INFO_MMAP |
				  SNDRV_PCM_INFO_MMAP_VALID |
				  SNDRV_PCM_INFO_INTERLEAVED |
				  SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats		= ABOX_FORMATS,
	.rates			= ABOX_RATES,
	.rate_min		= 48000,
	.rate_max		= 48000,
	.channels_min		= 2,
	.channels_max		= 2,
	.buffer_bytes_max	= ABOX_BUFFER_BYTES_MAX,
	.period_bytes_min	= ABOX_PERIOD_BYTES_MIN,
	.period_bytes_max	= ABOX_PERIOD_BYTES_MAX,
	.periods_min		= 2,
	.periods_max		= 64,
};

/*
 * The 8 bit period counter of the DMA status register wraps at 256, keep
 * the number of periods a power of two so that the position stays right.
 */
static const unsigned int abox_periods[] = { 2, 4, 8, 16, 32, 64 };

static const struct snd_pcm_hw_constraint_list abox_periods_list = {
	.count = ARRAY_SIZE(abox_periods),
	.list = abox_periods,
};

static int abox_pcm_open(struct snd_soc_component *component,
			 struct snd_pcm_substream *substream)
{
	struct abox_lite *abox = snd_soc_component_get_drvdata(component);
	struct snd_pcm_runtime *runtime = substream->runtime;
	int ret;

	abox->st[substream->stream].substream = substream;

	snd_soc_set_runtime_hwparams(substream, &abox_pcm_hw);

	ret = snd_pcm_hw_constraint_list(runtime, 0, SNDRV_PCM_HW_PARAM_PERIODS,
					 &abox_periods_list);
	if (ret < 0)
		return ret;

	/* DMA addresses and sizes are in 16 byte units */
	ret = snd_pcm_hw_constraint_step(runtime, 0,
					 SNDRV_PCM_HW_PARAM_PERIOD_BYTES, 16);
	if (ret < 0)
		return ret;

	return snd_pcm_hw_constraint_step(runtime, 0,
					  SNDRV_PCM_HW_PARAM_BUFFER_BYTES, 16);
}

static int abox_pcm_close(struct snd_soc_component *component,
			  struct snd_pcm_substream *substream)
{
	struct abox_lite *abox = snd_soc_component_get_drvdata(component);
	struct abox_stream *st = &abox->st[substream->stream];

	hrtimer_cancel(&st->timer);
	st->substream = NULL;

	return 0;
}

static int abox_pcm_prepare(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	struct abox_lite *abox = snd_soc_component_get_drvdata(component);
	struct abox_stream *st = &abox->st[substream->stream];

	if (st->running)
		return 0;

	abox_dma_setup(st, substream->runtime);
	return 0;
}

static snd_pcm_uframes_t abox_pcm_pointer(struct snd_soc_component *component,
					  struct snd_pcm_substream *substream)
{
	struct abox_lite *abox = snd_soc_component_get_drvdata(component);
	struct abox_stream *st = &abox->st[substream->stream];

	if (!st->buffer_bytes)
		return 0;

	return bytes_to_frames(substream->runtime, abox_dma_pos(st));
}

static int abox_pcm_new(struct snd_soc_component *component,
			      struct snd_soc_pcm_runtime *rtd)
{
	struct abox_lite *abox = snd_soc_component_get_drvdata(component);

	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV, abox->dev,
				       ABOX_BUFFER_BYTES_MAX,
				       ABOX_BUFFER_BYTES_MAX);
	return 0;
}

static const struct snd_soc_component_driver abox_component = {
	.name		= "exynos5515-abox",
	.open		= abox_pcm_open,
	.close		= abox_pcm_close,
	.prepare	= abox_pcm_prepare,
	.pointer	= abox_pcm_pointer,
	.pcm_new	= abox_pcm_new,
};

/* ------------------------------------------------------------------------ */

static const struct debugfs_reg32 abox_debug_regs[] = {
	{ "VERSION", ABOX_VERSION },
	{ "SYSPOWER_CTRL", ABOX_SYSPOWER_CTRL },
	{ "SYSPOWER_STATUS", ABOX_SYSPOWER_STATUS },
	{ "QCHANNEL_DISABLE", ABOX_QCHANNEL_DISABLE },
	{ "ROUTE_CTRL0", ABOX_ROUTE_CTRL0 },
	{ "ROUTE_CTRL1", ABOX_ROUTE_CTRL1 },
	{ "ROUTE_CTRL2", ABOX_ROUTE_CTRL2 },
	{ "SPUS_CTRL_FC0", ABOX_SPUS_CTRL_FC0 },
	{ "SPUS_CTRL1", ABOX_SPUS_CTRL1 },
	{ "SPUS_CTRL2", ABOX_SPUS_CTRL2 },
	{ "SPUS_SBANK_RDMA0", ABOX_SPUS_SBANK_RDMA(0) },
	{ "SPUS_SIFS_CNT0", ABOX_SPUS_CTRL_SIFS_CNT(0) },
	{ "SPUS_SIFS_CNT1", ABOX_SPUS_CTRL_SIFS_CNT(1) },
	{ "SPUM_CTRL0", ABOX_SPUM_CTRL0 },
	{ "SPUM_SBANK_NSRC0", ABOX_SPUM_SBANK_NSRC(0) },
	{ "UAIF0_CTRL0", ABOX_UAIF_CTRL0(0) },
	{ "UAIF0_CTRL1", ABOX_UAIF_CTRL1(0) },
	{ "UAIF0_STATUS", ABOX_UAIF_STATUS(0) },
	{ "RDMA0_CTRL", ABOX_RDMA_BASE(0) + DMA_CTRL },
	{ "RDMA0_BUF_STR", ABOX_RDMA_BASE(0) + DMA_BUF_STR },
	{ "RDMA0_BUF_END", ABOX_RDMA_BASE(0) + DMA_BUF_END },
	{ "RDMA0_BUF_OFFSET", ABOX_RDMA_BASE(0) + DMA_BUF_OFFSET },
	{ "RDMA0_STR_POINT", ABOX_RDMA_BASE(0) + DMA_STR_POINT },
	{ "RDMA0_VOL_FACTOR", ABOX_RDMA_BASE(0) + DMA_VOL_FACTOR },
	{ "RDMA0_BIT_CTRL", ABOX_RDMA_BASE(0) + DMA_BIT_CTRL },
	{ "RDMA0_STATUS", ABOX_RDMA_BASE(0) + DMA_STATUS },
	{ "WDMA0_CTRL", ABOX_WDMA_BASE(0) + DMA_CTRL },
	{ "WDMA0_BUF_STR", ABOX_WDMA_BASE(0) + DMA_BUF_STR },
	{ "WDMA0_BUF_END", ABOX_WDMA_BASE(0) + DMA_BUF_END },
	{ "WDMA0_BUF_OFFSET", ABOX_WDMA_BASE(0) + DMA_BUF_OFFSET },
	{ "WDMA0_STR_POINT", ABOX_WDMA_BASE(0) + DMA_STR_POINT },
	{ "WDMA0_VOL_FACTOR", ABOX_WDMA_BASE(0) + DMA_VOL_FACTOR },
	{ "WDMA0_BIT_CTRL", ABOX_WDMA_BASE(0) + DMA_BIT_CTRL },
	{ "WDMA0_STATUS", ABOX_WDMA_BASE(0) + DMA_STATUS },
};

/* the version first: if the block refuses access, the log ends there */
static void abox_dump(struct abox_lite *abox)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(abox_debug_regs); i++) {
		if (!i)
			dev_info(abox->dev, "reading the first ABOX register\n");
		dev_info(abox->dev, "%-16s %04lx: %08x\n", abox_debug_regs[i].name,
			 abox_debug_regs[i].offset,
			 abox_readl(abox, abox_debug_regs[i].offset));
	}
}

static void abox_debugfs_init(struct abox_lite *abox)
{
	abox->regset.regs = abox_debug_regs;
	abox->regset.nregs = ARRAY_SIZE(abox_debug_regs);
	abox->regset.base = abox->sfr;
	abox->debugfs = debugfs_create_dir(dev_name(abox->dev), NULL);
	debugfs_create_regset32("regs", 0400, abox->debugfs, &abox->regset);
}

static int abox_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct abox_lite *abox;
	void __iomem *sysmmu = NULL;
	struct resource *res;
	int ret, i;

	abox = devm_kzalloc(dev, sizeof(*abox), GFP_KERNEL);
	if (!abox)
		return -ENOMEM;

	abox->dev = dev;
	spin_lock_init(&abox->lock);
	platform_set_drvdata(pdev, abox);

	abox->sfr = devm_platform_ioremap_resource_byname(pdev, "sfr");
	if (IS_ERR(abox->sfr))
		return PTR_ERR(abox->sfr);

	/*
	 * Word in the APM SRAM where the APM firmware reports the AUD power
	 * state. Shared with the ACPM driver, so do not request the region.
	 */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "aud-status");
	if (res) {
		abox->aud_status = devm_ioremap(dev, res->start,
						resource_size(res));
		if (!abox->aud_status)
			return -ENOMEM;
	}

	/* optional, only read for diagnostics */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sysmmu");
	if (res)
		sysmmu = devm_ioremap(dev, res->start, resource_size(res));

	abox->pmu = syscon_regmap_lookup_by_phandle(dev->of_node,
						    "samsung,pmu-syscon");
	if (IS_ERR(abox->pmu))
		return dev_err_probe(dev, PTR_ERR(abox->pmu), "no PMU syscon\n");

	for (i = 0; i < ARRAY_SIZE(abox->clks); i++)
		abox->clks[i].id = abox_gate_clks[i];
	ret = devm_clk_bulk_get_optional(dev, ARRAY_SIZE(abox->clks),
					 abox->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	abox->bclk = devm_clk_get(dev, "bclk");
	if (IS_ERR(abox->bclk))
		return dev_err_probe(dev, PTR_ERR(abox->bclk),
				     "failed to get bclk\n");

	abox->mclk = devm_clk_get_optional(dev, "mclk");
	if (IS_ERR(abox->mclk))
		return dev_err_probe(dev, PTR_ERR(abox->mclk),
				     "failed to get mclk\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "no 32 bit DMA\n");

	ret = abox_power_on(abox);
	if (ret)
		return ret;

	if (check) {
		abox_dump(abox);
		abox_check_sysmmu(abox, sysmmu);
		dev_info(dev, "check=1: no register written, not binding\n");
		return -ENODEV;
	}

	abox_setup_clocks(abox);
	abox_hw_init(abox);
	abox_check_sysmmu(abox, sysmmu);

	for (i = 0; i < ARRAY_SIZE(abox->st); i++) {
		struct abox_stream *st = &abox->st[i];

		st->abox = abox;
		st->base = i == SNDRV_PCM_STREAM_PLAYBACK ?
			   ABOX_RDMA_BASE(ABOX_RDMA_ID) :
			   ABOX_WDMA_BASE(ABOX_WDMA_ID);
		hrtimer_setup(&st->timer, abox_timer_fn, CLOCK_MONOTONIC,
			      HRTIMER_MODE_REL);
	}

	abox->fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
		    SND_SOC_DAIFMT_BP_FP;

	abox_debugfs_init(abox);

	ret = devm_snd_soc_register_component(dev, &abox_component,
					      &abox_dai_drv, 1);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register component\n");

	dev_info(dev, "ABOX ready (firmware-less, playback via SIFS%u)\n",
		 min(sifs, 3U));
	return 0;
}

static void abox_remove(struct platform_device *pdev)
{
	struct abox_lite *abox = platform_get_drvdata(pdev);

	debugfs_remove_recursive(abox->debugfs);
	abox_update(abox, ABOX_QCHANNEL_DISABLE,
		    QCHANNEL_BCLK_UAIF(ABOX_UAIF_ID), 0);
	abox_update(abox, ABOX_SYSPOWER_CTRL, SYSPOWER_ON, 0);
	clk_bulk_disable_unprepare(ARRAY_SIZE(abox->clks), abox->clks);
}

static const struct of_device_id abox_of_match[] = {
	{ .compatible = "samsung,exynos5515-abox" },
	{ }
};
MODULE_DEVICE_TABLE(of, abox_of_match);

static struct platform_driver abox_driver = {
	.probe = abox_probe,
	.remove = abox_remove,
	.driver = {
		.name = "exynos5515-abox",
		.of_match_table = abox_of_match,
		/* bind/unbind would leave the hardware in an unknown state */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(abox_driver);

MODULE_DESCRIPTION("Samsung Exynos5515 ABOX audio subsystem (firmware-less)");
MODULE_AUTHOR("Vicy-DE <maier_victor@web.de>");
MODULE_LICENSE("GPL");
