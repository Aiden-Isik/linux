// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos5515 MIPI DSI master (DSIM): DSI host and DRM bridge.
 *
 * The link is programmed by Samsung's DSIM CAL (cal/dsim_reg.c). Command
 * transfer and the enable/disable sequences follow Samsung's fbdev driver
 * (drivers/video/fbdev/exynos/dpu30/dsim_drv.c in the 5.15 vendor kernel):
 * commands go through the packet header/payload FIFOs in HS mode, with the
 * "packet go" gate held while a packet is queued.
 *
 * Copyright (c) 2017-2021 Samsung Electronics Co., Ltd.
 * Copyright (c) 2026 Vicy-DE <maier_victor@web.de>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>
#include <drm/drm_print.h>

#include "e5515_drv.h"

#define DSIM_ID			0

/*
 * Link defaults, used when the bootloader did not leave the link running
 * and the device tree does not say otherwise: the values of the panel node
 * s6e36w5x01_watch_fe_small in the stock lucky7 device tree. When the link
 * is up at probe the bootloader's PLL/lane setup is read back and used
 * instead (see e5515_dsim_readback()).
 */
#define DSIM_DEF_HS_CLK		384		/* Mbps per lane */
#define DSIM_DEF_ESC_CLK	12		/* MHz */
#define DSIM_DEF_PMS_P		0x02
#define DSIM_DEF_PMS_M		0xec
#define DSIM_DEF_PMS_S		0x4
#define DSIM_DEF_PMS_K		0x4ec5
#define DSIM_DEF_LP_REF		1355		/* cmd mode underrun detect */
#define DSIM_OSC_MHZ		26		/* DPHY PLL reference (OSCCLK) */

/* PMU: MIPI_PHY_CONTROL, bit 0 = isolation bypass (phy-exynos-mipi-dsim.c) */
#define PMU_MIPI_PHY_ISO_OFFSET	0x714

/* PMU: DPU_STATUS, bit 0 = display block powered (stock pd-disp, 0x12861d00) */
#define PMU_DPU_STATUS		0x1d04

#define DSIM_CMD_TIMEOUT_US	50000

struct dsim_device e5515_dsim_cal = {
	.id = DSIM_ID,
	/* never DSIM_STATE_INIT: the bootloader handover is done here */
	.state = DSIM_STATE_OFF,
};

static inline struct e5515_dsim *bridge_to_dsim(struct drm_bridge *b)
{
	return container_of(b, struct e5515_dsim, bridge);
}

static inline struct e5515_dsim *host_to_dsim(struct mipi_dsi_host *h)
{
	return container_of(h, struct e5515_dsim, host);
}

/*
 * The DPU bus clock also feeds the bootloader's picture (simple-framebuffer)
 * and every register access of DECON, DPP and DSIM. It is taken once, before
 * the first access, and deliberately never given back: neither a failed probe
 * nor an unbind may stop it under a running display.
 */
int e5515_hold_bus_clock(struct device *dev)
{
	static DEFINE_MUTEX(lock);
	static struct clk *held;
	struct clk *clk;
	int ret;

	guard(mutex)(&lock);

	if (held)
		return 0;

	clk = clk_get(dev, "aclk");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no aclk\n");

	ret = clk_prepare_enable(clk);
	if (ret) {
		clk_put(clk);
		return dev_err_probe(dev, ret, "failed to enable aclk\n");
	}

	held = clk;
	dev_info(dev, "aclk %lu Hz\n", clk_get_rate(clk));

	return 0;
}

bool e5515_dsim_link_is_up(struct drm_bridge *bridge)
{
	return bridge_to_dsim(bridge)->on;
}

static u32 e5515_dsim_lane_mask(u32 data_lanes)
{
	u32 lanes = DSIM_LANE_CLOCK;
	u32 i;

	for (i = 1; i <= data_lanes; i++)
		lanes |= 1 << i;

	return lanes;
}

static void e5515_dsim_phy_power(struct e5515_dsim *dsim, bool on)
{
	int ret;

	ret = regmap_update_bits(dsim->pmu, dsim->phy_iso_offset, BIT(0),
				 on ? BIT(0) : 0);
	if (ret)
		dev_err(dsim->dev, "failed to %s DPHY isolation: %d\n",
			on ? "release" : "enable", ret);
}

/*
 * Log (and use) what the bootloader programmed: the PLL PMSK values, the
 * lane count and the command mode underrun reference.
 */
static void e5515_dsim_readback(struct e5515_dsim *dsim)
{
	struct exynos_panel_info *lcd = &dsim->lcd;
	u32 pll0 = dsim_phy_read(DSIM_ID, DSIM_PHY_PLL_CON0);
	u32 pll1 = dsim_phy_read(DSIM_ID, DSIM_PHY_PLL_CON1);
	u32 pll2 = dsim_phy_read(DSIM_ID, DSIM_PHY_PLL_CON2);
	u32 cfg = dsim_read(DSIM_ID, DSIM_CONFIG);
	u32 clk = dsim_read(DSIM_ID, DSIM_CLK_CTRL);
	u32 lp_ref = dsim_read(DSIM_ID, DSIM_UNDERRUN_CTRL) & 0xffff;
	u32 p = pll0 & 0x3f, s = (pll0 >> 8) & 0x7;
	u32 k = pll1 & 0xffff, m = pll2 & 0x3ff;
	u32 lanes = ((cfg & DSIM_CONFIG_NUM_OF_DATA_LANE_MASK) >> 5) + 1;
	u32 esc_div = clk & DSIM_CLK_CTRL_ESC_PRESCALER_MASK;
	u32 hs = 0, esc = 0;

	/* bit rate = 2 * Fin * (M + K / 65536) / (P * 2^S), DDR */
	if (p)
		hs = div_u64(2ULL * DSIM_OSC_MHZ * ((u64)m * 65536 + (s16)k),
			     (u64)p << s) >> 16;
	if (esc_div)
		esc = hs / 16 / esc_div;

	dev_info(dsim->dev,
		 "bootloader link: PMSK %u %u %u 0x%04x (~%u Mbps), %u lane(s), esc div %u (~%u MHz), cmd underrun lp ref %u, config 0x%08x\n",
		 p, m, s, k, hs, lanes, esc_div, esc, lp_ref, cfg);

	if (p && m && hs >= 80 && hs <= 1500) {
		lcd->dphy_pms.p = p;
		lcd->dphy_pms.m = m;
		lcd->dphy_pms.s = s;
		lcd->dphy_pms.k = k;
		lcd->hs_clk = hs;
	}
	if (esc >= 7 && esc <= 20)
		lcd->esc_clk = esc;
	if (lp_ref)
		lcd->display_mode[0].cmd_lp_ref = lp_ref;
	if (lanes <= MAX_DSIM_DATALANE_CNT)
		lcd->data_lane = lanes;
}

static void e5515_dsim_parse_dt(struct e5515_dsim *dsim)
{
	struct device_node *np = dsim->dev->of_node;
	struct exynos_panel_info *lcd = &dsim->lcd;
	u32 pmsk[4];

	lcd->mode = DECON_MIPI_COMMAND_MODE;
	lcd->ddi_type = TYPE_OF_SM_DDI;
	lcd->hs_clk = DSIM_DEF_HS_CLK;
	lcd->esc_clk = DSIM_DEF_ESC_CLK;
	lcd->dphy_pms.p = DSIM_DEF_PMS_P;
	lcd->dphy_pms.m = DSIM_DEF_PMS_M;
	lcd->dphy_pms.s = DSIM_DEF_PMS_S;
	lcd->dphy_pms.k = DSIM_DEF_PMS_K;
	lcd->display_mode[0].cmd_lp_ref = DSIM_DEF_LP_REF;
	lcd->cur_mode_idx = 0;
	lcd->data_lane = 1;
	lcd->fps = 60;
	lcd->bpc = 8;

	of_property_read_u32(np, "samsung,hs-clock-mbps", &lcd->hs_clk);
	of_property_read_u32(np, "samsung,esc-clock-mhz", &lcd->esc_clk);
	of_property_read_u32(np, "samsung,cmd-underrun-lp-ref",
			     &lcd->display_mode[0].cmd_lp_ref);
	if (!of_property_read_u32_array(np, "samsung,pll-pmsk", pmsk, 4)) {
		lcd->dphy_pms.p = pmsk[0];
		lcd->dphy_pms.m = pmsk[1];
		lcd->dphy_pms.s = pmsk[2];
		lcd->dphy_pms.k = pmsk[3];
	}
}

/* ---------------------------------------------------------------------- */
/* command transfer                                                         */

static int e5515_dsim_wait_fifo_empty(struct e5515_dsim *dsim)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(e5515_cal_regs.dsim + DSIM_FIFOCTRL, val,
				 (val & DSIM_FIFOCTRL_EMPTY_PH_SFR) &&
				 (val & DSIM_FIFOCTRL_EMPTY_PL_SFR),
				 10, DSIM_CMD_TIMEOUT_US);
	if (!ret)
		dsim->pl_cnt = 0;
	else
		dev_err(dsim->dev, "command FIFO not empty (FIFOCTRL 0x%08x)\n",
			val);

	return ret;
}

/* vendor dsim_check_ph_threshold() + dsim_check_linecount() */
static int e5515_dsim_wait_ph_room(struct e5515_dsim *dsim)
{
	u32 val;

	if (dsim_reg_is_writable_ph_fifo_state(DSIM_ID, 1))
		return 0;

	return readl_poll_timeout(e5515_cal_regs.dsim + DSIM_FIFOCTRL, val,
				  val & DSIM_FIFOCTRL_EMPTY_PH_SFR,
				  10, DSIM_CMD_TIMEOUT_US);
}

static int e5515_dsim_write_packet(struct e5515_dsim *dsim,
				   const struct mipi_dsi_packet *pkt, bool bta)
{
	size_t i, len = pkt->payload_length;
	int ret;

	ret = e5515_dsim_wait_ph_room(dsim);
	if (ret) {
		dev_err(dsim->dev, "no room in the header FIFO\n");
		return ret;
	}

	if (len) {
		if (len > DSIM_PL_FIFO_THRESHOLD)
			return -EINVAL;
		if (DSIM_PL_FIFO_THRESHOLD - dsim->pl_cnt <= ALIGN(len, 4)) {
			ret = e5515_dsim_wait_fifo_empty(dsim);
			if (ret)
				return ret;
		}
	}

	/* hold the packet until header and payload are both queued */
	dsim_reg_enable_packetgo(DSIM_ID, true);

	for (i = 0; i < len; i += 4) {
		u32 word = 0;
		size_t j;

		for (j = 0; j < 4 && i + j < len; j++)
			word |= (u32)pkt->payload[i + j] << (8 * j);
		dsim_reg_wr_tx_payload(DSIM_ID, word);
	}
	dsim->pl_cnt += ALIGN(len, 4);

	dsim_reg_wr_tx_header(DSIM_ID, pkt->header[0], pkt->header[1],
			      pkt->header[2], bta);

	dsim_reg_enable_packetgo(DSIM_ID, false);

	return e5515_dsim_wait_fifo_empty(dsim);
}

/* vendor dsim_read_data(), RX parsing */
static ssize_t e5515_dsim_read_rx(struct e5515_dsim *dsim,
				  const struct mipi_dsi_msg *msg)
{
	u8 *buf = msg->rx_buf;
	size_t rx_size = 0, i, j;
	u32 rx_fifo, depth = DSIM_RX_FIFO_MAX_DEPTH;
	u32 val;
	int ret;

	ret = readl_poll_timeout(e5515_cal_regs.dsim + DSIM_INTSRC, val,
				 val & DSIM_INTSRC_RX_DATA_DONE, 100, 100000);
	if (ret) {
		dev_err(dsim->dev, "read timeout (datalane status %d)\n",
			dsim_reg_get_datalane_status(DSIM_ID));
		return -ETIMEDOUT;
	}

	do {
		rx_fifo = dsim_reg_get_rx_fifo(DSIM_ID);

		switch (rx_fifo & 0xff) {
		case MIPI_DSI_RX_ACKNOWLEDGE_AND_ERROR_REPORT:
			if (dsim_reg_rx_err_handler(DSIM_ID, rx_fifo) < 0)
				return -EIO;
			break;
		case MIPI_DSI_RX_END_OF_TRANSMISSION:
			break;
		case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_1BYTE:
		case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_1BYTE:
			if (msg->rx_len >= 1)
				buf[0] = (rx_fifo >> 8) & 0xff;
			rx_size = 1;
			break;
		case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_2BYTE:
		case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_2BYTE:
			for (i = 0; i < 2 && i < msg->rx_len; i++)
				buf[i] = (rx_fifo >> (8 + i * 8)) & 0xff;
			rx_size = 2;
			break;
		case MIPI_DSI_RX_DCS_LONG_READ_RESPONSE:
		case MIPI_DSI_RX_GENERIC_LONG_READ_RESPONSE:
			rx_size = (rx_fifo & 0x00ffff00) >> 8;
			for (i = 0; i < rx_size; i += 4) {
				rx_fifo = dsim_reg_get_rx_fifo(DSIM_ID);
				for (j = 0; j < 4 && i + j < rx_size; j++)
					if (i + j < msg->rx_len)
						buf[i + j] = (rx_fifo >> (j * 8)) & 0xff;
			}
			break;
		default:
			dev_err(dsim->dev, "invalid RX packet 0x%08x\n", rx_fifo);
			return -EIO;
		}
	} while (!dsim_reg_rx_fifo_is_empty(DSIM_ID) && --depth);

	return min(rx_size, msg->rx_len);
}

static ssize_t e5515_dsim_host_transfer(struct mipi_dsi_host *host,
					const struct mipi_dsi_msg *msg)
{
	struct e5515_dsim *dsim = host_to_dsim(host);
	struct mipi_dsi_packet pkt;
	bool read = msg->rx_len && msg->rx_buf;
	ssize_t ret;

	ret = mipi_dsi_create_packet(&pkt, msg);
	if (ret)
		return ret;

	mutex_lock(&dsim->lock);

	if (!dsim->on) {
		ret = -ENODEV;
		goto out;
	}

	if (read) {
		struct mipi_dsi_packet mrps = {
			.size = 4,
			.header = {
				MIPI_DSI_SET_MAXIMUM_RETURN_PACKET_SIZE |
					(msg->channel << 6),
				msg->rx_len & 0xff, (msg->rx_len >> 8) & 0xff,
			},
		};

		ret = e5515_dsim_write_packet(dsim, &mrps, false);
		if (ret)
			goto out;

		dsim_reg_clear_int(DSIM_ID, DSIM_INTSRC_RX_DATA_DONE);
	}

	ret = e5515_dsim_write_packet(dsim, &pkt, read);
	if (ret)
		goto out;

	if (read)
		ret = e5515_dsim_read_rx(dsim, msg);
	else
		ret = msg->tx_len;

out:
	mutex_unlock(&dsim->lock);
	return ret;
}

static int e5515_dsim_host_attach(struct mipi_dsi_host *host,
				  struct mipi_dsi_device *device)
{
	struct e5515_dsim *dsim = host_to_dsim(host);
	struct drm_bridge *next;
	struct drm_panel *panel;

	panel = of_drm_find_panel(device->dev.of_node);
	if (IS_ERR(panel))
		return PTR_ERR(panel);

	next = devm_drm_panel_bridge_add_typed(dsim->dev, panel,
					       DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(next))
		return PTR_ERR(next);

	dsim->device = device;
	dsim->bridge.next_bridge = drm_bridge_get(next);

	dev_info(dsim->dev, "attached %s (lanes %u, format %d, flags 0x%lx)\n",
		 device->name, device->lanes, device->format,
		 device->mode_flags);

	drm_bridge_add(&dsim->bridge);

	return 0;
}

static int e5515_dsim_host_detach(struct mipi_dsi_host *host,
				  struct mipi_dsi_device *device)
{
	struct e5515_dsim *dsim = host_to_dsim(host);

	drm_bridge_remove(&dsim->bridge);
	drm_bridge_clear_and_put(&dsim->bridge.next_bridge);
	dsim->device = NULL;

	return 0;
}

static const struct mipi_dsi_host_ops e5515_dsim_host_ops = {
	.attach = e5515_dsim_host_attach,
	.detach = e5515_dsim_host_detach,
	.transfer = e5515_dsim_host_transfer,
};

/* ---------------------------------------------------------------------- */
/* link power                                                               */

static void e5515_dsim_set_mode(struct e5515_dsim *dsim,
				const struct drm_display_mode *mode)
{
	struct exynos_panel_info *lcd = &dsim->lcd;

	lcd->xres = mode->hdisplay;
	lcd->yres = mode->vdisplay;
	lcd->hfp = mode->hsync_start - mode->hdisplay;
	lcd->hsa = mode->hsync_end - mode->hsync_start;
	lcd->hbp = mode->htotal - mode->hsync_end;
	lcd->vfp = mode->vsync_start - mode->vdisplay;
	lcd->vsa = mode->vsync_end - mode->vsync_start;
	lcd->vbp = mode->vtotal - mode->vsync_end;
	lcd->fps = drm_mode_vrefresh(mode) ?: 60;

	if (dsim->device) {
		lcd->data_lane = dsim->device->lanes;
		lcd->mode = (dsim->device->mode_flags & MIPI_DSI_MODE_VIDEO) ?
			    DECON_VIDEO_MODE : DECON_MIPI_COMMAND_MODE;
	}
}

static void e5515_dsim_enable(struct e5515_dsim *dsim)
{
	struct exynos_panel_info *lcd = &dsim->lcd;

	mutex_lock(&dsim->lock);

	if (dsim->on) {
		/* first enable after boot: the bootloader's link is kept */
		dev_info(dsim->dev, "link already up, keeping it\n");
		goto out;
	}

	dsim->lanes = e5515_dsim_lane_mask(lcd->data_lane);
	dsim->clks.hs_clk = lcd->hs_clk;
	dsim->clks.esc_clk = lcd->esc_clk;

	dev_info(dsim->dev, "init: %ux%u@%u, %u lane(s), %u Mbps, PMSK %u %u %u 0x%x, esc %u MHz\n",
		 lcd->xres, lcd->yres, lcd->fps, lcd->data_lane, lcd->hs_clk,
		 lcd->dphy_pms.p, lcd->dphy_pms.m, lcd->dphy_pms.s,
		 lcd->dphy_pms.k, lcd->esc_clk);

	/* vendor _dsim_enable(): PHY isolation off, link init, HS clock */
	e5515_dsim_phy_power(dsim, true);
	dsim_reg_init(DSIM_ID, lcd, &dsim->clks, false);
	dsim_reg_start(DSIM_ID);
	dsim->pl_cnt = 0;
	dsim->on = true;

out:
	mutex_unlock(&dsim->lock);
}

static void e5515_dsim_disable(struct e5515_dsim *dsim)
{
	mutex_lock(&dsim->lock);

	if (!dsim->on)
		goto out;

	/* vendor _dsim_disable() */
	if (dsim_reg_stop(DSIM_ID, dsim->lanes) < 0) {
		struct dsim_regs regs;

		dsim_to_regs_param(&e5515_dsim_cal, &regs);
		__dsim_dump(DSIM_ID, &regs);
	}
	e5515_dsim_phy_power(dsim, false);

	dsim->on = false;
	dsim->boot_on = false;

out:
	mutex_unlock(&dsim->lock);
}

/* ---------------------------------------------------------------------- */
/* bridge                                                                   */

static int e5515_dsim_bridge_attach(struct drm_bridge *bridge,
				    struct drm_encoder *encoder,
				    enum drm_bridge_attach_flags flags)
{
	return drm_bridge_attach(encoder, bridge->next_bridge, bridge, flags);
}

static void e5515_dsim_atomic_pre_enable(struct drm_bridge *bridge,
					 struct drm_atomic_commit *state)
{
	struct e5515_dsim *dsim = bridge_to_dsim(bridge);
	const struct drm_crtc_state *crtc_state;
	struct drm_connector_state *conn_state;
	struct drm_connector *connector;

	connector = drm_atomic_get_new_connector_for_encoder(state,
							     bridge->encoder);
	if (connector) {
		conn_state = drm_atomic_get_new_connector_state(state,
								connector);
		crtc_state = drm_atomic_get_new_crtc_state(state,
							   conn_state->crtc);
		drm_mode_copy(&dsim->mode, &crtc_state->adjusted_mode);
		e5515_dsim_set_mode(dsim, &dsim->mode);
	}

	e5515_dsim_enable(dsim);
}

static void e5515_dsim_atomic_post_disable(struct drm_bridge *bridge,
					   struct drm_atomic_commit *state)
{
	e5515_dsim_disable(bridge_to_dsim(bridge));
}

static const struct drm_bridge_funcs e5515_dsim_bridge_funcs = {
	.atomic_duplicate_state	= drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_bridge_destroy_state,
	.atomic_reset		= drm_atomic_helper_bridge_reset,
	.attach			= e5515_dsim_bridge_attach,
	.atomic_pre_enable	= e5515_dsim_atomic_pre_enable,
	.atomic_post_disable	= e5515_dsim_atomic_post_disable,
};

/* ---------------------------------------------------------------------- */
/* platform driver                                                          */

static int e5515_dsim_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct e5515_dsim *dsim;
	void __iomem *base;
	u32 pd = 0;
	int ret;

	dsim = devm_drm_bridge_alloc(dev, struct e5515_dsim, bridge,
				     &e5515_dsim_bridge_funcs);
	if (IS_ERR(dsim))
		return PTR_ERR(dsim);

	dsim->dev = dev;
	mutex_init(&dsim->lock);
	platform_set_drvdata(pdev, dsim);

	base = devm_platform_ioremap_resource_byname(pdev, "dsim");
	if (IS_ERR(base))
		return PTR_ERR(base);
	e5515_cal_regs.dsim = base;

	base = devm_platform_ioremap_resource_byname(pdev, "dphy");
	if (IS_ERR(base))
		return PTR_ERR(base);
	e5515_cal_regs.dphy = base;

	base = devm_platform_ioremap_resource_byname(pdev, "sysreg");
	if (IS_ERR(base))
		return PTR_ERR(base);
	e5515_cal_regs.disp_ss = base;
	e5515_dsim_cal.res.ss_regs = base;

	dsim->pmu = syscon_regmap_lookup_by_phandle(np, "samsung,pmu-syscon");
	if (IS_ERR(dsim->pmu))
		return dev_err_probe(dev, PTR_ERR(dsim->pmu), "no PMU syscon\n");
	dsim->phy_iso_offset = PMU_MIPI_PHY_ISO_OFFSET;
	of_property_read_u32(np, "samsung,phy-isolation-offset",
			     &dsim->phy_iso_offset);

	e5515_dsim_parse_dt(dsim);

	/* a register access without power or clock would hang the bus */
	ret = regmap_read(dsim->pmu, PMU_DPU_STATUS, &pd);
	if (ret || !(pd & BIT(0)))
		return dev_err_probe(dev, ret ?: -ENODEV,
				     "display block is not powered (0x%08x)\n", pd);

	ret = e5515_hold_bus_clock(dev);
	if (ret)
		return ret;

	dev_info(dev, "DSIM version 0x%08x, CLK_CTRL 0x%08x, PLL_STAT0 0x%08x\n",
		 dsim_read(DSIM_ID, DSIM_VERSION),
		 dsim_read(DSIM_ID, DSIM_CLK_CTRL),
		 dsim_phy_read(DSIM_ID, DSIM_PHY_PLL_STAT0));

	/* link left running by the bootloader (word clock selected) */
	if (dsim_read(DSIM_ID, DSIM_CLK_CTRL) & DSIM_CLK_CTRL_CLOCK_SEL) {
		e5515_dsim_readback(dsim);
		dsim->lanes = e5515_dsim_lane_mask(dsim->lcd.data_lane);
		dsim->clks.hs_clk = dsim->lcd.hs_clk;
		dsim->clks.esc_clk = dsim->lcd.esc_clk;
		dsim->boot_on = true;
		dsim->on = true;
	}

	dsim->bridge.of_node = np;
	dsim->bridge.type = DRM_MODE_CONNECTOR_DSI;

	dsim->host.dev = dev;
	dsim->host.ops = &e5515_dsim_host_ops;
	ret = mipi_dsi_host_register(&dsim->host);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register DSI host\n");

	return 0;
}

static void e5515_dsim_remove(struct platform_device *pdev)
{
	struct e5515_dsim *dsim = platform_get_drvdata(pdev);

	mipi_dsi_host_unregister(&dsim->host);
}

static const struct of_device_id e5515_dsim_of_match[] = {
	{ .compatible = "samsung,exynos5515-dsim" },
	{ }
};
MODULE_DEVICE_TABLE(of, e5515_dsim_of_match);

struct platform_driver e5515_dsim_driver = {
	.probe = e5515_dsim_probe,
	.remove = e5515_dsim_remove,
	.driver = {
		.name = "exynos5515-dsim",
		.of_match_table = e5515_dsim_of_match,
	},
};
