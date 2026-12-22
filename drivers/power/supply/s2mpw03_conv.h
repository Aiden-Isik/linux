/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Samsung S2MPW03: register <-> unit conversions of the charger and the fuel
 * gauge, with the formulas of Samsung's 5.15 vendor drivers. Free of kernel
 * services so that a host program can test them.
 *
 * Copyright (C) 2015-2022 Samsung Electronics
 */

#ifndef __S2MPW03_CONV_H
#define __S2MPW03_CONV_H

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/types.h>

/* --- charger --- */

#define S2MPW03_CTRL2_CV_SEL		GENMASK(5, 0)
#define S2MPW03_CTRL3_ADD_ON		BIT(1)
#define S2MPW03_CTRL4_T_ADD		GENMASK(3, 1)
#define S2MPW03_CTRL5_EOC_I_SEL		GENMASK(7, 4)
#define S2MPW03_CTRL8_CC_SEL		GENMASK(6, 4)

/* float voltage: 4.05 V + n * 12.5 mV */
#define S2MPW03_CV_MIN_UV		4050000
#define S2MPW03_CV_STEP_UV		12500

/* fast charge: base current plus "additional" (n + 1) / 8 of it, in mA */
static const int s2mpw03_cc_base_ma[8] = { 35, 75, 150, 175, 200, 250, 300, 350 };
#define S2MPW03_CC_MIN_UA		35000

/* top-off current, in mA; higher selectors: 60 mA */
static const int s2mpw03_eoc_ma[12] = { 10, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60 };

struct s2mpw03_cc_sel {
	int base;	/* CTRL8 CC_SEL */
	int add;	/* 0: off, else CTRL4 T_ADD + 1 */
};

static inline int s2mpw03_cv_uv(u8 ctrl2)
{
	return S2MPW03_CV_MIN_UV + (ctrl2 & S2MPW03_CTRL2_CV_SEL) * S2MPW03_CV_STEP_UV;
}

/* highest selector that does not exceed uv */
static inline unsigned int s2mpw03_cv_sel(u32 uv)
{
	if (uv <= S2MPW03_CV_MIN_UV)
		return 0;
	uv = (uv - S2MPW03_CV_MIN_UV) / S2MPW03_CV_STEP_UV;
	return uv > S2MPW03_CTRL2_CV_SEL ? S2MPW03_CTRL2_CV_SEL : uv;
}

static inline int s2mpw03_cc_sel_ma(int base, int add)
{
	return s2mpw03_cc_base_ma[base] + s2mpw03_cc_base_ma[base] * 1000 * add / 8000;
}

static inline int s2mpw03_cc_ua(u8 ctrl3, u8 ctrl4, u8 ctrl8)
{
	int add = 0;

	if (ctrl3 & S2MPW03_CTRL3_ADD_ON)
		add = FIELD_GET(S2MPW03_CTRL4_T_ADD, ctrl4) + 1;
	return s2mpw03_cc_sel_ma(FIELD_GET(S2MPW03_CTRL8_CC_SEL, ctrl8), add) * 1000;
}

/* the largest current that does not exceed ua (at least 35 mA) */
static inline struct s2mpw03_cc_sel s2mpw03_cc_find(u32 ua)
{
	struct s2mpw03_cc_sel sel = { 0, 0 };
	int base, add, cur, best = 0;

	for (base = 0; base < 8; base++) {
		for (add = 0; add <= 8; add++) {
			cur = s2mpw03_cc_sel_ma(base, add);
			if (cur * 1000 <= (int)ua && cur >= best) {
				best = cur;
				sel.base = base;
				sel.add = add;
			}
		}
	}
	return sel;
}

static inline int s2mpw03_term_ua(u8 ctrl5)
{
	unsigned int idx = FIELD_GET(S2MPW03_CTRL5_EOC_I_SEL, ctrl5);

	return s2mpw03_eoc_ma[idx > 11 ? 11 : idx] * 1000;
}

/* --- fuel gauge --- */

/* RVBAT, ROCV: 1/8192 V */
static inline int s2mpw03_volt_uv(u16 raw)
{
	return raw * 15625 / 128;
}

/*
 * Monitor register with the battery current selected: 1/4096 A, negative
 * while charging. Returned positive while charging, as the power supply
 * class wants it.
 */
static inline int s2mpw03_curr_ua(u16 raw)
{
	return -(int)(s16)raw * 15625 / 64;
}

/* RSOC: 1/4096, returned in 0.01 % */
static inline int s2mpw03_rsoc(u16 raw)
{
	return (s16)raw * 10000 / 4096;
}

/* RTEMP: signed degrees Celsius */
static inline int s2mpw03_temp_c(u8 raw)
{
	return (s8)raw;
}

#endif /* __S2MPW03_CONV_H */
