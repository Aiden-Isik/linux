/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Glue between Samsung's CHUB/SSP driver (Galaxy Watch FE kernel 5.15) and
 * the mainline kernel: stand-ins for Exynos vendor interfaces (cal-if,
 * exynos-smc, debug snapshot, ...) the driver uses. Force-included into
 * every file of this directory by the Makefile.
 */
#ifndef __CHUB_COMPAT_H
#define __CHUB_COMPAT_H

#include <linux/arm-smccc.h>
#include <linux/errno.h>
#include <linux/of.h>
#include <linux/rtc.h>
#include <linux/string.h>
#include <linux/device.h>
#include <linux/types.h>
#include <linux/version.h>
#include <linux/vmalloc.h>

struct platform_device;

/* include/soc/samsung/exynos-smc.h */
#define SMC_CMD_CONN_IF			(0x82000710)

static inline unsigned long exynos_smc(unsigned long cmd, unsigned long arg0,
				       unsigned long arg1, unsigned long arg2)
{
	struct arm_smccc_res res;

	arm_smccc_smc(cmd, arg0, arg1, arg2, 0, 0, 0, 0, &res);
	return (unsigned long)res.a0;
}

/* soc/samsung/cal-if.h: CHUB power sequences, see chub_pmucal.c */
int chub_pmucal_init(struct platform_device *pdev);
int cal_chub_on(void);
int cal_chub_reset_assert(void);
int cal_chub_reset_release_config(void);
int cal_chub_reset_release(void);

/* debug-snapshot */
static inline void dbg_snapshot_expire_watchdog(void) { }
static inline void dbg_snapshot_add_bl_item_info(const char *name,
						 unsigned long paddr,
						 unsigned long size) { }

/* linux/wakeup_reason.h (Android) */
static inline void log_irq_wakeup_reason(int irq) { }

/*
 * linux/of_gpio.h is gone. Samsung's optional board GPIOs (chub-irq-pin,
 * ssp,hrm_5v_onoff, ...) are looked up with of_get_named_gpio(); give them
 * back as legacy numbers through the descriptor API.
 */
int chub_of_get_named_gpio(struct device_node *np, const char *propname, int index);
#define of_get_named_gpio chub_of_get_named_gpio

/* set_fs() is gone: kernel_read()/kernel_write() need no address limit */
typedef struct { int unused; } mm_segment_t;
#define KERNEL_DS		((mm_segment_t){ 0 })
#define get_fs()		((mm_segment_t){ 0 })
#define set_fs(x)		do { (void)(x); } while (0)

/* strncpy() is gone from mainline */
static inline char *chub_strncpy(char *dst, const char *src, size_t n)
{
	size_t i;

	for (i = 0; i < n && src[i]; i++)
		dst[i] = src[i];
	for (; i < n; i++)
		dst[i] = '\0';
	return dst;
}
#define strncpy chub_strncpy

/* exynos-pmu-if.h: only used to log the wakeup source */
#define exynos_pmu_read(off, val)	({ *(val) = 0; 0; })

/* sec_pm debug */
static inline void sec_pm_chub_cpu_dummy(void) { }

#endif /* __CHUB_COMPAT_H */
