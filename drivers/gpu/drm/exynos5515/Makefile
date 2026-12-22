# SPDX-License-Identifier: GPL-2.0-only

ccflags-y += -I$(src)/cal

# Samsung's CAL is kept close to the vendor sources
cal-cflags := -Wno-missing-prototypes -Wno-unused-function \
	      -Wno-unused-variable -Wno-unused-but-set-variable
CFLAGS_cal/decon_reg.o += $(cal-cflags)
CFLAGS_cal/dpp_reg.o += $(cal-cflags)
CFLAGS_cal/dsim_reg.o += $(cal-cflags)

exynos5515-dpu-y := e5515_drm.o e5515_dsim.o \
		    cal/decon_reg.o cal/dpp_reg.o cal/dsim_reg.o

obj-$(CONFIG_DRM_EXYNOS5515_DPU) += exynos5515-dpu.o
