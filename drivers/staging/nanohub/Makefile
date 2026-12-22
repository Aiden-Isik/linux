# SPDX-License-Identifier: GPL-2.0
#
# Samsung CHUB (nanohub) IPC + SSP sensor hub driver for the Exynos W920
# (s5e5515) of the Galaxy Watch FE (lucky7), from Samsung's 5.15 kernel.
#

obj-$(CONFIG_NANOHUB_EXYNOS) += nanohub.o

nanohub-y := chub.o chub_bootup.o chub_dbg.o chub_log.o chub_exynos.o \
	     chub_ipc_if.o ipc_chub.o ipc_chub_ap.o ipc_common.o ipc_hw.o \
	     chub_pmucal.o

nanohub-y += ssp_dev.o ssp_data.o ssp_sysfs.o ssp_iio.o ssp_scontext.o \
	     ssp_firmware.o ssp_debug.o ssp_dump.o sensors_core.o \
	     ssp_input.o ssp_bigdata.o ssp_comm.o ssp_platform.o ssp_lpm.o \
	     ssp_motor.o \
	     factory/ssp_factory.o factory/mcu_chub.o \
	     factory/accel_lsm6dsl.o factory/accel_lsm6dsl_32g.o \
	     factory/gyro_lsm6dsl.o factory/pressure_lps25h.o \
	     factory/hrm_pps960.o factory/hrm_pps960_bia.o \
	     factory/hrm_pps960_ecg.o factory/magnetic_ak09918c.o \
	     factory/temperature_mlx90632.o factory/thermistor.o \
	     factory/light_opt3007.o

# The vendor sources are configured through these options of Samsung's
# defconfig (s5e5515-lucky7usue_defconfig); they are not Kconfig symbols here.
# CONTEXTHUB_SENSOR_DEBUG changes struct ipc_map_area, which is shared with the
# CHUB firmware: it must stay as in Samsung's build.
nanohub-cflags := \
	-DCONFIG_SOC_S5E5515=1 \
	-DCONFIG_NANOHUB_MAILBOX=1 \
	-DCONFIG_CONTEXTHUB_DRV=1 \
	-DCONFIG_CONTEXTHUB_SENSOR_DEBUG=1 \
	-DCONFIG_SENSORS_SYSFS=1 \
	-DCONFIG_SENSORS_SSP=1 \
	-DCONFIG_SENSORS_SSP_CHUB=1 \
	-DCONFIG_SENSORS_SSP_LUCKY=1 \
	-DCONFIG_SENSORS_SSP_FACTORY=1 \
	-DCONFIG_SENSORS_SSP_ACCELEROMETER_SENSOR=1 \
	-DCONFIG_SENSORS_SSP_ACCELEROMETER_32GSENSOR=1 \
	-DCONFIG_SENSORS_SSP_LINEAR_ACCELEROMETER_SENSOR=1 \
	-DCONFIG_SENSORS_SSP_GYRO_SENSOR=1 \
	-DCONFIG_SENSORS_SSP_MAGNETIC_SENSOR=1 \
	-DCONFIG_SENSORS_SSP_PRESSURE_SENSOR=1 \
	-DCONFIG_SENSORS_SSP_LIGHT_SENSOR=1 \
	-DCONFIG_SENSORS_SSP_OPT3007=1 \
	-DCONFIG_SENSORS_SSP_ROT_VECTOR_SENSOR=1 \
	-DCONFIG_SENSORS_ECG_LIB=1 \
	-DCONFIG_SENSORS_SSP_BIA_SENSOR=1 \
	-DCONFIG_SENSORS_SSP_HRM_SENSOR=1 \
	-DCONFIG_SENSORS_SSP_HRM_ECG_SENSOR=1 \
	-DCONFIG_SENSORS_SSP_LPM_MOTION=1 \
	-DCONFIG_SENSORS_SSP_INPUT_DEV=1 \
	-DCONFIG_SENSORS_SSP_VIB_NOTIFY=1 \
	-DCONFIG_SENSORS_SSP_THERMISTOR_SENSOR=1 \
	-DCONFIG_SENSORS_SSP_LSM6DSL=1 \
	-DCONFIG_SENSORS_SSP_AK09918C=1 \
	-DCONFIG_SENSORS_SSP_LPS25H=1 \
	-DCONFIG_SENSORS_SSP_PPS960=1

ccflags-y += $(nanohub-cflags) -I$(src) -include $(src)/chub_compat.h
# vendor code: keep the build log readable
ccflags-y += -Wno-unused-variable -Wno-unused-function -Wno-format \
	     -Wno-missing-prototypes -Wno-missing-declarations \
	     -Wno-unused-but-set-variable -Wno-declaration-after-statement \
	     -Wno-stringop-truncation -Wno-int-to-pointer-cast \
	     -Wno-pointer-to-int-cast
