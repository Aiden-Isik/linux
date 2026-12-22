/*
 *  Copyright (C) 2012, Samsung Electronics Co. Ltd. All Rights Reserved.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 */
#include "ssp.h"

#undef SSP_FIRMWARE_REVISION_CHUB

/*
 * Samsung's kernel builds the CHUB firmware into the driver
 * (firmware/os_one_image_lucky.h, revision 25030600). Here it is loaded
 * with request_firmware() as "os.checked.bin" instead (chub_bootup.c);
 * there is no built-in fallback.
 */
#define SSP_FIRMWARE_REVISION_CHUB	25030600

//#define CONFIG_SENSORHUB_SPU


unsigned int get_module_rev(struct ssp_data *data)
{
	return SSP_FIRMWARE_REVISION_CHUB;
}

void toggle_mcu_reset(struct ssp_data *data)
{
	gpio_set_value_cansleep(data->rst, 0);

	usleep_range(1000, 1200);

	gpio_set_value_cansleep(data->rst, 1);

	msleep(50);

	if (!gpio_get_value(data->mcu_int2))
		pr_err("[SSP]: SH has entered bootloader in %s !!!!!",
			__func__);
}

int download_sensorhub_firmware(struct ssp_data *data, struct device *dev, void *addr)
{
	ssp_errf("no built-in CHUB firmware, install os.checked.bin in /lib/firmware");
	return -ENOENT;
}


