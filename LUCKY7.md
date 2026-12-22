# Linux 7.2 for the Samsung Galaxy Watch FE (SM-R861, lucky7)

The kernel behind the AsteroidOS port for the Galaxy Watch FE (Exynos W920, `exynos5515`).

## Where it comes from

This port was started by **Aiden Isik**. The foundation is their work
([Aiden-Isik/linux](https://github.com/Aiden-Isik/linux), branch `lucky7-mainline-7.2`): support for the
Exynos 5515 with clocks, pin control, chip id, watchdog and USB PHY, the first device tree for the watch, and
getting mainline Linux to boot on it. Without that start there would be nothing here. Their commits are in the
history unchanged; our work begins after `bdc23614d8` ("Correct clock ID in exynos5515 dt").

    git log bdc23614d8..lucky7-asteroidos      # what was added here

Several drivers are ported from the kernel source that Samsung publishes for the watch (GPL-2.0).

## State (2026-12-22)

| Part | State on the watch |
|---|---|
| Wi-Fi (brcmfmac), touch, keys, vibration | works |
| PMIC, fuel gauge, charger, wireless receiver (P9222) | works; charging to 100 % is being tested |
| CPU and memory clocks through the ACPM firmware | works, only the levels the vendor uses |
| GPU (Mali-G68, panfrost) | 3D and compute run; Mesa needs a patch for its ID |
| Display (DECON, DSIM, S6E36W5X01) | runs; off by default, the installed system still uses simple-framebuffer |
| Sensor hub (nanohub): motion, rotation, light, air pressure | read by hand; off by default |
| Bluetooth | starts, not tested with a phone |
| Speaker | no sound yet |
| Heart rate, compass, NFC, GPS | not done |

Drivers that have not proven themselves are modules, and their device tree nodes are off.

## Build

    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- lucky7_defconfig
    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- Image modules dtbs

The watch boots it through [uniLoader](https://github.com/ivoszbg/uniLoader). Firmware for Wi-Fi, Bluetooth and
the sensor hub is not included; it has to come from your own watch.

**Careful:** charging, voltages and clocks are controlled from here. The watch has no USB on the outside, so have a
tested way back before you flash anything:
[AsteroidOS/asteroid#373](https://github.com/AsteroidOS/asteroid/issues/373).
