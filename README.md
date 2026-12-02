<p align="center">
  <img src="docs/images/bootlin-banner.jpg" alt="Bootlin Linux kernel and driver development training" width="100%">
</p>

<h1 align="center">bbb-kernel-labs</h1>

<p align="center">
  Self-study of Bootlin's <i>Linux kernel and driver development</i> course on a BeagleBone Black.
</p>

> Draft README: details will be filled in after the review pass.

## Environment

| Item | Value |
|---|---|
| Board | BeagleBone Black (AM335x), BusyBox rootfs on SD card |
| Kernel | mainline v6.7.12 + the patches in [`kernel-patches/`](kernel-patches/) |
| Toolchain | `ARCH=arm CROSS_COMPILE=arm-linux-gnueabi-` (Ubuntu 24.04 VM) |
| Debug | lockdep, `DEBUG_ATOMIC_SLEEP`, `DMA_API_DEBUG`, FX2 logic analyzer |

## Layout

| Directory | Content |
|---|---|
| [`kernel-patches/`](kernel-patches/) | All kernel tree changes as one `git format-patch` series on v6.7.12 (defconfig, DT binding, custom board DTS) |
| [`dts/`](dts/) | Final `am335x-boneblack-custom.dts`, for reading only: `kernel-patches/` is the source of truth |
| [`configs/`](configs/) | `bbb_defconfig` |
| [`scripts/`](scripts/) | `deploy-dtb.sh`: build the DTB, install it on the SD card, reboot, verify |
| [`modules/`](modules/) | Out-of-tree modules, one file per step |

## Labs and projects

**Bootlin course labs**

| Module | Topic |
|---|---|
| `hello`, `hello_param`, `hello_version` | Writing modules, module parameters |
| `nunchuk` | I2C driver + input subsystem (Wii Nunchuk) |
| `serial-iomem` | Platform driver, I/O memory (UART2) |
| `serial-misc` | Misc device |
| `serial-irq` | Interrupts, wait queues |
| `serial-locking` | Spinlocks, mutexes, lockdep experiments |
| `serial-dma` | DMA (EDMA) |
| `debugging` | Oops analysis, dynamic debug, debugfs |

**Extra exercises**

| Module | Topic |
|---|---|
| `serial-bh` | Bottom halves: tasklet vs workqueue |
| `serial-mmap` | `mmap`: register page, kernel buffer, `.fault` |
| `dma-memcpy` | dmaengine memcpy, coherent vs streaming, `DMA_API_DEBUG` |

**Own driver projects**

| Module | Topic |
|---|---|
| `lm75` | LM75B temperature sensor: hwmon + threaded IRQ (OS pin) |
| `ssd1306` | SSD1306 OLED: misc device, sysfs, two panels (128x32 / 128x64) |
| `adxl345` | Capstone: ADXL345 accelerometer, SPI + regmap + IIO (events, triggered buffer) + threaded IRQ + locking experiments |

## Applying the kernel patches

```sh
git checkout v6.7.12
git am /path/to/bbb-kernel-labs/kernel-patches/*.patch
make ARCH=arm CROSS_COMPILE=arm-linux-gnueabi- bbb_defconfig
make ARCH=arm CROSS_COMPILE=arm-linux-gnueabi- zImage dtbs modules
```

## Credits

Course material and artwork © [Bootlin](https://bootlin.com/training/kernel/),
used under the [CC BY-SA 3.0](https://creativecommons.org/licenses/by-sa/3.0/) license.
