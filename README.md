<p align="center">
  <img src="docs/images/bootlin.jpg" alt="Bootlin Linux kernel and driver development training" width="240">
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
