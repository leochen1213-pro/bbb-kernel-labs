# 02-misc — output-only serial driver with a misc device (BeagleBone Black)

Bootlin "Linux kernel and driver development" lab, half day 5: **Output-only misc driver**.
The UART driver from [`01-iomem`](../01-iomem/) now exposes one device file per UART,
`/dev/serial-<address>`, so user space can send characters with `write()` and
read or reset a transmit counter with `ioctl()`.

Each `serial_miscN.c` is a snapshot of one step; `serial.c` is the final version
(same as M4). Detailed observations are in [`misc-review.md`](misc-review.md).

## Hardware

| Item | Value |
|---|---|
| UART2 | `0x48024000` → `/dev/serial-48024000`, TX on P9_21 |
| UART4 | `0x481a8000` → `/dev/serial-481a8000` |
| Check | FX2 logic analyzer on P9_21, sigrok `uart` decoder at 115200 |

The DT change (`compatible = "bootlin,serial"` + pinmux on `&uart2` / `&uart4`)
lives in [`../../../kernel-patches/`](../../../kernel-patches/).

## Files

| File | Content |
|---|---|
| `serial_misc1.c` … `serial_misc4.c` | Steps M1–M4 |
| `serial.c` | Final version (= M4) |
| `serial-get-counter.c`, `serial-reset-counter.c` | User-space test programs for the ioctls (from the lab data) |
| `misc-review.md` | Notes and experiment results |

## Build and test

```sh
export ARCH=arm CROSS_COMPILE=arm-linux-gnueabi-   # the Makefile does not set them
make
arm-linux-gnueabi-gcc -static -o serial-get-counter serial-get-counter.c
arm-linux-gnueabi-gcc -static -o serial-reset-counter serial-reset-counter.c
scp -O serial.ko serial-get-counter serial-reset-counter root@192.168.50.100:~/
# on the board
insmod serial.ko
ls -l /dev/serial-*
echo test > /dev/serial-48024000
./serial-get-counter /dev/serial-48024000
```

## Steps

```
M1 misc_register   → M2 write()         → M3 .owner         → M4 ioctl
/dev/serial-xxx      container_of +       module refcount     TX counter
stub fops            get_user, \n → \n\r   (Oops experiment)   get / reset
```

### M1 — register a misc device with stub fops (`serial_misc1.c`)

Goal: create `/dev/serial-xxx` before implementing anything.

- `struct miscdevice miscdev` is **embedded** in `struct serial_dev` (not a pointer),
  so `container_of()` can walk back to the device in M2.
- `MISC_DYNAMIC_MINOR`: major 10, minors allocated from the top (124, 123).
- Name `devm_kasprintf(..., "serial-%x", res->start)` → `/dev/serial-48024000`,
  `/dev/serial-481a8000`: unique per UART.
- `.parent = &pdev->dev` → `/sys/class/misc/serial-xxx/device` points to `48024000.serial`.
- `misc_register()` **last** in `probe()`: the file is usable as soon as it returns,
  so the hardware must be ready. `misc_deregister()` **first** in `remove()`.
- Stubs return `-EINVAL` → `echo` prints `write error: Invalid argument`.
- `buf` is `__user`: never dereference it.

A misc device replaces `alloc_chrdev_region()` + `cdev_add()` + `class_create()` +
`device_create()` with one call, which suits a driver with one node per device.

### M2 — implement write() (`serial_misc2.c`)

Goal: send what user space writes.

- `misc_open()` sets `file->private_data` to our `struct miscdevice`;
  `container_of(miscdev, struct serial_dev, miscdev)` gives the device back.
- `get_user()` for every byte: checks the address is in user space and returns
  `-EFAULT` on a fault instead of crashing.
  A direct `buf[i]` compiles, but `sparse` (`make C=1`) warns
  `dereference of noderef expression`; with ARM PAN it faults, without PAN it is a
  security hole (no `access_ok`, no fault handling).
- `'\n'` → `"\n\r"` (like the tty `ONLCR` flag).
- Return `sz`, the bytes consumed from the user buffer, not the bytes sent.
  Returning 0 makes `echo` retry forever.
- Logic analyzer, `echo test`: `74 65 73 74 0A 0D`.

### M3 — module refcount with .owner (`serial_misc3.c`)

Goal: understand what `.owner = THIS_MODULE` protects.

Without `.owner` (M2):
- `try_module_get(NULL)` succeeds without counting: refcount 0 with the file open,
  `rmmod` succeeds and the `/dev` nodes disappear.
- Closing the file then runs `filp_close()` → `filp_flush()`, which reads
  `file->f_op->flush` from the unloaded module → Oops
  `paging request at bf004194` (= `&serial_fops + 0x38`).
- Clues: `bf0xxxxx` is the module area, `pte=0`,
  `Modules linked in: [last unloaded: serial(O)]`; the Oops in `do_exit()` ends with
  `Fixing recursive fault but reboot is needed!`.

With `.owner = THIS_MODULE`:
- `open()` takes a module reference: `lsmod` shows 1, `rmmod` fails
  (BusyBox: `-EAGAIN`).
- `.owner` protects the **module code**, not the **device**: a sysfs `unbind` still runs
  `remove()` and devm frees `struct serial_dev` while the file is open → use-after-free
  on the next `write()`. Fixing that needs a `kref` on the device data (and no devm for it).

### M4 — ioctl transmit counter (`serial_misc4.c`, `serial.c`)

Goal: read and reset a per-device counter.

- `long (*unlocked_ioctl)(struct file *, unsigned int cmd, unsigned long arg)`
  ("unlocked" = no Big Kernel Lock, historical name).
- `SERIAL_RESET_COUNTER` (0), `SERIAL_GET_COUNTER` (1): values hard-coded by the lab
  test programs.
- `arg` carries a user address for GET: cast to `unsigned int __user *` and use
  `put_user()`.
- Unknown command → `-ENOTTY`; `-EINVAL` is for a known command with a bad argument.
- `txcount` lives in `struct serial_dev` (per device: UART4 stays 0) and is
  incremented in `serial_write_char()`, so the added `'\r'` is counted.
- Results: 0 → `echo test` → 6 → `echo -n abc` → 9 → reset → 0.
- Real drivers build numbers with `_IO/_IOR/_IOW/_IOWR(magic, nr, type)` in a uapi
  header (see `Documentation/userspace-api/ioctl/ioctl-number.rst`).
- No locking yet: `txcount++` is load/add/store and can lose an update against
  RESET on SMP or a preemptible kernel (hidden on the UP, non-preemptible BBB).
  Fixed in [`04-locking`](../04-locking/) with a spinlock.

## Compared with the Bootlin solution (`04-serial-tx`, Oct 2026 session)

The official folder mixes the misc part with the start of the interrupt lab.
For the misc part:

| | Official (live-session snapshot) | This driver |
|---|---|---|
| Misc name / `.parent` / `.owner` | ✅ | ✅ |
| `container_of` + `get_user`, `\n` → `\n\r` | ✅ | ✅ |
| ioctl 0 / 1 + `put_user` | ✅ | ✅ |
| Unknown ioctl | `-EINVAL` | `-ENOTTY` |
| Register / deregister order | IRQ registered before `priv` exists (deliberate NULL-pointer Oops) | `misc_register` last, `misc_deregister` first |
| `.owner` experiment and Oops analysis | no | yes |
| `.owner` vs sysfs unbind | not covered | analysed |
| Step snapshots | final file only | M1–M4 |

## Known issues

- `serial_misc3.c`: `.owner = THIS_MODULE` is missing its trailing comma, so this
  snapshot does not compile, and the comment above still says `.owner` is missing.
  Fixed in M4.
- `serial_misc2.c`: a few lines with trailing whitespace (`checkpatch.pl`).
- Makefile: `ARCH ?= arm`, `CROSS_COMPILE ?= arm-linux-gnueabi-`.
