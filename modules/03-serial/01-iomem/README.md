# 01-iomem — UART registers through I/O memory (BeagleBone Black)

Bootlin "Linux kernel and driver development" lab, half day 5: **I/O memory and ports**.
A platform driver for the AM335x UART2/UART4 (`bootlin,serial`) that maps the
registers, powers the module up, configures 115200 8N1 and sends `"Hello\r\n"`
from `probe()` by polling.

Each `serial_stepN.c` is a snapshot of one step; `serial_step6.c` is the final version.
Detailed observations are in [`notes/iomem-review.md`](notes/iomem-review.md).

## Hardware

| Item | Value |
|---|---|
| UART2 | `0x48024000`, TX on P9_21 |
| UART4 | `0x481a8000`, RX on P9_11 |
| Loopback | wire P9_21 → P9_11 (used from the interrupt lab on) |
| Clock | `clock-frequency = <48000000>`, inherited from the SoC `.dtsi` |
| Check | FX2 logic analyzer on P9_21, sigrok `uart` decoder at 115200 |

The DT change (`compatible = "bootlin,serial"` + pinmux on `&uart2` / `&uart4`)
lives in [`../../../kernel-patches/`](../../../kernel-patches/).

## Build and test

```sh
export ARCH=arm CROSS_COMPILE=arm-linux-gnueabi-   # the Makefile does not set them
make
scp -O serial.ko root@192.168.50.100:~/
# on the board
insmod serial.ko
dmesg | tail
cat /proc/iomem | grep serial
```

## Steps

```
1 read the DT → 2 skeleton  → 3 ioremap   → 4 registers    → 5 115200 8N1 → 6 send "Hello"
(no code)       probe() x2    regs pointer   + runtime PM     divisor, LCR   poll LSR.THRE
```

### Step 1 — read the Device Tree (no code)

Goal: know the hardware before writing the driver.

- The board DTS only overrides `compatible`, `status` and pinctrl; `reg`,
  `interrupts`, `clock-frequency` and `dmas` come from the SoC `.dtsi`.
- Runtime DT: `/sys/firmware/devicetree/base` (`/proc/device-tree` is a symlink).
- Physical address = child `reg` translated through each parent's `ranges`:
  `0x48000000 + 0x24000` → UART2 `0x48024000`; UART4 `0x481a8000`.
- `/proc/iomem` only lists regions **claimed** by a driver.

### Step 2 — platform driver skeleton (`serial_step2.c`)

Goal: match `"bootlin,serial"` and get `probe()` called.

- `of_device_id` + `MODULE_DEVICE_TABLE(of, ...)`, `module_platform_driver()`.
- `dev_info()` instead of `pr_info()`: messages carry the device name.
- One driver, two devices → `probe()` runs twice (UART2, UART4); `remove()` in reverse order.
- Pinmux is applied by the driver core before `probe()` (`pinctrl_bind_pins`).
- sysfs `bind` / `unbind` re-run probe/remove for one device without `rmmod`.

### Step 3 — private structure + ioremap (`serial_step3.c`)

Goal: get a usable (virtual) address for the registers.

- `struct serial_dev { void __iomem *regs; }`, one per UART (`devm_kzalloc`), no globals.
- `devm_platform_ioremap_resource(pdev, 0)` = get the `reg` resource +
  `request_mem_region()` (shows in `/proc/iomem`, a second claim gets `-EBUSY`) +
  `ioremap()`. Errors are `ERR_PTR`: check with `IS_ERR()`.
- Direction: **physical address from DT → ioremap → virtual address**. With the
  MMU on, the CPU only uses virtual addresses; the mapping is uncached device memory.
- `platform_set_drvdata()` so that `remove()` can get the structure back.
- `%pa` (physical, pass a pointer), `%p` (hashed), `%px` (raw, debug only).
- The virtual address is always `0xfa......`: OMAP has a static mapping for L4
  peripherals and ARM `ioremap()` reuses it. Do not rely on that.

### Step 4 — register accessors + runtime PM (`serial_step4.c`)

Goal: actually read UART registers.

- `reg_read()` / `reg_write()`: `serial_reg.h` gives register **indexes**
  (`UART_LSR = 5`); OMAP registers are 32-bit aligned, so offset = index × 4.
- `readl()` / `writel()`: one 32-bit access, never optimized away, with the barriers
  ARM needs, never a plain pointer dereference.
- The UART sits in a ti-sysc target-module that gates its clock. Before touching
  a register:
  `pm_runtime_enable()` + `pm_runtime_resume_and_get()` (usage count +1, the parent
  turns the clock on). `resume_and_get()` drops the count itself on failure,
  unlike the lab's `pm_runtime_get_sync()`.
- Runtime PM is not devm-managed: `remove()` does `pm_runtime_put_sync()` +
  `pm_runtime_disable()`, in reverse order of `probe()`.
- Read: `MVER 0x50412603` (UART IP rev 6.3), `SYSS 0x1` (RESETDONE), `LSR 0x60` (THRE|TEMT).

**Experiment `skip_pm=1`** (read without runtime PM):
- Expected an Oops, got correct values: the driver core wakes the **parent**
  around `probe()` (`drivers/base/dd.c`, `__driver_probe_device()`).
- After `probe()`, `devmem 0x48024050` with the parent suspended →
  `external abort on non-linefetch (0x1018)` + SIGBUS. The page tables were correct:
  the clock-gated module refused the access (FSR 0x1018 = synchronous external abort,
  read, AXI slave error).
- Lesson: never rely on the probe-time wakeup; manage runtime PM yourself.

### Step 5 — 115200 8N1 + FIFO reset (`serial_step5.c`)

Goal: configure the line.

- `of_property_read_u32(np, "clock-frequency")` = 48 MHz.
- Divisor (16x mode): `48000000 / 16 / 115200 = 26.04 → 26`; real baud 115384.6 (+0.16 %).
- Order matters:

| Write | Why |
|---|---|
| `MDR1 = 0x7` | UART disabled while the divisor changes (TRM) |
| `LCR = 0x0` | known state |
| `LCR = DLAB` | offsets 0x00/0x04 become DLL/DLH instead of THR/IER (register banking) |
| `DLL = 0x1a`, `DLM = 0x00` | divisor 26 |
| `LCR = WLEN8` | 8N1, DLAB back to 0 |
| `MDR1 = 0x0` | UART 16x mode, enabled |
| `FCR = CLEAR_RCVR \| CLEAR_XMIT` | flush FIFOs; FIFO enable (bit 0) **not** set → 1-byte holding registers |

- Read back with DLAB set: `LCR 0x03, MDR1 0x00, DLL 0x1a, DLM 0x00`, then restore LCR.
- First error after runtime PM is on → `goto err_pm` (put + disable), not a plain `return`.
- Pitfall: without DLAB, "writing DLL" writes THR (sends 0x1A) and "writing DLM" writes IER.
- FIFOs disabled is the root cause of the RX overruns seen in the interrupt and locking labs.

### Step 6 — send characters from probe() (`serial_step6.c`, `serial.c`)

Goal: first bytes on the wire.

- `serial_write_char()`: busy-wait on `LSR.THRE` with `cpu_relax()`, then write `UART_TX`.
- `serial_write_str()` sends `"Hello\r\n"`.
- No timeout (lab version); production code would use `readl_poll_timeout_atomic()`.
- Logic analyzer on P9_21: `48 65 6C 6C 6F 0D 0A`.
- LSR right after the last write = `0x00`: THRE only means the holding register is
  empty; the last byte is still shifting out (~87 µs per character). `TEMT` (0x40)
  means truly sent.
- Loopback with `devmem`: `0x41` written to UART2 THR is read back from UART4 RHR.

**Surprise**: on a reload in the same boot, UART4 started with `LSR 0x63`
(data ready + overrun): register context survives `rmmod` (only the clock is gated),
and UART4 had already received UART2's "Hello". Lessons: do not assume reset state
(rewrite every register, flush FIFOs), and check `LSR.DR` before trusting RHR.

## Compared with the Bootlin solution (`03-serial`, Oct 2026 session)

Same scope (ioremap, runtime PM, divisor from DT, 8N1, send a string). Differences:

| | Official (live-session snapshot) | This driver |
|---|---|---|
| Resource check | `if (!ret)` instead of `if (!res)` → probe always fails | `devm_platform_ioremap_resource()` + `IS_ERR()` |
| Runtime PM | `pm_runtime_get_sync()`, return value not checked | `pm_runtime_resume_and_get()` + error path |
| Error path after PM on | partial | `goto err_pm` |
| Read-back of the configuration | no | MVER/SYSS/LSR, DLL/DLM, LSR after sending |
| Experiments | no | `skip_pm`, external abort analysis, loopback with `devmem` |
| Step snapshots | final file only | Steps 2–6 |
| DTS | in the solution folder | in `kernel-patches/` |

## Open question

- UART4 received data while its parent target-module was runtime-suspended:
  is the functional clock really gated in that state? (ti-sysc, TRM clock domain chapter)

## Possible clean-ups

- `checkpatch.pl -f serial.c`: trailing whitespace, the `err_pm:` label indentation,
  `} else {` on one line.
- Makefile: `ARCH ?= arm`, `CROSS_COMPILE ?= arm-linux-gnueabi-`.
- Newer kernels: platform `.remove` returns `void`.
