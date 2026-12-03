# nunchuk — Wii Nunchuk I2C + input driver (BeagleBone Black)

Bootlin "Linux kernel and driver development" lab (half days 3–4), built up one
step at a time. Each `nunchukN.c` is a snapshot of one step; `nunchuk.c` is the
final version (Step 5 + joystick challenge).

## Hardware

| Item | Value |
|---|---|
| Device | Wii Nunchuk through a Keyes WiiChuck adapter |
| Address | `0x52` on I2C1 → `/dev/i2c-1` (`1-0052`) |
| Wiring | `-` P9_1 GND, `+` P9_4 3.3V, `c` P9_17 SCL, `d` P9_18 SDA |
| DT | `nunchuk@52 { compatible = "nintendo,nunchuk"; reg = <0x52>; }` under `&i2c1` |
| Binding | `Documentation/devicetree/bindings/misc/nintendo,nunchuk.yaml` |

DT and binding changes live in [`../../kernel-patches/`](../../kernel-patches/).

## Build and test

```sh
export ARCH=arm CROSS_COMPILE=arm-linux-gnueabi-   # the Makefile does not set them
make
scp -O nunchuk.ko root@192.168.50.100:~/
# on the board
insmod nunchuk.ko
evtest /dev/input/event0
```

## Steps

```
1 bind      → 2 init      → 3 read      → 4 input dev   → 5 polling     → final joystick
probe()       I2C writes    I2C reads     /dev/input/     key events      EV_ABS X/Y
called        0xF0/0xFB     6 bytes       eventX          every 50 ms
```

### Step 1 — driver skeleton (`nunchuk1.c`)

Goal: prove the DT node and the driver match and `probe()` is called.

- `of_device_id` with `"nintendo,nunchuk"`: matched against the DT `compatible`.
- `MODULE_DEVICE_TABLE(of, ...)`: exports a modalias for autoloading
  (not needed for matching itself; `insmod` works without it).
- `module_i2c_driver()`: generates `module_init/exit` calling
  `i2c_add_driver()` / `i2c_del_driver()` — this is where the driver is registered.
- `probe()` prints `client->addr`; the address comes from DT `reg`, the I2C
  core created the `i2c_client` at boot.

Check: `probe called, address 0x52`; `ls /sys/bus/i2c/drivers/nunchuk/` shows `1-0052`.

### Step 2 — initialise the Nunchuk (`nunchuk2.c`)

Goal: put the Nunchuk in unencrypted mode.

- `nunchuk_write(client, reg, val)` wraps `i2c_master_send()` with a 2-byte
  buffer `{ reg, val }`:
  negative return → bus error (e.g. `-EREMOTEIO` on NACK), short write → `-EIO`,
  success → `0` (kernel convention instead of a byte count).
- Sequence: `0xF0 ← 0x55`, `fsleep(1 ms)`, `0xFB ← 0x00`.
  On the bus: `START | A4 | F0 | 55 | STOP` (seen on the logic analyzer).
- Any failure makes `probe()` fail, so the device is not bound.

Note: `i2c_smbus_write_byte_data(client, reg, val)` produces the same bus
transaction and returns 0 on success; the lab uses `i2c_master_send()` on purpose.

### Step 3 — read the registers (`nunchuk3.c`)

Goal: read 6 bytes and decode the buttons.

- `nunchuk_read_registers()`:
  `fsleep(10 ms)` → write `0x00` → `fsleep(10 ms)` → read 6 bytes.
  The wait between the write and the read is why SMBus block reads
  (repeated START, no delay) cannot be used here.
- Read twice in `probe()` and discard the first result: the Nunchuk returns the
  previous conversion, so the first read only triggers one.
- Decode only after the **second** read (data dependency).
- Buttons are active-low in `regs[5]`:
  `zpressed = !(regs[5] & BIT(0))`, `cpressed = !(regs[5] & BIT(1))`.

| Byte | Content |
|---|---|
| 0 / 1 | Joystick X / Y |
| 2 / 3 / 4 | Accelerometer X / Y / Z, bits 9..2 |
| 5 | bit 0 Z, bit 1 C (active low), bits 7..2 accelerometer LSBs |

Check: hold Z while running `insmod` → `Z button pressed`.
Limitation: the state is read only once, at probe time.

### Step 4 — input device (`nunchuk4.c`)

Goal: expose the Nunchuk as a standard input device.

- `devm_input_allocate_device()`: unregistered and freed automatically on
  removal, so `remove()` has nothing to do.
- `input->name`, `input->id.bustype = BUS_I2C` (`Bus=0018` in `/proc/bus/input/devices`).
- Declare capabilities: `EV_KEY`, `BTN_C`, `BTN_Z`
  (`EV_SYN` is added by `input_register_device()`).
- `input_register_device()` last: user space can open the device as soon as it returns.

Intentional intermediate state: `/dev/input/event0` exists and `evtest` lists
`BTN_C`/`BTN_Z`, but pressing a button produces no event yet (nothing polls the hardware).

### Step 5 — polling (`nunchuk5.c`)

Goal: report button events.

- `struct nunchuk_dev { struct i2c_client *i2c_client; }`, `devm_kzalloc`'ed.
- `input_set_drvdata(input, nunchuk)` in probe, `input_get_drvdata(input)` in the
  poll function: the callback only gets the `input_dev`, the private data leads
  back to the `i2c_client` (stored pointer, not `container_of`).
- `nunchuk_poll()`: read → `input_report_key(BTN_Z/BTN_C)` → `input_sync()`.
  The input core only emits an event when a value changes.
- `input_setup_polling()` + `input_set_poll_interval(50)` **before**
  `input_register_device()`.
- The poller runs in a workqueue (process context, may sleep) and only while
  the device is open; the effective period is ~70 ms (50 ms + the 20 ms of
  `fsleep` in each read).
- The dummy read in `probe()` was dropped: only the first poll may be stale.

Check: `evtest` shows `BTN_Z value 1 / 0` followed by `SYN_REPORT`.

### Final — joystick (`nunchuk.c`)

Goal: Bootlin challenge, report the joystick.

- `EV_ABS` with `ABS_X` / `ABS_Y`, reported from `regs[0]` / `regs[1]`.
- `input_set_abs_params(input, ABS_X, 30, 220, 4, 8)`:
  min/max measured at the stops, **fuzz** 4 (ignore changes within ±4),
  **flat** 8 (dead zone around the centre).
- Classic gamepad buttons (`BTN_A`, `BTN_START`, ...) are declared but never
  reported, so user space (games, joydev → `/dev/input/js0`) treats the device
  as a gamepad.

## Compared with the Bootlin solution (Oct 2026 session)

The official `02-nunchuk/nunchuk.c` stops at the equivalent of Step 5.

| | Official | This driver |
|---|---|---|
| Init sequence, read timing (10 ms + 10 ms) | ✅ | ✅ same |
| Dummy read in probe | once | Steps 3–4; dropped from Step 5 |
| Short write check | init writes only (`-EINVAL`) | all writes and reads (`-EIO`) |
| Private data | `dev_set_drvdata(&input->dev, priv)` | `input_set_drvdata()` (equivalent) |
| `MODULE_DEVICE_TABLE` | missing | ✅ |
| Poll function | not `static` | `static` |
| Buffers | `char` | `u8` |
| Poll failure | `dev_err` every poll (`TODO`: stop after 3 failures?) | silently skipped |
| Joystick + gamepad buttons | ❌ | ✅ |

## Possible improvements

- `dev_err_ratelimited()` on poll failures, or count consecutive failures
  (the official `TODO`).
- Report the accelerometer (`ABS_RX/RY/RZ`) from bytes 2–5.
- Makefile: set `ARCH ?= arm` and `CROSS_COMPILE ?= arm-linux-gnueabi-`.
