# 03-irq — receiving with interrupts (BeagleBone Black)

Bootlin "Linux kernel and driver development" lab, half day 6: **Sleeping and handling interrupts**.
The UART driver from [`02-misc`](../02-misc/) now receives: the RX interrupt handler
stores each character in a circular buffer and wakes up `read()`, which sleeps on a
wait queue until data arrives.

Each `serial_iN.c` is a snapshot of one step; `serial.c` is the final version
(same as I4). Detailed observations are in [`irq-review.md`](irq-review.md).

## Hardware

```
echo abc > /dev/serial-48024000   (UART2 TX, P9_21)
        ── wire ──▶ P9_11 (UART4 RX) ──▶ RX interrupt on 481a8000.serial
cat /dev/serial-481a8000          (read() on UART4)
```

| Item | Value |
|---|---|
| UART2 | `0x48024000`, TX on P9_21, virq 46 = INTC 74 |
| UART4 | `0x481a8000`, RX on P9_11, virq 47 = INTC 45 |
| Trigger | level (UART holds the line while `LSR.DR` = 1) |
| FIFOs | disabled since `01-iomem` → 1-byte RHR/THR |
| One character | ~87 µs at 115200 8N1 |

## Build and test

```sh
export ARCH=arm CROSS_COMPILE=arm-linux-gnueabi-   # the Makefile does not set them
make
scp -O serial.ko root@192.168.50.100:~/
# on the board
insmod serial.ko
cat /dev/serial-481a8000 &
echo hello > /dev/serial-48024000
grep serial /proc/interrupts
rmmod serial          # prints irq_count / sw_overflow / hw_overrun / yields
```

## Steps

```
I1 register a stub      → I2 ack by reading RX → I3 buffer + wait queue → I4 where data is lost
   interrupt flood          1 IRQ per char         read() sleeps           3 experiments
```

### I1 — register the handler, without ack (`serial_i1.c`)

Goal: get the handler called, and see what a missing ack does.

```c
irq = platform_get_irq(pdev, 0);                              /* (1) virtual IRQ */
ret = devm_request_irq(&pdev->dev, irq, serial_irq, 0,
		       dev_name(&pdev->dev), serial);           /* (2) handler */
reg_write(serial, UART_IER_RDI, UART_IER);                    /* (3) UART side */
```

- `platform_get_irq()`: DT `interrupts` holds the INTC **hardware** number, the
  irqdomain maps it to a Linux **virtual** number (46/47 in `/proc/interrupts`).
  It returns a negative errno on failure (possibly `-EPROBE_DEFER`).
- Order: `devm_request_irq()` **before** enabling `UART_IER_RDI`; an interrupt
  without a handler is reported "nobody cared" and the line gets disabled.
- `dev_id` = our `struct serial_dev *`, handed back to the handler.
- Hard IRQ context: local IRQs off, must not sleep, must be short.
- The stub does not read RX → the level line stays asserted → **flood**:
  10000 calls in ~140 ms (~14 µs each). A `FLOOD_GUARD` disables `IER` after 10000 calls.
- **`IRQ_HANDLED` tells the kernel; only a register access acks the hardware.**
- `err_irq:` clears `IER` on probe failure. `remove()` clears `IER` **before**
  `pm_runtime_put_sync()`: devm calls `free_irq()` only after `remove()` returns,
  and a late interrupt would read registers with the clock off (external abort).
- `callbacks suppressed` (ratelimit) is printed lazily, with the next allowed message.

### I2 — acknowledge by reading RX (`serial_i2.c`)

Goal: stop the flood.

```c
lsr = reg_read(serial, UART_LSR);   /* status first: reading LSR clears OE */
c = reg_read(serial, UART_RX);      /* THE ack: DR -> 0, line released */
```

- One interrupt per character, `LSR 0x61` → `0x60` after the read.
- No overrun despite a ~6 ms `printk` in the handler: the sender runs on the same
  single CPU and cannot refill THR while the handler runs (self-throttled).
- The virq mapping persists after `free_irq()`; the `/proc/interrupts` count lives
  in `irq_desc` and survives `rmmod` (only a reboot resets it).

### I3 — circular buffer + wait queue + read() (`serial_i3.c`)

Goal: hand the characters to user space.

```
RX IRQ → handler (producer): rx_buf[buf_wr++], wake_up()
                                     ↓
read() (consumer): wait_event_interruptible() → rx_buf[buf_rd++] → put_user() → return 1
```

- `struct serial_dev` gets `rx_buf[16]`, `buf_rd`, `buf_wr`, `wait_queue_head_t wait`;
  `buf_rd == buf_wr` means empty.
- The handler no longer prints (too slow with IRQs off): store, `wake_up()`, return.
  The slow part (copy to user space) runs later in `read()`, in process context.
- `init_waitqueue_head()` **before** `request_irq()`: the handler may run at once
  and calls `wake_up()`.
- `wait_event_interruptible(wq, cond)` is a macro: returns at once if `cond` is true,
  otherwise sleeps `TASK_INTERRUPTIBLE` and re-checks `cond` after every `wake_up()`.
  A signal returns `-ERESTARTSYS` (user space sees a restart or `-EINTR`, never that value).
- `wake_up()` only makes the reader runnable; it runs when the scheduler picks it.
- `read()` returns 1: short reads are legal, `cat` loops.
- `ps` shows `wchan = serial_read` (the macro is inlined).
  With `wait_event()` (uninterruptible) the reader is in **D** state and `kill` does nothing.
- No locking on purpose: the handler and `read()` share the buffer indexes
  unprotected → [`04-locking`](../04-locking/).

### I4 — where data gets lost (`serial_i4.c`, `serial.c`)

Review-only experiments, selected with read-only module parameters; counters are
printed in `remove()`.

| Parameter | Experiment |
|---|---|
| `drop_full=1` | A: drop the new character when the buffer is full |
| `yield_tx=1` | B: `cond_resched()` after each character in `write()` |
| `latency_us=N` | C: busy-wait N µs in the handler before reading the UART (max 2000) |

**A — software buffer full.**
The lab design does not detect a full buffer: the 16th character makes `buf_wr`
catch up with `buf_rd`, the buffer looks **empty** and all 15 stored characters are
lost silently. `drop_full=1` checks `next == buf_rd`, counts `sw_overflow` and keeps
the 15 (one slot always stays empty).

**B — the reader never gets the CPU.**
Non-preemptible kernel + a busy-polling writer: during a 38-character `write()`
(104 ms) the reader never runs. `cond_resched()` only yields if `need_resched` is
already set, and EEVDF lets the writer finish its slice (0 yields; `nice 19` does not
help). A long write: 194 yields, still 44 % lost.
→ Correctness must not depend on scheduling: bigger buffer, flow control, or a
TX interrupt with a sleeping writer.

**C — handler latency → hardware overrun.**
`latency_us=300`: the next character hits a full RHR → `LSR.OE`, counted in
`hw_overrun`; `"abcdef"` becomes `"ace"` (AM335x keeps the **old** character).
→ Enable the RX FIFO, ack early, keep IRQs-off sections short.

## Compared with the Bootlin solution (Oct 2026 session)

The official solutions have no separate interrupt folder: the IRQ part starts in
`04-serial-tx` and is completed in `05-serial-dma-wip`.

| | Official (live-session snapshots) | This driver |
|---|---|---|
| Data ready before `request_irq()` | `04`: `priv` not allocated yet (deliberate NULL-pointer Oops); fixed in `05` | wait queue and buffer initialised first |
| `request_irq()` after the clock is on | no | yes |
| `IER` enabled after the handler is registered | partly | yes |
| Handler reads RX (ack) | `04`: no (flood once the NULL bug is fixed); `05`: yes | yes |
| `LSR` read first, overruns counted | no | `hw_overrun` |
| Full buffer | not detected, data silently lost | `sw_overflow` + `drop_full` comparison |
| `IER` cleared before the clock in `remove()` | no | yes |
| Flood / scheduling / latency experiments | no | I1, I4 |

## Open questions

- With `latency_us=0`, about one `hw_overrun` every ~104 ms: some IRQs-off section
  longer than 87 µs exists somewhere → find it with the ftrace `irqsoff` tracer.
- Actual EEVDF slice on this board: `/sys/kernel/debug/sched/base_slice_ns`.
- UART4 received while its parent target-module was runtime-suspended (from `01-iomem`).

## Possible clean-ups

- Makefile: `ARCH ?= arm`, `CROSS_COMPILE ?= arm-linux-gnueabi-`.
- `checkpatch.pl -f serial.c` for whitespace.
- Newer kernels: platform `.remove` returns `void`.
