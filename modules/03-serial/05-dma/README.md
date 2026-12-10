# 05-dma — sending with DMA (BeagleBone Black)

Bootlin "Linux kernel and driver development" lab, half day 7: **DMA**.
The UART driver from [`04-locking`](../04-locking/) now sends `write()` data through
the EDMA controller instead of writing each byte to THR from the CPU. The writer
sleeps while the DMA moves the bytes, and the DMA completion callback wakes it up.

## Hardware

Same loopback as `03-irq`:

```
echo hello > /dev/serial-48024000   (UART2 TX, P9_21, via EDMA)
        ── wire ──▶ P9_11 (UART4 RX) ──▶ RX interrupt
cat /dev/serial-481a8000            (read() on UART4)
```

| | UART2 `0x48024000` | UART4 `0x481a8000` |
|---|---|---|
| Role in the loopback | TX | RX |
| `dmas` / `dma-names` in the SoC dtsi | yes (`<&edma 28 0>, <&edma 29 0>`, `"tx", "rx"`) | no |
| `dma_request_chan(dev, "tx")` | `dma0chan28` | `-ENODEV` |
| `write()` used | `serial_write_dma()` | `serial_write_pio()` |

Same driver, two behaviours, chosen from the Device Tree.

## Build and test

```sh
export ARCH=arm CROSS_COMPILE=arm-linux-gnueabi-   # the Makefile does not set them
make
scp -O serial.ko root@192.168.50.100:~/
# on the board
insmod serial.ko
dmesg | grep -i dma          # UART2: TX DMA channel dma0chan28, UART4: no TX DMA channel
cat /dev/serial-481a8000 &
echo hello > /dev/serial-48024000
cat /sys/kernel/debug/dmaengine/summary   # channel in use (CONFIG_DEBUG_FS)
rmmod serial
```

## Steps

```
D1 prepare the driver    → D2 prepare the DMA ctrl  → D3 prepare the UART → D4 write() with DMA
   PIO / DMA fops            request_chan                SCR: TX DMA mode       bounce buffer, map,
   init/cleanup skeletons    map_resource(THR)                                  prep/submit, completion
   -ENODEV -> PIO            slave_config
```

D1–D3 only prepare: `write()` still uses PIO until D4, so each step can be loaded
and tested on its own.

### D1 — prepare the driver (`serial_d1.c`)

- `struct serial_dev` gets `dev`, `res` (UART physical address) and `tx_buf`
  (bounce buffer), needed by the DMA code outside `probe()`.
- `serial_write()` → `serial_write_pio()`; new `serial_write_dma()` that just calls
  the PIO path for now.
- Two `file_operations`, identical except `.write`.
- `serial_init_dma()` / `serial_cleanup_dma()` skeletons. In `probe()`:

| `serial_init_dma()` returns | Meaning | Action |
|---|---|---|
| `0` | DMA usable | `serial_fops_dma` |
| `-ENODEV` | no DMA for this UART (not an error) | `serial_fops_pio` |
| other | real error (e.g. `-EPROBE_DEFER`) | probe fails |

- Order: `serial_init_dma()` **before** `misc_register()` (the device file can be
  written as soon as it exists); in `remove()`, `misc_deregister()` **before**
  `serial_cleanup_dma()`. New `err_dma:` label in the probe error path.

### D2 — prepare the DMA controller (`serial_d2.c`)

```c
serial->txchan = dma_request_chan(serial->dev, "tx");                 /* (1) */
serial->fifo_dma_addr = dma_map_resource(serial->dev,
					 serial->res->start + UART_TX * 4,
					 4, DMA_TO_DEVICE, 0);                /* (2) */
txconf.direction = DMA_MEM_TO_DEV;                                     /* (3) */
txconf.dst_addr_width = DMA_SLAVE_BUSWIDTH_1_BYTE;
txconf.dst_addr = serial->fifo_dma_addr;
dmaengine_slave_config(serial->txchan, &txconf);
```

1. **Channel**: `"tx"` is looked up in DT `dma-names`; the matching `dmas` entry gives
   the controller (EDMA) and the request line. Returns an `ERR_PTR`, never NULL:
   `-ENODEV` (no `dmas`) or `-EPROBE_DEFER` (EDMA driver not ready yet). On error
   `txchan` is set back to NULL so that cleanup sees "no channel".
2. **Destination address**: the DMA controller needs a `dma_addr_t`, not the CPU
   virtual address in `serial->regs`. `dma_map_resource()` turns the THR physical
   address into one (equal values here, no IOMMU on AM335x).
3. **Device side only**: destination and width never change, they are set once.
   The memory side (buffer, length) is given per transfer in D4.

Error path and `serial_cleanup_dma()` undo in reverse order:
`dmaengine_terminate_sync()` (stop, wait for callbacks) → `dma_unmap_resource()` →
`dma_release_channel()`. Cleanup returns early when `txchan == NULL` (UART4).

### D3 — prepare the UART (`serial_d3.c`)

The EDMA is ready but nothing tells it when to move a byte. The UART must assert its
TX DMA request line:

```c
#define OMAP_UART_SCR_DMAMODE_CTL3	0x7	/* DMAMODECTL=1, DMAMODE2=3 (TX DMA) */
#define OMAP_UART_SCR_TX_TRIG_GRANU1	BIT(6)	/* TX trigger granularity: 1 byte */

reg_write(serial, OMAP_UART_SCR_DMAMODE_CTL3 | OMAP_UART_SCR_TX_TRIG_GRANU1,
	  UART_OMAP_SCR);                       /* end of serial_init_dma() */
reg_write(serial, 0, UART_OMAP_SCR);         /* serial_cleanup_dma() */
```

```
UART (D3): THR has room → DMA request ──▶ EDMA (D2): move 1 byte to THR
```

`SCR` is OMAP-specific (not in a plain 16550). Both sides must be configured.

### D4 — `write()` with DMA (`serial_d4.c`, `serial.c`)

New: `txongoing` (one DMA write at a time), `txcomplete` (`init_completion()` in
probe, before `misc_register()`), `serial_dma_tx_callback()`,
`serial_wait_tx_empty()`.

| # | Code | Why |
|---|---|---|
| 0 | `if (sz == 0) return 0;` | otherwise `len - 1` underflows |
| 1 | `txongoing` checked and set under the spinlock | `tx_buf` and `txchan` exist once. The transfer sleeps, so the spinlock only protects the flag; the flag is the real lock. A second writer gets `-EBUSY` |
| 2 | `copy_from_user()` into `tx_buf`, max 16 bytes | user memory is not physically contiguous and may be swapped out; short write, user space loops |
| 3 | `first = tx_buf[0]`; `len == 1` → PIO | OMAP UART quirk: the CPU must write the first byte to start the DMA requests |
| 4 | `dma_map_single(..., len, DMA_TO_DEVICE)` | gives a `dma_addr_t` and cleans the CPU cache (the DMA does not see the cache). From here the buffer belongs to the device |
| 5 | `prep(dma_addr + 1, len - 1)`, `reinit_completion`, callback, `submit`, `issue_pending`, then write `first` | memory side of the transfer. `reinit_completion` before starting; EDMA started before the UART is kicked |
| 6 | `wait_for_completion_timeout(1 s)`; on timeout `dmaengine_terminate_sync()` | the writer sleeps while the EDMA works. Stop the DMA **before** unmapping a buffer it may still read |
| 7 | `dma_unmap_single()` | buffer back to the CPU; same size and direction as the map |
| 8 | wait for `THRE`, `txcount += len - 1`, clear `txongoing` | DMA completion only means the last byte is in THR, not that it left the wire. The first byte was counted by `serial_write_char()` |

```
CPU   flag copy map prep submit issue write'H' | sleep ........................ | unmap THRE count
UART                                   send 'H' → req → send 'e' → req → ... → send '\n'
EDMA                           (ready)   move 'e' ─┘   move 'l' ... move '\n' → IRQ → callback → complete()
```

No `\n` → `\r\n` conversion on the DMA path: bytes are sent as they are.

The callback runs in atomic context (EDMA completion path): it only calls
`complete()`.

