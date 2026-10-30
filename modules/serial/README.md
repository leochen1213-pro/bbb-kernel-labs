# serial — UART driver built up through the Bootlin labs

One platform driver for the AM335x UART2/UART4 (`bootlin,serial`),
extended lab by lab. Each folder keeps one file per step.

| Step | Folder | Topic |
|---|---|---|
| 1 | `01-iomem` | Platform driver, I/O memory, send "Hello" on UART2 |
| 2 | `02-misc` | Misc device `/dev/serial-<addr>`, `write()`, counters |
| 3 | `03-irq` | RX interrupt, wait queue, blocking `read()` (UART2 TX → UART4 RX loopback) |
| 4 | `04-locking` | Spinlock / mutex, lockdep and `DEBUG_ATOMIC_SLEEP` experiments |
| 5 | `05-dma` | TX through EDMA (D1–D4) |
| 6 | `06-debug` | Dynamic debug, debugfs counters |
| 7 | `07-bh` | Extra: tasklet vs workqueue, `spin_lock_bh` |
| 8 | `08-mmap` | Extra: mmap a register page, a kernel buffer, `.fault` |

Wiring: UART2 TX P9_21 → UART4 RX P9_11.
