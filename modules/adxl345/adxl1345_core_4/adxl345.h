/* SPDX-License-Identifier: GPL-2.0 */
/*
 * ADXL345 - what the core shares with the SPI and I2C bus drivers
 */
#ifndef _LEO_ADXL345_H
#define _LEO_ADXL345_H

#include <linux/types.h>

struct device;
struct regmap;

/* NEW (3.7.1): registers the regmap configs need to know about */
#define ADXL345_REG_INT_SOURCE	0x30
#define ADXL345_REG_DATAX0	0x32
#define ADXL345_REG_DATAZ1	0x37

/* last register (FIFO_STATUS), used by both regmap configs */
#define ADXL345_REG_MAX		0x39

/*
 * NEW (3.7.1): registers whose READ has a side effect. regmap never reads
 * them on its own (debugfs "registers" dump, cache sync); explicit
 * regmap_read()/regmap_bulk_read() calls still work.
 *   INT_SOURCE  reading it clears the tap / activity / free-fall bits
 *               (and releases the INT pin)
 *   DATAX0..Z1  reading them clears DATA_READY and, in FIFO mode,
 *               pops one FIFO entry (3.8, 3.9)
 * static inline: both bus drivers put its address in their const
 * regmap_config.
 */
static inline bool leo_adxl345_precious_reg(struct device *dev,
					    unsigned int reg)
{
	return reg == ADXL345_REG_INT_SOURCE ||
	       (reg >= ADXL345_REG_DATAX0 && reg <= ADXL345_REG_DATAZ1);
}

int leo_adxl345_core_probe(struct device *dev, struct regmap *regmap, int irq);

#endif /* _LEO_ADXL345_H */
