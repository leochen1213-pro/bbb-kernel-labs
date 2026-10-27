// SPDX-License-Identifier: GPL-2.0
/*
 * ADXL345 3-axis accelerometer - own driver for the BeagleBone Black labs
 * Core: everything that does not depend on the bus
 *
 * Stage 3.1: spi_driver skeleton
 * Stage 3.2: read DEVID, refuse other chips
 * Stage 3.3: regmap, init sequence, standby on unbind
 * Stage 3.4: minimal IIO device, X/Y/Z raw + shared scale
 * Stage 3.5: write_raw (scale = range, sampling_frequency, calibbias),
 *            *_available, mutex
 * Experiment A: bug=1 drops the mutex around the scale (range) update
 * Stage 3.6: split into core + SPI + I2C bus drivers
 * Stage 3.7.1: single tap on INT1, threaded IRQ, atomic_t counters in
 *              debugfs
 * Experiments B/C/D: bug=3..6, interrupt handling mistakes
 * Stage 3.7.2: single tap as an IIO event, per-axis enable, threshold
 * Stage 3.7b: no IRQ -> poll INT_SOURCE from a delayed_work
 */
#include <linux/atomic.h>
#include <linux/bitops.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/iio/events.h>
#include <linux/iio/iio.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/random.h>
#include <linux/sched.h>
#include <linux/workqueue.h>
#include <linux/regmap.h>

#include "adxl345.h"		/* shared with the bus drivers */

/*
 * 0 = correct driver
 *              1 = no mutex around "range register + st->range", and a
 *                  random sleep between the two steps to widen the race
 *                  window
 *              2 = same sleep and logs as 1, but WITH the mutex: the
 *                  control that shows the lock closes that window
 * Experiments B/C/D:
 *              3 = B: the hard handler reads INT_SOURCE through regmap
 *                  (sleeps in hard IRQ context), once
 *              4 = C: no hard handler (NULL) and no IRQF_ONESHOT
 *              5 = D1: rising edge instead of the DT level-high trigger
 *              6 = D2: rising edge, and the thread "forgets" to read
 *                  INT_SOURCE once, so INT1 stays high
 */
static unsigned int bug;
module_param(bug, uint, 0444);
MODULE_PARM_DESC(bug, "0 correct, 1/2 exp A, 3 exp B, 4 exp C, 5/6 exp D");

/*
 * NEW (3.7b): polling period when there is no IRQ. Shorter = lower
 * latency, but one SPI/I2C read of INT_SOURCE per period even when
 * nothing happens.
 */
static unsigned int poll_ms = 20;
module_param(poll_ms, uint, 0444);
MODULE_PARM_DESC(poll_ms, "INT_SOURCE polling period in ms when there is no IRQ");

/*
 * NEW (3.7b): ignore the IRQ from DT and poll instead, to compare both
 * modes on the same chip without editing the DT.
 */
static bool force_poll;
module_param(force_poll, bool, 0444);
MODULE_PARM_DESC(force_poll, "poll INT_SOURCE even if an IRQ is available");

#define ADXL345_REG_DEVID	0x00
#define ADXL345_DEVID		0xE5

/*
 * tap detection. The chip compares |acceleration| on the
 * enabled axes with THRESH_TAP; a tap is a crossing shorter than DUR.
 */
#define ADXL345_REG_THRESH_TAP		0x1D	/* 62.5 mg/LSB */
#define ADXL345_THRESH_TAP_3G		0x30	/* 48 * 62.5 mg = 3 g */
#define ADXL345_REG_DUR			0x21	/* 625 us/LSB */
#define ADXL345_DUR_20MS		0x20	/* 32 * 625 us = 20 ms */
#define ADXL345_REG_TAP_AXES		0x2A
#define ADXL345_TAP_AXES_XYZ		GENMASK(2, 0)	/* X bit 2, Y 1, Z 0 */
/* IIO_MOD_X/Y/Z = 1/2/3 -> TAP_AXES bit 2/1/0 */
#define ADXL345_TAP_AXIS_BIT(mod)	BIT(IIO_MOD_Z - (mod))
/*
 * which axis took part in the last tap, same bit layout as
 * TAP_AXES. Plain status, reading it has no side effect.
 */
#define ADXL345_REG_ACT_TAP_STATUS	0x2B

/*
 * interrupt registers, same bit layout in all three:
 *   bit 7 DATA_READY, 6 SINGLE_TAP, 5 DOUBLE_TAP, 4 ACTIVITY,
 *   bit 3 INACTIVITY, 2 FREE_FALL, 1 WATERMARK, 0 OVERRUN
 * INT_ENABLE: 1 = source enabled
 * INT_MAP:    0 = routed to INT1, 1 = INT2 (we use INT1 only)
 * INT_SOURCE: 1 = happened; reading it clears the tap/activity bits
 */
#define ADXL345_REG_INT_ENABLE		0x2E
#define ADXL345_REG_INT_MAP		0x2F
#define ADXL345_INT_SINGLE_TAP		BIT(6)

/* offset registers, s8, 15.6 mg/LSB, added by the chip */
#define ADXL345_REG_OFSX		0x1E
#define ADXL345_REG_OFS(mod)		(ADXL345_REG_OFSX + (mod) - IIO_MOD_X)

/* registers used by the init sequence */
#define ADXL345_REG_BW_RATE		0x2C
#define ADXL345_BW_RATE_RATE_MASK	GENMASK(3, 0)
#define ADXL345_BW_RATE_100HZ		0x0A
#define ADXL345_REG_POWER_CTL		0x2D
#define ADXL345_POWER_CTL_MEASURE	BIT(3)
#define ADXL345_REG_DATA_FORMAT		0x31
#define ADXL345_DATA_FORMAT_RANGE_MASK	GENMASK(1, 0)

/* data registers, 16-bit little endian, X0 X1 Y0 Y1 Z0 Z1 (X0 in adxl345.h) */
#define ADXL345_REG_DATAY0		0x34
#define ADXL345_REG_DATAZ0		0x36

/*
 * FULL_RES is no longer set. In full resolution the LSB is
 * always 3.9 mg, so changing the range would not change the scale and
 * "write the scale" would mean nothing. In 10-bit mode the LSB doubles
 * with every range step, so scale <-> range is one to one:
 *   range  +-2 g   +-4 g   +-8 g   +-16 g
 *   LSB    3.9 mg  7.8 mg  15.6 mg 31.2 mg
 * 10-bit two's complement: sign bit = bit 9.
 * Default +-2 g keeps the 3.4 numbers (0.0383, Z ~ +245).
 */
#define ADXL345_DATA_SIGN_BIT		9

static const int leo_adxl345_scale_avail[] = {
	0,  38300,	/* +-2 g  (range bits 0) */
	0,  76600,	/* +-4 g  (range bits 1) */
	0, 153200,	/* +-8 g  (range bits 2) */
	0, 306400,	/* +-16 g (range bits 3) */
};

/*
 * output data rate = 3200 Hz / 2^(15 - code).
 * Codes 0x7..0xF = 12.5 .. 3200 Hz; index i <-> code 0x7 + i.
 */
#define ADXL345_ODR_FIRST_CODE		0x7
static const int leo_adxl345_odr_avail[] = {
	  12, 500000,
	  25,      0,
	  50,      0,
	 100,      0,
	 200,      0,
	 400,      0,
	 800,      0,
	1600,      0,
	3200,      0,
};

/*
 * This struct lives right after struct iio_dev in one allocation
 * (devm_iio_device_alloc), reached with iio_priv().
 */
struct leo_adxl345 {
	struct device *dev;
	struct regmap *regmap;

	/*
	 * lock protects the invariant
	 *   "range bits in DATA_FORMAT == st->range"
	 * and serializes every multi-step access to the chip from sysfs.
	 * regmap's own lock only covers one regmap_*() call at a time.
	 * A mutex (not a spinlock): SPI and I2C transfers sleep.
	 */
	struct mutex lock;
	unsigned int range;	/* cached range bits, 0..3 */

	/*
	 * written by the hard IRQ handler and the IRQ thread,
	 * read by debugfs. Each one is a single independent counter, so
	 * atomic_t is enough: no lock, usable in hard IRQ context, no torn
	 * or lost increments. (Two values that must stay consistent with
	 * each other would need a lock or a seqcount instead.)
	 */
	atomic_t irq_count;	/* hard handler runs */
	atomic_t tap_count;	/* SINGLE_TAP seen in INT_SOURCE */
	atomic_t none_count;	/* thread found no enabled source: IRQ_NONE */
	u8 last_int_source;	/* last INT_SOURCE value, for debugfs */

	/*
	 * timestamp taken in the hard handler, used by the
	 * thread (3.7.2 sends it with the IIO event). Written in hard IRQ,
	 * read in the thread of the same IRQ: IRQF_ONESHOT keeps the line
	 * masked until the thread returns, so they never overlap.
	 */
	s64 irq_ts;

	atomic_t exp_once;	/* exp B/D2: do the mistake only once */

	/*
	 * NEW (3.7b): no-IRQ fallback. The work runs in process context
	 * (a kworker), so it may sleep and use regmap like the IRQ thread.
	 */
	struct delayed_work poll_work;
	atomic_t poll_count;	/* polls done, like irq_count for the IRQ */
};

/*
 * One IIO channel per axis.
 *   modified + channel2 -> sysfs name in_accel_<x|y|z>_...
 *   address             -> first data register of the axis, used by read_raw
 *   info_mask_separate  -> one file per axis (raw, calibbias)
 *   info_mask_shared_by_type -> one file for all accel channels
 *   ..._available -> in_accel_scale_available etc.
 */
/*
 * the tap event, attached to each axis channel:
 *   in_accel_<x|y|z>_gesture_singletap_en   (mask_separate: one per axis,
 *                                            = that axis' TAP_AXES bit)
 *   in_accel_gesture_singletap_value        (mask_shared_by_type: one
 *                                            THRESH_TAP for all axes)
 * in /sys/bus/iio/devices/iio:deviceN/events/.
 */
static const struct iio_event_spec leo_adxl345_tap_event[] = {
	{
		.type = IIO_EV_TYPE_GESTURE,
		.dir = IIO_EV_DIR_SINGLETAP,
		.mask_separate = BIT(IIO_EV_INFO_ENABLE),
		.mask_shared_by_type = BIT(IIO_EV_INFO_VALUE),
	},
};

#define ADXL345_CHANNEL(reg, axis, ev, n_ev) {				\
	.type = IIO_ACCEL,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##axis,					\
	.address = reg,							\
	.event_spec = ev,						\
	.num_event_specs = n_ev,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |			\
			      BIT(IIO_CHAN_INFO_CALIBBIAS),		\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |		\
				    BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.info_mask_shared_by_type_available = BIT(IIO_CHAN_INFO_SCALE) | \
					      BIT(IIO_CHAN_INFO_SAMP_FREQ), \
}

/*
 * Each axis carries the tap event. NEW (3.7b): with or without an IRQ
 * (the event then comes from polling), so the 3.7.2 channel array
 * without events is gone.
 */
static const struct iio_chan_spec leo_adxl345_channels_ev[] = {
	ADXL345_CHANNEL(ADXL345_REG_DATAX0, X, leo_adxl345_tap_event,
			ARRAY_SIZE(leo_adxl345_tap_event)),
	ADXL345_CHANNEL(ADXL345_REG_DATAY0, Y, leo_adxl345_tap_event,
			ARRAY_SIZE(leo_adxl345_tap_event)),
	ADXL345_CHANNEL(ADXL345_REG_DATAZ0, Z, leo_adxl345_tap_event,
			ARRAY_SIZE(leo_adxl345_tap_event)),
};

/*
 * Called by the IIO core for every sysfs read of a channel attribute;
 * mask says which one.
 */
static int leo_adxl345_read_raw(struct iio_dev *indio_dev,
				struct iio_chan_spec const *chan,
				int *val, int *val2, long mask)
{
	struct leo_adxl345 *st = iio_priv(indio_dev);
	unsigned int regval;
	__le16 data;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		/*
		 * Both bytes of one axis in a single multi-byte read, so low
		 * and high byte belong to the same sample.
		 * On SPI thanks to the MB bit in read_flag_mask,
		 * on I2C the chip auto-increments by itself. regmap-spi and
		 * regmap-i2c both copy through their own buffers, so a stack
		 * buffer is fine here.
		 * Under the lock, so a raw value is never read in the middle
		 * of a range change.
		 */
		mutex_lock(&st->lock);
		ret = regmap_bulk_read(st->regmap, chan->address, &data,
				       sizeof(data));
		mutex_unlock(&st->lock);
		if (ret)
			return ret;

		*val = sign_extend32(le16_to_cpu(data), ADXL345_DATA_SIGN_BIT);
		return IIO_VAL_INT;

	case IIO_CHAN_INFO_SCALE:
		/* from the cached range, no SPI transfer */
		if (bug != 1)
			mutex_lock(&st->lock);
		*val = leo_adxl345_scale_avail[st->range * 2];
		*val2 = leo_adxl345_scale_avail[st->range * 2 + 1];
		if (bug != 1)
			mutex_unlock(&st->lock);
		return IIO_VAL_INT_PLUS_MICRO;

	case IIO_CHAN_INFO_SAMP_FREQ:
		/* one register, read straight from the chip */
		ret = regmap_read(st->regmap, ADXL345_REG_BW_RATE, &regval);
		if (ret)
			return ret;

		regval = (regval & ADXL345_BW_RATE_RATE_MASK) -
			 ADXL345_ODR_FIRST_CODE;
		if (regval >= ARRAY_SIZE(leo_adxl345_odr_avail) / 2)
			return -EINVAL;	/* a code we never write */

		*val = leo_adxl345_odr_avail[regval * 2];
		*val2 = leo_adxl345_odr_avail[regval * 2 + 1];
		return IIO_VAL_INT_PLUS_MICRO;

	case IIO_CHAN_INFO_CALIBBIAS:
		/* OFSx is a signed byte */
		ret = regmap_read(st->regmap, ADXL345_REG_OFS(chan->channel2),
				  &regval);
		if (ret)
			return ret;

		*val = sign_extend32(regval, 7);
		return IIO_VAL_INT;
	}

	return -EINVAL;
}

/*
 * find val.val2 in a {int, micro} table, return its index.
 * Only exact matches: user space writes one of the *_available strings.
 */
static int leo_adxl345_find(const int *tbl, int n, int val, int val2)
{
	int i;

	for (i = 0; i < n; i++)
		if (tbl[2 * i] == val && tbl[2 * i + 1] == val2)
			return i;

	return -EINVAL;
}

/*
 * sysfs writes. The IIO core parses the string with the
 * default format IIO_VAL_INT_PLUS_MICRO: "0.076600" -> 0, 76600 and
 * "-4" -> -4, 0.
 */
static int leo_adxl345_write_raw(struct iio_dev *indio_dev,
				 struct iio_chan_spec const *chan,
				 int val, int val2, long mask)
{
	struct leo_adxl345 *st = iio_priv(indio_dev);
	int i, ret;

	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		i = leo_adxl345_find(leo_adxl345_scale_avail,
				     ARRAY_SIZE(leo_adxl345_scale_avail) / 2,
				     val, val2);
		if (i < 0)
			return i;

		/*
		 * Two steps that must stay together: the register and the
		 * cached copy. Without the lock, two writers can interleave
		 * (A writes reg, B writes reg, B updates cache, A updates
		 * cache) and leave register and cache disagreeing for good:
		 * experiment A.
		 */
		if (bug != 1)
			mutex_lock(&st->lock);
		if (bug)			/* show the interleaving */
			dev_info(st->dev, "exp A: pid %d range %d -> register\n",
				 current->pid, i);
		ret = regmap_update_bits(st->regmap, ADXL345_REG_DATA_FORMAT,
					 ADXL345_DATA_FORMAT_RANGE_MASK, i);
		/*
		 * sleep between the two steps. Sleeping lets the
		 * scheduler run the other writer right here, even on this
		 * single-core CPU. The length is random (20-100 ms):
		 * - random: with a fixed length the writer that went to sleep
		 *   first also wakes up first, and the later cache update wins
		 *   (consistent end state);
		 * - long: the second shell writer is a forked subshell and
		 *   may start several ms after the first; with 1-5 ms the
		 *   window could close before it arrives (the dev_info lines
		 *   show whether the two writes really overlap).
		 */
		if (bug)
			msleep(20 + get_random_u32_below(80));
		if (!ret)
			st->range = i;
		if (bug)
			dev_info(st->dev, "exp A: pid %d range %d -> cache\n",
				 current->pid, i);
		if (bug != 1)
			mutex_unlock(&st->lock);
		return ret;

	case IIO_CHAN_INFO_SAMP_FREQ:
		i = leo_adxl345_find(leo_adxl345_odr_avail,
				     ARRAY_SIZE(leo_adxl345_odr_avail) / 2,
				     val, val2);
		if (i < 0)
			return i;

		/* one regmap call: regmap's own lock is enough */
		return regmap_update_bits(st->regmap, ADXL345_REG_BW_RATE,
					  ADXL345_BW_RATE_RATE_MASK,
					  ADXL345_ODR_FIRST_CODE + i);

	case IIO_CHAN_INFO_CALIBBIAS:
		if (val2 || val < S8_MIN || val > S8_MAX)
			return -EINVAL;

		return regmap_write(st->regmap,
				    ADXL345_REG_OFS(chan->channel2),
				    (u8)val);
	}

	return -EINVAL;
}

/*
 * backs the *_available files. IIO_AVAIL_LIST = a list of
 * values (IIO_AVAIL_RANGE would be min, step, max).
 */
static int leo_adxl345_read_avail(struct iio_dev *indio_dev,
				  struct iio_chan_spec const *chan,
				  const int **vals, int *type, int *length,
				  long mask)
{
	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		*vals = leo_adxl345_scale_avail;
		*length = ARRAY_SIZE(leo_adxl345_scale_avail);
		break;
	case IIO_CHAN_INFO_SAMP_FREQ:
		*vals = leo_adxl345_odr_avail;
		*length = ARRAY_SIZE(leo_adxl345_odr_avail);
		break;
	default:
		return -EINVAL;
	}

	*type = IIO_VAL_INT_PLUS_MICRO;
	return IIO_AVAIL_LIST;
}

/*
 * read in_accel_<axis>_gesture_singletap_en = the axis' bit
 * in TAP_AXES. Only single tap exists, so type/dir need no check here:
 * the IIO core only calls us for the event specs we declared.
 */
static int leo_adxl345_read_event_config(struct iio_dev *indio_dev,
					 const struct iio_chan_spec *chan,
					 enum iio_event_type type,
					 enum iio_event_direction dir)
{
	struct leo_adxl345 *st = iio_priv(indio_dev);
	unsigned int axes;
	int ret;

	ret = regmap_read(st->regmap, ADXL345_REG_TAP_AXES, &axes);
	if (ret)
		return ret;

	return !!(axes & ADXL345_TAP_AXIS_BIT(chan->channel2));
}

/*
 * enabling is two registers that must agree:
 *   TAP_AXES bit of this axis, and
 *   INT_ENABLE.SINGLE_TAP = "at least one axis enabled".
 * Two writers (x_en and z_en at the same time) could otherwise both read
 * TAP_AXES before either wrote INT_ENABLE: same kind of invariant as the
 * range cache in 3.5, same mutex.
 * (int state: 6.7 API; newer kernels pass bool.)
 */
static int leo_adxl345_write_event_config(struct iio_dev *indio_dev,
					  const struct iio_chan_spec *chan,
					  enum iio_event_type type,
					  enum iio_event_direction dir,
					  int state)
{
	struct leo_adxl345 *st = iio_priv(indio_dev);
	unsigned int bit = ADXL345_TAP_AXIS_BIT(chan->channel2);
	unsigned int axes;
	int ret;

	mutex_lock(&st->lock);
	ret = regmap_update_bits(st->regmap, ADXL345_REG_TAP_AXES, bit,
				 state ? bit : 0);
	if (ret)
		goto out;

	ret = regmap_read(st->regmap, ADXL345_REG_TAP_AXES, &axes);
	if (ret)
		goto out;

	ret = regmap_update_bits(st->regmap, ADXL345_REG_INT_ENABLE,
				 ADXL345_INT_SINGLE_TAP,
				 (axes & ADXL345_TAP_AXES_XYZ) ?
				 ADXL345_INT_SINGLE_TAP : 0);
out:
	mutex_unlock(&st->lock);
	return ret;
}

/*
 * in_accel_gesture_singletap_value = THRESH_TAP in register
 * units (62.5 mg/LSB, 0x30 = 3 g). 0 is refused: the datasheet warns it
 * may give undesirable behaviour (every sample would be a tap).
 */
static int leo_adxl345_read_event_value(struct iio_dev *indio_dev,
					const struct iio_chan_spec *chan,
					enum iio_event_type type,
					enum iio_event_direction dir,
					enum iio_event_info info,
					int *val, int *val2)
{
	struct leo_adxl345 *st = iio_priv(indio_dev);
	unsigned int regval;
	int ret;

	if (info != IIO_EV_INFO_VALUE)
		return -EINVAL;

	ret = regmap_read(st->regmap, ADXL345_REG_THRESH_TAP, &regval);
	if (ret)
		return ret;

	*val = regval;
	return IIO_VAL_INT;
}

static int leo_adxl345_write_event_value(struct iio_dev *indio_dev,
					 const struct iio_chan_spec *chan,
					 enum iio_event_type type,
					 enum iio_event_direction dir,
					 enum iio_event_info info,
					 int val, int val2)
{
	struct leo_adxl345 *st = iio_priv(indio_dev);

	if (info != IIO_EV_INFO_VALUE || val2 || val < 1 || val > U8_MAX)
		return -EINVAL;

	return regmap_write(st->regmap, ADXL345_REG_THRESH_TAP, val);
}

/* the callbacks of this IIO device */
static const struct iio_info leo_adxl345_info = {
	.read_raw = leo_adxl345_read_raw,
	.write_raw = leo_adxl345_write_raw,
	.read_avail = leo_adxl345_read_avail,
	.read_event_config = leo_adxl345_read_event_config,
	.write_event_config = leo_adxl345_write_event_config,
	.read_event_value = leo_adxl345_read_event_value,
	.write_event_value = leo_adxl345_write_event_value,
};

/*
 * devm action, runs when the device is unbound (rmmod) and before devm
 * destroys the regmap (devm releases in reverse order of registration,
 * and the bus driver created the regmap first).
 */
static void leo_adxl345_standby(void *data)
{
	struct leo_adxl345 *st = data;

	regmap_write(st->regmap, ADXL345_REG_POWER_CTL, 0);
	dev_info(st->dev, "standby\n");
}

/*
 * hard IRQ handler. Hard IRQ context: interrupts off on this
 * CPU, must not sleep, so no regmap (SPI/I2C transfers sleep). Only take
 * the timestamp as close to the event as possible and wake the thread.
 */
static irqreturn_t leo_adxl345_irq(int irq, void *dev_id)
{
	struct iio_dev *indio_dev = dev_id;
	struct leo_adxl345 *st = iio_priv(indio_dev);

	st->irq_ts = iio_get_time_ns(indio_dev);
	atomic_inc(&st->irq_count);

	/*
	 * exp B: what the thread is for. regmap over SPI takes a
	 * mutex and waits for the transfer: both may sleep, and we are in
	 * hard IRQ context (interrupts off, no task to put to sleep).
	 * CONFIG_DEBUG_ATOMIC_SLEEP reports it; if the transfer really
	 * has to wait, the board can hang. Only the first IRQ does it.
	 */
	if (bug == 3 && !atomic_xchg(&st->exp_once, 1)) {
		unsigned int src;

		regmap_read(st->regmap, ADXL345_REG_INT_SOURCE, &src);
	}

	return IRQ_WAKE_THREAD;
}

/*
 * IRQ thread, process context (irq/47-...), may sleep.
 * Reading INT_SOURCE tells what happened AND clears it, which drops the
 * INT1 pin; only then may the kernel unmask the level IRQ (ONESHOT does
 * that when we return).
 */
/*
 * NEW (3.7b): what the IRQ thread used to do, shared with the polling
 * work: read INT_SOURCE (clears it), push the tap event(s) with the given
 * timestamp. Returns IRQ_HANDLED if a tap was found, IRQ_NONE otherwise
 * (the caller decides what that means). Process context only.
 */
static irqreturn_t leo_adxl345_handle_int(struct iio_dev *indio_dev, s64 ts)
{
	struct leo_adxl345 *st = iio_priv(indio_dev);
	unsigned int src;
	unsigned int axes;
	int mod;

	if (regmap_read(st->regmap, ADXL345_REG_INT_SOURCE, &src))
		return IRQ_NONE;

	st->last_int_source = src;

	if (!(src & ADXL345_INT_SINGLE_TAP))
		return IRQ_NONE;

	atomic_inc(&st->tap_count);

	/*
	 * tell user space. The event code packs channel type,
	 * modifier (which axis), event type and direction into 64 bits;
	 * iio_push_event() queues it with the hard-IRQ timestamp into the
	 * event FIFO that /dev/iio:deviceN's event fd reads from
	 * (iio_event_monitor). It does not sleep.
	 * ACT_TAP_STATUS says which axis took part; if none is set, report
	 * "any axis".
	 */
	if (regmap_read(st->regmap, ADXL345_REG_ACT_TAP_STATUS, &axes))
		axes = 0;
	axes &= ADXL345_TAP_AXES_XYZ;

	if (!axes)
		iio_push_event(indio_dev,
			       IIO_MOD_EVENT_CODE(IIO_ACCEL, 0,
						  IIO_MOD_X_OR_Y_OR_Z,
						  IIO_EV_TYPE_GESTURE,
						  IIO_EV_DIR_SINGLETAP),
			       ts);
	for (mod = IIO_MOD_X; mod <= IIO_MOD_Z; mod++)
		if (axes & ADXL345_TAP_AXIS_BIT(mod))
			iio_push_event(indio_dev,
				       IIO_MOD_EVENT_CODE(IIO_ACCEL, 0, mod,
							  IIO_EV_TYPE_GESTURE,
							  IIO_EV_DIR_SINGLETAP),
				       ts);

	/* was dev_info; now the event carries it */
	dev_dbg(st->dev, "tap (INT_SOURCE 0x%02x, ACT_TAP_STATUS 0x%02x)\n",
		src, axes);

	return IRQ_HANDLED;
}

/*
 * IRQ thread, process context (irq/47-...), may sleep.
 * NEW (3.7b): the work itself moved to leo_adxl345_handle_int(); the
 * thread keeps what only makes sense for a real interrupt: the hard-IRQ
 * timestamp, the none_count for IRQ_NONE, and experiment D2.
 */
static irqreturn_t leo_adxl345_irq_thread(int irq, void *dev_id)
{
	struct iio_dev *indio_dev = dev_id;
	struct leo_adxl345 *st = iio_priv(indio_dev);
	irqreturn_t ret;

	/*
	 * exp D2: return without reading INT_SOURCE once. The tap bit
	 * stays set, so INT1 stays high. With a level trigger the IRQ would
	 * come right back; with an edge trigger no new edge ever comes.
	 */
	if (bug == 6 && !atomic_xchg(&st->exp_once, 1)) {
		dev_info(st->dev, "exp D2: INT_SOURCE not read, INT1 stays high\n");
		return IRQ_HANDLED;
	}

	/* IRQ_NONE also lets the spurious IRQ detector act */
	ret = leo_adxl345_handle_int(indio_dev, st->irq_ts);
	if (ret == IRQ_NONE)
		atomic_inc(&st->none_count);

	return ret;
}

/*
 * NEW (3.7b): the polling work. Process context (kworker), so regmap is
 * fine. It re-queues itself; cancel_delayed_work_sync() on unbind copes
 * with that (it blocks re-queueing while it waits).
 * The timestamp is the poll time: up to poll_ms after the real tap.
 * A tap and the ringing after it are merged into one per poll, since
 * INT_SOURCE only holds one SINGLE_TAP bit until it is read.
 */
static void leo_adxl345_poll_work(struct work_struct *work)
{
	struct leo_adxl345 *st = container_of(to_delayed_work(work),
					      struct leo_adxl345, poll_work);
	struct iio_dev *indio_dev = dev_get_drvdata(st->dev);

	atomic_inc(&st->poll_count);
	leo_adxl345_handle_int(indio_dev, iio_get_time_ns(indio_dev));

	schedule_delayed_work(&st->poll_work, msecs_to_jiffies(poll_ms));
}

/* NEW (3.7b): devm action, stop polling before the IIO device goes */
static void leo_adxl345_poll_stop(void *data)
{
	struct leo_adxl345 *st = data;

	cancel_delayed_work_sync(&st->poll_work);
}

/* tap parameters and routing, done in standby by setup() */
static int leo_adxl345_setup_tap(struct leo_adxl345 *st)
{
	int ret;

	ret = regmap_write(st->regmap, ADXL345_REG_THRESH_TAP,
			   ADXL345_THRESH_TAP_3G);
	if (ret)
		return ret;

	ret = regmap_write(st->regmap, ADXL345_REG_DUR, ADXL345_DUR_20MS);
	if (ret)
		return ret;

	/*
	 * all axes off. IIO events start disabled; user space
	 * turns them on with in_accel_<axis>_gesture_singletap_en.
	 */
	ret = regmap_write(st->regmap, ADXL345_REG_TAP_AXES, 0);
	if (ret)
		return ret;

	/* every source to INT1, none enabled yet (enabled after request_irq) */
	ret = regmap_write(st->regmap, ADXL345_REG_INT_MAP, 0);
	if (ret)
		return ret;

	return regmap_write(st->regmap, ADXL345_REG_INT_ENABLE, 0);
}

/*
 * devm action, registered right after the chip interrupt is
 * enabled. Unbind runs it BEFORE devm frees the IRQ (reverse order), so
 * the chip stops asserting INT1 before the handler goes away.
 */
static void leo_adxl345_int_disable(void *data)
{
	struct leo_adxl345 *st = data;

	regmap_write(st->regmap, ADXL345_REG_INT_ENABLE, 0);
}

/* devm action for the debugfs directory */
static void leo_adxl345_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

/*
 * /sys/kernel/debug/leo-adxl345-<bus device>/
 * One directory per chip (two chips: spi1.0 and 1-0053 in 3.6).
 */
static int leo_adxl345_debugfs_init(struct leo_adxl345 *st)
{
	struct dentry *dir;
	char name[48];

	snprintf(name, sizeof(name), "leo-adxl345-%s", dev_name(st->dev));
	dir = debugfs_create_dir(name, NULL);

	debugfs_create_atomic_t("irq_count", 0444, dir, &st->irq_count);
	debugfs_create_atomic_t("tap_count", 0444, dir, &st->tap_count);
	debugfs_create_atomic_t("none_count", 0444, dir, &st->none_count);
	debugfs_create_atomic_t("poll_count", 0444, dir, &st->poll_count);	/* NEW (3.7b) */
	debugfs_create_x8("last_int_source", 0444, dir, &st->last_int_source);

	return devm_add_action_or_reset(st->dev, leo_adxl345_debugfs_remove,
					dir);
}

/*
 * Order matters, like the UART in the interrupts lab:
 *   1. clear anything pending (read INT_SOURCE), chip sources still off
 *   2. request the IRQ (handler ready)
 *   3. only then enable the source in the chip
 *      step 3 now happens later, from user space
 *      (write_event_config), after the IIO device is registered
 * Trigger type (level high) comes from DT; we only add IRQF_ONESHOT:
 * keep the line masked until the thread has cleared INT_SOURCE,
 * otherwise a level IRQ would fire again as soon as the hard handler
 * returns. A thread without ONESHOT is also refused for a level IRQ
 * whose primary handler is the default one (experiment C).
 */
static int leo_adxl345_irq_init(struct iio_dev *indio_dev, int irq)
{
	struct leo_adxl345 *st = iio_priv(indio_dev);
	irq_handler_t hard = leo_adxl345_irq;	/* exp C/D */
	unsigned long flags = IRQF_ONESHOT;	/* exp C/D */
	unsigned int src;
	int ret;

	ret = regmap_read(st->regmap, ADXL345_REG_INT_SOURCE, &src);
	if (ret)
		return ret;

	/*
	 * exp C: primary handler NULL = the kernel's default one, which
	 * only returns IRQ_WAKE_THREAD and cannot quiet the chip. Without
	 * ONESHOT a level IRQ would storm, so __setup_irq() refuses it.
	 */
	if (bug == 4) {
		hard = NULL;
		flags = 0;
	}

	/*
	 * exp D: a trigger flag here overrides the type from DT
	 * (level high). It stays set on the IRQ after the module is
	 * removed: reboot after experiment D.
	 */
	if (bug == 5 || bug == 6)
		flags |= IRQF_TRIGGER_RISING;

	ret = devm_request_threaded_irq(st->dev, irq,
					hard, leo_adxl345_irq_thread,
					flags, dev_name(st->dev),
					indio_dev);
	if (ret)
		return dev_err_probe(st->dev, ret, "cannot request IRQ %d\n", irq);

	/*
	 * the source is no longer enabled here but by
	 * write_event_config(); still register the undo, since user space
	 * may have enabled it by the time we unbind.
	 */
	return devm_add_action_or_reset(st->dev, leo_adxl345_int_disable, st);
}

/*
 * POWER_CTL = 0 (standby) first: the datasheet recommends configuring
 * the device in standby, then enabling measurement last.
 * DATA_FORMAT = +-2 g, 10-bit (FULL_RES off, see above),
 * and the cached range starts in sync with it.
 * OFSX/Y/Z are not touched: they reset to 0 at power-up and keep what
 * user space wrote while the chip stays powered.
 */
static int leo_adxl345_setup(struct leo_adxl345 *st)
{
	int ret;

	ret = regmap_write(st->regmap, ADXL345_REG_POWER_CTL, 0);
	if (ret)
		return ret;

	st->range = 0;
	ret = regmap_write(st->regmap, ADXL345_REG_DATA_FORMAT, st->range);
	if (ret)
		return ret;

	ret = regmap_write(st->regmap, ADXL345_REG_BW_RATE,
			   ADXL345_BW_RATE_100HZ);
	if (ret)
		return ret;

	ret = leo_adxl345_setup_tap(st);
	if (ret)
		return ret;

	return regmap_write(st->regmap, ADXL345_REG_POWER_CTL,
			    ADXL345_POWER_CTL_MEASURE);
}

/*
 * The bus-independent part of probe, called by the SPI and I2C
 * drivers once they have built a regmap for their bus. The core only
 * needs three things: a struct device (devm, logs), the regmap and the
 * Linux IRQ number (used from 3.7, 0 when DT has none).
 */
int leo_adxl345_core_probe(struct device *dev, struct regmap *regmap, int irq)
{
	struct iio_dev *indio_dev;
	struct leo_adxl345 *st;
	unsigned int devid;	/* regmap values are unsigned int */
	int ret;

	if (force_poll)		/* NEW (3.7b) */
		irq = 0;

	/* one allocation holds the iio_dev and our state behind it */
	indio_dev = devm_iio_device_alloc(dev, sizeof(*st));
	if (!indio_dev)
		return -ENOMEM;

	st = iio_priv(indio_dev);
	st->dev = dev;
	st->regmap = regmap;		/* built by the bus driver */
	mutex_init(&st->lock);		/* before anyone can use it */
	atomic_set(&st->irq_count, 0);
	atomic_set(&st->tap_count, 0);
	atomic_set(&st->none_count, 0);
	atomic_set(&st->exp_once, 0);	/* exp B/D2 */
	atomic_set(&st->poll_count, 0);	/* NEW (3.7b) */
	INIT_DELAYED_WORK(&st->poll_work, leo_adxl345_poll_work);	/* NEW (3.7b) */
	dev_set_drvdata(dev, indio_dev);

	/*
	 * Reading a known value is the only way to know something is really
	 * there on SPI (no ACK); on I2C a missing chip already fails here
	 * with -ENXIO / -EREMOTEIO (NACK).
	 */
	ret = regmap_read(st->regmap, ADXL345_REG_DEVID, &devid);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read DEVID\n");

	if (devid != ADXL345_DEVID)
		return dev_err_probe(dev, -ENODEV,
				     "DEVID 0x%02x, expected 0x%02x\n",
				     devid, ADXL345_DEVID);

	ret = leo_adxl345_setup(st);
	if (ret)
		return dev_err_probe(dev, ret, "init sequence failed\n");

	/*
	 * Register the undo right after the do. If adding the action fails,
	 * _or_reset runs it immediately, so the chip never stays in
	 * measurement mode without an owner.
	 */
	ret = devm_add_action_or_reset(dev, leo_adxl345_standby, st);
	if (ret)
		return ret;

	/* counters visible before the first interrupt */
	ret = leo_adxl345_debugfs_init(st);
	if (ret)
		return ret;

	/*
	 * INT1 is optional. No "interrupts" in DT, or an I2C device created
	 * with new_device, gives irq 0.
	 * NEW (3.7b): then tap still works, by polling (started below, once
	 * the IIO device exists). The chip source is enabled by
	 * write_event_config() as with an IRQ, so register the same undo.
	 */
	if (irq > 0) {
		ret = leo_adxl345_irq_init(indio_dev, irq);
		if (ret)
			return ret;
	} else {
		ret = devm_add_action_or_reset(dev, leo_adxl345_int_disable, st);
		if (ret)
			return ret;
	}

	/* describe the IIO device */
	indio_dev->name = "leo-adxl345";
	indio_dev->info = &leo_adxl345_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	/* NEW (3.7b): events with or without IRQ */
	indio_dev->channels = leo_adxl345_channels_ev;
	indio_dev->num_channels = ARRAY_SIZE(leo_adxl345_channels_ev);

	/*
	 * Register LAST. From here user space can call read_raw/write_raw,
	 * so the chip must already be set up. devm unregisters it first of
	 * the devm resources on unbind.
	 * Unbind order (reverse of the above):
	 *   IRQ:     IIO unregister -> INT_ENABLE = 0 -> free IRQ
	 *   NEW (3.7b) polling: stop polling -> IIO unregister -> INT_ENABLE = 0
	 *   then: debugfs removed -> standby -> iio_dev/state freed
	 *   -> regmap (bus driver, first in)
	 */
	ret = devm_iio_device_register(dev, indio_dev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register IIO device\n");

	/*
	 * NEW (3.7b): start polling after the IIO device exists (the work
	 * pushes events), and register the stop right after the start, so
	 * unbind stops it FIRST, before the IIO device is unregistered.
	 */
	if (irq <= 0) {
		schedule_delayed_work(&st->poll_work, msecs_to_jiffies(poll_ms));
		ret = devm_add_action_or_reset(dev, leo_adxl345_poll_stop, st);
		if (ret)
			return ret;
	}

	if (irq > 0)
		dev_info(dev, "ADXL345 found (DEVID 0x%02x), +-2 g, 100 Hz, irq %d, bug=%u\n",
			 devid, irq, bug);
	else	/* NEW (3.7b) */
		dev_info(dev, "ADXL345 found (DEVID 0x%02x), +-2 g, 100 Hz, polling every %u ms\n",
			 devid, poll_ms);

	return 0;
}
/*
 * Export for the bus modules only, in a symbol namespace.
 * A module must say MODULE_IMPORT_NS(LEO_ADXL345) to link against it,
 * so the symbol does not leak into the global kernel namespace.
 */
EXPORT_SYMBOL_NS_GPL(leo_adxl345_core_probe, LEO_ADXL345);

MODULE_AUTHOR("Leo <leochen1213@gmail.com>");
MODULE_DESCRIPTION("ADXL345 accelerometer core (BBB labs, stage 3.7b)");
MODULE_LICENSE("GPL");
