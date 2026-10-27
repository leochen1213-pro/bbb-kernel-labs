// SPDX-License-Identifier: GPL-2.0
/*
 * ssd1306 - minimal driver for SSD1306 I2C OLEDs (128x32 and 128x64)
 *
 * Step 3.3: per-device state in struct ssd1306, a misc device /dev/oled,
 *           write() takes exactly one frame (SSD1306 page format:
 *           fb[page * 128 + x], bit y % 8, bit 0 at the top).
 *
 * Step 4.0.3 (NEW): panel height comes from DT ("solomon,height", default 32),
 *           so a 128x64 panel on I2C2 and a 128x32 one on I2C1 can be
 *           driven at the same time; each gets /dev/oled-<bus>-<addr>.
 *
 * Every I2C write starts with a control byte:
 *   0x00 = the rest are commands, 0x40 = the rest are GDDRAM data.
 *
 * If writes are ACKed but the panel stays dark, power-cycle the module:
 * its RC reset sometimes leaves the controller in a bad state.
 */
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>	/* NEW: device_property_read_u32() */
#include <linux/string.h>
#include <linux/uaccess.h>

#define SSD1306_CTRL_CMD	0x00
#define SSD1306_CTRL_DATA	0x40

#define SSD1306_DISPLAY_OFF	0xAE
#define SSD1306_DISPLAY_ON	0xAF

#define SSD1306_WIDTH		128
#define SSD1306_DEFAULT_HEIGHT	32	/* NEW: used when DT has no solomon,height */

struct ssd1306 {
	struct i2c_client *client;
	struct miscdevice misc;
	/*
	 * Serialises frame transfers: one writer at a time owns buf[] and
	 * the controller's address pointer (window command + data must not
	 * interleave with another writer's). A mutex, not a spinlock:
	 * copy_from_user() and i2c_master_send() both sleep.
	 */
	struct mutex lock;
	/* NEW: panel geometry is per device, filled once in probe */
	u32 height;		/* 32 or 64 */
	unsigned int pages;	/* height / 8 */
	size_t fb_size;		/* SSD1306_WIDTH * pages: 512 or 1024 */
	u8 *buf;		/* NEW: control byte + one frame, devm-allocated */
};

/* i2c_master_send() returns the byte count; turn a short write into -EIO */
static int ssd1306_send(struct i2c_client *client, const u8 *buf, int len)
{
	int ret = i2c_master_send(client, buf, len);

	if (ret < 0)
		return ret;
	return ret == len ? 0 : -EIO;
}

static int ssd1306_cmd(struct i2c_client *client, u8 cmd)
{
	u8 buf[2] = { SSD1306_CTRL_CMD, cmd };

	return ssd1306_send(client, buf, sizeof(buf));
}

/*
 * Same sequence as tools/oled_init.sh, minus the final DISPLAY_ON:
 * we clear GDDRAM first so the random power-on content never shows.
 */
static int ssd1306_init_hw(struct ssd1306 *oled)
{
	/*
	 * NEW: no longer a static const table - two bytes depend on the
	 * panel. A local array may use run-time values in its initialiser.
	 */
	const u8 seq[] = {
		SSD1306_CTRL_CMD,
		SSD1306_DISPLAY_OFF,
		0xD5, 0x80,		/* clock divide / oscillator */
		0xA8, oled->height - 1,	/* NEW: multiplex = rows driven - 1 */
		0xD3, 0x00,		/* display offset */
		0x40,			/* start line 0 */
		0x8D, 0x14,		/* charge pump on (takes effect at DISPLAY_ON) */
		0x20, 0x00,		/* horizontal addressing */
		0xA1,			/* segment remap */
		0xC8,			/* COM scan reversed */
		/*
		 * NEW: COM pin wiring differs by panel. 128x64 glass is wired
		 * alternative (COM0-31 and COM32-63 interleaved) -> 0x12;
		 * 128x32 glass is sequential -> 0x02.
		 */
		0xDA, oled->height == 64 ? 0x12 : 0x02,
		0x81, 0x8F,		/* contrast */
		0xD9, 0xF1,		/* pre-charge */
		0xDB, 0x40,		/* VCOMH */
		0xA4,			/* follow RAM */
		0xA6,			/* normal (not inverted) */
		0x2E,			/* scroll off */
	};

	return ssd1306_send(oled->client, seq, sizeof(seq));
}

/* Send buf[] to GDDRAM. Caller holds oled->lock (or has no concurrency yet). */
static int ssd1306_flush(struct ssd1306 *oled)
{
	/* NEW: column 0..127, page 0..pages-1; resets the pointer to (0, 0) */
	const u8 window[] = {
		SSD1306_CTRL_CMD,
		0x21, 0x00, SSD1306_WIDTH - 1,
		0x22, 0x00, oled->pages - 1,
	};
	int ret;

	ret = ssd1306_send(oled->client, window, sizeof(window));
	if (ret)
		return ret;

	oled->buf[0] = SSD1306_CTRL_DATA;
	/* NEW: buf is a pointer now, so sizeof() would give 4 - use fb_size */
	return ssd1306_send(oled->client, oled->buf, 1 + oled->fb_size);
}

static ssize_t ssd1306_write(struct file *file, const char __user *ubuf,
			     size_t count, loff_t *ppos)
{
	/* misc core sets private_data to our struct miscdevice on open */
	struct ssd1306 *oled = container_of(file->private_data,
					    struct ssd1306, misc);
	int ret;

	/* NEW: one whole frame of *this* panel per write() (512 or 1024) */
	if (count != oled->fb_size)
		return -EINVAL;

	if (mutex_lock_interruptible(&oled->lock))
		return -ERESTARTSYS;

	/* Sleeping here is fine: we hold a mutex, not a spinlock */
	if (copy_from_user(&oled->buf[1], ubuf, oled->fb_size)) {
		ret = -EFAULT;
		goto out;
	}

	ret = ssd1306_flush(oled);
out:
	mutex_unlock(&oled->lock);
	return ret ? ret : count;
}

static const struct file_operations ssd1306_fops = {
	.owner = THIS_MODULE,	/* rmmod is refused while the node is open */
	.write = ssd1306_write,
};

static int ssd1306_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ssd1306 *oled;
	ktime_t t0;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return dev_err_probe(dev, -EOPNOTSUPP,
				     "adapter does not support plain I2C\n");

	oled = devm_kzalloc(dev, sizeof(*oled), GFP_KERNEL);
	if (!oled)
		return -ENOMEM;

	/*
	 * NEW: geometry from firmware. device_property_*() works for DT and
	 * ACPI alike; an absent property is not an error (0.91" node).
	 */
	if (device_property_read_u32(dev, "solomon,height", &oled->height))
		oled->height = SSD1306_DEFAULT_HEIGHT;
	if (oled->height != 32 && oled->height != 64)
		return dev_err_probe(dev, -EINVAL, "unsupported height %u\n",
				     oled->height);
	oled->pages = oled->height / 8;
	oled->fb_size = SSD1306_WIDTH * oled->pages;

	/* NEW: zeroed, so the first flush clears GDDRAM */
	oled->buf = devm_kzalloc(dev, 1 + oled->fb_size, GFP_KERNEL);
	if (!oled->buf)
		return -ENOMEM;

	oled->client = client;
	mutex_init(&oled->lock);
	i2c_set_clientdata(client, oled);

	ret = ssd1306_init_hw(oled);
	if (ret)
		return dev_err_probe(dev, ret, "init sequence failed\n");

	t0 = ktime_get();
	ret = ssd1306_flush(oled);
	if (ret)
		return dev_err_probe(dev, ret, "clearing GDDRAM failed\n");
	dev_info(dev, "%zu-byte frame took %lld us\n",
		 1 + oled->fb_size, ktime_us_delta(ktime_get(), t0));

	ret = ssd1306_cmd(client, SSD1306_DISPLAY_ON);
	if (ret)
		return dev_err_probe(dev, ret, "display on failed\n");

	/*
	 * NEW: one node per panel. Two panels both named "oled" would make
	 * the second misc_register() fail with -EBUSY. Bus number + address
	 * is unique and stable across reboots (bus numbers come from DT
	 * aliases), e.g. /dev/oled-2-3c.
	 */
	oled->misc.name = devm_kasprintf(dev, GFP_KERNEL, "oled-%d-%02x",
					 i2c_adapter_id(client->adapter),
					 client->addr);
	if (!oled->misc.name)
		return -ENOMEM;

	/* Last: user space can reach us only once the hardware is ready */
	oled->misc.minor = MISC_DYNAMIC_MINOR;
	oled->misc.fops = &ssd1306_fops;
	oled->misc.parent = dev;
	ret = misc_register(&oled->misc);
	if (ret) {
		ssd1306_cmd(client, SSD1306_DISPLAY_OFF);
		return dev_err_probe(dev, ret, "misc_register failed\n");
	}

	dev_info(dev, "%dx%u display on, /dev/%s ready\n",
		 SSD1306_WIDTH, oled->height, oled->misc.name);
	return 0;
}

static void ssd1306_remove(struct i2c_client *client)
{
	struct ssd1306 *oled = i2c_get_clientdata(client);

	/* First: no new open() can reach us */
	misc_deregister(&oled->misc);

	/* Wait for an in-flight frame, then turn the panel off */
	mutex_lock(&oled->lock);
	if (ssd1306_cmd(client, SSD1306_DISPLAY_OFF))
		dev_warn(&client->dev, "display off failed\n");
	else
		dev_info(&client->dev, "display off\n");
	mutex_unlock(&oled->lock);

	mutex_destroy(&oled->lock);
	/* oled, buf and the misc name are freed by devm after remove() */
}

static const struct of_device_id ssd1306_of_match[] = {
	{ .compatible = "leo,ssd1306" },
	{ }
};
MODULE_DEVICE_TABLE(of, ssd1306_of_match);

static struct i2c_driver ssd1306_driver = {
	.driver = {
		.name = "leo-ssd1306",
		.of_match_table = ssd1306_of_match,
	},
	.probe = ssd1306_probe,
	.remove = ssd1306_remove,
};
module_i2c_driver(ssd1306_driver);

MODULE_AUTHOR("Leo Chen");
MODULE_DESCRIPTION("Minimal SSD1306 I2C OLED driver (128x32 / 128x64)");
MODULE_LICENSE("GPL");
