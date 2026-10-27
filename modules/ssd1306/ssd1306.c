// SPDX-License-Identifier: GPL-2.0
/*
 * ssd1306 - minimal driver for a 128x32 SSD1306 I2C OLED
 *
 * Step 3.3: per-device state in struct ssd1306, a misc device /dev/oled,
 *           write() takes exactly one 512-byte frame (SSD1306 page format:
 *           fb[page * 128 + x], bit y % 8, bit 0 at the top).
 * Step 3.4: sysfs attributes in /sys/class/misc/oled/:
 *             contrast  0..255  (0x81 xx)
 *             invert    0/1     (0xA6 / 0xA7)
 *             display   0/1     (0xAE / 0xAF, GDDRAM is kept while off)
 *           The chip's settings cannot be read back reliably, so the driver
 *           caches them and show() returns the cached value.
 *
 * Several panels are supported: each instance gets /dev/oledN
 * (and /sys/class/misc/oledN/), N allocated from an IDA.
 *
 * Every I2C write starts with a control byte:
 *   0x00 = the rest are commands, 0x40 = the rest are GDDRAM data.
 *
 * If writes are ACKed but the panel stays dark, power-cycle the module:
 * its RC reset sometimes leaves the controller in a bad state.
 */
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/idr.h>
#include <linux/ktime.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/kstrtox.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>

#define SSD1306_CTRL_CMD	0x00
#define SSD1306_CTRL_DATA	0x40

#define SSD1306_DISPLAY_OFF	0xAE
#define SSD1306_DISPLAY_ON	0xAF
#define SSD1306_SET_CONTRAST	0x81	/* + 1 argument byte */
#define SSD1306_NORMAL		0xA6
#define SSD1306_INVERT		0xA7

#define SSD1306_DEFAULT_CONTRAST	0x8F

/* Instance numbers for /dev/oledN: a fixed name would collide (-EEXIST) */
static DEFINE_IDA(ssd1306_ida);

#define SSD1306_WIDTH		128
#define SSD1306_HEIGHT		32
#define SSD1306_PAGES		(SSD1306_HEIGHT / 8)
#define SSD1306_FB_SIZE		(SSD1306_WIDTH * SSD1306_PAGES)	/* 512 */

struct ssd1306 {
	struct i2c_client *client;
	struct miscdevice misc;
	int id;				/* N in /dev/oledN */
	/*
	 * Serialises frame transfers: one writer at a time owns buf[] and
	 * the controller's address pointer (window command + data must not
	 * interleave with another writer's). A mutex, not a spinlock:
	 * copy_from_user() and i2c_master_send() both sleep.
	 */
	struct mutex lock;
	u8 buf[1 + SSD1306_FB_SIZE];	/* control byte + one frame */

	/* Cached panel settings, protected by lock (the chip can't be read back) */
	u8 contrast;
	bool inverted;
	bool display_on;
};

/*
 * Same sequence as tools/oled_init.sh, minus the final DISPLAY_ON:
 * we clear GDDRAM first so the random power-on content never shows.
 */
static const u8 ssd1306_init_seq[] = {
	SSD1306_CTRL_CMD,
	SSD1306_DISPLAY_OFF,
	0xD5, 0x80,		/* clock divide / oscillator */
	0xA8, SSD1306_HEIGHT - 1,	/* multiplex ratio */
	0xD3, 0x00,		/* display offset */
	0x40,			/* start line 0 */
	0x8D, 0x14,		/* charge pump on (takes effect at DISPLAY_ON) */
	0x20, 0x00,		/* horizontal addressing */
	0xA1,			/* segment remap */
	0xC8,			/* COM scan reversed */
	0xDA, 0x02,		/* COM pins: sequential (128x32) */
	SSD1306_SET_CONTRAST, SSD1306_DEFAULT_CONTRAST,
	0xD9, 0xF1,		/* pre-charge */
	0xDB, 0x40,		/* VCOMH */
	0xA4,			/* follow RAM */
	SSD1306_NORMAL,		/* not inverted */
	0x2E,			/* scroll off */
};

/* Column 0..127, page 0..3: resets the address pointer to (0, 0) */
static const u8 ssd1306_full_window[] = {
	SSD1306_CTRL_CMD,
	0x21, 0x00, SSD1306_WIDTH - 1,
	0x22, 0x00, SSD1306_PAGES - 1,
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

/* A command with one argument byte, sent in a single transfer */
static int ssd1306_cmd_arg(struct i2c_client *client, u8 cmd, u8 arg)
{
	u8 buf[3] = { SSD1306_CTRL_CMD, cmd, arg };

	return ssd1306_send(client, buf, sizeof(buf));
}

/* Send buf[] to GDDRAM. Caller holds oled->lock (or has no concurrency yet). */
static int ssd1306_flush(struct ssd1306 *oled)
{
	int ret;

	ret = ssd1306_send(oled->client, ssd1306_full_window,
			   sizeof(ssd1306_full_window));
	if (ret)
		return ret;

	oled->buf[0] = SSD1306_CTRL_DATA;
	return ssd1306_send(oled->client, oled->buf, sizeof(oled->buf));
}

static ssize_t ssd1306_write(struct file *file, const char __user *ubuf,
			     size_t count, loff_t *ppos)
{
	/* misc core sets private_data to our struct miscdevice on open */
	struct ssd1306 *oled = container_of(file->private_data,
					    struct ssd1306, misc);
	int ret;

	/* One whole frame per write(); the offset is ignored (pwrite at 0 is fine) */
	if (count != SSD1306_FB_SIZE)
		return -EINVAL;

	if (mutex_lock_interruptible(&oled->lock))
		return -ERESTARTSYS;

	/* Sleeping here is fine: we hold a mutex, not a spinlock */
	if (copy_from_user(&oled->buf[1], ubuf, SSD1306_FB_SIZE)) {
		ret = -EFAULT;
		goto out;
	}

	ret = ssd1306_flush(oled);
out:
	mutex_unlock(&oled->lock);
	return ret ? ret : count;
}

static const struct file_operations ssd1306_fops = {
	.owner = THIS_MODULE,	/* rmmod is refused while /dev/oled is open */
	.write = ssd1306_write,
};

/* ------------------------------------------------------------------ sysfs */

/*
 * The attributes hang off the misc class device (/sys/class/misc/oled/).
 * misc_register() stores the struct miscdevice as that device's drvdata.
 */
static struct ssd1306 *dev_to_oled(struct device *dev)
{
	struct miscdevice *misc = dev_get_drvdata(dev);

	return container_of(misc, struct ssd1306, misc);
}

/*
 * show(): no lock needed for a single byte/bool read; READ_ONCE documents
 * that a store() may run concurrently and we accept either value.
 */
static ssize_t contrast_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(dev_to_oled(dev)->contrast));
}

static ssize_t contrast_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct ssd1306 *oled = dev_to_oled(dev);
	u8 val;
	int ret;

	/* "256" → -ERANGE, "abc" → -EINVAL: nothing reaches the hardware */
	ret = kstrtou8(buf, 0, &val);
	if (ret)
		return ret;

	/*
	 * Same lock as write(): the command must not land between the window
	 * command and the 513-byte data transfer of an in-flight frame.
	 * Only this one lock: the sysfs path already holds kernfs locks (exp 5).
	 */
	if (mutex_lock_interruptible(&oled->lock))
		return -ERESTARTSYS;
	ret = ssd1306_cmd_arg(oled->client, SSD1306_SET_CONTRAST, val);
	if (!ret)
		WRITE_ONCE(oled->contrast, val);	/* cache only what the chip accepted */
	mutex_unlock(&oled->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(contrast);

static ssize_t invert_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(dev_to_oled(dev)->inverted));
}

static ssize_t invert_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct ssd1306 *oled = dev_to_oled(dev);
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);	/* 1/0, y/n, on/off */
	if (ret)
		return ret;

	if (mutex_lock_interruptible(&oled->lock))
		return -ERESTARTSYS;
	ret = ssd1306_cmd(oled->client, val ? SSD1306_INVERT : SSD1306_NORMAL);
	if (!ret)
		WRITE_ONCE(oled->inverted, val);
	mutex_unlock(&oled->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(invert);

static ssize_t display_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(dev_to_oled(dev)->display_on));
}

static ssize_t display_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct ssd1306 *oled = dev_to_oled(dev);
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	/* While off, write() still updates GDDRAM; it shows up on the next on */
	if (mutex_lock_interruptible(&oled->lock))
		return -ERESTARTSYS;
	ret = ssd1306_cmd(oled->client,
			  val ? SSD1306_DISPLAY_ON : SSD1306_DISPLAY_OFF);
	if (!ret)
		WRITE_ONCE(oled->display_on, val);
	mutex_unlock(&oled->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(display);

static struct attribute *ssd1306_attrs[] = {
	&dev_attr_contrast.attr,
	&dev_attr_invert.attr,
	&dev_attr_display.attr,
	NULL
};
ATTRIBUTE_GROUPS(ssd1306);	/* → ssd1306_groups */

/* ---------------------------------------------------------- probe/remove */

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

	oled->client = client;
	mutex_init(&oled->lock);
	i2c_set_clientdata(client, oled);

	/* Must match what ssd1306_init_seq programs */
	oled->contrast = SSD1306_DEFAULT_CONTRAST;
	oled->inverted = false;

	ret = ssd1306_send(client, ssd1306_init_seq, sizeof(ssd1306_init_seq));
	if (ret)
		return dev_err_probe(dev, ret, "init sequence failed\n");

	/* buf[] is already zeroed by devm_kzalloc(): this clears GDDRAM */
	t0 = ktime_get();
	ret = ssd1306_flush(oled);
	if (ret)
		return dev_err_probe(dev, ret, "clearing GDDRAM failed\n");
	dev_info(dev, "%zu-byte frame took %lld us\n",
		 sizeof(oled->buf), ktime_us_delta(ktime_get(), t0));

	ret = ssd1306_cmd(client, SSD1306_DISPLAY_ON);
	if (ret)
		return dev_err_probe(dev, ret, "display on failed\n");
	oled->display_on = true;

	/* Last: user space can reach us only once the hardware is ready */
	oled->id = ida_alloc(&ssd1306_ida, GFP_KERNEL);
	if (oled->id < 0) {
		ssd1306_cmd(client, SSD1306_DISPLAY_OFF);
		return oled->id;
	}

	oled->misc.minor = MISC_DYNAMIC_MINOR;
	/* misc keeps the pointer: the string must live until misc_deregister() */
	oled->misc.name = devm_kasprintf(dev, GFP_KERNEL, "oled%d", oled->id);
	if (!oled->misc.name) {
		ret = -ENOMEM;
		goto err_ida;
	}
	oled->misc.fops = &ssd1306_fops;
	oled->misc.parent = dev;
	/*
	 * Created together with the device, before the uevent: user space never
	 * sees /dev/oled without its attributes (unlike device_create_file()
	 * after registration, which races with udev/mdev).
	 */
	oled->misc.groups = ssd1306_groups;
	ret = misc_register(&oled->misc);
	if (ret) {
		dev_err_probe(dev, ret, "misc_register failed\n");
		goto err_ida;
	}

	dev_info(dev, "%dx%d display on, /dev/%s ready\n",
		 SSD1306_WIDTH, SSD1306_HEIGHT, oled->misc.name);
	return 0;

err_ida:
	ida_free(&ssd1306_ida, oled->id);
	ssd1306_cmd(client, SSD1306_DISPLAY_OFF);
	return ret;
}

static void ssd1306_remove(struct i2c_client *client)
{
	struct ssd1306 *oled = i2c_get_clientdata(client);

	/* First: no new open() or sysfs access can reach us (removes the attributes) */
	misc_deregister(&oled->misc);

	/* Wait for an in-flight frame, then turn the panel off */
	mutex_lock(&oled->lock);
	if (ssd1306_cmd(client, SSD1306_DISPLAY_OFF))
		dev_warn(&client->dev, "display off failed\n");
	else
		dev_info(&client->dev, "display off\n");
	mutex_unlock(&oled->lock);

	ida_free(&ssd1306_ida, oled->id);
	mutex_destroy(&oled->lock);
	/* oled itself is freed by devm after remove() returns */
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
MODULE_DESCRIPTION("Minimal SSD1306 128x32 I2C OLED driver");
MODULE_LICENSE("GPL");
