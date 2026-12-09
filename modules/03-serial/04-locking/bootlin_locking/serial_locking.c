// SPDX-License-Identifier: GPL-2.0
#include <linux/init.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/mod_devicetable.h>
#include <linux/io.h>
#include <linux/serial_reg.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/wait.h>

#define SERIAL_BUFSIZE 16

struct serial_priv {
	struct platform_device	*pdev;
	void __iomem		*regs;
	struct miscdevice	miscdev;
	unsigned int		tx_bytes;

	char			rx_buf[SERIAL_BUFSIZE];
	unsigned int		buf_rd;
	unsigned int		buf_wr;
	wait_queue_head_t	wait;

	spinlock_t		lock;
};

static u32 reg_read(struct serial_priv *priv, unsigned int reg)
{
	void __iomem *ptr = priv->regs + 4 * reg;

	return readl(ptr);
}

static void reg_write(struct serial_priv *priv, u32 val, unsigned int reg)
{
	void __iomem *ptr = priv->regs + 4 * reg;

	writel(val, ptr);
}

static void serial_write_one_char(struct serial_priv *priv, char ch)
{
	unsigned long flags;

retry:
	// TODO: should we timeout?
	// THRE :: Transmit-hold-register empty
	while (!(reg_read(priv, UART_LSR) & UART_LSR_THRE))
		cpu_relax();

	spin_lock_irqsave(&priv->lock, flags);

	if (!(reg_read(priv, UART_LSR) & UART_LSR_THRE)) {
		spin_unlock_irqrestore(&priv->lock, flags);
		goto retry;
	}

	reg_write(priv, ch, UART_TX);

	priv->tx_bytes++;

	spin_unlock_irqrestore(&priv->lock, flags);
}

static ssize_t serial_read(struct file *file, char __user *buf,
			   size_t len, loff_t *ppos)
{
	struct miscdevice *miscdev_ptr = file->private_data;
	struct serial_priv *priv = container_of(miscdev_ptr, struct serial_priv,
						miscdev);
	unsigned long flags;
	char ch;
	int ret;

retry:
	// TODO: should we do exclusive waits/wakeups?
	ret = wait_event_interruptible(priv->wait,
				       priv->buf_rd != priv->buf_wr);
	if (ret)
		return ret;

	spin_lock_irqsave(&priv->lock, flags);

	if (priv->buf_rd == priv->buf_wr) {
		spin_unlock_irqrestore(&priv->lock, flags);
		goto retry;
	}

	ch = priv->rx_buf[priv->buf_rd];

	priv->buf_rd = (priv->buf_rd + 1) % SERIAL_BUFSIZE;

	spin_unlock_irqrestore(&priv->lock, flags);

	if (put_user(ch, buf))
		return -EFAULT;

	*ppos += 1;
	return 1;
}

static ssize_t serial_write(struct file *file, const char __user *buf,
			    size_t len, loff_t *ppos)
{
	struct miscdevice *miscdev_ptr = file->private_data;
	struct serial_priv *priv = container_of(miscdev_ptr, struct serial_priv,
						miscdev);
	size_t i;

	for (i = 0; i < len; i++) {
		char ch;

		if (get_user(ch, &buf[i]))
			return -EFAULT;

		serial_write_one_char(priv, ch);
		*ppos += 1;
	}

	return len;
}

// TODO: move into uapi headers!!!
#define SERIAL_RESET_COUNTER 0
#define SERIAL_GET_COUNTER 1

static long serial_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct miscdevice *miscdev_ptr = file->private_data;
	struct serial_priv *priv = container_of(miscdev_ptr, struct serial_priv,
						miscdev);
	unsigned int __user *argp = (unsigned int __user *)arg;
	unsigned long flags;
	unsigned int counter;

	switch (cmd) {
	case SERIAL_RESET_COUNTER:
		spin_lock_irqsave(&priv->lock, flags);
		priv->tx_bytes = 0;
		spin_unlock_irqrestore(&priv->lock, flags);
		break;
	case SERIAL_GET_COUNTER:
		spin_lock_irqsave(&priv->lock, flags);
		counter = priv->tx_bytes;
		spin_unlock_irqrestore(&priv->lock, flags);

		if (put_user(counter, argp))
			return -EFAULT;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct file_operations serial_fops = {
	.owner = THIS_MODULE,
	.read = serial_read,
	.write = serial_write,
	.unlocked_ioctl = serial_ioctl,
};

static irqreturn_t serial_irq_handler(int irq, void *dev_id)
{
	struct serial_priv *priv = dev_id;
	char ch;

	spin_lock(&priv->lock);

	// grab RX FIFO byte + ack interrupt
	ch = reg_read(priv, UART_RX);

	// TODO: we risk losing data (full loop). What can we do?
	// grow the buffer? or just signal that we lost bytes?
	priv->rx_buf[priv->buf_wr] = ch;
	priv->buf_wr = (priv->buf_wr + 1) % SERIAL_BUFSIZE;

	spin_unlock(&priv->lock);

	wake_up(&priv->wait);

	return IRQ_HANDLED;
}


static int serial_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	u32 uartclk, baud_divisor;
	struct serial_priv *priv;
	struct resource *res;
	int irq, ret;
	char *name;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		dev_err(dev, "failed getting IRQ\n");
		return irq;
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res) {
		// TODO: do we really want to handle this?
		dev_err(dev, "failed getting res\n");
		return -EINVAL;
	}

	name = devm_kasprintf(dev, GFP_KERNEL, "serial-%x", res->start);
	if (!name)
		return -ENOMEM;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	platform_set_drvdata(pdev, priv);
	priv->pdev = pdev;
	init_waitqueue_head(&priv->wait);
	spin_lock_init(&priv->lock);

	priv->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->regs))
		return PTR_ERR(priv->regs);

	ret = devm_request_irq(dev, irq, serial_irq_handler, 0,
			       dev_name(dev), priv);
	if (ret) {
		dev_err(dev, "failed requesting irq: %d\n", ret);
		return ret;
	}

	/* Configure the baud rate to 115200 */
	ret = of_property_read_u32(dev->of_node, "clock-frequency", &uartclk);
	if (ret) {
		dev_err(dev, "clock-frequency property not found\n");
		return ret;
	}

	pm_runtime_enable(dev);
	pm_runtime_get_sync(dev);

	baud_divisor = uartclk / 16 / 115200;
	reg_write(priv, 0x07, UART_OMAP_MDR1);
	reg_write(priv, 0x00, UART_LCR);
	reg_write(priv, UART_LCR_DLAB, UART_LCR);
	reg_write(priv, baud_divisor & 0xff, UART_DLL);
	reg_write(priv, (baud_divisor >> 8) & 0xff, UART_DLM);
	reg_write(priv, UART_LCR_WLEN8, UART_LCR);
	reg_write(priv, 0x00, UART_OMAP_MDR1);

	/* Clear UART FIFOs */
	reg_write(priv, UART_FCR_CLEAR_RCVR | UART_FCR_CLEAR_XMIT, UART_FCR);

	reg_write(priv, UART_IER_RDI, UART_IER);

	dev_info(dev, "Called %s\n", __func__);

	serial_write_one_char(priv, 'h');
	serial_write_one_char(priv, 'e');
	serial_write_one_char(priv, 'l');
	serial_write_one_char(priv, 'l');
	serial_write_one_char(priv, 'o');
	serial_write_one_char(priv, '\r');
	serial_write_one_char(priv, '\n');

	priv->miscdev.minor = MISC_DYNAMIC_MINOR;
	priv->miscdev.name = name;
	priv->miscdev.fops = &serial_fops;
	priv->miscdev.parent = dev;

	ret = misc_register(&priv->miscdev);
	if (ret) {
		dev_err(dev, "failed misc dev registering: %d\n", ret);
		pm_runtime_put_sync(dev);
		pm_runtime_disable(dev);
		return ret;
	}

	return 0;
}

static int serial_remove(struct platform_device *pdev)
{
	struct serial_priv *priv = platform_get_drvdata(pdev);
	struct device *dev = &pdev->dev;

	dev_info(dev, "Called %s\n", __func__);

	misc_deregister(&priv->miscdev);

	pm_runtime_put_sync(dev);
	pm_runtime_disable(dev);

	return 0;
}

static const struct of_device_id serial_match_table[] = {
	{ .compatible = "bootlin,serial" },
	{ /* sentinel */ }
};

static struct platform_driver serial_driver = {
	.driver = {
		.name = "serial",
		.owner = THIS_MODULE,
		.of_match_table = serial_match_table,
	},
	.probe = serial_probe,
	.remove = serial_remove,
};
module_platform_driver(serial_driver);

MODULE_LICENSE("GPL");
