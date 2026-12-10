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
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/debugfs.h>

#define SERIAL_BUFSIZE 16

struct serial_priv {
	struct platform_device	*pdev;
	void __iomem		*regs;
	struct miscdevice	miscdev;
	u32			tx_bytes;
	spinlock_t		lock;
	struct resource		*res;

	char			rx_buf[SERIAL_BUFSIZE];
	unsigned int		buf_rd;
	unsigned int		buf_wr;
	wait_queue_head_t	wait;

	char			tx_buf[SERIAL_BUFSIZE];
	struct dma_chan		*txchan;
	dma_addr_t		fifo_dma_addr;
	bool			txongoing;
	struct completion	txcomplete;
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
	// TODO: use readl_poll_timeout()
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

static ssize_t serial_write_pio(struct file *file, const char __user *buf,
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

static long serial_ioctl(struct file *file, unsigned int cmd,
			 unsigned long arg)
{
	struct miscdevice *miscdev_ptr = file->private_data;
	struct serial_priv *priv = container_of(miscdev_ptr,
						struct serial_priv,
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

static const struct file_operations serial_fops_pio = {
	.owner = THIS_MODULE,
	.read = serial_read,
	.write = serial_write_pio,
	.unlocked_ioctl = serial_ioctl,
};

static void serial_dma_callback(void *dma_async_param)
{
	struct serial_priv *priv = dma_async_param;

	complete(&priv->txcomplete);
}


static ssize_t serial_write_dma(struct file *file, const char __user *buf,
				size_t len, loff_t *ppos)
{
	struct miscdevice *miscdev_ptr = file->private_data;
	struct serial_priv *priv = container_of(miscdev_ptr,
						struct serial_priv,
						miscdev);
	struct device *dev = &priv->pdev->dev;
	struct dma_async_tx_descriptor *desc;
	unsigned long flags;
	dma_addr_t dma_addr;
	dma_cookie_t cookie;
	int ret = 0;
	char first;

	spin_lock_irqsave(&priv->lock, flags);
	if (priv->txongoing) {
		spin_unlock_irqrestore(&priv->lock, flags);
		return -EBUSY;
	}
	priv->txongoing = true;
	spin_unlock_irqrestore(&priv->lock, flags);

	// Copy userspace buf into bounce buffer
	len = min_t(size_t, len, SERIAL_BUFSIZE);
	if (copy_from_user(priv->tx_buf, buf, len)) {
		ret = -EFAULT;
		goto release_txongoing;
	}

	first = priv->tx_buf[0];

	// Setup DMA mapping to get dma_addr_t source address
	dma_addr = dma_map_single(dev, priv->tx_buf, SERIAL_BUFSIZE,
				  DMA_TO_DEVICE);
	ret = dma_mapping_error(dev, dma_addr);
	if (ret)
		goto release_txongoing;

	// Allocate DMA descriptor
	desc = dmaengine_prep_slave_single(priv->txchan,
					   dma_addr + 1, len - 1,
					   DMA_MEM_TO_DEV,
					   DMA_PREP_INTERRUPT);
	if (!desc) {
		ret = -ENOMEM;
		goto unmap_buf;
	}

	desc->callback = serial_dma_callback;
	desc->callback_param = priv;

	// Queue DMA descriptor
	cookie = dmaengine_submit(desc);
	ret = dma_submit_error(cookie);
	if (ret) {
		dev_err(dev, "failed submitting DMA desc: %d\n", ret);
		goto unmap_buf;
	}

	// Trigger it
	dma_async_issue_pending(priv->txchan);

	// Write first byte by 'hand'
	serial_write_one_char(priv, first);

	// Wait for completion
	// TODO: allow interrutions and add a timeout
	wait_for_completion(&priv->txcomplete);

	// Wait for last byte to have been sent
	// TODO: use readl_poll_timeout()
	while (!(reg_read(priv, UART_LSR) & UART_LSR_THRE))
		cpu_relax();

	*ppos += len;

unmap_buf:
	dma_unmap_single(dev, dma_addr, SERIAL_BUFSIZE, DMA_TO_DEVICE);
release_txongoing:
	spin_lock_irqsave(&priv->lock, flags);
	if (!ret)
		priv->tx_bytes += len - 1;

	priv->txongoing = false;
	spin_unlock_irqrestore(&priv->lock, flags);

	if (ret)
		return ret;
	else
		return len;
}

static const struct file_operations serial_fops_dma = {
	.owner = THIS_MODULE,
	.read = serial_read,
	.write = serial_write_dma,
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

#define OMAP_UART_SCR_DMAMODE_CTL3 0x7
#define OMAP_UART_SCR_TX_TRIG_GRANU1 BIT(6)

static int serial_init_dma(struct serial_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	struct dma_slave_config txconf = {};
	struct dma_chan *txchan;
	int ret;

	// TODO: check our DMA controller capabilities
	// (maybe look at upstream omap tty driver)

	txchan = dma_request_chan(dev, "tx");
	if (IS_ERR(txchan))
		return -ENODEV; // fallback to PIO

	priv->txchan = txchan;

	priv->fifo_dma_addr = dma_map_resource(dev,
					       priv->res->start + UART_TX * 4,
					       4, DMA_TO_DEVICE, 0);
	ret = dma_mapping_error(dev, priv->fifo_dma_addr);
	if (ret)
		goto cleanup_chan;

	txconf.direction = DMA_MEM_TO_DEV;
	txconf.dst_addr_width = DMA_SLAVE_BUSWIDTH_1_BYTE;
	txconf.dst_addr = priv->fifo_dma_addr;
	ret = dmaengine_slave_config(priv->txchan, &txconf);
	if (ret)
		goto unmap_res;

	/* Enable DMA */
	reg_write(priv,
		  OMAP_UART_SCR_DMAMODE_CTL3 | OMAP_UART_SCR_TX_TRIG_GRANU1,
		  UART_OMAP_SCR);

	return 0;

unmap_res:
	dma_unmap_resource(dev, priv->fifo_dma_addr, 4, DMA_TO_DEVICE, 0);
cleanup_chan:
	dma_release_channel(priv->txchan);
	return ret;
}

static void serial_cleanup_dma(struct serial_priv *priv)
{
	struct device *dev = &priv->pdev->dev;

	if (!priv->txchan)
		return;

	dmaengine_terminate_sync(priv->txchan);

	dma_unmap_resource(dev, priv->fifo_dma_addr, 4, DMA_TO_DEVICE, 0);

	dma_release_channel(priv->txchan);
}

static int serial_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dentry *debugfs_dir;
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
	priv->res = res;
	init_waitqueue_head(&priv->wait);
	spin_lock_init(&priv->lock);
	init_completion(&priv->txcomplete);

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
	priv->miscdev.parent = dev;

	ret = serial_init_dma(priv);
	if (ret == -ENODEV) {
		priv->miscdev.fops = &serial_fops_pio;
		ret = 0;
	} else if (ret) {
		dev_err(dev, "failed DMA init: %d\n", ret);
		goto stop_rpm;
	} else {
		priv->miscdev.fops = &serial_fops_dma;
	}

	debugfs_dir = debugfs_create_dir(name, NULL);
	debugfs_create_u32("counter", 0644, debugfs_dir, &priv->tx_bytes);

	ret = misc_register(&priv->miscdev);
	if (ret) {
		dev_err(dev, "failed misc dev registering: %d\n", ret);
		goto cleanup_dma;
	}

	return 0;

cleanup_dma:
	serial_cleanup_dma(priv);
stop_rpm:
	pm_runtime_put_sync(dev);
	pm_runtime_disable(dev);
	return ret;
}

static int serial_remove(struct platform_device *pdev)
{
	struct serial_priv *priv = platform_get_drvdata(pdev);
	struct device *dev = &pdev->dev;

	dev_info(dev, "Called %s\n", __func__);

	misc_deregister(&priv->miscdev);

	serial_cleanup_dma(priv);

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
