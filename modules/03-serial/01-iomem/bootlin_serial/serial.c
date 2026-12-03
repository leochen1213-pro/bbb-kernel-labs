// SPDX-License-Identifier: GPL-2.0
#include <linux/init.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/serial_reg.h>
#include <linux/io.h>
#include <linux/pm_runtime.h>
#include <linux/miscdevice.h>

// private data
struct serial_priv {
	void __iomem		*regs;
	struct miscdevice	miscdev;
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

static void serial_write_one_ch(struct serial_priv *priv, char ch)
{
	// wait until transmit FIFO is empty
	while (!(reg_read(priv, UART_LSR) & UART_LSR_THRE))
		cpu_relax();

	// put ch into transmit FIFO
	reg_write(priv, ch, UART_TX);
}

static ssize_t serial_write(struct file *file, const char __user *buf,
			    size_t len, loff_t *ppos)
{
	return -EINVAL;
}

static ssize_t serial_read(struct file *file, char __user *buf, size_t len,
			   loff_t *ppos)
{
	return -EINVAL;
}

static const struct file_operations serial_fops = {
	.write = serial_write,
	.read = serial_read,
};

static int serial_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	u32 uartclk, baud_divisor;
	struct serial_priv *priv;
	struct resource *res;
	char *name;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	platform_set_drvdata(pdev, priv);

	// grab phys_addr_t & size from devicetree
	// + reserve mem region
	// + ioremap() / create virtual address space mapping
	priv->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->regs))
		return PTR_ERR(priv->regs);

	/* Configure the baud rate to 115200 */
	ret = of_property_read_u32(dev->of_node, "clock-frequency", &uartclk);
	if (ret) {
		dev_err(dev,
			"clock-frequency property not found in Device Tree\n");
		return ret;
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!ret)
		return -ENOMEM;

	name = devm_kasprintf(dev, GFP_KERNEL, "serial-%x", res->start);
	if (!name)
		return -ENOMEM;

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

	serial_write_one_ch(priv, 'h');
	serial_write_one_ch(priv, 'e');
	serial_write_one_ch(priv, 'l');
	serial_write_one_ch(priv, 'l');
	serial_write_one_ch(priv, 'o');
	serial_write_one_ch(priv, '\r');
	serial_write_one_ch(priv, '\n');

	priv->miscdev.minor = MISC_DYNAMIC_MINOR;
	priv->miscdev.name = name;
	priv->miscdev.fops = serial_fops;
	priv->miscdev.parent = dev;

	// TODO: register the misc device!
	// TODO: (don't forget to deregister it at the right places!)

	dev_info(dev, "Called %s\n", __func__);
	return 0;
}

static int serial_remove(struct platform_device *pdev)
{
	pm_runtime_put_sync(&pdev->dev);
	pm_runtime_disable(&pdev->dev);

	dev_info(&pdev->dev, "Called %s\n", __func__);
	return 0;
}

static const struct of_device_id serial_match_table[] = {
	{ .compatible = "bootlin,serial" },
	{}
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
