// SPDX-License-Identifier: GPL-2.0
#include <linux/init.h>
#include <linux/module.h>
#include <linux/i2c.h>

static int nunchuk_read_registers(struct i2c_client *client, char *buf)
{
	char buf2;

	fsleep(10000); // 10ms

	buf2 = 0x00;
	ret = i2c_master_send(client, &buf2, 1);
	if (ret < 0)
		return ret;

	fsleep(10000); // 10ms

	ret = i2c_master_recv(client, buf, 6);
	if (ret < 0)
		return ret;

	return 0;
}

static int nunchuk_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	char buf[6];
	int ret;

	buf[0] = 0xF0;
	buf[1] = 0x55;
	ret = i2c_master_send(client, buf, 2);
	if (ret < 0) {
		dev_err(dev, "failed 1st part of handshake: %d\n", ret);
		return ret;
	}

	fsleep(1000); // 1ms

	buf[0] = 0xFB;
	buf[1] = 0x00;
	ret = i2c_master_send(client, buf, 2);
	if (ret < 0) {
		dev_err(dev, "failed 2nd part of handshake: %d\n", ret);
		return ret;
	}

	ret = nunchuk_read_registers(client, buf);
	if (ret) {
		dev_err(dev, "failed first read: %d\n", ret);
		return ret;
	}

	ret = nunchuk_read_registers(client, buf);
	if (ret) {
		dev_err(dev, "failed second read: %d\n", ret);
		return ret;
	}

	// TODO: parse buf[0..6]!

	dev_info(dev, "%s()\n", __func__);
	return 0;
}

static void nunchuk_remove(struct i2c_client *client)
{
	dev_info(&client->dev, "%s()\n", __func__);
}

static const struct of_device_id nunchuk_match_table[] = {
	{ .compatible = "nintendo,nunchuk" },
	{ /* sentinel */ }
};

static struct i2c_driver nunchuk_driver = {
	.driver = {
		.of_match_table = nunchuk_match_table,
		.name = "nunchuk",
	},
	.probe = nunchuk_probe,
	.remove = nunchuk_remove,
};

static int nunchuk_init(void)
{
	i2c_add_driver(&nunchuk_driver);
	return 0;
}

static void nunchuk_exit(void)
{
	i2c_del_driver(&nunchuk_driver);
}

module_init(nunchuk_init);
module_exit(nunchuk_exit);
// TODO: use module_i2c_driver()!

MODULE_LICENSE("GPL");
