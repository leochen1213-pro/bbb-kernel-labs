// SPDX-License-Identifier: GPL-2.0
#include <linux/init.h>
#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/bits.h>
#include <linux/input.h>

struct nunchuk_priv {
	struct input_dev	*input;
	struct i2c_client	*client;
};

static int nunchuk_read_registers(struct i2c_client *client, char *buf)
{
	char buf2;
	int ret;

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

void nunchuk_poll_fn(struct input_dev *input)
{
	struct nunchuk_priv *priv = input_get_drvdata(input);
	struct i2c_client *client = priv->client;
	struct device *dev = &client->dev;
	char buf[6];
	int ret;

	// read nunchuk state
	ret = nunchuk_read_registers(client, buf);
	if (ret) {
		dev_err(dev, "failed reading state: %d\n", ret);
		// TODO: how could we better handle this error?
		// one option: maybe retry N times, then stop the polling
		// also: dev_err_ratelimited() maybe?
		return;
	}

	// parse the state
	// report the input events
	input_report_key(input, BTN_C, !(buf[5] & BIT(1)));
	input_report_key(input, BTN_Z, !(buf[5] & BIT(0)));
	input_sync(input);

}

static int nunchuk_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct nunchuk_priv *priv;
	struct input_dev *input;
	char buf[6];
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	priv->client = client;
	priv->input = input;

	input_set_drvdata(input, priv);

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

	dev_info(dev, "%s(): z is pressed %d, c is pressed %d\n",
		 __func__,
		 !(buf[5] & BIT(0)),
		 !(buf[5] & BIT(1)));

	// TODO: what happens in case of name conflict?
	input->name = "Wii Nunchuk";
	input->id.bustype = BUS_I2C;

	set_bit(EV_KEY, input->evbit);
	set_bit(BTN_C, input->keybit);
	set_bit(BTN_Z, input->keybit);

	ret = input_setup_polling(input, nunchuk_poll_fn);
	if (ret) {
		dev_err(dev, "failed poll setup: %d\n", ret);
		return ret;
	}

	input_set_poll_interval(input, 50); // 50ms

	ret = input_register_device(input);
	if (ret) {
		dev_err(dev, "failed registering device: %d\n", ret);
		return ret;
	}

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

module_i2c_driver(nunchuk_driver);
MODULE_LICENSE("GPL");
