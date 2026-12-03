// SPDX-License-Identifier: GPL-2.0
#include <linux/init.h>
#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/input.h>

struct nunchuk_private_data {
	struct i2c_client *client;
};

static int nunchuk_read_registers(const struct i2c_client *client, char *buf)
{
	char buf2 = 0;
	int err;

	fsleep(10000); // 10ms

	err = i2c_master_send(client, &buf2, 1);
	if (err < 0)
		return err;

	fsleep(10000); // 10ms

	err = i2c_master_recv(client, buf, 6);
	if (err < 0)
		return err;
	return 0;
}

void nunchuk_poll_fn(struct input_dev *input)
{
	// go from an `struct input_dev *input` to
	//         a private data to
	//         a `struct i2c_client *client`
	struct nunchuk_private_data *priv = dev_get_drvdata(&input->dev);
	struct i2c_client *client = priv->client;
	struct device *dev = &client->dev;
	bool zpressed, cpressed;
	char buf[6];
	int err;

	err = nunchuk_read_registers(client, buf);
	if (err) {
		dev_err(dev, "failed polling: %d\n", err);
		// TODO: stop polling after 3 failures?
		return;
	}

	zpressed = !(buf[5] & BIT(0));
	cpressed = !(buf[5] & BIT(1));

	input_report_key(input, BTN_Z, zpressed);
	input_report_key(input, BTN_C, cpressed);
	input_sync(input);
}

static int nunchuk_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct nunchuk_private_data *priv;
	// bool zpressed, cpressed;
	struct input_dev *input;
	char buf[6];
	int err;

	buf[0] = 0xF0;
	buf[1] = 0x55;
	err = i2c_master_send(client, buf, 2);
	if (err < 0) {
		dev_err(dev, "failed handshake: %d\n", err);
		return err;
	} else if (err != 2) {
		dev_err(dev, "failed handshake: not enough bytes\n");
		return -EINVAL;
	}

	fsleep(1000); // 1ms

	buf[0] = 0xFB;
	buf[1] = 0x00;
	err = i2c_master_send(client, buf, 2);
	if (err < 0) {
		dev_err(dev, "failed handshake: %d\n", err);
		return err;
	} else if (err != 2) {
		dev_err(dev, "failed handshake: not enough bytes\n");
		return -EINVAL;
	}

	err = nunchuk_read_registers(client, buf);
	if (err) {
		dev_err(dev, "first read failed: %d\n", err);
		return err;
	}

	// err = nunchuk_read_registers(client, buf);
	// if (err) {
	// 	dev_err(dev, "second read failed: %d\n", err);
	// 	return err;
	// }

	// zpressed = !(buf[5] & BIT(0));
	// cpressed = !(buf[5] & BIT(1));

	// dev_info(dev, "Z %d C %d\n", zpressed, cpressed);

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->client = client;
	dev_set_drvdata(&input->dev, priv);

	// TODO: initialise fields in input.
	input->name = "Wii Nunchuk";
	input->id.bustype = BUS_I2C;
	set_bit(EV_KEY, input->evbit);
	set_bit(BTN_C, input->keybit);
	set_bit(BTN_Z, input->keybit);

	err = input_setup_polling(input, nunchuk_poll_fn);
	if (err) {
		dev_err(dev, "failed polling setup: %d\n", err);
		return err;
	}

	input_set_poll_interval(input, 50);

	err = input_register_device(input);
	if (err) {
		dev_err(dev, "failed registering device: %d\n", err);
		return err;
	}

	// register_character_device(...);
	// input_register(...); // -> register_char_dev().

	// TODO (later): register to a framework (the input framework)

	return 0;
}

static void nunchuk_remove(struct i2c_client *client)
{
	struct device *dev = &client->dev;

	dev_info(dev, "%s\n", __func__);
}

static const struct of_device_id nunchuk_match_table[] = {
	{ .compatible = "nintendo,nunchuk" },
	{}
};

static struct i2c_driver nunchuk_driver = {
	.probe = nunchuk_probe,
	.remove = nunchuk_remove,
	.driver = {
		.name = "nunchuk",
		.of_match_table = nunchuk_match_table,
	},
};

module_i2c_driver(nunchuk_driver);

MODULE_LICENSE("GPL");
