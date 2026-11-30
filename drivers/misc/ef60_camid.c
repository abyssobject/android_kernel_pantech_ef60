// SPDX-License-Identifier: GPL-2.0
/*
 * Pantech ef60 (IM-A900): camera sensor identification probe.
 *
 * First step of the camera bring-up on mainline: there is no CAMSS support
 * for MSM8974 and no driver for the two sensors (Sony IMX135 rear, Samsung
 * S5K6B2YX front) yet. This driver only proves the basics - supplies, master
 * clock, reset line and the CCI bus - by powering a sensor up in the order of
 * the vendor kernel (imx135.c / s5k6b2yx.c power settings, voltages from
 * msm8974-camera-sensor-ef60.dtsi), reading its chip id and powering it down
 * again. Nothing is powered at boot: write 1 to the "probe" attribute, read
 * the result from "chip_id".
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

struct ef60_camid_info {
	const char *name;
	u16 id_reg;
	u16 id;
	bool rear;		/* vio + write-protect line + autofocus supply */
	unsigned long mclk_rate;
};

struct ef60_camid {
	struct i2c_client *client;
	const struct ef60_camid_info *info;
	struct regulator *vdig, *vana, *vio, *vaf;
	struct clk *mclk;
	struct gpio_desc *reset, *wp;
	struct mutex lock;
	char result[96];
};

static int ef60_camid_read16(struct i2c_client *client, u16 reg, u16 *val)
{
	u8 addr[2] = { reg >> 8, reg & 0xff };
	u8 data[2] = { 0, 0 };
	struct i2c_msg msgs[] = {
		{ .addr = client->addr, .flags = 0, .len = 2, .buf = addr },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = 2, .buf = data },
	};
	int ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));

	if (ret != ARRAY_SIZE(msgs))
		return ret < 0 ? ret : -EIO;
	*val = (data[0] << 8) | data[1];
	return 0;
}

static int ef60_camid_run(struct ef60_camid *cam)
{
	struct device *dev = &cam->client->dev;
	u16 id = 0;
	int ret, step = 0;

	/* vendor order: (write protect high,) digital, analog, (io,) reset low-high, clock, (af) */
	if (cam->wp)
		gpiod_set_value_cansleep(cam->wp, 1);
	gpiod_set_value_cansleep(cam->reset, 1);	/* asserted = line low */

	ret = regulator_enable(cam->vdig);
	if (ret)
		goto out;
	step = 1;
	ret = regulator_enable(cam->vana);
	if (ret)
		goto out;
	step = 2;
	if (cam->vio) {
		ret = regulator_enable(cam->vio);
		if (ret)
			goto out;
	}
	step = 3;
	usleep_range(3000, 4000);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(cam->reset, 0);
	msleep(30);

	ret = clk_set_rate(cam->mclk, cam->info->mclk_rate);
	if (!ret)
		ret = clk_prepare_enable(cam->mclk);
	if (ret)
		goto out;
	step = 4;
	usleep_range(1000, 2000);
	if (cam->vaf) {
		ret = regulator_enable(cam->vaf);
		if (ret)
			goto out;
	}
	step = 5;
	msleep(5);

	ret = ef60_camid_read16(cam->client, cam->info->id_reg, &id);

out:
	if (step >= 5 && cam->vaf)
		regulator_disable(cam->vaf);
	if (step >= 4)
		clk_disable_unprepare(cam->mclk);
	gpiod_set_value_cansleep(cam->reset, 1);
	if (step >= 3 && cam->vio)
		regulator_disable(cam->vio);
	if (step >= 2)
		regulator_disable(cam->vana);
	if (step >= 1)
		regulator_disable(cam->vdig);
	if (cam->wp)
		gpiod_set_value_cansleep(cam->wp, 0);

	if (ret)
		scnprintf(cam->result, sizeof(cam->result), "%s: error %d at step %d (mclk %lu Hz)\n",
			  cam->info->name, ret, step, clk_get_rate(cam->mclk));
	else
		scnprintf(cam->result, sizeof(cam->result), "%s: id 0x%04x (%s, expected 0x%04x)\n",
			  cam->info->name, id, id == cam->info->id ? "match" : "MISMATCH",
			  cam->info->id);
	dev_info(dev, "%s", cam->result);
	return ret;
}

static ssize_t probe_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct ef60_camid *cam = dev_get_drvdata(dev);
	bool run;

	if (kstrtobool(buf, &run) || !run)
		return -EINVAL;
	mutex_lock(&cam->lock);
	ef60_camid_run(cam);
	mutex_unlock(&cam->lock);
	return count;
}
static DEVICE_ATTR_WO(probe);

static ssize_t chip_id_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ef60_camid *cam = dev_get_drvdata(dev);
	ssize_t n;

	mutex_lock(&cam->lock);
	n = sysfs_emit(buf, "%s", cam->result[0] ? cam->result : "not probed\n");
	mutex_unlock(&cam->lock);
	return n;
}
static DEVICE_ATTR_RO(chip_id);

static struct attribute *ef60_camid_attrs[] = {
	&dev_attr_probe.attr,
	&dev_attr_chip_id.attr,
	NULL
};
ATTRIBUTE_GROUPS(ef60_camid);

static int ef60_camid_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ef60_camid *cam;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	cam->client = client;
	cam->info = device_get_match_data(dev);
	mutex_init(&cam->lock);

	cam->vdig = devm_regulator_get(dev, "vdig");
	if (IS_ERR(cam->vdig))
		return dev_err_probe(dev, PTR_ERR(cam->vdig), "vdig\n");
	cam->vana = devm_regulator_get(dev, "vana");
	if (IS_ERR(cam->vana))
		return dev_err_probe(dev, PTR_ERR(cam->vana), "vana\n");
	if (cam->info->rear) {
		cam->vio = devm_regulator_get(dev, "vio");
		if (IS_ERR(cam->vio))
			return dev_err_probe(dev, PTR_ERR(cam->vio), "vio\n");
		cam->vaf = devm_regulator_get(dev, "vaf");
		if (IS_ERR(cam->vaf))
			return dev_err_probe(dev, PTR_ERR(cam->vaf), "vaf\n");
		cam->wp = devm_gpiod_get_optional(dev, "wp", GPIOD_OUT_LOW);
		if (IS_ERR(cam->wp))
			return dev_err_probe(dev, PTR_ERR(cam->wp), "wp gpio\n");
	}
	cam->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(cam->mclk))
		return dev_err_probe(dev, PTR_ERR(cam->mclk), "mclk\n");
	/* held in reset (line low) until a probe is requested */
	cam->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(cam->reset))
		return dev_err_probe(dev, PTR_ERR(cam->reset), "reset gpio\n");

	i2c_set_clientdata(client, cam);
	dev_info(dev, "%s id probe ready (nothing powered)\n", cam->info->name);
	return 0;
}

static const struct ef60_camid_info ef60_imx135 = {
	.name = "imx135", .id_reg = 0x0016, .id = 0x0135, .rear = true, .mclk_rate = 19200000,
};

static const struct ef60_camid_info ef60_s5k6b2yx = {
	.name = "s5k6b2yx", .id_reg = 0x0000, .id = 0x6b20, .rear = false, .mclk_rate = 19200000,
};

static const struct of_device_id ef60_camid_of_match[] = {
	{ .compatible = "pantech,ef60-camid-imx135", .data = &ef60_imx135 },
	{ .compatible = "pantech,ef60-camid-s5k6b2yx", .data = &ef60_s5k6b2yx },
	{ }
};
MODULE_DEVICE_TABLE(of, ef60_camid_of_match);

static struct i2c_driver ef60_camid_driver = {
	.driver = {
		.name = "ef60-camid",
		.of_match_table = ef60_camid_of_match,
		.dev_groups = ef60_camid_groups,
	},
	.probe = ef60_camid_probe,
};
module_i2c_driver(ef60_camid_driver);

MODULE_DESCRIPTION("Pantech ef60 camera sensor id probe");
MODULE_LICENSE("GPL");
