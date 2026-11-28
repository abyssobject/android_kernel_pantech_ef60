// SPDX-License-Identifier: GPL-2.0-only
/*
 * WCD9320 ("Taiko") audio codec on SLIMbus.
 *
 * Bring-up step: power the codec, take it out of reset, let it enumerate on
 * the bus and read its identification registers. There is no ASoC component
 * yet. Register numbers are from the vendor kernel
 * (include/linux/mfd/wcd9xxx/wcd9xxx_registers.h, drivers/mfd/wcd9xxx-core.c):
 * codec register N is SLIMbus value element 0x800 + N.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slimbus.h>

#define WCD9320_SLIM_MANF_ID		0x217
#define WCD9320_SLIM_PROD_CODE		0xa0

#define WCD9320_CHIP_CTL		0x000
#define WCD9320_CHIP_STATUS		0x001
#define WCD9320_CHIP_ID_BYTE_0		0x004
#define WCD9320_CHIP_ID_BYTE_1		0x005
#define WCD9320_CHIP_ID_BYTE_2		0x006
#define WCD9320_CHIP_ID_BYTE_3		0x007
#define WCD9320_CHIP_VERSION		0x008
#define WCD9320_MAX_REGISTER		0x3ff

struct wcd9320 {
	struct device *dev;
	struct slim_device *slim;
	struct regmap *regmap;
	struct gpio_desc *reset_gpio;
	struct mutex lock;
	bool identified;
};

static const char * const wcd9320_supplies[] = {
	"vdd-buck", "vdd-tx-h", "vdd-rx-h", "vddpx-1", "vdd-a-1p2v", "vddcx-1", "vddcx-2",
};

static const struct regmap_config wcd9320_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.reg_base = 0x800,
	.max_register = WCD9320_MAX_REGISTER,
};

static int wcd9320_identify(struct wcd9320 *wcd)
{
	unsigned int id[5] = { 0 }, status = 0;
	int i, ret = 0;

	mutex_lock(&wcd->lock);
	if (wcd->identified)
		goto out;

	if (!wcd->regmap) {
		wcd->regmap = devm_regmap_init_slimbus(wcd->slim, &wcd9320_regmap_config);
		if (IS_ERR(wcd->regmap)) {
			ret = PTR_ERR(wcd->regmap);
			wcd->regmap = NULL;
			dev_err(wcd->dev, "regmap init failed: %d\n", ret);
			goto out;
		}
	}

	for (i = 0; i < 5; i++) {
		ret = regmap_read(wcd->regmap, WCD9320_CHIP_ID_BYTE_0 + i, &id[i]);
		if (ret) {
			dev_err(wcd->dev, "read of register 0x%03x failed: %d\n",
				WCD9320_CHIP_ID_BYTE_0 + i, ret);
			goto out;
		}
	}
	regmap_read(wcd->regmap, WCD9320_CHIP_STATUS, &status);

	dev_info(wcd->dev, "WCD9320 id %02x %02x %02x %02x version 0x%02x status 0x%02x (laddr %u)\n",
		 id[0], id[1], id[2], id[3], id[4], status, wcd->slim->laddr);
	wcd->identified = true;
out:
	mutex_unlock(&wcd->lock);
	return ret;
}

static int wcd9320_slim_probe(struct slim_device *slim)
{
	struct device *dev = &slim->dev;
	struct wcd9320 *wcd;
	int ret;

	wcd = devm_kzalloc(dev, sizeof(*wcd), GFP_KERNEL);
	if (!wcd)
		return -ENOMEM;

	wcd->dev = dev;
	wcd->slim = slim;
	mutex_init(&wcd->lock);
	dev_set_drvdata(dev, wcd);

	wcd->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(wcd->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(wcd->reset_gpio), "no reset GPIO\n");

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(wcd9320_supplies),
					     wcd9320_supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable the supplies\n");

	/* vendor sequence: hold reset low 20 ms, release, wait 20 ms */
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(wcd->reset_gpio, 1);
	msleep(20);
	gpiod_set_value_cansleep(wcd->reset_gpio, 0);
	msleep(20);

	dev_info(dev, "supplies on, reset released; waiting for the codec on the bus\n");

	return 0;
}

static int wcd9320_slim_status(struct slim_device *slim, enum slim_device_status status)
{
	struct wcd9320 *wcd = dev_get_drvdata(&slim->dev);

	dev_info(&slim->dev, "SLIMbus device status %d\n", status);
	if (status == SLIM_DEVICE_STATUS_UP && wcd)
		return wcd9320_identify(wcd);

	return 0;
}

static const struct slim_device_id wcd9320_slim_id[] = {
	{ WCD9320_SLIM_MANF_ID, WCD9320_SLIM_PROD_CODE, 0x1, 0x0 },
	{}
};
MODULE_DEVICE_TABLE(slim, wcd9320_slim_id);

static struct slim_driver wcd9320_slim_driver = {
	.driver = {
		.name = "wcd9320-slim",
	},
	.probe = wcd9320_slim_probe,
	.device_status = wcd9320_slim_status,
	.id_table = wcd9320_slim_id,
};
module_slim_driver(wcd9320_slim_driver);

MODULE_DESCRIPTION("WCD9320 (Taiko) codec, bring-up");
MODULE_LICENSE("GPL");
