// SPDX-License-Identifier: GPL-2.0
/*
 * Camera light of the Qualcomm PM8941 (flash LED peripheral, two outputs) in
 * torch mode.
 *
 * The register sequence is the vendor's (leds-qpnp.c, qpnp_flash_set() for a
 * "qcom,torch-enable" LED on a board that drives the torch without a boost
 * regulator, as the Pantech IM-A900 does): unlock, torch mode on, the same
 * current code for both outputs, module enable, strobe. One code step is
 * 12.5 mA per output; the vendor's ceiling for torch mode is code 15
 * (200 mA per output).
 *
 * Flash mode (short pulses at up to 1 A per output, safety timer) is not
 * implemented.
 */
#include <linux/leds.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define FLASH_PERIPHERAL_SUBTYPE	0x05
#define FLASH_SUBTYPE_DUAL		0x01
#define FLASH_SUBTYPE_SINGLE		0x02

#define FLASH_MAX_CURR			0x41
#define FLASH_LED_0_CURR		0x42
#define FLASH_LED_1_CURR		0x43
#define FLASH_ENABLE_CONTROL		0x46
#define FLASH_ENABLE_MASK		0xe0
#define FLASH_ENABLE_MODULE		0x80
#define FLASH_LED_STROBE_CTRL		0x47
#define FLASH_STROBE_MASK		0xc7
#define FLASH_TORCH_OUTPUT		0xc0
#define FLASH_LED_UNLOCK_SECURE		0xd0
#define FLASH_UNLOCK_SECURE		0xa5
#define FLASH_LED_TORCH			0xe4
#define FLASH_TORCH_MASK		0x03
#define FLASH_LED_TORCH_ENABLE		0x00
#define FLASH_LED_TORCH_DISABLE		0x03

#define TORCH_MAX_LEVEL			0x0f

struct pm8941_flash {
	struct regmap *regmap;
	u32 base;
	struct mutex lock;
	struct led_classdev cdev;
	bool on;
};

static int pm8941_torch_mode(struct pm8941_flash *f, unsigned int mode)
{
	int ret;

	/* the unlock holds for the next write to this peripheral only */
	ret = regmap_write(f->regmap, f->base + FLASH_LED_UNLOCK_SECURE,
			   FLASH_UNLOCK_SECURE);
	if (ret)
		return ret;
	return regmap_update_bits(f->regmap, f->base + FLASH_LED_TORCH,
				  FLASH_TORCH_MASK, mode);
}

static int pm8941_torch_off(struct pm8941_flash *f)
{
	int ret, err;

	ret = regmap_update_bits(f->regmap, f->base + FLASH_LED_STROBE_CTRL,
				 FLASH_TORCH_OUTPUT, 0);
	err = pm8941_torch_mode(f, FLASH_LED_TORCH_DISABLE);
	if (!ret)
		ret = err;
	err = regmap_update_bits(f->regmap, f->base + FLASH_ENABLE_CONTROL,
				 FLASH_ENABLE_MODULE, 0);
	if (!ret)
		ret = err;
	f->on = false;
	return ret;
}

static int pm8941_torch_set(struct led_classdev *cdev,
			    enum led_brightness brightness)
{
	struct pm8941_flash *f = container_of(cdev, struct pm8941_flash, cdev);
	unsigned int code;
	int ret;

	mutex_lock(&f->lock);
	if (!brightness) {
		ret = pm8941_torch_off(f);
		goto out;
	}

	/* brightness 1..16 -> current code 0..15, (code + 1) * 12.5 mA */
	code = min_t(unsigned int, brightness - 1, TORCH_MAX_LEVEL);

	ret = pm8941_torch_mode(f, FLASH_LED_TORCH_ENABLE);
	if (!ret)
		ret = regmap_write(f->regmap, f->base + FLASH_LED_1_CURR, code);
	if (!ret)
		ret = regmap_write(f->regmap, f->base + FLASH_LED_0_CURR, code);
	if (!ret)
		ret = regmap_write(f->regmap, f->base + FLASH_MAX_CURR,
				   TORCH_MAX_LEVEL);
	if (!ret)
		ret = regmap_update_bits(f->regmap,
					 f->base + FLASH_ENABLE_CONTROL,
					 FLASH_ENABLE_MASK, FLASH_ENABLE_MODULE);
	if (!ret)
		ret = regmap_update_bits(f->regmap,
					 f->base + FLASH_LED_STROBE_CTRL,
					 FLASH_TORCH_OUTPUT, FLASH_TORCH_OUTPUT);
	if (ret)
		pm8941_torch_off(f);
	else
		f->on = true;
out:
	mutex_unlock(&f->lock);
	return ret;
}

static int pm8941_flash_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pm8941_flash *f;
	unsigned int subtype;
	int ret;

	f = devm_kzalloc(dev, sizeof(*f), GFP_KERNEL);
	if (!f)
		return -ENOMEM;

	f->regmap = dev_get_regmap(dev->parent, NULL);
	if (!f->regmap)
		return -ENODEV;

	ret = device_property_read_u32(dev, "reg", &f->base);
	if (ret)
		return ret;

	ret = regmap_read(f->regmap, f->base + FLASH_PERIPHERAL_SUBTYPE,
			  &subtype);
	if (ret)
		return ret;
	if (subtype != FLASH_SUBTYPE_DUAL && subtype != FLASH_SUBTYPE_SINGLE)
		return dev_err_probe(dev, -ENODEV,
				     "not a flash LED peripheral (subtype 0x%02x)\n",
				     subtype);

	mutex_init(&f->lock);
	platform_set_drvdata(pdev, f);

	/* as the vendor driver starts: strobe off, module off */
	ret = regmap_update_bits(f->regmap, f->base + FLASH_LED_STROBE_CTRL,
				 FLASH_STROBE_MASK, 0);
	if (!ret)
		ret = regmap_update_bits(f->regmap,
					 f->base + FLASH_ENABLE_CONTROL,
					 FLASH_ENABLE_MASK, 0);
	if (ret)
		return ret;

	f->cdev.name = "white:torch";
	f->cdev.max_brightness = TORCH_MAX_LEVEL + 1;
	f->cdev.brightness_set_blocking = pm8941_torch_set;
	f->cdev.flags = LED_CORE_SUSPENDRESUME;

	ret = devm_led_classdev_register(dev, &f->cdev);
	if (ret)
		return ret;

	dev_info(dev, "PM8941 flash LED (subtype %u), torch mode, %u levels\n",
		 subtype, f->cdev.max_brightness);
	return 0;
}

static void pm8941_flash_shutdown(struct platform_device *pdev)
{
	struct pm8941_flash *f = platform_get_drvdata(pdev);

	mutex_lock(&f->lock);
	if (f->on)
		pm8941_torch_off(f);
	mutex_unlock(&f->lock);
}

static const struct of_device_id pm8941_flash_of_match[] = {
	{ .compatible = "qcom,pm8941-flash-led" },
	{ }
};
MODULE_DEVICE_TABLE(of, pm8941_flash_of_match);

static struct platform_driver pm8941_flash_driver = {
	.probe = pm8941_flash_probe,
	.shutdown = pm8941_flash_shutdown,
	.driver = {
		.name = "leds-pm8941-flash",
		.of_match_table = pm8941_flash_of_match,
	},
};
module_platform_driver(pm8941_flash_driver);

MODULE_DESCRIPTION("Qualcomm PM8941 flash LED, torch mode");
MODULE_LICENSE("GPL");
