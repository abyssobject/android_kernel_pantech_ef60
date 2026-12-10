// SPDX-License-Identifier: GPL-2.0
/*
 * Pantech IM-A900 (ef60): the PM8941 side of USB host mode.
 *
 * VBUS for an attached device comes from the boost converter of the external
 * charger (SMB347). The PM8941's own USB input sits on the same VBUS line, so
 * before the boost is switched on the vendor kernel
 * (qpnp-charger.c, switch_usb_to_host_mode()):
 *
 *   - forces the system to run from the battery (CHGR_CHG_CTRL bit 0), and
 *   - switches the PM8941's USB over-voltage FET off (USB_OTG_CTL bit 0),
 *
 * and undoes both when host mode ends. Otherwise the PM8941 would take the
 * phone's own 5 V for a charger. The mainline PM8941 charger driver is not
 * used on this board (the SMB347 charges), so nothing did this.
 *
 * Modelled as a regulator that supplies the SMB347's "usb-vbus" regulator:
 * the regulator core enables a supply before its consumer and disables it
 * afterwards, which is the vendor's order.
 *
 * The phone does not go to system sleep while it powers a USB device: the
 * wakeup source of this device is held from enable to disable.
 */

#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define CHGR_CHG_CTRL			0x49
#define CHGR_ON_BAT_FORCE		BIT(0)
#define USB_OTG_CTL			0x48
#define USB_OTG_EN			BIT(0)

struct ef60_usb_path {
	struct device *dev;
	struct regmap *regmap;
	u32 usb_base;
	u32 chgr_base;
	unsigned int saved_on_bat;
};

static int ef60_usb_path_enable(struct regulator_dev *rdev)
{
	struct ef60_usb_path *p = rdev_get_drvdata(rdev);
	int ret;

	ret = regmap_read(p->regmap, p->chgr_base + CHGR_CHG_CTRL,
			  &p->saved_on_bat);
	if (ret)
		return ret;
	p->saved_on_bat &= CHGR_ON_BAT_FORCE;

	ret = regmap_update_bits(p->regmap, p->chgr_base + CHGR_CHG_CTRL,
				 CHGR_ON_BAT_FORCE, CHGR_ON_BAT_FORCE);
	if (ret)
		return ret;

	ret = regmap_update_bits(p->regmap, p->usb_base + USB_OTG_CTL,
				 USB_OTG_EN, USB_OTG_EN);
	if (ret) {
		regmap_update_bits(p->regmap, p->chgr_base + CHGR_CHG_CTRL,
				   CHGR_ON_BAT_FORCE, p->saved_on_bat);
		return ret;
	}

	pm_stay_awake(p->dev);
	dev_info(p->dev, "USB host mode: PM8941 USB input off, running from the battery\n");

	return 0;
}

static int ef60_usb_path_disable(struct regulator_dev *rdev)
{
	struct ef60_usb_path *p = rdev_get_drvdata(rdev);
	int ret, ret2;

	ret = regmap_update_bits(p->regmap, p->usb_base + USB_OTG_CTL,
				 USB_OTG_EN, 0);
	ret2 = regmap_update_bits(p->regmap, p->chgr_base + CHGR_CHG_CTRL,
				  CHGR_ON_BAT_FORCE, p->saved_on_bat);

	pm_relax(p->dev);
	dev_info(p->dev, "USB host mode ended: PM8941 USB input back on (%d, %d)\n",
		 ret, ret2);

	return ret ? ret : ret2;
}

static int ef60_usb_path_is_enabled(struct regulator_dev *rdev)
{
	struct ef60_usb_path *p = rdev_get_drvdata(rdev);
	unsigned int val;
	int ret;

	ret = regmap_read(p->regmap, p->usb_base + USB_OTG_CTL, &val);
	if (ret)
		return ret;

	return !!(val & USB_OTG_EN);
}

static const struct regulator_ops ef60_usb_path_ops = {
	.enable		= ef60_usb_path_enable,
	.disable	= ef60_usb_path_disable,
	.is_enabled	= ef60_usb_path_is_enabled,
};

static const struct regulator_desc ef60_usb_path_desc = {
	.name		= "ef60-usb-host-path",
	.ops		= &ef60_usb_path_ops,
	.type		= REGULATOR_VOLTAGE,
	.owner		= THIS_MODULE,
	.fixed_uV	= 5000000,
	.n_voltages	= 1,
};

static int ef60_usb_path_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config cfg = {};
	struct regulator_dev *rdev;
	struct ef60_usb_path *p;
	unsigned int val;
	u32 reg[2];
	int ret;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	p->dev = dev;
	p->regmap = dev_get_regmap(dev->parent, NULL);
	if (!p->regmap)
		return dev_err_probe(dev, -ENODEV, "no PMIC regmap\n");

	/* reg: the USB charge path block, then the charger block */
	ret = device_property_read_u32_array(dev, "reg", reg, ARRAY_SIZE(reg));
	if (ret)
		return dev_err_probe(dev, ret, "reg needs two addresses\n");
	p->usb_base = reg[0];
	p->chgr_base = reg[1];

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	/*
	 * Left over from a restart in the middle of host mode (the PMIC keeps
	 * its registers across a reset): nothing is in host mode yet, undo it.
	 * The boot loader and the vendor kernel leave both bits clear.
	 */
	ret = regmap_read(p->regmap, p->usb_base + USB_OTG_CTL, &val);
	if (ret)
		return dev_err_probe(dev, ret, "USB_OTG_CTL\n");
	if (val & USB_OTG_EN) {
		dev_warn(dev, "host mode bits left set by the previous boot, clearing\n");
		regmap_update_bits(p->regmap, p->usb_base + USB_OTG_CTL,
				   USB_OTG_EN, 0);
		regmap_update_bits(p->regmap, p->chgr_base + CHGR_CHG_CTRL,
				   CHGR_ON_BAT_FORCE, 0);
	}

	platform_set_drvdata(pdev, p);

	cfg.dev = dev;
	cfg.driver_data = p;
	cfg.regmap = p->regmap;
	cfg.of_node = dev->of_node;
	cfg.init_data = of_get_regulator_init_data(dev, dev->of_node,
						   &ef60_usb_path_desc);

	rdev = devm_regulator_register(dev, &ef60_usb_path_desc, &cfg);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev), "regulator\n");

	return 0;
}

/*
 * Restart or power off while in host mode: the SMB347 driver switches its
 * boost off in its own shutdown; put the PM8941 back as well, so that the next
 * boot (and the boot loader's charging mode) finds the USB input usable.
 */
static void ef60_usb_path_shutdown(struct platform_device *pdev)
{
	struct ef60_usb_path *p = platform_get_drvdata(pdev);
	unsigned int val;

	if (!p || regmap_read(p->regmap, p->usb_base + USB_OTG_CTL, &val) ||
	    !(val & USB_OTG_EN))
		return;

	regmap_update_bits(p->regmap, p->usb_base + USB_OTG_CTL, USB_OTG_EN, 0);
	regmap_update_bits(p->regmap, p->chgr_base + CHGR_CHG_CTRL,
			   CHGR_ON_BAT_FORCE, p->saved_on_bat);
}

static const struct of_device_id ef60_usb_path_of_match[] = {
	{ .compatible = "pantech,ef60-usb-host-path" },
	{ }
};
MODULE_DEVICE_TABLE(of, ef60_usb_path_of_match);

static struct platform_driver ef60_usb_path_driver = {
	.probe	= ef60_usb_path_probe,
	.shutdown = ef60_usb_path_shutdown,
	.driver	= {
		.name		= "pantech-ef60-usb-host-path",
		.of_match_table	= ef60_usb_path_of_match,
	},
};
module_platform_driver(ef60_usb_path_driver);

MODULE_DESCRIPTION("Pantech IM-A900: PM8941 USB input path in USB host mode");
MODULE_LICENSE("GPL");
