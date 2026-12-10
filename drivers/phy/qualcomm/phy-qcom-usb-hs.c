// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016 Linaro Ltd
 */
#include <linux/module.h>
#include <linux/ulpi/driver.h>
#include <linux/ulpi/regs.h>
#include <linux/clk.h>
#include <linux/regulator/consumer.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/reset.h>
#include <linux/extcon.h>
#include <linux/notifier.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/sysfs.h>

#define ULPI_PWR_CLK_MNG_REG		0x88
# define ULPI_PWR_OTG_COMP_DISABLE	BIT(0)

#define ULPI_MISC_A			0x96
# define ULPI_MISC_A_VBUSVLDEXTSEL	BIT(1)
# define ULPI_MISC_A_VBUSVLDEXT		BIT(0)

/*
 * Battery charging (BC1.2) detection block of the Synopsys 28 nm HS PHY, the
 * registers the vendor msm_otg driver uses for SNPS_28NM_INTEGRATED_PHY
 * (msm_chg_* in drivers/usb/otg/msm_otg.c): a control register with set and
 * clear addresses, an output register and the alt interrupt registers.
 */
#define ULPI_CHG_DET_CTRL		0x84
# define CHG_DET_CTRL_COMP_EN		BIT(0)	/* charging comparators */
# define CHG_DET_CTRL_DET_EN		BIT(1)	/* detection sources on (0x2 in msm_otg) */
# define CHG_DET_CTRL_SECONDARY		BIT(3)	/* with DET_EN: secondary, D- source (0x8) */
# define CHG_DET_CTRL_DCD_EN		BIT(4)	/* data contact detection */
#define ULPI_CHG_DET_OUTPUT		0x87
# define CHG_DET_OUTPUT_CHG_DET		BIT(0)
# define CHG_DET_OUTPUT_DCD		BIT(1)
#define ULPI_ALT_INT_LATCH_CLR		0x92
#define ULPI_ALT_INT_EN_CLR		0x95

#define QCOM_HS_CHG_DCD_POLL_MS		50
#define QCOM_HS_CHG_DCD_TIMEOUT_MS	750	/* vendor MSM_CHG_DCD_TIMEOUT */
#define QCOM_HS_CHG_DET_MS		50	/* TVDPSRC_ON / TVDMSRC_ON */

enum qcom_usb_hs_chg_type {
	QCOM_HS_CHG_NONE,
	QCOM_HS_CHG_SDP,
	QCOM_HS_CHG_CDP,
	QCOM_HS_CHG_DCP,
	QCOM_HS_CHG_UNKNOWN,
};

static const char * const qcom_usb_hs_chg_names[] = {
	[QCOM_HS_CHG_NONE]	= "none",
	[QCOM_HS_CHG_SDP]	= "sdp",
	[QCOM_HS_CHG_CDP]	= "cdp",
	[QCOM_HS_CHG_DCP]	= "dcp",
	[QCOM_HS_CHG_UNKNOWN]	= "unknown",
};


struct ulpi_seq {
	u8 addr;
	u8 val;
};

struct qcom_usb_hs_phy {
	struct ulpi *ulpi;
	struct phy *phy;
	struct clk *ref_clk;
	struct clk *sleep_clk;
	struct regulator *v1p8;
	struct regulator *v3p3;
	struct reset_control *reset;
	struct extcon_dev *vbus_edev;
	struct notifier_block vbus_notify;

	/*
	 * Charger detection: once per VBUS session, in power_on before the
	 * controller can connect (pull up D+). cable_nb follows VBUS while the
	 * PHY is off too, so that a new cable is detected again.
	 */
	bool chg_detect;
	/*
	 * ID pin (second extcon entry, optional). Grounded = this port is the
	 * host and feeds VBUS itself: what the cable pin then shows is our own
	 * supply, not a charger, and a host must not drive D+ for detection.
	 */
	struct extcon_dev *id_edev;
	struct notifier_block cable_nb;
	struct mutex chg_lock;
	bool chg_pending;
	enum qcom_usb_hs_chg_type chg_type;

	struct ulpi_seq init_seq[];
};

static int qcom_usb_hs_chg_ctrl(struct ulpi *ulpi, bool set, u8 bits)
{
	return ulpi_write(ulpi, set ? ULPI_SET(ULPI_CHG_DET_CTRL) :
				      ULPI_CLR(ULPI_CHG_DET_CTRL), bits);
}

static int qcom_usb_hs_chg_output(struct ulpi *ulpi)
{
	return ulpi_read(ulpi, ULPI_CHG_DET_OUTPUT);
}

/*
 * BC1.2 detection as the vendor msm_chg_detect_work() does it on this PHY
 * (without the ACA, MHL and proprietary-charger parts): data contact
 * detection, then primary detection (SDP or a charging port), then
 * secondary detection (CDP or DCP). The controller is kept non-driving and
 * the line pull-downs off meanwhile; everything is put back afterwards.
 */
static enum qcom_usb_hs_chg_type qcom_usb_hs_detect_charger(struct qcom_usb_hs_phy *uphy)
{
	struct ulpi *ulpi = uphy->ulpi;
	enum qcom_usb_hs_chg_type type = QCOM_HS_CHG_UNKNOWN;
	int func_ctrl, otg_ctrl, out, t;
	bool dcd = false;

	func_ctrl = ulpi_read(ulpi, ULPI_FUNC_CTRL);
	otg_ctrl = ulpi_read(ulpi, ULPI_OTG_CTRL);
	if (func_ctrl < 0 || otg_ctrl < 0)
		return type;

	/* block on: non-driving, no pull-downs, detection and alt irqs clear */
	if (ulpi_write(ulpi, ULPI_FUNC_CTRL,
		       (func_ctrl & ~ULPI_FUNC_CTRL_OPMODE_MASK) |
		       ULPI_FUNC_CTRL_OPMODE_NONDRIVING) ||
	    ulpi_write(ulpi, ULPI_CLR(ULPI_OTG_CTRL),
		       ULPI_OTG_CTRL_DP_PULLDOWN | ULPI_OTG_CTRL_DM_PULLDOWN) ||
	    qcom_usb_hs_chg_ctrl(ulpi, false, 0x1f) ||
	    ulpi_write(ulpi, ULPI_ALT_INT_LATCH_CLR, 0x1f) ||
	    ulpi_write(ulpi, ULPI_ALT_INT_EN_CLR, 0x1f))
		goto restore;
	udelay(100);

	/* data contact detection */
	if (qcom_usb_hs_chg_ctrl(ulpi, true, CHG_DET_CTRL_DCD_EN))
		goto restore;
	for (t = 0; t < QCOM_HS_CHG_DCD_TIMEOUT_MS; t += QCOM_HS_CHG_DCD_POLL_MS) {
		msleep(QCOM_HS_CHG_DCD_POLL_MS);
		out = qcom_usb_hs_chg_output(ulpi);
		if (out < 0)
			goto restore;
		if (out & CHG_DET_OUTPUT_DCD) {
			dcd = true;
			break;
		}
	}
	if (qcom_usb_hs_chg_ctrl(ulpi, false, CHG_DET_CTRL_DCD_EN))
		goto restore;

	/* primary detection */
	if (qcom_usb_hs_chg_ctrl(ulpi, true, CHG_DET_CTRL_DET_EN) ||
	    qcom_usb_hs_chg_ctrl(ulpi, true, CHG_DET_CTRL_COMP_EN))
		goto restore;
	msleep(QCOM_HS_CHG_DET_MS);
	out = qcom_usb_hs_chg_output(ulpi);
	if (out < 0 ||
	    qcom_usb_hs_chg_ctrl(ulpi, false, CHG_DET_CTRL_DET_EN | CHG_DET_CTRL_COMP_EN))
		goto restore;
	msleep(20);

	if (!(out & CHG_DET_OUTPUT_CHG_DET)) {
		type = QCOM_HS_CHG_SDP;
		goto restore;
	}

	/* secondary detection */
	if (qcom_usb_hs_chg_ctrl(ulpi, true, CHG_DET_CTRL_SECONDARY) ||
	    qcom_usb_hs_chg_ctrl(ulpi, true, CHG_DET_CTRL_DET_EN) ||
	    qcom_usb_hs_chg_ctrl(ulpi, true, CHG_DET_CTRL_COMP_EN))
		goto restore;
	msleep(QCOM_HS_CHG_DET_MS);
	out = qcom_usb_hs_chg_output(ulpi);
	if (out >= 0)
		type = (out & CHG_DET_OUTPUT_CHG_DET) ? QCOM_HS_CHG_DCP :
							QCOM_HS_CHG_CDP;

restore:
	/* block off */
	qcom_usb_hs_chg_ctrl(ulpi, false, 0x3f);
	ulpi_write(ulpi, ULPI_ALT_INT_LATCH_CLR, 0x1f);
	ulpi_write(ulpi, ULPI_ALT_INT_EN_CLR, 0x1f);
	ulpi_write(ulpi, ULPI_OTG_CTRL, otg_ctrl);
	ulpi_write(ulpi, ULPI_FUNC_CTRL, func_ctrl);

	dev_info(&ulpi->dev, "charger detection: %s (data contact %s)\n",
		 qcom_usb_hs_chg_names[type], dcd ? "seen" : "timed out");

	return type;
}

static int qcom_usb_hs_phy_cable_notifier(struct notifier_block *nb,
					  unsigned long event, void *ptr)
{
	struct qcom_usb_hs_phy *uphy = container_of(nb, struct qcom_usb_hs_phy,
						    cable_nb);

	/* the cable went away: the next VBUS session is a new cable */
	if (!event) {
		mutex_lock(&uphy->chg_lock);
		uphy->chg_pending = true;
		uphy->chg_type = QCOM_HS_CHG_NONE;
		mutex_unlock(&uphy->chg_lock);
		sysfs_notify(&uphy->ulpi->dev.kobj, NULL, "charger_type");
	}

	return NOTIFY_DONE;
}

static ssize_t charger_type_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_usb_hs_phy *uphy = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", qcom_usb_hs_chg_names[READ_ONCE(uphy->chg_type)]);
}
static DEVICE_ATTR_RO(charger_type);

static int qcom_usb_hs_phy_set_mode(struct phy *phy,
				    enum phy_mode mode, int submode)
{
	struct qcom_usb_hs_phy *uphy = phy_get_drvdata(phy);
	u8 addr;
	int ret;

	if (!uphy->vbus_edev) {
		u8 val = 0;

		switch (mode) {
		case PHY_MODE_USB_OTG:
		case PHY_MODE_USB_HOST:
			val |= ULPI_INT_IDGRD;
			fallthrough;
		case PHY_MODE_USB_DEVICE:
			val |= ULPI_INT_SESS_VALID;
			break;
		default:
			break;
		}

		ret = ulpi_write(uphy->ulpi, ULPI_USB_INT_EN_RISE, val);
		if (ret)
			return ret;
		ret = ulpi_write(uphy->ulpi, ULPI_USB_INT_EN_FALL, val);
	} else {
		switch (mode) {
		case PHY_MODE_USB_OTG:
		case PHY_MODE_USB_DEVICE:
			addr = ULPI_SET(ULPI_MISC_A);
			break;
		case PHY_MODE_USB_HOST:
			addr = ULPI_CLR(ULPI_MISC_A);
			break;
		default:
			return -EINVAL;
		}

		ret = ulpi_write(uphy->ulpi, ULPI_SET(ULPI_PWR_CLK_MNG_REG),
				 ULPI_PWR_OTG_COMP_DISABLE);
		if (ret)
			return ret;
		ret = ulpi_write(uphy->ulpi, addr, ULPI_MISC_A_VBUSVLDEXTSEL);
	}

	return ret;
}

static int
qcom_usb_hs_phy_vbus_notifier(struct notifier_block *nb, unsigned long event,
			      void *ptr)
{
	struct qcom_usb_hs_phy *uphy;
	u8 addr;

	uphy = container_of(nb, struct qcom_usb_hs_phy, vbus_notify);

	if (event)
		addr = ULPI_SET(ULPI_MISC_A);
	else
		addr = ULPI_CLR(ULPI_MISC_A);

	return ulpi_write(uphy->ulpi, addr, ULPI_MISC_A_VBUSVLDEXT);
}

static int qcom_usb_hs_phy_power_on(struct phy *phy)
{
	struct qcom_usb_hs_phy *uphy = phy_get_drvdata(phy);
	struct ulpi *ulpi = uphy->ulpi;
	const struct ulpi_seq *seq;
	int ret, state;

	ret = clk_prepare_enable(uphy->ref_clk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(uphy->sleep_clk);
	if (ret)
		goto err_sleep;

	ret = regulator_set_load(uphy->v1p8, 50000);
	if (ret < 0)
		goto err_1p8;

	ret = regulator_enable(uphy->v1p8);
	if (ret)
		goto err_1p8;

	ret = regulator_set_voltage_triplet(uphy->v3p3, 3050000, 3300000,
					    3300000);
	if (ret)
		goto err_3p3;

	ret = regulator_set_load(uphy->v3p3, 50000);
	if (ret < 0)
		goto err_3p3;

	ret = regulator_enable(uphy->v3p3);
	if (ret)
		goto err_3p3;

	for (seq = uphy->init_seq; seq->addr; seq++) {
		ret = ulpi_write(ulpi, ULPI_EXT_VENDOR_SPECIFIC + seq->addr,
				 seq->val);
		if (ret)
			goto err_ulpi;
	}

	if (uphy->reset) {
		ret = reset_control_reset(uphy->reset);
		if (ret)
			goto err_ulpi;
	}

	/*
	 * A new cable: find out what it is before the controller can start
	 * (it has not pulled D+ up yet). Not again while the same cable stays:
	 * the PHY is also powered on again on a live bus (runtime resume).
	 */
	if (uphy->chg_detect && uphy->vbus_edev &&
	    !(uphy->id_edev &&
	      extcon_get_state(uphy->id_edev, EXTCON_USB_HOST) > 0) &&
	    extcon_get_state(uphy->vbus_edev, EXTCON_USB) > 0) {
		bool detected = false;

		mutex_lock(&uphy->chg_lock);
		if (uphy->chg_pending) {
			uphy->chg_pending = false;
			uphy->chg_type = qcom_usb_hs_detect_charger(uphy);
			detected = true;
		}
		mutex_unlock(&uphy->chg_lock);
		if (detected)
			sysfs_notify(&ulpi->dev.kobj, NULL, "charger_type");
	}

	if (uphy->vbus_edev) {
		state = extcon_get_state(uphy->vbus_edev, EXTCON_USB);
		/* setup initial state */
		qcom_usb_hs_phy_vbus_notifier(&uphy->vbus_notify, state,
					      uphy->vbus_edev);
		ret = extcon_register_notifier(uphy->vbus_edev, EXTCON_USB,
					       &uphy->vbus_notify);
		if (ret)
			goto err_ulpi;
	}

	return 0;
err_ulpi:
	regulator_disable(uphy->v3p3);
err_3p3:
	regulator_disable(uphy->v1p8);
err_1p8:
	clk_disable_unprepare(uphy->sleep_clk);
err_sleep:
	clk_disable_unprepare(uphy->ref_clk);
	return ret;
}

static int qcom_usb_hs_phy_power_off(struct phy *phy)
{
	struct qcom_usb_hs_phy *uphy = phy_get_drvdata(phy);

	if (uphy->vbus_edev)
		extcon_unregister_notifier(uphy->vbus_edev, EXTCON_USB,
					   &uphy->vbus_notify);
	regulator_disable(uphy->v3p3);
	regulator_disable(uphy->v1p8);
	clk_disable_unprepare(uphy->sleep_clk);
	clk_disable_unprepare(uphy->ref_clk);

	return 0;
}

static const struct phy_ops qcom_usb_hs_phy_ops = {
	.power_on = qcom_usb_hs_phy_power_on,
	.power_off = qcom_usb_hs_phy_power_off,
	.set_mode = qcom_usb_hs_phy_set_mode,
	.owner = THIS_MODULE,
};

static int qcom_usb_hs_phy_probe(struct ulpi *ulpi)
{
	struct qcom_usb_hs_phy *uphy;
	struct phy_provider *p;
	struct clk *clk;
	struct regulator *reg;
	struct reset_control *reset;
	int size;
	int ret;

	size = of_property_count_u8_elems(ulpi->dev.of_node, "qcom,init-seq");
	if (size < 0)
		size = 0;

	uphy = devm_kzalloc(&ulpi->dev, struct_size(uphy, init_seq, (size / 2) + 1), GFP_KERNEL);
	if (!uphy)
		return -ENOMEM;
	ulpi_set_drvdata(ulpi, uphy);
	uphy->ulpi = ulpi;

	ret = of_property_read_u8_array(ulpi->dev.of_node, "qcom,init-seq",
					(u8 *)uphy->init_seq, size);
	if (ret && size)
		return ret;
	/* NUL terminate */
	uphy->init_seq[size / 2].addr = uphy->init_seq[size / 2].val = 0;

	uphy->ref_clk = clk = devm_clk_get(&ulpi->dev, "ref");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	uphy->sleep_clk = clk = devm_clk_get(&ulpi->dev, "sleep");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	uphy->v1p8 = reg = devm_regulator_get(&ulpi->dev, "v1p8");
	if (IS_ERR(reg))
		return PTR_ERR(reg);

	uphy->v3p3 = reg = devm_regulator_get(&ulpi->dev, "v3p3");
	if (IS_ERR(reg))
		return PTR_ERR(reg);

	uphy->reset = reset = devm_reset_control_get(&ulpi->dev, "por");
	if (IS_ERR(reset)) {
		if (PTR_ERR(reset) == -EPROBE_DEFER)
			return PTR_ERR(reset);
		uphy->reset = NULL;
	}

	uphy->phy = devm_phy_create(&ulpi->dev, ulpi->dev.of_node,
				    &qcom_usb_hs_phy_ops);
	if (IS_ERR(uphy->phy))
		return PTR_ERR(uphy->phy);

	uphy->vbus_edev = extcon_get_edev_by_phandle(&ulpi->dev, 0);
	if (IS_ERR(uphy->vbus_edev)) {
		if (PTR_ERR(uphy->vbus_edev) != -ENODEV)
			return PTR_ERR(uphy->vbus_edev);
		uphy->vbus_edev = NULL;
	}

	uphy->vbus_notify.notifier_call = qcom_usb_hs_phy_vbus_notifier;
	phy_set_drvdata(uphy->phy, uphy);

	mutex_init(&uphy->chg_lock);
	uphy->chg_pending = true;
	uphy->chg_type = QCOM_HS_CHG_NONE;
	uphy->chg_detect = of_property_read_bool(ulpi->dev.of_node,
						 "qcom,charger-detection");
	if (uphy->chg_detect && uphy->vbus_edev) {
		uphy->id_edev = extcon_get_edev_by_phandle(&ulpi->dev, 1);
		if (IS_ERR(uphy->id_edev)) {
			if (PTR_ERR(uphy->id_edev) == -EPROBE_DEFER)
				return -EPROBE_DEFER;
			uphy->id_edev = NULL;
		}
		uphy->cable_nb.notifier_call = qcom_usb_hs_phy_cable_notifier;
		ret = devm_extcon_register_notifier(&ulpi->dev, uphy->vbus_edev,
						    EXTCON_USB, &uphy->cable_nb);
		if (ret)
			return ret;
	}

	p = devm_of_phy_provider_register(&ulpi->dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(p);
}

static const struct of_device_id qcom_usb_hs_phy_match[] = {
	{ .compatible = "qcom,usb-hs-phy", },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_usb_hs_phy_match);

static struct attribute *qcom_usb_hs_phy_attrs[] = {
	&dev_attr_charger_type.attr,
	NULL
};
ATTRIBUTE_GROUPS(qcom_usb_hs_phy);

static struct ulpi_driver qcom_usb_hs_phy_driver = {
	.probe = qcom_usb_hs_phy_probe,
	.driver = {
		.name = "qcom_usb_hs_phy",
		.of_match_table = qcom_usb_hs_phy_match,
		.dev_groups = qcom_usb_hs_phy_groups,
	},
};
module_ulpi_driver(qcom_usb_hs_phy_driver);

MODULE_DESCRIPTION("Qualcomm USB HS phy");
MODULE_LICENSE("GPL v2");
