// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2010, Code Aurora Forum. All rights reserved. */

#include <linux/alarmtimer.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/usb/chipidea.h>
#include <linux/clk.h>
#include <linux/reset.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/io.h>
#include <linux/reset-controller.h>
#include <linux/extcon.h>
#include <linux/of.h>

#include "ci.h"
#include "bits.h"

#define HS_PHY_AHB_MODE			0x0098

#define HS_PHY_GENCONFIG		0x009c
#define HS_PHY_TXFIFO_IDLE_FORCE_DIS	BIT(4)

#define HS_PHY_GENCONFIG_2		0x00a0
#define HS_PHY_SESS_VLD_CTRL_EN		BIT(7)
#define HS_PHY_ULPI_TX_PKT_EN_CLR_FIX	BIT(19)

#define HSPHY_SESS_VLD_CTRL		BIT(25)

/*
 * USBCMD bits of the MSM link for low power mode: with the PHY clock stopped
 * the PHY can still raise the (level) interrupt asynchronously, e.g. when
 * VBUS appears; STP blocks data from the PHY meanwhile.
 */
#define HS_USBCMD_ASYNC_INTR_CTRL	BIT(29)
#define HS_USBCMD_ULPI_STP_CTRL		BIT(30)

/* vendor registers of the integrated (45 nm) ULPI PHY, as used by msm_otg */
#define HS_PHY_ULPI_INT_LATCH		0x14	/* clear on read */
#define HS_PHY_ULPI_LPM_CFG		0x30
#define HS_PHY_ULPI_LPM_COMPARATORS_ON	0x01

/* Vendor base starts at 0x200 beyond CI base */
#define HS_PHY_CTRL			0x0040
#define HS_PHY_SEC_CTRL			0x0078
#define HS_PHY_DIG_CLAMP_N		BIT(16)
#define HS_PHY_POR_ASSERT		BIT(0)

struct ci_hdrc_msm {
	struct platform_device *ci;
	struct clk *core_clk;
	struct clk *iface_clk;
	struct clk *fs_clk;
	struct ci_hdrc_platform_data pdata;
	struct reset_controller_dev rcdev;
	bool secondary_phy;
	bool hsic;
	bool lpm_wakeup;
	struct alarm vbus_poll_alarm;
	int async_irq;
	bool async_armed;
	void __iomem *base;
};

/*
 * The interrupt of the controller in low power mode. With the PHY clock
 * stopped the core interrupt cannot fire; what the PHY's comparators see
 * (VBUS appearing) arrives on a line of its own, the vendor's "async_irq"
 * (msm_otg: rising edge, enabled and wake-armed only in low power mode).
 * Only the core interrupt was described for this controller, so a cable
 * plugged into a sleeping phone was noticed by the once-a-minute alarm at
 * best.
 *
 * The interrupt only has to end the system suspend; ci_resume() takes the
 * controller out of low power mode and re-reads the session-valid bit.
 */
static irqreturn_t ci_hdrc_msm_async_irq(int irq, void *data)
{
	struct ci_hdrc_msm *msm_ci = data;

	pm_wakeup_event(msm_ci->ci->dev.parent, 2000);
	dev_info(msm_ci->ci->dev.parent, "cable event in low power mode\n");
	return IRQ_HANDLED;
}

/*
 * Second line for cable detection during system sleep. The asynchronous PHY
 * interrupt below is the vendor's mechanism, but it cannot be tested without
 * somebody pulling and plugging the cable. What is proven on this hardware is
 * that every system resume re-reads the session-valid bit (ci_resume()) and
 * attaches the gadget when a cable has appeared. So wake the system once a
 * minute while the controller is in low power mode: a cable plugged into a
 * sleeping phone is then noticed after 60 s at the latest, whatever the
 * interrupt does. The alarm only has to end the suspend; it has no work.
 */
#define CI_HDRC_MSM_VBUS_POLL_S		60

static void ci_hdrc_msm_vbus_poll_alarm(struct alarm *alarm, ktime_t now)
{
}

/*
 * Low power mode with cable detection (boards with "wakeup-source" on the
 * controller node).
 *
 * Mainline only stops the PHY clock (PHCD). Nothing then tells the system
 * that a cable was plugged in while it slept: the Pantech IM-A900 stayed
 * invisible to the host - and did not start charging - until something else
 * woke it. The vendor driver (msm_otg_suspend(), PHY controlled VBUS) keeps
 * the PHY's VBUS/ID comparators on in low power mode and enables the
 * asynchronous interrupt; the controller interrupt is then a wakeup source
 * (ci_suspend() arms it when the device may wake the system). Same sequence
 * here: clear the PHY's interrupt latch, comparators on, PHCD, then
 * ASYNC_INTR_CTRL | ULPI_STP_CTRL; undone in the reverse order.
 */
static void ci_hdrc_msm_enter_lpm(struct ci_hdrc *ci, bool enable)
{
	struct ci_hdrc_msm *msm_ci = dev_get_drvdata(ci->dev->parent);
	bool lpm = !!hw_read(ci, OP_PORTSC, PORTSC_PHCD(0));
	/*
	 * Boards that get VBUS from an extcon (charger pin) are told about the
	 * cable by that device, which wakes the system itself: the PHY's
	 * comparators are switched off there (phy-qcom-usb-hs), and neither the
	 * asynchronous interrupt nor the once-a-minute alarm has anything to do.
	 */
	bool poll = msm_ci->lpm_wakeup && IS_ERR(ci->platdata->vbus_extcon.edev);
	bool wake = poll && !msm_ci->hsic && ci->ulpi_ops.write;
	/*
	 * Bus suspend with a host on the cable (extcon boards too): the pull-up stays on
	 * (udc_suspend()), and the host ending the suspend or resetting the port has to end
	 * our sleep. With the PHY clock stopped only the asynchronous interrupt can say so.
	 */
	bool bus = msm_ci->lpm_wakeup && !msm_ci->hsic && usb_gadget_ef60_bus_sleep() &&
		   ci->gadget.state == USB_STATE_SUSPENDED;

	if (enable) {
		if (lpm)
			return;
		if (wake) {
			ci->ulpi_ops.read(ci->dev, HS_PHY_ULPI_INT_LATCH);
			ci->ulpi_ops.write(ci->dev, HS_PHY_ULPI_LPM_CFG,
					   HS_PHY_ULPI_LPM_COMPARATORS_ON);
		}
		hw_write(ci, OP_PORTSC, PORTSC_PHCD(0), PORTSC_PHCD(0));
		if (wake || bus)
			hw_write(ci, OP_USBCMD,
				 HS_USBCMD_ASYNC_INTR_CTRL | HS_USBCMD_ULPI_STP_CTRL,
				 HS_USBCMD_ASYNC_INTR_CTRL | HS_USBCMD_ULPI_STP_CTRL);
		if ((wake || bus) && msm_ci->async_irq > 0 && !msm_ci->async_armed) {
			msm_ci->async_armed = true;
			enable_irq_wake(msm_ci->async_irq);
			enable_irq(msm_ci->async_irq);
		}
		if (poll)
			alarm_start_timer(&msm_ci->vbus_poll_alarm,
					  ktime_set(CI_HDRC_MSM_VBUS_POLL_S, 0), true);
	} else {
		if (msm_ci->lpm_wakeup)
			alarm_try_to_cancel(&msm_ci->vbus_poll_alarm);
		if (msm_ci->async_armed) {
			msm_ci->async_armed = false;
			disable_irq(msm_ci->async_irq);
			disable_irq_wake(msm_ci->async_irq);
		}
		hw_write(ci, OP_USBCMD,
			 HS_USBCMD_ASYNC_INTR_CTRL | HS_USBCMD_ULPI_STP_CTRL, 0);
		if (lpm)
			hw_write(ci, OP_PORTSC, PORTSC_PHCD(0), 0);
	}
}

static int
ci_hdrc_msm_por_reset(struct reset_controller_dev *r, unsigned long id)
{
	struct ci_hdrc_msm *ci_msm = container_of(r, struct ci_hdrc_msm, rcdev);
	void __iomem *addr = ci_msm->base;
	u32 val;

	if (id)
		addr += HS_PHY_SEC_CTRL;
	else
		addr += HS_PHY_CTRL;

	val = readl_relaxed(addr);
	val |= HS_PHY_POR_ASSERT;
	writel(val, addr);
	/*
	 * wait for minimum 10 microseconds as suggested by manual.
	 * Use a slightly larger value since the exact value didn't
	 * work 100% of the time.
	 */
	udelay(12);
	val &= ~HS_PHY_POR_ASSERT;
	writel(val, addr);

	return 0;
}

static const struct reset_control_ops ci_hdrc_msm_reset_ops = {
	.reset = ci_hdrc_msm_por_reset,
};

static int ci_hdrc_msm_notify_event(struct ci_hdrc *ci, unsigned event)
{
	struct device *dev = ci->dev->parent;
	struct ci_hdrc_msm *msm_ci = dev_get_drvdata(dev);
	int ret;

	switch (event) {
	case CI_HDRC_CONTROLLER_RESET_EVENT:
		dev_dbg(dev, "CI_HDRC_CONTROLLER_RESET_EVENT received\n");

		hw_phymode_configure(ci);
		if (msm_ci->secondary_phy) {
			u32 val = readl_relaxed(msm_ci->base + HS_PHY_SEC_CTRL);
			val |= HS_PHY_DIG_CLAMP_N;
			writel_relaxed(val, msm_ci->base + HS_PHY_SEC_CTRL);
		}

		ret = phy_init(ci->phy);
		if (ret)
			return ret;

		ret = phy_power_on(ci->phy);
		if (ret) {
			phy_exit(ci->phy);
			return ret;
		}

		/* use AHB transactor, allow posted data writes */
		hw_write_id_reg(ci, HS_PHY_AHB_MODE, 0xffffffff, 0x8);

		/* workaround for rx buffer collision issue */
		hw_write_id_reg(ci, HS_PHY_GENCONFIG,
				HS_PHY_TXFIFO_IDLE_FORCE_DIS, 0);

		if (!msm_ci->hsic)
			hw_write_id_reg(ci, HS_PHY_GENCONFIG_2,
					HS_PHY_ULPI_TX_PKT_EN_CLR_FIX, 0);

		if (!IS_ERR(ci->platdata->vbus_extcon.edev) || ci->role_switch) {
			hw_write_id_reg(ci, HS_PHY_GENCONFIG_2,
					HS_PHY_SESS_VLD_CTRL_EN,
					HS_PHY_SESS_VLD_CTRL_EN);
			hw_write(ci, OP_USBCMD, HSPHY_SESS_VLD_CTRL,
				 HSPHY_SESS_VLD_CTRL);

		}
		break;
	case CI_HDRC_CONTROLLER_STOPPED_EVENT:
		dev_dbg(dev, "CI_HDRC_CONTROLLER_STOPPED_EVENT received\n");
		phy_power_off(ci->phy);
		phy_exit(ci->phy);
		break;
	default:
		dev_dbg(dev, "unknown ci_hdrc event\n");
		break;
	}

	return 0;
}

static int ci_hdrc_msm_mux_phy(struct ci_hdrc_msm *ci,
			       struct platform_device *pdev)
{
	struct regmap *regmap;
	struct device *dev = &pdev->dev;
	struct of_phandle_args args;
	u32 val;
	int ret;

	ret = of_parse_phandle_with_fixed_args(dev->of_node, "phy-select", 2, 0,
					       &args);
	if (ret)
		return 0;

	regmap = syscon_node_to_regmap(args.np);
	of_node_put(args.np);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	ret = regmap_write(regmap, args.args[0], args.args[1]);
	if (ret)
		return ret;

	ci->secondary_phy = !!args.args[1];
	if (ci->secondary_phy) {
		val = readl_relaxed(ci->base + HS_PHY_SEC_CTRL);
		val |= HS_PHY_DIG_CLAMP_N;
		writel_relaxed(val, ci->base + HS_PHY_SEC_CTRL);
	}

	return 0;
}

static int ci_hdrc_msm_probe(struct platform_device *pdev)
{
	struct ci_hdrc_msm *ci;
	struct platform_device *plat_ci;
	struct clk *clk;
	struct reset_control *reset;
	int ret;
	struct device_node *ulpi_node, *phy_node;

	dev_dbg(&pdev->dev, "ci_hdrc_msm_probe\n");

	ci = devm_kzalloc(&pdev->dev, sizeof(*ci), GFP_KERNEL);
	if (!ci)
		return -ENOMEM;
	platform_set_drvdata(pdev, ci);

	ci->pdata.name = "ci_hdrc_msm";
	ci->pdata.capoffset = DEF_CAPOFFSET;
	ci->pdata.flags	= CI_HDRC_REGS_SHARED | CI_HDRC_DISABLE_STREAMING |
			  CI_HDRC_OVERRIDE_AHB_BURST |
			  CI_HDRC_OVERRIDE_PHY_CONTROL;
	ci->pdata.notify_event = ci_hdrc_msm_notify_event;
	ci->lpm_wakeup = of_property_read_bool(pdev->dev.of_node, "wakeup-source");
	if (ci->lpm_wakeup) {
		ci->pdata.enter_lpm = ci_hdrc_msm_enter_lpm;
		alarm_init(&ci->vbus_poll_alarm, ALARM_BOOTTIME,
			   ci_hdrc_msm_vbus_poll_alarm);
	}

	reset = devm_reset_control_get(&pdev->dev, "core");
	if (IS_ERR(reset))
		return PTR_ERR(reset);

	ci->core_clk = clk = devm_clk_get(&pdev->dev, "core");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ci->iface_clk = clk = devm_clk_get(&pdev->dev, "iface");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ci->fs_clk = clk = devm_clk_get_optional(&pdev->dev, "fs");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ci->base = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(ci->base))
		return PTR_ERR(ci->base);

	ci->rcdev.owner = THIS_MODULE;
	ci->rcdev.ops = &ci_hdrc_msm_reset_ops;
	ci->rcdev.of_node = pdev->dev.of_node;
	ci->rcdev.nr_resets = 2;
	ret = devm_reset_controller_register(&pdev->dev, &ci->rcdev);
	if (ret)
		return ret;

	ret = clk_prepare_enable(ci->fs_clk);
	if (ret)
		return ret;

	reset_control_assert(reset);
	usleep_range(10000, 12000);
	reset_control_deassert(reset);

	clk_disable_unprepare(ci->fs_clk);

	ret = clk_prepare_enable(ci->core_clk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(ci->iface_clk);
	if (ret)
		goto err_iface;

	ret = ci_hdrc_msm_mux_phy(ci, pdev);
	if (ret)
		goto err_mux;

	ulpi_node = of_get_child_by_name(pdev->dev.of_node, "ulpi");
	if (ulpi_node) {
		phy_node = of_get_next_available_child(ulpi_node, NULL);
		ci->hsic = of_device_is_compatible(phy_node, "qcom,usb-hsic-phy");
		of_node_put(phy_node);
	}
	of_node_put(ulpi_node);

	plat_ci = ci_hdrc_add_device(&pdev->dev, pdev->resource,
				     pdev->num_resources, &ci->pdata);
	if (IS_ERR(plat_ci)) {
		ret = PTR_ERR(plat_ci);
		if (ret != -EPROBE_DEFER)
			dev_err(&pdev->dev, "ci_hdrc_add_device failed!\n");
		goto err_mux;
	}

	ci->ci = plat_ci;

	if (ci->lpm_wakeup) {
		ci->async_irq = platform_get_irq_byname_optional(pdev, "async");
		if (ci->async_irq > 0) {
			ret = devm_request_irq(&pdev->dev, ci->async_irq,
					       ci_hdrc_msm_async_irq,
					       IRQF_TRIGGER_RISING | IRQF_NO_AUTOEN,
					       "ci_hdrc_msm_async", ci);
			if (ret) {
				dev_warn(&pdev->dev,
					 "no asynchronous interrupt (%d)\n", ret);
				ci->async_irq = 0;
			} else {
				device_init_wakeup(&pdev->dev, true);
			}
		}
	}

	pm_runtime_set_active(&pdev->dev);
	pm_runtime_no_callbacks(&pdev->dev);
	pm_runtime_enable(&pdev->dev);

	return 0;

err_mux:
	clk_disable_unprepare(ci->iface_clk);
err_iface:
	clk_disable_unprepare(ci->core_clk);
	return ret;
}

static void ci_hdrc_msm_remove(struct platform_device *pdev)
{
	struct ci_hdrc_msm *ci = platform_get_drvdata(pdev);

	pm_runtime_disable(&pdev->dev);
	ci_hdrc_remove_device(ci->ci);
	clk_disable_unprepare(ci->iface_clk);
	clk_disable_unprepare(ci->core_clk);
}

static const struct of_device_id msm_ci_dt_match[] = {
	{ .compatible = "qcom,ci-hdrc", },
	{ }
};
MODULE_DEVICE_TABLE(of, msm_ci_dt_match);

static struct platform_driver ci_hdrc_msm_driver = {
	.probe = ci_hdrc_msm_probe,
	.remove = ci_hdrc_msm_remove,
	.driver = {
		.name = "msm_hsusb",
		.of_match_table = msm_ci_dt_match,
	},
};

module_platform_driver(ci_hdrc_msm_driver);

MODULE_ALIAS("platform:msm_hsusb");
MODULE_ALIAS("platform:ci13xxx_msm");
MODULE_DESCRIPTION("ChipIdea Highspeed Dual Role Controller");
MODULE_LICENSE("GPL v2");
