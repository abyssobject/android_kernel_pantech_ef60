/*
 * SPDX-License-Identifier: GPL-2.0
 * Copyright (c) 2018, The Linux Foundation
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interconnect.h>
#include <linux/irq.h>
#include <linux/irqchip.h>
#include <linux/irqdesc.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>

#include <linux/soc/qcom/ubwc.h>

#include "msm_kms.h"

#include <generated/mdss.xml.h>

#define MIN_IB_BW	400000000UL /* Min ib vote 400MB */

struct msm_mdss_data {
	u32 reg_bus_bw;
};

struct msm_mdss {
	struct device *dev;

	void __iomem *mmio;
	struct clk_bulk_data *clocks;
	size_t num_clocks;
	bool is_mdp5;
	struct {
		unsigned long enabled_mask;
		struct irq_domain *domain;
	} irq_controller;
	const struct qcom_ubwc_cfg_data *mdss_data;
	u32 reg_bus_bw;
	struct icc_path *mdp_path[2];
	u32 num_mdp_paths;
	struct icc_path *reg_bus_path;
};

static int msm_mdss_parse_data_bus_icc_path(struct device *dev,
					    struct msm_mdss *msm_mdss)
{
	struct icc_path *path0;
	struct icc_path *path1;
	struct icc_path *reg_bus_path;

	path0 = devm_of_icc_get(dev, "mdp0-mem");
	if (IS_ERR_OR_NULL(path0))
		return PTR_ERR_OR_ZERO(path0);

	msm_mdss->mdp_path[0] = path0;
	msm_mdss->num_mdp_paths = 1;

	path1 = devm_of_icc_get(dev, "mdp1-mem");
	if (!IS_ERR_OR_NULL(path1)) {
		msm_mdss->mdp_path[1] = path1;
		msm_mdss->num_mdp_paths++;
	}

	reg_bus_path = of_icc_get(dev, "cpu-cfg");
	if (!IS_ERR_OR_NULL(reg_bus_path))
		msm_mdss->reg_bus_path = reg_bus_path;

	return 0;
}

static void msm_mdss_irq(struct irq_desc *desc)
{
	struct msm_mdss *msm_mdss = irq_desc_get_handler_data(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	u32 interrupts;

	chained_irq_enter(chip, desc);

	interrupts = readl_relaxed(msm_mdss->mmio + REG_MDSS_HW_INTR_STATUS);

	while (interrupts) {
		irq_hw_number_t hwirq = fls(interrupts) - 1;
		int rc;

		rc = generic_handle_domain_irq(msm_mdss->irq_controller.domain,
					       hwirq);
		if (rc < 0) {
			dev_err(msm_mdss->dev, "handle irq fail: irq=%lu rc=%d\n",
				  hwirq, rc);
			break;
		}

		interrupts &= ~(1 << hwirq);
	}

	chained_irq_exit(chip, desc);
}

static void msm_mdss_irq_mask(struct irq_data *irqd)
{
	struct msm_mdss *msm_mdss = irq_data_get_irq_chip_data(irqd);

	/* memory barrier */
	smp_mb__before_atomic();
	clear_bit(irqd->hwirq, &msm_mdss->irq_controller.enabled_mask);
	/* memory barrier */
	smp_mb__after_atomic();
}

static void msm_mdss_irq_unmask(struct irq_data *irqd)
{
	struct msm_mdss *msm_mdss = irq_data_get_irq_chip_data(irqd);

	/* memory barrier */
	smp_mb__before_atomic();
	set_bit(irqd->hwirq, &msm_mdss->irq_controller.enabled_mask);
	/* memory barrier */
	smp_mb__after_atomic();
}

static struct irq_chip msm_mdss_irq_chip = {
	.name = "msm_mdss",
	.irq_mask = msm_mdss_irq_mask,
	.irq_unmask = msm_mdss_irq_unmask,
};

static struct lock_class_key msm_mdss_lock_key, msm_mdss_request_key;

static int msm_mdss_irqdomain_map(struct irq_domain *domain,
		unsigned int irq, irq_hw_number_t hwirq)
{
	struct msm_mdss *msm_mdss = domain->host_data;

	irq_set_lockdep_class(irq, &msm_mdss_lock_key, &msm_mdss_request_key);
	irq_set_chip_and_handler(irq, &msm_mdss_irq_chip, handle_level_irq);

	return irq_set_chip_data(irq, msm_mdss);
}

static const struct irq_domain_ops msm_mdss_irqdomain_ops = {
	.map = msm_mdss_irqdomain_map,
	.xlate = irq_domain_xlate_onecell,
};

static int _msm_mdss_irq_domain_add(struct msm_mdss *msm_mdss)
{
	struct device *dev;
	struct irq_domain *domain;

	dev = msm_mdss->dev;

	domain = irq_domain_create_linear(dev_fwnode(dev), 32, &msm_mdss_irqdomain_ops, msm_mdss);
	if (!domain) {
		dev_err(dev, "failed to add irq_domain\n");
		return -EINVAL;
	}

	msm_mdss->irq_controller.enabled_mask = 0;
	msm_mdss->irq_controller.domain = domain;

	return 0;
}

static void msm_mdss_4x_setup_ubwc(struct msm_mdss *msm_mdss)
{
	const struct qcom_ubwc_cfg_data *data = msm_mdss->mdss_data;
	u32 value = MDSS_UBWC_STATIC_UBWC_SWIZZLE(qcom_ubwc_swizzle(data) &
						  UBWC_SWIZZLE_ENABLE_LVL1) |
		    MDSS_UBWC_STATIC_HIGHEST_BANK_BIT(data->highest_bank_bit - 13);

	value |= MDSS_UBWC_STATIC_UBWC_MIN_ACC_LEN(qcom_ubwc_min_acc_length_64b(data));

	writel_relaxed(value, msm_mdss->mmio + REG_MDSS_UBWC_STATIC);
}

static void msm_mdss_5x_setup_ubwc(struct msm_mdss *msm_mdss)
{
	const struct qcom_ubwc_cfg_data *data = msm_mdss->mdss_data;
	u32 value = MDSS_UBWC_STATIC_UBWC_SWIZZLE(qcom_ubwc_swizzle(data) &
						  UBWC_SWIZZLE_ENABLE_LVL1) |
		    MDSS_UBWC_STATIC_HIGHEST_BANK_BIT(data->highest_bank_bit - 13);

	if (qcom_ubwc_macrotile_mode(data))
		value |= MDSS_UBWC_STATIC_MACROTILE_MODE;

	if (qcom_ubwc_enable_amsbc(data))
		value |= MDSS_UBWC_STATIC_UBWC_AMSBC;

	value |= MDSS_UBWC_STATIC_UBWC_MIN_ACC_LEN(qcom_ubwc_min_acc_length_64b(data));

	writel_relaxed(value, msm_mdss->mmio + REG_MDSS_UBWC_STATIC);
}

static void msm_mdss_6x_setup_ubwc(struct msm_mdss *msm_mdss)
{
	const struct qcom_ubwc_cfg_data *data = msm_mdss->mdss_data;
	u32 value = MDSS_UBWC_STATIC_UBWC_SWIZZLE(qcom_ubwc_swizzle(data)) |
		    MDSS_UBWC_STATIC_HIGHEST_BANK_BIT(data->highest_bank_bit - 13);
	u32 prediction_mode;

	if (qcom_ubwc_bank_spread(data))
		value |= MDSS_UBWC_STATIC_UBWC_BANK_SPREAD;

	if (qcom_ubwc_macrotile_mode(data))
		value |= MDSS_UBWC_STATIC_MACROTILE_MODE;

	value |= MDSS_UBWC_STATIC_UBWC_MIN_ACC_LEN(qcom_ubwc_min_acc_length_64b(data));

	writel_relaxed(value, msm_mdss->mmio + REG_MDSS_UBWC_STATIC);

	if (data->ubwc_enc_version < UBWC_4_0)
		prediction_mode = 0;
	else
		prediction_mode = 1;

	writel_relaxed(qcom_ubwc_version_tag(data),
		       msm_mdss->mmio + REG_MDSS_UBWC_CTRL_2);
	writel_relaxed(prediction_mode, msm_mdss->mmio + REG_MDSS_UBWC_PREDICTION_MODE);
}

#define MDSS_HW_VER(major, minor, step)	\
	((((major) & 0xf) << 28) |	\
	 (((minor) & 0xfff) << 16) |	\
	 ((step) & 0xffff))

static int msm_mdss_enable(struct msm_mdss *msm_mdss)
{
	int ret, i;
	u32 hw_rev;

	/*
	 * Several components have AXI clocks that can only be turned on if
	 * the interconnect is enabled (non-zero bandwidth). Let's make sure
	 * that the interconnects are at least at a minimum amount.
	 */
	for (i = 0; i < msm_mdss->num_mdp_paths; i++)
		icc_set_bw(msm_mdss->mdp_path[i], 0, Bps_to_icc(MIN_IB_BW));

	icc_set_bw(msm_mdss->reg_bus_path, 0,
		   msm_mdss->reg_bus_bw);

	/*
	 * TODO:
	 * Previous users (e.g. the bootloader) may have left this clock at a high rate, which
	 * would remain set, as prepare_enable() doesn't reprogram it. This theoretically poses a
	 * risk of brownout, but realistically this path is almost exclusively excercised after the
	 * correct OPP has been set in one of the MDPn or DPU drivers, or during initial probe,
	 * before the RPM(H)PD sync_state is done.
	 */
	ret = clk_bulk_prepare_enable(msm_mdss->num_clocks, msm_mdss->clocks);
	if (ret) {
		dev_err(msm_mdss->dev, "clock enable failed, ret:%d\n", ret);
		return ret;
	}

	/*
	 * Register access requires MDSS_MDP_CLK, which is not enabled by the
	 * mdss on mdp5 hardware. Skip it for now.
	 */
	if (msm_mdss->is_mdp5 || !msm_mdss->mdss_data)
		return 0;

	hw_rev = readl_relaxed(msm_mdss->mmio + REG_MDSS_HW_VERSION);

	if (hw_rev >= MDSS_HW_VER(6, 0, 0))
		msm_mdss_6x_setup_ubwc(msm_mdss);
	else if (hw_rev >= MDSS_HW_VER(5, 0, 0))
		msm_mdss_5x_setup_ubwc(msm_mdss);
	else if (hw_rev >= MDSS_HW_VER(4, 0, 0))
		msm_mdss_4x_setup_ubwc(msm_mdss);
	/* else UBWC 1.0 or none, no params to program */

	return ret;
}

static int msm_mdss_disable(struct msm_mdss *msm_mdss)
{
	int i;

	clk_bulk_disable_unprepare(msm_mdss->num_clocks, msm_mdss->clocks);

	for (i = 0; i < msm_mdss->num_mdp_paths; i++)
		icc_set_bw(msm_mdss->mdp_path[i], 0, 0);

	if (msm_mdss->reg_bus_path)
		icc_set_bw(msm_mdss->reg_bus_path, 0, 0);

	return 0;
}

static void msm_mdss_destroy(struct msm_mdss *msm_mdss)
{
	struct platform_device *pdev = to_platform_device(msm_mdss->dev);
	int irq;

	pm_runtime_suspend(msm_mdss->dev);
	pm_runtime_disable(msm_mdss->dev);
	irq_domain_remove(msm_mdss->irq_controller.domain);
	msm_mdss->irq_controller.domain = NULL;
	irq = platform_get_irq(pdev, 0);
	irq_set_chained_handler_and_data(irq, NULL, NULL);
}

/*
 * ef60 (Pantech IM-A900, MSM8974) read-only diagnostic of the display state
 * the boot loader left: which MDSS clocks are running, and when they are,
 * whether INTF1 is still streaming (timing engine, line counter moving),
 * its underflow colour and the underrun status bit. Nothing is written.
 */
#define EF60_MMCC		0xfd8c0000
#define EF60_MDP		0xfd900100
#define EF60_INTF1		(EF60_MDP + 0x12600)
#define EF60_DSI0		0xfd922800

/*
 * Set at core_initcall when the boot loader handed over a running video
 * stream (continuous splash). While it is set the MDSS block reset is not
 * done at the MDSS probe but by the MDP5 driver at the takeover, and the
 * panel driver leaves the backlight on.
 */
bool ef60_splash_video_running;

/*
 * ef60_mdss_diag=1 on the kernel command line: print the MDSS clock/INTF1
 * state at the handover points and the 2 s MDP state ticks. Off by default;
 * the detection of a running boot loader video stream does not depend on it.
 */
bool ef60_mdss_diag_verbose;
static int __init ef60_mdss_diag_setup(char *s)
{
	return kstrtobool(s, &ef60_mdss_diag_verbose);
}
early_param("ef60_mdss_diag", ef60_mdss_diag_setup);
#define ef60_diag_info(fmt, ...) \
	do { if (ef60_mdss_diag_verbose) pr_info(fmt, ##__VA_ARGS__); } while (0)

void ef60_mdss_diag(const char *tag);
void ef60_mdss_takeover_reset(struct device *mdss_dev);

void ef60_mdss_diag(const char *tag)
{
	void __iomem *cc, *mdp, *intf, *dsi;
	u32 gdscr, ahb, axi, core, pclk, byte, esc;

	if (!of_machine_is_compatible("pantech,ef60"))
		return;
	cc = ioremap(EF60_MMCC, 0x6000);
	if (!cc)
		return;
	gdscr = readl_relaxed(cc + 0x2304);
	ahb = readl_relaxed(cc + 0x2308);
	axi = readl_relaxed(cc + 0x2310);
	pclk = readl_relaxed(cc + 0x2314);
	core = readl_relaxed(cc + 0x231c);
	byte = readl_relaxed(cc + 0x233c);
	esc = readl_relaxed(cc + 0x2344);
	ef60_diag_info("ef60 mdss %s: gdsc %08x bcr %08x ahb %08x axi %08x mdp %08x pclk0 %08x byte0 %08x esc0 %08x\n",
		tag, gdscr, readl_relaxed(cc + 0x2300), ahb, axi, core, pclk, byte, esc);
	/* clock sources: RCG CFG bits 10:8 = source, MMPLL mode bit 0 = output on */
	ef60_diag_info("ef60 mdss %s: mdp rcg cmd %08x cfg %08x, axi rcg cmd %08x cfg %08x, mmpll0 %08x mmpll1 %08x mmpll3 %08x\n",
		tag, readl_relaxed(cc + 0x2040), readl_relaxed(cc + 0x2044),
		readl_relaxed(cc + 0x5040), readl_relaxed(cc + 0x5044),
		readl_relaxed(cc + 0x0000), readl_relaxed(cc + 0x0040),
		readl_relaxed(cc + 0x0080));
	iounmap(cc);

	/* CBCR bit 31 = clock off, GDSCR bit 31 = power on: only touch MDSS when it is clocked */
	if (!(gdscr & BIT(31)) || (ahb & BIT(31)) || (core & BIT(31)) || (axi & BIT(31))) {
		ef60_diag_info("ef60 mdss %s: MDSS not clocked, registers not read\n", tag);
		return;
	}
	mdp = ioremap(EF60_MDP, 0x100);
	intf = ioremap(EF60_INTF1, 0x100);
	dsi = ioremap(EF60_DSI0, 0x100);
	if (mdp && intf && dsi) {
		u32 l0 = readl_relaxed(intf + 0xb0), l1;

		udelay(200);
		l1 = readl_relaxed(intf + 0xb0);
		ef60_diag_info("ef60 mdss %s: intf1 engine %x underflow colour %08x frame %u line %u->%u, mdp intr en %08x status %08x (underrun %d), dsi ctrl %08x\n",
			tag, readl_relaxed(intf), readl_relaxed(intf + 0x48),
			readl_relaxed(intf + 0xac), l0, l1,
			readl_relaxed(mdp + 0x10), readl_relaxed(mdp + 0x14),
			!!(readl_relaxed(mdp + 0x14) & BIT(26)), readl_relaxed(dsi + 0x04));
		/* the boot loader's picture is still being sent to the panel */
		if (!strcmp(tag, "early") && (readl_relaxed(intf) & 1) && l0 != l1)
			WRITE_ONCE(ef60_splash_video_running, true);
		/*
		 * Clear the latched INTF1 underrun status (the interrupt is not
		 * enabled) so that the next call shows only what happened since
		 * this one. Status only; nothing that affects the scanout.
		 */
		if (readl_relaxed(mdp + 0x14) & BIT(26))
			writel_relaxed(BIT(26), mdp + 0x18);
	}
	if (mdp)
		iounmap(mdp);
	if (intf)
		iounmap(intf);
	if (dsi)
		iounmap(dsi);
}

/*
 * One line only when the latched INTF1 underrun status got set since the last
 * check (and clear it). Used while the boot loader's video is running.
 */
void ef60_mdss_underrun_check(const char *tag);
void ef60_mdss_underrun_check(const char *tag)
{
	static void __iomem *mdp, *intf;
	u32 st;

	if (!READ_ONCE(ef60_splash_video_running))
		return;
	if (!mdp) {
		mdp = ioremap(EF60_MDP, 0x100);
		intf = ioremap(EF60_INTF1, 0x100);
	}
	if (!mdp || !intf)
		return;
	st = readl_relaxed(mdp + 0x14);
	if (st & BIT(26)) {
		pr_info("ef60 mdss: INTF1 underrun latched at \"%s\" (frame %u line %u)\n",
			tag, readl_relaxed(intf + 0xac), readl_relaxed(intf + 0xb0));
		writel_relaxed(BIT(26), mdp + 0x18);
	}
}

static int __init ef60_mdss_diag_early(void)
{
	ef60_mdss_diag("early");
	return 0;
}
core_initcall(ef60_mdss_diag_early);

static int msm_mdss_do_reset(struct device *dev);
void ef60_panel_splash_backlight_off(void);

void ef60_mdss_takeover_reset(struct device *mdss_dev)
{
	msm_mdss_do_reset(mdss_dev);
}

/*
 * ef60 continuous splash: end the boot loader's scanout in order.
 *
 * The boot loader's picture is kept alive from the kernel entry (clock
 * references taken at the clock controller probe). It cannot survive the
 * MDP device being created below: its DMA setup attaches the MDP IOMMU
 * context, and the boot loader's frame buffer fetch (untranslated address)
 * then faults (11-27: context fault at 2.72 s). So this is the last point
 * where the picture is still valid: backlight off first, timing engine off
 * (it stops at the end of the frame), one frame, and then the block reset
 * that has always been done here. The panel is never lit without a picture;
 * the backlight comes back with the first Linux frame.
 */
static void ef60_splash_stop(struct device *dev)
{
	void __iomem *intf;

	if (!READ_ONCE(ef60_splash_video_running))
		return;
	WRITE_ONCE(ef60_splash_video_running, false);
	ef60_mdss_diag("before stop");
	ef60_panel_splash_backlight_off();
	usleep_range(5000, 6000);
	intf = ioremap(EF60_INTF1, 0x100);
	if (intf) {
		/* auxiliary: nothing is visible behind the dark backlight */
		writel_relaxed(0, intf + 0x48);		/* underflow colour */
		writel_relaxed(0, intf + 0x40);		/* border colour */
		writel_relaxed(0, intf);		/* timing engine */
		msleep(20);
		iounmap(intf);
	}
	dev_info(dev, "ef60: boot loader scanout stopped in order (backlight off, timing engine off)\n");
}

static int msm_mdss_reset(struct device *dev)
{
	ef60_splash_stop(dev);
	return msm_mdss_do_reset(dev);
}

static int msm_mdss_do_reset(struct device *dev)
{
	struct reset_control *reset;

	reset = reset_control_get_optional_exclusive(dev, NULL);
	if (!reset) {
		/* Optional reset not specified */
		return 0;
	} else if (IS_ERR(reset)) {
		return dev_err_probe(dev, PTR_ERR(reset),
				     "failed to acquire mdss reset\n");
	}

	ef60_mdss_diag("before reset");
	reset_control_assert(reset);
	/*
	 * Tests indicate that reset has to be held for some period of time,
	 * make it one frame in a typical system
	 */
	msleep(20);
	reset_control_deassert(reset);
	ef60_mdss_diag("after reset");

	reset_control_put(reset);

	return 0;
}

/*
 * MDP5 MDSS uses at most three specified clocks.
 */
#define MDP5_MDSS_NUM_CLOCKS 3
static int mdp5_mdss_parse_clock(struct platform_device *pdev, struct clk_bulk_data **clocks)
{
	struct clk_bulk_data *bulk;
	int num_clocks = 0;
	int ret;

	if (!pdev)
		return -EINVAL;

	bulk = devm_kcalloc(&pdev->dev, MDP5_MDSS_NUM_CLOCKS, sizeof(struct clk_bulk_data), GFP_KERNEL);
	if (!bulk)
		return -ENOMEM;

	bulk[num_clocks++].id = "iface";
	bulk[num_clocks++].id = "bus";
	bulk[num_clocks++].id = "vsync";

	ret = devm_clk_bulk_get_optional(&pdev->dev, num_clocks, bulk);
	if (ret)
		return ret;

	*clocks = bulk;

	return num_clocks;
}

static struct msm_mdss *msm_mdss_init(struct platform_device *pdev, bool is_mdp5)
{
	const struct msm_mdss_data *mdss_data;
	struct msm_mdss *msm_mdss;
	int ret;
	int irq;

	ret = msm_mdss_reset(&pdev->dev);
	if (ret)
		return ERR_PTR(ret);

	msm_mdss = devm_kzalloc(&pdev->dev, sizeof(*msm_mdss), GFP_KERNEL);
	if (!msm_mdss)
		return ERR_PTR(-ENOMEM);

	msm_mdss->mdss_data = qcom_ubwc_config_get_data();
	if (IS_ERR(msm_mdss->mdss_data))
		return ERR_CAST(msm_mdss->mdss_data);

	mdss_data = of_device_get_match_data(&pdev->dev);
	if (!mdss_data)
		return ERR_PTR(-EINVAL);

	msm_mdss->reg_bus_bw = mdss_data->reg_bus_bw;

	msm_mdss->mmio = devm_platform_ioremap_resource_byname(pdev, is_mdp5 ? "mdss_phys" : "mdss");
	if (IS_ERR(msm_mdss->mmio))
		return ERR_CAST(msm_mdss->mmio);

	dev_dbg(&pdev->dev, "mapped mdss address space @%p\n", msm_mdss->mmio);

	ret = msm_mdss_parse_data_bus_icc_path(&pdev->dev, msm_mdss);
	if (ret)
		return ERR_PTR(ret);

	if (is_mdp5)
		ret = mdp5_mdss_parse_clock(pdev, &msm_mdss->clocks);
	else
		ret = devm_clk_bulk_get_all(&pdev->dev, &msm_mdss->clocks);
	if (ret < 0) {
		dev_err(&pdev->dev, "failed to parse clocks, ret=%d\n", ret);
		return ERR_PTR(ret);
	}
	msm_mdss->num_clocks = ret;
	msm_mdss->is_mdp5 = is_mdp5;

	msm_mdss->dev = &pdev->dev;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return ERR_PTR(irq);

	ret = _msm_mdss_irq_domain_add(msm_mdss);
	if (ret)
		return ERR_PTR(ret);

	irq_set_chained_handler_and_data(irq, msm_mdss_irq,
					 msm_mdss);

	pm_runtime_enable(&pdev->dev);

	return msm_mdss;
}

static int __maybe_unused mdss_runtime_suspend(struct device *dev)
{
	struct msm_mdss *mdss = dev_get_drvdata(dev);

	DBG("");

	return msm_mdss_disable(mdss);
}

static int __maybe_unused mdss_runtime_resume(struct device *dev)
{
	struct msm_mdss *mdss = dev_get_drvdata(dev);

	DBG("");

	return msm_mdss_enable(mdss);
}

static int __maybe_unused mdss_pm_suspend(struct device *dev)
{

	if (pm_runtime_suspended(dev))
		return 0;

	return mdss_runtime_suspend(dev);
}

static int __maybe_unused mdss_pm_resume(struct device *dev)
{
	if (pm_runtime_suspended(dev))
		return 0;

	return mdss_runtime_resume(dev);
}

static const struct dev_pm_ops mdss_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(mdss_pm_suspend, mdss_pm_resume)
	SET_RUNTIME_PM_OPS(mdss_runtime_suspend, mdss_runtime_resume, NULL)
};

static int mdss_probe(struct platform_device *pdev)
{
	struct msm_mdss *mdss;
	bool is_mdp5 = of_device_is_compatible(pdev->dev.of_node, "qcom,mdss");
	struct device *dev = &pdev->dev;
	int ret;

	mdss = msm_mdss_init(pdev, is_mdp5);
	if (IS_ERR(mdss))
		return PTR_ERR(mdss);

	platform_set_drvdata(pdev, mdss);

	/*
	 * MDP5/DPU based devices don't have a flat hierarchy. There is a top
	 * level parent: MDSS, and children: MDP5/DPU, DSI, HDMI, eDP etc.
	 * Populate the children devices, find the MDP5/DPU node, and then add
	 * the interfaces to our components list.
	 */
	ret = of_platform_populate(dev->of_node, NULL, NULL, dev);
	if (ret) {
		DRM_DEV_ERROR(dev, "failed to populate children devices\n");
		msm_mdss_destroy(mdss);
		return ret;
	}

	return 0;
}

static void mdss_remove(struct platform_device *pdev)
{
	struct msm_mdss *mdss = platform_get_drvdata(pdev);

	of_platform_depopulate(&pdev->dev);

	msm_mdss_destroy(mdss);
}

static const struct msm_mdss_data data_14k = {
	.reg_bus_bw = 14000,
};

static const struct msm_mdss_data data_57k = {
	.reg_bus_bw = 57000,
};

static const struct msm_mdss_data data_74k = {
	.reg_bus_bw = 74000,
};

static const struct msm_mdss_data data_76k8 = {
	.reg_bus_bw = 76800,
};

static const struct msm_mdss_data data_153k6 = {
	.reg_bus_bw = 153600,
};

static const struct of_device_id mdss_dt_match[] = {
	{ .compatible = "qcom,mdss", .data = &data_153k6 },
	{ .compatible = "qcom,eliza-mdss", .data = &data_57k },
	{ .compatible = "qcom,glymur-mdss", .data = &data_57k },
	{ .compatible = "qcom,kaanapali-mdss", .data = &data_57k },
	{ .compatible = "qcom,milos-mdss", .data = &data_14k },
	{ .compatible = "qcom,msm8998-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,qcm2290-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,qcs8300-mdss", .data = &data_74k },
	{ .compatible = "qcom,sa8775p-mdss", .data = &data_74k },
	{ .compatible = "qcom,sar2130p-mdss", .data = &data_74k },
	{ .compatible = "qcom,sdm670-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sdm845-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sc7180-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sc7280-mdss", .data = &data_74k },
	{ .compatible = "qcom,sc8180x-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sc8280xp-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm6115-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm6125-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm6150-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm6350-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm6375-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm7150-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm8150-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm8250-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm8350-mdss", .data = &data_74k },
	{ .compatible = "qcom,sm8450-mdss", .data = &data_74k },
	{ .compatible = "qcom,sm8550-mdss", .data = &data_57k },
	{ .compatible = "qcom,sm8650-mdss", .data = &data_57k },
	{ .compatible = "qcom,sm8750-mdss", .data = &data_57k },
	/* TODO: x1e8: Add reg_bus_bw with real value */
	{ .compatible = "qcom,x1e80100-mdss", .data = &data_153k6 },
	{}
};
MODULE_DEVICE_TABLE(of, mdss_dt_match);

static struct platform_driver mdss_platform_driver = {
	.probe      = mdss_probe,
	.remove     = mdss_remove,
	.driver     = {
		.name   = "msm-mdss",
		.of_match_table = mdss_dt_match,
		.pm     = &mdss_pm_ops,
	},
};

void __init msm_mdss_register(void)
{
	platform_driver_register(&mdss_platform_driver);
}

void __exit msm_mdss_unregister(void)
{
	platform_driver_unregister(&mdss_platform_driver);
}
