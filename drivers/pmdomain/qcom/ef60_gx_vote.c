// SPDX-License-Identifier: GPL-2.0-only
/*
 * ef60 (Pantech IM-A900, MSM8974) diagnostic: hold a VDD_GFX corner vote.
 *
 * The vendor kernel keeps VDD_GFX (pm8841 S4) at corner 3 (SVS SOC) while
 * the Adreno 330 is powered (gdsc_oxili_gx parent-supply pm8841_s4_corner).
 * Attaching the rpmpd VDDGFX domain to the GPU at bind time stalled the
 * boot before the display driver took over, so this driver is bound only by
 * hand, after boot (driver_override + bind). The domain is taken from the
 * custom "pantech,gx-domain" property, which fw_devlink does not track, so
 * the rpmpd sync_state is not held back by this never-autoprobed node.
 */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/workqueue.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>

/* set once the "ef60-cx-vote" node holds CX at NORMAL or above (read by ef60-krait-cpufreq) */
bool ef60_cx_nominal_voted;
static struct device *ef60_cx_dev;

/*
 * CX corner for the Krait clocks, called by ef60-krait-cpufreq: 4 = NORMAL,
 * 6 = SUPER_TURBO (stock hfpll_fmax[] / qcom,l2-fmax). Never below NORMAL.
 */
int ef60_cx_vote_level(unsigned int level)
{
	if (!ef60_cx_dev)
		return -ENODEV;
	if (level < 4 || level > 6)
		return -EINVAL;
	return dev_pm_genpd_set_performance_state(ef60_cx_dev, level);
}

static int ef60_gx_vote_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct of_phandle_args args;
	u32 level = 0;
	int ret;

	ret = of_parse_phandle_with_args(dev->of_node, "pantech,gx-domain",
					 "#power-domain-cells", 0, &args);
	if (ret)
		return dev_err_probe(dev, ret, "no pantech,gx-domain\n");
	of_property_read_u32(dev->of_node, "pantech,gx-level", &level);

	ret = of_genpd_add_device(&args, dev);
	of_node_put(args.np);
	if (ret)
		return dev_err_probe(dev, ret, "cannot add to the gx domain\n");

	pm_runtime_enable(dev);
	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dev_err(dev, "gx domain power on failed: %d\n", ret);
		return ret;
	}
	ret = dev_pm_genpd_set_performance_state(dev, level);
	/* for the system sleep callbacks: the GFX level to come back to (0: the CX vote) */
	dev_set_drvdata(dev, (void *)(unsigned long)
			(of_node_name_eq(dev->of_node, "ef60-cx-vote") ? 0 : level));
	if (of_node_name_eq(dev->of_node, "ef60-cx-vote")) {
		/* CX for the Krait HFPLLs: stock needs NORMAL (level 4) above 998.4 MHz */
		dev_info(dev, "ef60: VDD_CX corner vote on, level %u (ret %d)\n", level, ret);
		if (!ret && level >= 4) {
			ef60_cx_dev = dev;
			WRITE_ONCE(ef60_cx_nominal_voted, true);
		}
		return 0;
	}
	dev_info(dev, "ef60: VDD_GFX corner vote on, level %u (ret %d)\n", level, ret);
	return 0;
}

static void ef60_gx_vote_remove(struct platform_device *pdev)
{
	dev_pm_genpd_set_performance_state(&pdev->dev, 0);
	pm_runtime_put_sync(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
	dev_info(&pdev->dev, "ef60: VDD_GFX corner vote off\n");
}

/*
 * System sleep. Left alone, genpd switches the domain of a device off in the
 * noirq phase and on again in the resume one. For an RPM domain that is a
 * request to the RPM at a time when its answer cannot arrive (the SMD
 * interrupt is off): every such request sat out the 5 s ack timeout, 10 s
 * per suspend/resume cycle for the two votes. Mark the device as being on
 * the awake path instead, the RPM domains have GENPD_FLAG_ACTIVE_WAKEUP, so
 * that genpd keeps its hands off:
 * - the CX vote is on the active-only domain: the RPM drops it by itself
 *   when this processor sleeps and has it back when it wakes, as with the
 *   vendor's Krait votes;
 * - the GFX vote is in both sets: it is taken back while interrupts still
 *   work, after the GPU has been suspended (late), and restored before the
 *   GPU resumes (early).
 */
static int ef60_gx_vote_suspend(struct device *dev)
{
	device_set_awake_path(dev);
	return 0;
}

static int ef60_gx_vote_suspend_late(struct device *dev)
{
	unsigned long gx_level = (unsigned long)dev_get_drvdata(dev);

	return gx_level ? dev_pm_genpd_set_performance_state(dev, 0) : 0;
}

static int ef60_gx_vote_resume_early(struct device *dev)
{
	unsigned long gx_level = (unsigned long)dev_get_drvdata(dev);

	return gx_level ? dev_pm_genpd_set_performance_state(dev, gx_level) : 0;
}

static const struct dev_pm_ops ef60_gx_vote_pm_ops = {
	.suspend = pm_sleep_ptr(ef60_gx_vote_suspend),
	LATE_SYSTEM_SLEEP_PM_OPS(ef60_gx_vote_suspend_late,
				 ef60_gx_vote_resume_early)
};

/* no of_match_table: bind by hand via driver_override */
static struct platform_driver ef60_gx_vote_driver = {
	.probe = ef60_gx_vote_probe,
	.remove = ef60_gx_vote_remove,
	.driver = {
		.name = "ef60-gxv",	/* differs from the node name: no bind by name match */
		.pm = pm_sleep_ptr(&ef60_gx_vote_pm_ops),
	},
};
/*
 * Changing the corner while the GPU is rendering was followed by a GPU hang
 * once, so the GFX vote has to be in place before the first GPU power up, but
 * not before the display takeover. The GPU driver binds it right before that
 * power up, see ef60_gx_vote_bind().
 *
 * ef60_gx_vote.auto_ms=N on the kernel command line additionally binds what is
 * not bound yet N ms after late_initcall. 0 (default) = off.
 */
static unsigned int auto_ms;
module_param(auto_ms, uint, 0444);

static bool ef60_gx_vote_registered;

static int ef60_vote_bind(const char *name)
{
	struct device_node *np;
	struct platform_device *pdev;
	int ret = 0;

	if (!READ_ONCE(ef60_gx_vote_registered))
		return -EPROBE_DEFER;
	np = of_find_node_by_name(NULL, name);
	if (!np)
		return -ENODEV;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -ENODEV;
	if (!device_is_bound(&pdev->dev))
		ret = device_driver_attach(&ef60_gx_vote_driver.driver, &pdev->dev);
	put_device(&pdev->dev);
	return ret;
}

/*
 * Bind the CX node, called by ef60-krait-cpufreq before it registers. This
 * vote is for the Krait clocks only: it has nothing to do with the GPU or the
 * display. Returns 0 when CX is held at NORMAL or above. Must not be called
 * before the RPM power domains are there (the caller waits for the device
 * probes).
 */
int ef60_cx_vote_bind(void)
{
	int ret;

	if (READ_ONCE(ef60_cx_nominal_voted))
		return 0;
	ret = ef60_vote_bind("ef60-cx-vote");
	if (ret)
		return ret;
	return READ_ONCE(ef60_cx_nominal_voted) ? 0 : -EIO;
}

/* Bind the GFX node, called by the GPU driver before its first power up. */
int ef60_gx_vote_bind(void)
{
	return ef60_vote_bind("ef60-gx-vote");
}

static void ef60_gx_vote_auto(struct work_struct *work)
{
	struct device_node *np;
	struct platform_device *pdev;
	int ret;

	for_each_compatible_node(np, NULL, "pantech,ef60-gx-vote-manual") {
		pdev = of_find_device_by_node(np);
		if (!pdev)
			continue;
		if (device_is_bound(&pdev->dev)) {	/* by its user, see ef60_vote_bind() */
			put_device(&pdev->dev);
			continue;
		}
		ret = device_driver_attach(&ef60_gx_vote_driver.driver, &pdev->dev);
		dev_info(&pdev->dev, "ef60: automatic %pOFn bind: %d\n", np, ret);
		put_device(&pdev->dev);
	}
}
static DECLARE_DELAYED_WORK(ef60_gx_vote_work, ef60_gx_vote_auto);

static int __init ef60_gx_vote_init(void)
{
	int ret = platform_driver_register(&ef60_gx_vote_driver);

	if (!ret)
		WRITE_ONCE(ef60_gx_vote_registered, true);
	if (!ret && auto_ms)
		schedule_delayed_work(&ef60_gx_vote_work, msecs_to_jiffies(auto_ms));
	return ret;
}
late_initcall(ef60_gx_vote_init);

MODULE_DESCRIPTION("ef60 diagnostic VDD_GFX corner vote");
MODULE_LICENSE("GPL");
