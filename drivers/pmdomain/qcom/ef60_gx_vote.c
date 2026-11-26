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
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>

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

/* no of_match_table: bind by hand via driver_override */
static struct platform_driver ef60_gx_vote_driver = {
	.probe = ef60_gx_vote_probe,
	.remove = ef60_gx_vote_remove,
	.driver = {
		.name = "ef60-gxv",	/* differs from the node name: no bind by name match */
	},
};
module_platform_driver(ef60_gx_vote_driver);

MODULE_DESCRIPTION("ef60 diagnostic VDD_GFX corner vote");
MODULE_LICENSE("GPL");
