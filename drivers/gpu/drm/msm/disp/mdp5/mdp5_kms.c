// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014, The Linux Foundation. All rights reserved.
 * Copyright (C) 2013 Red Hat
 * Author: Rob Clark <robdclark@gmail.com>
 */

#include <linux/delay.h>
#include <linux/interconnect.h>
#include <linux/of_irq.h>
#include <linux/of.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/workqueue.h>

#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_vblank.h>

#include "msm_drv.h"
#include "msm_gem.h"
#include "msm_mmu.h"
#include "mdp5_kms.h"

/*
 * ef60: MMSS AXI level for the GPU. The vendor kernel scales axi_clk_src with
 * the bus requests: 291.75 MHz for the MDP alone (fmax at CX NOMINAL) and
 * 466.8 MHz (fmax at CX HIGH = RPM corner SUPER_TURBO, msm8974_v2_clock_override())
 * once the GPU asks for its nominal or turbo bandwidth (msm8974-v2.dtsi: 4912000
 * and 7464000 kB/s over the 16 byte wide NoC), which its 320 and 450 MHz power
 * levels do. Mainline left the clock at the MDP's rate. Notification shade
 * trace, same boot, 291.75 -> 466.8 -> 291.75 MHz, median GPU time per job:
 * SurfaceFlinger 4.63 -> 4.16 -> 4.66 ms, SystemUI 7.45 -> 6.96 -> 7.40 ms.
 */
#define EF60_AXI_TURBO_HZ	466800000
#define EF60_AXI_GPU_MIN_HZ	320000000
#define EF60_AXI_OFF_DELAY_MS	200

int ef60_cx_floor(unsigned int level);	/* drivers/cpufreq/ef60-krait-cpufreq.c */
void ef60_gpu_bus_level(unsigned long gpu_hz);

static struct mdp5_kms *ef60_axi_kms;
static unsigned long ef60_axi_base_hz;
static DEFINE_MUTEX(ef60_axi_lock);
static bool ef60_axi_turbo, ef60_axi_want, ef60_axi_clk_off = true;

/* called with ef60_axi_lock held and the MDP clocks on */
static void ef60_axi_set(bool turbo)
{
	struct mdp5_kms *kms = ef60_axi_kms;
	int ret;

	if (turbo == ef60_axi_turbo)
		return;
	if (turbo) {
		/* voltage before frequency */
		ret = ef60_cx_floor(6);
		if (!ret) {
			ret = clk_set_rate(kms->axi_clk, EF60_AXI_TURBO_HZ);
			if (ret)
				ef60_cx_floor(4);
		}
		if (ret) {
			dev_err_ratelimited(&kms->pdev->dev, "axi turbo: %d\n", ret);
			return;
		}
	} else {
		ret = clk_set_rate(kms->axi_clk, ef60_axi_base_hz);
		if (ret) {
			dev_err_ratelimited(&kms->pdev->dev, "axi base rate: %d\n", ret);
			return;
		}
		ef60_cx_floor(4);
	}
	ef60_axi_turbo = turbo;
}

static void ef60_axi_work_fn(struct work_struct *work)
{
	mutex_lock(&ef60_axi_lock);
	if (ef60_axi_kms && !ef60_axi_clk_off)
		ef60_axi_set(ef60_axi_want);
	mutex_unlock(&ef60_axi_lock);
}
static DECLARE_DELAYED_WORK(ef60_axi_work, ef60_axi_work_fn);

/* msm_gpu_devfreq: the GPU clock is about to run at @gpu_hz */
void ef60_gpu_bus_level(unsigned long gpu_hz)
{
	bool want = gpu_hz >= EF60_AXI_GPU_MIN_HZ;

	if (!READ_ONCE(ef60_axi_kms))
		return;
	WRITE_ONCE(ef60_axi_want, want);
	mod_delayed_work(system_wq, &ef60_axi_work,
			 want ? 0 : msecs_to_jiffies(EF60_AXI_OFF_DELAY_MS));
}

/* the MDP clocks go off / came back on: the bus is at its base rate while off */
static void ef60_axi_clocks(struct mdp5_kms *kms, bool on)
{
	if (kms != ef60_axi_kms)
		return;
	mutex_lock(&ef60_axi_lock);
	if (on) {
		ef60_axi_clk_off = false;
		ef60_axi_set(ef60_axi_want);
	} else {
		ef60_axi_set(false);
		ef60_axi_clk_off = true;
	}
	mutex_unlock(&ef60_axi_lock);
}

static int mdp5_hw_init(struct msm_kms *kms)
{
	struct mdp5_kms *mdp5_kms = to_mdp5_kms(to_mdp_kms(kms));
	struct device *dev = &mdp5_kms->pdev->dev;
	unsigned long flags;

	pm_runtime_get_sync(dev);

	/* Magic unknown register writes:
	 *
	 *    W VBIF:0x004 00000001      (mdss_mdp.c:839)
	 *    W MDP5:0x2e0 0xe9          (mdss_mdp.c:839)
	 *    W MDP5:0x2e4 0x55          (mdss_mdp.c:839)
	 *    W MDP5:0x3ac 0xc0000ccc    (mdss_mdp.c:839)
	 *    W MDP5:0x3b4 0xc0000ccc    (mdss_mdp.c:839)
	 *    W MDP5:0x3bc 0xcccccc      (mdss_mdp.c:839)
	 *    W MDP5:0x4a8 0xcccc0c0     (mdss_mdp.c:839)
	 *    W MDP5:0x4b0 0xccccc0c0    (mdss_mdp.c:839)
	 *    W MDP5:0x4b8 0xccccc000    (mdss_mdp.c:839)
	 *
	 * Downstream fbdev driver gets these register offsets/values
	 * from DT.. not really sure what these registers are or if
	 * different values for different boards/SoC's, etc.  I guess
	 * they are the golden registers.
	 *
	 * Not setting these does not seem to cause any problem.  But
	 * we may be getting lucky with the bootloader initializing
	 * them for us.  OTOH, if we can always count on the bootloader
	 * setting the golden registers, then perhaps we don't need to
	 * care.
	 *
	 * Boards that describe them (qcom,mdp-settings / qcom,vbif-settings)
	 * get them written on every power up, see mdp5_apply_settings().
	 */

	spin_lock_irqsave(&mdp5_kms->resource_lock, flags);
	mdp5_write(mdp5_kms, REG_MDP5_DISP_INTF_SEL, 0);
	spin_unlock_irqrestore(&mdp5_kms->resource_lock, flags);

	mdp5_ctlm_hw_reset(mdp5_kms->ctlm);

	pm_runtime_put_sync(dev);

	return 0;
}

/* Global/shared object state funcs */

/*
 * This is a helper that returns the private state currently in operation.
 * Note that this would return the "old_state" if called in the atomic check
 * path, and the "new_state" after the atomic swap has been done.
 */
struct mdp5_global_state *
mdp5_get_existing_global_state(struct mdp5_kms *mdp5_kms)
{
	return to_mdp5_global_state(mdp5_kms->glob_state.state);
}

/*
 * This acquires the modeset lock set aside for global state, creates
 * a new duplicated private object state.
 */
struct mdp5_global_state *mdp5_get_global_state(struct drm_atomic_commit *s)
{
	struct msm_drm_private *priv = s->dev->dev_private;
	struct mdp5_kms *mdp5_kms = to_mdp5_kms(to_mdp_kms(priv->kms));
	struct drm_private_state *priv_state;

	priv_state = drm_atomic_get_private_obj_state(s, &mdp5_kms->glob_state);
	if (IS_ERR(priv_state))
		return ERR_CAST(priv_state);

	return to_mdp5_global_state(priv_state);
}

static struct drm_private_state *
mdp5_global_duplicate_state(struct drm_private_obj *obj)
{
	struct mdp5_global_state *state;

	state = kmemdup(obj->state, sizeof(*state), GFP_KERNEL);
	if (!state)
		return NULL;

	__drm_atomic_helper_private_obj_duplicate_state(obj, &state->base);

	return &state->base;
}

static void mdp5_global_destroy_state(struct drm_private_obj *obj,
				      struct drm_private_state *state)
{
	struct mdp5_global_state *mdp5_state = to_mdp5_global_state(state);

	kfree(mdp5_state);
}

static struct drm_private_state *
mdp5_global_create_state(struct drm_private_obj *obj)
{
	struct drm_device *dev = obj->dev;
	struct msm_drm_private *priv = dev->dev_private;
	struct mdp5_kms *mdp5_kms = to_mdp5_kms(to_mdp_kms(priv->kms));
	struct mdp5_global_state *mdp5_state;

	mdp5_state = kzalloc_obj(*mdp5_state);
	if (!mdp5_state)
		return ERR_PTR(-ENOMEM);

	__drm_atomic_helper_private_obj_create_state(obj, &mdp5_state->base);
	mdp5_state->mdp5_kms = mdp5_kms;

	return &mdp5_state->base;
}

static void mdp5_global_print_state(struct drm_printer *p,
				    const struct drm_private_state *state)
{
	struct mdp5_global_state *mdp5_state = to_mdp5_global_state(state);

	if (mdp5_state->mdp5_kms->smp)
		mdp5_smp_dump(mdp5_state->mdp5_kms->smp, p, mdp5_state);
}

static const struct drm_private_state_funcs mdp5_global_state_funcs = {
	.atomic_create_state = mdp5_global_create_state,
	.atomic_duplicate_state = mdp5_global_duplicate_state,
	.atomic_destroy_state = mdp5_global_destroy_state,
	.atomic_print_state = mdp5_global_print_state,
};

static void mdp5_enable_commit(struct msm_kms *kms)
{
	struct mdp5_kms *mdp5_kms = to_mdp5_kms(to_mdp_kms(kms));
	pm_runtime_get_sync(&mdp5_kms->pdev->dev);
}

static void mdp5_disable_commit(struct msm_kms *kms)
{
	struct mdp5_kms *mdp5_kms = to_mdp5_kms(to_mdp_kms(kms));
	pm_runtime_put_sync(&mdp5_kms->pdev->dev);
}

/*
 * Run the core clock (and, through the OPP table, the voltage corner) at the
 * lowest supported rate that is enough for everything being scanned out, never
 * below the base rate.
 */
static void mdp5_core_clk_update(struct mdp5_kms *mdp5_kms)
{
	unsigned long rate = mdp5_kms->core_clk_base;
	struct dev_pm_opp *opp;
	int i, ret;

	lockdep_assert_held(&mdp5_kms->core_clk_lock);

	for (i = 0; i < MDP5_MAX_CRTCS; i++)
		rate = max3(rate, mdp5_kms->core_clk_req[i],
			    mdp5_kms->core_clk_hold[i]);

	opp = dev_pm_opp_find_freq_ceil(&mdp5_kms->pdev->dev, &rate);
	if (IS_ERR(opp))
		rate = mdp5_kms->core_clk_max;
	else
		dev_pm_opp_put(opp);

	if (rate == mdp5_kms->core_clk_cur)
		return;

	ret = dev_pm_opp_set_rate(&mdp5_kms->pdev->dev, rate);
	if (ret) {
		dev_err_ratelimited(&mdp5_kms->pdev->dev,
				    "core clock %lu -> %lu Hz failed: %d\n",
				    mdp5_kms->core_clk_cur, rate, ret);
		return;
	}

	DBG("core clock %lu -> %lu", mdp5_kms->core_clk_cur, rate);
	mdp5_kms->core_clk_cur = rate;
}

static void mdp5_prepare_commit(struct msm_kms *kms, struct drm_atomic_commit *state)
{
	struct mdp5_kms *mdp5_kms = to_mdp5_kms(to_mdp_kms(kms));
	struct mdp5_global_state *global_state;

	if (mdp5_kms->core_clk_max) {
		struct drm_crtc_state *crtc_state;
		struct drm_crtc *crtc;
		int i;

		/* before the new planes are flushed: enough for old and new */
		mutex_lock(&mdp5_kms->core_clk_lock);
		for_each_new_crtc_in_state(state, crtc, crtc_state, i) {
			if (WARN_ON_ONCE(i >= MDP5_MAX_CRTCS))
				break;
			mdp5_kms->core_clk_hold[i] =
				max(mdp5_kms->core_clk_hold[i],
				    mdp5_kms->core_clk_req[i]);
			mdp5_kms->core_clk_req[i] = crtc_state->active ?
				to_mdp5_crtc_state(crtc_state)->core_clk_rate : 0;
		}
		mdp5_core_clk_update(mdp5_kms);
		mutex_unlock(&mdp5_kms->core_clk_lock);
	}

	global_state = mdp5_get_existing_global_state(mdp5_kms);

	if (mdp5_kms->smp)
		mdp5_smp_prepare_commit(mdp5_kms->smp, &global_state->smp);
}

static void mdp5_flush_commit(struct msm_kms *kms, unsigned crtc_mask)
{
	/* TODO */
}

static void mdp5_wait_flush(struct msm_kms *kms, unsigned crtc_mask)
{
	struct mdp5_kms *mdp5_kms = to_mdp5_kms(to_mdp_kms(kms));
	struct drm_crtc *crtc;

	for_each_crtc_mask(mdp5_kms->dev, crtc, crtc_mask)
		mdp5_crtc_wait_for_commit_done(crtc);
}

static void mdp5_complete_commit(struct msm_kms *kms, unsigned crtc_mask)
{
	struct mdp5_kms *mdp5_kms = to_mdp5_kms(to_mdp_kms(kms));
	struct mdp5_global_state *global_state;

	global_state = mdp5_get_existing_global_state(mdp5_kms);

	if (mdp5_kms->smp)
		mdp5_smp_complete_commit(mdp5_kms->smp, &global_state->smp);

	if (mdp5_kms->core_clk_max) {
		int i;

		/* the old planes are no longer scanned out */
		mutex_lock(&mdp5_kms->core_clk_lock);
		for (i = 0; i < MDP5_MAX_CRTCS; i++)
			if (crtc_mask & BIT(i))
				mdp5_kms->core_clk_hold[i] = 0;
		mdp5_core_clk_update(mdp5_kms);
		mutex_unlock(&mdp5_kms->core_clk_lock);
	}
}

/*
 * With an OPP table the core clock follows what the planes need. The rate set
 * before (the board's base rate) stays the minimum. Without a table nothing
 * changes: the clock is fixed at that rate.
 */
static int mdp5_core_clk_scaling_init(struct mdp5_kms *mdp5_kms,
				      unsigned long base)
{
	struct device *dev = &mdp5_kms->pdev->dev;
	unsigned long max_rate = ULONG_MAX;
	struct dev_pm_opp *opp;
	int ret;

	mutex_init(&mdp5_kms->core_clk_lock);

	if (!device_property_present(dev, "operating-points-v2"))
		return 0;

	ret = devm_pm_opp_set_clkname(dev, "core");
	if (ret)
		return ret;

	ret = devm_pm_opp_of_add_table(dev);
	if (ret)
		return dev_err_probe(dev, ret, "invalid OPP table\n");

	opp = dev_pm_opp_find_freq_floor(dev, &max_rate);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	dev_pm_opp_put(opp);

	mutex_lock(&mdp5_kms->core_clk_lock);
	mdp5_kms->core_clk_base = base;
	mdp5_kms->core_clk_max = max_rate;
	mdp5_core_clk_update(mdp5_kms);
	mutex_unlock(&mdp5_kms->core_clk_lock);

	DRM_DEV_INFO(dev, "core clock scaling: %lu to %lu Hz\n", base, max_rate);

	return 0;
}

static void mdp5_destroy(struct mdp5_kms *mdp5_kms);

static void mdp5_kms_destroy(struct msm_kms *kms)
{
	struct mdp5_kms *mdp5_kms = to_mdp5_kms(to_mdp_kms(kms));

	if (kms->vm) {
		struct msm_mmu *mmu = to_msm_vm(kms->vm)->mmu;

		mmu->funcs->detach(mmu);
		drm_gpuvm_put(kms->vm);
	}

	mdp_kms_destroy(&mdp5_kms->base);
	mdp5_destroy(mdp5_kms);
}

static const struct mdp_kms_funcs kms_funcs = {
	.base = {
		.hw_init         = mdp5_hw_init,
		.irq_preinstall  = mdp5_irq_preinstall,
		.irq_postinstall = mdp5_irq_postinstall,
		.irq_uninstall   = mdp5_irq_uninstall,
		.irq             = mdp5_irq,
		.enable_vblank   = mdp5_enable_vblank,
		.disable_vblank  = mdp5_disable_vblank,
		.flush_commit    = mdp5_flush_commit,
		.enable_commit   = mdp5_enable_commit,
		.disable_commit  = mdp5_disable_commit,
		.prepare_commit  = mdp5_prepare_commit,
		.wait_flush      = mdp5_wait_flush,
		.complete_commit = mdp5_complete_commit,
		.destroy         = mdp5_kms_destroy,
	},
	.set_irqmask         = mdp5_set_irqmask,
};

static int mdp5_disable(struct mdp5_kms *mdp5_kms)
{
	DBG("");

	mdp5_kms->enable_count--;
	WARN_ON(mdp5_kms->enable_count < 0);

	if (!mdp5_kms->enable_count)
		ef60_axi_clocks(mdp5_kms, false);

	clk_disable_unprepare(mdp5_kms->tbu_rt_clk);
	clk_disable_unprepare(mdp5_kms->tbu_clk);
	clk_disable_unprepare(mdp5_kms->ahb_clk);
	clk_disable_unprepare(mdp5_kms->axi_clk);
	clk_disable_unprepare(mdp5_kms->core_clk);
	clk_disable_unprepare(mdp5_kms->lut_clk);

	return 0;
}

/*
 * The vendor mdss driver writes board "golden" values (qcom,mdp-settings,
 * qcom,vbif-settings) after every power up: the QoS remapper that maps the
 * pipes' fetch priority to bus priority classes (0x2e0/0x2e4), the clock
 * control of the pipes and the VBIF clock control. They are lost with the
 * MDSS power domain and nothing else sets them: the bootloader leaves the
 * reset values (remapper 0xe4/0xe4, identity). Measured on MSM8974 (ef60),
 * same scene, 100 notification shade pulls over the app drawer each: 6 INTF
 * underruns (black lines) with the reset values, 0 with the vendor values.
 */
static void mdp5_apply_settings(struct mdp5_kms *mdp5_kms)
{
	int i;

	for (i = 0; i + 1 < mdp5_kms->mdp_settings_len; i += 2)
		writel_relaxed(be32_to_cpu(mdp5_kms->mdp_settings[i + 1]),
			       mdp5_kms->mmio + be32_to_cpu(mdp5_kms->mdp_settings[i]));

	for (i = 0; mdp5_kms->vbif && i + 1 < mdp5_kms->vbif_settings_len; i += 2)
		writel_relaxed(be32_to_cpu(mdp5_kms->vbif_settings[i + 1]),
			       mdp5_kms->vbif + be32_to_cpu(mdp5_kms->vbif_settings[i]));

	wmb();
}

static void mdp5_parse_settings(struct mdp5_kms *mdp5_kms)
{
	struct platform_device *pdev = mdp5_kms->pdev;
	struct device_node *np = pdev->dev.of_node;
	struct platform_device *mdss;
	struct resource *mdp_res, *mdss_res, *vbif_res;
	const __be32 *p;
	u32 shift;
	int len, i, n;

	/* the settings are relative to the MDSS wrapper the MDP sits in */
	if (!pdev->dev.parent || !dev_is_platform(pdev->dev.parent))
		return;
	mdss = to_platform_device(pdev->dev.parent);

	mdp_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mdp_phys");
	mdss_res = platform_get_resource_byname(mdss, IORESOURCE_MEM, "mdss_phys");

	p = of_get_property(np, "qcom,mdp-settings", &len);
	n = p ? len / sizeof(u32) : 0;
	if (n >= 2 && n % 2 == 0 && mdp_res && mdss_res &&
	    mdp_res->start >= mdss_res->start) {
		/* the offsets are from the MDSS base, mmio maps the MDP block */
		shift = mdp_res->start - mdss_res->start;
		for (i = 0; i < n; i += 2) {
			u32 off = be32_to_cpu(p[i]);

			if (off < shift || off - shift + 4 > resource_size(mdp_res)) {
				DRM_DEV_ERROR(&pdev->dev,
					      "qcom,mdp-settings offset %#x outside the MDP\n", off);
				n = 0;
				break;
			}
		}
		if (n) {
			__be32 *s = devm_kmalloc_array(&pdev->dev, n, sizeof(*s), GFP_KERNEL);

			if (s) {
				for (i = 0; i < n; i += 2) {
					s[i] = cpu_to_be32(be32_to_cpu(p[i]) - shift);
					s[i + 1] = p[i + 1];
				}
				mdp5_kms->mdp_settings = s;
				mdp5_kms->mdp_settings_len = n;
			}
		}
	}

	p = of_get_property(np, "qcom,vbif-settings", &len);
	n = p ? len / sizeof(u32) : 0;
	vbif_res = platform_get_resource_byname(mdss, IORESOURCE_MEM, "vbif_phys");
	if (n >= 2 && n % 2 == 0 && vbif_res) {
		for (i = 0; i < n; i += 2)
			if (be32_to_cpu(p[i]) + 4 > resource_size(vbif_res))
				n = 0;
		/* the MDSS node only describes the VBIF, nothing maps it */
		if (n)
			mdp5_kms->vbif = devm_ioremap(&pdev->dev, vbif_res->start,
						      resource_size(vbif_res));
		if (mdp5_kms->vbif) {
			mdp5_kms->vbif_settings = p;
			mdp5_kms->vbif_settings_len = n;
		}
	}

	if (mdp5_kms->mdp_settings_len || mdp5_kms->vbif_settings_len)
		DRM_DEV_INFO(&pdev->dev, "%d MDP and %d VBIF register settings\n",
			     mdp5_kms->mdp_settings_len / 2,
			     mdp5_kms->vbif_settings_len / 2);
}

static int mdp5_enable(struct mdp5_kms *mdp5_kms)
{
	DBG("");

	mdp5_kms->enable_count++;

	clk_prepare_enable(mdp5_kms->ahb_clk);
	clk_prepare_enable(mdp5_kms->axi_clk);
	clk_prepare_enable(mdp5_kms->core_clk);
	clk_prepare_enable(mdp5_kms->lut_clk);
	clk_prepare_enable(mdp5_kms->tbu_clk);
	clk_prepare_enable(mdp5_kms->tbu_rt_clk);

	if (mdp5_kms->enable_count == 1)
		ef60_axi_clocks(mdp5_kms, true);

	mdp5_apply_settings(mdp5_kms);

	return 0;
}

static struct drm_encoder *construct_encoder(struct mdp5_kms *mdp5_kms,
					     struct mdp5_interface *intf,
					     struct mdp5_ctl *ctl)
{
	struct drm_device *dev = mdp5_kms->dev;
	struct drm_encoder *encoder;

	encoder = mdp5_encoder_init(dev, intf, ctl);
	if (IS_ERR(encoder)) {
		DRM_DEV_ERROR(dev->dev, "failed to construct encoder\n");
		return encoder;
	}

	return encoder;
}

static int get_dsi_id_from_intf(const struct mdp5_cfg_hw *hw_cfg, int intf_num)
{
	const enum mdp5_intf_type *intfs = hw_cfg->intf.connect;
	const int intf_cnt = ARRAY_SIZE(hw_cfg->intf.connect);
	int id = 0, i;

	for (i = 0; i < intf_cnt; i++) {
		if (intfs[i] == INTF_DSI) {
			if (intf_num == i)
				return id;

			id++;
		}
	}

	return -EINVAL;
}

static int modeset_init_intf(struct mdp5_kms *mdp5_kms,
			     struct mdp5_interface *intf)
{
	struct drm_device *dev = mdp5_kms->dev;
	struct msm_drm_private *priv = dev->dev_private;
	struct mdp5_ctl_manager *ctlm = mdp5_kms->ctlm;
	struct mdp5_ctl *ctl;
	struct drm_encoder *encoder;
	int ret = 0;

	switch (intf->type) {
	case INTF_eDP:
		DRM_DEV_INFO(dev->dev, "Skipping eDP interface %d\n", intf->num);
		break;
	case INTF_HDMI:
		if (!priv->kms->hdmi)
			break;

		ctl = mdp5_ctlm_request(ctlm, intf->num);
		if (!ctl) {
			ret = -EINVAL;
			break;
		}

		encoder = construct_encoder(mdp5_kms, intf, ctl);
		if (IS_ERR(encoder)) {
			ret = PTR_ERR(encoder);
			break;
		}

		ret = msm_hdmi_modeset_init(priv->kms->hdmi, dev, encoder);
		break;
	case INTF_DSI:
	{
		const struct mdp5_cfg_hw *hw_cfg =
					mdp5_cfg_get_hw_config(mdp5_kms->cfg);
		int dsi_id = get_dsi_id_from_intf(hw_cfg, intf->num);

		if ((dsi_id >= ARRAY_SIZE(priv->kms->dsi)) || (dsi_id < 0)) {
			DRM_DEV_ERROR(dev->dev, "failed to find dsi from intf %d\n",
				intf->num);
			ret = -EINVAL;
			break;
		}

		if (!priv->kms->dsi[dsi_id])
			break;

		ctl = mdp5_ctlm_request(ctlm, intf->num);
		if (!ctl) {
			ret = -EINVAL;
			break;
		}

		encoder = construct_encoder(mdp5_kms, intf, ctl);
		if (IS_ERR(encoder)) {
			ret = PTR_ERR(encoder);
			break;
		}

		ret = msm_dsi_modeset_init(priv->kms->dsi[dsi_id], dev, encoder);
		if (!ret)
			mdp5_encoder_set_intf_mode(encoder,
						   msm_dsi_is_cmd_mode(priv->kms->dsi[dsi_id]));

		break;
	}
	default:
		DRM_DEV_ERROR(dev->dev, "unknown intf: %d\n", intf->type);
		ret = -EINVAL;
		break;
	}

	return ret;
}

static int modeset_init(struct mdp5_kms *mdp5_kms)
{
	struct drm_device *dev = mdp5_kms->dev;
	unsigned int num_crtcs;
	int i, ret, pi = 0, ci = 0;
	struct drm_plane *primary[MAX_BASES] = { NULL };
	struct drm_plane *cursor[MAX_BASES] = { NULL };
	struct drm_encoder *encoder;
	unsigned int num_encoders;

	/*
	 * Construct encoders and modeset initialize connector devices
	 * for each external display interface.
	 */
	for (i = 0; i < mdp5_kms->num_intfs; i++) {
		ret = modeset_init_intf(mdp5_kms, mdp5_kms->intfs[i]);
		if (ret)
			goto fail;
	}

	num_encoders = 0;
	drm_for_each_encoder(encoder, dev)
		num_encoders++;

	/*
	 * We should ideally have less number of encoders (set up by parsing
	 * the MDP5 interfaces) than the number of layer mixers present in HW,
	 * but let's be safe here anyway
	 */
	num_crtcs = min(num_encoders, mdp5_kms->num_hwmixers);

	/*
	 * Construct planes equaling the number of hw pipes, and CRTCs for the
	 * N encoders set up by the driver. The first N planes become primary
	 * planes for the CRTCs, with the remainder as overlay planes:
	 */
	for (i = 0; i < mdp5_kms->num_hwpipes; i++) {
		struct mdp5_hw_pipe *hwpipe = mdp5_kms->hwpipes[i];
		struct drm_plane *plane;
		enum drm_plane_type type;

		if (i < num_crtcs)
			type = DRM_PLANE_TYPE_PRIMARY;
		else if (hwpipe->caps & MDP_PIPE_CAP_CURSOR)
			type = DRM_PLANE_TYPE_CURSOR;
		else
			type = DRM_PLANE_TYPE_OVERLAY;

		plane = mdp5_plane_init(dev, type);
		if (IS_ERR(plane)) {
			ret = PTR_ERR(plane);
			DRM_DEV_ERROR(dev->dev, "failed to construct plane %d (%d)\n", i, ret);
			goto fail;
		}

		if (type == DRM_PLANE_TYPE_PRIMARY)
			primary[pi++] = plane;
		if (type == DRM_PLANE_TYPE_CURSOR)
			cursor[ci++] = plane;
	}

	for (i = 0; i < num_crtcs; i++) {
		struct drm_crtc *crtc;

		crtc  = mdp5_crtc_init(dev, primary[i], cursor[i], i);
		if (IS_ERR(crtc)) {
			ret = PTR_ERR(crtc);
			DRM_DEV_ERROR(dev->dev, "failed to construct crtc %d (%d)\n", i, ret);
			goto fail;
		}
	}

	/*
	 * Now that we know the number of crtcs we've created, set the possible
	 * crtcs for the encoders
	 */
	drm_for_each_encoder(encoder, dev)
		encoder->possible_crtcs = (1 << dev->mode_config.num_crtc) - 1;

	return 0;

fail:
	return ret;
}

static void read_mdp_hw_revision(struct mdp5_kms *mdp5_kms,
				 u32 *major, u32 *minor)
{
	struct device *dev = &mdp5_kms->pdev->dev;
	u32 version;

	pm_runtime_get_sync(dev);
	version = mdp5_read(mdp5_kms, REG_MDP5_HW_VERSION);
	pm_runtime_put_sync(dev);

	*major = FIELD(version, MDP5_HW_VERSION_MAJOR);
	*minor = FIELD(version, MDP5_HW_VERSION_MINOR);

	DRM_DEV_INFO(dev, "MDP5 version v%d.%d", *major, *minor);
}

static int get_clk(struct platform_device *pdev, struct clk **clkp,
		const char *name, bool mandatory)
{
	struct device *dev = &pdev->dev;
	struct clk *clk = msm_clk_get(pdev, name);
	if (IS_ERR(clk) && mandatory) {
		DRM_DEV_ERROR(dev, "failed to get %s (%ld)\n", name, PTR_ERR(clk));
		return PTR_ERR(clk);
	}
	if (IS_ERR(clk))
		DBG("skipping %s", name);
	else
		*clkp = clk;

	return 0;
}

static int mdp5_init(struct platform_device *pdev, struct drm_device *dev);

/*
 * ef60 bring-up diagnostics, read-only: every 2 s for 3 minutes, while the MDP
 * is runtime-active, log whether INTF1 is scanning (frame/line counters), the
 * raw interrupt status (underrun bits), CTL0/LM0 staging and the DMA0 fetch
 * address/format. Used to tell "MDP stopped" from "MDP scans wrong pixels".
 */
static struct mdp5_kms *ef60_dbg_kms;

static struct delayed_work ef60_dbg_work;
static unsigned int ef60_dbg_ticks;

static void ef60_mdp_dbg(struct work_struct *work)
{
	struct mdp5_kms *k = ef60_dbg_kms;
	struct device *dev = &k->pdev->dev;
	int act = pm_runtime_get_if_active(dev);

	if (act > 0) {
		pr_info("ef60 mdp t%u: intf1 en %x frame %08x line %08x sel %08x | intr st %08x en %08x | ctl0 op %08x lay0 %08x | dma0 addr %08x fmt %08x\n",
			ef60_dbg_ticks,
			mdp5_read(k, REG_MDP5_INTF_TIMING_ENGINE_EN(1)),
			mdp5_read(k, REG_MDP5_INTF_FRAME_COUNT(1)),
			mdp5_read(k, REG_MDP5_INTF_LINE_COUNT(1)),
			mdp5_read(k, REG_MDP5_DISP_INTF_SEL),
			mdp5_read(k, REG_MDP5_INTR_STATUS),
			mdp5_read(k, REG_MDP5_INTR_EN),
			mdp5_read(k, REG_MDP5_CTL_OP(0)),
			mdp5_read(k, REG_MDP5_CTL_LAYER_REG(0, 0)),
			mdp5_read(k, REG_MDP5_PIPE_SRC0_ADDR(SSPP_DMA0)),
			mdp5_read(k, REG_MDP5_PIPE_SRC_FORMAT(SSPP_DMA0)));
		pm_runtime_put(dev);
	} else {
		pr_info("ef60 mdp t%u: not runtime-active (%d)\n", ef60_dbg_ticks, act);
	}

	if (++ef60_dbg_ticks < 90)
		schedule_delayed_work(&ef60_dbg_work, 2 * HZ);
}

static void ef60_mdp_dbg_start(struct mdp5_kms *mdp5_kms)
{
	extern bool ef60_mdss_diag_verbose;

	/* only with ef60_mdss_diag=1 on the kernel command line */
	if (!ef60_mdss_diag_verbose || !of_machine_is_compatible("pantech,ef60"))
		return;
	ef60_dbg_kms = mdp5_kms;
	INIT_DELAYED_WORK(&ef60_dbg_work, ef60_mdp_dbg);
	schedule_delayed_work(&ef60_dbg_work, 2 * HZ);
}

static int mdp5_kms_init(struct drm_device *dev)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct platform_device *pdev;
	struct mdp5_kms *mdp5_kms;
	struct mdp5_cfg *config;
	struct msm_kms *kms = priv->kms;
	struct drm_gpuvm *vm;
	int i, ret;

	ret = mdp5_init(to_platform_device(dev->dev), dev);
	if (ret)
		return ret;

	mdp5_kms = to_mdp5_kms(to_mdp_kms(kms));

	pdev = mdp5_kms->pdev;

	ret = mdp_kms_init(&mdp5_kms->base, &kms_funcs);
	if (ret) {
		DRM_DEV_ERROR(&pdev->dev, "failed to init kms\n");
		return ret;
	}

	config = mdp5_cfg_get_config(mdp5_kms->cfg);

	/* make sure things are off before attaching iommu (bootloader could
	 * have left things on, in which case we'll start getting faults if
	 * we don't disable):
	 */
	pm_runtime_get_sync(&pdev->dev);
	for (i = 0; i < MDP5_INTF_NUM_MAX; i++) {
		if (mdp5_cfg_intf_is_virtual(config->hw->intf.connect[i]) ||
		    !config->hw->intf.base[i])
			continue;
		mdp5_write(mdp5_kms, REG_MDP5_INTF_TIMING_ENGINE_EN(i), 0);

		mdp5_write(mdp5_kms, REG_MDP5_INTF_FRAME_LINE_COUNT_EN(i), 0x3);
	}
	mdelay(16);

	vm = msm_kms_init_vm(mdp5_kms->dev, pdev->dev.parent);
	if (IS_ERR(vm)) {
		ret = PTR_ERR(vm);
		return ret;
	}

	kms->vm = vm;

	pm_runtime_put_sync(&pdev->dev);

	ret = modeset_init(mdp5_kms);
	if (ret) {
		DRM_DEV_ERROR(&pdev->dev, "modeset_init failed: %d\n", ret);
		return ret;
	}

	dev->mode_config.min_width = 0;
	dev->mode_config.min_height = 0;
	dev->mode_config.max_width = 0xffff;
	dev->mode_config.max_height = 0xffff;

	dev->max_vblank_count = 0; /* max_vblank_count is set on each CRTC */
	dev->vblank_disable_immediate = true;

	ef60_mdp_dbg_start(mdp5_kms);

	return 0;
}

static void mdp5_destroy(struct mdp5_kms *mdp5_kms)
{
	if (mdp5_kms->rpm_enabled)
		pm_runtime_disable(&mdp5_kms->pdev->dev);

	drm_atomic_private_obj_fini(&mdp5_kms->glob_state);
}

static int construct_pipes(struct mdp5_kms *mdp5_kms, int cnt,
		const enum mdp5_pipe *pipes, const uint32_t *offsets,
		uint32_t caps)
{
	struct drm_device *dev = mdp5_kms->dev;
	int i, ret;

	for (i = 0; i < cnt; i++) {
		struct mdp5_hw_pipe *hwpipe;

		hwpipe = mdp5_pipe_init(dev, pipes[i], offsets[i], caps);
		if (IS_ERR(hwpipe)) {
			ret = PTR_ERR(hwpipe);
			DRM_DEV_ERROR(dev->dev, "failed to construct pipe for %s (%d)\n",
					pipe2name(pipes[i]), ret);
			return ret;
		}
		hwpipe->idx = mdp5_kms->num_hwpipes;
		mdp5_kms->hwpipes[mdp5_kms->num_hwpipes++] = hwpipe;
	}

	return 0;
}

static int hwpipe_init(struct mdp5_kms *mdp5_kms)
{
	static const enum mdp5_pipe rgb_planes[] = {
			SSPP_RGB0, SSPP_RGB1, SSPP_RGB2, SSPP_RGB3,
	};
	static const enum mdp5_pipe vig_planes[] = {
			SSPP_VIG0, SSPP_VIG1, SSPP_VIG2, SSPP_VIG3,
	};
	static const enum mdp5_pipe dma_planes[] = {
			SSPP_DMA0, SSPP_DMA1,
	};
	static const enum mdp5_pipe cursor_planes[] = {
			SSPP_CURSOR0, SSPP_CURSOR1,
	};
	const struct mdp5_cfg_hw *hw_cfg;
	int ret;

	hw_cfg = mdp5_cfg_get_hw_config(mdp5_kms->cfg);

	/* Construct RGB pipes: */
	ret = construct_pipes(mdp5_kms, hw_cfg->pipe_rgb.count, rgb_planes,
			hw_cfg->pipe_rgb.base, hw_cfg->pipe_rgb.caps);
	if (ret)
		return ret;

	/* Construct video (VIG) pipes: */
	ret = construct_pipes(mdp5_kms, hw_cfg->pipe_vig.count, vig_planes,
			hw_cfg->pipe_vig.base, hw_cfg->pipe_vig.caps);
	if (ret)
		return ret;

	/* Construct DMA pipes: */
	ret = construct_pipes(mdp5_kms, hw_cfg->pipe_dma.count, dma_planes,
			hw_cfg->pipe_dma.base, hw_cfg->pipe_dma.caps);
	if (ret)
		return ret;

	/* Construct cursor pipes: */
	ret = construct_pipes(mdp5_kms, hw_cfg->pipe_cursor.count,
			cursor_planes, hw_cfg->pipe_cursor.base,
			hw_cfg->pipe_cursor.caps);
	if (ret)
		return ret;

	return 0;
}

static int hwmixer_init(struct mdp5_kms *mdp5_kms)
{
	struct drm_device *dev = mdp5_kms->dev;
	const struct mdp5_cfg_hw *hw_cfg;
	int i, ret;

	hw_cfg = mdp5_cfg_get_hw_config(mdp5_kms->cfg);

	for (i = 0; i < hw_cfg->lm.count; i++) {
		struct mdp5_hw_mixer *mixer;

		mixer = mdp5_mixer_init(dev, &hw_cfg->lm.instances[i]);
		if (IS_ERR(mixer)) {
			ret = PTR_ERR(mixer);
			DRM_DEV_ERROR(dev->dev, "failed to construct LM%d (%d)\n",
				i, ret);
			return ret;
		}

		mixer->idx = mdp5_kms->num_hwmixers;
		mdp5_kms->hwmixers[mdp5_kms->num_hwmixers++] = mixer;
	}

	return 0;
}

static int interface_init(struct mdp5_kms *mdp5_kms)
{
	struct drm_device *dev = mdp5_kms->dev;
	const struct mdp5_cfg_hw *hw_cfg;
	const enum mdp5_intf_type *intf_types;
	int i;

	hw_cfg = mdp5_cfg_get_hw_config(mdp5_kms->cfg);
	intf_types = hw_cfg->intf.connect;

	for (i = 0; i < ARRAY_SIZE(hw_cfg->intf.connect); i++) {
		struct mdp5_interface *intf;

		if (intf_types[i] == INTF_DISABLED)
			continue;

		intf = devm_kzalloc(dev->dev, sizeof(*intf), GFP_KERNEL);
		if (!intf) {
			DRM_DEV_ERROR(dev->dev, "failed to construct INTF%d\n", i);
			return -ENOMEM;
		}

		intf->num = i;
		intf->type = intf_types[i];
		intf->mode = MDP5_INTF_MODE_NONE;
		intf->idx = mdp5_kms->num_intfs;
		mdp5_kms->intfs[mdp5_kms->num_intfs++] = intf;
	}

	return 0;
}

/* msm_mdss.c, mmcc-msm8974.c, panel-pantech-ef60-r63311.c */
extern bool ef60_splash_video_running;
void ef60_mdss_takeover_reset(struct device *mdss_dev);
void ef60_mmcc_splash_release(void);
void ef60_panel_splash_backlight_off(void);

/*
 * ef60 continuous splash takeover. The boot loader's picture has been on the
 * panel, properly clocked, up to here (clock references held since the clock
 * controller probe, MDSS reset deferred). End it in order, right before this
 * driver programs the hardware:
 *   backlight off -> timing engine off (it stops at the end of the frame)
 *   -> one frame -> MDSS block reset (the one msm_mdss used to do at probe).
 * From here the sequence is what it was before; the backlight comes back
 * with the first Linux frame (drm_panel_enable()).
 * INTF1 registers by raw offset: the per-SoC offset table is not set up yet.
 */
#define EF60_INTF1_OFF		0x12600

static void mdp5_ef60_splash_takeover(struct mdp5_kms *mdp5_kms)
{
	struct device *dev = &mdp5_kms->pdev->dev;
	void __iomem *intf = mdp5_kms->mmio + EF60_INTF1_OFF;
	u32 st, en;

	if (!of_machine_is_compatible("pantech,ef60") ||
	    !READ_ONCE(ef60_splash_video_running))
		return;
	WRITE_ONCE(ef60_splash_video_running, false);

	if (!mdp5_kms->splash_clk_hold) {
		/* registers cannot be touched without the clocks: reset only */
		ef60_mdss_takeover_reset(dev->parent);
		return;
	}
	st = readl(mdp5_kms->mmio + REG_MDP5_INTR_STATUS);
	en = readl(intf);
	DRM_DEV_INFO(dev,
		     "splash takeover: timing engine %u, intr status %08x (intf1 underrun %d), underflow colour %08x, frame %u\n",
		     en, st, !!(st & MDP5_IRQ_INTF1_UNDER_RUN), readl(intf + 0x48),
		     readl(intf + 0xac));

	ef60_panel_splash_backlight_off();
	usleep_range(5000, 6000);
	/* auxiliary only: anything shown from here on is behind a dark backlight */
	writel(0, intf + 0x48);		/* underflow colour */
	writel(0, intf + 0x40);		/* border colour */
	writel(0, intf);		/* timing engine */
	msleep(20);
	ef60_mdss_takeover_reset(dev->parent);
}

static int mdp5_init(struct platform_device *pdev, struct drm_device *dev)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct mdp5_kms *mdp5_kms = to_mdp5_kms(to_mdp_kms(priv->kms));
	struct mdp5_cfg *config;
	u32 major, minor;
	int ret;

	mdp5_kms->dev = dev;

	drm_atomic_private_obj_init(mdp5_kms->dev, &mdp5_kms->glob_state,
				    &mdp5_global_state_funcs);

	/* ef60: end the boot loader's scanout in order before any clock changes */
	mdp5_ef60_splash_takeover(mdp5_kms);

	/* we need to set a default rate before enabling.  Set a safe
	 * rate first, then figure out hw revision, and then set a
	 * more optimal rate:
	 */
	clk_set_rate(mdp5_kms->core_clk, 200000000);

	pm_runtime_enable(&pdev->dev);
	mdp5_kms->rpm_enabled = true;

	read_mdp_hw_revision(mdp5_kms, &major, &minor);

	mdp5_kms->cfg = mdp5_cfg_init(mdp5_kms, major, minor);
	if (IS_ERR(mdp5_kms->cfg)) {
		ret = PTR_ERR(mdp5_kms->cfg);
		mdp5_kms->cfg = NULL;
		goto fail;
	}

	config = mdp5_cfg_get_config(mdp5_kms->cfg);
	mdp5_kms->caps = config->hw->mdp.caps;

	/*
	 * While the bootloader's splash is still being scanned out, the core
	 * clock is changed below. Any underrun in that window used to show the
	 * bootloader's underflow colour (a blue flash on ef60). Make the
	 * underflow and border colours black on every interface first; the
	 * encoder writes the same values again on modeset. Colour registers
	 * only, no change to timing, clocks or panel power.
	 */
	{
		int i;

		pm_runtime_get_sync(&pdev->dev);
		/*
		 * Diagnostic (read-only): what the bootloader left behind. A set
		 * INTFn_UNDER_RUN bit here means the splash underran before this
		 * driver took over; the underflow colour is what was shown then.
		 */
		DRM_DEV_INFO(&pdev->dev,
			     "takeover: intr status %08x, intf1 underflow colour %08x, timing engine %u\n",
			     mdp5_read(mdp5_kms, REG_MDP5_INTR_STATUS),
			     mdp5_read(mdp5_kms, REG_MDP5_INTF_UNDERFLOW_COLOR(1)),
			     mdp5_read(mdp5_kms, REG_MDP5_INTF_TIMING_ENGINE_EN(1)));
		for (i = 0; i < MDP5_INTF_NUM_MAX; i++) {
			if (!config->hw->intf.base[i] ||
			    mdp5_cfg_intf_is_virtual(config->hw->intf.connect[i]))
				continue;
			mdp5_write(mdp5_kms, REG_MDP5_INTF_UNDERFLOW_COLOR(i), 0);
			mdp5_write(mdp5_kms, REG_MDP5_INTF_BORDER_COLOR(i), 0);
		}

		/*
		 * Bus (AXI) clock source rate, if the board asks for one. This
		 * used to be an assigned-clock-rates on the MDSS node, applied
		 * at its probe while no Linux consumer had the clock enabled:
		 * the RCG was then switched to a PLL the clock framework had
		 * not turned on ("mmss_axi_clk_src: rcg didn't update its
		 * configuration") under the bootloader's running scanout. Do
		 * it here instead, with the MDP clocks enabled, so the new
		 * parent PLL is enabled before the switch, and after the
		 * underflow colour is black.
		 */
		{
			u32 axi_rate;

			if (mdp5_kms->axi_clk &&
			    !of_property_read_u32(pdev->dev.of_node,
						  "qcom,axi-clk-rate", &axi_rate)) {
				unsigned long before = clk_get_rate(mdp5_kms->axi_clk);
				int r = clk_set_rate(mdp5_kms->axi_clk, axi_rate);

				DRM_DEV_INFO(&pdev->dev,
					     "bus clock set to %u Hz with clocks on (ret %d, bootloader rate %lu, now %lu)\n",
					     axi_rate, r, before,
					     clk_get_rate(mdp5_kms->axi_clk));
				if (!r && axi_rate < EF60_AXI_TURBO_HZ &&
				    of_machine_is_compatible("pantech,ef60")) {
					mutex_lock(&ef60_axi_lock);
					ef60_axi_base_hz = axi_rate;
					ef60_axi_clk_off = false;
					ef60_axi_kms = mdp5_kms;
					mutex_unlock(&ef60_axi_lock);
				}
			}
		}
		pm_runtime_put_sync(&pdev->dev);
	}

	/* the rate to start with, the minimum if the clock is scaled */
	{
		unsigned long max_clk = config->hw->max_clk;
		u32 dt_max;

		/*
		 * Boards may cap the core clock to the limit of the voltage corner
		 * they vote for (e.g. msm8974 vendor fmax NOMINAL 240 MHz).
		 */
		if (!of_property_read_u32(pdev->dev.of_node, "qcom,max-clk-rate", &dt_max) &&
		    dt_max && dt_max < max_clk) {
			DRM_DEV_INFO(&pdev->dev, "core clock capped to %u Hz by DT\n", dt_max);
			max_clk = dt_max;
		}
		clk_set_rate(mdp5_kms->core_clk, max_clk);

		of_property_read_u32(pdev->dev.of_node, "qcom,max-bandwidth-low-kbps",
				     &mdp5_kms->max_bw_low_kbps);
		of_property_read_u32(pdev->dev.of_node, "qcom,max-bandwidth-high-kbps",
				     &mdp5_kms->max_bw_high_kbps);
		{
			u32 f[2];

			if (!of_property_read_u32_array(pdev->dev.of_node,
							"qcom,mdss-clk-factor", f, 2) &&
			    f[0] && f[1]) {
				mdp5_kms->clk_factor_numer = f[0];
				mdp5_kms->clk_factor_denom = f[1];
				DRM_DEV_INFO(&pdev->dev, "core clock factor %u/%u\n",
					     f[0], f[1]);
			}
		}
		{
			struct device_node *np = pdev->dev.of_node;

			if (!of_property_read_u32(np, "qcom,mdss-prefill-outstanding-buffer-bytes",
						  &mdp5_kms->prefill.ot_bytes)) {
				of_property_read_u32(np, "qcom,mdss-prefill-y-buffer-bytes",
						     &mdp5_kms->prefill.y_buf_bytes);
				of_property_read_u32(np, "qcom,mdss-prefill-scaler-buffer-lines-bilinear",
						     &mdp5_kms->prefill.y_scaler_lines_bilinear);
				of_property_read_u32(np, "qcom,mdss-prefill-scaler-buffer-lines-caf",
						     &mdp5_kms->prefill.y_scaler_lines_caf);
				of_property_read_u32(np, "qcom,mdss-prefill-post-scaler-buffer-pixels",
						     &mdp5_kms->prefill.post_scaler_pixels);
				of_property_read_u32(np, "qcom,mdss-prefill-pingpong-buffer-pixels",
						     &mdp5_kms->prefill.pp_pixels);
				DRM_DEV_INFO(&pdev->dev, "prefill: ot %u, y buffer %u, scaler lines %u/%u, post scaler %u, pingpong %u\n",
					     mdp5_kms->prefill.ot_bytes, mdp5_kms->prefill.y_buf_bytes,
					     mdp5_kms->prefill.y_scaler_lines_bilinear,
					     mdp5_kms->prefill.y_scaler_lines_caf,
					     mdp5_kms->prefill.post_scaler_pixels,
					     mdp5_kms->prefill.pp_pixels);
			}
		}
		if (mdp5_kms->max_bw_low_kbps || mdp5_kms->max_bw_high_kbps)
			DRM_DEV_INFO(&pdev->dev, "fetch bandwidth limit %u kB/s video, %u kB/s command\n",
				     mdp5_kms->max_bw_low_kbps, mdp5_kms->max_bw_high_kbps);

		ret = mdp5_core_clk_scaling_init(mdp5_kms, max_clk);
		if (ret)
			goto fail;
	}

	/*
	 * Some chipsets have a Shared Memory Pool (SMP), while others
	 * have dedicated latency buffering per source pipe instead;
	 * this section initializes the SMP:
	 */
	if (mdp5_kms->caps & MDP_CAP_SMP) {
		mdp5_kms->smp = mdp5_smp_init(mdp5_kms, &config->hw->smp);
		if (IS_ERR(mdp5_kms->smp)) {
			ret = PTR_ERR(mdp5_kms->smp);
			mdp5_kms->smp = NULL;
			goto fail;
		}
	}

	mdp5_kms->ctlm = mdp5_ctlm_init(dev, mdp5_kms->mmio, mdp5_kms->cfg);
	if (IS_ERR(mdp5_kms->ctlm)) {
		ret = PTR_ERR(mdp5_kms->ctlm);
		mdp5_kms->ctlm = NULL;
		goto fail;
	}

	ret = hwpipe_init(mdp5_kms);
	if (ret)
		goto fail;

	ret = hwmixer_init(mdp5_kms);
	if (ret)
		goto fail;

	ret = interface_init(mdp5_kms);
	if (ret)
		goto fail;

	return 0;
fail:
	mdp5_destroy(mdp5_kms);
	return ret;
}

static int mdp5_setup_interconnect(struct platform_device *pdev)
{
	struct icc_path *path0 = msm_icc_get(&pdev->dev, "mdp0-mem");
	struct icc_path *path1 = msm_icc_get(&pdev->dev, "mdp1-mem");
	struct icc_path *path_rot = msm_icc_get(&pdev->dev, "rotator-mem");

	if (IS_ERR(path0))
		return PTR_ERR(path0);

	if (!path0) {
		/* no interconnect support is not necessarily a fatal
		 * condition, the platform may simply not have an
		 * interconnect driver yet.  But warn about it in case
		 * bootloader didn't setup bus clocks high enough for
		 * scanout.
		 */
		dev_warn(&pdev->dev, "No interconnect support may cause display underflows!\n");
		return 0;
	}

	icc_set_bw(path0, 0, MBps_to_icc(6400));

	if (!IS_ERR_OR_NULL(path1))
		icc_set_bw(path1, 0, MBps_to_icc(6400));
	if (!IS_ERR_OR_NULL(path_rot))
		icc_set_bw(path_rot, 0, MBps_to_icc(6400));

	return 0;
}

static int mdp5_dev_probe(struct platform_device *pdev)
{
	struct mdp5_kms *mdp5_kms;
	int ret, irq;

	DBG("");

	if (!msm_disp_drv_should_bind(&pdev->dev, false))
		return -ENODEV;

	mdp5_kms = devm_kzalloc(&pdev->dev, sizeof(*mdp5_kms), GFP_KERNEL);
	if (!mdp5_kms)
		return -ENOMEM;

	ret = mdp5_setup_interconnect(pdev);
	if (ret)
		return ret;

	mdp5_kms->pdev = pdev;

	spin_lock_init(&mdp5_kms->resource_lock);

	mdp5_kms->mmio = msm_ioremap(pdev, "mdp_phys");
	if (IS_ERR(mdp5_kms->mmio))
		return PTR_ERR(mdp5_kms->mmio);

	mdp5_parse_settings(mdp5_kms);

	/* mandatory clocks: */
	ret = get_clk(pdev, &mdp5_kms->axi_clk, "bus", true);
	if (ret)
		return ret;
	ret = get_clk(pdev, &mdp5_kms->ahb_clk, "iface", true);
	if (ret)
		return ret;
	ret = get_clk(pdev, &mdp5_kms->core_clk, "core", true);
	if (ret)
		return ret;
	ret = get_clk(pdev, &mdp5_kms->vsync_clk, "vsync", true);
	if (ret)
		return ret;

	/* optional clocks: */
	get_clk(pdev, &mdp5_kms->lut_clk, "lut", false);
	get_clk(pdev, &mdp5_kms->tbu_clk, "tbu", false);
	get_clk(pdev, &mdp5_kms->tbu_rt_clk, "tbu_rt", false);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return dev_err_probe(&pdev->dev, irq, "failed to get irq\n");

	mdp5_kms->base.base.irq = irq;

	/*
	 * Bootloader splash handoff: the MDP is still scanning out the
	 * bootloader's frame, with the bootloader's (blue on ef60) underflow
	 * colour, but no Linux consumer holds its clocks yet. Every
	 * enable/disable pair before the first modeset then really gates
	 * them: the DSI host's version read at probe (its bus clocks include
	 * "mdp_core" and "bus"), and this driver's own runtime PM get/put
	 * pairs in mdp5_init(). Each gap is an underrun in the bootloader's
	 * colour. Like the vendor continuous-splash code, hold one reference
	 * on the MDP clocks from here until the first CRTC enable
	 * (mdp5_kms_release_splash_clocks()). The clocks are already running,
	 * so this changes no rate and no hardware state.
	 */
	if (of_machine_is_compatible("pantech,ef60")) {
		/*
		 * Diagnostic: the bootloader always leaves the MDP running on
		 * this board, so the registers can be read here. Log the
		 * latched interrupt status and clear the INTF underrun bits,
		 * so the "takeover:" line in mdp5_init() only shows underruns
		 * that happened between this probe and the takeover.
		 */
		u32 st = readl(mdp5_kms->mmio + REG_MDP5_INTR_STATUS);
		u32 ur = st & (MDP5_IRQ_INTF0_UNDER_RUN | MDP5_IRQ_INTF1_UNDER_RUN |
			       MDP5_IRQ_INTF2_UNDER_RUN | MDP5_IRQ_INTF3_UNDER_RUN);

		if (ur)
			writel(ur, mdp5_kms->mmio + REG_MDP5_INTR_CLEAR);
		DRM_DEV_INFO(&pdev->dev,
			     "probe: intr status %08x (underrun bits %08x cleared), splash clock hold %s\n",
			     st, ur,
			     of_property_read_bool(pdev->dev.of_node,
						   "qcom,no-splash-clk-hold") ? "off" : "on");
	}

	/* "qcom,no-splash-clk-hold": A/B switch for the diagnostic images */
	if (!of_property_read_bool(pdev->dev.of_node, "qcom,no-splash-clk-hold")) {
		mdp5_enable(mdp5_kms);
		mdp5_kms->splash_clk_hold = true;
	}

	ret = msm_drv_probe(&pdev->dev, mdp5_kms_init, &mdp5_kms->base.base);
	if (ret && mdp5_kms->splash_clk_hold) {
		mdp5_kms->splash_clk_hold = false;
		mdp5_disable(mdp5_kms);
	}
	return ret;
}

void mdp5_kms_release_splash_clocks(struct mdp5_kms *mdp5_kms)
{
	if (!mdp5_kms->splash_clk_hold)
		return;
	mdp5_kms->splash_clk_hold = false;
	mdp5_disable(mdp5_kms);
	/* the reference taken at the clock controller probe (ef60) */
	ef60_mmcc_splash_release();
	DRM_DEV_INFO(&mdp5_kms->pdev->dev, "splash clock hold released\n");
}

static void mdp5_dev_remove(struct platform_device *pdev)
{
	DBG("");
	component_master_del(&pdev->dev, &msm_drm_ops);
}

static __maybe_unused int mdp5_runtime_suspend(struct device *dev)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct msm_drm_private *priv = platform_get_drvdata(pdev);
	struct mdp5_kms *mdp5_kms = to_mdp5_kms(to_mdp_kms(priv->kms));

	DBG("");

	return mdp5_disable(mdp5_kms);
}

static __maybe_unused int mdp5_runtime_resume(struct device *dev)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct msm_drm_private *priv = platform_get_drvdata(pdev);
	struct mdp5_kms *mdp5_kms = to_mdp5_kms(to_mdp_kms(priv->kms));

	DBG("");

	return mdp5_enable(mdp5_kms);
}

static const struct dev_pm_ops mdp5_pm_ops = {
	SET_RUNTIME_PM_OPS(mdp5_runtime_suspend, mdp5_runtime_resume, NULL)
	.prepare = msm_kms_pm_prepare,
	.complete = msm_kms_pm_complete,
};

static const struct of_device_id mdp5_dt_match[] = {
	{ .compatible = "qcom,mdp5", },
	/* to support downstream DT files */
	{ .compatible = "qcom,mdss_mdp", },
	{}
};
MODULE_DEVICE_TABLE(of, mdp5_dt_match);

static struct platform_driver mdp5_driver = {
	.probe = mdp5_dev_probe,
	.remove = mdp5_dev_remove,
	.shutdown = msm_kms_shutdown,
	.driver = {
		.name = "msm_mdp",
		.of_match_table = mdp5_dt_match,
		.pm = &mdp5_pm_ops,
	},
};

void __init msm_mdp_register(void)
{
	DBG("");
	platform_driver_register(&mdp5_driver);
}

void __exit msm_mdp_unregister(void)
{
	DBG("");
	platform_driver_unregister(&mdp5_driver);
}
