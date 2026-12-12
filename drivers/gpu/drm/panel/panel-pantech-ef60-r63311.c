// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRM driver for the Renesas R63311 based 1080x1920 video mode DSI panel
 * of the Pantech VEGA Secret UP (IM-A900S/K/L, "ef60").
 *
 * Init/off sequences, timings and the power sequence are taken from the
 * Pantech downstream kernel (msm-3.4):
 *   arch/arm/boot/dts/dsi-panel-r63311-1080p-video-ef60.dtsi
 *   drivers/video/msm/mdss/mdss_dsi.c (CONFIG_F_SKYDISP_EF60_SS)
 * https://github.com/sky-vega-dev-team/kernel_pantech_msm8x74 (lineage-21.0)
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

/*
 * Stock (dsi-panel-r63311-1080p-video-ef60.dtsi): qcom,mdss-dsi-bl-max-level = <216>,
 * bl-min-level = <1>, brightness sent as DCS long write 51 00 <level>.
 * Never allow a duty cycle above the stock maximum.
 */
#define EF60_BL_MAX	216
#define EF60_BL_DEFAULT	0x6e	/* value of the downstream on-sequence */

/* index order is the stock power-on order (mdss_dsi.c / mdss_dsi_panel.c, EF60) */
enum { EF60_VDDIO_SW, EF60_VDDIO, EF60_VCI };
static const char * const ef60_supply_names[] = {
	[EF60_VDDIO_SW]	= "vddio-sw",	/* GPIO 69: lcd_vddio_ext_reg_switch */
	[EF60_VDDIO]	= "vddio",	/* GPIO 14: lcd_vddio_reg */
	[EF60_VCI]	= "vci",	/* GPIO 34: lcd_vcip_ext_reg */
};

struct ef60_r63311 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ef60_supply_names)];
	struct gpio_desc *reset_gpio;
	struct gpio_desc *bl_en_gpio;
	bool splash_on;		/* LK left the panel initialised and lit */
	bool powered;		/* panel supplies on and initialised */
	bool off_sent;		/* display-off/sleep-in already sent in disable() */
	ktime_t bl_ready;	/* brightness commands are kept from this time on */
	struct delayed_work bl_work;	/* applies a level requested before bl_ready */
};

/*
 * After a panel power-on (on-sequence, sleep-out, video start) the R63311
 * drops brightness commands for its first frames: they are accepted (no DSI
 * error) but the panel ends at the on-sequence value (0x6e). Measured with
 * the panel's 0x52 read-back 1 s later, power key off/on, level 10: sent
 * complete 33 ms after the video started -> 92 (= 0x6e), 66 ms -> 10,
 * 100 ms -> 10; HS or LP transfer made no difference. Android writes the
 * user's level about 8 ms after the start. The stock kernel did not see this:
 * mdss_fb kept the level (unset_bl_level) until the first frame had been
 * committed. A level asked for earlier is kept and written at bl_ready, with
 * BL_EN still low until then. With the level held back to 2, 3 or 4 frames
 * after the video start the panel kept it every time (read-back = level);
 * 4 frames is twice the shortest window seen working.
 */
#define EF60_BL_STARTUP_FRAMES	4

static inline struct ef60_r63311 *to_ef60(struct drm_panel *panel)
{
	return container_of(panel, struct ef60_r63311, panel);
}

static int ef60_on(struct ef60_r63311 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;	/* on-command-state = lp */

	/* Manufacturer command access: unlock */
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xb0, 0x00);
	mipi_dsi_dcs_nop_multi(&dsi_ctx);
	mipi_dsi_dcs_nop_multi(&dsi_ctx);

	/* Gamma R/G/B */
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc7,
		0x00, 0x01, 0x0a, 0x16, 0x2a, 0x4d, 0x41, 0x4d, 0x58, 0x63, 0x6c, 0x74,
		0x0d, 0x18, 0x20, 0x2a, 0x37, 0x46, 0x39, 0x51, 0x5c, 0x65, 0x6d, 0x76);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc8,
		0x00, 0x01, 0x0a, 0x16, 0x2a, 0x4d, 0x41, 0x4d, 0x58, 0x63, 0x6c, 0x74,
		0x0d, 0x18, 0x20, 0x2a, 0x37, 0x46, 0x39, 0x51, 0x5c, 0x65, 0x6d, 0x76);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc9,
		0x00, 0x01, 0x0a, 0x16, 0x2a, 0x4d, 0x41, 0x4d, 0x58, 0x63, 0x6c, 0x74,
		0x0d, 0x18, 0x20, 0x2a, 0x37, 0x46, 0x39, 0x51, 0x5c, 0x65, 0x6d, 0x76);
	/* Backlight PWM control */
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xce,
		0x00, 0x38, 0x00, 0xc1, 0xd2, 0x05, 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xd6, 0x01);

	/* Manufacturer command access: lock */
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xb0, 0x03);
	mipi_dsi_dcs_nop_multi(&dsi_ctx);
	mipi_dsi_dcs_nop_multi(&dsi_ctx);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_CABC_MIN_BRIGHTNESS, 0x00, 0x28);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0x00, EF60_BL_DEFAULT);
	/*
	 * BCTRL | BL, without the stock DD (display dimming) bit (stock: 0x2c).
	 * With DD set, the R63311 ramps towards the 51 value above after sleep-out
	 * and drops a brightness written during that ramp: the first level Android
	 * sends after a screen off/on (about 170 ms after this sequence) was lost
	 * and the panel ended at 0x6e whatever the user had chosen (0x52 read-back:
	 * 74 five seconds after "51 = 8", 8 with DD clear). Android ramps the
	 * brightness in software, so the panel's own dimming is not needed.
	 */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x24);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x01);

	/* Downstream order: display on, then exit sleep + 120 ms */
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_usleep_range(&dsi_ctx, 120000, 121000);

	return dsi_ctx.accum_err;
}

static void ef60_off(struct ef60_r63311 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;	/* off-command-state = hs */

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 80);
}

static int ef60_prepare(struct drm_panel *panel)
{
	struct ef60_r63311 *ctx = to_ef60(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	/*
	 * Continuous splash, as the stock kernel (msm8974-ef62l.dtsi:
	 * qcom,cont-splash-enabled): the LK bootloader leaves the panel initialised
	 * and lit, so the first enable keeps that state instead of resetting and
	 * re-initialising it. Later enables (after a panel power-off) run the full
	 * stock sequence.
	 */
	if (ctx->splash_on) {
		ctx->splash_on = false;
		ret = regulator_bulk_enable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
		if (ret)
			return ret;
		/*
		 * BL_EN stays low here. The bootloader stops the video stream
		 * before it starts the kernel but leaves the panel lit, so the
		 * panel showed an undriven (blue) screen until the first frame.
		 * The backlight comes back from drm_panel_enable() ->
		 * backlight_enable() -> ef60_bl_update_status(), i.e. once the
		 * DSI video stream is running again (stock: BL_EN goes high on
		 * the first non-zero brightness after the panel is on).
		 */
		ctx->powered = true;
		ctx->bl_ready = 0;	/* initialised long ago by the bootloader */
		dev_info(dev, "ef60 panel: keeping the bootloader (splash) panel state\n");
		return 0;
	}

	/* GPIOs were requested AS-IS for the splash handoff: make them outputs.
	 * Panel held in reset (physical low) and backlight off while powering up. */
	gpiod_direction_output(ctx->bl_en_gpio, 0);
	gpiod_direction_output(ctx->reset_gpio, 1);

	/*
	 * Stock EF60 power-on (mdss_dsi_panel_power_on + mdss_dsi_panel_reset):
	 *   vddio switch (69) -> 50 ms -> vddio (14) -> 10 ms
	 *   -> vcip (34) -> 5 ms -> 20 ms -> reset released -> 10 ms
	 * (logic supply first, analog VCI last). The vendor qcom,mdss-dsi-reset-sequence
	 * property is not used by the EF60 code path: there is no extra reset pulse.
	 *
	 * The waits are the stock values as hrtimer sleeps. With msleep() and
	 * HZ = 100 each of them was rounded up by one or two ticks (measured:
	 * 60 / 20 / 60 ms for 50 / 10 / 25), about 70 ms on every screen-on,
	 * during which Android drops touches (the windows are not touchable
	 * until the display power-on has returned).
	 */
	ret = regulator_enable(ctx->supplies[EF60_VDDIO_SW].consumer);
	if (ret)
		return ret;
	usleep_range(50000, 51000);
	ret = regulator_enable(ctx->supplies[EF60_VDDIO].consumer);
	if (ret)
		goto err_sw;
	usleep_range(10000, 11000);
	ret = regulator_enable(ctx->supplies[EF60_VCI].consumer);
	if (ret)
		goto err_vddio;
	usleep_range(25000, 26000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);	/* release reset */
	usleep_range(10000, 11000);

	ret = ef60_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		goto err_reset;
	}

	/*
	 * stock: BL_EN is driven high on the first non-zero brightness after
	 * the panel is on. That is done by the backlight device from
	 * drm_panel_enable(), after the video stream has started, so the panel
	 * is never lit without a picture.
	 */
	ctx->powered = true;
	ctx->bl_ready = KTIME_MAX;	/* until the video runs: see ef60_enable() */
	return 0;

err_reset:
	/* same order as the stock power-off below */
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	msleep(5);
	regulator_disable(ctx->supplies[EF60_VCI].consumer);
	msleep(100);
err_vddio:
	regulator_disable(ctx->supplies[EF60_VDDIO].consumer);
	msleep(50);
err_sw:
	regulator_disable(ctx->supplies[EF60_VDDIO_SW].consumer);
	return ret;
}

/*
 * Display-off / sleep-in go out in HS mode (stock off-command-state = hs),
 * which the DSI host can only do while the video stream is still running.
 * Sent from unprepare(), after the host had stopped the stream, they timed
 * out ("wait for video done timed out", SET_DISPLAY_OFF failed: -110) and the
 * panel lost its supplies without ever being put to sleep. disable() runs
 * before the host stops the video, as the stock driver sends its off commands
 * (MDSS_EVENT_BLANK) before the timing engine is turned off.
 */
static const struct drm_display_mode ef60_mode;

/* the host runs the video stream now (drm_panel_enable() follows the encoder enable) */
static int ef60_enable(struct drm_panel *panel)
{
	struct ef60_r63311 *ctx = to_ef60(panel);
	const struct drm_display_mode *m = &ef60_mode;
	u32 frame_us = DIV_ROUND_UP(m->htotal * m->vtotal, m->clock / 1000);

	if (ctx->bl_ready == KTIME_MAX)
		ctx->bl_ready = ktime_add_us(ktime_get(), (u64)frame_us * EF60_BL_STARTUP_FRAMES);
	return 0;
}

static void ef60_bl_work(struct work_struct *work)
{
	struct ef60_r63311 *ctx = container_of(to_delayed_work(work), struct ef60_r63311,
					       bl_work);

	/* the level asked for now (the backlight device holds it), not a remembered one */
	backlight_update_status(ctx->panel.backlight);
}

static int ef60_disable(struct drm_panel *panel)
{
	struct ef60_r63311 *ctx = to_ef60(panel);

	cancel_delayed_work_sync(&ctx->bl_work);
	if (!ctx->powered || ctx->off_sent)
		return 0;
	if (ctx->bl_en_gpio)
		gpiod_set_value_cansleep(ctx->bl_en_gpio, 0);
	ef60_off(ctx);
	ctx->off_sent = true;
	return 0;
}

static int ef60_unprepare(struct drm_panel *panel)
{
	struct ef60_r63311 *ctx = to_ef60(panel);

	cancel_delayed_work_sync(&ctx->bl_work);
	ctx->powered = false;
	gpiod_direction_output(ctx->bl_en_gpio, 0);
	if (!ctx->off_sent)
		ef60_off(ctx);
	ctx->off_sent = false;

	/*
	 * Stock EF60 power-off (mdss_dsi_panel_reset(0) + mdss_dsi_panel_power_on(0)):
	 *   reset asserted -> 5 ms -> vcip off -> 100 ms
	 *   -> vddio off -> 50 ms -> vddio switch off
	 * (analog VCI removed first, logic supply last).
	 */
	gpiod_direction_output(ctx->reset_gpio, 1);
	msleep(5);
	regulator_disable(ctx->supplies[EF60_VCI].consumer);
	msleep(100);
	regulator_disable(ctx->supplies[EF60_VDDIO].consumer);
	msleep(50);
	regulator_disable(ctx->supplies[EF60_VDDIO_SW].consumer);
	return 0;
}

static const struct drm_display_mode ef60_mode = {
	.clock = (1080 + 100 + 10 + 50) * (1920 + 4 + 2 + 4) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 100,
	.hsync_end = 1080 + 100 + 10,
	.htotal = 1080 + 100 + 10 + 50,
	.vdisplay = 1920,
	.vsync_start = 1920 + 4,
	.vsync_end = 1920 + 4 + 2,
	.vtotal = 1920 + 4 + 2 + 4,
	.width_mm = 62,		/* 5.0 inch 16:9 */
	.height_mm = 110,
};

/*
 * Refresh rates above the stock 60 Hz: the stock picture timing (blanking
 * included) with a proportionally faster pixel clock, so the panel sees the
 * same lines and porches and only the link rate changes. The stock mode stays
 * the preferred one (boot, recovery, charger); a faster one is used only when
 * user space asks for it. Rates up to max_hz are offered.
 */
static const unsigned int ef60_extra_hz[] = { 75 };

static unsigned int ef60_max_hz = 75;
module_param_named(max_hz, ef60_max_hz, uint, 0444);
MODULE_PARM_DESC(max_hz, "highest refresh rate offered (stock: 60, default 75)");

static int ef60_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	int n = drm_connector_helper_get_modes_fixed(connector, &ef60_mode);
	unsigned int i;

	if (n <= 0)
		return n;
	for (i = 0; i < ARRAY_SIZE(ef60_extra_hz); i++) {
		struct drm_display_mode *mode;

		if (ef60_extra_hz[i] > ef60_max_hz)
			continue;
		mode = drm_mode_duplicate(connector->dev, &ef60_mode);
		if (!mode)
			break;
		mode->clock = mode->htotal * mode->vtotal * ef60_extra_hz[i] / 1000;
		mode->type = DRM_MODE_TYPE_DRIVER;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
		n++;
	}
	return n;
}

static const struct drm_panel_funcs ef60_panel_funcs = {
	.prepare = ef60_prepare,
	.enable = ef60_enable,
	.disable = ef60_disable,
	.unprepare = ef60_unprepare,
	.get_modes = ef60_get_modes,
};

static int ef60_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct ef60_r63311 *ctx = mipi_dsi_get_drvdata(dsi);
	u16 brightness = backlight_get_brightness(bl);
	int ret;

	/* stock: never above bl-max-level, never below bl-min-level unless off */
	brightness = min_t(u16, brightness, EF60_BL_MAX);

	/* stock: no backlight command while the panel is off (panel_power_on check) */
	if (!ctx || !ctx->powered)
		return 0;

	/* stock: level 0 -> BL_EN low; first non-zero level -> BL_EN high */
	if (!brightness) {
		if (ctx->bl_en_gpio)
			gpiod_set_value_cansleep(ctx->bl_en_gpio, 0);
		return 0;
	}

	/* panel still starting up: write this level when it keeps it (see bl_ready) */
	if (ktime_before(ktime_get(), ctx->bl_ready)) {
		if (ctx->bl_ready != KTIME_MAX)
			mod_delayed_work(system_wq, &ctx->bl_work,
					 usecs_to_jiffies(ktime_us_delta(ctx->bl_ready,
									 ktime_get())) + 1);
		return 0;
	}

	/*
	 * Level first, then BL_EN: after a panel power-on the brightness
	 * register still holds the on-sequence value (0x6e), which would be
	 * shown for the length of this command if BL_EN came up first.
	 * (The DD change of 9da882055 was right but not the whole fix: with a
	 * screen off/on by key events Android's level came 167 ms after the
	 * start and was kept, with the power key it comes 8 ms after.)
	 */
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	if (ctx->bl_en_gpio)
		gpiod_set_value_cansleep(ctx->bl_en_gpio, 1);
	if (ret < 0)
		dev_warn_ratelimited(&dsi->dev, "ef60 panel: brightness %u failed: %d\n",
				     brightness, ret);
	return ret < 0 ? ret : 0;
}

static const struct backlight_ops ef60_bl_ops = {
	.update_status = ef60_bl_update_status,
};

static struct backlight_device *ef60_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = EF60_BL_DEFAULT,
		.max_brightness = EF60_BL_MAX,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					      &ef60_bl_ops, &props);
}

/*
 * The Pantech bootloader stops the MDP timing engine before it jumps to the
 * kernel (INTF timing engine reads 0 at mdp5 probe, MDSS GDSC still on) but
 * leaves the panel initialised with the backlight enabled. Until the display
 * driver restarts the video stream (about 3 s into the boot) the lit panel
 * shows an undriven picture: the blue flash at boot. Turn BL_EN off as early
 * as the GPIO controller is available; the panel driver turns it back on with
 * the first frame. Only the backlight enable line is touched: no panel power,
 * reset or init sequence.
 */
static bool ef60_bl_on_at_boot;
static struct ef60_r63311 *ef60_splash_ctx;

/* drivers/gpu/drm/msm/msm_mdss.c: the boot loader's video stream is still running */
extern bool ef60_splash_video_running;
void ef60_panel_splash_backlight_off(void);

/*
 * Called by the display driver right before it stops the boot loader's video
 * stream: the panel must not be lit without a picture. BL_EN only.
 */
void ef60_panel_splash_backlight_off(void)
{
	struct ef60_r63311 *ctx = ef60_splash_ctx;
	struct device_node *np;
	struct gpio_desc *bl;

	if (ctx) {
		if (ctx->bl_en_gpio)
			gpiod_direction_output(ctx->bl_en_gpio, 0);
		return;
	}
	/* the panel has not probed yet: take the line for a moment, as the early check does */
	np = of_find_compatible_node(NULL, NULL, "pantech,ef60-r63311");
	if (!np)
		return;
	bl = fwnode_gpiod_get_index(of_fwnode_handle(np), "backlight-enable", 0,
				    GPIOD_ASIS, "ef60-bl-splash");
	of_node_put(np);
	if (IS_ERR(bl)) {
		pr_warn("ef60 panel: splash backlight off failed (%ld)\n", PTR_ERR(bl));
		return;
	}
	gpiod_direction_output(bl, 0);
	gpiod_put(bl);
}
EXPORT_SYMBOL_GPL(ef60_panel_splash_backlight_off);

static int __init ef60_early_backlight_off(void)
{
	struct device_node *np;
	struct gpio_desc *bl;
	int v;

	if (!of_machine_is_compatible("pantech,ef60"))
		return 0;
	np = of_find_compatible_node(NULL, NULL, "pantech,ef60-r63311");
	if (!np)
		return 0;
	bl = fwnode_gpiod_get_index(of_fwnode_handle(np), "backlight-enable", 0,
				    GPIOD_ASIS, "ef60-bl-early");
	of_node_put(np);
	if (IS_ERR(bl)) {
		pr_info("ef60 panel: early backlight check skipped (%ld)\n", PTR_ERR(bl));
		return 0;
	}
	v = gpiod_get_value_cansleep(bl);
	if (v > 0) {
		ef60_bl_on_at_boot = true;
		/*
		 * 11-27: the boot loader does leave its picture running (the
		 * timing engine read 0 at the mdp5 probe only because Linux
		 * had reset the MDSS block by then). While that stream is
		 * alive and its clocks are held, the backlight stays on; the
		 * display driver turns it off right before it stops the stream.
		 */
		if (!READ_ONCE(ef60_splash_video_running))
			gpiod_direction_output(bl, 0);
	}
	pr_info("ef60 panel: backlight enable %s at boot%s\n", v > 0 ? "high" : "low",
		v <= 0 ? "" : READ_ONCE(ef60_splash_video_running) ?
		", boot loader video running: left on" : ", off until the first frame");
	gpiod_put(bl);
	return 0;
}
fs_initcall(ef60_early_backlight_off);

static int ef60_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct ef60_r63311 *ctx;
	int i, ret;

	ctx = devm_drm_panel_alloc(dev, struct ef60_r63311, panel,
				   &ef60_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	for (i = 0; i < ARRAY_SIZE(ctx->supplies); i++)
		ctx->supplies[i].supply = ef60_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ctx->supplies), ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	/* leave reset / backlight enable as the bootloader set them (continuous splash) */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->bl_en_gpio = devm_gpiod_get_optional(dev, "backlight-enable", GPIOD_ASIS);
	if (IS_ERR(ctx->bl_en_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->bl_en_gpio),
				     "Failed to get backlight-enable-gpios\n");
	/*
	 * The bootloader lit the panel (splash) if the backlight enable is
	 * high, or was high when the early initcall below turned it off.
	 */
	ctx->splash_on = ctx->bl_en_gpio &&
			 (ef60_bl_on_at_boot ||
			  gpiod_get_value_cansleep(ctx->bl_en_gpio) > 0) &&
			 gpiod_get_value_cansleep(ctx->reset_gpio) == 0;
	dev_info(dev, "ef60 panel: bootloader splash %s\n", ctx->splash_on ? "on" : "off");
	/*
	 * No picture is being sent to the panel at this point (the bootloader
	 * stopped the timing engine): keep it dark until the first frame.
	 */
	if (ctx->splash_on && gpiod_get_value_cansleep(ctx->bl_en_gpio) > 0 &&
	    !READ_ONCE(ef60_splash_video_running))
		gpiod_direction_output(ctx->bl_en_gpio, 0);
	ef60_splash_ctx = ctx;

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/*
	 * Downstream: qcom,mdss-dsi-traffic-mode = "non_burst_sync_event", so no
	 * MIPI_DSI_MODE_VIDEO_SYNC_PULSE (that selects non-burst sync *pulse*).
	 * Link-layer bits copied from the stock dsi-panel-r63311-1080p-video-ef60
	 * node as mdss_dsi_host_init() programs them:
	 *  - qcom,mdss-dsi-h-sync-pulse = <1>   -> VID_CFG0 PULSE_MODE_HSA_HE
	 *  - no qcom,mdss-dsi-force-clock-lane-hs -> CLKLN_HS_FORCE_REQUEST clear
	 * One bit differs: the stock node has no qcom,mdss-dsi-tx-eot-append, but
	 * this panel expects the EoT packet. Without it the panel counts 10 DSI
	 * protocol errors in every frame (DCS 05h, at 60 and at 75 Hz), with it
	 * none.
	 */
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_LPM |
			  MIPI_DSI_MODE_VIDEO_HSE | MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;
	INIT_DELAYED_WORK(&ctx->bl_work, ef60_bl_work);

	ctx->panel.backlight = ef60_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		dev_err(dev, "Failed to attach to DSI host: %d\n", ret);
		drm_panel_remove(&ctx->panel);
		return ret;
	}

	return 0;
}

static void ef60_remove(struct mipi_dsi_device *dsi)
{
	struct ef60_r63311 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ef60_of_match[] = {
	{ .compatible = "pantech,ef60-r63311" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ef60_of_match);

static struct mipi_dsi_driver ef60_driver = {
	.probe = ef60_probe,
	.remove = ef60_remove,
	.driver = {
		.name = "panel-pantech-ef60-r63311",
		.of_match_table = ef60_of_match,
	},
};
module_mipi_dsi_driver(ef60_driver);

MODULE_DESCRIPTION("DRM driver for the Pantech ef60 R63311 1080p video mode DSI panel");
MODULE_LICENSE("GPL");
