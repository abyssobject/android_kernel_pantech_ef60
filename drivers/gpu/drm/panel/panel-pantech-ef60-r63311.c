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

#define EF60_BL_MAX	255
#define EF60_BL_DEFAULT	0x6e	/* value of the downstream on-sequence */

static const char * const ef60_supply_names[] = {
	"vci",		/* GPIO 34: lcd_vcip_ext_reg */
	"vddio-sw",	/* GPIO 69: lcd_vddio_ext_reg_switch */
	"vddio",	/* GPIO 14: lcd_vddio_reg */
};

struct ef60_r63311 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ef60_supply_names)];
	struct gpio_desc *reset_gpio;
	struct gpio_desc *bl_en_gpio;
	bool splash_on;		/* LK left the panel initialised and lit */
};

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
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x2c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x01);

	/* Downstream order: display on, then exit sleep + 120 ms */
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	/* bring-up: did the panel really take the sequence? (bit2 display on, bit4 sleep out) */
	if (!dsi_ctx.accum_err) {
		u8 mode = 0;
		int r = mipi_dsi_dcs_get_power_mode(ctx->dsi, &mode);

		dev_info(&ctx->dsi->dev, "ef60 panel: power mode read ret=%d mode=0x%02x\n", r, mode);
	}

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

/*
 * bring-up diagnostic: keep the panel exactly as the bootloader (LK splash) left
 * it -- no reset, no re-init -- to tell an init sequence problem from a video
 * stream problem. Enable with panel_pantech_ef60_r63311.handoff=1.
 */
static bool handoff;
module_param(handoff, bool, 0444);

static int ef60_prepare(struct drm_panel *panel)
{
	struct ef60_r63311 *ctx = to_ef60(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	/*
	 * Continuous splash: the LK bootloader leaves the panel initialised and lit.
	 * Re-running reset + the on-sequence from Linux leaves it dark (backlight off),
	 * so on the first enable keep the bootloader state. Later enables (after a
	 * panel power-off) still run the full sequence.
	 */
	if (handoff || ctx->splash_on) {
		ctx->splash_on = false;
		ret = regulator_bulk_enable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
		if (ret)
			return ret;
		gpiod_direction_output(ctx->bl_en_gpio, 1);
		dev_info(dev, "ef60 panel: keeping the bootloader (splash) panel state\n");
		return 0;
	}

	/* GPIOs were requested AS-IS for the splash handoff: make them outputs */
	gpiod_direction_output(ctx->bl_en_gpio, 0);
	gpiod_direction_output(ctx->reset_gpio, 1);

	/* vci -> vddio switch -> 50 ms -> vddio -> 10 ms (mdss_dsi.c) */
	ret = regulator_enable(ctx->supplies[0].consumer);
	if (ret)
		return ret;
	ret = regulator_enable(ctx->supplies[1].consumer);
	if (ret)
		goto err_vci;
	msleep(50);
	ret = regulator_enable(ctx->supplies[2].consumer);
	if (ret)
		goto err_sw;
	usleep_range(10000, 11000);

	/* qcom,mdss-dsi-reset-sequence = <1 20>, <0 20>, <1 20> */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(20);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	msleep(20);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(20);

	ret = ef60_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(ctx->bl_en_gpio, 1);
	return 0;

err_sw:
	regulator_disable(ctx->supplies[1].consumer);
err_vci:
	regulator_disable(ctx->supplies[0].consumer);
	return ret;
}

static int ef60_unprepare(struct drm_panel *panel)
{
	struct ef60_r63311 *ctx = to_ef60(panel);

	gpiod_direction_output(ctx->bl_en_gpio, 0);
	ef60_off(ctx);
	gpiod_direction_output(ctx->reset_gpio, 1);

	/* vddio -> 50 ms -> vddio switch -> vci */
	regulator_disable(ctx->supplies[2].consumer);
	msleep(50);
	regulator_disable(ctx->supplies[1].consumer);
	regulator_disable(ctx->supplies[0].consumer);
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

static int ef60_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &ef60_mode);
}

static const struct drm_panel_funcs ef60_panel_funcs = {
	.prepare = ef60_prepare,
	.unprepare = ef60_unprepare,
	.get_modes = ef60_get_modes,
};

static int ef60_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);
	int ret;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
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
	/* the bootloader lit the panel (splash) if the backlight enable is high */
	ctx->splash_on = ctx->bl_en_gpio && gpiod_get_value_cansleep(ctx->bl_en_gpio) > 0 &&
			 gpiod_get_value_cansleep(ctx->reset_gpio) == 0;
	dev_info(dev, "ef60 panel: bootloader splash %s\n", ctx->splash_on ? "on" : "off");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/*
	 * Downstream: qcom,mdss-dsi-traffic-mode = "non_burst_sync_event", so no
	 * MIPI_DSI_MODE_VIDEO_SYNC_PULSE (that selects non-burst sync *pulse*).
	 */
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;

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
