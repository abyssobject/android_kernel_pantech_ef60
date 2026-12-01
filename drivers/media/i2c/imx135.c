// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX135 13 MP CMOS sensor - minimal driver for the camera bring-up of
 * the Pantech IM-A900 (ef60).
 *
 * There is no public register documentation. The register tables
 * (imx135_regs.h) are the ones of the phone's vendor sensor library; the
 * power sequence is the one of the vendor kernel (imx135.c), already proven
 * on mainline by the id probe (drivers/misc/ef60_camid.c).
 *
 * Two modes of the vendor library, RAW10 over four lanes with the 19.2 MHz
 * master clock (PLL = 19.2 MHz / 12 * multiplier, lane rate = PLL / output
 * system divider, bus pixel rate = lane rate * 4 / 10):
 *   2104x1560 (2x2 binning), 30 fps: multiplier 415, divider 2 -> 332 Mbit/s
 *     per lane, link frequency 166 MHz, 132.8 Mpixel/s (the default)
 *   4208x3120 (full), 24 fps: multiplier 562, divider 1 -> 899.2 Mbit/s per
 *     lane, link frequency 449.6 MHz, 359.68 Mpixel/s. On MSM8974 this needs
 *     the 200 MHz CSI clock, i.e. the camera subsystem's CX nominal vote.
 * The line length is 4572 in both modes.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#include "imx135_regs.h"

#define IMX135_REG_MODE_SELECT		0x0100
#define IMX135_REG_GROUP_HOLD		0x0104
#define IMX135_REG_CHIP_ID		0x0016
#define IMX135_CHIP_ID			0x0135
#define IMX135_REG_COARSE_TIME		0x0202
#define IMX135_REG_ANALOG_GAIN		0x0205
#define IMX135_REG_VENDOR_START		0x3a43	/* written before streaming by the vendor */

#define IMX135_MCLK_RATE		19200000
#define IMX135_LINE_LENGTH		4572
#define IMX135_EXPOSURE_OFFSET		4	/* vendor "vert_offset" */

static const s64 imx135_link_freqs[] = { 166000000, 449600000 };

struct imx135_mode {
	u32 width;
	u32 height;
	u32 frame_length;
	unsigned int link_freq_index;
	s64 pixel_rate;
	const struct imx135_reg *regs;
	unsigned int nregs;
};

/* the first entry is the default */
static const struct imx135_mode imx135_modes[] = {
	{
		.width = 2104, .height = 1560, .frame_length = 1936,
		.link_freq_index = 0, .pixel_rate = 132800000,
		.regs = imx135_mode_2104x1560,
		.nregs = ARRAY_SIZE(imx135_mode_2104x1560),
	}, {
		.width = 4208, .height = 3120, .frame_length = 3276,
		.link_freq_index = 1, .pixel_rate = 359680000,
		.regs = imx135_mode_4208x3120,
		.nregs = ARRAY_SIZE(imx135_mode_4208x3120),
	},
};

struct imx135 {
	const struct imx135_mode *mode;
	struct v4l2_ctrl *link_freq, *pixel_rate, *hblank, *vblank;
	struct device *dev;
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
	struct regulator *vdig, *vana, *vio, *vaf;
	struct clk *mclk;
	struct gpio_desc *reset, *wp;
	struct mutex lock;
	bool streaming;
};

static inline struct imx135 *to_imx135(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx135, sd);
}

static int imx135_write(struct imx135 *imx, u16 reg, u8 val)
{
	u8 buf[3] = { reg >> 8, reg & 0xff, val };
	int ret = i2c_master_send(imx->client, buf, sizeof(buf));

	if (ret != sizeof(buf)) {
		dev_err(imx->dev, "write 0x%04x failed: %d\n", reg, ret);
		return ret < 0 ? ret : -EIO;
	}
	return 0;
}

static int imx135_write16(struct imx135 *imx, u16 reg, u16 val)
{
	int ret = imx135_write(imx, reg, val >> 8);

	return ret ? ret : imx135_write(imx, reg + 1, val & 0xff);
}

static int imx135_write_table(struct imx135 *imx, const struct imx135_reg *regs, unsigned int n)
{
	unsigned int i;
	int ret;

	for (i = 0; i < n; i++) {
		ret = imx135_write(imx, regs[i].addr, regs[i].val);
		if (ret)
			return ret;
	}
	return 0;
}

static int imx135_read16(struct imx135 *imx, u16 reg, u16 *val)
{
	u8 addr[2] = { reg >> 8, reg & 0xff };
	u8 data[2] = { 0, 0 };
	struct i2c_msg msgs[] = {
		{ .addr = imx->client->addr, .flags = 0, .len = 2, .buf = addr },
		{ .addr = imx->client->addr, .flags = I2C_M_RD, .len = 2, .buf = data },
	};
	int ret = i2c_transfer(imx->client->adapter, msgs, ARRAY_SIZE(msgs));

	if (ret != ARRAY_SIZE(msgs))
		return ret < 0 ? ret : -EIO;
	*val = (data[0] << 8) | data[1];
	return 0;
}

/* vendor order: write protect high, digital, analog, io, reset low-high, clock, autofocus */
static int imx135_power_on(struct device *dev)
{
	struct imx135 *imx = to_imx135(dev_get_drvdata(dev));
	int ret;

	if (imx->wp)
		gpiod_set_value_cansleep(imx->wp, 1);
	gpiod_set_value_cansleep(imx->reset, 1);	/* asserted = line low */

	ret = regulator_enable(imx->vdig);
	if (ret)
		goto err_wp;
	ret = regulator_enable(imx->vana);
	if (ret)
		goto err_vdig;
	ret = regulator_enable(imx->vio);
	if (ret)
		goto err_vana;
	usleep_range(4000, 5000);
	gpiod_set_value_cansleep(imx->reset, 0);
	msleep(30);

	ret = clk_set_rate(imx->mclk, IMX135_MCLK_RATE);
	if (!ret)
		ret = clk_prepare_enable(imx->mclk);
	if (ret)
		goto err_vio;
	usleep_range(1000, 2000);
	ret = regulator_enable(imx->vaf);
	if (ret)
		goto err_clk;
	msleep(5);
	return 0;

err_clk:
	clk_disable_unprepare(imx->mclk);
err_vio:
	gpiod_set_value_cansleep(imx->reset, 1);
	regulator_disable(imx->vio);
err_vana:
	regulator_disable(imx->vana);
err_vdig:
	regulator_disable(imx->vdig);
err_wp:
	if (imx->wp)
		gpiod_set_value_cansleep(imx->wp, 0);
	return ret;
}

static int imx135_power_off(struct device *dev)
{
	struct imx135 *imx = to_imx135(dev_get_drvdata(dev));

	regulator_disable(imx->vaf);
	clk_disable_unprepare(imx->mclk);
	gpiod_set_value_cansleep(imx->reset, 1);
	regulator_disable(imx->vio);
	regulator_disable(imx->vana);
	regulator_disable(imx->vdig);
	if (imx->wp)
		gpiod_set_value_cansleep(imx->wp, 0);
	return 0;
}

static int imx135_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx135 *imx = container_of(ctrl->handler, struct imx135, ctrls);
	int ret = 0;

	/* applied by __v4l2_ctrl_handler_setup() at stream start when powered down */
	if (!pm_runtime_get_if_in_use(imx->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = imx135_write(imx, IMX135_REG_GROUP_HOLD, 1);
		if (!ret)
			ret = imx135_write16(imx, IMX135_REG_COARSE_TIME, ctrl->val);
		if (!ret)
			ret = imx135_write(imx, IMX135_REG_GROUP_HOLD, 0);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = imx135_write(imx, IMX135_REG_ANALOG_GAIN, ctrl->val);
		break;
	default:
		break;
	}

	pm_runtime_put(imx->dev);
	return ret;
}

static const struct v4l2_ctrl_ops imx135_ctrl_ops = {
	.s_ctrl = imx135_s_ctrl,
};

/*
 * A sensor that does not answer after power-up gets a power cycle with a
 * pause before the start is given up (seen with the phone's front sensor on
 * the other CCI master; the same precaution here).
 */
#define IMX135_START_ATTEMPTS	3

static int imx135_check_id(struct imx135 *imx)
{
	u16 id = 0;
	int attempt, ret;

	for (attempt = 0; attempt < IMX135_START_ATTEMPTS; attempt++) {
		if (attempt) {
			imx135_power_off(imx->dev);
			msleep(60);
			ret = imx135_power_on(imx->dev);
			if (ret)
				return ret;
		}
		ret = imx135_read16(imx, IMX135_REG_CHIP_ID, &id);
		if (!ret && id == IMX135_CHIP_ID) {
			if (attempt)
				dev_info(imx->dev, "answered after %d power cycle(s)\n", attempt);
			return 0;
		}
		dev_warn(imx->dev, "chip id 0x%04x (error %d), expected 0x%04x\n", id, ret,
			 IMX135_CHIP_ID);
	}
	return ret ? ret : -ENODEV;
}

static int imx135_start(struct imx135 *imx)
{
	int ret;

	ret = imx135_check_id(imx);
	if (ret)
		return ret;

	ret = imx135_write_table(imx, imx135_init, ARRAY_SIZE(imx135_init));
	if (!ret)
		ret = imx135_write_table(imx, imx->mode->regs, imx->mode->nregs);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&imx->ctrls);
	if (!ret)
		ret = imx135_write(imx, IMX135_REG_VENDOR_START, 1);
	if (!ret)
		ret = imx135_write(imx, IMX135_REG_MODE_SELECT, 1);
	return ret;
}

static int imx135_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx135 *imx = to_imx135(sd);
	int ret = 0;

	mutex_lock(&imx->lock);
	if (enable && !imx->streaming) {
		ret = pm_runtime_resume_and_get(imx->dev);
		if (ret)
			goto out;
		ret = imx135_start(imx);
		if (ret) {
			pm_runtime_put_sync(imx->dev);
			goto out;
		}
		imx->streaming = true;
	} else if (!enable && imx->streaming) {
		imx135_write(imx, IMX135_REG_MODE_SELECT, 0);
		/* powered down now, not "soon": the next start is a clean power-up */
		pm_runtime_put_sync(imx->dev);
		imx->streaming = false;
	}
out:
	mutex_unlock(&imx->lock);
	return ret;
}

static void imx135_fill_format(const struct imx135_mode *mode, struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
}

static int imx135_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	return 0;
}

static int imx135_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(imx135_modes) || fse->code != MEDIA_BUS_FMT_SBGGR10_1X10)
		return -EINVAL;
	fse->min_width = fse->max_width = imx135_modes[fse->index].width;
	fse->min_height = fse->max_height = imx135_modes[fse->index].height;
	return 0;
}

/* called with the control handler lock (= the sub-device state lock) held */
static void imx135_update_ctrls(struct imx135 *imx, const struct imx135_mode *mode)
{
	int exp_max = mode->frame_length - IMX135_EXPOSURE_OFFSET;
	int hblank = IMX135_LINE_LENGTH - mode->width;
	int vblank = mode->frame_length - mode->height;

	__v4l2_ctrl_s_ctrl(imx->link_freq, mode->link_freq_index);
	__v4l2_ctrl_s_ctrl_int64(imx->pixel_rate, mode->pixel_rate);
	__v4l2_ctrl_modify_range(imx->hblank, hblank, hblank, 1, hblank);
	__v4l2_ctrl_modify_range(imx->vblank, vblank, vblank, 1, vblank);
	/* a full frame by default, as in the vendor mode tables */
	__v4l2_ctrl_modify_range(imx->exposure, 1, exp_max, 1, exp_max);
	if (imx->exposure->val > exp_max)
		__v4l2_ctrl_s_ctrl(imx->exposure, exp_max);
}

static int imx135_set_format(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			     struct v4l2_subdev_format *format)
{
	struct imx135 *imx = to_imx135(sd);
	const struct imx135_mode *mode;

	mode = v4l2_find_nearest_size(imx135_modes, ARRAY_SIZE(imx135_modes), width, height,
				      format->format.width, format->format.height);
	imx135_fill_format(mode, &format->format);
	*v4l2_subdev_state_get_format(state, format->pad) = format->format;

	if (format->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		if (imx->streaming && mode != imx->mode)
			return -EBUSY;
		imx->mode = mode;
		imx135_update_ctrls(imx, mode);
	}
	return 0;
}

static int imx135_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	imx135_fill_format(&imx135_modes[0], v4l2_subdev_state_get_format(state, 0));
	return 0;
}

static const struct v4l2_subdev_video_ops imx135_video_ops = {
	.s_stream = imx135_s_stream,
};

static const struct v4l2_subdev_pad_ops imx135_pad_ops = {
	.enum_mbus_code = imx135_enum_mbus_code,
	.enum_frame_size = imx135_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx135_set_format,
};

static const struct v4l2_subdev_ops imx135_subdev_ops = {
	.video = &imx135_video_ops,
	.pad = &imx135_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx135_internal_ops = {
	.init_state = imx135_init_state,
};

static int imx135_init_ctrls(struct imx135 *imx)
{
	struct v4l2_ctrl_handler *h = &imx->ctrls;
	struct v4l2_fwnode_device_properties props;
	const struct imx135_mode *mode = imx->mode;
	int exp_max = mode->frame_length - IMX135_EXPOSURE_OFFSET;
	int hblank = IMX135_LINE_LENGTH - mode->width;
	int vblank = mode->frame_length - mode->height;
	int ret;

	ret = v4l2_fwnode_device_parse(imx->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(h, 8);
	h->lock = &imx->lock;

	/* these four follow the mode (imx135_update_ctrls) */
	imx->link_freq = v4l2_ctrl_new_int_menu(h, NULL, V4L2_CID_LINK_FREQ,
						ARRAY_SIZE(imx135_link_freqs) - 1,
						mode->link_freq_index, imx135_link_freqs);
	if (imx->link_freq)
		imx->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	imx->pixel_rate = v4l2_ctrl_new_std(h, NULL, V4L2_CID_PIXEL_RATE,
					    imx135_modes[0].pixel_rate,
					    imx135_modes[ARRAY_SIZE(imx135_modes) - 1].pixel_rate,
					    1, mode->pixel_rate);
	imx->hblank = v4l2_ctrl_new_std(h, NULL, V4L2_CID_HBLANK, hblank, hblank, 1, hblank);
	if (imx->hblank)
		imx->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	imx->vblank = v4l2_ctrl_new_std(h, NULL, V4L2_CID_VBLANK, vblank, vblank, 1, vblank);
	if (imx->vblank)
		imx->vblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	/* a full frame by default, as in the vendor mode tables */
	imx->exposure = v4l2_ctrl_new_std(h, &imx135_ctrl_ops, V4L2_CID_EXPOSURE, 1,
					  exp_max, 1, exp_max);
	/* register value 0..224: gain = 256 / (256 - value), 1x..8x (vendor max gain 8) */
	imx->gain = v4l2_ctrl_new_std(h, &imx135_ctrl_ops, V4L2_CID_ANALOGUE_GAIN, 0, 224, 1, 0);
	v4l2_ctrl_new_fwnode_properties(h, &imx135_ctrl_ops, &props);

	if (h->error) {
		ret = h->error;
		v4l2_ctrl_handler_free(h);
		return ret;
	}
	imx->sd.ctrl_handler = h;
	return 0;
}

static int imx135_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx135 *imx;
	int ret;

	imx = devm_kzalloc(dev, sizeof(*imx), GFP_KERNEL);
	if (!imx)
		return -ENOMEM;
	imx->dev = dev;
	imx->client = client;
	imx->mode = &imx135_modes[0];
	mutex_init(&imx->lock);

	imx->vdig = devm_regulator_get(dev, "vdig");
	if (IS_ERR(imx->vdig))
		return dev_err_probe(dev, PTR_ERR(imx->vdig), "vdig\n");
	imx->vana = devm_regulator_get(dev, "vana");
	if (IS_ERR(imx->vana))
		return dev_err_probe(dev, PTR_ERR(imx->vana), "vana\n");
	imx->vio = devm_regulator_get(dev, "vio");
	if (IS_ERR(imx->vio))
		return dev_err_probe(dev, PTR_ERR(imx->vio), "vio\n");
	imx->vaf = devm_regulator_get(dev, "vaf");
	if (IS_ERR(imx->vaf))
		return dev_err_probe(dev, PTR_ERR(imx->vaf), "vaf\n");
	imx->wp = devm_gpiod_get_optional(dev, "wp", GPIOD_OUT_LOW);
	if (IS_ERR(imx->wp))
		return dev_err_probe(dev, PTR_ERR(imx->wp), "wp gpio\n");
	imx->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(imx->mclk))
		return dev_err_probe(dev, PTR_ERR(imx->mclk), "mclk\n");
	imx->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(imx->reset))
		return dev_err_probe(dev, PTR_ERR(imx->reset), "reset gpio\n");

	v4l2_i2c_subdev_init(&imx->sd, client, &imx135_subdev_ops);
	imx->sd.internal_ops = &imx135_internal_ops;
	imx->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = imx135_init_ctrls(imx);
	if (ret)
		return dev_err_probe(dev, ret, "controls\n");

	ret = media_entity_pads_init(&imx->sd.entity, 1, &imx->pad);
	if (ret)
		goto err_ctrls;
	imx->sd.state_lock = imx->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&imx->sd);
	if (ret)
		goto err_entity;

	/* nothing is powered until a stream is started */
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&imx->sd);
	if (ret) {
		dev_err_probe(dev, ret, "sub-device registration\n");
		goto err_pm;
	}
	dev_info(dev, "imx135 registered (2104x1560 and 4208x3120 RAW10, 4 lanes, nothing powered)\n");
	return 0;

err_pm:
	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(&imx->sd);
err_entity:
	media_entity_cleanup(&imx->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&imx->ctrls);
	return ret;
}

static void imx135_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx135 *imx = to_imx135(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&imx->ctrls);
	pm_runtime_disable(imx->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx135_pm_ops, imx135_power_off, imx135_power_on, NULL);

static const struct of_device_id imx135_of_match[] = {
	{ .compatible = "sony,imx135" },
	{ }
};
MODULE_DEVICE_TABLE(of, imx135_of_match);

static struct i2c_driver imx135_driver = {
	.driver = {
		.name = "imx135",
		.of_match_table = imx135_of_match,
		.pm = pm_ptr(&imx135_pm_ops),
	},
	.probe = imx135_probe,
	.remove = imx135_remove,
};
module_i2c_driver(imx135_driver);

MODULE_DESCRIPTION("Sony IMX135 sensor driver (ef60 bring-up)");
MODULE_LICENSE("GPL");
