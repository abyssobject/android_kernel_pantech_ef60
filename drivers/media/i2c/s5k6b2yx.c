// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K6B2YX 2 MP CMOS sensor - minimal driver for the camera bring-up
 * of the Pantech IM-A900 (ef60, front camera).
 *
 * There is no public register documentation. The register tables
 * (s5k6b2yx_regs.h) are the ones of the phone's vendor sensor library; the
 * power sequence is the one of the vendor kernel (s5k6b2yx.c), already proven
 * on mainline by the id probe (drivers/misc/ef60_camid.c).
 *
 * One mode (the vendor library has no other): 1920x1088 RAW10 (GBRG) at
 * 30 fps over two lanes, line length 2152, frame length 1116. The vendor
 * library gives 91.5 Mpixel/s on the bus with the 19.2 MHz master clock,
 * i.e. about 458 Mbit/s per lane, link frequency 229 MHz.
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

#include "s5k6b2yx_regs.h"

#define S5K6B2_REG_CHIP_ID		0x0000
#define S5K6B2_CHIP_ID			0x6b20
#define S5K6B2_REG_MODE_SELECT		0x0100
#define S5K6B2_REG_GROUP_HOLD		0x0104
#define S5K6B2_REG_COARSE_TIME		0x0202
/*
 * Analogue gain as the phone's vendor library programs it: a 16 bit code,
 * 32 = 1x, up to 0x200 = 16x.
 */
#define S5K6B2_REG_ANALOG_GAIN		0x0204
#define S5K6B2_GAIN_UNITY		32
#define S5K6B2_GAIN_MAX			0x200

#define S5K6B2_MCLK_RATE		19200000
#define S5K6B2_LINK_FREQ		229000000
#define S5K6B2_PIXEL_RATE		91500000
#define S5K6B2_WIDTH			1920
#define S5K6B2_HEIGHT			1088
#define S5K6B2_LINE_LENGTH		2152
#define S5K6B2_FRAME_LENGTH		1116
#define S5K6B2_EXPOSURE_OFFSET		4	/* vendor "vert_offset" */

static const s64 s5k6b2_link_freqs[] = { S5K6B2_LINK_FREQ };

struct s5k6b2 {
	struct device *dev;
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct regulator *vdig, *vana;
	struct clk *mclk;
	struct gpio_desc *reset;
	struct mutex lock;
	bool streaming;
};

static inline struct s5k6b2 *to_s5k6b2(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k6b2, sd);
}

static int s5k6b2_write(struct s5k6b2 *s5k, u16 reg, u8 val)
{
	u8 buf[3] = { reg >> 8, reg & 0xff, val };
	int ret = i2c_master_send(s5k->client, buf, sizeof(buf));

	if (ret != sizeof(buf)) {
		dev_err(s5k->dev, "write 0x%04x failed: %d\n", reg, ret);
		return ret < 0 ? ret : -EIO;
	}
	return 0;
}

static int s5k6b2_write_table(struct s5k6b2 *s5k, const struct s5k6b2yx_reg *regs,
			      unsigned int n)
{
	unsigned int i;
	int ret;

	for (i = 0; i < n; i++) {
		ret = s5k6b2_write(s5k, regs[i].addr, regs[i].val);
		if (ret)
			return ret;
	}
	return 0;
}

static int s5k6b2_read16(struct s5k6b2 *s5k, u16 reg, u16 *val)
{
	u8 addr[2] = { reg >> 8, reg & 0xff };
	u8 data[2] = { 0, 0 };
	struct i2c_msg msgs[] = {
		{ .addr = s5k->client->addr, .flags = 0, .len = 2, .buf = addr },
		{ .addr = s5k->client->addr, .flags = I2C_M_RD, .len = 2, .buf = data },
	};
	int ret = i2c_transfer(s5k->client->adapter, msgs, ARRAY_SIZE(msgs));

	if (ret != ARRAY_SIZE(msgs))
		return ret < 0 ? ret : -EIO;
	*val = (data[0] << 8) | data[1];
	return 0;
}

/* vendor order: digital, analog, reset low-high, clock */
static int s5k6b2_power_on(struct device *dev)
{
	struct s5k6b2 *s5k = to_s5k6b2(dev_get_drvdata(dev));
	int ret;

	gpiod_set_value_cansleep(s5k->reset, 1);	/* asserted = line low */
	ret = regulator_enable(s5k->vdig);
	if (ret)
		return ret;
	ret = regulator_enable(s5k->vana);
	if (ret)
		goto err_vdig;
	usleep_range(4000, 5000);
	gpiod_set_value_cansleep(s5k->reset, 0);
	msleep(30);

	ret = clk_set_rate(s5k->mclk, S5K6B2_MCLK_RATE);
	if (!ret)
		ret = clk_prepare_enable(s5k->mclk);
	if (ret)
		goto err_vana;
	msleep(10);
	return 0;

err_vana:
	gpiod_set_value_cansleep(s5k->reset, 1);
	regulator_disable(s5k->vana);
err_vdig:
	regulator_disable(s5k->vdig);
	return ret;
}

static int s5k6b2_power_off(struct device *dev)
{
	struct s5k6b2 *s5k = to_s5k6b2(dev_get_drvdata(dev));

	clk_disable_unprepare(s5k->mclk);
	gpiod_set_value_cansleep(s5k->reset, 1);
	regulator_disable(s5k->vana);
	regulator_disable(s5k->vdig);
	return 0;
}

static int s5k6b2_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k6b2 *s5k = container_of(ctrl->handler, struct s5k6b2, ctrls);
	int ret = 0;

	/* applied by __v4l2_ctrl_handler_setup() at stream start when powered down */
	if (!pm_runtime_get_if_in_use(s5k->dev))
		return 0;

	if (ctrl->id == V4L2_CID_EXPOSURE) {
		ret = s5k6b2_write(s5k, S5K6B2_REG_GROUP_HOLD, 1);
		if (!ret)
			ret = s5k6b2_write(s5k, S5K6B2_REG_COARSE_TIME, ctrl->val >> 8);
		if (!ret)
			ret = s5k6b2_write(s5k, S5K6B2_REG_COARSE_TIME + 1, ctrl->val & 0xff);
		if (!ret)
			ret = s5k6b2_write(s5k, S5K6B2_REG_GROUP_HOLD, 0);
	} else if (ctrl->id == V4L2_CID_ANALOGUE_GAIN) {
		ret = s5k6b2_write(s5k, S5K6B2_REG_ANALOG_GAIN, ctrl->val >> 8);
		if (!ret)
			ret = s5k6b2_write(s5k, S5K6B2_REG_ANALOG_GAIN + 1, ctrl->val & 0xff);
	}

	pm_runtime_put(s5k->dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5k6b2_ctrl_ops = {
	.s_ctrl = s5k6b2_s_ctrl,
};

/*
 * The sensor does not always answer after power-up: switched on again a few
 * seconds after it was switched off, the id read timed out on the CCI bus
 * ("master 1 queue 0 timeout") about once in four starts. Power it down and
 * up again, with a pause, before giving up.
 */
#define S5K6B2_START_ATTEMPTS	3

static int s5k6b2_check_id(struct s5k6b2 *s5k)
{
	u16 id = 0;
	int attempt, ret;

	for (attempt = 0; attempt < S5K6B2_START_ATTEMPTS; attempt++) {
		if (attempt) {
			s5k6b2_power_off(s5k->dev);
			msleep(60);
			ret = s5k6b2_power_on(s5k->dev);
			if (ret)
				return ret;
		}
		ret = s5k6b2_read16(s5k, S5K6B2_REG_CHIP_ID, &id);
		if (!ret && id == S5K6B2_CHIP_ID) {
			if (attempt)
				dev_info(s5k->dev, "answered after %d power cycle(s)\n", attempt);
			return 0;
		}
		dev_warn(s5k->dev, "chip id 0x%04x (error %d), expected 0x%04x\n", id, ret,
			 S5K6B2_CHIP_ID);
	}
	return ret ? ret : -ENODEV;
}

static int s5k6b2_start(struct s5k6b2 *s5k)
{
	int ret;

	ret = s5k6b2_check_id(s5k);
	if (ret)
		return ret;

	ret = s5k6b2_write_table(s5k, s5k6b2yx_init, ARRAY_SIZE(s5k6b2yx_init));
	if (!ret)
		ret = s5k6b2_write_table(s5k, s5k6b2yx_mode_1920x1088,
					 ARRAY_SIZE(s5k6b2yx_mode_1920x1088));
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&s5k->ctrls);
	if (!ret)
		ret = s5k6b2_write(s5k, S5K6B2_REG_MODE_SELECT, 1);
	return ret;
}

static int s5k6b2_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct s5k6b2 *s5k = to_s5k6b2(sd);
	int ret = 0;

	mutex_lock(&s5k->lock);
	if (enable && !s5k->streaming) {
		ret = pm_runtime_resume_and_get(s5k->dev);
		if (ret)
			goto out;
		ret = s5k6b2_start(s5k);
		if (ret) {
			pm_runtime_put_sync(s5k->dev);
			goto out;
		}
		s5k->streaming = true;
	} else if (!enable && s5k->streaming) {
		s5k6b2_write(s5k, S5K6B2_REG_MODE_SELECT, 0);
		/* powered down now, not "soon": the next start is a clean power-up */
		pm_runtime_put_sync(s5k->dev);
		s5k->streaming = false;
	}
out:
	mutex_unlock(&s5k->lock);
	return ret;
}

static void s5k6b2_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = S5K6B2_WIDTH;
	fmt->height = S5K6B2_HEIGHT;
	fmt->code = MEDIA_BUS_FMT_SGBRG10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
}

static int s5k6b2_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SGBRG10_1X10;
	return 0;
}

static int s5k6b2_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != MEDIA_BUS_FMT_SGBRG10_1X10)
		return -EINVAL;
	fse->min_width = fse->max_width = S5K6B2_WIDTH;
	fse->min_height = fse->max_height = S5K6B2_HEIGHT;
	return 0;
}

/* one fixed mode: get and set both report it */
static int s5k6b2_get_set_format(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *format)
{
	s5k6b2_fill_format(&format->format);
	*v4l2_subdev_state_get_format(state, format->pad) = format->format;
	return 0;
}

static int s5k6b2_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	s5k6b2_fill_format(v4l2_subdev_state_get_format(state, 0));
	return 0;
}

static const struct v4l2_subdev_video_ops s5k6b2_video_ops = {
	.s_stream = s5k6b2_s_stream,
};

static const struct v4l2_subdev_pad_ops s5k6b2_pad_ops = {
	.enum_mbus_code = s5k6b2_enum_mbus_code,
	.enum_frame_size = s5k6b2_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k6b2_get_set_format,
};

static const struct v4l2_subdev_ops s5k6b2_subdev_ops = {
	.video = &s5k6b2_video_ops,
	.pad = &s5k6b2_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k6b2_internal_ops = {
	.init_state = s5k6b2_init_state,
};

static int s5k6b2_init_ctrls(struct s5k6b2 *s5k)
{
	struct v4l2_ctrl_handler *h = &s5k->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	ret = v4l2_fwnode_device_parse(s5k->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(h, 7);
	h->lock = &s5k->lock;

	ctrl = v4l2_ctrl_new_int_menu(h, NULL, V4L2_CID_LINK_FREQ, 0, 0, s5k6b2_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std(h, NULL, V4L2_CID_PIXEL_RATE, S5K6B2_PIXEL_RATE, S5K6B2_PIXEL_RATE, 1,
			  S5K6B2_PIXEL_RATE);
	ctrl = v4l2_ctrl_new_std(h, NULL, V4L2_CID_HBLANK, S5K6B2_LINE_LENGTH - S5K6B2_WIDTH,
				 S5K6B2_LINE_LENGTH - S5K6B2_WIDTH, 1,
				 S5K6B2_LINE_LENGTH - S5K6B2_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctrl = v4l2_ctrl_new_std(h, NULL, V4L2_CID_VBLANK, S5K6B2_FRAME_LENGTH - S5K6B2_HEIGHT,
				 S5K6B2_FRAME_LENGTH - S5K6B2_HEIGHT, 1,
				 S5K6B2_FRAME_LENGTH - S5K6B2_HEIGHT);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std(h, &s5k6b2_ctrl_ops, V4L2_CID_EXPOSURE, 1,
			  S5K6B2_FRAME_LENGTH - S5K6B2_EXPOSURE_OFFSET, 1,
			  S5K6B2_FRAME_LENGTH - S5K6B2_EXPOSURE_OFFSET);
	v4l2_ctrl_new_std(h, &s5k6b2_ctrl_ops, V4L2_CID_ANALOGUE_GAIN, S5K6B2_GAIN_UNITY,
			  S5K6B2_GAIN_MAX, 1, S5K6B2_GAIN_UNITY);
	v4l2_ctrl_new_fwnode_properties(h, &s5k6b2_ctrl_ops, &props);

	if (h->error) {
		ret = h->error;
		v4l2_ctrl_handler_free(h);
		return ret;
	}
	s5k->sd.ctrl_handler = h;
	return 0;
}

static int s5k6b2_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k6b2 *s5k;
	int ret;

	s5k = devm_kzalloc(dev, sizeof(*s5k), GFP_KERNEL);
	if (!s5k)
		return -ENOMEM;
	s5k->dev = dev;
	s5k->client = client;
	mutex_init(&s5k->lock);

	s5k->vdig = devm_regulator_get(dev, "vdig");
	if (IS_ERR(s5k->vdig))
		return dev_err_probe(dev, PTR_ERR(s5k->vdig), "vdig\n");
	s5k->vana = devm_regulator_get(dev, "vana");
	if (IS_ERR(s5k->vana))
		return dev_err_probe(dev, PTR_ERR(s5k->vana), "vana\n");
	s5k->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(s5k->mclk))
		return dev_err_probe(dev, PTR_ERR(s5k->mclk), "mclk\n");
	s5k->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s5k->reset))
		return dev_err_probe(dev, PTR_ERR(s5k->reset), "reset gpio\n");

	v4l2_i2c_subdev_init(&s5k->sd, client, &s5k6b2_subdev_ops);
	s5k->sd.internal_ops = &s5k6b2_internal_ops;
	s5k->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = s5k6b2_init_ctrls(s5k);
	if (ret)
		return dev_err_probe(dev, ret, "controls\n");

	ret = media_entity_pads_init(&s5k->sd.entity, 1, &s5k->pad);
	if (ret)
		goto err_ctrls;
	s5k->sd.state_lock = s5k->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&s5k->sd);
	if (ret)
		goto err_entity;

	/* nothing is powered until a stream is started */
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&s5k->sd);
	if (ret) {
		dev_err_probe(dev, ret, "sub-device registration\n");
		goto err_pm;
	}
	dev_info(dev, "s5k6b2yx registered (1920x1088 RAW10, 2 lanes, nothing powered)\n");
	return 0;

err_pm:
	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(&s5k->sd);
err_entity:
	media_entity_cleanup(&s5k->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&s5k->ctrls);
	return ret;
}

static void s5k6b2_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k6b2 *s5k = to_s5k6b2(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s5k->ctrls);
	pm_runtime_disable(s5k->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5k6b2_pm_ops, s5k6b2_power_off, s5k6b2_power_on, NULL);

static const struct of_device_id s5k6b2_of_match[] = {
	{ .compatible = "samsung,s5k6b2yx" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k6b2_of_match);

static struct i2c_driver s5k6b2_driver = {
	.driver = {
		.name = "s5k6b2yx",
		.of_match_table = s5k6b2_of_match,
		.pm = pm_ptr(&s5k6b2_pm_ops),
	},
	.probe = s5k6b2_probe,
	.remove = s5k6b2_remove,
};
module_i2c_driver(s5k6b2_driver);

MODULE_DESCRIPTION("Samsung S5K6B2YX sensor driver (ef60 bring-up)");
MODULE_LICENSE("GPL");
