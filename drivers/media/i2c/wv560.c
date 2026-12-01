// SPDX-License-Identifier: GPL-2.0
/*
 * Focus actuator of the Pantech IM-A900 rear camera module: "WV560", a voice
 * coil driver with a hall sensor and its own position loop (the vendor kernel
 * calls the type ACTUATOR_HVCM). I2C address 0x70 on the camera control bus.
 *
 * Everything known about the chip is the vendor's sequence in msm_actuator.c
 * (msm_actuator_hvcm_init_focus()) and what the chip did when that was run
 * from user space on the phone (2026-12-02): the hall position read back
 * follows the target to within 2 of 1024 over 70..1020; the lens rests near
 * 380 without power.
 *
 *   0x00  control: 0x08 reset, 0x06 standby, 0x07 loop on
 *   0x01  target position, low 8 bits
 *   0x02  target position, high 2 bits
 *   0x03  written 0 after the reset
 *   0x04  hall position, low 8 bits
 *   0x05  hall position, high 2 bits
 *   0x0a  low nibble: trim, a copy of register 0x2a; 0x20: set after the
 *         loop is on
 *   0x2a  factory trim
 *
 * The chip sits on the camera module: its supply is the module's autofocus
 * rail and the bus is pulled up by the sensor's I/O rail, so it only answers
 * while the sensor is powered. It is therefore set up at the first position
 * written after its node was opened, not at probe or open time, and nothing
 * is written when the node is closed (the sensor may be off already).
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>

#define WV560_REG_CONTROL	0x00
#define WV560_CONTROL_RESET	0x08
#define WV560_CONTROL_STANDBY	0x06
#define WV560_CONTROL_ON	0x07
#define WV560_REG_TARGET_L	0x01
#define WV560_REG_TARGET_H	0x02
#define WV560_REG_03		0x03
#define WV560_REG_HALL_L	0x04
#define WV560_REG_HALL_H	0x05
#define WV560_REG_TRIM		0x0a
#define WV560_TRIM_MASK		0x0f
#define WV560_TRIM_LOOP		0x20
#define WV560_REG_FACTORY_TRIM	0x2a

#define WV560_MAX_POS		1023

struct wv560 {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct regulator *vcc;
	struct mutex lock;
	bool ready;	/* set up since the node was opened */
};

static inline struct wv560 *to_wv560(struct v4l2_ctrl *ctrl)
{
	return container_of(ctrl->handler, struct wv560, ctrls);
}

/* the vendor's start: the lens stays where the hall sensor says it is */
static int wv560_setup(struct wv560 *w)
{
	struct i2c_client *c = w->client;
	int ret, trim, lo, hi;

	usleep_range(1000, 1500);
	ret = i2c_smbus_write_byte_data(c, WV560_REG_CONTROL, WV560_CONTROL_RESET);
	if (ret)
		return ret;
	usleep_range(3000, 3500);
	ret = i2c_smbus_write_byte_data(c, WV560_REG_03, 0x00);
	if (ret)
		return ret;
	ret = i2c_smbus_write_byte_data(c, WV560_REG_CONTROL, WV560_CONTROL_STANDBY);
	if (ret)
		return ret;
	trim = i2c_smbus_read_byte_data(c, WV560_REG_FACTORY_TRIM);
	if (trim < 0)
		return trim;
	trim &= WV560_TRIM_MASK;
	ret = i2c_smbus_write_byte_data(c, WV560_REG_TRIM, trim);
	if (ret)
		return ret;

	lo = i2c_smbus_read_byte_data(c, WV560_REG_HALL_L);
	hi = i2c_smbus_read_byte_data(c, WV560_REG_HALL_H);
	if (lo < 0 || hi < 0)
		return lo < 0 ? lo : hi;
	ret = i2c_smbus_write_byte_data(c, WV560_REG_TARGET_L, lo);
	if (ret)
		return ret;
	ret = i2c_smbus_write_byte_data(c, WV560_REG_TARGET_H, hi & 0x03);
	if (ret)
		return ret;

	ret = i2c_smbus_write_byte_data(c, WV560_REG_CONTROL, WV560_CONTROL_ON);
	if (ret)
		return ret;
	msleep(10);
	ret = i2c_smbus_write_byte_data(c, WV560_REG_TRIM, WV560_TRIM_LOOP | trim);
	if (ret)
		return ret;

	dev_dbg(&c->dev, "set up, lens at %d\n", ((hi & 0x03) << 8) | lo);
	return 0;
}

static int wv560_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct wv560 *w = to_wv560(ctrl);
	int ret = 0;

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	mutex_lock(&w->lock);
	if (!w->ready) {
		ret = wv560_setup(w);
		if (ret)
			dev_dbg(&w->client->dev,
				"no answer (%d): is the sensor streaming?\n", ret);
		else
			w->ready = true;
	}
	if (!ret)
		ret = i2c_smbus_write_byte_data(w->client, WV560_REG_TARGET_L,
						ctrl->val & 0xff);
	if (!ret)
		ret = i2c_smbus_write_byte_data(w->client, WV560_REG_TARGET_H,
						(ctrl->val >> 8) & 0x03);
	if (ret)
		w->ready = false;
	mutex_unlock(&w->lock);
	return ret;
}

static const struct v4l2_ctrl_ops wv560_ctrl_ops = {
	.s_ctrl = wv560_set_ctrl,
};

static int wv560_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct wv560 *w = container_of(sd, struct wv560, sd);
	int ret;

	ret = regulator_enable(w->vcc);
	if (ret)
		return ret;
	mutex_lock(&w->lock);
	w->ready = false;
	mutex_unlock(&w->lock);
	return 0;
}

static int wv560_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct wv560 *w = container_of(sd, struct wv560, sd);

	/* without power the lens goes back to its rest position by itself */
	mutex_lock(&w->lock);
	w->ready = false;
	mutex_unlock(&w->lock);
	regulator_disable(w->vcc);
	return 0;
}

static const struct v4l2_subdev_internal_ops wv560_int_ops = {
	.open = wv560_open,
	.close = wv560_close,
};

static const struct v4l2_subdev_core_ops wv560_core_ops = {
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_ops wv560_ops = {
	.core = &wv560_core_ops,
};

static int wv560_probe(struct i2c_client *client)
{
	struct wv560 *w;
	int ret;

	w = devm_kzalloc(&client->dev, sizeof(*w), GFP_KERNEL);
	if (!w)
		return -ENOMEM;
	w->client = client;
	mutex_init(&w->lock);

	w->vcc = devm_regulator_get(&client->dev, "vcc");
	if (IS_ERR(w->vcc))
		return dev_err_probe(&client->dev, PTR_ERR(w->vcc), "vcc\n");

	v4l2_i2c_subdev_init(&w->sd, client, &wv560_ops);
	w->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	w->sd.internal_ops = &wv560_int_ops;

	v4l2_ctrl_handler_init(&w->ctrls, 1);
	/*
	 * (volatile execution: a position is written even when it is the
	 * value the control already has - after a new open the chip has been
	 * without power and the lens is at rest)
	 */
	v4l2_ctrl_new_std(&w->ctrls, &wv560_ctrl_ops, V4L2_CID_FOCUS_ABSOLUTE,
			  0, WV560_MAX_POS, 1, 0);
	if (w->ctrls.error) {
		ret = w->ctrls.error;
		goto err_ctrls;
	}
	{
		struct v4l2_ctrl *c = v4l2_ctrl_find(&w->ctrls, V4L2_CID_FOCUS_ABSOLUTE);

		if (c)
			c->flags |= V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	}
	w->sd.ctrl_handler = &w->ctrls;

	ret = media_entity_pads_init(&w->sd.entity, 0, NULL);
	if (ret)
		goto err_ctrls;
	w->sd.entity.function = MEDIA_ENT_F_LENS;

	ret = v4l2_async_register_subdev(&w->sd);
	if (ret)
		goto err_entity;

	return 0;

err_entity:
	media_entity_cleanup(&w->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&w->ctrls);
	return ret;
}

static void wv560_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct wv560 *w = container_of(sd, struct wv560, sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&w->ctrls);
}

static const struct of_device_id wv560_of_match[] = {
	{ .compatible = "pantech,wv560" },
	{ }
};
MODULE_DEVICE_TABLE(of, wv560_of_match);

static struct i2c_driver wv560_driver = {
	.driver = {
		.name = "wv560",
		.of_match_table = wv560_of_match,
	},
	.probe = wv560_probe,
	.remove = wv560_remove,
};
module_i2c_driver(wv560_driver);

MODULE_DESCRIPTION("WV560 closed loop voice coil lens driver (Pantech camera modules)");
MODULE_LICENSE("GPL");
