// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5K6B2YX front camera.
 * Normal-mode register values and power sequencing follow the jflte
 * downstream board-8064-camera.c and msm-jf/sensors/s5k6b2yx.c.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define S5K6B2YX_WIDTH 1936
#define S5K6B2YX_HEIGHT 1090
#define S5K6B2YX_LINE_LENGTH 2152
#define S5K6B2YX_FRAME_LENGTH 1116
/*
 * TEMPORARY, DO NOT UPSTREAM: fixed defaults for indoor light, until
 * userspace controls the exposure. 1020 lines are 30 ms, a multiple of the
 * 10 ms flicker period of lamps on 50 Hz mains. A gain of 32 is 1x.
 */
#define S5K6B2YX_TEMP_DEFAULT_EXPOSURE 1020
#define S5K6B2YX_TEMP_DEFAULT_GAIN 150

struct s5k6b2yx {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct mutex lock;
	struct clk *mclk;
	struct regulator *vddio;
	struct gpio_desc *reset;
	struct gpio_desc *standby;
	struct gpio_desc *ana_enable;
	bool streaming;
	u8 revision;
};

struct s5k6b2yx_reg {
	u16 addr;
	u8 value;
};

static const struct s5k6b2yx_reg s5k6b2yx_mode[] = {
	{ 0x31D3, 0x01 },
	{ 0x3426, 0x3A },
	{ 0x340D, 0x30 },
	{ 0x3067, 0x25 },
	{ 0x307D, 0x08 },
	{ 0x307E, 0x08 },
	{ 0x307F, 0x08 },
	{ 0x3080, 0x04 },
	{ 0x3073, 0x73 },
	{ 0x3074, 0x45 },
	{ 0x3075, 0xD4 },
	{ 0x3085, 0xF0 },
	{ 0x3068, 0x55 },
	{ 0x3069, 0x00 },
	{ 0x3063, 0x08 },
	{ 0x3064, 0x00 },
	{ 0x3010, 0x04 },
	{ 0x3247, 0x11 },
	{ 0x3083, 0x00 },
	{ 0x3084, 0x10 },
	{ 0x0306, 0x00 },
	{ 0x0307, 0xb7 },
	{ 0x3351, 0x02 },
	{ 0x3352, 0xDC },
	{ 0x3353, 0x00 },
	{ 0x3354, 0x00 },
	{ 0x7339, 0x03 },
	{ 0x0202, 0x04 },
	{ 0x0203, 0x5c },
	{ 0x0204, 0x00 },
	{ 0x0205, 0x22 },
	{ 0x0344, 0x00 },
	{ 0x0345, 0x00 },
	{ 0x0346, 0x00 },
	{ 0x0347, 0x02 },
	{ 0x0348, 0x07 },
	{ 0x0349, 0x8F },
	{ 0x034a, 0x04 },
	{ 0x034b, 0x43 },
	{ 0x034c, 0x07 },
	{ 0x034d, 0x90 },
	{ 0x034e, 0x04 },
	{ 0x034f, 0x42 },
	/* Explicit timing, otherwise inherited from sensor reset defaults. */
	{ 0x0305, 0x06 },
	{ 0x0340, 0x04 },
	{ 0x0341, 0x5c },
	{ 0x0342, 0x08 },
	{ 0x0343, 0x68 },
};

static struct s5k6b2yx *to_sensor(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k6b2yx, sd);
}

static int s5k6b2yx_read(struct s5k6b2yx *sensor, u16 reg, u8 *data, u16 len)
{
	struct i2c_client *client = sensor->client;
	u8 addr[] = { reg >> 8, reg & 0xff };
	struct i2c_msg msgs[] = {
		{ .addr = client->addr, .len = sizeof(addr), .buf = addr },
		{ .addr = client->addr, .flags = I2C_M_RD,
		  .len = len, .buf = data },
	};
	int ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));

	return ret == ARRAY_SIZE(msgs) ? 0 : (ret < 0 ? ret : -EIO);
}

static int s5k6b2yx_write(struct s5k6b2yx *sensor, u16 reg, u8 value)
{
	u8 data[] = { reg >> 8, reg & 0xff, value };
	int ret = i2c_master_send(sensor->client, data, sizeof(data));

	if (ret == sizeof(data))
		return 0;
	dev_err(&sensor->client->dev, "register %04x write failed: %d\n",
		reg, ret);
	return ret < 0 ? ret : -EIO;
}

static void s5k6b2yx_power_off(struct s5k6b2yx *sensor)
{
	int ret;

	clk_disable_unprepare(sensor->mclk);
	gpiod_set_value_cansleep(sensor->reset, 1);
	gpiod_set_value_cansleep(sensor->standby, 0);
	ret = regulator_disable(sensor->vddio);
	if (ret)
		dev_err(&sensor->client->dev, "I/O supply disable failed: %d\n", ret);
	usleep_range(400, 600);
	gpiod_set_value_cansleep(sensor->ana_enable, 0);
}

static int s5k6b2yx_power_on(struct s5k6b2yx *sensor)
{
	int ret;

	/* CAM_SENSOR_2.8V, then VT_CAM_1P8, then reset, then CAMCLK2. */
	gpiod_set_value_cansleep(sensor->ana_enable, 1);
	ret = regulator_enable(sensor->vddio);
	if (ret)
		goto disable_analog;
	usleep_range(1200, 1500);
	gpiod_set_value_cansleep(sensor->reset, 0);
	usleep_range(50, 100);
	ret = clk_prepare_enable(sensor->mclk);
	if (ret)
		goto assert_reset;
	usleep_range(5000, 6000);

	return 0;

assert_reset:
	gpiod_set_value_cansleep(sensor->reset, 1);
	regulator_disable(sensor->vddio);
	usleep_range(400, 600);
disable_analog:
	gpiod_set_value_cansleep(sensor->ana_enable, 0);
	return ret;
}

static int s5k6b2yx_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k6b2yx *sensor = container_of(ctrl->handler,
						struct s5k6b2yx, ctrls);
	u16 reg;
	int ret, release_ret;

	/* Cache values while powered down; apply at stream start. */
	if (!sensor->streaming)
		return 0;
	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		reg = 0x0202;
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		reg = 0x0204;
		break;
	default:
		return -EINVAL;
	}
	ret = s5k6b2yx_write(sensor, 0x0104, 1);
	if (ret)
		return ret;
	ret = s5k6b2yx_write(sensor, reg, ctrl->val >> 8);
	if (!ret)
		ret = s5k6b2yx_write(sensor, reg + 1, ctrl->val & 0xff);
	release_ret = s5k6b2yx_write(sensor, 0x0104, 0);
	return ret ? ret : release_ret;
}

static const struct v4l2_ctrl_ops s5k6b2yx_ctrl_ops = {
	.s_ctrl = s5k6b2yx_set_ctrl,
};

static int s5k6b2yx_stream(struct v4l2_subdev *sd, int enable)
{
	struct s5k6b2yx *sensor = to_sensor(sd);
	unsigned int i;
	int ret = 0;

	mutex_lock(&sensor->lock);
	if (sensor->streaming == !!enable)
		goto unlock;
	if (!enable) {
		ret = s5k6b2yx_write(sensor, 0x0100, 0);
		/* Let the last frame finish before removing the clock. */
		msleep(40);
		sensor->streaming = false;
		s5k6b2yx_power_off(sensor);
		goto unlock;
	}
	ret = s5k6b2yx_power_on(sensor);
	if (ret)
		goto unlock;
	for (i = 0; i < ARRAY_SIZE(s5k6b2yx_mode); i++) {
		u16 addr = s5k6b2yx_mode[i].addr;

		/* Downstream revision zero omits the efuse correction sequence. */
		if (sensor->revision == 0 &&
		    (addr == 0x31d3 || addr == 0x3426 || addr == 0x340d))
			continue;
		ret = s5k6b2yx_write(sensor, addr, s5k6b2yx_mode[i].value);
		if (ret)
			goto power_off;
	}
	sensor->streaming = true;
	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (!ret)
		ret = s5k6b2yx_write(sensor, 0x0100, 1);
	if (ret) {
		sensor->streaming = false;
		goto power_off;
	}
	goto unlock;
power_off:
	s5k6b2yx_power_off(sensor);
unlock:
	mutex_unlock(&sensor->lock);
	return ret;
}

static void s5k6b2yx_format(struct v4l2_mbus_framefmt *fmt)
{
	*fmt = (struct v4l2_mbus_framefmt) {
		.width = S5K6B2YX_WIDTH,
		.height = S5K6B2YX_HEIGHT,
		.code = MEDIA_BUS_FMT_SGRBG10_1X10,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
		.xfer_func = V4L2_XFER_FUNC_NONE,
	};
}

static int s5k6b2yx_get_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	if (fmt->pad)
		return -EINVAL;
	s5k6b2yx_format(&fmt->format);
	return 0;
}

static int s5k6b2yx_enum_code(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad || code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	return 0;
}

static int s5k6b2yx_enum_size(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_frame_size_enum *size)
{
	if (size->pad || size->index || size->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;
	size->min_width = size->max_width = S5K6B2YX_WIDTH;
	size->min_height = size->max_height = S5K6B2YX_HEIGHT;
	return 0;
}

static int s5k6b2yx_get_selection(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_selection *sel)
{
	if (sel->pad)
		return -EINVAL;
	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r = (struct v4l2_rect) { 0, 0, 1936, 1096 };
		break;
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP:
		/* Downstream normal mode reads rows 2 through 1091. */
		sel->r = (struct v4l2_rect) { 0, 2, S5K6B2YX_WIDTH, S5K6B2YX_HEIGHT };
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct v4l2_subdev_video_ops s5k6b2yx_video_ops = {
	.s_stream = s5k6b2yx_stream,
};

static const struct v4l2_subdev_pad_ops s5k6b2yx_pad_ops = {
	.enum_mbus_code = s5k6b2yx_enum_code,
	.enum_frame_size = s5k6b2yx_enum_size,
	.get_selection = s5k6b2yx_get_selection,
	.get_fmt = s5k6b2yx_get_fmt,
	.set_fmt = s5k6b2yx_get_fmt,
};

static const struct v4l2_subdev_ops s5k6b2yx_ops = {
	.video = &s5k6b2yx_video_ops,
	.pad = &s5k6b2yx_pad_ops,
};

static int s5k6b2yx_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	struct s5k6b2yx *sensor;
	u8 id[2];
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->client = client;
	mutex_init(&sensor->lock);
	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset), "reset GPIO\n");
	sensor->standby = devm_gpiod_get(dev, "standby", GPIOD_OUT_LOW);
	if (IS_ERR(sensor->standby))
		return dev_err_probe(dev, PTR_ERR(sensor->standby), "standby GPIO\n");
	sensor->ana_enable = devm_gpiod_get(dev, "ana-enable", GPIOD_OUT_LOW);
	if (IS_ERR(sensor->ana_enable))
		return dev_err_probe(dev, PTR_ERR(sensor->ana_enable), "analog enable GPIO\n");
	sensor->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(sensor->vddio))
		return dev_err_probe(dev, PTR_ERR(sensor->vddio), "I/O supply\n");
	sensor->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(sensor->mclk))
		return dev_err_probe(dev, PTR_ERR(sensor->mclk), "sensor clock\n");
	if (clk_get_rate(sensor->mclk) != 24000000)
		return dev_err_probe(dev, -EINVAL, "sensor clock must be 24 MHz\n");
	ret = s5k6b2yx_power_on(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "sensor power up\n");
	ret = s5k6b2yx_read(sensor, 0, id, sizeof(id));
	if (!ret && (id[0] != 0x6b || id[1] != 0x20)) {
		dev_err(dev, "unexpected chip ID %02x%02x\n", id[0], id[1]);
		ret = -ENODEV;
	}
	if (!ret)
		ret = s5k6b2yx_read(sensor, 0x0002, &sensor->revision, 1);
	s5k6b2yx_power_off(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "sensor identification\n");
	dev_dbg(dev, "S5K6B2YX detected (ID 6b20, revision %02x)\n", sensor->revision);

	v4l2_i2c_subdev_init(&sensor->sd, client, &s5k6b2yx_ops);
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		return ret;
	v4l2_ctrl_handler_init(&sensor->ctrls, 8);
	sensor->ctrls.lock = &sensor->lock;
	v4l2_ctrl_new_std(&sensor->ctrls, &s5k6b2yx_ctrl_ops,
			  V4L2_CID_EXPOSURE, 1, S5K6B2YX_FRAME_LENGTH - 4, 1,
			  S5K6B2YX_TEMP_DEFAULT_EXPOSURE);
	v4l2_ctrl_new_std(&sensor->ctrls, &s5k6b2yx_ctrl_ops,
			  V4L2_CID_ANALOGUE_GAIN, 32, 512, 1,
			  S5K6B2YX_TEMP_DEFAULT_GAIN);
	/* Fixed normal-mode timing: 2152 pixel clocks per line, 1116 lines. */
	ctrl = v4l2_ctrl_new_std(&sensor->ctrls, NULL, V4L2_CID_HBLANK,
				2152 - S5K6B2YX_WIDTH, 2152 - S5K6B2YX_WIDTH,
				1, 2152 - S5K6B2YX_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctrl = v4l2_ctrl_new_std(&sensor->ctrls, NULL, V4L2_CID_VBLANK,
				S5K6B2YX_FRAME_LENGTH - S5K6B2YX_HEIGHT,
				S5K6B2YX_FRAME_LENGTH - S5K6B2YX_HEIGHT,
				1, S5K6B2YX_FRAME_LENGTH - S5K6B2YX_HEIGHT);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std(&sensor->ctrls, NULL, V4L2_CID_PIXEL_RATE,
			  73200000, 73200000, 1, 73200000);
	ret = v4l2_fwnode_device_parse(dev, &props);
	if (ret)
		goto cleanup;
	v4l2_ctrl_new_fwnode_properties(&sensor->ctrls, NULL, &props);
	if (sensor->ctrls.error) {
		ret = sensor->ctrls.error;
		goto cleanup;
	}
	sensor->sd.ctrl_handler = &sensor->ctrls;
	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (!ret)
		return 0;
cleanup:
	v4l2_ctrl_handler_free(&sensor->ctrls);
	media_entity_cleanup(&sensor->sd.entity);
	return ret;
}

static void s5k6b2yx_remove(struct i2c_client *client)
{
	struct s5k6b2yx *sensor = to_sensor(i2c_get_clientdata(client));

	v4l2_async_unregister_subdev(&sensor->sd);
	s5k6b2yx_stream(&sensor->sd, 0);
	v4l2_ctrl_handler_free(&sensor->ctrls);
	media_entity_cleanup(&sensor->sd.entity);
	mutex_destroy(&sensor->lock);
}

static const struct of_device_id s5k6b2yx_of_match[] = {
	{ .compatible = "samsung,s5k6b2yx" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k6b2yx_of_match);

static struct i2c_driver s5k6b2yx_driver = {
	.driver = {
		.name = "s5k6b2yx",
		.of_match_table = s5k6b2yx_of_match,
	},
	.probe = s5k6b2yx_probe,
	.remove = s5k6b2yx_remove,
};
module_i2c_driver(s5k6b2yx_driver);

MODULE_DESCRIPTION("Samsung S5K6B2YX front camera");
MODULE_LICENSE("GPL");
