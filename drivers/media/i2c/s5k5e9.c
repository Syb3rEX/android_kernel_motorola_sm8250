// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K5E9 image sensor driver
 *
 * Structure based on the Samsung S5KGM1SP and S5KJN1 drivers.
 * Register settings from Motorola's stock camera module configuration
 * for the moto g 5G plus (com.qti.sensormodule.mot_nairo_s5k5e9_ofilm).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define S5K5E9_LINK_FREQ_420MHZ		(420ULL * HZ_PER_MHZ)
#define S5K5E9_MCLK_FREQ_24MHZ		(24 * HZ_PER_MHZ)
#define S5K5E9_DATA_LANES		2
/*
 * VT PLL 24 MHz / 4 * 95 = 570 MHz; the stock mode leaves the pixel clock
 * divider at its default and runs 3112 x 2032 at 30.05 fps, i.e. 570 / 3.
 */
#define S5K5E9_PIXEL_RATE		190000000

/* Register map is similar to MIPI CCS compliant camera sensors */
#define S5K5E9_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K5E9_CHIP_ID			0x559b

#define S5K5E9_REG_CTRL_MODE		CCI_REG8(0x0100)

#define S5K5E9_REG_ORIENTATION		CCI_REG8(0x0101)
#define S5K5E9_VFLIP			BIT(1)
#define S5K5E9_HFLIP			BIT(0)

#define S5K5E9_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K5E9_EXPOSURE_MIN		2
#define S5K5E9_EXPOSURE_STEP		1
#define S5K5E9_EXPOSURE_MARGIN		8

/* Analogue gain code: 0x20 is 1x, up to 16x */
#define S5K5E9_REG_AGAIN		CCI_REG16(0x0204)
#define S5K5E9_AGAIN_MIN		0x20
#define S5K5E9_AGAIN_MAX		0x200
#define S5K5E9_AGAIN_STEP		1
#define S5K5E9_AGAIN_DEFAULT		0x40

#define S5K5E9_REG_VTS			CCI_REG16(0x0340)
#define S5K5E9_VTS_MAX			0xffff

#define S5K5E9_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define S5K5E9_NATIVE_WIDTH		2592
#define S5K5E9_NATIVE_HEIGHT		1944

#define to_s5k5e9(_sd)			container_of(_sd, struct s5k5e9, sd)

static const s64 s5k5e9_link_freq_menu[] = {
	S5K5E9_LINK_FREQ_420MHZ,
};

/* List of supported formats to cover horizontal and vertical flip controls */
static const u32 s5k5e9_mbus_formats[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,	MEDIA_BUS_FMT_SGBRG10_1X10,
};

struct s5k5e9_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5k5e9_mode {
	u32 width;			/* Frame width in pixels */
	u32 height;			/* Frame height in pixels */
	u32 hts;			/* Horizontal timing size */
	u32 vts;			/* Default vertical timing size */
	u32 exposure;			/* Default exposure value */
	struct v4l2_rect crop;		/* Analogue crop in the native array */

	const struct s5k5e9_reg_list reg_list;	/* Sensor register setting */
};

static const char * const s5k5e9_test_pattern_menu[] = {
	"Disabled",
	"Solid color",
	"Color bars",
	"Fade to grey color bars",
	"PN9",
};

static const char * const s5k5e9_supply_names[] = {
	"vddio",	/* Digital I/O power */
	"vdda",		/* Analog power */
	"vddd",		/* Digital core power */
};

struct s5k5e9 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(s5k5e9_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *hflip;

	const struct s5k5e9_mode *mode;
};

static const struct cci_reg_sequence s5k5e9_init[] = {
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x0000), 0x04 },
	{ CCI_REG8(0x0000), 0x55 },
	{ CCI_REG8(0x0a02), 0x3f },
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x3b45), 0x01 },
	{ CCI_REG8(0x0b05), 0x01 },
	{ CCI_REG8(0x392f), 0x01 },
	{ CCI_REG8(0x3930), 0x00 },
	{ CCI_REG8(0x3924), 0x7f },
	{ CCI_REG8(0x3925), 0xfd },
	{ CCI_REG8(0x3c08), 0xff },
	{ CCI_REG8(0x3c09), 0xff },
	{ CCI_REG8(0x3c31), 0xff },
	{ CCI_REG8(0x3c32), 0xff },
	{ CCI_REG8(0x3290), 0x10 },
	{ CCI_REG8(0x3200), 0x01 },
	{ CCI_REG8(0x3074), 0x06 },
	{ CCI_REG8(0x3075), 0x2f },
	{ CCI_REG8(0x308a), 0x20 },
	{ CCI_REG8(0x308b), 0x08 },
	{ CCI_REG8(0x308c), 0x0b },
	{ CCI_REG8(0x3081), 0x07 },
	{ CCI_REG8(0x307b), 0x85 },
	{ CCI_REG8(0x307a), 0x0a },
	{ CCI_REG8(0x3079), 0x0a },
	{ CCI_REG8(0x306e), 0x71 },
	{ CCI_REG8(0x306f), 0x28 },
	{ CCI_REG8(0x301f), 0x20 },
	{ CCI_REG8(0x3012), 0x4e },
	{ CCI_REG8(0x306b), 0x9a },
	{ CCI_REG8(0x3091), 0x16 },
	{ CCI_REG8(0x30c4), 0x06 },
	{ CCI_REG8(0x306a), 0x79 },
	{ CCI_REG8(0x30b0), 0xff },
	{ CCI_REG8(0x306d), 0x08 },
	{ CCI_REG8(0x3084), 0x16 },
	{ CCI_REG8(0x3070), 0x0f },
	{ CCI_REG8(0x30c2), 0x05 },
	{ CCI_REG8(0x3069), 0x87 },
	{ CCI_REG8(0x3c0f), 0x00 },
	{ CCI_REG8(0x3083), 0x14 },
	{ CCI_REG8(0x3080), 0x08 },
	{ CCI_REG8(0x3c34), 0xea },
	{ CCI_REG8(0x3c35), 0x5c },
};

static const struct cci_reg_sequence s5k5e9_stream_on[] = {
	{ CCI_REG8(0x0100), 0x01 },
	{ CCI_REG8(0x0106), 0x01 },
};

static const struct cci_reg_sequence s5k5e9_2592x1944_30fps_mode[] = {
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x5f },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0x8c },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x01 },
	{ CCI_REG8(0x0820), 0x03 },
	{ CCI_REG8(0x0821), 0x48 },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x3929), 0x0f },
	{ CCI_REG8(0x3941), 0x0e },
	{ CCI_REG8(0x3942), 0x11 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x08 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x08 },
	{ CCI_REG8(0x0348), 0x0a },
	{ CCI_REG8(0x0349), 0x27 },
	{ CCI_REG8(0x034a), 0x07 },
	{ CCI_REG8(0x034b), 0x9f },
	{ CCI_REG8(0x034c), 0x0a },
	{ CCI_REG8(0x034d), 0x20 },
	{ CCI_REG8(0x034e), 0x07 },
	{ CCI_REG8(0x034f), 0x98 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x00 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x0340), 0x07 },
	{ CCI_REG8(0x0341), 0xf0 },
	{ CCI_REG8(0x0342), 0x0c },
	{ CCI_REG8(0x0343), 0x28 },
	{ CCI_REG8(0x0200), 0x0b },
	{ CCI_REG8(0x0201), 0x9c },
	{ CCI_REG8(0x0202), 0x00 },
	{ CCI_REG8(0x0203), 0x02 },
	{ CCI_REG8(0x30b8), 0x2e },
	{ CCI_REG8(0x30ba), 0x36 },
};

static const struct s5k5e9_mode s5k5e9_supported_modes[] = {
	{
		.width = 2592,
		.height = 1944,
		.hts = 3112,
		.vts = 2032,
		.exposure = 1900,
		.crop = { 0, 0, 2592, 1944 },
		.reg_list = {
			.regs = s5k5e9_2592x1944_30fps_mode,
			.num_regs = ARRAY_SIZE(s5k5e9_2592x1944_30fps_mode),
		},
	},
};

static int s5k5e9_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k5e9 *s5k5e9 = container_of(ctrl->handler, struct s5k5e9,
					     ctrl_handler);
	const struct s5k5e9_mode *mode = s5k5e9->mode;
	s64 exposure_max;
	int ret;

	/* Propagate change of current control to all related controls */
	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		/* Update max exposure while meeting expected vblanking */
		exposure_max = mode->height + ctrl->val - S5K5E9_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k5e9->exposure,
					 s5k5e9->exposure->minimum,
					 exposure_max,
					 s5k5e9->exposure->step,
					 s5k5e9->exposure->default_value);
		break;
	}

	/* V4L2 controls are applied, when sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(s5k5e9->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s5k5e9->regmap, S5K5E9_REG_AGAIN, ctrl->val,
				NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s5k5e9->regmap, S5K5E9_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s5k5e9->regmap, S5K5E9_REG_VTS,
				ctrl->val + mode->height, NULL);
		break;
	case V4L2_CID_VFLIP:
	case V4L2_CID_HFLIP:
		ret = cci_write(s5k5e9->regmap, S5K5E9_REG_ORIENTATION,
				(s5k5e9->vflip->val ? S5K5E9_VFLIP : 0) |
				(s5k5e9->hflip->val ? S5K5E9_HFLIP : 0), NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(s5k5e9->regmap, S5K5E9_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(s5k5e9->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k5e9_ctrl_ops = {
	.s_ctrl = s5k5e9_set_ctrl,
};

static int s5k5e9_init_controls(struct s5k5e9 *s5k5e9)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &s5k5e9->ctrl_handler;
	const struct s5k5e9_mode *mode = s5k5e9->mode;
	s64 hblank, vblank, exposure_max;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 11);

	s5k5e9->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, &s5k5e9_ctrl_ops,
					V4L2_CID_LINK_FREQ,
					ARRAY_SIZE(s5k5e9_link_freq_menu) - 1,
					0, s5k5e9_link_freq_menu);
	if (s5k5e9->link_freq)
		s5k5e9->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s5k5e9->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       S5K5E9_PIXEL_RATE,
					       S5K5E9_PIXEL_RATE, 1,
					       S5K5E9_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	s5k5e9->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
					   V4L2_CID_HBLANK, hblank,
					   hblank, 1, hblank);
	if (s5k5e9->hblank)
		s5k5e9->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	s5k5e9->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   S5K5E9_VTS_MAX - mode->height, 1,
					   vblank);

	v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K5E9_AGAIN_MIN, S5K5E9_AGAIN_MAX,
			  S5K5E9_AGAIN_STEP, S5K5E9_AGAIN_DEFAULT);

	exposure_max = mode->vts - S5K5E9_EXPOSURE_MARGIN;
	s5k5e9->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K5E9_EXPOSURE_MIN,
					     exposure_max,
					     S5K5E9_EXPOSURE_STEP,
					     mode->exposure);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &s5k5e9_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k5e9_test_pattern_menu) - 1,
				     0, 0, s5k5e9_test_pattern_menu);

	s5k5e9->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (s5k5e9->hflip)
		s5k5e9->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	s5k5e9->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (s5k5e9->vflip)
		s5k5e9->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	ret = v4l2_fwnode_device_parse(s5k5e9->dev, &props);
	if (ret)
		goto error_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &s5k5e9_ctrl_ops,
					      &props);
	if (ret)
		goto error_free_hdlr;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto error_free_hdlr;
	}

	s5k5e9->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

static int s5k5e9_write_init(struct s5k5e9 *s5k5e9)
{
	return cci_multi_reg_write(s5k5e9->regmap, s5k5e9_init,
				   ARRAY_SIZE(s5k5e9_init), NULL);
}

static int s5k5e9_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	const struct s5k5e9_reg_list *reg_list = &s5k5e9->mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(s5k5e9->dev);
	if (ret)
		return ret;

	ret = s5k5e9_write_init(s5k5e9);
	cci_multi_reg_write(s5k5e9->regmap, reg_list->regs,
			    reg_list->num_regs, &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(s5k5e9->sd.ctrl_handler);

	cci_multi_reg_write(s5k5e9->regmap, s5k5e9_stream_on,
			    ARRAY_SIZE(s5k5e9_stream_on), &ret);
	if (ret)
		goto error;

	return 0;

error:
	dev_err(s5k5e9->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(s5k5e9->dev);

	return ret;
}

static int s5k5e9_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	int ret;

	ret = cci_write(s5k5e9->regmap, S5K5E9_REG_CTRL_MODE, 0x0, NULL);
	if (ret)
		dev_err(s5k5e9->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(s5k5e9->dev);

	return ret;
}

static u32 s5k5e9_get_format_code(struct s5k5e9 *s5k5e9)
{
	unsigned int i;

	i = (s5k5e9->vflip->val ? 2 : 0) | (s5k5e9->hflip->val ? 1 : 0);

	return s5k5e9_mbus_formats[i];
}

static void s5k5e9_update_pad_format(struct s5k5e9 *s5k5e9,
				     const struct s5k5e9_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = s5k5e9_get_format_code(s5k5e9);
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k5e9_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	s64 hblank, vblank, exposure_max;
	const struct s5k5e9_mode *mode;

	mode = v4l2_find_nearest_size(s5k5e9_supported_modes,
				      ARRAY_SIZE(s5k5e9_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	s5k5e9_update_pad_format(s5k5e9, mode, &fmt->format);

	/* Format code could be updated with respect to flip controls */
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || s5k5e9->mode == mode)
		goto set_format;

	/* Update limits and set FPS and exposure to default values */
	hblank = mode->hts - mode->width;
	__v4l2_ctrl_modify_range(s5k5e9->hblank, hblank, hblank, 1, hblank);

	vblank = mode->vts - mode->height;
	__v4l2_ctrl_modify_range(s5k5e9->vblank, vblank,
				 S5K5E9_VTS_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(s5k5e9->vblank, vblank);

	exposure_max = mode->vts - S5K5E9_EXPOSURE_MARGIN;
	__v4l2_ctrl_modify_range(s5k5e9->exposure, S5K5E9_EXPOSURE_MIN,
				 exposure_max, S5K5E9_EXPOSURE_STEP,
				 mode->exposure);
	__v4l2_ctrl_s_ctrl(s5k5e9->exposure, mode->exposure);

	if (s5k5e9->sd.ctrl_handler->error)
		return s5k5e9->sd.ctrl_handler->error;

	s5k5e9->mode = mode;

set_format:
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int s5k5e9_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);

	/* Media bus code index is constant, but code formats are not */
	if (code->index > 0)
		return -EINVAL;

	code->code = s5k5e9_get_format_code(s5k5e9);

	return 0;
}

static int s5k5e9_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);

	if (fse->index >= ARRAY_SIZE(s5k5e9_supported_modes))
		return -EINVAL;

	if (fse->code != s5k5e9_get_format_code(s5k5e9))
		return -EINVAL;

	fse->min_width = s5k5e9_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5k5e9_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int s5k5e9_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = s5k5e9->mode->crop;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5K5E9_NATIVE_WIDTH;
		sel->r.height = S5K5E9_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k5e9_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			/* Media bus code depends on current flip controls */
			.width = s5k5e9->mode->width,
			.height = s5k5e9->mode->height,
		},
	};

	s5k5e9_set_pad_format(sd, NULL, state, &fmt);

	return 0;
}

static const struct v4l2_subdev_video_ops s5k5e9_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k5e9_pad_ops = {
	.set_fmt = s5k5e9_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = s5k5e9_get_selection,
	.enum_mbus_code = s5k5e9_enum_mbus_code,
	.enum_frame_size = s5k5e9_enum_frame_size,
	.enable_streams = s5k5e9_enable_streams,
	.disable_streams = s5k5e9_disable_streams,
};

static const struct v4l2_subdev_ops s5k5e9_subdev_ops = {
	.video = &s5k5e9_video_ops,
	.pad = &s5k5e9_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k5e9_internal_ops = {
	.init_state = s5k5e9_init_state,
};

static const struct media_entity_operations s5k5e9_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5k5e9_identify_sensor(struct s5k5e9 *s5k5e9)
{
	u64 val;
	int ret;

	ret = cci_read(s5k5e9->regmap, S5K5E9_REG_CHIP_ID, &val, NULL);
	if (ret) {
		dev_err(s5k5e9->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	if (val != S5K5E9_CHIP_ID) {
		dev_err(s5k5e9->dev, "chip id mismatch: %x!=%llx\n",
			S5K5E9_CHIP_ID, val);
		return -ENODEV;
	}

	return 0;
}

static int s5k5e9_check_hwcfg(struct s5k5e9 *s5k5e9)
{
	struct fwnode_handle *fwnode = dev_fwnode(s5k5e9->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus = {
			.mipi_csi2 = {
				.num_data_lanes = S5K5E9_DATA_LANES,
			},
		},
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long freq_bitmap;
	int ret;

	if (!fwnode)
		return -ENODEV;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K5E9_DATA_LANES) {
		dev_err(s5k5e9->dev, "Invalid number of data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5k5e9->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k5e9_link_freq_menu,
				       ARRAY_SIZE(s5k5e9_link_freq_menu),
				       &freq_bitmap);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int s5k5e9_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	int i, ret;

	/* Downstream order: I/O, analog, then core */
	for (i = 0; i < ARRAY_SIZE(s5k5e9->supplies); i++) {
		ret = regulator_enable(s5k5e9->supplies[i].consumer);
		if (ret)
			goto disable_supplies;
		usleep_range(USEC_PER_MSEC, 2 * USEC_PER_MSEC);
	}

	ret = clk_prepare_enable(s5k5e9->mclk);
	if (ret)
		goto disable_supplies;

	usleep_range(USEC_PER_MSEC, 2 * USEC_PER_MSEC);

	gpiod_set_value_cansleep(s5k5e9->reset_gpio, 0);
	usleep_range(10 * USEC_PER_MSEC, 15 * USEC_PER_MSEC);

	return 0;

disable_supplies:
	while (--i >= 0)
		regulator_disable(s5k5e9->supplies[i].consumer);

	return ret;
}

static int s5k5e9_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	int i;

	gpiod_set_value_cansleep(s5k5e9->reset_gpio, 1);

	clk_disable_unprepare(s5k5e9->mclk);

	for (i = ARRAY_SIZE(s5k5e9->supplies) - 1; i >= 0; i--)
		regulator_disable(s5k5e9->supplies[i].consumer);

	return 0;
}

static int s5k5e9_probe(struct i2c_client *client)
{
	struct s5k5e9 *s5k5e9;
	unsigned long freq;
	unsigned int i;
	int ret;

	s5k5e9 = devm_kzalloc(&client->dev, sizeof(*s5k5e9), GFP_KERNEL);
	if (!s5k5e9)
		return -ENOMEM;

	s5k5e9->dev = &client->dev;
	v4l2_i2c_subdev_init(&s5k5e9->sd, client, &s5k5e9_subdev_ops);

	s5k5e9->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k5e9->regmap))
		return dev_err_probe(s5k5e9->dev, PTR_ERR(s5k5e9->regmap),
				     "failed to init CCI\n");

	s5k5e9->mclk = devm_v4l2_sensor_clk_get(s5k5e9->dev, NULL);
	if (IS_ERR(s5k5e9->mclk))
		return dev_err_probe(s5k5e9->dev, PTR_ERR(s5k5e9->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(s5k5e9->mclk);
	if (freq != S5K5E9_MCLK_FREQ_24MHZ)
		return dev_err_probe(s5k5e9->dev, -EINVAL,
				     "MCLK clock frequency %lu is not supported\n",
				     freq);

	ret = s5k5e9_check_hwcfg(s5k5e9);
	if (ret)
		return dev_err_probe(s5k5e9->dev, ret,
				     "failed to check HW configuration\n");

	s5k5e9->reset_gpio = devm_gpiod_get_optional(s5k5e9->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(s5k5e9->reset_gpio))
		return dev_err_probe(s5k5e9->dev, PTR_ERR(s5k5e9->reset_gpio),
				     "cannot get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(s5k5e9->supplies); i++)
		s5k5e9->supplies[i].supply = s5k5e9_supply_names[i];

	ret = devm_regulator_bulk_get(s5k5e9->dev,
				      ARRAY_SIZE(s5k5e9->supplies),
				      s5k5e9->supplies);
	if (ret)
		return dev_err_probe(s5k5e9->dev, ret,
				     "failed to get regulators\n");

	/* The sensor must be powered on to read the CHIP_ID register */
	ret = s5k5e9_power_on(s5k5e9->dev);
	if (ret)
		return ret;

	ret = s5k5e9_identify_sensor(s5k5e9);
	if (ret) {
		dev_err_probe(s5k5e9->dev, ret, "failed to find sensor\n");
		goto power_off;
	}

	s5k5e9->mode = &s5k5e9_supported_modes[0];
	ret = s5k5e9_init_controls(s5k5e9);
	if (ret) {
		dev_err_probe(s5k5e9->dev, ret, "failed to init controls\n");
		goto power_off;
	}

	s5k5e9->sd.state_lock = s5k5e9->ctrl_handler.lock;
	s5k5e9->sd.internal_ops = &s5k5e9_internal_ops;
	s5k5e9->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k5e9->sd.entity.ops = &s5k5e9_subdev_entity_ops;
	s5k5e9->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k5e9->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k5e9->sd.entity, 1, &s5k5e9->pad);
	if (ret) {
		dev_err_probe(s5k5e9->dev, ret,
			      "failed to init media entity pads\n");
		goto v4l2_ctrl_handler_free;
	}

	ret = v4l2_subdev_init_finalize(&s5k5e9->sd);
	if (ret < 0) {
		dev_err_probe(s5k5e9->dev, ret,
			      "failed to init media entity pads\n");
		goto media_entity_cleanup;
	}

	pm_runtime_set_active(s5k5e9->dev);
	pm_runtime_enable(s5k5e9->dev);

	ret = v4l2_async_register_subdev_sensor(&s5k5e9->sd);
	if (ret < 0) {
		dev_err_probe(s5k5e9->dev, ret,
			      "failed to register V4L2 subdev\n");
		goto subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(s5k5e9->dev, 1000);
	pm_runtime_use_autosuspend(s5k5e9->dev);
	pm_runtime_idle(s5k5e9->dev);

	return 0;

subdev_cleanup:
	v4l2_subdev_cleanup(&s5k5e9->sd);
	pm_runtime_disable(s5k5e9->dev);
	pm_runtime_set_suspended(s5k5e9->dev);

media_entity_cleanup:
	media_entity_cleanup(&s5k5e9->sd.entity);

v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(s5k5e9->sd.ctrl_handler);

power_off:
	s5k5e9_power_off(s5k5e9->dev);

	return ret;
}

static void s5k5e9_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(s5k5e9->dev);

	if (!pm_runtime_status_suspended(s5k5e9->dev)) {
		s5k5e9_power_off(s5k5e9->dev);
		pm_runtime_set_suspended(s5k5e9->dev);
	}
}

static const struct dev_pm_ops s5k5e9_pm_ops = {
	SET_RUNTIME_PM_OPS(s5k5e9_power_off, s5k5e9_power_on, NULL)
};

static const struct of_device_id s5k5e9_of_match[] = {
	{ .compatible = "samsung,s5k5e9" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k5e9_of_match);

static struct i2c_driver s5k5e9_i2c_driver = {
	.driver = {
		.name = "s5k5e9",
		.pm = &s5k5e9_pm_ops,
		.of_match_table = s5k5e9_of_match,
	},
	.probe = s5k5e9_probe,
	.remove = s5k5e9_remove,
};

module_i2c_driver(s5k5e9_i2c_driver);

MODULE_DESCRIPTION("Samsung S5K5E9 image sensor driver");
MODULE_LICENSE("GPL");
