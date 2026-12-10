// SPDX-License-Identifier: GPL-2.0
/*
 * OmniVision OV02B1B monochrome image sensor driver
 *
 * Structure based on the Samsung S5KGM1SP and S5KJN1 drivers.
 * Register settings from Motorola's stock camera module configuration
 * for the moto g 5G plus (com.qti.sensormodule.mot_nairo_ov02b1b_ofilm).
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

#define OV02B1B_LINK_FREQ_336MHZ	(336ULL * HZ_PER_MHZ)
#define OV02B1B_MCLK_FREQ_24MHZ		(24 * HZ_PER_MHZ)
#define OV02B1B_DATA_LANES		1
/* 672 Mbps on one lane, 10 bits per pixel */
#define OV02B1B_PIXEL_RATE		(67200 * HZ_PER_KHZ)

/*
 * 8-bit register addresses, banked through the page register. Writes to
 * the timing registers on page 1 take effect after a frame sync trigger.
 */
#define OV02B1B_REG_PAGE		CCI_REG8(0xfd)
#define OV02B1B_REG_SOFT_RESET		CCI_REG8(0xfc)
#define OV02B1B_REG_TRIGGER		CCI_REG8(0xfe)
#define OV02B1B_TRIGGER_FRAME_SYNC	0x02

/* Page 0 */
#define OV02B1B_REG_CHIP_ID		CCI_REG8(0x03)
#define OV02B1B_CHIP_ID			0x2b

/* Page 1 */
#define OV02B1B_REG_EXPOSURE_H		CCI_REG8(0x0e)
#define OV02B1B_REG_EXPOSURE_L		CCI_REG8(0x0f)
#define OV02B1B_EXPOSURE_MIN		4
#define OV02B1B_EXPOSURE_STEP		1
#define OV02B1B_EXPOSURE_MARGIN		8

#define OV02B1B_REG_STREAM_CTRL		CCI_REG8(0x10)

/* Frame length is programmed as an offset to the minimum frame length */
#define OV02B1B_REG_VTS_H		CCI_REG8(0x14)
#define OV02B1B_REG_VTS_L		CCI_REG8(0x15)
#define OV02B1B_VTS_BASE		1220
#define OV02B1B_VTS_OFFSET_MIN		28
#define OV02B1B_VTS_OFFSET_MAX		0x7fff

/* Analogue gain code: 0x10 is 1x, up to 15.5x */
#define OV02B1B_REG_AGAIN_H		CCI_REG8(0x21)
#define OV02B1B_REG_AGAIN_L		CCI_REG8(0x22)
#define OV02B1B_AGAIN_MIN		0x10
#define OV02B1B_AGAIN_MAX		0xf8
#define OV02B1B_AGAIN_STEP		1
#define OV02B1B_AGAIN_DEFAULT		0x10

/* Page 3 */
#define OV02B1B_REG_MIPI_CTRL		CCI_REG8(0xc2)
#define OV02B1B_REG_MIPI_EN		CCI_REG8(0xfb)

#define OV02B1B_NATIVE_WIDTH		1600
#define OV02B1B_NATIVE_HEIGHT		1200

#define to_ov02b1b(_sd)			container_of(_sd, struct ov02b1b, sd)

static const s64 ov02b1b_link_freq_menu[] = {
	OV02B1B_LINK_FREQ_336MHZ,
};

struct ov02b1b_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct ov02b1b_mode {
	u32 width;			/* Frame width in pixels */
	u32 height;			/* Frame height in pixels */
	u32 hts;			/* Horizontal timing size */
	u32 vts;			/* Default vertical timing size */
	u32 exposure;			/* Default exposure value */
	struct v4l2_rect crop;		/* Analogue crop in the native array */

	const struct ov02b1b_reg_list reg_list;	/* Sensor register setting */
};

static const char * const ov02b1b_supply_names[] = {
	"vddio",	/* Digital I/O power */
	"vdda",		/* Analog power */
};

struct ov02b1b {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ov02b1b_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct ov02b1b_mode *mode;
};

static const struct cci_reg_sequence ov02b1b_init[] = {
	{ CCI_REG8(0xfd), 0x00 },
	{ CCI_REG8(0x24), 0x02 },
	{ CCI_REG8(0x25), 0x06 },
	{ CCI_REG8(0x29), 0x03 },
	{ CCI_REG8(0x2a), 0x35 },
	{ CCI_REG8(0x1e), 0x17 },
	{ CCI_REG8(0x33), 0x07 },
	{ CCI_REG8(0x35), 0x07 },
	{ CCI_REG8(0x4a), 0x0c },
	{ CCI_REG8(0x3a), 0x05 },
	{ CCI_REG8(0x3b), 0x02 },
	{ CCI_REG8(0x3e), 0x00 },
	{ CCI_REG8(0x46), 0x01 },
	{ CCI_REG8(0x6d), 0x03 },
	{ CCI_REG8(0xfd), 0x01 },
	{ CCI_REG8(0x0e), 0x02 },
	{ CCI_REG8(0x0f), 0x1a },
	{ CCI_REG8(0x18), 0x00 },
	{ CCI_REG8(0x22), 0xff },
	{ CCI_REG8(0x23), 0x02 },
	{ CCI_REG8(0x15), 0x1c },
	{ CCI_REG8(0x17), 0x2c },
	{ CCI_REG8(0x19), 0x20 },
	{ CCI_REG8(0x1b), 0x06 },
	{ CCI_REG8(0x1c), 0x04 },
	{ CCI_REG8(0x20), 0x03 },
	{ CCI_REG8(0x30), 0x01 },
	{ CCI_REG8(0x33), 0x01 },
	{ CCI_REG8(0x31), 0x0a },
	{ CCI_REG8(0x32), 0x09 },
	{ CCI_REG8(0x38), 0x01 },
	{ CCI_REG8(0x39), 0x01 },
	{ CCI_REG8(0x3a), 0x01 },
	{ CCI_REG8(0x3b), 0x01 },
	{ CCI_REG8(0x4f), 0x04 },
	{ CCI_REG8(0x4e), 0x05 },
	{ CCI_REG8(0x50), 0x01 },
	{ CCI_REG8(0x35), 0x0c },
	{ CCI_REG8(0x45), 0x2a },
	{ CCI_REG8(0x46), 0x2a },
	{ CCI_REG8(0x47), 0x2a },
	{ CCI_REG8(0x48), 0x2a },
	{ CCI_REG8(0x4a), 0x2c },
	{ CCI_REG8(0x4b), 0x2c },
	{ CCI_REG8(0x4c), 0x2c },
	{ CCI_REG8(0x4d), 0x2c },
	{ CCI_REG8(0x56), 0x3a },
	{ CCI_REG8(0x57), 0x0a },
	{ CCI_REG8(0x58), 0x24 },
	{ CCI_REG8(0x59), 0x20 },
	{ CCI_REG8(0x5a), 0x0a },
	{ CCI_REG8(0x5b), 0xff },
	{ CCI_REG8(0x37), 0x0a },
	{ CCI_REG8(0x42), 0x0e },
	{ CCI_REG8(0x68), 0x90 },
	{ CCI_REG8(0x69), 0xcd },
	{ CCI_REG8(0x6a), 0x8f },
	{ CCI_REG8(0x7c), 0x0a },
	{ CCI_REG8(0x7d), 0x0a },
	{ CCI_REG8(0x7e), 0x0a },
	{ CCI_REG8(0x7f), 0x08 },
	{ CCI_REG8(0x83), 0x14 },
	{ CCI_REG8(0x84), 0x14 },
	{ CCI_REG8(0x86), 0x14 },
	{ CCI_REG8(0x87), 0x07 },
	{ CCI_REG8(0x88), 0x0f },
	{ CCI_REG8(0x94), 0x02 },
	{ CCI_REG8(0x98), 0xd1 },
	{ CCI_REG8(0xfe), 0x02 },
	{ CCI_REG8(0xfd), 0x03 },
	{ CCI_REG8(0x97), 0x6c },
	{ CCI_REG8(0x98), 0x60 },
	{ CCI_REG8(0x99), 0x60 },
	{ CCI_REG8(0x9a), 0x6c },
	{ CCI_REG8(0xa1), 0x40 },
	{ CCI_REG8(0xaf), 0x04 },
	{ CCI_REG8(0xb1), 0x40 },
	{ CCI_REG8(0xae), 0x0d },
	{ CCI_REG8(0x88), 0x5b },
	{ CCI_REG8(0x89), 0x7c },
	{ CCI_REG8(0xb4), 0x05 },
	{ CCI_REG8(0x8c), 0x40 },
	{ CCI_REG8(0x8e), 0x40 },
	{ CCI_REG8(0x90), 0x40 },
	{ CCI_REG8(0x92), 0x40 },
	{ CCI_REG8(0x9b), 0x46 },
	{ CCI_REG8(0xac), 0x40 },
	{ CCI_REG8(0xfd), 0x00 },
	{ CCI_REG8(0x5a), 0x15 },
	{ CCI_REG8(0x74), 0x01 },
};

static const struct cci_reg_sequence ov02b1b_1600x1200_mode[] = {
	{ CCI_REG8(0xfd), 0x00 },
	{ CCI_REG8(0x50), 0x40 },
	{ CCI_REG8(0x52), 0xb0 },
	{ CCI_REG8(0xfd), 0x01 },
	{ CCI_REG8(0x03), 0x70 },
	{ CCI_REG8(0x05), 0x10 },
	{ CCI_REG8(0x07), 0x20 },
	{ CCI_REG8(0x09), 0xb0 },
};

static const struct cci_reg_sequence ov02b1b_stream_on[] = {
	{ OV02B1B_REG_PAGE, 0x01 },
	{ OV02B1B_REG_STREAM_CTRL, 0x01 },
	{ OV02B1B_REG_PAGE, 0x03 },
	{ OV02B1B_REG_MIPI_CTRL, 0x01 },
	{ OV02B1B_REG_MIPI_EN, 0x01 },
};

static const struct cci_reg_sequence ov02b1b_stream_off[] = {
	{ OV02B1B_REG_PAGE, 0x01 },
	{ OV02B1B_REG_STREAM_CTRL, 0x01 },
	{ OV02B1B_REG_PAGE, 0x03 },
	{ OV02B1B_REG_MIPI_CTRL, 0x00 },
	{ OV02B1B_REG_MIPI_EN, 0x00 },
};

static const struct ov02b1b_mode ov02b1b_supported_modes[] = {
	{
		/* 448 sensor clocks per line at a quarter of the pixel rate */
		.width = 1600,
		.height = 1200,
		.hts = 1792,
		.vts = 1248,
		.exposure = 538,
		.crop = { 0, 0, 1600, 1200 },
		.reg_list = {
			.regs = ov02b1b_1600x1200_mode,
			.num_regs = ARRAY_SIZE(ov02b1b_1600x1200_mode),
		},
	},
};

/* Write a pair of page 1 registers and latch them at the next frame */
static int ov02b1b_write_p1(struct ov02b1b *ov02b1b, u32 reg_h, u32 reg_l,
			    u32 val_h, u32 val_l)
{
	int ret = 0;

	cci_write(ov02b1b->regmap, OV02B1B_REG_PAGE, 0x01, &ret);
	cci_write(ov02b1b->regmap, reg_h, val_h, &ret);
	cci_write(ov02b1b->regmap, reg_l, val_l, &ret);
	cci_write(ov02b1b->regmap, OV02B1B_REG_TRIGGER,
		  OV02B1B_TRIGGER_FRAME_SYNC, &ret);

	return ret;
}

static int ov02b1b_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov02b1b *ov02b1b = container_of(ctrl->handler, struct ov02b1b,
					       ctrl_handler);
	const struct ov02b1b_mode *mode = ov02b1b->mode;
	s64 exposure_max;
	u32 vts_offset;
	int ret;

	/* Propagate change of current control to all related controls */
	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		/* Update max exposure while meeting expected vblanking */
		exposure_max = mode->height + ctrl->val -
			       OV02B1B_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(ov02b1b->exposure,
					 ov02b1b->exposure->minimum,
					 exposure_max,
					 ov02b1b->exposure->step,
					 ov02b1b->exposure->default_value);
		break;
	}

	/* V4L2 controls are applied, when sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(ov02b1b->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = ov02b1b_write_p1(ov02b1b, OV02B1B_REG_AGAIN_H,
				       OV02B1B_REG_AGAIN_L,
				       (ctrl->val >> 8) & 0x01,
				       ctrl->val & 0xff);
		break;
	case V4L2_CID_EXPOSURE:
		ret = ov02b1b_write_p1(ov02b1b, OV02B1B_REG_EXPOSURE_H,
				       OV02B1B_REG_EXPOSURE_L,
				       (ctrl->val >> 8) & 0xff,
				       ctrl->val & 0xff);
		break;
	case V4L2_CID_VBLANK:
		vts_offset = mode->height + ctrl->val - OV02B1B_VTS_BASE;
		ret = ov02b1b_write_p1(ov02b1b, OV02B1B_REG_VTS_H,
				       OV02B1B_REG_VTS_L,
				       (vts_offset >> 8) & 0x7f,
				       vts_offset & 0xff);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(ov02b1b->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ov02b1b_ctrl_ops = {
	.s_ctrl = ov02b1b_set_ctrl,
};

static int ov02b1b_init_controls(struct ov02b1b *ov02b1b)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &ov02b1b->ctrl_handler;
	const struct ov02b1b_mode *mode = ov02b1b->mode;
	s64 hblank, vblank, vblank_min, vblank_max, exposure_max;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 8);

	ov02b1b->link_freq =
		v4l2_ctrl_new_int_menu(ctrl_hdlr, &ov02b1b_ctrl_ops,
				       V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(ov02b1b_link_freq_menu) - 1,
				       0, ov02b1b_link_freq_menu);
	if (ov02b1b->link_freq)
		ov02b1b->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov02b1b->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &ov02b1b_ctrl_ops,
						V4L2_CID_PIXEL_RATE,
						OV02B1B_PIXEL_RATE,
						OV02B1B_PIXEL_RATE, 1,
						OV02B1B_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	ov02b1b->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &ov02b1b_ctrl_ops,
					    V4L2_CID_HBLANK, hblank,
					    hblank, 1, hblank);
	if (ov02b1b->hblank)
		ov02b1b->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	vblank_min = OV02B1B_VTS_BASE + OV02B1B_VTS_OFFSET_MIN - mode->height;
	vblank_max = OV02B1B_VTS_BASE + OV02B1B_VTS_OFFSET_MAX - mode->height;
	ov02b1b->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &ov02b1b_ctrl_ops,
					    V4L2_CID_VBLANK, vblank_min,
					    vblank_max, 1, vblank);

	v4l2_ctrl_new_std(ctrl_hdlr, &ov02b1b_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OV02B1B_AGAIN_MIN, OV02B1B_AGAIN_MAX,
			  OV02B1B_AGAIN_STEP, OV02B1B_AGAIN_DEFAULT);

	exposure_max = mode->vts - OV02B1B_EXPOSURE_MARGIN;
	ov02b1b->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &ov02b1b_ctrl_ops,
					      V4L2_CID_EXPOSURE,
					      OV02B1B_EXPOSURE_MIN,
					      exposure_max,
					      OV02B1B_EXPOSURE_STEP,
					      mode->exposure);

	ret = v4l2_fwnode_device_parse(ov02b1b->dev, &props);
	if (ret)
		goto error_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &ov02b1b_ctrl_ops,
					      &props);
	if (ret)
		goto error_free_hdlr;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto error_free_hdlr;
	}

	ov02b1b->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

static int ov02b1b_write_init(struct ov02b1b *ov02b1b)
{
	int ret;

	ret = cci_write(ov02b1b->regmap, OV02B1B_REG_SOFT_RESET, 0x01, NULL);
	if (ret)
		return ret;

	usleep_range(5 * USEC_PER_MSEC, 6 * USEC_PER_MSEC);

	return cci_multi_reg_write(ov02b1b->regmap, ov02b1b_init,
				   ARRAY_SIZE(ov02b1b_init), NULL);
}

static int ov02b1b_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct ov02b1b *ov02b1b = to_ov02b1b(sd);
	const struct ov02b1b_reg_list *reg_list = &ov02b1b->mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(ov02b1b->dev);
	if (ret)
		return ret;

	ret = ov02b1b_write_init(ov02b1b);
	cci_multi_reg_write(ov02b1b->regmap, reg_list->regs,
			    reg_list->num_regs, &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(ov02b1b->sd.ctrl_handler);

	cci_multi_reg_write(ov02b1b->regmap, ov02b1b_stream_on,
			    ARRAY_SIZE(ov02b1b_stream_on), &ret);
	if (ret)
		goto error;

	return 0;

error:
	dev_err(ov02b1b->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(ov02b1b->dev);

	return ret;
}

static int ov02b1b_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct ov02b1b *ov02b1b = to_ov02b1b(sd);
	int ret;

	ret = cci_multi_reg_write(ov02b1b->regmap, ov02b1b_stream_off,
				  ARRAY_SIZE(ov02b1b_stream_off), NULL);
	if (ret)
		dev_err(ov02b1b->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(ov02b1b->dev);

	return ret;
}

static void ov02b1b_update_pad_format(const struct ov02b1b_mode *mode,
				      struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = MEDIA_BUS_FMT_Y10_1X10;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ov02b1b_set_pad_format(struct v4l2_subdev *sd,
				  const struct v4l2_subdev_client_info *ci,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_format *fmt)
{
	struct ov02b1b *ov02b1b = to_ov02b1b(sd);
	s64 hblank, vblank, exposure_max;
	const struct ov02b1b_mode *mode;

	mode = v4l2_find_nearest_size(ov02b1b_supported_modes,
				      ARRAY_SIZE(ov02b1b_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	ov02b1b_update_pad_format(mode, &fmt->format);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || ov02b1b->mode == mode)
		goto set_format;

	/* Update limits and set FPS and exposure to default values */
	hblank = mode->hts - mode->width;
	__v4l2_ctrl_modify_range(ov02b1b->hblank, hblank, hblank, 1, hblank);

	vblank = mode->vts - mode->height;
	__v4l2_ctrl_modify_range(ov02b1b->vblank,
				 OV02B1B_VTS_BASE + OV02B1B_VTS_OFFSET_MIN -
				 mode->height,
				 OV02B1B_VTS_BASE + OV02B1B_VTS_OFFSET_MAX -
				 mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(ov02b1b->vblank, vblank);

	exposure_max = mode->vts - OV02B1B_EXPOSURE_MARGIN;
	__v4l2_ctrl_modify_range(ov02b1b->exposure, OV02B1B_EXPOSURE_MIN,
				 exposure_max, OV02B1B_EXPOSURE_STEP,
				 mode->exposure);
	__v4l2_ctrl_s_ctrl(ov02b1b->exposure, mode->exposure);

	if (ov02b1b->sd.ctrl_handler->error)
		return ov02b1b->sd.ctrl_handler->error;

	ov02b1b->mode = mode;

set_format:
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int ov02b1b_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_Y10_1X10;

	return 0;
}

static int ov02b1b_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(ov02b1b_supported_modes))
		return -EINVAL;

	if (fse->code != MEDIA_BUS_FMT_Y10_1X10)
		return -EINVAL;

	fse->min_width = ov02b1b_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = ov02b1b_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int ov02b1b_get_selection(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_selection *sel)
{
	struct ov02b1b *ov02b1b = to_ov02b1b(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = ov02b1b->mode->crop;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = OV02B1B_NATIVE_WIDTH;
		sel->r.height = OV02B1B_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int ov02b1b_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct ov02b1b *ov02b1b = to_ov02b1b(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.code = MEDIA_BUS_FMT_Y10_1X10,
			.width = ov02b1b->mode->width,
			.height = ov02b1b->mode->height,
		},
	};

	ov02b1b_set_pad_format(sd, NULL, state, &fmt);

	return 0;
}

static const struct v4l2_subdev_video_ops ov02b1b_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov02b1b_pad_ops = {
	.set_fmt = ov02b1b_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = ov02b1b_get_selection,
	.enum_mbus_code = ov02b1b_enum_mbus_code,
	.enum_frame_size = ov02b1b_enum_frame_size,
	.enable_streams = ov02b1b_enable_streams,
	.disable_streams = ov02b1b_disable_streams,
};

static const struct v4l2_subdev_ops ov02b1b_subdev_ops = {
	.video = &ov02b1b_video_ops,
	.pad = &ov02b1b_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov02b1b_internal_ops = {
	.init_state = ov02b1b_init_state,
};

static const struct media_entity_operations ov02b1b_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int ov02b1b_identify_sensor(struct ov02b1b *ov02b1b)
{
	u64 val;
	int ret = 0;

	cci_write(ov02b1b->regmap, OV02B1B_REG_PAGE, 0x00, &ret);
	cci_read(ov02b1b->regmap, OV02B1B_REG_CHIP_ID, &val, &ret);
	if (ret) {
		dev_err(ov02b1b->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	if (val != OV02B1B_CHIP_ID) {
		dev_err(ov02b1b->dev, "chip id mismatch: %x!=%llx\n",
			OV02B1B_CHIP_ID, val);
		return -ENODEV;
	}

	return 0;
}

static int ov02b1b_check_hwcfg(struct ov02b1b *ov02b1b)
{
	struct fwnode_handle *fwnode = dev_fwnode(ov02b1b->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus = {
			.mipi_csi2 = {
				.num_data_lanes = OV02B1B_DATA_LANES,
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

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != OV02B1B_DATA_LANES) {
		dev_err(ov02b1b->dev, "Invalid number of data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(ov02b1b->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       ov02b1b_link_freq_menu,
				       ARRAY_SIZE(ov02b1b_link_freq_menu),
				       &freq_bitmap);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int ov02b1b_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov02b1b *ov02b1b = to_ov02b1b(sd);
	int i, ret;

	/* Downstream order: I/O, then analog */
	for (i = 0; i < ARRAY_SIZE(ov02b1b->supplies); i++) {
		ret = regulator_enable(ov02b1b->supplies[i].consumer);
		if (ret)
			goto disable_supplies;
		usleep_range(USEC_PER_MSEC, 2 * USEC_PER_MSEC);
	}

	ret = clk_prepare_enable(ov02b1b->mclk);
	if (ret)
		goto disable_supplies;

	usleep_range(USEC_PER_MSEC, 2 * USEC_PER_MSEC);

	gpiod_set_value_cansleep(ov02b1b->reset_gpio, 0);
	usleep_range(5 * USEC_PER_MSEC, 6 * USEC_PER_MSEC);

	return 0;

disable_supplies:
	while (--i >= 0)
		regulator_disable(ov02b1b->supplies[i].consumer);

	return ret;
}

static int ov02b1b_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov02b1b *ov02b1b = to_ov02b1b(sd);
	int i;

	gpiod_set_value_cansleep(ov02b1b->reset_gpio, 1);

	clk_disable_unprepare(ov02b1b->mclk);

	for (i = ARRAY_SIZE(ov02b1b->supplies) - 1; i >= 0; i--)
		regulator_disable(ov02b1b->supplies[i].consumer);

	return 0;
}

static int ov02b1b_probe(struct i2c_client *client)
{
	struct ov02b1b *ov02b1b;
	unsigned long freq;
	unsigned int i;
	int ret;

	ov02b1b = devm_kzalloc(&client->dev, sizeof(*ov02b1b), GFP_KERNEL);
	if (!ov02b1b)
		return -ENOMEM;

	ov02b1b->dev = &client->dev;
	v4l2_i2c_subdev_init(&ov02b1b->sd, client, &ov02b1b_subdev_ops);

	ov02b1b->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(ov02b1b->regmap))
		return dev_err_probe(ov02b1b->dev, PTR_ERR(ov02b1b->regmap),
				     "failed to init CCI\n");

	ov02b1b->mclk = devm_v4l2_sensor_clk_get(ov02b1b->dev, NULL);
	if (IS_ERR(ov02b1b->mclk))
		return dev_err_probe(ov02b1b->dev, PTR_ERR(ov02b1b->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(ov02b1b->mclk);
	if (freq != OV02B1B_MCLK_FREQ_24MHZ)
		return dev_err_probe(ov02b1b->dev, -EINVAL,
				     "MCLK clock frequency %lu is not supported\n",
				     freq);

	ret = ov02b1b_check_hwcfg(ov02b1b);
	if (ret)
		return dev_err_probe(ov02b1b->dev, ret,
				     "failed to check HW configuration\n");

	ov02b1b->reset_gpio = devm_gpiod_get_optional(ov02b1b->dev, "reset",
						      GPIOD_OUT_HIGH);
	if (IS_ERR(ov02b1b->reset_gpio))
		return dev_err_probe(ov02b1b->dev, PTR_ERR(ov02b1b->reset_gpio),
				     "cannot get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(ov02b1b->supplies); i++)
		ov02b1b->supplies[i].supply = ov02b1b_supply_names[i];

	ret = devm_regulator_bulk_get(ov02b1b->dev,
				      ARRAY_SIZE(ov02b1b->supplies),
				      ov02b1b->supplies);
	if (ret)
		return dev_err_probe(ov02b1b->dev, ret,
				     "failed to get regulators\n");

	/* The sensor must be powered on to read the CHIP_ID register */
	ret = ov02b1b_power_on(ov02b1b->dev);
	if (ret)
		return ret;

	ret = ov02b1b_identify_sensor(ov02b1b);
	if (ret) {
		dev_err_probe(ov02b1b->dev, ret, "failed to find sensor\n");
		goto power_off;
	}

	ov02b1b->mode = &ov02b1b_supported_modes[0];
	ret = ov02b1b_init_controls(ov02b1b);
	if (ret) {
		dev_err_probe(ov02b1b->dev, ret, "failed to init controls\n");
		goto power_off;
	}

	ov02b1b->sd.state_lock = ov02b1b->ctrl_handler.lock;
	ov02b1b->sd.internal_ops = &ov02b1b_internal_ops;
	ov02b1b->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ov02b1b->sd.entity.ops = &ov02b1b_subdev_entity_ops;
	ov02b1b->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov02b1b->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&ov02b1b->sd.entity, 1, &ov02b1b->pad);
	if (ret) {
		dev_err_probe(ov02b1b->dev, ret,
			      "failed to init media entity pads\n");
		goto v4l2_ctrl_handler_free;
	}

	ret = v4l2_subdev_init_finalize(&ov02b1b->sd);
	if (ret < 0) {
		dev_err_probe(ov02b1b->dev, ret,
			      "failed to init media entity pads\n");
		goto media_entity_cleanup;
	}

	pm_runtime_set_active(ov02b1b->dev);
	pm_runtime_enable(ov02b1b->dev);

	ret = v4l2_async_register_subdev_sensor(&ov02b1b->sd);
	if (ret < 0) {
		dev_err_probe(ov02b1b->dev, ret,
			      "failed to register V4L2 subdev\n");
		goto subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(ov02b1b->dev, 1000);
	pm_runtime_use_autosuspend(ov02b1b->dev);
	pm_runtime_idle(ov02b1b->dev);

	return 0;

subdev_cleanup:
	v4l2_subdev_cleanup(&ov02b1b->sd);
	pm_runtime_disable(ov02b1b->dev);
	pm_runtime_set_suspended(ov02b1b->dev);

media_entity_cleanup:
	media_entity_cleanup(&ov02b1b->sd.entity);

v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(ov02b1b->sd.ctrl_handler);

power_off:
	ov02b1b_power_off(ov02b1b->dev);

	return ret;
}

static void ov02b1b_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov02b1b *ov02b1b = to_ov02b1b(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(ov02b1b->dev);

	if (!pm_runtime_status_suspended(ov02b1b->dev)) {
		ov02b1b_power_off(ov02b1b->dev);
		pm_runtime_set_suspended(ov02b1b->dev);
	}
}

static const struct dev_pm_ops ov02b1b_pm_ops = {
	SET_RUNTIME_PM_OPS(ov02b1b_power_off, ov02b1b_power_on, NULL)
};

static const struct of_device_id ov02b1b_of_match[] = {
	{ .compatible = "ovti,ov02b1b" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ov02b1b_of_match);

static struct i2c_driver ov02b1b_i2c_driver = {
	.driver = {
		.name = "ov02b1b",
		.pm = &ov02b1b_pm_ops,
		.of_match_table = ov02b1b_of_match,
	},
	.probe = ov02b1b_probe,
	.remove = ov02b1b_remove,
};

module_i2c_driver(ov02b1b_i2c_driver);

MODULE_DESCRIPTION("OmniVision OV02B1B image sensor driver");
MODULE_LICENSE("GPL");
