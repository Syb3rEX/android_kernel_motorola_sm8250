// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5KGM1SP (ISOCELL GM1) image sensor driver
 *
 * Based on the Samsung S5KJN1 driver, Copyright (c) 2025 Linaro Ltd.
 * Register settings from Motorola's stock camera module configuration
 * for the moto g 5G plus (com.qti.sensormodule.mot_nairo_s5kgm1sp_ofilm).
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

#define S5KGM1_LINK_FREQ_600MHZ		(600ULL * HZ_PER_MHZ)
#define S5KGM1_MCLK_FREQ_24MHZ		(24 * HZ_PER_MHZ)
#define S5KGM1_DATA_LANES		4
/* 24 MHz / 6 * 241 = 964 MHz, 4 pixels per 120.5 MHz pixel clock */
#define S5KGM1_PIXEL_RATE		482000000

/* Register map is similar to MIPI CCS compliant camera sensors */
#define S5KGM1_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5KGM1_CHIP_ID			0x08d1

#define S5KGM1_REG_CTRL_MODE		CCI_REG8(0x0100)
#define S5KGM1_MODE_STREAMING		BIT(0)

#define S5KGM1_REG_ORIENTATION		CCI_REG8(0x0101)
#define S5KGM1_VFLIP			BIT(1)
#define S5KGM1_HFLIP			BIT(0)

#define S5KGM1_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5KGM1_EXPOSURE_MIN		8
#define S5KGM1_EXPOSURE_STEP		1
#define S5KGM1_EXPOSURE_MARGIN		8

/* Analogue gain code: 0x20 is 1x, up to 16x */
#define S5KGM1_REG_AGAIN		CCI_REG16(0x0204)
#define S5KGM1_AGAIN_MIN		0x20
#define S5KGM1_AGAIN_MAX		0x200
#define S5KGM1_AGAIN_STEP		1
#define S5KGM1_AGAIN_DEFAULT		0x40

#define S5KGM1_REG_VTS			CCI_REG16(0x0340)
#define S5KGM1_VTS_MAX			0xffff

#define S5KGM1_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define S5KGM1_REG_PAGE			CCI_REG16(0x6028)
#define S5KGM1_PAGE_REGS		0x4000
#define S5KGM1_REG_INDIRECT_DATA	CCI_REG16(0x6f12)

#define S5KGM1_NATIVE_WIDTH		4000
#define S5KGM1_NATIVE_HEIGHT		3000

#define to_s5kgm1(_sd)			container_of(_sd, struct s5kgm1, sd)

static const s64 s5kgm1_link_freq_menu[] = {
	S5KGM1_LINK_FREQ_600MHZ,
};

/* List of supported formats to cover horizontal and vertical flip controls */
static const u32 s5kgm1_mbus_formats[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,	MEDIA_BUS_FMT_SGBRG10_1X10,
};

struct s5kgm1_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5kgm1_mode {
	u32 width;			/* Frame width in pixels */
	u32 height;			/* Frame height in pixels */
	u32 hts;			/* Horizontal timing size */
	u32 vts;			/* Default vertical timing size */
	u32 exposure;			/* Default exposure value */
	struct v4l2_rect crop;		/* Analogue crop in the native array */

	const struct s5kgm1_reg_list reg_list;	/* Sensor register setting */
};

static const char * const s5kgm1_test_pattern_menu[] = {
	"Disabled",
	"Solid color",
	"Color bars",
	"Fade to grey color bars",
	"PN9",
};

static const char * const s5kgm1_supply_names[] = {
	"vddio",	/* Digital I/O power */
	"vdda",		/* Analog power */
	"vddd",		/* Digital core power */
};

struct s5kgm1 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(s5kgm1_supply_names)];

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

	const struct s5kgm1_mode *mode;
};

static const struct cci_reg_sequence s5kgm1_init_reset[] = {
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0000), 0x0007 },
	{ CCI_REG16(0x0000), 0x08d1 },
	{ CCI_REG16(0x6010), 0x0001 },
};

static const struct cci_reg_sequence s5kgm1_init_setup[] = {
	{ CCI_REG16(0x6214), 0x7971 },
	{ CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0x0a02), 0x0074 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x3f5c },
};

static const u16 s5kgm1_init_patch[] = {
	0x0000, 0x0000, 0x0549, 0x0448, 0x054a, 0xc1f8, 0x5005, 0x101a,
	0xa1f8, 0x5405, 0x00f0, 0xcfb9, 0x2000, 0x4470, 0x2000, 0x2e30,
	0x2000, 0x6e00, 0x2de9, 0xff5f, 0xf848, 0x8b46, 0x1746, 0x0068,
	0x9a46, 0x4fea, 0x1049, 0x80b2, 0x8046, 0x0146, 0x0022, 0x4846,
	0x00f0, 0x02fa, 0xf24d, 0x95f8, 0x6d00, 0x0228, 0x35d0, 0x0224,
	0xf04e, 0x5346, 0xb6f8, 0xb802, 0xb0fb, 0xf4f0, 0xa6f8, 0xb802,
	0xd5f8, 0x1411, 0x06f5, 0x2e76, 0x6143, 0xc5f8, 0x1411, 0xb5f8,
	0x8c11, 0x411a, 0x89b2, 0x25f8, 0x981b, 0x35f8, 0x142c, 0x6243,
	0x521e, 0x00fb, 0x0210, 0xb5f8, 0xf210, 0x07fb, 0x04f2, 0x0844,
	0xc5f8, 0xf800, 0x5946, 0x0098, 0x00f0, 0xdbf9, 0x3088, 0x4146,
	0x6043, 0x3080, 0xe86f, 0x0122, 0xb0fb, 0xf4f0, 0xe867, 0x04b0,
	0x4846, 0xbde8, 0xf05f, 0x00f0, 0xc7b9, 0x0124, 0xc8e7, 0x2de9,
	0xf041, 0x8046, 0xd148, 0x0022, 0x4168, 0x0d0c, 0x8eb2, 0x3146,
	0x2846, 0x00f0, 0xb9f9, 0xd04c, 0xce4f, 0x2078, 0x97f8, 0x8b12,
	0x10fb, 0x01f0, 0x2070, 0x4046, 0x00f0, 0xb8f9, 0x2078, 0x97f8,
	0x8b12, 0x0122, 0xb0fb, 0xf1f0, 0x2070, 0x3146, 0x2846, 0xbde8,
	0xf041, 0x00f0, 0xa1b9, 0x2de9, 0xff47, 0x8146, 0xbf48, 0x1746,
	0x8846, 0x8068, 0x1c46, 0x85b2, 0x060c, 0x0022, 0x2946, 0x3046,
	0x00f0, 0x92f9, 0x2346, 0x3a46, 0x4146, 0x4846, 0x00f0, 0x9bf9,
	0xba4a, 0x9088, 0xf0b3, 0xb748, 0x90f8, 0xba10, 0xd1b3, 0xd0f8,
	0x2801, 0x1168, 0x8842, 0x00d3, 0x0846, 0x010a, 0xb1fa, 0x81f0,
	0xc0f1, 0x1700, 0xc140, 0x02eb, 0x4000, 0xc9b2, 0x0389, 0xc288,
	0x9b1a, 0x4b43, 0x8033, 0x02eb, 0x2322, 0x0092, 0x438a, 0x028a,
	0x9b1a, 0x4b43, 0x8033, 0x02eb, 0x2322, 0x0192, 0x838b, 0x428b,
	0x9b1a, 0x4b43, 0x8033, 0x02eb, 0x2322, 0x0292, 0xc28c, 0x808c,
	0x121a, 0x4a43, 0x8032, 0x00eb, 0x2220, 0x0390, 0x0022, 0x6846,
	0x54f8, 0x2210, 0x50f8, 0x2230, 0x5943, 0x090b, 0x44f8, 0x2210,
	0x521c, 0x00e0, 0x01e0, 0x042a, 0xf2d3, 0x04b0, 0x2946, 0x3046,
	0xbde8, 0xf047, 0x0122, 0x00f0, 0x3fb9, 0x2de9, 0xf041, 0x954c,
	0x9349, 0x0646, 0x94f8, 0x6970, 0x8988, 0x94f8, 0x8120, 0x0020,
	0xc1b1, 0x2146, 0xd1f8, 0x9410, 0x72b1, 0x8fb1, 0x0846, 0x00f0,
	0x3ff9, 0x0546, 0xe06f, 0x00f0, 0x3bf9, 0x8542, 0x02d2, 0xd4f8,
	0x9400, 0x26e0, 0xe06f, 0x24e0, 0x002f, 0xfbd1, 0x002a, 0x24d0,
	0x0846, 0x1ee0, 0x8149, 0x0d8e, 0x496b, 0x4b42, 0x77b1, 0x8148,
	0x806f, 0x10e0, 0x4242, 0x00e0, 0x0246, 0x0029, 0x0fdb, 0x8a42,
	0x0fdd, 0x3046, 0xbde8, 0xf041, 0x00f0, 0x1fb9, 0x002a, 0x0cd0,
	0x7848, 0xd0f8, 0x8c00, 0x25b1, 0x0028, 0xedda, 0xeae7, 0x1946,
	0xede7, 0x00f0, 0x17f9, 0xe060, 0x0120, 0xbde8, 0xf081, 0x2de9,
	0xf35f, 0xdff8, 0xb0a1, 0x0c46, 0xbaf8, 0xbe04, 0x08b1, 0x00f0,
	0x0ef9, 0x6c4e, 0x3088, 0x0128, 0x06d1, 0x002c, 0x04d1, 0x684d,
	0x2889, 0x18b1, 0x401e, 0x2881, 0xbde8, 0xfc9f, 0xdff8, 0x9891,
	0xd9f8, 0x0000, 0xb0f8, 0xd602, 0x38b1, 0x3089, 0x401c, 0x80b2,
	0x3081, 0xff28, 0x01d9, 0xe889, 0x3081, 0x6048, 0x4ff0, 0x0008,
	0xc6f8, 0x0c80, 0xb0f8, 0x5eb0, 0x40f2, 0xff31, 0x0b20, 0x00f0,
	0xebf8, 0xd9f8, 0x0000, 0x0027, 0x3c46, 0xb0f8, 0xd412, 0x21b1,
	0x0098, 0x00f0, 0xd2f8, 0x0746, 0x0be0, 0xb0f8, 0xd602, 0x40b1,
	0x3089, 0xe989, 0x8842, 0x04d3, 0x0098, 0xfff7, 0x6eff, 0x0746,
	0x0124, 0x3846, 0x00f0, 0xd5f8, 0xd9f8, 0x0000, 0xb0f8, 0xd602,
	0x08b9, 0xa6f8, 0x0280, 0xc7b3, 0x4746, 0xa6f8, 0x0880, 0x00f0,
	0xcdf8, 0xf068, 0x3061, 0x688d, 0x50b3, 0xa88d, 0x50bb, 0x00f0,
	0xcaf8, 0xa889, 0x20b3, 0x1cb3, 0x706b, 0xaa88, 0xdaf8, 0x0815,
	0xcab1, 0x8842, 0x0cdb, 0x90fb, 0xf1f3, 0x90fb, 0xf1f2, 0x01fb,
	0x1303, 0xb3eb, 0x610f, 0x00dd, 0x521c, 0x01fb, 0x1200, 0x0be0,
	0x91fb, 0xf0f3, 0x91fb, 0xf0f2, 0x00fb, 0x1313, 0xb3eb, 0x600f,
	0x00dd, 0x521c, 0x5043, 0x401a, 0xf168, 0x01eb, 0x4000, 0xf060,
	0xa88d, 0x10b1, 0xf089, 0x3087, 0xaf85, 0x5846, 0xbde8, 0xfc5f,
	0x00f0, 0x9eb8, 0x70b5, 0x2349, 0x0446, 0x0020, 0xc1f8, 0x3005,
	0x1e48, 0x0022, 0xc168, 0x0d0c, 0x8eb2, 0x3146, 0x2846, 0x00f0,
	0x53f8, 0x2046, 0x00f0, 0x91f8, 0x3146, 0x2846, 0xbde8, 0x7040,
	0x0122, 0x00f0, 0x49b8, 0x10b5, 0x0022, 0xaff2, 0x9731, 0x1c48,
	0x00f0, 0x88f8, 0x114c, 0x0122, 0xaff2, 0x0d31, 0x2060, 0x1948,
	0x00f0, 0x80f8, 0x0022, 0xaff2, 0xd121, 0x6060, 0x1648, 0x00f0,
	0x79f8, 0x0022, 0xaff2, 0x1d21, 0xa060, 0x1448, 0x00f0, 0x72f8,
	0x0022, 0xaff2, 0x9511, 0x1248, 0x00f0, 0x6cf8, 0x0022, 0xaff2,
	0x7b01, 0x1048, 0x00f0, 0x66f8, 0xe060, 0x10bd, 0x2000, 0x4460,
	0x2000, 0x2c30, 0x2000, 0x2e30, 0x2000, 0x2580, 0x2000, 0x6000,
	0x2000, 0x2ba0, 0x2000, 0x3600, 0x2000, 0x0890, 0x4000, 0x7000,
	0x0000, 0x24a7, 0x0001, 0x1af3, 0x0001, 0x09bd, 0x0000, 0x576b,
	0x0000, 0x57ed, 0x0000, 0xbf8d, 0x4af6, 0x293c, 0xc0f2, 0x000c,
	0x6047, 0x42f2, 0xa74c, 0xc0f2, 0x000c, 0x6047, 0x41f6, 0xf32c,
	0xc0f2, 0x010c, 0x6047, 0x40f6, 0xbd1c, 0xc0f2, 0x010c, 0x6047,
	0x4af6, 0x532c, 0xc0f2, 0x000c, 0x6047, 0x45f2, 0x377c, 0xc0f2,
	0x000c, 0x6047, 0x45f2, 0xd56c, 0xc0f2, 0x000c, 0x6047, 0x45f2,
	0xc91c, 0xc0f2, 0x000c, 0x6047, 0x40f2, 0xab2c, 0xc0f2, 0x000c,
	0x6047, 0x44f6, 0x897c, 0xc0f2, 0x000c, 0x6047, 0x45f2, 0xa56c,
	0xc0f2, 0x000c, 0x6047, 0x45f2, 0xef6c, 0xc0f2, 0x000c, 0x6047,
	0x40f2, 0x6d7c, 0xc0f2, 0x000c, 0x6047, 0x4bf6, 0x8d7c, 0xc0f2,
	0x000c, 0x6047, 0x4bf2, 0xab4c, 0xc0f2, 0x000c, 0x6047, 0x0000,
	0x0000, 0x0000, 0x08d1, 0x008b, 0x0000, 0x0067,
};

static const struct cci_reg_sequence s5kgm1_4000x3000_30fps_mode[] = {
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x6214), 0x7971 },
	{ CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0x0344), 0x0008 },
	{ CCI_REG16(0x0346), 0x0008 },
	{ CCI_REG16(0x0348), 0x0fa7 },
	{ CCI_REG16(0x034a), 0x0bbf },
	{ CCI_REG16(0x034c), 0x0fa0 },
	{ CCI_REG16(0x034e), 0x0bb8 },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0352), 0x0000 },
	{ CCI_REG16(0x0340), 0x0c7a },
	{ CCI_REG16(0x0342), 0x13a0 },
	{ CCI_REG16(0x0900), 0x0111 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x0306), 0x00f1 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0008 },
	{ CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0310), 0x0096 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1492 },
	{ CCI_REG16(0x6f12), 0x0080 },
	{ CCI_REG16(0x602a), 0x0e4e },
	{ CCI_REG16(0x6f12), 0x007a },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0118), 0x0004 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x2126 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x1168 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x602a), 0x2db6 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1668 },
	{ CCI_REG16(0x6f12), 0xf0f0 },
	{ CCI_REG16(0x602a), 0x166a },
	{ CCI_REG16(0x6f12), 0xf0f0 },
	{ CCI_REG16(0x602a), 0x118a },
	{ CCI_REG16(0x6f12), 0x0802 },
	{ CCI_REG16(0x602a), 0x151e },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x217e },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1520 },
	{ CCI_REG16(0x6f12), 0x0008 },
	{ CCI_REG16(0x602a), 0x2522 },
	{ CCI_REG16(0x6f12), 0x0804 },
	{ CCI_REG16(0x602a), 0x2524 },
	{ CCI_REG16(0x6f12), 0x0400 },
	{ CCI_REG16(0x602a), 0x2568 },
	{ CCI_REG16(0x6f12), 0x5500 },
	{ CCI_REG16(0x602a), 0x2588 },
	{ CCI_REG16(0x6f12), 0x1111 },
	{ CCI_REG16(0x602a), 0x258c },
	{ CCI_REG16(0x6f12), 0x1111 },
	{ CCI_REG16(0x602a), 0x25a6 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x252c },
	{ CCI_REG16(0x6f12), 0x0601 },
	{ CCI_REG16(0x602a), 0x252e },
	{ CCI_REG16(0x6f12), 0x0605 },
	{ CCI_REG16(0x602a), 0x25a8 },
	{ CCI_REG16(0x6f12), 0x1100 },
	{ CCI_REG16(0x602a), 0x25ac },
	{ CCI_REG16(0x6f12), 0x0011 },
	{ CCI_REG16(0x602a), 0x25b0 },
	{ CCI_REG16(0x6f12), 0x1100 },
	{ CCI_REG16(0x602a), 0x25b4 },
	{ CCI_REG16(0x6f12), 0x0011 },
	{ CCI_REG16(0x602a), 0x15a4 },
	{ CCI_REG16(0x6f12), 0x0141 },
	{ CCI_REG16(0x602a), 0x15a6 },
	{ CCI_REG16(0x6f12), 0x0545 },
	{ CCI_REG16(0x602a), 0x15a8 },
	{ CCI_REG16(0x6f12), 0x0649 },
	{ CCI_REG16(0x602a), 0x15aa },
	{ CCI_REG16(0x6f12), 0x024d },
	{ CCI_REG16(0x602a), 0x15ac },
	{ CCI_REG16(0x6f12), 0x0151 },
	{ CCI_REG16(0x602a), 0x15ae },
	{ CCI_REG16(0x6f12), 0x0555 },
	{ CCI_REG16(0x602a), 0x15b0 },
	{ CCI_REG16(0x6f12), 0x0659 },
	{ CCI_REG16(0x602a), 0x15b2 },
	{ CCI_REG16(0x6f12), 0x025d },
	{ CCI_REG16(0x602a), 0x15b4 },
	{ CCI_REG16(0x6f12), 0x0161 },
	{ CCI_REG16(0x602a), 0x15b6 },
	{ CCI_REG16(0x6f12), 0x0565 },
	{ CCI_REG16(0x602a), 0x15b8 },
	{ CCI_REG16(0x6f12), 0x0669 },
	{ CCI_REG16(0x602a), 0x15ba },
	{ CCI_REG16(0x6f12), 0x026d },
	{ CCI_REG16(0x602a), 0x15bc },
	{ CCI_REG16(0x6f12), 0x0171 },
	{ CCI_REG16(0x602a), 0x15be },
	{ CCI_REG16(0x6f12), 0x0575 },
	{ CCI_REG16(0x602a), 0x15c0 },
	{ CCI_REG16(0x6f12), 0x0679 },
	{ CCI_REG16(0x602a), 0x15c2 },
	{ CCI_REG16(0x6f12), 0x027d },
	{ CCI_REG16(0x602a), 0x15c4 },
	{ CCI_REG16(0x6f12), 0x0141 },
	{ CCI_REG16(0x602a), 0x15c6 },
	{ CCI_REG16(0x6f12), 0x0545 },
	{ CCI_REG16(0x602a), 0x15c8 },
	{ CCI_REG16(0x6f12), 0x0649 },
	{ CCI_REG16(0x602a), 0x15ca },
	{ CCI_REG16(0x6f12), 0x024d },
	{ CCI_REG16(0x602a), 0x15cc },
	{ CCI_REG16(0x6f12), 0x0151 },
	{ CCI_REG16(0x602a), 0x15ce },
	{ CCI_REG16(0x6f12), 0x0555 },
	{ CCI_REG16(0x602a), 0x15d0 },
	{ CCI_REG16(0x6f12), 0x0659 },
	{ CCI_REG16(0x602a), 0x15d2 },
	{ CCI_REG16(0x6f12), 0x025d },
	{ CCI_REG16(0x602a), 0x15d4 },
	{ CCI_REG16(0x6f12), 0x0161 },
	{ CCI_REG16(0x602a), 0x15d6 },
	{ CCI_REG16(0x6f12), 0x0565 },
	{ CCI_REG16(0x602a), 0x15d8 },
	{ CCI_REG16(0x6f12), 0x0669 },
	{ CCI_REG16(0x602a), 0x15da },
	{ CCI_REG16(0x6f12), 0x026d },
	{ CCI_REG16(0x602a), 0x15dc },
	{ CCI_REG16(0x6f12), 0x0171 },
	{ CCI_REG16(0x602a), 0x15de },
	{ CCI_REG16(0x6f12), 0x0575 },
	{ CCI_REG16(0x602a), 0x15e0 },
	{ CCI_REG16(0x6f12), 0x0679 },
	{ CCI_REG16(0x602a), 0x15e2 },
	{ CCI_REG16(0x6f12), 0x027d },
	{ CCI_REG16(0x602a), 0x1a50 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1a54 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0d00), 0x0101 },
	{ CCI_REG16(0x0d02), 0x0101 },
	{ CCI_REG16(0x0114), 0x0301 },
	{ CCI_REG16(0xf486), 0x0000 },
	{ CCI_REG16(0xf488), 0x0000 },
	{ CCI_REG16(0xf48a), 0x0000 },
	{ CCI_REG16(0xf48c), 0x0000 },
	{ CCI_REG16(0xf48e), 0x0000 },
	{ CCI_REG16(0xf490), 0x0000 },
	{ CCI_REG16(0xf492), 0x0000 },
	{ CCI_REG16(0xf494), 0x0000 },
	{ CCI_REG16(0xf496), 0x0000 },
	{ CCI_REG16(0xf498), 0x0000 },
	{ CCI_REG16(0xf49a), 0x0000 },
	{ CCI_REG16(0xf49c), 0x0000 },
	{ CCI_REG16(0xf49e), 0x0000 },
	{ CCI_REG16(0xf4a0), 0x0000 },
	{ CCI_REG16(0xf4a2), 0x0000 },
	{ CCI_REG16(0xf4a4), 0x0000 },
	{ CCI_REG16(0xf4a6), 0x0000 },
	{ CCI_REG16(0xf4a8), 0x0000 },
	{ CCI_REG16(0xf4aa), 0x0000 },
	{ CCI_REG16(0xf4ac), 0x0000 },
	{ CCI_REG16(0xf4ae), 0x0000 },
	{ CCI_REG16(0xf4b0), 0x0000 },
	{ CCI_REG16(0xf4b2), 0x0000 },
	{ CCI_REG16(0xf4b4), 0x0000 },
	{ CCI_REG16(0xf4b6), 0x0000 },
	{ CCI_REG16(0xf4b8), 0x0000 },
	{ CCI_REG16(0xf4ba), 0x0000 },
	{ CCI_REG16(0xf4bc), 0x0000 },
	{ CCI_REG16(0xf4be), 0x0000 },
	{ CCI_REG16(0xf4c0), 0x0000 },
	{ CCI_REG16(0xf4c2), 0x0000 },
	{ CCI_REG16(0xf4c4), 0x0000 },
	{ CCI_REG16(0x0202), 0x0010 },
	{ CCI_REG16(0x0226), 0x0010 },
	{ CCI_REG16(0x0204), 0x0020 },
	{ CCI_REG16(0x0b06), 0x0101 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x107a },
	{ CCI_REG16(0x6f12), 0x1d00 },
	{ CCI_REG16(0x602a), 0x1074 },
	{ CCI_REG16(0x6f12), 0x1d00 },
	{ CCI_REG16(0x602a), 0x0e7c },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1120 },
	{ CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0x602a), 0x1122 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x602a), 0x1128 },
	{ CCI_REG16(0x6f12), 0x0604 },
	{ CCI_REG16(0x602a), 0x1ac0 },
	{ CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0x602a), 0x1ac2 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x602a), 0x1494 },
	{ CCI_REG16(0x6f12), 0x3d68 },
	{ CCI_REG16(0x602a), 0x1498 },
	{ CCI_REG16(0x6f12), 0xf10d },
	{ CCI_REG16(0x602a), 0x1488 },
	{ CCI_REG16(0x6f12), 0x0f0f },
	{ CCI_REG16(0x602a), 0x148a },
	{ CCI_REG16(0x6f12), 0x170f },
	{ CCI_REG16(0x602a), 0x150e },
	{ CCI_REG16(0x6f12), 0x00c2 },
	{ CCI_REG16(0x602a), 0x1510 },
	{ CCI_REG16(0x6f12), 0xc0af },
	{ CCI_REG16(0x602a), 0x1512 },
	{ CCI_REG16(0x6f12), 0x00a0 },
	{ CCI_REG16(0x602a), 0x1486 },
	{ CCI_REG16(0x6f12), 0x1430 },
	{ CCI_REG16(0x602a), 0x1490 },
	{ CCI_REG16(0x6f12), 0x4d09 },
	{ CCI_REG16(0x602a), 0x149e },
	{ CCI_REG16(0x6f12), 0x01c4 },
	{ CCI_REG16(0x602a), 0x11cc },
	{ CCI_REG16(0x6f12), 0x0008 },
	{ CCI_REG16(0x602a), 0x11ce },
	{ CCI_REG16(0x6f12), 0x000b },
	{ CCI_REG16(0x602a), 0x11d0 },
	{ CCI_REG16(0x6f12), 0x0003 },
	{ CCI_REG16(0x602a), 0x11da },
	{ CCI_REG16(0x6f12), 0x0012 },
	{ CCI_REG16(0x602a), 0x11e6 },
	{ CCI_REG16(0x6f12), 0x002a },
	{ CCI_REG16(0x602a), 0x125e },
	{ CCI_REG16(0x6f12), 0x0048 },
	{ CCI_REG16(0x602a), 0x11f4 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x11f8 },
	{ CCI_REG16(0x6f12), 0x0016 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0xf444), 0x05bf },
	{ CCI_REG16(0xf44a), 0x0008 },
	{ CCI_REG16(0xf44e), 0x0012 },
	{ CCI_REG16(0xf46e), 0x40c0 },
	{ CCI_REG16(0xf470), 0x7809 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1caa },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cac },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cae },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cb0 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cb2 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cb4 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cb6 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cb8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cba },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cbc },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cbe },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cc0 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cc2 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cc4 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cc6 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cc8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x6000 },
	{ CCI_REG16(0x6f12), 0x000f },
	{ CCI_REG16(0x602a), 0x6002 },
	{ CCI_REG16(0x6f12), 0xffff },
	{ CCI_REG16(0x602a), 0x6004 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x6006 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6008 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x600a },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x600c },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x600e },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6010 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6012 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6014 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6016 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6018 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x601a },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x601c },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x601e },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6020 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6022 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6024 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6026 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6028 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x602a },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x602c },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x1144 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x1146 },
	{ CCI_REG16(0x6f12), 0x1b00 },
	{ CCI_REG16(0x602a), 0x1080 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x1084 },
	{ CCI_REG16(0x6f12), 0x00c0 },
	{ CCI_REG16(0x602a), 0x108a },
	{ CCI_REG16(0x6f12), 0x00c0 },
	{ CCI_REG16(0x602a), 0x1090 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1092 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1094 },
	{ CCI_REG16(0x6f12), 0xa32e },
};

static const struct cci_reg_sequence s5kgm1_1920x1080_60fps_mode[] = {
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x6214), 0x7971 },
	{ CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0x0344), 0x0058 },
	{ CCI_REG16(0x0346), 0x01ac },
	{ CCI_REG16(0x0348), 0x0f57 },
	{ CCI_REG16(0x034a), 0x0a1b },
	{ CCI_REG16(0x034c), 0x0780 },
	{ CCI_REG16(0x034e), 0x0438 },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0352), 0x0000 },
	{ CCI_REG16(0x0340), 0x0c7a },
	{ CCI_REG16(0x0342), 0x09d0 },
	{ CCI_REG16(0x0900), 0x0121 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0003 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0402), 0x1020 },
	{ CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x0306), 0x00f1 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0008 },
	{ CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0310), 0x0096 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1492 },
	{ CCI_REG16(0x6f12), 0x0080 },
	{ CCI_REG16(0x602a), 0x0e4e },
	{ CCI_REG16(0x6f12), 0xffff },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0118), 0x0004 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x2126 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1168 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x602a), 0x2db6 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1668 },
	{ CCI_REG16(0x6f12), 0xff00 },
	{ CCI_REG16(0x602a), 0x166a },
	{ CCI_REG16(0x6f12), 0xff00 },
	{ CCI_REG16(0x602a), 0x118a },
	{ CCI_REG16(0x6f12), 0x0802 },
	{ CCI_REG16(0x602a), 0x151e },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x217e },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1520 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x2522 },
	{ CCI_REG16(0x6f12), 0x0804 },
	{ CCI_REG16(0x602a), 0x2524 },
	{ CCI_REG16(0x6f12), 0x0400 },
	{ CCI_REG16(0x602a), 0x2568 },
	{ CCI_REG16(0x6f12), 0x5500 },
	{ CCI_REG16(0x602a), 0x2588 },
	{ CCI_REG16(0x6f12), 0x1111 },
	{ CCI_REG16(0x602a), 0x258c },
	{ CCI_REG16(0x6f12), 0x1111 },
	{ CCI_REG16(0x602a), 0x25a6 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x252c },
	{ CCI_REG16(0x6f12), 0x0601 },
	{ CCI_REG16(0x602a), 0x252e },
	{ CCI_REG16(0x6f12), 0x0605 },
	{ CCI_REG16(0x602a), 0x25a8 },
	{ CCI_REG16(0x6f12), 0x1100 },
	{ CCI_REG16(0x602a), 0x25ac },
	{ CCI_REG16(0x6f12), 0x0011 },
	{ CCI_REG16(0x602a), 0x25b0 },
	{ CCI_REG16(0x6f12), 0x1100 },
	{ CCI_REG16(0x602a), 0x25b4 },
	{ CCI_REG16(0x6f12), 0x0011 },
	{ CCI_REG16(0x602a), 0x15a4 },
	{ CCI_REG16(0x6f12), 0x0141 },
	{ CCI_REG16(0x602a), 0x15a6 },
	{ CCI_REG16(0x6f12), 0x0545 },
	{ CCI_REG16(0x602a), 0x15a8 },
	{ CCI_REG16(0x6f12), 0x0649 },
	{ CCI_REG16(0x602a), 0x15aa },
	{ CCI_REG16(0x6f12), 0x024d },
	{ CCI_REG16(0x602a), 0x15ac },
	{ CCI_REG16(0x6f12), 0x0151 },
	{ CCI_REG16(0x602a), 0x15ae },
	{ CCI_REG16(0x6f12), 0x0555 },
	{ CCI_REG16(0x602a), 0x15b0 },
	{ CCI_REG16(0x6f12), 0x0659 },
	{ CCI_REG16(0x602a), 0x15b2 },
	{ CCI_REG16(0x6f12), 0x025d },
	{ CCI_REG16(0x602a), 0x15b4 },
	{ CCI_REG16(0x6f12), 0x0161 },
	{ CCI_REG16(0x602a), 0x15b6 },
	{ CCI_REG16(0x6f12), 0x0565 },
	{ CCI_REG16(0x602a), 0x15b8 },
	{ CCI_REG16(0x6f12), 0x0669 },
	{ CCI_REG16(0x602a), 0x15ba },
	{ CCI_REG16(0x6f12), 0x026d },
	{ CCI_REG16(0x602a), 0x15bc },
	{ CCI_REG16(0x6f12), 0x0171 },
	{ CCI_REG16(0x602a), 0x15be },
	{ CCI_REG16(0x6f12), 0x0575 },
	{ CCI_REG16(0x602a), 0x15c0 },
	{ CCI_REG16(0x6f12), 0x0679 },
	{ CCI_REG16(0x602a), 0x15c2 },
	{ CCI_REG16(0x6f12), 0x027d },
	{ CCI_REG16(0x602a), 0x15c4 },
	{ CCI_REG16(0x6f12), 0x0141 },
	{ CCI_REG16(0x602a), 0x15c6 },
	{ CCI_REG16(0x6f12), 0x0545 },
	{ CCI_REG16(0x602a), 0x15c8 },
	{ CCI_REG16(0x6f12), 0x0649 },
	{ CCI_REG16(0x602a), 0x15ca },
	{ CCI_REG16(0x6f12), 0x024d },
	{ CCI_REG16(0x602a), 0x15cc },
	{ CCI_REG16(0x6f12), 0x0151 },
	{ CCI_REG16(0x602a), 0x15ce },
	{ CCI_REG16(0x6f12), 0x0555 },
	{ CCI_REG16(0x602a), 0x15d0 },
	{ CCI_REG16(0x6f12), 0x0659 },
	{ CCI_REG16(0x602a), 0x15d2 },
	{ CCI_REG16(0x6f12), 0x025d },
	{ CCI_REG16(0x602a), 0x15d4 },
	{ CCI_REG16(0x6f12), 0x0161 },
	{ CCI_REG16(0x602a), 0x15d6 },
	{ CCI_REG16(0x6f12), 0x0565 },
	{ CCI_REG16(0x602a), 0x15d8 },
	{ CCI_REG16(0x6f12), 0x0669 },
	{ CCI_REG16(0x602a), 0x15da },
	{ CCI_REG16(0x6f12), 0x026d },
	{ CCI_REG16(0x602a), 0x15dc },
	{ CCI_REG16(0x6f12), 0x0171 },
	{ CCI_REG16(0x602a), 0x15de },
	{ CCI_REG16(0x6f12), 0x0575 },
	{ CCI_REG16(0x602a), 0x15e0 },
	{ CCI_REG16(0x6f12), 0x0679 },
	{ CCI_REG16(0x602a), 0x15e2 },
	{ CCI_REG16(0x6f12), 0x027d },
	{ CCI_REG16(0x602a), 0x1a50 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1a54 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0d00), 0x0101 },
	{ CCI_REG16(0x0d02), 0x0101 },
	{ CCI_REG16(0x0114), 0x0301 },
	{ CCI_REG16(0xf486), 0x0641 },
	{ CCI_REG16(0xf488), 0x0a45 },
	{ CCI_REG16(0xf48a), 0x0a49 },
	{ CCI_REG16(0xf48c), 0x064d },
	{ CCI_REG16(0xf48e), 0x0651 },
	{ CCI_REG16(0xf490), 0x0a55 },
	{ CCI_REG16(0xf492), 0x0a59 },
	{ CCI_REG16(0xf494), 0x065d },
	{ CCI_REG16(0xf496), 0x0661 },
	{ CCI_REG16(0xf498), 0x0a65 },
	{ CCI_REG16(0xf49a), 0x0a69 },
	{ CCI_REG16(0xf49c), 0x066d },
	{ CCI_REG16(0xf49e), 0x0671 },
	{ CCI_REG16(0xf4a0), 0x0a75 },
	{ CCI_REG16(0xf4a2), 0x0a79 },
	{ CCI_REG16(0xf4a4), 0x067d },
	{ CCI_REG16(0xf4a6), 0x0641 },
	{ CCI_REG16(0xf4a8), 0x0a45 },
	{ CCI_REG16(0xf4aa), 0x0a49 },
	{ CCI_REG16(0xf4ac), 0x064d },
	{ CCI_REG16(0xf4ae), 0x0651 },
	{ CCI_REG16(0xf4b0), 0x0a55 },
	{ CCI_REG16(0xf4b2), 0x0a59 },
	{ CCI_REG16(0xf4b4), 0x065d },
	{ CCI_REG16(0xf4b6), 0x0661 },
	{ CCI_REG16(0xf4b8), 0x0a65 },
	{ CCI_REG16(0xf4ba), 0x0a69 },
	{ CCI_REG16(0xf4bc), 0x066d },
	{ CCI_REG16(0xf4be), 0x0671 },
	{ CCI_REG16(0xf4c0), 0x0a75 },
	{ CCI_REG16(0xf4c2), 0x0a79 },
	{ CCI_REG16(0xf4c4), 0x067d },
	{ CCI_REG16(0x0202), 0x0010 },
	{ CCI_REG16(0x0226), 0x0010 },
	{ CCI_REG16(0x0204), 0x0020 },
	{ CCI_REG16(0x0b06), 0x0101 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x107a },
	{ CCI_REG16(0x6f12), 0x1d00 },
	{ CCI_REG16(0x602a), 0x1074 },
	{ CCI_REG16(0x6f12), 0x1d00 },
	{ CCI_REG16(0x602a), 0x0e7c },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1120 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1122 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x602a), 0x1128 },
	{ CCI_REG16(0x6f12), 0x0601 },
	{ CCI_REG16(0x602a), 0x1ac0 },
	{ CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0x602a), 0x1ac2 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x602a), 0x1494 },
	{ CCI_REG16(0x6f12), 0x3d68 },
	{ CCI_REG16(0x602a), 0x1498 },
	{ CCI_REG16(0x6f12), 0xf10d },
	{ CCI_REG16(0x602a), 0x1488 },
	{ CCI_REG16(0x6f12), 0x0f0f },
	{ CCI_REG16(0x602a), 0x148a },
	{ CCI_REG16(0x6f12), 0x0f0f },
	{ CCI_REG16(0x602a), 0x150e },
	{ CCI_REG16(0x6f12), 0x00c2 },
	{ CCI_REG16(0x602a), 0x1510 },
	{ CCI_REG16(0x6f12), 0xc0af },
	{ CCI_REG16(0x602a), 0x1512 },
	{ CCI_REG16(0x6f12), 0x0080 },
	{ CCI_REG16(0x602a), 0x1486 },
	{ CCI_REG16(0x6f12), 0x1430 },
	{ CCI_REG16(0x602a), 0x1490 },
	{ CCI_REG16(0x6f12), 0x4d09 },
	{ CCI_REG16(0x602a), 0x149e },
	{ CCI_REG16(0x6f12), 0x01c4 },
	{ CCI_REG16(0x602a), 0x11cc },
	{ CCI_REG16(0x6f12), 0x0008 },
	{ CCI_REG16(0x602a), 0x11ce },
	{ CCI_REG16(0x6f12), 0x000b },
	{ CCI_REG16(0x602a), 0x11d0 },
	{ CCI_REG16(0x6f12), 0x0003 },
	{ CCI_REG16(0x602a), 0x11da },
	{ CCI_REG16(0x6f12), 0x0012 },
	{ CCI_REG16(0x602a), 0x11e6 },
	{ CCI_REG16(0x6f12), 0x002a },
	{ CCI_REG16(0x602a), 0x125e },
	{ CCI_REG16(0x6f12), 0x0048 },
	{ CCI_REG16(0x602a), 0x11f4 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x11f8 },
	{ CCI_REG16(0x6f12), 0x0016 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0xf444), 0x05bf },
	{ CCI_REG16(0xf44a), 0x0008 },
	{ CCI_REG16(0xf44e), 0x0012 },
	{ CCI_REG16(0xf46e), 0x90c0 },
	{ CCI_REG16(0xf470), 0x2809 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1caa },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cac },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cae },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cb0 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cb2 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cb4 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cb6 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cb8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cba },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cbc },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cbe },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cc0 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cc2 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cc4 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cc6 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cc8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x6000 },
	{ CCI_REG16(0x6f12), 0x000f },
	{ CCI_REG16(0x602a), 0x6002 },
	{ CCI_REG16(0x6f12), 0xffff },
	{ CCI_REG16(0x602a), 0x6004 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x6006 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6008 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x600a },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x600c },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x600e },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6010 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6012 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6014 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6016 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6018 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x601a },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x601c },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x601e },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6020 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6022 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6024 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6026 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6028 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x602a },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x602c },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x1144 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x1146 },
	{ CCI_REG16(0x6f12), 0x1b00 },
	{ CCI_REG16(0x602a), 0x1080 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x1084 },
	{ CCI_REG16(0x6f12), 0x00c0 },
	{ CCI_REG16(0x602a), 0x108a },
	{ CCI_REG16(0x6f12), 0x00c0 },
	{ CCI_REG16(0x602a), 0x1090 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1092 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1094 },
	{ CCI_REG16(0x6f12), 0xa32e },
};

static const struct s5kgm1_mode s5kgm1_supported_modes[] = {
	{
		.width = 4000,
		.height = 3000,
		.hts = 5024,
		.vts = 3194,
		.exposure = 3000,
		.crop = { 0, 0, 4000, 3000 },
		.reg_list = {
			.regs = s5kgm1_4000x3000_30fps_mode,
			.num_regs = ARRAY_SIZE(s5kgm1_4000x3000_30fps_mode),
		},
	},
	{
		/* 2x2 binned from a 3840x2160 crop */
		.width = 1920,
		.height = 1080,
		.hts = 2512,
		.vts = 3194,
		.exposure = 3000,
		.crop = { 80, 420, 3840, 2160 },
		.reg_list = {
			.regs = s5kgm1_1920x1080_60fps_mode,
			.num_regs = ARRAY_SIZE(s5kgm1_1920x1080_60fps_mode),
		},
	},
};

static int s5kgm1_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5kgm1 *s5kgm1 = container_of(ctrl->handler, struct s5kgm1,
					     ctrl_handler);
	const struct s5kgm1_mode *mode = s5kgm1->mode;
	s64 exposure_max;
	int ret;

	/* Propagate change of current control to all related controls */
	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		/* Update max exposure while meeting expected vblanking */
		exposure_max = mode->height + ctrl->val - S5KGM1_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5kgm1->exposure,
					 s5kgm1->exposure->minimum,
					 exposure_max,
					 s5kgm1->exposure->step,
					 s5kgm1->exposure->default_value);
		break;
	}

	/* V4L2 controls are applied, when sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(s5kgm1->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s5kgm1->regmap, S5KGM1_REG_AGAIN, ctrl->val,
				NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s5kgm1->regmap, S5KGM1_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s5kgm1->regmap, S5KGM1_REG_VTS,
				ctrl->val + mode->height, NULL);
		break;
	case V4L2_CID_VFLIP:
	case V4L2_CID_HFLIP:
		ret = cci_write(s5kgm1->regmap, S5KGM1_REG_ORIENTATION,
				(s5kgm1->vflip->val ? S5KGM1_VFLIP : 0) |
				(s5kgm1->hflip->val ? S5KGM1_HFLIP : 0), NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(s5kgm1->regmap, S5KGM1_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(s5kgm1->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5kgm1_ctrl_ops = {
	.s_ctrl = s5kgm1_set_ctrl,
};

static int s5kgm1_init_controls(struct s5kgm1 *s5kgm1)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &s5kgm1->ctrl_handler;
	const struct s5kgm1_mode *mode = s5kgm1->mode;
	s64 hblank, vblank, exposure_max;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 11);

	s5kgm1->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, &s5kgm1_ctrl_ops,
					V4L2_CID_LINK_FREQ,
					ARRAY_SIZE(s5kgm1_link_freq_menu) - 1,
					0, s5kgm1_link_freq_menu);
	if (s5kgm1->link_freq)
		s5kgm1->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s5kgm1->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &s5kgm1_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       S5KGM1_PIXEL_RATE,
					       S5KGM1_PIXEL_RATE, 1,
					       S5KGM1_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	s5kgm1->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5kgm1_ctrl_ops,
					   V4L2_CID_HBLANK, hblank,
					   hblank, 1, hblank);
	if (s5kgm1->hblank)
		s5kgm1->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	s5kgm1->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5kgm1_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   S5KGM1_VTS_MAX - mode->height, 1,
					   vblank);

	v4l2_ctrl_new_std(ctrl_hdlr, &s5kgm1_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5KGM1_AGAIN_MIN, S5KGM1_AGAIN_MAX,
			  S5KGM1_AGAIN_STEP, S5KGM1_AGAIN_DEFAULT);

	exposure_max = mode->vts - S5KGM1_EXPOSURE_MARGIN;
	s5kgm1->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &s5kgm1_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5KGM1_EXPOSURE_MIN,
					     exposure_max,
					     S5KGM1_EXPOSURE_STEP,
					     mode->exposure);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &s5kgm1_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5kgm1_test_pattern_menu) - 1,
				     0, 0, s5kgm1_test_pattern_menu);

	s5kgm1->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &s5kgm1_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (s5kgm1->hflip)
		s5kgm1->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	s5kgm1->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &s5kgm1_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (s5kgm1->vflip)
		s5kgm1->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	ret = v4l2_fwnode_device_parse(s5kgm1->dev, &props);
	if (ret)
		goto error_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &s5kgm1_ctrl_ops,
					      &props);
	if (ret)
		goto error_free_hdlr;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto error_free_hdlr;
	}

	s5kgm1->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

static int s5kgm1_write_init(struct s5kgm1 *s5kgm1)
{
	unsigned int i;
	int ret = 0;

	cci_multi_reg_write(s5kgm1->regmap, s5kgm1_init_reset,
			    ARRAY_SIZE(s5kgm1_init_reset), &ret);
	if (ret)
		return ret;

	/* Software reset */
	usleep_range(3 * USEC_PER_MSEC, 4 * USEC_PER_MSEC);

	cci_multi_reg_write(s5kgm1->regmap, s5kgm1_init_setup,
			    ARRAY_SIZE(s5kgm1_init_setup), &ret);

	/* Firmware patch, written through the auto-incrementing data port */
	for (i = 0; i < ARRAY_SIZE(s5kgm1_init_patch); i++)
		cci_write(s5kgm1->regmap, S5KGM1_REG_INDIRECT_DATA,
			  s5kgm1_init_patch[i], &ret);

	cci_write(s5kgm1->regmap, S5KGM1_REG_PAGE, S5KGM1_PAGE_REGS, &ret);

	return ret;
}

static int s5kgm1_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5kgm1 *s5kgm1 = to_s5kgm1(sd);
	const struct s5kgm1_reg_list *reg_list = &s5kgm1->mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(s5kgm1->dev);
	if (ret)
		return ret;

	ret = s5kgm1_write_init(s5kgm1);
	cci_multi_reg_write(s5kgm1->regmap, reg_list->regs,
			    reg_list->num_regs, &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(s5kgm1->sd.ctrl_handler);

	cci_write(s5kgm1->regmap, S5KGM1_REG_PAGE, S5KGM1_PAGE_REGS, &ret);
	cci_write(s5kgm1->regmap, S5KGM1_REG_CTRL_MODE,
		  S5KGM1_MODE_STREAMING, &ret);
	if (ret)
		goto error;

	return 0;

error:
	dev_err(s5kgm1->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(s5kgm1->dev);

	return ret;
}

static int s5kgm1_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5kgm1 *s5kgm1 = to_s5kgm1(sd);
	int ret;

	ret = cci_write(s5kgm1->regmap, S5KGM1_REG_CTRL_MODE, 0x0, NULL);
	if (ret)
		dev_err(s5kgm1->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(s5kgm1->dev);

	return ret;
}

static u32 s5kgm1_get_format_code(struct s5kgm1 *s5kgm1)
{
	unsigned int i;

	i = (s5kgm1->vflip->val ? 2 : 0) | (s5kgm1->hflip->val ? 1 : 0);

	return s5kgm1_mbus_formats[i];
}

static void s5kgm1_update_pad_format(struct s5kgm1 *s5kgm1,
				     const struct s5kgm1_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = s5kgm1_get_format_code(s5kgm1);
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5kgm1_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5kgm1 *s5kgm1 = to_s5kgm1(sd);
	s64 hblank, vblank, exposure_max;
	const struct s5kgm1_mode *mode;

	mode = v4l2_find_nearest_size(s5kgm1_supported_modes,
				      ARRAY_SIZE(s5kgm1_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	s5kgm1_update_pad_format(s5kgm1, mode, &fmt->format);

	/* Format code could be updated with respect to flip controls */
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || s5kgm1->mode == mode)
		goto set_format;

	/* Update limits and set FPS and exposure to default values */
	hblank = mode->hts - mode->width;
	__v4l2_ctrl_modify_range(s5kgm1->hblank, hblank, hblank, 1, hblank);

	vblank = mode->vts - mode->height;
	__v4l2_ctrl_modify_range(s5kgm1->vblank, vblank,
				 S5KGM1_VTS_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(s5kgm1->vblank, vblank);

	exposure_max = mode->vts - S5KGM1_EXPOSURE_MARGIN;
	__v4l2_ctrl_modify_range(s5kgm1->exposure, S5KGM1_EXPOSURE_MIN,
				 exposure_max, S5KGM1_EXPOSURE_STEP,
				 mode->exposure);
	__v4l2_ctrl_s_ctrl(s5kgm1->exposure, mode->exposure);

	if (s5kgm1->sd.ctrl_handler->error)
		return s5kgm1->sd.ctrl_handler->error;

	s5kgm1->mode = mode;

set_format:
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int s5kgm1_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct s5kgm1 *s5kgm1 = to_s5kgm1(sd);

	/* Media bus code index is constant, but code formats are not */
	if (code->index > 0)
		return -EINVAL;

	code->code = s5kgm1_get_format_code(s5kgm1);

	return 0;
}

static int s5kgm1_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5kgm1 *s5kgm1 = to_s5kgm1(sd);

	if (fse->index >= ARRAY_SIZE(s5kgm1_supported_modes))
		return -EINVAL;

	if (fse->code != s5kgm1_get_format_code(s5kgm1))
		return -EINVAL;

	fse->min_width = s5kgm1_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5kgm1_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int s5kgm1_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	struct s5kgm1 *s5kgm1 = to_s5kgm1(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = s5kgm1->mode->crop;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5KGM1_NATIVE_WIDTH;
		sel->r.height = S5KGM1_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5kgm1_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5kgm1 *s5kgm1 = to_s5kgm1(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			/* Media bus code depends on current flip controls */
			.width = s5kgm1->mode->width,
			.height = s5kgm1->mode->height,
		},
	};

	s5kgm1_set_pad_format(sd, NULL, state, &fmt);

	return 0;
}

static const struct v4l2_subdev_video_ops s5kgm1_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5kgm1_pad_ops = {
	.set_fmt = s5kgm1_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = s5kgm1_get_selection,
	.enum_mbus_code = s5kgm1_enum_mbus_code,
	.enum_frame_size = s5kgm1_enum_frame_size,
	.enable_streams = s5kgm1_enable_streams,
	.disable_streams = s5kgm1_disable_streams,
};

static const struct v4l2_subdev_ops s5kgm1_subdev_ops = {
	.video = &s5kgm1_video_ops,
	.pad = &s5kgm1_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5kgm1_internal_ops = {
	.init_state = s5kgm1_init_state,
};

static const struct media_entity_operations s5kgm1_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5kgm1_identify_sensor(struct s5kgm1 *s5kgm1)
{
	u64 val;
	int ret;

	ret = cci_read(s5kgm1->regmap, S5KGM1_REG_CHIP_ID, &val, NULL);
	if (ret) {
		dev_err(s5kgm1->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	if (val != S5KGM1_CHIP_ID) {
		dev_err(s5kgm1->dev, "chip id mismatch: %x!=%llx\n",
			S5KGM1_CHIP_ID, val);
		return -ENODEV;
	}

	return 0;
}

static int s5kgm1_check_hwcfg(struct s5kgm1 *s5kgm1)
{
	struct fwnode_handle *fwnode = dev_fwnode(s5kgm1->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus = {
			.mipi_csi2 = {
				.num_data_lanes = S5KGM1_DATA_LANES,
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

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5KGM1_DATA_LANES) {
		dev_err(s5kgm1->dev, "Invalid number of data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5kgm1->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5kgm1_link_freq_menu,
				       ARRAY_SIZE(s5kgm1_link_freq_menu),
				       &freq_bitmap);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int s5kgm1_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5kgm1 *s5kgm1 = to_s5kgm1(sd);
	int i, ret;

	/* Downstream order: I/O, analog, then core */
	for (i = 0; i < ARRAY_SIZE(s5kgm1->supplies); i++) {
		ret = regulator_enable(s5kgm1->supplies[i].consumer);
		if (ret)
			goto disable_supplies;
		usleep_range(USEC_PER_MSEC, 2 * USEC_PER_MSEC);
	}

	ret = clk_prepare_enable(s5kgm1->mclk);
	if (ret)
		goto disable_supplies;

	usleep_range(USEC_PER_MSEC, 2 * USEC_PER_MSEC);

	gpiod_set_value_cansleep(s5kgm1->reset_gpio, 0);
	usleep_range(10 * USEC_PER_MSEC, 15 * USEC_PER_MSEC);

	return 0;

disable_supplies:
	while (--i >= 0)
		regulator_disable(s5kgm1->supplies[i].consumer);

	return ret;
}

static int s5kgm1_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5kgm1 *s5kgm1 = to_s5kgm1(sd);
	int i;

	gpiod_set_value_cansleep(s5kgm1->reset_gpio, 1);

	clk_disable_unprepare(s5kgm1->mclk);

	for (i = ARRAY_SIZE(s5kgm1->supplies) - 1; i >= 0; i--)
		regulator_disable(s5kgm1->supplies[i].consumer);

	return 0;
}

static int s5kgm1_probe(struct i2c_client *client)
{
	struct s5kgm1 *s5kgm1;
	unsigned long freq;
	unsigned int i;
	int ret;

	s5kgm1 = devm_kzalloc(&client->dev, sizeof(*s5kgm1), GFP_KERNEL);
	if (!s5kgm1)
		return -ENOMEM;

	s5kgm1->dev = &client->dev;
	v4l2_i2c_subdev_init(&s5kgm1->sd, client, &s5kgm1_subdev_ops);

	s5kgm1->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5kgm1->regmap))
		return dev_err_probe(s5kgm1->dev, PTR_ERR(s5kgm1->regmap),
				     "failed to init CCI\n");

	s5kgm1->mclk = devm_v4l2_sensor_clk_get(s5kgm1->dev, NULL);
	if (IS_ERR(s5kgm1->mclk))
		return dev_err_probe(s5kgm1->dev, PTR_ERR(s5kgm1->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(s5kgm1->mclk);
	if (freq != S5KGM1_MCLK_FREQ_24MHZ)
		return dev_err_probe(s5kgm1->dev, -EINVAL,
				     "MCLK clock frequency %lu is not supported\n",
				     freq);

	ret = s5kgm1_check_hwcfg(s5kgm1);
	if (ret)
		return dev_err_probe(s5kgm1->dev, ret,
				     "failed to check HW configuration\n");

	s5kgm1->reset_gpio = devm_gpiod_get_optional(s5kgm1->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(s5kgm1->reset_gpio))
		return dev_err_probe(s5kgm1->dev, PTR_ERR(s5kgm1->reset_gpio),
				     "cannot get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(s5kgm1->supplies); i++)
		s5kgm1->supplies[i].supply = s5kgm1_supply_names[i];

	ret = devm_regulator_bulk_get(s5kgm1->dev,
				      ARRAY_SIZE(s5kgm1->supplies),
				      s5kgm1->supplies);
	if (ret)
		return dev_err_probe(s5kgm1->dev, ret,
				     "failed to get regulators\n");

	/* The sensor must be powered on to read the CHIP_ID register */
	ret = s5kgm1_power_on(s5kgm1->dev);
	if (ret)
		return ret;

	ret = s5kgm1_identify_sensor(s5kgm1);
	if (ret) {
		dev_err_probe(s5kgm1->dev, ret, "failed to find sensor\n");
		goto power_off;
	}

	s5kgm1->mode = &s5kgm1_supported_modes[0];
	ret = s5kgm1_init_controls(s5kgm1);
	if (ret) {
		dev_err_probe(s5kgm1->dev, ret, "failed to init controls\n");
		goto power_off;
	}

	s5kgm1->sd.state_lock = s5kgm1->ctrl_handler.lock;
	s5kgm1->sd.internal_ops = &s5kgm1_internal_ops;
	s5kgm1->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5kgm1->sd.entity.ops = &s5kgm1_subdev_entity_ops;
	s5kgm1->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5kgm1->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5kgm1->sd.entity, 1, &s5kgm1->pad);
	if (ret) {
		dev_err_probe(s5kgm1->dev, ret,
			      "failed to init media entity pads\n");
		goto v4l2_ctrl_handler_free;
	}

	ret = v4l2_subdev_init_finalize(&s5kgm1->sd);
	if (ret < 0) {
		dev_err_probe(s5kgm1->dev, ret,
			      "failed to init media entity pads\n");
		goto media_entity_cleanup;
	}

	pm_runtime_set_active(s5kgm1->dev);
	pm_runtime_enable(s5kgm1->dev);

	ret = v4l2_async_register_subdev_sensor(&s5kgm1->sd);
	if (ret < 0) {
		dev_err_probe(s5kgm1->dev, ret,
			      "failed to register V4L2 subdev\n");
		goto subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(s5kgm1->dev, 1000);
	pm_runtime_use_autosuspend(s5kgm1->dev);
	pm_runtime_idle(s5kgm1->dev);

	return 0;

subdev_cleanup:
	v4l2_subdev_cleanup(&s5kgm1->sd);
	pm_runtime_disable(s5kgm1->dev);
	pm_runtime_set_suspended(s5kgm1->dev);

media_entity_cleanup:
	media_entity_cleanup(&s5kgm1->sd.entity);

v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(s5kgm1->sd.ctrl_handler);

power_off:
	s5kgm1_power_off(s5kgm1->dev);

	return ret;
}

static void s5kgm1_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5kgm1 *s5kgm1 = to_s5kgm1(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(s5kgm1->dev);

	if (!pm_runtime_status_suspended(s5kgm1->dev)) {
		s5kgm1_power_off(s5kgm1->dev);
		pm_runtime_set_suspended(s5kgm1->dev);
	}
}

static const struct dev_pm_ops s5kgm1_pm_ops = {
	SET_RUNTIME_PM_OPS(s5kgm1_power_off, s5kgm1_power_on, NULL)
};

static const struct of_device_id s5kgm1_of_match[] = {
	{ .compatible = "samsung,s5kgm1sp" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5kgm1_of_match);

static struct i2c_driver s5kgm1_i2c_driver = {
	.driver = {
		.name = "s5kgm1",
		.pm = &s5kgm1_pm_ops,
		.of_match_table = s5kgm1_of_match,
	},
	.probe = s5kgm1_probe,
	.remove = s5kgm1_remove,
};

module_i2c_driver(s5kgm1_i2c_driver);

MODULE_DESCRIPTION("Samsung S5KGM1SP image sensor driver");
MODULE_LICENSE("GPL");
