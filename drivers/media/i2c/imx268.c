// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sony IMX268 8 MP front image sensor driver
 *
 * The register tables are the ones the stock G0345D Android camera
 * library (libmmcamera_imx268.so) programs for each mode.  The sensor is
 * wired as the rear main camera on CCI master 0 / CSIPHY2 with four
 * MIPI CSI-2 data lanes and a 24 MHz MCLK.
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
#include <media/v4l2-subdev.h>

#define IMX268_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX268_CHIP_ID			0x0268

#define IMX268_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX268_MODE_STANDBY		0x00
#define IMX268_MODE_STREAMING		0x01

#define IMX268_REG_SOFTWARE_RESET	CCI_REG8(0x0103)

#define IMX268_REG_ORIENTATION		CCI_REG8(0x0101)
#define IMX268_ORIENTATION_HFLIP	BIT(0)
#define IMX268_ORIENTATION_VFLIP	BIT(1)

#define IMX268_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX268_EXPOSURE_MIN		4
#define IMX268_EXPOSURE_MARGIN		8
#define IMX268_EXPOSURE_STEP		1
#define IMX268_EXPOSURE_DEFAULT		1000

/* Sony raw analog gain code: 0 is 1x, 512 is 2x. */
#define IMX268_REG_ANALOGUE_GAIN	CCI_REG16(0x0204)
#define IMX268_ANA_GAIN_MIN		0
#define IMX268_ANA_GAIN_MAX		480
#define IMX268_ANA_GAIN_STEP		1
#define IMX268_ANA_GAIN_DEFAULT		0

/* Digital gain: 8 fractional bits, 0x100 is 1x. */
#define IMX268_REG_DGAIN_GR		CCI_REG16(0x020e)
#define IMX268_REG_DGAIN_R		CCI_REG16(0x0210)
#define IMX268_REG_DGAIN_B		CCI_REG16(0x0212)
#define IMX268_REG_DGAIN_GB		CCI_REG16(0x0214)
#define IMX268_DGTL_GAIN_MIN		0x0100
#define IMX268_DGTL_GAIN_MAX		0x0fff
#define IMX268_DGTL_GAIN_STEP		1
#define IMX268_DGTL_GAIN_DEFAULT	0x0100

#define IMX268_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define IMX268_LINE_LENGTH		0xffff
#define IMX268_VTS_MAX			0xffff

#define IMX268_MCLK_FREQ		(24 * HZ_PER_MHZ)
#define IMX268_DATA_LANES		4

#define IMX268_NATIVE_WIDTH		3872U
#define IMX268_NATIVE_HEIGHT		2192U
#define IMX268_PIXEL_ARRAY_LEFT		0U
#define IMX268_PIXEL_ARRAY_TOP		0U
#define IMX268_PIXEL_ARRAY_WIDTH	3872U
#define IMX268_PIXEL_ARRAY_HEIGHT	2192U

enum {
	IMX268_LINK_FREQ_303MHZ,
	IMX268_LINK_FREQ_351MHZ,
	IMX268_LINK_FREQ_369MHZ,
};

static const s64 imx268_link_freq_menu[] = {
	303000000ULL,
	351000000ULL,
	369000000ULL,
};

static const char * const imx268_supply_names[] = {
	"vana",		/* Analog power, 2.85 V */
	"vdig",		/* Digital core power, 1.05 V */
	"vio",		/* I/O power, 1.8 V */
};

/* Mode register tables extracted from stock libmmcamera_imx268.so. */
/* Verbatim stock Mode 0 (3872x2192, 8.5 MP) from libmmcamera_imx268.so @ 0x3fee4. */
static const struct cci_reg_sequence imx268_3872x2192_30fps_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xf6 },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x02 },
	{ CCI_REG8(0x030d), 0x00 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0x00 },
	{ CCI_REG8(0x0310), 0x00 },
	{ CCI_REG8(0x0820), 0x0b },
	{ CCI_REG8(0x0821), 0x88 },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x0342), 0x10 },
	{ CCI_REG8(0x0343), 0x68 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0x48 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0x1f },
	{ CCI_REG8(0x034a), 0x08 },
	{ CCI_REG8(0x034b), 0x8f },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0f },
	{ CCI_REG8(0x040d), 0x20 },
	{ CCI_REG8(0x040e), 0x08 },
	{ CCI_REG8(0x040f), 0x90 },
	{ CCI_REG8(0x300d), 0x00 },
	{ CCI_REG8(0x034c), 0x0f },
	{ CCI_REG8(0x034d), 0x20 },
	{ CCI_REG8(0x034e), 0x08 },
	{ CCI_REG8(0x034f), 0x90 },
	{ CCI_REG8(0x0202), 0x09 },
	{ CCI_REG8(0x0203), 0x3e },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
	{ CCI_REG8(0x6568), 0x00 },
	{ CCI_REG8(0x6b11), 0x8f },
	{ CCI_REG8(0x6b12), 0xab },
	{ CCI_REG8(0x6b13), 0xaa },
	{ CCI_REG8(0x0220), 0x00 },
	{ CCI_REG8(0x0b00), 0x00 },
};

/* Verbatim stock Mode 2 (1932x1096 @ 60.04fps) from libmmcamera_imx268.so @ 0x47f04. */
static const struct cci_reg_sequence imx268_1932x1096_60fps_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xea },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x02 },
	{ CCI_REG8(0x030d), 0x00 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0x00 },
	{ CCI_REG8(0x0310), 0x00 },
	{ CCI_REG8(0x0820), 0x0a },
	{ CCI_REG8(0x0821), 0xf8 },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x0342), 0x0f },
	{ CCI_REG8(0x0343), 0xc0 },
	{ CCI_REG8(0x0340), 0x04 },
	{ CCI_REG8(0x0341), 0x88 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0x1f },
	{ CCI_REG8(0x034a), 0x08 },
	{ CCI_REG8(0x034b), 0x8f },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x12 },
	{ CCI_REG8(0x0401), 0x01 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x20 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x02 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0f },
	{ CCI_REG8(0x040d), 0x1a },
	{ CCI_REG8(0x040e), 0x04 },
	{ CCI_REG8(0x040f), 0x48 },
	{ CCI_REG8(0x300d), 0x00 },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0x8c },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0x48 },
	{ CCI_REG8(0x0202), 0x04 },
	{ CCI_REG8(0x0203), 0x7e },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
	{ CCI_REG8(0x6568), 0x00 },
	{ CCI_REG8(0x6b11), 0x8f },
	{ CCI_REG8(0x6b12), 0xab },
	{ CCI_REG8(0x6b13), 0xaa },
	{ CCI_REG8(0x0220), 0x00 },
	{ CCI_REG8(0x0b00), 0x00 },
};

static const struct cci_reg_sequence imx268_1932x1096_30fps_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xca },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x02 },
	{ CCI_REG8(0x030d), 0x00 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0x00 },
	{ CCI_REG8(0x0310), 0x00 },
	{ CCI_REG8(0x0820), 0x09 },
	{ CCI_REG8(0x0821), 0x78 },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x0342), 0x1b },
	{ CCI_REG8(0x0343), 0x48 },
	{ CCI_REG8(0x0340), 0x04 },
	{ CCI_REG8(0x0341), 0x84 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0x1f },
	{ CCI_REG8(0x034a), 0x08 },
	{ CCI_REG8(0x034b), 0x8f },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x12 },
	{ CCI_REG8(0x0401), 0x01 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x20 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x02 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0f },
	{ CCI_REG8(0x040d), 0x1a },
	{ CCI_REG8(0x040e), 0x04 },
	{ CCI_REG8(0x040f), 0x48 },
	{ CCI_REG8(0x300d), 0x00 },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0x8c },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0x48 },
	{ CCI_REG8(0x0202), 0x04 },
	{ CCI_REG8(0x0203), 0x7a },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
	{ CCI_REG8(0x6568), 0x00 },
	{ CCI_REG8(0x6b11), 0x8f },
	{ CCI_REG8(0x6b12), 0xab },
	{ CCI_REG8(0x6b13), 0xaa },
	{ CCI_REG8(0x0220), 0x00 },
	{ CCI_REG8(0x0b00), 0x00 },
};

struct imx268_mode {
	u32 width;
	u32 height;
	u32 hts_def;
	u32 vts_def;
	u32 vts_min;
	u32 pixel_rate;
	u32 link_freq_index;
	struct v4l2_rect crop;
	const struct cci_reg_sequence *regs;
	u32 num_regs;
};

#define IMX268_MODE(_w, _h, _cw, _ch, _hts, _vts, _rate, _lf, _left, _top, _regs) \
	{ \
		.width = _w, \
		.height = _h, \
		.hts_def = _hts, \
		.vts_def = _vts, \
		.vts_min = _vts, \
		.pixel_rate = _rate, \
		.link_freq_index = _lf, \
		.crop = { \
			.left = _left, \
			.top = _top, \
			.width = _cw, \
			.height = _ch, \
		}, \
		.regs = _regs, \
		.num_regs = ARRAY_SIZE(_regs), \
	}

/* Crop is in V4L2 pixel-array coordinates (2x2 binned mode covers the full array). */
static const struct imx268_mode imx268_modes[] = {
	IMX268_MODE(3872, 2192, 3872, 2192, 4200, 2376, 295200000,
		    IMX268_LINK_FREQ_369MHZ, 0, 0,
		    imx268_3872x2192_30fps_regs),
	IMX268_MODE(1932, 1096, 3872, 2192, 4032, 1160, 280800000,
		    IMX268_LINK_FREQ_351MHZ, 0, 0,
		    imx268_1932x1096_60fps_regs),
};

/*
 * Indexed by the flip bits of IMX268_REG_ORIENTATION.
 *
 * The sensor outputs GRBG (row0 G R, row1 B G) at its reset orientation on
 * this board; the stock register tables do not change 0x0101.  HFLIP and
 * VFLIP swap the Bayer columns and rows respectively, so report the actual
 * pattern to userspace for every flip combination.
 */
static const u32 imx268_mbus_codes[] = {
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,
};

struct imx268 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;

	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(imx268_supply_names)];

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;

	const struct imx268_mode *cur_mode;
};

static inline struct imx268 *to_imx268(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx268, sd);
}

static u32 imx268_mbus_code(struct imx268 *imx268)
{
	unsigned int index = 0;

	if (imx268->hflip && imx268->hflip->val)
		index |= IMX268_ORIENTATION_HFLIP;
	if (imx268->vflip && imx268->vflip->val)
		index |= IMX268_ORIENTATION_VFLIP;

	return imx268_mbus_codes[index];
}

static const struct imx268_mode *
imx268_find_mode(const struct v4l2_mbus_framefmt *fmt)
{
	return v4l2_find_nearest_size(imx268_modes, ARRAY_SIZE(imx268_modes),
				      width, height, fmt->width, fmt->height);
}

static int imx268_write_digital_gain(struct imx268 *imx268, u32 val)
{
	int ret = 0;

	cci_write(imx268->regmap, IMX268_REG_DGAIN_GR, val, &ret);
	cci_write(imx268->regmap, IMX268_REG_DGAIN_R, val, &ret);
	cci_write(imx268->regmap, IMX268_REG_DGAIN_B, val, &ret);
	cci_write(imx268->regmap, IMX268_REG_DGAIN_GB, val, &ret);

	return ret;
}

static int imx268_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx268 *imx268 = container_of(ctrl->handler, struct imx268,
					     ctrl_handler);
	struct v4l2_subdev_state *state;
	const struct v4l2_mbus_framefmt *fmt;
	int ret = 0;

	state = v4l2_subdev_get_locked_active_state(&imx268->sd);
	fmt = v4l2_subdev_state_get_format(state, 0);

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exposure_max = fmt->height + ctrl->val -
				   IMX268_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(imx268->exposure,
					       imx268->exposure->minimum,
					       exposure_max,
					       imx268->exposure->step,
					       min(imx268->exposure->default_value,
						   exposure_max));
		if (ret)
			return ret;
	}

	/* Controls are applied when streaming starts. */
	if (!pm_runtime_get_if_in_use(imx268->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(imx268->regmap, IMX268_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(imx268->regmap, IMX268_REG_ANALOGUE_GAIN,
			  ctrl->val, &ret);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		ret = imx268_write_digital_gain(imx268, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(imx268->regmap, IMX268_REG_FRAME_LENGTH,
			  fmt->height + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_write(imx268->regmap, IMX268_REG_ORIENTATION,
			  (imx268->hflip->val ? IMX268_ORIENTATION_HFLIP : 0) |
			  (imx268->vflip->val ? IMX268_ORIENTATION_VFLIP : 0),
			  &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(imx268->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx268_ctrl_ops = {
	.s_ctrl = imx268_set_ctrl,
};

static int imx268_init_controls(struct imx268 *imx268)
{
	const struct imx268_mode *mode = &imx268_modes[0];
	struct v4l2_ctrl_handler *hdl = &imx268->ctrl_handler;
	const struct v4l2_ctrl_ops *ops = &imx268_ctrl_ops;
	struct v4l2_fwnode_device_properties props;
	u32 hblank, exposure_max;
	int ret;

	ret = v4l2_fwnode_device_parse(imx268->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 10);

	imx268->link_freq = v4l2_ctrl_new_int_menu(hdl, ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(imx268_link_freq_menu) - 1,
						   mode->link_freq_index,
						   imx268_link_freq_menu);
	if (imx268->link_freq)
		imx268->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx268->pixel_rate = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_PIXEL_RATE,
					       mode->pixel_rate, mode->pixel_rate,
					       1, mode->pixel_rate);

	hblank = mode->hts_def - mode->width;
	imx268->hblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_HBLANK, hblank,
					   hblank, 1, hblank);
	if (imx268->hblank)
		imx268->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx268->vblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VBLANK,
					   mode->vts_min - mode->height,
					   IMX268_VTS_MAX - mode->height, 1,
					   mode->vts_def - mode->height);

	exposure_max = mode->vts_def - IMX268_EXPOSURE_MARGIN;
	imx268->exposure = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE,
					     IMX268_EXPOSURE_MIN, exposure_max,
					     IMX268_EXPOSURE_STEP,
					     min(IMX268_EXPOSURE_DEFAULT, exposure_max));

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX268_ANA_GAIN_MIN, IMX268_ANA_GAIN_MAX,
			  IMX268_ANA_GAIN_STEP, IMX268_ANA_GAIN_DEFAULT);

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_DIGITAL_GAIN,
			  IMX268_DGTL_GAIN_MIN, IMX268_DGTL_GAIN_MAX,
			  IMX268_DGTL_GAIN_STEP, IMX268_DGTL_GAIN_DEFAULT);

	imx268->hflip = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (imx268->hflip)
		imx268->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	imx268->vflip = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (imx268->vflip)
		imx268->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	v4l2_ctrl_new_fwnode_properties(hdl, ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	imx268->sd.ctrl_handler = hdl;

	return 0;
}

static void imx268_update_pad_format(struct imx268 *imx268,
				     const struct imx268_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = imx268_mbus_code(imx268);
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int imx268_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct imx268 *imx268 = to_imx268(sd);
	const struct imx268_mode *mode;
	int ret;

	mode = imx268_find_mode(v4l2_subdev_state_get_format(state, 0));

	ret = pm_runtime_resume_and_get(imx268->dev);
	if (ret)
		return ret;

	ret = cci_write(imx268->regmap, IMX268_REG_SOFTWARE_RESET, 0x01, NULL);
	if (ret)
		goto err_rpm_put;

	fsleep(10000);

	ret = cci_multi_reg_write(imx268->regmap, mode->regs,
				  mode->num_regs, NULL);
	if (ret)
		goto err_rpm_put;

	ret = __v4l2_ctrl_handler_setup(imx268->sd.ctrl_handler);
	if (ret)
		goto err_rpm_put;

	ret = cci_write(imx268->regmap, IMX268_REG_MODE_SELECT,
			IMX268_MODE_STREAMING, NULL);
	if (ret)
		goto err_rpm_put;

	/* The flips change the Bayer order. */
	__v4l2_ctrl_grab(imx268->hflip, true);
	__v4l2_ctrl_grab(imx268->vflip, true);

	return 0;

err_rpm_put:
	dev_err(imx268->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(imx268->dev);
	return ret;
}

static int imx268_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct imx268 *imx268 = to_imx268(sd);
	int ret;

	ret = cci_write(imx268->regmap, IMX268_REG_MODE_SELECT,
			IMX268_MODE_STANDBY, NULL);
	if (ret)
		dev_err(imx268->dev, "failed to stop streaming: %d\n", ret);

	__v4l2_ctrl_grab(imx268->hflip, false);
	__v4l2_ctrl_grab(imx268->vflip, false);

	pm_runtime_put_autosuspend(imx268->dev);

	return ret;
}

static int imx268_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = imx268_mbus_code(to_imx268(sd));

	return 0;
}

static int imx268_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(imx268_modes))
		return -EINVAL;

	if (fse->code != imx268_mbus_code(to_imx268(sd)))
		return -EINVAL;

	fse->min_width = imx268_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = imx268_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int imx268_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx268 *imx268 = to_imx268(sd);
	const struct imx268_mode *mode;
	u32 hblank, vblank_def, vblank_min;
	int ret;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = imx268_find_mode(&fmt->format);
	imx268_update_pad_format(imx268, mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	imx268->cur_mode = mode;

	ret = __v4l2_ctrl_modify_range(imx268->pixel_rate, mode->pixel_rate,
				       mode->pixel_rate, 1, mode->pixel_rate);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(imx268->link_freq, mode->link_freq_index);
	if (ret)
		return ret;

	vblank_def = mode->vts_def - mode->height;
	vblank_min = mode->vts_min - mode->height;
	ret = __v4l2_ctrl_modify_range(imx268->vblank, vblank_min,
				       IMX268_VTS_MAX - mode->height, 1,
				       vblank_def);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(imx268->vblank, vblank_def);
	if (ret)
		return ret;

	hblank = mode->hts_def - mode->width;
	ret = __v4l2_ctrl_modify_range(imx268->hblank, hblank, hblank, 1,
				       hblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(imx268->exposure,
				       IMX268_EXPOSURE_MIN,
				       mode->vts_def - IMX268_EXPOSURE_MARGIN,
				       IMX268_EXPOSURE_STEP,
				       min(IMX268_EXPOSURE_DEFAULT,
					   mode->vts_def - IMX268_EXPOSURE_MARGIN));

	return ret;
}

static int imx268_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;

	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = IMX268_NATIVE_WIDTH;
		sel->r.height = IMX268_NATIVE_HEIGHT;
		return 0;

	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = IMX268_PIXEL_ARRAY_LEFT;
		sel->r.top = IMX268_PIXEL_ARRAY_TOP;
		sel->r.width = IMX268_PIXEL_ARRAY_WIDTH;
		sel->r.height = IMX268_PIXEL_ARRAY_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int imx268_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = imx268_modes[0].width,
			.height = imx268_modes[0].height,
		},
	};

	return imx268_set_pad_format(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops imx268_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx268_pad_ops = {
	.enum_mbus_code = imx268_enum_mbus_code,
	.enum_frame_size = imx268_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx268_set_pad_format,
	.get_selection = imx268_get_selection,
	.enable_streams = imx268_enable_streams,
	.disable_streams = imx268_disable_streams,
};

static const struct v4l2_subdev_ops imx268_subdev_ops = {
	.video = &imx268_video_ops,
	.pad = &imx268_pad_ops,
};

static const struct media_entity_operations imx268_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static const struct v4l2_subdev_internal_ops imx268_internal_ops = {
	.init_state = imx268_init_state,
};

static int imx268_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx268 *imx268 = to_imx268(sd);
	unsigned int i;
	int ret;

	/*
	 * Match stock libmmcamera_imx268 power sequence: VANA, VDIG, VIO,
	 * 24 MHz MCLK, then release STANDBY (active high on this board).
	 */
	for (i = 0; i < ARRAY_SIZE(imx268->supplies); i++) {
		ret = regulator_enable(imx268->supplies[i].consumer);
		if (ret) {
			dev_err(dev, "failed to enable %s: %d\n",
				imx268->supplies[i].supply, ret);
			goto err_disable_supplies;
		}
		fsleep(1000);
	}

	ret = clk_prepare_enable(imx268->mclk);
	if (ret) {
		dev_err(dev, "failed to enable the clock: %d\n", ret);
		goto err_disable_supplies;
	}

	fsleep(1000);
	gpiod_set_value_cansleep(imx268->reset_gpio, 1);
	fsleep(2000);

	return 0;

err_disable_supplies:
	while (i--)
		regulator_disable(imx268->supplies[i].consumer);

	return ret;
}

static int imx268_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx268 *imx268 = to_imx268(sd);
	unsigned int i;

	gpiod_set_value_cansleep(imx268->reset_gpio, 0);
	clk_disable_unprepare(imx268->mclk);

	for (i = ARRAY_SIZE(imx268->supplies); i-- > 0;)
		regulator_disable(imx268->supplies[i].consumer);

	return 0;
}

static int imx268_identify(struct imx268 *imx268)
{
	u64 id;
	int ret;

	ret = cci_read(imx268->regmap, IMX268_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(imx268->dev, ret,
				     "failed to read the chip id\n");

	if (id != IMX268_CHIP_ID)
		return dev_err_probe(imx268->dev, -ENODEV,
				     "unexpected chip id %#06llx\n", id);

	dev_info(imx268->dev, "IMX268 detected (chip id %#06llx)\n", id);

	return 0;
}

static int imx268_check_hwcfg(struct imx268 *imx268)
{
	struct v4l2_fwnode_endpoint ep = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *endpoint;
	unsigned long link_freq_bitmap;
	int ret;

	endpoint = fwnode_graph_get_endpoint_by_id(dev_fwnode(imx268->dev),
						   0, 0, 0);
	if (!endpoint)
		return dev_err_probe(imx268->dev, -EINVAL,
				     "missing endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep);
	fwnode_handle_put(endpoint);
	if (ret)
		return dev_err_probe(imx268->dev, ret,
				     "failed to parse the endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != IMX268_DATA_LANES) {
		ret = dev_err_probe(imx268->dev, -EINVAL,
				    "%u data lanes are not supported\n",
				    ep.bus.mipi_csi2.num_data_lanes);
		goto out_free;
	}

	ret = v4l2_link_freq_to_bitmap(imx268->dev, ep.link_frequencies,
				       ep.nr_of_link_frequencies,
				       imx268_link_freq_menu,
				       ARRAY_SIZE(imx268_link_freq_menu),
				       &link_freq_bitmap);

out_free:
	v4l2_fwnode_endpoint_free(&ep);
	return ret;
}

static int imx268_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx268 *imx268;
	unsigned long freq;
	unsigned int i;
	int ret;

	imx268 = devm_kzalloc(dev, sizeof(*imx268), GFP_KERNEL);
	if (!imx268)
		return -ENOMEM;

	imx268->dev = dev;
	imx268->cur_mode = &imx268_modes[0];
	v4l2_i2c_subdev_init(&imx268->sd, client, &imx268_subdev_ops);

	ret = imx268_check_hwcfg(imx268);
	if (ret)
		return ret;

	imx268->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx268->regmap))
		return dev_err_probe(dev, PTR_ERR(imx268->regmap),
				     "failed to init CCI\n");

	imx268->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(imx268->mclk))
		return dev_err_probe(dev, PTR_ERR(imx268->mclk),
				     "failed to get the clock\n");

	freq = clk_get_rate(imx268->mclk);
	if (freq != IMX268_MCLK_FREQ)
		return dev_err_probe(dev, -EINVAL,
				     "clock frequency %lu Hz is not supported\n",
				     freq);

	imx268->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_LOW);
	if (IS_ERR(imx268->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(imx268->reset_gpio),
				     "failed to get the reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(imx268->supplies); i++)
		imx268->supplies[i].supply = imx268_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(imx268->supplies),
				      imx268->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the supplies\n");

	ret = imx268_power_on(dev);
	if (ret)
		return ret;

	ret = imx268_identify(imx268);
	if (ret)
		goto err_power_off;

	ret = imx268_init_controls(imx268);
	if (ret)
		goto err_power_off;

	imx268->sd.internal_ops = &imx268_internal_ops;
	imx268->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx268->sd.entity.ops = &imx268_entity_ops;
	imx268->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx268->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&imx268->sd.entity, 1, &imx268->pad);
	if (ret)
		goto err_free_ctrls;

	imx268->sd.state_lock = imx268->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&imx268->sd);
	if (ret)
		goto err_entity_cleanup;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&imx268->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the subdev\n");
		goto err_rpm_disable;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

err_rpm_disable:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&imx268->sd);
err_entity_cleanup:
	media_entity_cleanup(&imx268->sd.entity);
err_free_ctrls:
	v4l2_ctrl_handler_free(&imx268->ctrl_handler);
err_power_off:
	imx268_power_off(dev);

	return ret;
}

static void imx268_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx268 *imx268 = to_imx268(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&imx268->ctrl_handler);

	pm_runtime_disable(imx268->dev);
	if (!pm_runtime_status_suspended(imx268->dev)) {
		imx268_power_off(imx268->dev);
		pm_runtime_set_suspended(imx268->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx268_pm_ops, imx268_power_off,
				 imx268_power_on, NULL);

static const struct of_device_id imx268_of_match[] = {
	{ .compatible = "sony,imx268" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx268_of_match);

static struct i2c_driver imx268_driver = {
	.driver = {
		.name = "imx268",
		.of_match_table = imx268_of_match,
		.pm = pm_ptr(&imx268_pm_ops),
	},
	.probe = imx268_probe,
	.remove = imx268_remove,
};
module_i2c_driver(imx268_driver);

MODULE_DESCRIPTION("Sony IMX268 image sensor driver");
MODULE_LICENSE("GPL");
