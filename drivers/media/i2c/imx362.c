// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sony IMX362 12 MP image sensor driver
 *
 * The register tables are the ones the stock G0345D Android camera
 * library (libmmcamera_imx362.so) programs for each mode.  The sensor is
 * wired as the rear main camera on CCI master 0 / CSIPHY2 with four
 * MIPI CSI-2 data lanes and a 24 MHz MCLK.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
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

#define IMX362_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX362_CHIP_ID			0x0362

#define IMX362_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX362_MODE_STANDBY		0x00
#define IMX362_MODE_STREAMING		0x01

#define IMX362_REG_SOFTWARE_RESET	CCI_REG8(0x0103)

#define IMX362_REG_ORIENTATION		CCI_REG8(0x0101)
#define IMX362_ORIENTATION_HFLIP	BIT(0)
#define IMX362_ORIENTATION_VFLIP	BIT(1)

#define IMX362_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX362_EXPOSURE_MIN		4
#define IMX362_EXPOSURE_MARGIN		8
#define IMX362_EXPOSURE_STEP		1
#define IMX362_EXPOSURE_DEFAULT		1000

/* Sony raw analog gain code: 0 is 1x, 512 is 2x. */
#define IMX362_REG_ANALOGUE_GAIN	CCI_REG16(0x0204)
#define IMX362_ANA_GAIN_MIN		0
#define IMX362_ANA_GAIN_MAX		480
#define IMX362_ANA_GAIN_STEP		1
#define IMX362_ANA_GAIN_DEFAULT		0

/* Digital gain: 8 fractional bits, 0x100 is 1x. */
#define IMX362_REG_DGAIN_GR		CCI_REG16(0x020e)
#define IMX362_REG_DGAIN_R		CCI_REG16(0x0210)
#define IMX362_REG_DGAIN_B		CCI_REG16(0x0212)
#define IMX362_REG_DGAIN_GB		CCI_REG16(0x0214)
#define IMX362_DGTL_GAIN_MIN		0x0100
#define IMX362_DGTL_GAIN_MAX		0x0fff
#define IMX362_DGTL_GAIN_STEP		1
#define IMX362_DGTL_GAIN_DEFAULT	0x0100

#define IMX362_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define IMX362_LINE_LENGTH		0xffff
#define IMX362_VTS_MAX			0xffff

#define IMX362_MCLK_FREQ		(24 * HZ_PER_MHZ)
#define IMX362_DATA_LANES		4

/* BU63165 VCM/OIS on CCI master 0, 7-bit address 0x0e. */
#define IMX362_VCM_I2C_ADDR		0x0e
#define IMX362_VCM_OP_F0123		0xf0
#define IMX362_VCM_OP_SPECIAL		0x8c
#define IMX362_VCM_CMD_EI		0x01
#define IMX362_VCM_FW_CHUNK		9
#define IMX362_VCM_FOCUS_MIN		400
#define IMX362_VCM_FOCUS_MAX		780
#define IMX362_VCM_FOCUS_DEFAULT	531

/* Rear EEPROM (qcom,eeprom@0) factory BU63165 OIS/Hall calibration block. */
#define IMX362_EEPROM_I2C_ADDR		0x50
#define IMX362_EEPROM_OIS_CAL_BASE	0x0b3a
#define IMX362_EEPROM_OIS_CAL_LEN	42

#define IMX362_NATIVE_WIDTH		4032U
#define IMX362_NATIVE_HEIGHT		3024U
#define IMX362_PIXEL_ARRAY_LEFT		0U
#define IMX362_PIXEL_ARRAY_TOP		0U
#define IMX362_PIXEL_ARRAY_WIDTH	4032U
#define IMX362_PIXEL_ARRAY_HEIGHT	3024U

enum {
	IMX362_LINK_FREQ_573MHZ,
	IMX362_LINK_FREQ_660MHZ,
	IMX362_LINK_FREQ_1026MHZ,
};

static const s64 imx362_link_freq_menu[] = {
	573000000ULL,
	660000000ULL,
	1026000000ULL,
};

static const char * const imx362_supply_names[] = {
	"vdig",		/* Digital core power, 1.05 V */
	"vio",		/* I/O power, 1.8 V */
	"vana",		/* Analog power, 2.85 V */
	"vaf",		/* BU63165 VCM/OIS supply, 2.85 V */
};

/* Mode register tables extracted from stock libmmcamera_imx362.so. */
static const struct cci_reg_sequence imx362_4032x3024_15fps_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0220), 0x00 },
	{ CCI_REG8(0x0221), 0x11 },
	{ CCI_REG8(0x0340), 0x0c },
	{ CCI_REG8(0x0341), 0x30 },
	{ CCI_REG8(0x0342), 0x22 },
	{ CCI_REG8(0x0343), 0xf8 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x30f4), 0x02 },
	{ CCI_REG8(0x30f5), 0x80 },
	{ CCI_REG8(0x30f6), 0x00 },
	{ CCI_REG8(0x30f7), 0x14 },
	{ CCI_REG8(0x31a0), 0x00 },
	{ CCI_REG8(0x31a5), 0x01 },
	{ CCI_REG8(0x31a6), 0x00 },
	{ CCI_REG8(0x560f), 0xbe },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0b },
	{ CCI_REG8(0x034b), 0xcf },
	{ CCI_REG8(0x034c), 0x0f },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x0b },
	{ CCI_REG8(0x034f), 0xd0 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0f },
	{ CCI_REG8(0x040d), 0xc0 },
	{ CCI_REG8(0x040e), 0x0b },
	{ CCI_REG8(0x040f), 0xd0 },
	{ CCI_REG8(0x0301), 0x03 },
	{ CCI_REG8(0x0303), 0x04 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xd2 },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xdc },
	{ CCI_REG8(0x0310), 0x01 },
};

static const struct cci_reg_sequence imx362_4032x2272_30fps_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0220), 0x00 },
	{ CCI_REG8(0x0221), 0x11 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0x56 },
	{ CCI_REG8(0x0342), 0x16 },
	{ CCI_REG8(0x0343), 0xe0 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x30f4), 0x01 },
	{ CCI_REG8(0x30f5), 0xf4 },
	{ CCI_REG8(0x30f6), 0x00 },
	{ CCI_REG8(0x30f7), 0x14 },
	{ CCI_REG8(0x31a0), 0x00 },
	{ CCI_REG8(0x31a5), 0x01 },
	{ CCI_REG8(0x31a6), 0x00 },
	{ CCI_REG8(0x560f), 0xbe },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x01 },
	{ CCI_REG8(0x0347), 0x78 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0a },
	{ CCI_REG8(0x034b), 0x57 },
	{ CCI_REG8(0x034c), 0x0f },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x08 },
	{ CCI_REG8(0x034f), 0xe0 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0f },
	{ CCI_REG8(0x040d), 0xc0 },
	{ CCI_REG8(0x040e), 0x08 },
	{ CCI_REG8(0x040f), 0xe0 },
	{ CCI_REG8(0x0301), 0x03 },
	{ CCI_REG8(0x0303), 0x04 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xd2 },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x02 },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x56 },
	{ CCI_REG8(0x0310), 0x01 },
};

static const struct cci_reg_sequence imx362_1920x1080_30fps_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0220), 0x00 },
	{ CCI_REG8(0x0221), 0x11 },
	{ CCI_REG8(0x0340), 0x05 },
	{ CCI_REG8(0x0341), 0x10 },
	{ CCI_REG8(0x0342), 0x15 },
	{ CCI_REG8(0x0343), 0x18 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x30f4), 0x02 },
	{ CCI_REG8(0x30f5), 0x58 },
	{ CCI_REG8(0x30f6), 0x00 },
	{ CCI_REG8(0x30f7), 0x14 },
	{ CCI_REG8(0x31a0), 0x00 },
	{ CCI_REG8(0x31a5), 0x00 },
	{ CCI_REG8(0x31a6), 0x00 },
	{ CCI_REG8(0x560f), 0xff },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x60 },
	{ CCI_REG8(0x0346), 0x01 },
	{ CCI_REG8(0x0347), 0xb0 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0x5f },
	{ CCI_REG8(0x034a), 0x0a },
	{ CCI_REG8(0x034b), 0x1f },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0x80 },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0x38 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x07 },
	{ CCI_REG8(0x040d), 0x80 },
	{ CCI_REG8(0x040e), 0x04 },
	{ CCI_REG8(0x040f), 0x38 },
	{ CCI_REG8(0x0301), 0x03 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x69 },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xbf },
	{ CCI_REG8(0x0310), 0x01 },
};

/*
 * Full-FOV 2x2 binned 2016x1512 @ 30fps mode using verbatim stock Mode [3]
 * (0x4bf14, 60fps 2x2 binning) timing and PLL registers: 420 MHz VT-PLL,
 * 573 MHz MIPI link freq, hts=5400, 0x30f4=0x0258, with vts=2592 (2x1296)
 * for 30.007 fps (33.326 ms). Exposes 2008x1512 after DebayerCpu's 8 px
 * border, unlocking 1600x1200 and 1920x1080 @ 30fps preview/YUV.
 */
static const struct cci_reg_sequence imx362_2016x1512_30fps_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0220), 0x00 },
	{ CCI_REG8(0x0221), 0x11 },
	{ CCI_REG8(0x0340), 0x06 },
	{ CCI_REG8(0x0341), 0x14 },
	{ CCI_REG8(0x0342), 0x15 },
	{ CCI_REG8(0x0343), 0x18 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x30f4), 0x02 },
	{ CCI_REG8(0x30f5), 0x58 },
	{ CCI_REG8(0x30f6), 0x00 },
	{ CCI_REG8(0x30f7), 0x14 },
	{ CCI_REG8(0x31a0), 0x00 },
	{ CCI_REG8(0x31a5), 0x00 },
	{ CCI_REG8(0x31a6), 0x00 },
	{ CCI_REG8(0x560f), 0xff },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0b },
	{ CCI_REG8(0x034b), 0xcf },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0xe0 },
	{ CCI_REG8(0x034e), 0x05 },
	{ CCI_REG8(0x034f), 0xe8 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x07 },
	{ CCI_REG8(0x040d), 0xe0 },
	{ CCI_REG8(0x040e), 0x05 },
	{ CCI_REG8(0x040f), 0xe8 },
	{ CCI_REG8(0x0301), 0x03 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x7e },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xbf },
	{ CCI_REG8(0x0310), 0x01 },
};

static const struct cci_reg_sequence imx362_4032x3024_alt_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0220), 0x61 },
	{ CCI_REG8(0x0221), 0x11 },
	{ CCI_REG8(0x0340), 0x0c },
	{ CCI_REG8(0x0341), 0x40 },
	{ CCI_REG8(0x0342), 0x22 },
	{ CCI_REG8(0x0343), 0xe0 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x30f4), 0x02 },
	{ CCI_REG8(0x30f5), 0x80 },
	{ CCI_REG8(0x30f6), 0x00 },
	{ CCI_REG8(0x30f7), 0x14 },
	{ CCI_REG8(0x31a0), 0x00 },
	{ CCI_REG8(0x31a5), 0x01 },
	{ CCI_REG8(0x31a6), 0x00 },
	{ CCI_REG8(0x560f), 0xbe },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0b },
	{ CCI_REG8(0x034b), 0xcf },
	{ CCI_REG8(0x034c), 0x0f },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x0b },
	{ CCI_REG8(0x034f), 0xd0 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0f },
	{ CCI_REG8(0x040d), 0xc0 },
	{ CCI_REG8(0x040e), 0x0b },
	{ CCI_REG8(0x040f), 0xd0 },
	{ CCI_REG8(0x0301), 0x03 },
	{ CCI_REG8(0x0303), 0x04 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xd2 },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xdb },
	{ CCI_REG8(0x0310), 0x01 },
};

static const struct cci_reg_sequence imx362_4032x2016_15fps_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0220), 0x61 },
	{ CCI_REG8(0x0221), 0x11 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0x56 },
	{ CCI_REG8(0x0342), 0x22 },
	{ CCI_REG8(0x0343), 0xe0 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x30f4), 0x02 },
	{ CCI_REG8(0x30f5), 0x80 },
	{ CCI_REG8(0x30f6), 0x00 },
	{ CCI_REG8(0x30f7), 0x14 },
	{ CCI_REG8(0x31a0), 0x00 },
	{ CCI_REG8(0x31a5), 0x01 },
	{ CCI_REG8(0x31a6), 0x00 },
	{ CCI_REG8(0x560f), 0xbe },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x01 },
	{ CCI_REG8(0x0347), 0xf8 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x09 },
	{ CCI_REG8(0x034b), 0xd7 },
	{ CCI_REG8(0x034c), 0x0f },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x07 },
	{ CCI_REG8(0x034f), 0xe0 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0f },
	{ CCI_REG8(0x040d), 0xc0 },
	{ CCI_REG8(0x040e), 0x07 },
	{ CCI_REG8(0x040f), 0xe0 },
	{ CCI_REG8(0x0301), 0x03 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xa1 },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xbf },
	{ CCI_REG8(0x0310), 0x01 },
};

struct imx362_mode {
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

#define IMX362_MODE(_w, _h, _cw, _ch, _hts, _vts, _rate, _lf, _left, _top, _regs) \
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

/*
 * The crop rectangle is expressed in V4L2 pixel-array coordinates, covering
 * the physical sensor area that produces the (possibly binned) output.  This
 * is what userspace uses to align calibration data such as LSC grids.
 */
static const struct imx362_mode imx362_modes[] = {
	IMX362_MODE(4032, 3024, 4032, 3024, 8952, 3120, 420000000,
		    IMX362_LINK_FREQ_660MHZ, 0, 0,
		    imx362_4032x3024_15fps_regs),
	IMX362_MODE(4032, 2272, 4032, 2272, 5856, 2390, 420000000,
		    IMX362_LINK_FREQ_1026MHZ, 0, 376,
		    imx362_4032x2272_30fps_regs),
	IMX362_MODE(2016, 1512, 4032, 3024, 5400, 1556, 504000000,
		    IMX362_LINK_FREQ_573MHZ, 0, 0,
		    imx362_2016x1512_30fps_regs),
	IMX362_MODE(1920, 1080, 3840, 2160, 5400, 1296, 420000000,
		    IMX362_LINK_FREQ_573MHZ, 96, 432,
		    imx362_1920x1080_30fps_regs),
	IMX362_MODE(4032, 3024, 4032, 3024, 8928, 3136, 420000000,
		    IMX362_LINK_FREQ_660MHZ, 0, 0,
		    imx362_4032x3024_alt_regs),
	IMX362_MODE(4032, 2016, 4032, 2016, 8928, 2390, 322000000,
		    IMX362_LINK_FREQ_573MHZ, 0, 504,
		    imx362_4032x2016_15fps_regs),
};

/*
 * Indexed by the flip bits of IMX362_REG_ORIENTATION.
 *
 * The sensor outputs GRBG (row0 G R, row1 B G) at its reset orientation on
 * this board; the stock register tables do not change 0x0101.  HFLIP and
 * VFLIP swap the Bayer columns and rows respectively, so report the actual
 * pattern to userspace for every flip combination.
 */
static const u32 imx362_mbus_codes[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
};

struct imx362 {
	struct device *dev;
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;

	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *af_pwdm_gpio;
	struct gpio_desc *vaf_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(imx362_supply_names)];

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *focus;
	struct v4l2_ctrl *ois;

	const struct imx362_mode *cur_mode;
	bool vcm_initialized;
	bool vcm_failed;
	bool ois_active;
	u8 eeprom_data[8192];
	bool eeprom_valid;
};

static inline struct imx362 *to_imx362(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx362, sd);
}

static u32 imx362_mbus_code(struct imx362 *imx362)
{
	unsigned int index = 0;

	if (imx362->hflip && imx362->hflip->val)
		index |= IMX362_ORIENTATION_HFLIP;
	if (imx362->vflip && imx362->vflip->val)
		index |= IMX362_ORIENTATION_VFLIP;

	return imx362_mbus_codes[index];
}

static const struct imx362_mode *
imx362_find_mode(const struct v4l2_mbus_framefmt *fmt)
{
	return v4l2_find_nearest_size(imx362_modes, ARRAY_SIZE(imx362_modes),
				      width, height, fmt->width, fmt->height);
}

static int imx362_write_digital_gain(struct imx362 *imx362, u32 val)
{
	int ret = 0;

	cci_write(imx362->regmap, IMX362_REG_DGAIN_GR, val, &ret);
	cci_write(imx362->regmap, IMX362_REG_DGAIN_R, val, &ret);
	cci_write(imx362->regmap, IMX362_REG_DGAIN_B, val, &ret);
	cci_write(imx362->regmap, IMX362_REG_DGAIN_GB, val, &ret);

	return ret;
}

static int imx362_vcm_raw_write(struct imx362 *imx362, const u8 *buf,
				int len)
{
	struct i2c_msg msg = {
		.addr = IMX362_VCM_I2C_ADDR,
		.flags = 0,
		.len = len,
		.buf = (u8 *)buf,
	};
	int ret;

	ret = i2c_transfer(imx362->client->adapter, &msg, 1);
	if (ret != 1) {
		dev_err_ratelimited(imx362->dev,
				    "VCM write (%d bytes) failed: %d\n",
				    len, ret < 0 ? ret : -EIO);
		return ret < 0 ? ret : -EIO;
	}
	return 0;
}

/* BU63165 peripheral write: opcode 0x82, 8-bit address, LE 16-bit data. */
static int imx362_vcm_peripheral_write(struct imx362 *imx362, u8 reg, u16 val)
{
	u8 buf[4] = { 0x82, reg, val & 0xff, val >> 8 };

	return imx362_vcm_raw_write(imx362, buf, sizeof(buf));
}

/* BU63165 memory write: opcode 0x84, 8-bit address, LE 16-bit data. */
static int imx362_vcm_mem_write(struct imx362 *imx362, u8 reg, u16 val)
{
	u8 buf[4] = { 0x84, reg, val & 0xff, val >> 8 };

	return imx362_vcm_raw_write(imx362, buf, sizeof(buf));
}

/* BU63165 memory read: opcode 0x84, 8-bit address -> 16-bit BE data. */
static int imx362_vcm_mem_read(struct imx362 *imx362, u8 reg, u16 *val)
{
	u8 tx[2] = { 0x84, reg };
	u8 rx[2] = { 0, 0 };
	struct i2c_msg msgs[2] = {
		{
			.addr = IMX362_VCM_I2C_ADDR,
			.flags = 0,
			.len = sizeof(tx),
			.buf = tx,
		},
		{
			.addr = IMX362_VCM_I2C_ADDR,
			.flags = I2C_M_RD,
			.len = sizeof(rx),
			.buf = rx,
		},
	};
	int ret;

	ret = i2c_transfer(imx362->client->adapter, msgs, 2);
	if (ret != 2)
		return ret < 0 ? ret : -EIO;
	*val = ((u16)rx[0] << 8) | rx[1];
	return 0;
}

static int imx362_vcm_send_fw(struct imx362 *imx362, const char *name,
			      u8 opcode)
{
	const struct firmware *fw;
	u8 buf[1 + IMX362_VCM_FW_CHUNK];
	size_t off;
	int ret = 0;

	ret = request_firmware(&fw, name, imx362->dev);
	if (ret) {
		dev_warn(imx362->dev, "BU63165 firmware %s not found: %d\n",
			 name, ret);
		return ret;
	}

	for (off = 0; off < fw->size; off += IMX362_VCM_FW_CHUNK) {
		size_t chunk = min_t(size_t, fw->size - off,
				     IMX362_VCM_FW_CHUNK);

		buf[0] = opcode;
		memcpy(buf + 1, fw->data + off, chunk);
		ret = imx362_vcm_raw_write(imx362, buf, chunk + 1);
		if (ret) {
			dev_warn(imx362->dev,
				 "BU63165 %s download failed at %zu: %d\n",
				 name, off, ret);
			break;
		}
	}

	release_firmware(fw);

	return ret;
}

static int imx362_vcm_set_focus(struct imx362 *imx362, u32 pos);
static int imx362_power_on(struct device *dev);
static int imx362_power_off(struct device *dev);

static int imx362_vcm_power_cycle(struct imx362 *imx362)
{
	int ret;

	imx362_power_off(imx362->dev);
	fsleep(10000);
	ret = imx362_power_on(imx362->dev);
	if (!ret)
		fsleep(15000);
	return ret;
}

/*
 * Load factory BU63165 OIS/Hall calibration words from the rear camera EEPROM
 * (0x0b3a..0x0b63, matching stock libmmcamera_fudan_fm24c64d_imx362_eeprom.so
 * af_get_ois_calibration_data()).
 */
static void imx362_cache_eeprom(struct imx362 *imx362)
{
	unsigned int off;

	if (imx362->eeprom_valid)
		return;

	for (off = 0; off < sizeof(imx362->eeprom_data); off += 8) {
		u8 tx[2] = { off >> 8, off & 0xff };
		struct i2c_msg msgs[2] = {
			{
				.addr = IMX362_EEPROM_I2C_ADDR,
				.flags = 0,
				.len = sizeof(tx),
				.buf = tx,
			},
			{
				.addr = IMX362_EEPROM_I2C_ADDR,
				.flags = I2C_M_RD,
				.len = 8,
				.buf = imx362->eeprom_data + off,
			},
		};
		int ret = i2c_transfer(imx362->client->adapter, msgs, 2);

		if (ret != 2) {
			dev_warn(imx362->dev,
				 "IMX362 EEPROM dump failed at 0x%04x: %d\n",
				 off, ret < 0 ? ret : -EIO);
			return;
		}
	}
	imx362->eeprom_valid = true;
	dev_info(imx362->dev, "IMX362 cached 8192-byte rear EEPROM\n");
}

static ssize_t eeprom_read(struct file *filp, struct kobject *kobj,
			   const struct bin_attribute *attr,
			   char *buf, loff_t off, size_t count)
{
	struct device *dev = kobj_to_dev(kobj);
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx362 *imx362 = to_imx362(sd);

	if (!imx362->eeprom_valid)
		return 0;
	if (off >= sizeof(imx362->eeprom_data))
		return 0;
	if (off + count > sizeof(imx362->eeprom_data))
		count = sizeof(imx362->eeprom_data) - off;
	memcpy(buf, imx362->eeprom_data + off, count);
	return count;
}

static BIN_ATTR_RO(eeprom, 8192);

static ssize_t ois_enable_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx362 *imx362 = to_imx362(sd);

	return sysfs_emit(buf, "%d\n", imx362->ois_active ? 1 : 0);
}

static ssize_t ois_enable_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx362 *imx362 = to_imx362(sd);
	int val, ret;

	ret = kstrtoint(buf, 0, &val);
	if (ret)
		return ret;
	if (imx362->ois) {
		ret = v4l2_ctrl_s_ctrl(imx362->ois, !!val);
		if (ret)
			return ret;
	}
	return count;
}

static DEVICE_ATTR_RW(ois_enable);

static int imx362_vcm_set_ois(struct imx362 *imx362, bool enable)
{
	static const struct {
		u8 reg;
		u16 val;
	} ois_on_seq[] = {
		{ 0x7f, 0x0c0c },
		{ 0x36, 0x7ff0 }, { 0x40, 0x7ff0 }, { 0x43, 0x1482 }, { 0x1b, 0x0080 },
		{ 0xb6, 0x7ff0 }, { 0xc0, 0x7ff0 }, { 0xc3, 0x1482 }, { 0x9b, 0x0080 },
		{ 0x38, 0x222f }, { 0xb8, 0x222f }, { 0x47, 0x1aeb }, { 0xc7, 0x1aeb },
		{ 0x7f, 0x0d0d },
	};
	u16 mode_rb = 0, ois_sts = 0;
	unsigned int i;
	int ret;

	if (imx362->vcm_initialized && imx362->ois_active == enable)
		return 0;

	if (!enable) {
		ret = imx362_vcm_mem_write(imx362, 0x7f, 0x0c0c);
		if (!ret) {
			imx362->ois_active = false;
			dev_info(imx362->dev,
				 "BU63165 OIS disabled (centering 0x0c0c)\n");
		}
		return ret;
	}

	for (i = 0; i < ARRAY_SIZE(ois_on_seq); i++) {
		ret = imx362_vcm_mem_write(imx362, ois_on_seq[i].reg,
					   ois_on_seq[i].val);
		if (ret)
			return ret;
	}
	fsleep(2000);
	imx362->ois_active = true;
	imx362_vcm_mem_read(imx362, 0x7f, &mode_rb);
	imx362_vcm_mem_read(imx362, 0xf7, &ois_sts);
	dev_info(imx362->dev,
		 "BU63165 OIS enabled: 0x7f=0x%04x OIS_STS=0x%04x\n",
		 mode_rb, ois_sts);
	return 0;
}

static int imx362_vcm_load_eeprom_cal(struct imx362 *imx362)
{
	static const u16 cal_regs[17] = {
		0x8230, 0x8231, 0x8232, 0x841e, 0x849e, 0x8239,
		0x823b, 0x8406, 0x8486, 0x8446, 0x84c6, 0x840f,
		0x848f, 0x846a, 0x846b, 0x8470, 0x8472,
	};
	u8 buf[IMX362_EEPROM_OIS_CAL_LEN];
	u8 sum = 0;
	unsigned int i, off;
	int ret;

	for (off = 0; off < sizeof(buf); off += 8) {
		u16 reg = IMX362_EEPROM_OIS_CAL_BASE + off;
		u8 tx[2] = { reg >> 8, reg & 0xff };
		u16 rlen = min_t(size_t, 8, sizeof(buf) - off);
		struct i2c_msg msgs[2] = {
			{
				.addr = IMX362_EEPROM_I2C_ADDR,
				.flags = 0,
				.len = sizeof(tx),
				.buf = tx,
			},
			{
				.addr = IMX362_EEPROM_I2C_ADDR,
				.flags = I2C_M_RD,
				.len = rlen,
				.buf = buf + off,
			},
		};

		ret = i2c_transfer(imx362->client->adapter, msgs, 2);
		if (ret != 2) {
			dev_warn(imx362->dev,
				 "EEPROM OIS cal read at 0x%04x failed: %d\n",
				 reg, ret < 0 ? ret : -EIO);
			return ret < 0 ? ret : -EIO;
		}
	}

	if (buf[0] != 0x01 || buf[1] != 0x21 || buf[2] != 0x00) {
		dev_warn(imx362->dev,
			 "EEPROM OIS cal invalid header: %*ph\n", 16, buf);
		return -EINVAL;
	}

	for (i = 1; i <= 40; i++)
		sum += buf[i];
	if (sum != buf[41]) {
		dev_warn(imx362->dev,
			 "EEPROM OIS cal checksum mismatch: got 0x%02x exp 0x%02x\n",
			 buf[41], sum);
		return -EINVAL;
	}

	off = 0;
	for (i = 0; i < ARRAY_SIZE(cal_regs); i++) {
		u8 cmd[4];

		if (off == 0x1a)
			off += 4;
		cmd[0] = cal_regs[i] >> 8;
		cmd[1] = cal_regs[i] & 0xff;
		cmd[2] = buf[3 + off];
		cmd[3] = buf[3 + off + 1];
		off += 2;

		ret = imx362_vcm_raw_write(imx362, cmd, sizeof(cmd));
		if (ret) {
			dev_warn(imx362->dev,
				 "BU63165 cal write 0x%04x failed: %d\n",
				 cal_regs[i], ret);
			return ret;
		}
	}

	dev_info(imx362->dev,
		 "BU63165 loaded %zu EEPROM OIS calibration words\n",
		 ARRAY_SIZE(cal_regs));
	return 0;
}

static int imx362_vcm_init_once(struct imx362 *imx362)
{
	static const u16 vcoset0[][2] = {
		{ 0x62, 0x03bf }, { 0x63, 0x059f }, { 0x64, 0x4060 },
		{ 0x60, 0x3011 }, { 0x65, 0x0080 }, { 0x61, 0x8002 },
		{ 0x61, 0x8003 }, { 0x61, 0x8809 },
	};
	u16 ois_sts = 0, fw_ver = 0;
	bool ois_ok;
	unsigned int i;
	int ret;

	/* BU63165 clock/PLL setup (same sequence as stock OIS init). */
	for (i = 0; i < ARRAY_SIZE(vcoset0); i++) {
		ret = imx362_vcm_peripheral_write(imx362, vcoset0[i][0],
						  vcoset0[i][1]);
		if (ret)
			return ret;
		fsleep(1000);
	}

	ret = imx362_vcm_send_fw(imx362, "bu63165.prog", 0x80);
	if (ret)
		return ret;
	fsleep(2000);

	if (!imx362_vcm_mem_read(imx362, 0xf7, &ois_sts))
		imx362_vcm_mem_read(imx362, 0xf6, &fw_ver);
	ois_ok = !!(ois_sts & 0x0004);
	dev_info(imx362->dev,
		 "BU63165 prog check: OIS_STS=0x%04x (ADJ_OK=%d) FIRMVER=0x%04x\n",
		 ois_sts, ois_ok, fw_ver);

	if (ois_ok) {
		fsleep(2000);
		ret = imx362_vcm_send_fw(imx362, "bu63165.coeff", 0x88);
		if (ret)
			return ret;
		fsleep(2000);
	}

	/* Stock actuator init settings: VCOSET1 0x05 = 0x000c, 0x000d. */
	ret = imx362_vcm_peripheral_write(imx362, 0x05, 0x000c);
	if (ret)
		return ret;
	fsleep(2000);
	ret = imx362_vcm_peripheral_write(imx362, 0x05, 0x000d);
	if (ret)
		return ret;
	fsleep(30000);

	if (ois_ok) {
		u8 ei_cmd[2] = { IMX362_VCM_OP_SPECIAL, IMX362_VCM_CMD_EI };

		/* Non-fatal: cache full 8KB EEPROM and load Hall/OIS calibration. */
		imx362_cache_eeprom(imx362);
		imx362_vcm_load_eeprom_cal(imx362);

		/* Wake BU63165 onboard SPI gyroscope (PWR_MGMT_1 0x6b = 0x01) before OIS. */
		imx362_vcm_peripheral_write(imx362, 0x18, 0x000f);
		imx362_vcm_peripheral_write(imx362, 0x1b, 0x6b01);
		imx362_vcm_peripheral_write(imx362, 0x1c, 0x0000);
		fsleep(30000);

		/* Start BU63165 DSP calculation (requires CCI clock stretch). */
		ret = imx362_vcm_raw_write(imx362, ei_cmd, sizeof(ei_cmd));
		if (ret)
			return ret;
		fsleep(10000);

		imx362->ois_active = false;
		ret = imx362_vcm_set_ois(imx362, imx362->ois ? !!imx362->ois->val : true);
		if (ret)
			return ret;
	}

	return imx362_vcm_set_focus(imx362, IMX362_VCM_FOCUS_DEFAULT);
}

static int imx362_vcm_init(struct imx362 *imx362)
{
	int attempt, ret;

	for (attempt = 0; attempt < 4; attempt++) {
		ret = imx362_vcm_power_cycle(imx362);
		if (ret) {
			dev_warn(imx362->dev,
				 "BU63165 power cycle failed: %d\n", ret);
			continue;
		}
		ret = imx362_vcm_init_once(imx362);
		if (!ret) {
			imx362->vcm_initialized = true;
			imx362->vcm_failed = false;
			dev_info(imx362->dev,
				 "BU63165 VCM initialised (attempt %d)\n",
				 attempt + 1);
			return 0;
		}
		dev_warn(imx362->dev,
			 "BU63165 init attempt %d failed: %d\n",
			 attempt + 1, ret);
	}

	imx362_vcm_power_cycle(imx362);
	return ret;
}

static int imx362_vcm_set_focus(struct imx362 *imx362, u32 pos)
{
	u8 buf[5];

	pos = clamp(pos, IMX362_VCM_FOCUS_MIN, IMX362_VCM_FOCUS_MAX);
	dev_info_ratelimited(imx362->dev, "VCM focus -> %u\n", pos);

	/* Atomic ROHM I2C_OIS_F0123_wr_(0x90, 0x00, pos) mailbox write. */
	buf[0] = IMX362_VCM_OP_F0123;
	buf[1] = 0x90;
	buf[2] = 0x00;
	buf[3] = (pos >> 8) & 0xff;
	buf[4] = pos & 0xff;

	return imx362_vcm_raw_write(imx362, buf, sizeof(buf));
}

static int imx362_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx362 *imx362 = container_of(ctrl->handler, struct imx362,
					     ctrl_handler);
	struct v4l2_subdev_state *state;
	const struct v4l2_mbus_framefmt *fmt;
	int ret = 0;

	state = v4l2_subdev_get_locked_active_state(&imx362->sd);
	fmt = v4l2_subdev_state_get_format(state, 0);

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exposure_max = fmt->height + ctrl->val -
				   IMX362_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(imx362->exposure,
					       imx362->exposure->minimum,
					       exposure_max,
					       imx362->exposure->step,
					       min(imx362->exposure->default_value,
						   exposure_max));
		if (ret)
			return ret;
	}

	/* Controls are applied when streaming starts. */
	if (!pm_runtime_get_if_in_use(imx362->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(imx362->regmap, IMX362_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(imx362->regmap, IMX362_REG_ANALOGUE_GAIN,
			  ctrl->val, &ret);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		ret = imx362_write_digital_gain(imx362, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(imx362->regmap, IMX362_REG_FRAME_LENGTH,
			  fmt->height + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_write(imx362->regmap, IMX362_REG_ORIENTATION,
			  (imx362->hflip->val ? IMX362_ORIENTATION_HFLIP : 0) |
			  (imx362->vflip->val ? IMX362_ORIENTATION_VFLIP : 0),
			  &ret);
		break;
	case V4L2_CID_FOCUS_ABSOLUTE:
		/*
		 * BU63165 failures must never abort streaming: the sensor and
		 * VCM share CCI master 0, and a broken VCM bus should leave the
		 * camera usable with fixed focus instead.
		 */
		if (imx362->vcm_failed || !imx362->vcm_initialized)
			break;
		ret = imx362_vcm_set_focus(imx362, ctrl->val);
		if (ret) {
			dev_warn(imx362->dev, "BU63165 focus write failed: %d\n",
				 ret);
			imx362->vcm_initialized = false;
			imx362->vcm_failed = true;
			ret = 0;
		}
		break;
	case V4L2_CID_IMAGE_STABILIZATION:
		if (imx362->vcm_failed || !imx362->vcm_initialized)
			break;
		ret = imx362_vcm_set_ois(imx362, !!ctrl->val);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(imx362->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx362_ctrl_ops = {
	.s_ctrl = imx362_set_ctrl,
};

static int imx362_init_controls(struct imx362 *imx362)
{
	const struct imx362_mode *mode = &imx362_modes[0];
	struct v4l2_ctrl_handler *hdl = &imx362->ctrl_handler;
	const struct v4l2_ctrl_ops *ops = &imx362_ctrl_ops;
	struct v4l2_fwnode_device_properties props;
	u32 hblank, exposure_max;
	int ret;

	ret = v4l2_fwnode_device_parse(imx362->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 11);

	imx362->link_freq = v4l2_ctrl_new_int_menu(hdl, ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(imx362_link_freq_menu) - 1,
						   0, imx362_link_freq_menu);
	if (imx362->link_freq)
		imx362->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx362->pixel_rate = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_PIXEL_RATE,
					       mode->pixel_rate, mode->pixel_rate,
					       1, mode->pixel_rate);

	hblank = mode->hts_def - mode->width;
	imx362->hblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_HBLANK, hblank,
					   hblank, 1, hblank);
	if (imx362->hblank)
		imx362->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx362->vblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VBLANK,
					   mode->vts_min - mode->height,
					   IMX362_VTS_MAX - mode->height, 1,
					   mode->vts_def - mode->height);

	exposure_max = mode->vts_def - IMX362_EXPOSURE_MARGIN;
	imx362->exposure = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE,
					     IMX362_EXPOSURE_MIN, exposure_max,
					     IMX362_EXPOSURE_STEP,
					     min(IMX362_EXPOSURE_DEFAULT, exposure_max));

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX362_ANA_GAIN_MIN, IMX362_ANA_GAIN_MAX,
			  IMX362_ANA_GAIN_STEP, IMX362_ANA_GAIN_DEFAULT);

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_DIGITAL_GAIN,
			  IMX362_DGTL_GAIN_MIN, IMX362_DGTL_GAIN_MAX,
			  IMX362_DGTL_GAIN_STEP, IMX362_DGTL_GAIN_DEFAULT);

	imx362->hflip = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (imx362->hflip)
		imx362->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	imx362->vflip = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (imx362->vflip)
		imx362->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	imx362->focus = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_FOCUS_ABSOLUTE,
					  IMX362_VCM_FOCUS_MIN,
					  IMX362_VCM_FOCUS_MAX, 1,
					  IMX362_VCM_FOCUS_DEFAULT);

	imx362->ois = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_IMAGE_STABILIZATION,
					0, 1, 1, 1);

	v4l2_ctrl_new_fwnode_properties(hdl, ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	imx362->sd.ctrl_handler = hdl;

	return 0;
}

static void imx362_update_pad_format(struct imx362 *imx362,
				     const struct imx362_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = imx362_mbus_code(imx362);
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int imx362_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct imx362 *imx362 = to_imx362(sd);
	const struct imx362_mode *mode;
	int ret;

	mode = imx362_find_mode(v4l2_subdev_state_get_format(state, 0));

	ret = pm_runtime_resume_and_get(imx362->dev);
	if (ret)
		return ret;

	/*
	 * Bring up the BU63165 VCM before programming/streaming the sensor:
	 * its init may power-cycle the shared camera rails, after which the
	 * sensor still needs its software reset and register configuration.
	 */
	if (!imx362->vcm_initialized) {
		ret = imx362_vcm_init(imx362);
		if (ret) {
			dev_warn(imx362->dev, "BU63165 VCM init failed: %d\n", ret);
			imx362->vcm_initialized = false;
			imx362->vcm_failed = true;
		}
	}

	ret = cci_write(imx362->regmap, IMX362_REG_SOFTWARE_RESET, 0x01, NULL);
	if (ret)
		goto err_rpm_put;

	fsleep(10000);

	ret = cci_multi_reg_write(imx362->regmap, mode->regs,
				  mode->num_regs, NULL);
	if (ret)
		goto err_rpm_put;

	ret = __v4l2_ctrl_handler_setup(imx362->sd.ctrl_handler);
	if (ret)
		goto err_rpm_put;

	ret = cci_write(imx362->regmap, IMX362_REG_MODE_SELECT,
			IMX362_MODE_STREAMING, NULL);
	if (ret)
		goto err_rpm_put;

	/* The flips change the Bayer order. */
	__v4l2_ctrl_grab(imx362->hflip, true);
	__v4l2_ctrl_grab(imx362->vflip, true);

	return 0;

err_rpm_put:
	dev_err(imx362->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(imx362->dev);
	return ret;
}

static int imx362_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct imx362 *imx362 = to_imx362(sd);
	int ret;

	ret = cci_write(imx362->regmap, IMX362_REG_MODE_SELECT,
			IMX362_MODE_STANDBY, NULL);
	if (ret)
		dev_err(imx362->dev, "failed to stop streaming: %d\n", ret);

	__v4l2_ctrl_grab(imx362->hflip, false);
	__v4l2_ctrl_grab(imx362->vflip, false);

	pm_runtime_put_autosuspend(imx362->dev);

	return ret;
}

static int imx362_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = imx362_mbus_code(to_imx362(sd));

	return 0;
}

static int imx362_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(imx362_modes))
		return -EINVAL;

	if (fse->code != imx362_mbus_code(to_imx362(sd)))
		return -EINVAL;

	fse->min_width = imx362_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = imx362_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int imx362_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx362 *imx362 = to_imx362(sd);
	const struct imx362_mode *mode;
	u32 hblank, vblank_def, vblank_min;
	int ret;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = imx362_find_mode(&fmt->format);
	imx362_update_pad_format(imx362, mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	imx362->cur_mode = mode;

	ret = __v4l2_ctrl_modify_range(imx362->pixel_rate, mode->pixel_rate,
				       mode->pixel_rate, 1, mode->pixel_rate);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(imx362->link_freq, mode->link_freq_index);
	if (ret)
		return ret;

	vblank_def = mode->vts_def - mode->height;
	vblank_min = mode->vts_min - mode->height;
	ret = __v4l2_ctrl_modify_range(imx362->vblank, vblank_min,
				       IMX362_VTS_MAX - mode->height, 1,
				       vblank_def);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(imx362->vblank, vblank_def);
	if (ret)
		return ret;

	hblank = mode->hts_def - mode->width;
	ret = __v4l2_ctrl_modify_range(imx362->hblank, hblank, hblank, 1,
				       hblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(imx362->exposure,
				       IMX362_EXPOSURE_MIN,
				       mode->vts_def - IMX362_EXPOSURE_MARGIN,
				       IMX362_EXPOSURE_STEP,
				       min(IMX362_EXPOSURE_DEFAULT,
					   mode->vts_def - IMX362_EXPOSURE_MARGIN));

	return ret;
}

static int imx362_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = IMX362_NATIVE_WIDTH;
		sel->r.height = IMX362_NATIVE_HEIGHT;
		return 0;

	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = IMX362_PIXEL_ARRAY_LEFT;
		sel->r.top = IMX362_PIXEL_ARRAY_TOP;
		sel->r.width = IMX362_PIXEL_ARRAY_WIDTH;
		sel->r.height = IMX362_PIXEL_ARRAY_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int imx362_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = imx362_modes[0].width,
			.height = imx362_modes[0].height,
		},
	};

	return imx362_set_pad_format(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops imx362_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx362_pad_ops = {
	.enum_mbus_code = imx362_enum_mbus_code,
	.enum_frame_size = imx362_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx362_set_pad_format,
	.get_selection = imx362_get_selection,
	.enable_streams = imx362_enable_streams,
	.disable_streams = imx362_disable_streams,
};

static const struct v4l2_subdev_ops imx362_subdev_ops = {
	.video = &imx362_video_ops,
	.pad = &imx362_pad_ops,
};

static const struct media_entity_operations imx362_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static const struct v4l2_subdev_internal_ops imx362_internal_ops = {
	.init_state = imx362_init_state,
};

static int imx362_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx362 *imx362 = to_imx362(sd);
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(imx362->supplies); i++) {
		ret = regulator_enable(imx362->supplies[i].consumer);
		if (ret) {
			dev_err(dev, "failed to enable %s: %d\n",
				imx362->supplies[i].supply, ret);
			goto err_disable_supplies;
		}
		fsleep(1000);
	}

	gpiod_set_value_cansleep(imx362->reset_gpio, 0);
	fsleep(2000);

	ret = clk_prepare_enable(imx362->mclk);
	if (ret) {
		dev_err(dev, "failed to enable the clock: %d\n", ret);
		goto err_reset;
	}

	fsleep(5000);

	gpiod_set_value_cansleep(imx362->af_pwdm_gpio, 1);
	gpiod_set_value_cansleep(imx362->vaf_gpio, 1);
	fsleep(20000);

	/*
	 * Defer BU63165 initialization to enable_streams so the sensor
	 * chip-id probe completes before firmware upload and DSP startup.
	 */
	imx362->vcm_initialized = false;
	imx362->vcm_failed = false;

	return 0;

err_reset:
	gpiod_set_value_cansleep(imx362->reset_gpio, 1);
err_disable_supplies:
	while (i--)
		regulator_disable(imx362->supplies[i].consumer);

	return ret;
}

static int imx362_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx362 *imx362 = to_imx362(sd);
	unsigned int i;

	imx362->vcm_initialized = false;
	imx362->vcm_failed = true;
	imx362->ois_active = false;
	gpiod_set_value_cansleep(imx362->af_pwdm_gpio, 0);
	gpiod_set_value_cansleep(imx362->vaf_gpio, 0);

	clk_disable_unprepare(imx362->mclk);
	gpiod_set_value_cansleep(imx362->reset_gpio, 1);

	for (i = ARRAY_SIZE(imx362->supplies); i-- > 0;)
		regulator_disable(imx362->supplies[i].consumer);

	return 0;
}

static int imx362_identify(struct imx362 *imx362)
{
	u64 id;
	int ret;

	ret = cci_read(imx362->regmap, IMX362_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(imx362->dev, ret,
				     "failed to read the chip id\n");

	if (id != IMX362_CHIP_ID)
		return dev_err_probe(imx362->dev, -ENODEV,
				     "unexpected chip id %#06llx\n", id);

	return 0;
}

static int imx362_check_hwcfg(struct imx362 *imx362)
{
	struct v4l2_fwnode_endpoint ep = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *endpoint;
	unsigned long link_freq_bitmap;
	int ret;

	endpoint = fwnode_graph_get_endpoint_by_id(dev_fwnode(imx362->dev),
						   0, 0, 0);
	if (!endpoint)
		return dev_err_probe(imx362->dev, -EINVAL,
				     "missing endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep);
	fwnode_handle_put(endpoint);
	if (ret)
		return dev_err_probe(imx362->dev, ret,
				     "failed to parse the endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != IMX362_DATA_LANES) {
		ret = dev_err_probe(imx362->dev, -EINVAL,
				    "%u data lanes are not supported\n",
				    ep.bus.mipi_csi2.num_data_lanes);
		goto out_free;
	}

	ret = v4l2_link_freq_to_bitmap(imx362->dev, ep.link_frequencies,
				       ep.nr_of_link_frequencies,
				       imx362_link_freq_menu,
				       ARRAY_SIZE(imx362_link_freq_menu),
				       &link_freq_bitmap);

out_free:
	v4l2_fwnode_endpoint_free(&ep);
	return ret;
}

static int imx362_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx362 *imx362;
	unsigned long freq;
	unsigned int i;
	int ret;

	imx362 = devm_kzalloc(dev, sizeof(*imx362), GFP_KERNEL);
	if (!imx362)
		return -ENOMEM;

	imx362->dev = dev;
	imx362->client = client;
	imx362->cur_mode = &imx362_modes[0];
	v4l2_i2c_subdev_init(&imx362->sd, client, &imx362_subdev_ops);

	ret = imx362_check_hwcfg(imx362);
	if (ret)
		return ret;

	imx362->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx362->regmap))
		return dev_err_probe(dev, PTR_ERR(imx362->regmap),
				     "failed to init CCI\n");

	imx362->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(imx362->mclk))
		return dev_err_probe(dev, PTR_ERR(imx362->mclk),
				     "failed to get the clock\n");

	freq = clk_get_rate(imx362->mclk);
	if (freq != IMX362_MCLK_FREQ)
		return dev_err_probe(dev, -EINVAL,
				     "clock frequency %lu Hz is not supported\n",
				     freq);

	imx362->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(imx362->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(imx362->reset_gpio),
				     "failed to get the reset GPIO\n");

	imx362->af_pwdm_gpio = devm_gpiod_get_optional(dev, "af-pwdm",
						      GPIOD_OUT_LOW);
	if (IS_ERR(imx362->af_pwdm_gpio))
		return dev_err_probe(dev, PTR_ERR(imx362->af_pwdm_gpio),
				     "failed to get the AF power GPIO\n");

	imx362->vaf_gpio = devm_gpiod_get_optional(dev, "vaf",
						   GPIOD_OUT_LOW);
	if (IS_ERR(imx362->vaf_gpio))
		return dev_err_probe(dev, PTR_ERR(imx362->vaf_gpio),
				     "failed to get the VAF GPIO\n");

	for (i = 0; i < ARRAY_SIZE(imx362->supplies); i++)
		imx362->supplies[i].supply = imx362_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(imx362->supplies),
				      imx362->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the supplies\n");

	ret = imx362_power_on(dev);
	if (ret)
		return ret;

	ret = imx362_identify(imx362);
	if (ret)
		goto err_power_off;

	ret = imx362_init_controls(imx362);
	if (ret)
		goto err_power_off;

	imx362->sd.internal_ops = &imx362_internal_ops;
	imx362->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx362->sd.entity.ops = &imx362_entity_ops;
	imx362->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx362->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&imx362->sd.entity, 1, &imx362->pad);
	if (ret)
		goto err_free_ctrls;

	imx362->sd.state_lock = imx362->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&imx362->sd);
	if (ret)
		goto err_entity_cleanup;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&imx362->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the subdev\n");
		goto err_rpm_disable;
	}

	if (sysfs_create_bin_file(&dev->kobj, &bin_attr_eeprom))
		dev_warn(dev, "failed to create eeprom sysfs attr\n");
	if (device_create_file(dev, &dev_attr_ois_enable))
		dev_warn(dev, "failed to create ois_enable sysfs attr\n");

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

err_rpm_disable:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&imx362->sd);
err_entity_cleanup:
	media_entity_cleanup(&imx362->sd.entity);
err_free_ctrls:
	v4l2_ctrl_handler_free(&imx362->ctrl_handler);
err_power_off:
	imx362_power_off(dev);

	return ret;
}

static void imx362_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx362 *imx362 = to_imx362(sd);

	device_remove_file(imx362->dev, &dev_attr_ois_enable);
	sysfs_remove_bin_file(&imx362->dev->kobj, &bin_attr_eeprom);
	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&imx362->ctrl_handler);

	pm_runtime_disable(imx362->dev);
	if (!pm_runtime_status_suspended(imx362->dev)) {
		imx362_power_off(imx362->dev);
		pm_runtime_set_suspended(imx362->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx362_pm_ops, imx362_power_off,
				 imx362_power_on, NULL);

static const struct of_device_id imx362_of_match[] = {
	{ .compatible = "sony,imx362" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx362_of_match);

static struct i2c_driver imx362_driver = {
	.driver = {
		.name = "imx362",
		.of_match_table = imx362_of_match,
		.pm = pm_ptr(&imx362_pm_ops),
	},
	.probe = imx362_probe,
	.remove = imx362_remove,
};
module_i2c_driver(imx362_driver);

MODULE_DESCRIPTION("Sony IMX362 image sensor driver");
MODULE_LICENSE("GPL");
