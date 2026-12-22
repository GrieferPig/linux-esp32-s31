// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the GalaxyCore GC02M1 2 MP image sensor (1600x1200, RAW10, one
 * MIPI CSI-2 lane).
 *
 * The register settings come from the GPL imgsensor driver in Amazon's
 * kernel for the Fire HD 8 Plus (gc02m1mipi_raw_cxt_rear). The sensor
 * addresses 8-bit registers in pages selected by register 0xfe.
 */
#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define GC02M1_REG_PAGE		CCI_REG8(0xfe)
#define GC02M1_REG_CHIP_ID_H	CCI_REG8(0xf0)
#define GC02M1_REG_CHIP_ID_L	CCI_REG8(0xf1)
#define GC02M1_CHIP_ID		0x02e0

/* Page 0 */
#define GC02M1_REG_EXPOSURE_H	CCI_REG8(0x03)
#define GC02M1_REG_EXPOSURE_L	CCI_REG8(0x04)
#define GC02M1_REG_VTS_H	CCI_REG8(0x41)
#define GC02M1_REG_VTS_L	CCI_REG8(0x42)
#define GC02M1_REG_AGAIN_IDX	CCI_REG8(0xb6)
#define GC02M1_REG_DGAIN_H	CCI_REG8(0xb1)
#define GC02M1_REG_DGAIN_L	CCI_REG8(0xb2)
#define GC02M1_REG_OUTPUT	CCI_REG8(0x3e)
#define GC02M1_OUTPUT_ON	0x90
#define GC02M1_OUTPUT_OFF	0x00

/* Page 1 */
#define GC02M1_REG_TEST_PATTERN	CCI_REG8(0x8c)
#define GC02M1_TEST_PATTERN_OFF	0x10
#define GC02M1_TEST_PATTERN_ON	0x11

#define GC02M1_WIDTH		1600
#define GC02M1_HEIGHT		1200
/* Line and frame length of the stock 30 fps mode, in pixel clocks and lines */
#define GC02M1_HTS		2192
#define GC02M1_VTS_DEF		1276
#define GC02M1_VTS_MAX		0x3fff
#define GC02M1_EXPOSURE_MARGIN	16
#define GC02M1_EXPOSURE_MIN	4
#define GC02M1_EXPOSURE_DEF	0x047d

#define GC02M1_GAIN_UNIT	1024
#define GC02M1_GAIN_MAX		(12 * GC02M1_GAIN_UNIT)

/*
 * The stock driver times the mode with an 84 MHz pixel clock: 2192 x 1276
 * at 30 fps. One lane carrying 10-bit pixels at that rate runs at 840 Mb/s,
 * a 420 MHz link frequency.
 */
#define GC02M1_PIXEL_RATE	84000000
#define GC02M1_LINK_FREQ	420000000
#define GC02M1_MCLK_FREQ	(24 * HZ_PER_MHZ)
#define GC02M1_MBUS_CODE	MEDIA_BUS_FMT_SRGGB10_1X10

static const s64 gc02m1_link_freqs[] = {
	GC02M1_LINK_FREQ,
};

static const char *const gc02m1_test_pattern_menu[] = {
	"Disabled",
	"Color Bars",
};

static const char *const gc02m1_supply_names[] = {
	"dovdd",	/* 1.8 V I/O */
	"dvdd",		/* 1.8 V core */
	"avdd",		/* 2.8 V analog */
};

/* Analog gain steps (register 0xb6) and their gains, 1024 = 1x */
static const u16 gc02m1_again_steps[] = {
	1024, 1536, 2035, 2519, 3165, 3626, 4147, 4593,
	5095, 5697, 6270, 6714, 7210, 7686, 8214, 10337,
};

static const struct cci_reg_sequence gc02m1_init_regs[] = {
	/* system */
	{ CCI_REG8(0xfc), 0x01 },
	{ CCI_REG8(0xf4), 0x41 },
	{ CCI_REG8(0xf5), 0xc0 },
	{ CCI_REG8(0xf6), 0x44 },
	{ CCI_REG8(0xf8), 0x38 },
	{ CCI_REG8(0xf9), 0x82 },
	{ CCI_REG8(0xfa), 0x00 },
	{ CCI_REG8(0xfd), 0x80 },
	{ CCI_REG8(0xfc), 0x81 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0x0b },
	{ CCI_REG8(0xf7), 0x01 },
	{ CCI_REG8(0xfc), 0x80 },
	{ CCI_REG8(0xfc), 0x80 },
	{ CCI_REG8(0xfc), 0x80 },
	{ CCI_REG8(0xfc), 0x8e },
	/* CISCTL */
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x87), 0x09 },
	{ CCI_REG8(0xee), 0x72 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x90 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x90), 0x00 },
	{ CCI_REG8(0x03), 0x04 },
	{ CCI_REG8(0x04), 0x7d },
	{ CCI_REG8(0x41), 0x04 },
	{ CCI_REG8(0x42), 0xf4 },
	{ CCI_REG8(0x05), 0x04 },
	{ CCI_REG8(0x06), 0x48 },
	{ CCI_REG8(0x07), 0x00 },
	{ CCI_REG8(0x08), 0x18 },
	{ CCI_REG8(0x9d), 0x18 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x02 },
	{ CCI_REG8(0x0d), 0x04 },
	{ CCI_REG8(0x0e), 0xbc },
	{ CCI_REG8(0x17), 0x80 },
	{ CCI_REG8(0x19), 0x04 },
	{ CCI_REG8(0x24), 0x00 },
	{ CCI_REG8(0x56), 0x20 },
	{ CCI_REG8(0x5b), 0x00 },
	{ CCI_REG8(0x5e), 0x01 },
	/* analog Register width */
	{ CCI_REG8(0x21), 0x3c },
	{ CCI_REG8(0x44), 0x20 },
	{ CCI_REG8(0xcc), 0x01 },
	/* analog mode */
	{ CCI_REG8(0x1a), 0x04 },
	{ CCI_REG8(0x1f), 0x11 },
	{ CCI_REG8(0x27), 0x30 },
	{ CCI_REG8(0x2b), 0x00 },
	{ CCI_REG8(0x33), 0x00 },
	{ CCI_REG8(0x53), 0x90 },
	{ CCI_REG8(0xe6), 0x50 },
	/* analog voltage */
	{ CCI_REG8(0x39), 0x07 },
	{ CCI_REG8(0x43), 0x04 },
	{ CCI_REG8(0x46), 0x2a },
	{ CCI_REG8(0x7c), 0xa0 },
	{ CCI_REG8(0xd0), 0xbe },
	{ CCI_REG8(0xd1), 0x60 },
	{ CCI_REG8(0xd2), 0x40 },
	{ CCI_REG8(0xd3), 0xf3 },
	{ CCI_REG8(0xde), 0x1d },
	/* analog current */
	{ CCI_REG8(0xcd), 0x05 },
	{ CCI_REG8(0xce), 0x6f },
	/* CISCTL RESET */
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x04 },
	{ CCI_REG8(0xe0), 0x01 },
	{ CCI_REG8(0xfe), 0x00 },
	/* ISP */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x53), 0x44 },
	{ CCI_REG8(0x87), 0x53 },
	{ CCI_REG8(0x89), 0x03 },
	/* Gain */
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xb0), 0x74 },
	{ CCI_REG8(0xb1), 0x04 },
	{ CCI_REG8(0xb2), 0x00 },
	{ CCI_REG8(0xb6), 0x00 },
	{ CCI_REG8(0xfe), 0x04 },
	{ CCI_REG8(0xd8), 0x00 },
	{ CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x60 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0xc0 },
	{ CCI_REG8(0xc0), 0x2a },
	{ CCI_REG8(0xc0), 0x80 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0xa0 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x90 },
	{ CCI_REG8(0xc0), 0x19 },
	{ CCI_REG8(0xc0), 0xc0 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0xd0 },
	{ CCI_REG8(0xc0), 0x2f },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x90 },
	{ CCI_REG8(0xc0), 0x39 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x20 },
	{ CCI_REG8(0xc0), 0x04 },
	{ CCI_REG8(0xc0), 0x20 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x0f },
	{ CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x1a },
	{ CCI_REG8(0xc0), 0x60 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x20 },
	{ CCI_REG8(0xc0), 0x25 },
	{ CCI_REG8(0xc0), 0x80 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xa0 },
	{ CCI_REG8(0xc0), 0x2c },
	{ CCI_REG8(0xc0), 0xa0 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x32 },
	{ CCI_REG8(0xc0), 0xc0 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x20 },
	{ CCI_REG8(0xc0), 0x38 },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x60 },
	{ CCI_REG8(0xc0), 0x3c },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x02 },
	{ CCI_REG8(0xc0), 0xa0 },
	{ CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0x80 },
	{ CCI_REG8(0xc0), 0x02 },
	{ CCI_REG8(0xc0), 0x18 },
	{ CCI_REG8(0xc0), 0x5c },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x9f), 0x10 },
	/* BLK */
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x26), 0x20 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x40), 0x22 },
	{ CCI_REG8(0x46), 0x7f },
	{ CCI_REG8(0x49), 0x0f },
	{ CCI_REG8(0x4a), 0xf0 },
	{ CCI_REG8(0xfe), 0x04 },
	{ CCI_REG8(0x14), 0x80 },
	{ CCI_REG8(0x15), 0x80 },
	{ CCI_REG8(0x16), 0x80 },
	{ CCI_REG8(0x17), 0x80 },
	/* ant _blooming */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x41), 0x20 },
	{ CCI_REG8(0x4c), 0x00 },
	{ CCI_REG8(0x4d), 0x0c },
	{ CCI_REG8(0x44), 0x08 },
	{ CCI_REG8(0x48), 0x03 },
	/* Window 1600X1200 */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x90), 0x01 },
	{ CCI_REG8(0x91), 0x00 },
	{ CCI_REG8(0x92), 0x06 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x94), 0x06 },
	{ CCI_REG8(0x95), 0x04 },
	{ CCI_REG8(0x96), 0xb0 },
	{ CCI_REG8(0x97), 0x06 },
	{ CCI_REG8(0x98), 0x40 },
	/* mipi */
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0x23 },
	{ CCI_REG8(0x03), 0xce },
	{ CCI_REG8(0x04), 0x48 },
	{ CCI_REG8(0x15), 0x00 },
	{ CCI_REG8(0x21), 0x10 },
	{ CCI_REG8(0x22), 0x05 },
	{ CCI_REG8(0x23), 0x20 },
	{ CCI_REG8(0x25), 0x20 },
	{ CCI_REG8(0x26), 0x08 },
	{ CCI_REG8(0x29), 0x06 },
	{ CCI_REG8(0x2a), 0x0a },
	{ CCI_REG8(0x2b), 0x08 },
	/* out */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	/* output: enabled by gc02m1_enable_streams() */
};

struct gc02m1 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc02m1_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
};

static inline struct gc02m1 *to_gc02m1(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc02m1, sd);
}

static int gc02m1_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc02m1 *gc02m1 = to_gc02m1(sd);
	int ret;

	/* The stock power sequence: MCLK, reset, DOVDD, DVDD, AVDD, release */
	ret = clk_prepare_enable(gc02m1->mclk);
	if (ret) {
		dev_err(dev, "failed to enable MCLK: %d\n", ret);
		return ret;
	}

	gpiod_set_value_cansleep(gc02m1->reset_gpio, 1);
	fsleep(5000);

	ret = regulator_enable(gc02m1->supplies[0].consumer);
	if (ret)
		goto err_clk;
	fsleep(1000);
	ret = regulator_enable(gc02m1->supplies[1].consumer);
	if (ret)
		goto err_dovdd;
	fsleep(5000);
	ret = regulator_enable(gc02m1->supplies[2].consumer);
	if (ret)
		goto err_dvdd;
	fsleep(2000);

	gpiod_set_value_cansleep(gc02m1->reset_gpio, 0);
	fsleep(5000);

	return 0;

err_dvdd:
	regulator_disable(gc02m1->supplies[1].consumer);
err_dovdd:
	regulator_disable(gc02m1->supplies[0].consumer);
err_clk:
	clk_disable_unprepare(gc02m1->mclk);
	dev_err(dev, "failed to enable regulators: %d\n", ret);
	return ret;
}

static int gc02m1_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc02m1 *gc02m1 = to_gc02m1(sd);

	gpiod_set_value_cansleep(gc02m1->reset_gpio, 1);
	regulator_disable(gc02m1->supplies[2].consumer);
	regulator_disable(gc02m1->supplies[1].consumer);
	regulator_disable(gc02m1->supplies[0].consumer);
	clk_disable_unprepare(gc02m1->mclk);

	return 0;
}

static int gc02m1_write_page0(struct gc02m1 *gc02m1, u32 reg_h, u32 reg_l,
			      u32 val, u32 high_mask)
{
	int ret = 0;

	cci_write(gc02m1->regmap, GC02M1_REG_PAGE, 0, &ret);
	cci_write(gc02m1->regmap, reg_h, (val >> 8) & high_mask, &ret);
	cci_write(gc02m1->regmap, reg_l, val & 0xff, &ret);

	return ret;
}

static int gc02m1_set_gain(struct gc02m1 *gc02m1, u32 gain)
{
	unsigned int i = ARRAY_SIZE(gc02m1_again_steps) - 1;
	u32 dgain;
	int ret = 0;

	while (i > 0 && gain < gc02m1_again_steps[i])
		i--;

	/* The digital gain makes up the rest, in 1/1024 steps */
	dgain = gain * GC02M1_GAIN_UNIT / gc02m1_again_steps[i];

	cci_write(gc02m1->regmap, GC02M1_REG_PAGE, 0, &ret);
	cci_write(gc02m1->regmap, GC02M1_REG_AGAIN_IDX, i, &ret);
	cci_write(gc02m1->regmap, GC02M1_REG_DGAIN_H, (dgain >> 8) & 0x1f, &ret);
	cci_write(gc02m1->regmap, GC02M1_REG_DGAIN_L, dgain & 0xff, &ret);

	return ret;
}

static int gc02m1_set_test_pattern(struct gc02m1 *gc02m1, u32 pattern)
{
	int ret = 0;

	cci_write(gc02m1->regmap, GC02M1_REG_PAGE, 1, &ret);
	cci_write(gc02m1->regmap, GC02M1_REG_TEST_PATTERN,
		  pattern ? GC02M1_TEST_PATTERN_ON : GC02M1_TEST_PATTERN_OFF,
		  &ret);
	cci_write(gc02m1->regmap, GC02M1_REG_PAGE, 0, &ret);

	return ret;
}

static int gc02m1_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc02m1 *gc02m1 = container_of(ctrl->handler, struct gc02m1,
					     ctrls);
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exposure_max = GC02M1_HEIGHT + ctrl->val -
				   GC02M1_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(gc02m1->exposure,
					       gc02m1->exposure->minimum,
					       exposure_max,
					       gc02m1->exposure->step,
					       min_t(s64, gc02m1->exposure->val,
						     exposure_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(gc02m1->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = gc02m1_write_page0(gc02m1, GC02M1_REG_EXPOSURE_H,
					 GC02M1_REG_EXPOSURE_L, ctrl->val, 0x3f);
		break;
	case V4L2_CID_VBLANK:
		ret = gc02m1_write_page0(gc02m1, GC02M1_REG_VTS_H,
					 GC02M1_REG_VTS_L,
					 GC02M1_HEIGHT + ctrl->val, 0x3f);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc02m1_set_gain(gc02m1, ctrl->val);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = gc02m1_set_test_pattern(gc02m1, ctrl->val);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(gc02m1->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc02m1_ctrl_ops = {
	.s_ctrl = gc02m1_set_ctrl,
};

static int gc02m1_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct gc02m1 *gc02m1 = to_gc02m1(sd);
	int ret;

	ret = pm_runtime_resume_and_get(gc02m1->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(gc02m1->regmap, gc02m1_init_regs,
				  ARRAY_SIZE(gc02m1_init_regs), NULL);
	if (ret)
		goto err_rpm_put;

	ret = __v4l2_ctrl_handler_setup(&gc02m1->ctrls);
	if (ret)
		goto err_rpm_put;

	ret = 0;
	cci_write(gc02m1->regmap, GC02M1_REG_PAGE, 0, &ret);
	cci_write(gc02m1->regmap, GC02M1_REG_OUTPUT, GC02M1_OUTPUT_ON, &ret);
	if (ret)
		goto err_rpm_put;

	return 0;

err_rpm_put:
	pm_runtime_put(gc02m1->dev);
	return ret;
}

static int gc02m1_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc02m1 *gc02m1 = to_gc02m1(sd);
	int ret = 0;

	cci_write(gc02m1->regmap, GC02M1_REG_PAGE, 0, &ret);
	cci_write(gc02m1->regmap, GC02M1_REG_OUTPUT, GC02M1_OUTPUT_OFF, &ret);
	if (ret)
		dev_err(gc02m1->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put(gc02m1->dev);

	return ret;
}

static void gc02m1_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = GC02M1_WIDTH;
	fmt->height = GC02M1_HEIGHT;
	fmt->code = GC02M1_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc02m1_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = GC02M1_MBUS_CODE;

	return 0;
}

static int gc02m1_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index > 0 || fse->code != GC02M1_MBUS_CODE)
		return -EINVAL;

	fse->min_width = GC02M1_WIDTH;
	fse->max_width = GC02M1_WIDTH;
	fse->min_height = GC02M1_HEIGHT;
	fse->max_height = GC02M1_HEIGHT;

	return 0;
}

static int gc02m1_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* A single mode */
	gc02m1_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int gc02m1_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = GC02M1_WIDTH;
		sel->r.height = GC02M1_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int gc02m1_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	gc02m1_fill_format(v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops gc02m1_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc02m1_pad_ops = {
	.enum_mbus_code = gc02m1_enum_mbus_code,
	.enum_frame_size = gc02m1_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc02m1_set_fmt,
	.get_selection = gc02m1_get_selection,
	.enable_streams = gc02m1_enable_streams,
	.disable_streams = gc02m1_disable_streams,
};

static const struct v4l2_subdev_ops gc02m1_subdev_ops = {
	.video = &gc02m1_video_ops,
	.pad = &gc02m1_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc02m1_internal_ops = {
	.init_state = gc02m1_init_state,
};

static int gc02m1_identify(struct gc02m1 *gc02m1)
{
	u64 hi, lo;
	int ret = 0;

	cci_read(gc02m1->regmap, GC02M1_REG_CHIP_ID_H, &hi, &ret);
	cci_read(gc02m1->regmap, GC02M1_REG_CHIP_ID_L, &lo, &ret);
	if (ret)
		return dev_err_probe(gc02m1->dev, ret,
				     "failed to read the chip ID\n");

	if ((hi << 8 | lo) != GC02M1_CHIP_ID)
		return dev_err_probe(gc02m1->dev, -ENODEV,
				     "chip ID 0x%04llx, expected 0x%04x\n",
				     hi << 8 | lo, GC02M1_CHIP_ID);

	dev_info(gc02m1->dev, "GC02M1 found\n");

	return 0;
}

static int gc02m1_check_endpoint(struct device *dev)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *ep;
	unsigned long link_freq_bitmap;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!ep)
		return dev_err_probe(dev, -EINVAL, "endpoint node not found\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse the endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != 1) {
		ret = dev_err_probe(dev, -EINVAL, "one data lane required\n");
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       gc02m1_link_freqs,
				       ARRAY_SIZE(gc02m1_link_freqs),
				       &link_freq_bitmap);
out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int gc02m1_init_controls(struct gc02m1 *gc02m1)
{
	struct v4l2_ctrl_handler *hdl = &gc02m1->ctrls;
	const struct v4l2_ctrl_ops *ops = &gc02m1_ctrl_ops;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	ctrl = v4l2_ctrl_new_int_menu(hdl, ops, V4L2_CID_LINK_FREQ, 0, 0,
				      gc02m1_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_PIXEL_RATE, GC02M1_PIXEL_RATE,
			  GC02M1_PIXEL_RATE, 1, GC02M1_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_HBLANK,
				 GC02M1_HTS - GC02M1_WIDTH,
				 GC02M1_HTS - GC02M1_WIDTH, 1,
				 GC02M1_HTS - GC02M1_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc02m1->vblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VBLANK,
					   GC02M1_VTS_DEF - GC02M1_HEIGHT,
					   GC02M1_VTS_MAX - GC02M1_HEIGHT, 1,
					   GC02M1_VTS_DEF - GC02M1_HEIGHT);

	gc02m1->exposure = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE,
					     GC02M1_EXPOSURE_MIN,
					     GC02M1_VTS_DEF -
					     GC02M1_EXPOSURE_MARGIN, 1,
					     GC02M1_EXPOSURE_DEF);

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_ANALOGUE_GAIN, GC02M1_GAIN_UNIT,
			  GC02M1_GAIN_MAX, 1, GC02M1_GAIN_UNIT);

	v4l2_ctrl_new_std_menu_items(hdl, ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(gc02m1_test_pattern_menu) - 1,
				     0, 0, gc02m1_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(gc02m1->dev, &props);
	if (ret)
		goto err_free;

	v4l2_ctrl_new_fwnode_properties(hdl, ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	gc02m1->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static int gc02m1_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc02m1 *gc02m1;
	unsigned int i;
	int ret;

	gc02m1 = devm_kzalloc(dev, sizeof(*gc02m1), GFP_KERNEL);
	if (!gc02m1)
		return -ENOMEM;

	gc02m1->dev = dev;

	ret = gc02m1_check_endpoint(dev);
	if (ret)
		return ret;

	gc02m1->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(gc02m1->regmap))
		return dev_err_probe(dev, PTR_ERR(gc02m1->regmap),
				     "failed to init CCI\n");

	gc02m1->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(gc02m1->mclk))
		return dev_err_probe(dev, PTR_ERR(gc02m1->mclk),
				     "failed to get MCLK\n");
	if (clk_get_rate(gc02m1->mclk) != GC02M1_MCLK_FREQ)
		return dev_err_probe(dev, -EINVAL, "MCLK at %lu Hz, need %lu\n",
				     clk_get_rate(gc02m1->mclk),
				     GC02M1_MCLK_FREQ);

	for (i = 0; i < ARRAY_SIZE(gc02m1_supply_names); i++)
		gc02m1->supplies[i].supply = gc02m1_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(gc02m1_supply_names),
				      gc02m1->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	gc02m1->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gc02m1->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gc02m1->reset_gpio),
				     "failed to get the reset GPIO\n");

	v4l2_i2c_subdev_init(&gc02m1->sd, client, &gc02m1_subdev_ops);
	gc02m1->sd.internal_ops = &gc02m1_internal_ops;

	ret = gc02m1_power_on(dev);
	if (ret)
		return ret;

	ret = gc02m1_identify(gc02m1);
	if (ret)
		goto err_power_off;

	ret = gc02m1_init_controls(gc02m1);
	if (ret)
		goto err_power_off;

	gc02m1->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc02m1->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gc02m1->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&gc02m1->sd.entity, 1, &gc02m1->pad);
	if (ret)
		goto err_ctrls;

	gc02m1->sd.state_lock = gc02m1->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&gc02m1->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	ret = v4l2_async_register_subdev_sensor(&gc02m1->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the subdev\n");
		goto err_rpm;
	}

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&gc02m1->sd);
err_entity:
	media_entity_cleanup(&gc02m1->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&gc02m1->ctrls);
err_power_off:
	gc02m1_power_off(dev);
	return ret;
}

static void gc02m1_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc02m1 *gc02m1 = to_gc02m1(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gc02m1->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc02m1_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc02m1_pm_ops, gc02m1_power_off,
				 gc02m1_power_on, NULL);

static const struct of_device_id gc02m1_of_match[] = {
	{ .compatible = "galaxycore,gc02m1" },
	{ }
};
MODULE_DEVICE_TABLE(of, gc02m1_of_match);

static struct i2c_driver gc02m1_i2c_driver = {
	.driver = {
		.name = "gc02m1",
		.of_match_table = gc02m1_of_match,
		.pm = pm_ptr(&gc02m1_pm_ops),
	},
	.probe = gc02m1_probe,
	.remove = gc02m1_remove,
};
module_i2c_driver(gc02m1_i2c_driver);

MODULE_DESCRIPTION("GalaxyCore GC02M1 image sensor driver");
MODULE_LICENSE("GPL");
