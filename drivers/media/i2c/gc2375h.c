// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the GalaxyCore GC2375H 2 MP image sensor (1600x1200, RAW10, one
 * MIPI CSI-2 lane).
 *
 * The register settings come from the GPL imgsensor driver in Amazon's
 * kernel for the Fire HD 8 Plus (gc2375hmipi_raw_cxt_front). The sensor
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
#include <linux/semaphore.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define GC2375H_REG_PAGE	CCI_REG8(0xfe)
#define GC2375H_REG_CHIP_ID_H	CCI_REG8(0xf0)
#define GC2375H_REG_CHIP_ID_L	CCI_REG8(0xf1)
#define GC2375H_CHIP_ID		0x2375

/* Page 0 */
#define GC2375H_REG_EXPOSURE_H	CCI_REG8(0x03)
#define GC2375H_REG_EXPOSURE_L	CCI_REG8(0x04)
#define GC2375H_REG_VB_H	CCI_REG8(0x07)
#define GC2375H_REG_VB_L	CCI_REG8(0x08)
#define GC2375H_REG_TEST_PATTERN CCI_REG8(0x8c)
#define GC2375H_TEST_PATTERN_OFF 0x10
#define GC2375H_TEST_PATTERN_ON	0x11
#define GC2375H_REG_AGAIN_IDX	CCI_REG8(0xb6)
#define GC2375H_REG_PREGAIN_H	CCI_REG8(0xb1)
#define GC2375H_REG_PREGAIN_L	CCI_REG8(0xb2)
#define GC2375H_REG_OUTPUT	CCI_REG8(0xef)
#define GC2375H_OUTPUT_ON	0x90
#define GC2375H_OUTPUT_OFF	0x00

#define GC2375H_WIDTH		1600
#define GC2375H_HEIGHT		1200
/*
 * The frame length is the vertical blanking register plus 1224 lines. The
 * stock 30 fps mode has 1240 lines of 1040 clocks of a 39 MHz pixel clock;
 * the sensor's clock counts two pixels, so a line is 2080 pixels at 78 MHz.
 */
#define GC2375H_VB_BASE		1224
#define GC2375H_VB_MIN		16
#define GC2375H_VB_MAX		0x1fff
#define GC2375H_HTS		2080
#define GC2375H_VTS_DEF		(GC2375H_VB_BASE + GC2375H_VB_MIN)
#define GC2375H_VTS_MAX		(GC2375H_VB_BASE + GC2375H_VB_MAX)
#define GC2375H_EXPOSURE_MARGIN	16
#define GC2375H_EXPOSURE_MIN	1
#define GC2375H_EXPOSURE_MAX	0x3fff
#define GC2375H_EXPOSURE_DEF	0x0465

#define GC2375H_GAIN_UNIT	1024

/*
 * 78 MHz of 10-bit pixels on one lane is 780 Mb/s, a 390 MHz link
 * frequency (derived from the stock timing; the PLL setting is not
 * documented).
 */
#define GC2375H_PIXEL_RATE	78000000
#define GC2375H_LINK_FREQ	390000000
#define GC2375H_MCLK_FREQ	(24 * HZ_PER_MHZ)
/* The stock settings mirror and flip the image, which reads out as BGGR. */
#define GC2375H_MBUS_CODE	MEDIA_BUS_FMT_SBGGR10_1X10

static const s64 gc2375h_link_freqs[] = {
	GC2375H_LINK_FREQ,
};

static const char *const gc2375h_test_pattern_menu[] = {
	"Disabled",
	"Color Bars",
};

static const char *const gc2375h_supply_names[] = {
	"dovdd",	/* 1.8 V I/O */
	"dvdd",		/* 1.8 V core */
	"avdd",		/* 2.8 V analog */
};

/*
 * Analog gain steps (register 0xb6) with their gains (1024 = 1x) and the
 * settings of registers 0x20, 0x22 and 0x26 that go with them.
 */
static const struct gc2375h_again_step {
	u16 gain;
	u8 r20, r22, r26;
} gc2375h_again_steps[] = {
	{  1024, 0x0b, 0x0c, 0x0e },
	{  1472, 0x0c, 0x0e, 0x0e },
	{  2048, 0x0c, 0x0e, 0x0e },
	{  2912, 0x0c, 0x0e, 0x0e },
	{  4064, 0x0c, 0x0e, 0x0e },
	{  5808, 0x0e, 0x0e, 0x0e },
	{  8336, 0x0c, 0x0c, 0x0e },
	{ 11600, 0x0e, 0x0e, 0x0e },
	{ 16608, 0x0c, 0x0e, 0x0e },
};

#define GC2375H_GAIN_MAX	16608

static const struct cci_reg_sequence gc2375h_init_regs[] = {
	/* System */
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xf7), 0x01 },
	{ CCI_REG8(0xf8), 0x0c },
	{ CCI_REG8(0xf9), 0x42 },
	{ CCI_REG8(0xfa), 0x88 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x88), 0x03 },
	{ CCI_REG8(0xef), 0x00 },
	/* Analog */
	{ CCI_REG8(0x03), 0x04 },
	{ CCI_REG8(0x04), 0x65 },
	{ CCI_REG8(0x05), 0x02 },
	{ CCI_REG8(0x06), 0x5a },
	{ CCI_REG8(0x07), 0x00 },
	{ CCI_REG8(0x08), 0x10 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x04 },
	{ CCI_REG8(0x0b), 0x00 },
	{ CCI_REG8(0x0c), 0x14 },
	{ CCI_REG8(0x0d), 0x04 },
	{ CCI_REG8(0x0e), 0xb8 },
	{ CCI_REG8(0x0f), 0x06 },
	{ CCI_REG8(0x10), 0x48 },
	{ CCI_REG8(0x17), 0xd7 },	/* mirror and flip */
	{ CCI_REG8(0x1c), 0x10 },
	{ CCI_REG8(0x1d), 0x13 },
	{ CCI_REG8(0x20), 0x0b },
	{ CCI_REG8(0x21), 0x6d },
	{ CCI_REG8(0x22), 0x0c },
	{ CCI_REG8(0x25), 0xc1 },
	{ CCI_REG8(0x26), 0x0e },
	{ CCI_REG8(0x27), 0x22 },
	{ CCI_REG8(0x29), 0x5f },
	{ CCI_REG8(0x2b), 0x88 },
	{ CCI_REG8(0x2f), 0x12 },
	{ CCI_REG8(0x38), 0x86 },
	{ CCI_REG8(0x3d), 0x00 },
	{ CCI_REG8(0xcd), 0xa3 },
	{ CCI_REG8(0xce), 0x57 },
	{ CCI_REG8(0xd0), 0x09 },
	{ CCI_REG8(0xd1), 0xca },
	{ CCI_REG8(0xd2), 0x34 },
	{ CCI_REG8(0xd3), 0xbb },
	{ CCI_REG8(0xd8), 0x60 },
	{ CCI_REG8(0xe0), 0x08 },
	{ CCI_REG8(0xe1), 0x1f },
	{ CCI_REG8(0xe4), 0xf8 },
	{ CCI_REG8(0xe5), 0x0c },
	{ CCI_REG8(0xe6), 0x10 },
	{ CCI_REG8(0xe7), 0xcc },
	{ CCI_REG8(0xe8), 0x02 },
	{ CCI_REG8(0xe9), 0x01 },
	{ CCI_REG8(0xea), 0x02 },
	{ CCI_REG8(0xeb), 0x01 },
	/* Crop: 1600x1200 */
	{ CCI_REG8(0x90), 0x01 },
	{ CCI_REG8(0x92), 0x04 },
	{ CCI_REG8(0x94), 0x04 },
	{ CCI_REG8(0x95), 0x04 },
	{ CCI_REG8(0x96), 0xb0 },
	{ CCI_REG8(0x97), 0x06 },
	{ CCI_REG8(0x98), 0x40 },
	/* BLK, with the rows that mirror and flip select */
	{ CCI_REG8(0x18), 0x02 },
	{ CCI_REG8(0x1a), 0x18 },
	{ CCI_REG8(0x28), 0x00 },
	{ CCI_REG8(0x3f), 0x40 },
	{ CCI_REG8(0x40), 0x26 },
	{ CCI_REG8(0x41), 0x00 },
	{ CCI_REG8(0x43), 0x03 },
	{ CCI_REG8(0x4a), 0x00 },
	{ CCI_REG8(0x4e), 0x3c },
	{ CCI_REG8(0x4f), 0x00 },
	{ CCI_REG8(0x66), 0xc0 },
	{ CCI_REG8(0x67), 0x00 },
	/* Dark sun */
	{ CCI_REG8(0x68), 0x00 },
	/* Gain */
	{ CCI_REG8(0xb0), 0x58 },
	{ CCI_REG8(0xb1), 0x01 },
	{ CCI_REG8(0xb2), 0x00 },
	{ CCI_REG8(0xb6), 0x00 },
	/* MIPI */
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0x03 },
	{ CCI_REG8(0x02), 0x33 },
	{ CCI_REG8(0x03), 0x90 },
	{ CCI_REG8(0x04), 0x04 },
	{ CCI_REG8(0x05), 0x00 },
	{ CCI_REG8(0x06), 0x80 },
	{ CCI_REG8(0x11), 0x2b },
	{ CCI_REG8(0x12), 0xd0 },
	{ CCI_REG8(0x13), 0x07 },
	{ CCI_REG8(0x15), 0x00 },
	{ CCI_REG8(0x21), 0x08 },
	{ CCI_REG8(0x22), 0x05 },
	{ CCI_REG8(0x23), 0x13 },
	{ CCI_REG8(0x24), 0x02 },
	{ CCI_REG8(0x25), 0x13 },
	{ CCI_REG8(0x26), 0x08 },
	{ CCI_REG8(0x29), 0x06 },
	{ CCI_REG8(0x2a), 0x08 },
	{ CCI_REG8(0x2b), 0x08 },
	{ CCI_REG8(0xfe), 0x00 },
	/* output: enabled by gc2375h_enable_streams() */
};

struct gc2375h {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *powerdown_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc2375h_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
};

static inline struct gc2375h *to_gc2375h(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc2375h, sd);
}

/*
 * The address is fixed. Boards with this sensor on both sides have the two on
 * one bus and keep one in reset, so power a single sensor at a time. Taken and
 * released from different contexts, hence not a mutex.
 */
static DEFINE_SEMAPHORE(gc2375h_powered, 1);

static int gc2375h_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc2375h *gc2375h = to_gc2375h(sd);
	int ret;

	/* Long enough for the other sensor's probe or power down */
	if (down_timeout(&gc2375h_powered, msecs_to_jiffies(500)))
		return -EBUSY;

	/*
	 * The stock power sequence: power down and reset asserted, DOVDD,
	 * DVDD, AVDD, MCLK, then power down and reset released.
	 */
	gpiod_set_value_cansleep(gc2375h->powerdown_gpio, 1);
	gpiod_set_value_cansleep(gc2375h->reset_gpio, 1);

	ret = regulator_enable(gc2375h->supplies[0].consumer);
	if (ret)
		goto err;
	fsleep(1000);
	ret = regulator_enable(gc2375h->supplies[1].consumer);
	if (ret)
		goto err_dovdd;
	fsleep(5000);
	ret = regulator_enable(gc2375h->supplies[2].consumer);
	if (ret)
		goto err_dvdd;
	fsleep(5000);

	ret = clk_prepare_enable(gc2375h->mclk);
	if (ret) {
		dev_err(dev, "failed to enable MCLK: %d\n", ret);
		goto err_avdd;
	}
	fsleep(1000);

	gpiod_set_value_cansleep(gc2375h->powerdown_gpio, 0);
	fsleep(1000);
	gpiod_set_value_cansleep(gc2375h->reset_gpio, 0);
	fsleep(2000);

	return 0;

err_avdd:
	regulator_disable(gc2375h->supplies[2].consumer);
err_dvdd:
	regulator_disable(gc2375h->supplies[1].consumer);
err_dovdd:
	regulator_disable(gc2375h->supplies[0].consumer);
err:
	up(&gc2375h_powered);
	dev_err(dev, "failed to power on: %d\n", ret);
	return ret;
}

static int gc2375h_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc2375h *gc2375h = to_gc2375h(sd);

	gpiod_set_value_cansleep(gc2375h->reset_gpio, 1);
	gpiod_set_value_cansleep(gc2375h->powerdown_gpio, 1);
	clk_disable_unprepare(gc2375h->mclk);
	regulator_disable(gc2375h->supplies[2].consumer);
	regulator_disable(gc2375h->supplies[1].consumer);
	regulator_disable(gc2375h->supplies[0].consumer);
	up(&gc2375h_powered);

	return 0;
}

static int gc2375h_write_page0(struct gc2375h *gc2375h, u32 reg_h, u32 reg_l,
			       u32 val, u32 high_mask)
{
	int ret = 0;

	cci_write(gc2375h->regmap, GC2375H_REG_PAGE, 0, &ret);
	cci_write(gc2375h->regmap, reg_h, (val >> 8) & high_mask, &ret);
	cci_write(gc2375h->regmap, reg_l, val & 0xff, &ret);

	return ret;
}

static int gc2375h_set_gain(struct gc2375h *gc2375h, u32 gain)
{
	unsigned int i = ARRAY_SIZE(gc2375h_again_steps) - 1;
	const struct gc2375h_again_step *step;
	u32 pregain;
	int ret = 0;

	while (i > 0 && gain < gc2375h_again_steps[i].gain)
		i--;
	step = &gc2375h_again_steps[i];

	/* The pre-gain makes up the rest, in 1/64 steps */
	pregain = gain * 64 / step->gain;

	cci_write(gc2375h->regmap, GC2375H_REG_PAGE, 0, &ret);
	cci_write(gc2375h->regmap, CCI_REG8(0x20), step->r20, &ret);
	cci_write(gc2375h->regmap, CCI_REG8(0x22), step->r22, &ret);
	cci_write(gc2375h->regmap, CCI_REG8(0x26), step->r26, &ret);
	cci_write(gc2375h->regmap, GC2375H_REG_AGAIN_IDX, i, &ret);
	cci_write(gc2375h->regmap, GC2375H_REG_PREGAIN_H, pregain >> 6, &ret);
	cci_write(gc2375h->regmap, GC2375H_REG_PREGAIN_L, (pregain << 2) & 0xfc,
		  &ret);

	return ret;
}

static int gc2375h_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc2375h *gc2375h = container_of(ctrl->handler, struct gc2375h,
					       ctrls);
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exposure_max = min_t(s64, GC2375H_HEIGHT + ctrl->val -
					 GC2375H_EXPOSURE_MARGIN,
					 GC2375H_EXPOSURE_MAX);

		ret = __v4l2_ctrl_modify_range(gc2375h->exposure,
					       gc2375h->exposure->minimum,
					       exposure_max,
					       gc2375h->exposure->step,
					       min_t(s64, gc2375h->exposure->val,
						     exposure_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(gc2375h->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = gc2375h_write_page0(gc2375h, GC2375H_REG_EXPOSURE_H,
					  GC2375H_REG_EXPOSURE_L, ctrl->val, 0x3f);
		break;
	case V4L2_CID_VBLANK:
		ret = gc2375h_write_page0(gc2375h, GC2375H_REG_VB_H,
					  GC2375H_REG_VB_L,
					  GC2375H_HEIGHT + ctrl->val -
					  GC2375H_VB_BASE, 0x1f);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc2375h_set_gain(gc2375h, ctrl->val);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = 0;
		cci_write(gc2375h->regmap, GC2375H_REG_PAGE, 0, &ret);
		cci_write(gc2375h->regmap, GC2375H_REG_TEST_PATTERN,
			  ctrl->val ? GC2375H_TEST_PATTERN_ON :
				      GC2375H_TEST_PATTERN_OFF, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(gc2375h->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc2375h_ctrl_ops = {
	.s_ctrl = gc2375h_set_ctrl,
};

static int gc2375h_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc2375h *gc2375h = to_gc2375h(sd);
	int ret;

	ret = pm_runtime_resume_and_get(gc2375h->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(gc2375h->regmap, gc2375h_init_regs,
				  ARRAY_SIZE(gc2375h_init_regs), NULL);
	if (ret)
		goto err_rpm_put;

	ret = __v4l2_ctrl_handler_setup(&gc2375h->ctrls);
	if (ret)
		goto err_rpm_put;

	ret = 0;
	cci_write(gc2375h->regmap, GC2375H_REG_PAGE, 0, &ret);
	cci_write(gc2375h->regmap, GC2375H_REG_OUTPUT, GC2375H_OUTPUT_ON, &ret);
	if (ret)
		goto err_rpm_put;

	return 0;

err_rpm_put:
	pm_runtime_put(gc2375h->dev);
	return ret;
}

static int gc2375h_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct gc2375h *gc2375h = to_gc2375h(sd);
	int ret = 0;

	cci_write(gc2375h->regmap, GC2375H_REG_PAGE, 0, &ret);
	cci_write(gc2375h->regmap, GC2375H_REG_OUTPUT, GC2375H_OUTPUT_OFF, &ret);
	if (ret)
		dev_err(gc2375h->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put(gc2375h->dev);

	return ret;
}

static void gc2375h_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = GC2375H_WIDTH;
	fmt->height = GC2375H_HEIGHT;
	fmt->code = GC2375H_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc2375h_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = GC2375H_MBUS_CODE;

	return 0;
}

static int gc2375h_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index > 0 || fse->code != GC2375H_MBUS_CODE)
		return -EINVAL;

	fse->min_width = GC2375H_WIDTH;
	fse->max_width = GC2375H_WIDTH;
	fse->min_height = GC2375H_HEIGHT;
	fse->max_height = GC2375H_HEIGHT;

	return 0;
}

static int gc2375h_set_fmt(struct v4l2_subdev *sd,
			   const struct v4l2_subdev_client_info *ci,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	/* A single mode */
	gc2375h_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int gc2375h_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = GC2375H_WIDTH;
		sel->r.height = GC2375H_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int gc2375h_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	gc2375h_fill_format(v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops gc2375h_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc2375h_pad_ops = {
	.enum_mbus_code = gc2375h_enum_mbus_code,
	.enum_frame_size = gc2375h_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc2375h_set_fmt,
	.get_selection = gc2375h_get_selection,
	.enable_streams = gc2375h_enable_streams,
	.disable_streams = gc2375h_disable_streams,
};

static const struct v4l2_subdev_ops gc2375h_subdev_ops = {
	.video = &gc2375h_video_ops,
	.pad = &gc2375h_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc2375h_internal_ops = {
	.init_state = gc2375h_init_state,
};

static int gc2375h_identify(struct gc2375h *gc2375h)
{
	u64 hi, lo;
	int ret = 0;

	cci_read(gc2375h->regmap, GC2375H_REG_CHIP_ID_H, &hi, &ret);
	cci_read(gc2375h->regmap, GC2375H_REG_CHIP_ID_L, &lo, &ret);
	if (ret)
		return dev_err_probe(gc2375h->dev, ret,
				     "failed to read the chip ID\n");

	if ((hi << 8 | lo) != GC2375H_CHIP_ID)
		return dev_err_probe(gc2375h->dev, -ENODEV,
				     "chip ID 0x%04llx, expected 0x%04x\n",
				     hi << 8 | lo, GC2375H_CHIP_ID);

	dev_info(gc2375h->dev, "GC2375H found\n");

	return 0;
}

static int gc2375h_check_endpoint(struct device *dev)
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
				       gc2375h_link_freqs,
				       ARRAY_SIZE(gc2375h_link_freqs),
				       &link_freq_bitmap);
out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int gc2375h_init_controls(struct gc2375h *gc2375h)
{
	struct v4l2_ctrl_handler *hdl = &gc2375h->ctrls;
	const struct v4l2_ctrl_ops *ops = &gc2375h_ctrl_ops;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	ctrl = v4l2_ctrl_new_int_menu(hdl, ops, V4L2_CID_LINK_FREQ, 0, 0,
				      gc2375h_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_PIXEL_RATE, GC2375H_PIXEL_RATE,
			  GC2375H_PIXEL_RATE, 1, GC2375H_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_HBLANK,
				 GC2375H_HTS - GC2375H_WIDTH,
				 GC2375H_HTS - GC2375H_WIDTH, 1,
				 GC2375H_HTS - GC2375H_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc2375h->vblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VBLANK,
					    GC2375H_VTS_DEF - GC2375H_HEIGHT,
					    GC2375H_VTS_MAX - GC2375H_HEIGHT, 1,
					    GC2375H_VTS_DEF - GC2375H_HEIGHT);

	gc2375h->exposure = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE,
					      GC2375H_EXPOSURE_MIN,
					      GC2375H_VTS_DEF -
					      GC2375H_EXPOSURE_MARGIN, 1,
					      GC2375H_EXPOSURE_DEF);

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_ANALOGUE_GAIN, GC2375H_GAIN_UNIT,
			  GC2375H_GAIN_MAX, 1, GC2375H_GAIN_UNIT);

	v4l2_ctrl_new_std_menu_items(hdl, ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(gc2375h_test_pattern_menu) - 1,
				     0, 0, gc2375h_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(gc2375h->dev, &props);
	if (ret)
		goto err_free;

	v4l2_ctrl_new_fwnode_properties(hdl, ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	gc2375h->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static int gc2375h_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc2375h *gc2375h;
	unsigned int i;
	int ret;

	gc2375h = devm_kzalloc(dev, sizeof(*gc2375h), GFP_KERNEL);
	if (!gc2375h)
		return -ENOMEM;

	gc2375h->dev = dev;

	ret = gc2375h_check_endpoint(dev);
	if (ret)
		return ret;

	gc2375h->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(gc2375h->regmap))
		return dev_err_probe(dev, PTR_ERR(gc2375h->regmap),
				     "failed to init CCI\n");

	gc2375h->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(gc2375h->mclk))
		return dev_err_probe(dev, PTR_ERR(gc2375h->mclk),
				     "failed to get MCLK\n");
	if (clk_get_rate(gc2375h->mclk) != GC2375H_MCLK_FREQ)
		return dev_err_probe(dev, -EINVAL, "MCLK at %lu Hz, need %lu\n",
				     clk_get_rate(gc2375h->mclk),
				     GC2375H_MCLK_FREQ);

	for (i = 0; i < ARRAY_SIZE(gc2375h_supply_names); i++)
		gc2375h->supplies[i].supply = gc2375h_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(gc2375h_supply_names),
				      gc2375h->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	gc2375h->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gc2375h->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gc2375h->reset_gpio),
				     "failed to get the reset GPIO\n");

	gc2375h->powerdown_gpio = devm_gpiod_get(dev, "powerdown",
						 GPIOD_OUT_HIGH);
	if (IS_ERR(gc2375h->powerdown_gpio))
		return dev_err_probe(dev, PTR_ERR(gc2375h->powerdown_gpio),
				     "failed to get the powerdown GPIO\n");

	v4l2_i2c_subdev_init(&gc2375h->sd, client, &gc2375h_subdev_ops);
	gc2375h->sd.internal_ops = &gc2375h_internal_ops;

	ret = gc2375h_power_on(dev);
	if (ret)
		return ret;

	ret = gc2375h_identify(gc2375h);
	if (ret)
		goto err_power_off;

	ret = gc2375h_init_controls(gc2375h);
	if (ret)
		goto err_power_off;

	gc2375h->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc2375h->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gc2375h->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&gc2375h->sd.entity, 1, &gc2375h->pad);
	if (ret)
		goto err_ctrls;

	gc2375h->sd.state_lock = gc2375h->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&gc2375h->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_idle(dev);

	ret = v4l2_async_register_subdev_sensor(&gc2375h->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the subdev\n");
		goto err_rpm;
	}

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&gc2375h->sd);
err_entity:
	media_entity_cleanup(&gc2375h->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&gc2375h->ctrls);
err_power_off:
	gc2375h_power_off(dev);
	return ret;
}

static void gc2375h_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc2375h *gc2375h = to_gc2375h(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gc2375h->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc2375h_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc2375h_pm_ops, gc2375h_power_off,
				 gc2375h_power_on, NULL);

static const struct of_device_id gc2375h_of_match[] = {
	{ .compatible = "galaxycore,gc2375h" },
	{ }
};
MODULE_DEVICE_TABLE(of, gc2375h_of_match);

static struct i2c_driver gc2375h_i2c_driver = {
	.driver = {
		.name = "gc2375h",
		.of_match_table = gc2375h_of_match,
		.pm = pm_ptr(&gc2375h_pm_ops),
	},
	.probe = gc2375h_probe,
	.remove = gc2375h_remove,
};
module_i2c_driver(gc2375h_i2c_driver);

MODULE_DESCRIPTION("GalaxyCore GC2375H image sensor driver");
MODULE_LICENSE("GPL");
