// SPDX-License-Identifier: GPL-2.0
/*
 * mCube MC3416 3-axis accelerometer; 7-bit I2C address 0x4c or 0x6c.
 *
 * 16 bits per axis. The settings are those of the vendor driver: +-8 g, 2048 Hz
 * internal rate, low-pass filter at 128 Hz.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#include <linux/iio/iio.h>

#define MC3416_REG_INTR_CTRL		0x06
#define MC3416_REG_MODE			0x07
#define MC3416_MODE_WAKE		0x41
#define MC3416_MODE_STANDBY		0x43
#define MC3416_REG_SR			0x08
#define MC3416_SR_RATE_MASK		GENMASK(2, 0)
#define MC3416_SR_RATE_2048HZ		5
#define MC3416_REG_XOUT_L		0x0d
#define MC3416_REG_CHIP_ID		0x18
#define MC3416_CHIP_ID			0xa0
#define MC3416_REG_RANGE		0x20
#define MC3416_RANGE_MASK		GENMASK(7, 4)
#define MC3416_RANGE_8G			2
#define MC3416_LPF_MASK			GENMASK(3, 0)
#define MC3416_LPF_RATE_DIV16		9

/* 9.80665 / 4096 */
#define MC3416_SCALE_8G_NANO		2394202

struct mc3416_data {
	struct regmap *regmap;
	struct iio_mount_matrix orientation;
	struct mutex lock; /* the three axes of one sample */
};

static const struct regmap_config mc3416_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x4a,
};

static const struct iio_mount_matrix *
mc3416_get_mount_matrix(const struct iio_dev *indio_dev,
			const struct iio_chan_spec *chan)
{
	struct mc3416_data *data = iio_priv(indio_dev);

	return &data->orientation;
}

static const struct iio_chan_spec_ext_info mc3416_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, mc3416_get_mount_matrix),
	{ }
};

#define MC3416_CHANNEL(index, axis) {					\
	.type = IIO_ACCEL,						\
	.address = index,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##axis,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.ext_info = mc3416_ext_info,					\
}

static const struct iio_chan_spec mc3416_channels[] = {
	MC3416_CHANNEL(0, X),
	MC3416_CHANNEL(1, Y),
	MC3416_CHANNEL(2, Z),
};

static int mc3416_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct mc3416_data *data = iio_priv(indio_dev);
	u8 buf[6];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		/* The chip latches a sample when the first register is read. */
		scoped_guard(mutex, &data->lock)
			ret = regmap_bulk_read(data->regmap, MC3416_REG_XOUT_L,
					       buf, sizeof(buf));
		if (ret)
			return ret;
		*val = (s16)get_unaligned_le16(&buf[2 * chan->address]);
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = 0;
		*val2 = MC3416_SCALE_8G_NANO;
		return IIO_VAL_INT_PLUS_NANO;
	default:
		return -EINVAL;
	}
}

static const struct iio_info mc3416_info = {
	.read_raw = mc3416_read_raw,
};

static int mc3416_standby(struct mc3416_data *data)
{
	return regmap_write(data->regmap, MC3416_REG_MODE, MC3416_MODE_STANDBY);
}

static int mc3416_start(struct mc3416_data *data)
{
	int ret;

	/* The other registers can only be written in standby. */
	ret = mc3416_standby(data);
	if (ret)
		return ret;

	ret = regmap_update_bits(data->regmap, MC3416_REG_SR, MC3416_SR_RATE_MASK,
				 FIELD_PREP(MC3416_SR_RATE_MASK, MC3416_SR_RATE_2048HZ));
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, MC3416_REG_RANGE,
			   FIELD_PREP(MC3416_RANGE_MASK, MC3416_RANGE_8G) |
			   FIELD_PREP(MC3416_LPF_MASK, MC3416_LPF_RATE_DIV16));
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, MC3416_REG_INTR_CTRL, 0);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, MC3416_REG_MODE, MC3416_MODE_WAKE);
	if (ret)
		return ret;

	/* The first samples */
	msleep(20);

	return 0;
}

static void mc3416_standby_action(void *arg)
{
	mc3416_standby(arg);
}

static int mc3416_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct mc3416_data *data;
	unsigned int id;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	i2c_set_clientdata(client, indio_dev);

	ret = devm_mutex_init(dev, &data->lock);
	if (ret)
		return ret;

	data->regmap = devm_regmap_init_i2c(client, &mc3416_regmap_config);
	if (IS_ERR(data->regmap))
		return dev_err_probe(dev, PTR_ERR(data->regmap),
				     "failed to initialize regmap\n");

	ret = devm_regulator_get_enable(dev, "vdd");
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable vdd\n");

	/* Time from power on to the first register access */
	msleep(5);

	ret = regmap_read(data->regmap, MC3416_REG_CHIP_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the chip id\n");
	if (id != MC3416_CHIP_ID)
		return dev_err_probe(dev, -ENODEV, "unknown chip id 0x%02x\n", id);

	ret = iio_read_mount_matrix(dev, &data->orientation);
	if (ret)
		return ret;

	indio_dev->info = &mc3416_info;
	indio_dev->name = "mc3416";
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = mc3416_channels;
	indio_dev->num_channels = ARRAY_SIZE(mc3416_channels);

	ret = devm_add_action_or_reset(dev, mc3416_standby_action, data);
	if (ret)
		return ret;

	ret = mc3416_start(data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start\n");

	return devm_iio_device_register(dev, indio_dev);
}

static int mc3416_suspend(struct device *dev)
{
	return mc3416_standby(iio_priv(dev_get_drvdata(dev)));
}

static int mc3416_resume(struct device *dev)
{
	return mc3416_start(iio_priv(dev_get_drvdata(dev)));
}

static DEFINE_SIMPLE_DEV_PM_OPS(mc3416_pm_ops, mc3416_suspend, mc3416_resume);

static const struct i2c_device_id mc3416_id[] = {
	{ .name = "mc3416" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, mc3416_id);

static const struct of_device_id mc3416_of_match[] = {
	{ .compatible = "mcube,mc3416" },
#ifdef MC3416_VENDOR_DT
	{ .compatible = "mediatek,mc3416" },
#endif
	{ }
};
MODULE_DEVICE_TABLE(of, mc3416_of_match);

static struct i2c_driver mc3416_driver = {
	.driver = {
		.name = "mc3416",
		.of_match_table = mc3416_of_match,
		.pm = pm_sleep_ptr(&mc3416_pm_ops),
	},
	.probe = mc3416_probe,
	.id_table = mc3416_id,
};
module_i2c_driver(mc3416_driver);

MODULE_DESCRIPTION("mCube MC3416 3-axis accelerometer driver");
MODULE_LICENSE("GPL");
