// SPDX-License-Identifier: GPL-2.0
// K8C lab. Native MPU6050 data-ready IRQ, no timer emulation.
#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/regmap.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/interrupt.h>
#include <linux/iio/iio.h>
#include <linux/iio/buffer.h>
#include <linux/iio/kfifo_buf.h>
#include <asm/unaligned.h>

#define REG_ID     0x75
#define REG_SLEEP  0x6b
#define REG_IRQ    0x38
#define REG_STATUS 0x3a

// Lab fallback only. With an actual DT interrupt use client->irq instead.
static int int_gpio = -1;
module_param(int_gpio, int, 0444);
MODULE_PARM_DESC(int_gpio, "Legacy Linux GPIO number for boards without an IRQ in DT");

struct k8c_state {
	struct regmap *map;
	int irq;
	s64 timestamp;
	atomic_t bus_errors;
	atomic_t dropped;
};

#define AXIS(kind, axis, n, reg) { \
	.type = kind, .modified = 1, .channel2 = IIO_MOD_##axis, \
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW), \
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE), \
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ), \
	.scan_index = n, .address = reg, \
	.scan_type = { .sign = 's', .realbits = 16, .storagebits = 16, \
		       .endianness = IIO_BE } }

static const struct iio_chan_spec axes[] = {
	AXIS(IIO_ACCEL, X, 0, 0x3b), AXIS(IIO_ACCEL, Y, 1, 0x3d),
	AXIS(IIO_ACCEL, Z, 2, 0x3f), AXIS(IIO_ANGL_VEL, X, 3, 0x43),
	AXIS(IIO_ANGL_VEL, Y, 4, 0x45), AXIS(IIO_ANGL_VEL, Z, 5, 0x47),
	IIO_CHAN_SOFT_TIMESTAMP(6)
};
static const unsigned long full_scan[] = { GENMASK(5, 0), 0 };

static int k8c_read(struct iio_dev *indio, const struct iio_chan_spec *ch,
		    int *val, int *val2, long info)
{
	struct k8c_state *s = iio_priv(indio);
	u8 bytes[2];
	int ret;

	switch (info) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = 100;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = 0;
		/* SI units: 9.80665 / 16384, pi / (180 * 32.8). */
		*val2 = ch->type == IIO_ACCEL ? 598550 : 532113;
		return IIO_VAL_INT_PLUS_NANO;
	case IIO_CHAN_INFO_RAW:
		ret = iio_device_claim_direct_mode(indio);
		if (ret)
			return ret;
		ret = regmap_bulk_read(s->map, ch->address, bytes, sizeof(bytes));
		iio_device_release_direct_mode(indio);
		if (ret)
			return ret;
		*val = (s16)get_unaligned_be16(bytes);
		return IIO_VAL_INT;
	default:
		return -EINVAL;
	}
}

static irqreturn_t k8c_top(int irq, void *data)
{
	struct iio_dev *indio = data;
	struct k8c_state *s = iio_priv(indio);

	s->timestamp = iio_get_time_ns(indio);
	return IRQ_WAKE_THREAD;
}

static irqreturn_t k8c_thread(int irq, void *data)
{
	struct iio_dev *indio = data;
	struct k8c_state *s = iio_priv(indio);
	struct {
		u8 axes[12];
		u8 padding[4];
		s64 ts;
	} scan = {};
	u8 buf[15];
	int ret;

	/* STATUS + accel + temperature + gyro in one I2C transaction. */
	ret = regmap_bulk_read(s->map, REG_STATUS, buf, sizeof(buf));
	if (ret) {
		atomic_inc(&s->bus_errors);
		dev_warn_ratelimited(&indio->dev, "I2C read failed: %d\n", ret);
		return IRQ_HANDLED;
	}
	if (!(buf[0] & BIT(0)))
		return IRQ_HANDLED;
	memcpy(scan.axes, buf + 1, 6);
	memcpy(scan.axes + 6, buf + 9, 6);
	if (iio_push_to_buffers_with_timestamp(indio, &scan, s->timestamp))
		atomic_inc(&s->dropped);
	return IRQ_HANDLED;
}

static int k8c_start(struct iio_dev *indio)
{
	struct k8c_state *s = iio_priv(indio);
	unsigned int status;
	int ret;

	ret = regmap_read(s->map, REG_STATUS, &status);
	if (ret)
		return ret;
	enable_irq(s->irq);
	ret = regmap_write(s->map, REG_IRQ, 1);
	if (ret)
		disable_irq(s->irq);
	return ret;
}

static int k8c_stop(struct iio_dev *indio)
{
	struct k8c_state *s = iio_priv(indio);
	int ret;

	disable_irq(s->irq);
	ret = regmap_write(s->map, REG_IRQ, 0);
	dev_info(&indio->dev, "buffer stopped: bus_errors=%d drops=%d\n",
		 atomic_read(&s->bus_errors), atomic_read(&s->dropped));
	return ret;
}

static const struct iio_buffer_setup_ops buffer_ops = {
	.postenable = k8c_start, .predisable = k8c_stop,
};
static const struct iio_info info = { .read_raw = k8c_read };
static const struct regmap_config cfg = {
	.reg_bits = 8, .val_bits = 8, .max_register = REG_ID,
};

static void k8c_sleep(void *map)
{
	regmap_write(map, REG_IRQ, 0);
	regmap_write(map, REG_SLEEP, 0x40);
}

static int k8c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio;
	struct k8c_state *s;
	unsigned int who;
	int ret, i;
	static const struct reg_sequence setup[] = {
		{ REG_IRQ, 0 }, { 0x6c, 0 }, { 0x1a, 3 }, { 0x19, 9 },
		{ 0x1b, 0x10 }, { 0x1c, 0 }, { 0x37, 0 },
	};

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	indio = devm_iio_device_alloc(dev, sizeof(*s));
	if (!indio)
		return -ENOMEM;
	s = iio_priv(indio);
	s->map = devm_regmap_init_i2c(client, &cfg);
	if (IS_ERR(s->map))
		return PTR_ERR(s->map);
	ret = regmap_read(s->map, REG_ID, &who);
	if (ret || (who != 0x68 && who != 0x70))
		return dev_err_probe(dev, ret ?: -ENODEV, "WHO_AM_I check failed\n");
	s->irq = client->irq;
	if (!s->irq && int_gpio >= 0) {
		if (!gpio_is_valid(int_gpio))
			return -EINVAL;
		ret = devm_gpio_request_one(dev, int_gpio, GPIOF_IN, "k8c-mpu-drdy");
		if (ret)
			return ret;
		s->irq = gpio_to_irq(int_gpio);
		if (s->irq <= 0)
			return s->irq ?: -EINVAL;
	}
	ret = devm_add_action_or_reset(dev, k8c_sleep, s->map);
	if (ret)
		return ret;
	ret = regmap_write(s->map, REG_SLEEP, 0x01);
	if (ret)
		return ret;
	msleep(100);
	for (i = 0; i < ARRAY_SIZE(setup); ++i) {
		ret = regmap_write(s->map, setup[i].reg, setup[i].def);
		if (ret)
			return ret;
	}
	/* Only MPU6500 has ACCEL_CONFIG2 here. MPU6050 uses 0x1d for motion. */
	if (who == 0x70) {
		unsigned int accel_cfg;

		ret = regmap_write(s->map, 0x1d, 3);
		if (ret)
			return ret;
		ret = regmap_read(s->map, 0x1d, &accel_cfg);
		if (ret || (accel_cfg & 0xf) != 3)
			return dev_err_probe(dev, ret ?: -EIO, "ACCEL_CONFIG2 mismatch\n");
	}
	msleep(60);
	indio->name = who == 0x70 ? "k8c_mpu6500" : "k8c_mpu6050";
	indio->info = &info;
	indio->modes = INDIO_DIRECT_MODE;
	indio->channels = axes;
	indio->num_channels = ARRAY_SIZE(axes);
	if (s->irq > 0) {
		indio->available_scan_masks = full_scan;
		ret = devm_iio_kfifo_buffer_setup(dev, indio, &buffer_ops);
		if (ret)
			return ret;
		ret = devm_request_threaded_irq(dev, s->irq, k8c_top, k8c_thread,
				IRQF_ONESHOT | IRQF_TRIGGER_RISING | IRQF_NO_AUTOEN,
				"k8c-mpu-drdy", indio);
		if (ret)
			return ret;
	}
	ret = devm_iio_device_register(dev, indio);
	if (!ret)
		dev_info(dev, "WHO_AM_I=0x%02x 100Hz irq=%d\n", who, s->irq);
	return ret;
}

static const struct of_device_id k8c_of[] = {
	{ .compatible = "k8c-lab,mpu6050" }, {}
};
MODULE_DEVICE_TABLE(of, k8c_of);
static const struct i2c_device_id k8c_ids[] = {
	{ "k8c_mpu6050", 0 }, {}
};
MODULE_DEVICE_TABLE(i2c, k8c_ids);
static struct i2c_driver k8c_driver = {
	.driver = { .name = "k8c_mpu6050", .of_match_table = k8c_of },
	.probe_new = k8c_probe,
	.id_table = k8c_ids,
};
module_i2c_driver(k8c_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("K8C MPU6050/6500 IIO lab driver");
