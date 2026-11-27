// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define LP5817_CHIP_EN			0x00
#define LP5817_DEV_CONFIG0		0x01
#define LP5817_DEV_CONFIG1		0x02
#define LP5817_DEV_CONFIG2		0x03
#define LP5817_DEV_CONFIG3		0x04
#define LP5817_UPDATE_CMD		0x0f
#define LP5817_UPDATE			0x55
#define LP5817_FLAG_CLR			0x13
#define LP5817_OUT_DC(n)		(0x14 + (n))
#define LP5817_OUT_PWM(n)		(0x18 + (n))
#define LP5817_FLAG			0x40

#define LP5817_POR			BIT(0)
#define LP5817_TSD			BIT(1)
#define LP5817_NUM_OUTPUTS		3
#define LP5817_MAX_BRIGHTNESS		255
/* Low current range: 25.5 mA full scale. */
#define LP5817_CURRENT_STEP_UA		100
#define LP5817_MAX_CURRENT_UA		20000
#define LP5817_DEFAULT_CURRENT_UA	5000

struct lp5817;

struct lp5817_led {
	struct led_classdev cdev;
	struct lp5817 *chip;
	unsigned int output;
};

struct lp5817 {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock; /* Serializes I2C sequences and power state. */
	struct lp5817_led leds[LP5817_NUM_OUTPUTS];
	u8 dc[LP5817_NUM_OUTPUTS];
	unsigned int outputs;
	bool configured;
	bool suspended;
};

static int lp5817_disable(struct lp5817 *chip)
{
	chip->configured = false;

	return regmap_write(chip->regmap, LP5817_CHIP_EN, 0);
}

static int lp5817_configure(struct lp5817 *chip)
{
	unsigned int output, flags;
	int ret;

	/* The chip can still be powered after a warm reboot. */
	ret = lp5817_disable(chip);
	if (ret)
		return ret;

	/* Clear stale PWM before enabling the chip or latching outputs. */
	for (output = 0; output < LP5817_NUM_OUTPUTS; output++) {
		ret = regmap_write(chip->regmap, LP5817_OUT_PWM(output), 0);
		if (ret)
			return ret;
	}

	ret = regmap_write(chip->regmap, LP5817_CHIP_EN, 1);
	if (ret)
		goto disable;

	ret = regmap_write(chip->regmap, LP5817_DEV_CONFIG0, 0);
	if (ret)
		goto disable;

	ret = regmap_write(chip->regmap, LP5817_DEV_CONFIG1, chip->outputs);
	if (ret)
		goto disable;

	ret = regmap_write(chip->regmap, LP5817_DEV_CONFIG2, 0);
	if (ret)
		goto disable;

	ret = regmap_write(chip->regmap, LP5817_DEV_CONFIG3, 0);
	if (ret)
		goto disable;

	for (output = 0; output < LP5817_NUM_OUTPUTS; output++) {
		ret = regmap_write(chip->regmap, LP5817_OUT_DC(output), chip->dc[output]);
		if (ret)
			goto disable;
	}

	ret = regmap_write(chip->regmap, LP5817_UPDATE_CMD, LP5817_UPDATE);
	if (ret)
		goto disable;

	ret = regmap_read(chip->regmap, LP5817_FLAG, &flags);
	if (ret)
		goto disable;

	if (flags & LP5817_TSD)
		dev_warn(chip->dev, "LED driver has entered thermal shutdown\n");

	ret = regmap_write(chip->regmap, LP5817_FLAG_CLR, flags & (LP5817_POR | LP5817_TSD));
	if (ret)
		goto disable;

	chip->configured = true;

	return 0;

disable:
	lp5817_disable(chip);
	return ret;
}

static int lp5817_brightness_set(struct led_classdev *cdev,
				 enum led_brightness brightness)
{
	struct lp5817_led *led = container_of(cdev, struct lp5817_led, cdev);
	struct lp5817 *chip = led->chip;
	unsigned int flags;
	int ret;

	mutex_lock(&chip->lock);

	if (chip->suspended) {
		ret = brightness == LED_OFF ? 0 : -EBUSY;
		goto unlock;
	}

	ret = regmap_read(chip->regmap, LP5817_FLAG, &flags);
	if (ret)
		goto unlock;

	if (!chip->configured || (flags & LP5817_POR)) {
		ret = lp5817_configure(chip);
		if (ret)
			goto unlock;
	} else if (flags & LP5817_TSD) {
		dev_warn_ratelimited(chip->dev, "LED driver has entered thermal shutdown\n");
		ret = regmap_write(chip->regmap, LP5817_FLAG_CLR, LP5817_TSD);
		if (ret && brightness != LED_OFF)
			goto unlock;
	}

	ret = regmap_write(chip->regmap, LP5817_OUT_PWM(led->output), brightness);

unlock:
	mutex_unlock(&chip->lock);
	return ret;
}

static enum led_brightness lp5817_brightness_get(struct led_classdev *cdev)
{
	struct lp5817_led *led = container_of(cdev, struct lp5817_led, cdev);
	struct lp5817 *chip = led->chip;
	unsigned int brightness = LED_OFF;
	int ret = 0;

	mutex_lock(&chip->lock);
	if (chip->configured && !chip->suspended)
		ret = regmap_read(chip->regmap, LP5817_OUT_PWM(led->output), &brightness);
	mutex_unlock(&chip->lock);

	return ret ? ret : (int)brightness;
}

static void lp5817_power_off(void *data)
{
	struct lp5817 *chip = data;

	mutex_lock(&chip->lock);
	chip->suspended = true;
	if (lp5817_disable(chip))
		dev_warn(chip->dev, "Failed to disable LED outputs\n");
	mutex_unlock(&chip->lock);
}

static int lp5817_probe(struct i2c_client *client)
{
	static const struct regmap_config regmap_config = {
		.reg_bits = 8,
		.val_bits = 8,
		.max_register = LP5817_FLAG,
	};
	struct device *dev = &client->dev;
	unsigned int output, current_ua;
	u8 initial_pwm[LP5817_NUM_OUTPUTS] = {};
	struct lp5817 *chip;
	int ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = dev;
	mutex_init(&chip->lock);
	i2c_set_clientdata(client, chip);

	chip->regmap = devm_regmap_init_i2c(client, &regmap_config);
	if (IS_ERR(chip->regmap))
		return PTR_ERR(chip->regmap);

	device_for_each_child_node_scoped(dev, child) {
		ret = fwnode_property_read_u32(child, "reg", &output);
		if (ret || output >= LP5817_NUM_OUTPUTS || (chip->outputs & BIT(output)))
			return dev_err_probe(dev, -EINVAL, "Invalid or duplicate LED output\n");

		current_ua = LP5817_DEFAULT_CURRENT_UA;
		if (fwnode_property_present(child, "led-max-microamp")) {
			ret = fwnode_property_read_u32(child, "led-max-microamp", &current_ua);
			if (ret)
				return dev_err_probe(dev, ret, "Invalid current property for OUT%u\n",
						     output);
		}

		if (current_ua < LP5817_CURRENT_STEP_UA || current_ua > LP5817_MAX_CURRENT_UA)
			return dev_err_probe(dev, -EINVAL, "Invalid current limit for OUT%u\n",
					     output);

		chip->outputs |= BIT(output);
		chip->dc[output] = current_ua / LP5817_CURRENT_STEP_UA;
		if (led_init_default_state_get(child) == LEDS_DEFSTATE_ON)
			initial_pwm[output] = LP5817_MAX_BRIGHTNESS;
	}

	if (!chip->outputs)
		return dev_err_probe(dev, -EINVAL, "No LED outputs described\n");

	/* TI recommends waiting about 1 ms after VCC comes up. */
	fsleep(1000);
	ret = lp5817_configure(chip);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize LED outputs\n");

	ret = devm_add_action_or_reset(dev, lp5817_power_off, chip);
	if (ret)
		return ret;

	/* Set initial brightness before publishing the LED class devices. */
	for (output = 0; output < LP5817_NUM_OUTPUTS; output++) {
		if (!initial_pwm[output])
			continue;

		ret = regmap_write(chip->regmap, LP5817_OUT_PWM(output), initial_pwm[output]);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to set initial brightness for OUT%u\n",
					     output);
	}

	device_for_each_child_node_scoped(dev, child) {
		struct led_init_data init_data = { .fwnode = child };
		struct lp5817_led *led;

		fwnode_property_read_u32(child, "reg", &output);
		led = &chip->leds[output];
		led->chip = chip;
		led->output = output;
		led->cdev.max_brightness = LP5817_MAX_BRIGHTNESS;
		led->cdev.brightness_set_blocking = lp5817_brightness_set;
		led->cdev.brightness_get = lp5817_brightness_get;

		ret = devm_led_classdev_register_ext(dev, &led->cdev, &init_data);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to register OUT%u\n", output);
	}

	return 0;
}

static void lp5817_shutdown(struct i2c_client *client)
{
	lp5817_power_off(i2c_get_clientdata(client));
}

static int lp5817_suspend(struct device *dev)
{
	struct lp5817 *chip = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&chip->lock);
	ret = lp5817_disable(chip);
	if (!ret)
		chip->suspended = true;
	mutex_unlock(&chip->lock);

	return ret;
}

static int lp5817_resume(struct device *dev)
{
	struct lp5817 *chip = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&chip->lock);
	ret = lp5817_configure(chip);
	chip->suspended = false;
	mutex_unlock(&chip->lock);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(lp5817_pm_ops, lp5817_suspend, lp5817_resume);

static const struct of_device_id lp5817_of_match[] = {
	{ .compatible = "ti,lp5817" },
	{ }
};
MODULE_DEVICE_TABLE(of, lp5817_of_match);

static struct i2c_driver lp5817_driver = {
	.driver = {
		.name = "lp5817",
		.of_match_table = lp5817_of_match,
		.pm = pm_sleep_ptr(&lp5817_pm_ops),
	},
	.probe = lp5817_probe,
	.shutdown = lp5817_shutdown,
};
module_i2c_driver(lp5817_driver);

MODULE_DESCRIPTION("TI LP5817 LED driver");
MODULE_LICENSE("GPL");
