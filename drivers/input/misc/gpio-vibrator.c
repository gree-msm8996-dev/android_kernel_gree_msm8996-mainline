// SPDX-License-Identifier: GPL-2.0-only
/*
 * Simple GPIO-controlled LDO vibrator driver (e.g. Gree G0345D TLMM GPIO 119).
 * Exposes both Linux FF_RUMBLE input device and /sys/class/leds/vibrator
 * timed-output sysfs controls (duration / activate / state) for Android HAL.
 */

#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#define VIB_MAX_TIMEOUT_MS	15000

struct gpio_vibrator {
	struct device *dev;
	struct gpio_desc *en_gpio;
	struct input_dev *input;
	struct led_classdev cdev;
	struct hrtimer timer;
	struct work_struct work;
	struct mutex lock;

	u32 duration_ms;
	bool active;
};

static void gpio_vib_work(struct work_struct *work)
{
	struct gpio_vibrator *vib =
		container_of(work, struct gpio_vibrator, work);
	bool on;

	mutex_lock(&vib->lock);
	on = vib->active;
	gpiod_set_value_cansleep(vib->en_gpio, on ? 1 : 0);
	mutex_unlock(&vib->lock);
}

static enum hrtimer_restart gpio_vib_timer_fn(struct hrtimer *timer)
{
	struct gpio_vibrator *vib =
		container_of(timer, struct gpio_vibrator, timer);

	vib->active = false;
	schedule_work(&vib->work);
	return HRTIMER_NORESTART;
}

static void gpio_vib_start_timed(struct gpio_vibrator *vib, u32 duration_ms)
{
	hrtimer_cancel(&vib->timer);

	if (duration_ms == 0) {
		vib->active = false;
		schedule_work(&vib->work);
		return;
	}

	if (duration_ms > VIB_MAX_TIMEOUT_MS)
		duration_ms = VIB_MAX_TIMEOUT_MS;

	vib->active = true;
	hrtimer_start(&vib->timer, ms_to_ktime(duration_ms), HRTIMER_MODE_REL);
	schedule_work(&vib->work);
}

static int gpio_vib_ff_play(struct input_dev *dev, void *data,
			    struct ff_effect *effect)
{
	struct gpio_vibrator *vib = input_get_drvdata(dev);
	u32 mag;

	if (effect->type != FF_RUMBLE)
		return 0;

	mag = max(effect->u.rumble.strong_magnitude,
		  effect->u.rumble.weak_magnitude);

	hrtimer_cancel(&vib->timer);
	vib->active = (mag > 0);
	schedule_work(&vib->work);
	return 0;
}

static void gpio_vib_led_brightness_set(struct led_classdev *cdev,
					enum led_brightness val)
{
	struct gpio_vibrator *vib =
		container_of(cdev, struct gpio_vibrator, cdev);

	if (val == LED_OFF)
		gpio_vib_start_timed(vib, 0);
	else
		gpio_vib_start_timed(vib, vib->duration_ms ? vib->duration_ms : 50);
}

static ssize_t duration_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct gpio_vibrator *vib =
		container_of(cdev, struct gpio_vibrator, cdev);

	return sysfs_emit(buf, "%u\n", vib->duration_ms);
}

static ssize_t duration_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct gpio_vibrator *vib =
		container_of(cdev, struct gpio_vibrator, cdev);
	u32 val;
	int rc;

	rc = kstrtou32(buf, 10, &val);
	if (rc)
		return rc;

	vib->duration_ms = min_t(u32, val, VIB_MAX_TIMEOUT_MS);
	return count;
}
static DEVICE_ATTR_RW(duration);

static ssize_t activate_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct gpio_vibrator *vib =
		container_of(cdev, struct gpio_vibrator, cdev);

	return sysfs_emit(buf, "%d\n", vib->active ? 1 : 0);
}

static ssize_t activate_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct gpio_vibrator *vib =
		container_of(cdev, struct gpio_vibrator, cdev);
	u32 val;
	int rc;

	rc = kstrtou32(buf, 10, &val);
	if (rc)
		return rc;

	if (val)
		gpio_vib_start_timed(vib, vib->duration_ms ? vib->duration_ms : 20);
	else
		gpio_vib_start_timed(vib, 0);

	return count;
}
static DEVICE_ATTR_RW(activate);

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct gpio_vibrator *vib =
		container_of(cdev, struct gpio_vibrator, cdev);

	return sysfs_emit(buf, "%d\n", vib->active ? 1 : 0);
}

static ssize_t state_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR_RW(state);

static struct attribute *gpio_vib_led_attrs[] = {
	&dev_attr_duration.attr,
	&dev_attr_activate.attr,
	&dev_attr_state.attr,
	NULL,
};
ATTRIBUTE_GROUPS(gpio_vib_led);

static int gpio_vibrator_probe(struct platform_device *pdev)
{
	struct gpio_vibrator *vib;
	int rc;

	vib = devm_kzalloc(&pdev->dev, sizeof(*vib), GFP_KERNEL);
	if (!vib)
		return -ENOMEM;

	vib->dev = &pdev->dev;
	vib->en_gpio = devm_gpiod_get(&pdev->dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(vib->en_gpio))
		return dev_err_probe(&pdev->dev, PTR_ERR(vib->en_gpio),
				     "failed to get enable gpio\n");

	mutex_init(&vib->lock);
	INIT_WORK(&vib->work, gpio_vib_work);
	hrtimer_setup(&vib->timer, gpio_vib_timer_fn, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

	vib->input = devm_input_allocate_device(&pdev->dev);
	if (!vib->input)
		return -ENOMEM;

	vib->input->name = "gpio-vibrator";
	vib->input->id.bustype = BUS_HOST;
	input_set_drvdata(vib->input, vib);
	input_set_capability(vib->input, EV_FF, FF_RUMBLE);

	rc = input_ff_create_memless(vib->input, NULL, gpio_vib_ff_play);
	if (rc)
		return dev_err_probe(&pdev->dev, rc, "failed to create ff_memless\n");

	rc = input_register_device(vib->input);
	if (rc)
		return dev_err_probe(&pdev->dev, rc, "failed to register input dev\n");

	vib->cdev.name = "vibrator";
	vib->cdev.max_brightness = LED_FULL;
	vib->cdev.brightness_set = gpio_vib_led_brightness_set;
	vib->cdev.groups = gpio_vib_led_groups;

	rc = devm_led_classdev_register(&pdev->dev, &vib->cdev);
	if (rc)
		return dev_err_probe(&pdev->dev, rc, "failed to register led classdev\n");

	platform_set_drvdata(pdev, vib);
	dev_info(&pdev->dev, "GPIO LDO vibrator ready\n");
	return 0;
}

static void gpio_vibrator_remove(struct platform_device *pdev)
{
	struct gpio_vibrator *vib = platform_get_drvdata(pdev);

	hrtimer_cancel(&vib->timer);
	cancel_work_sync(&vib->work);
	gpiod_set_value_cansleep(vib->en_gpio, 0);
}

static int gpio_vibrator_suspend(struct device *dev)
{
	struct gpio_vibrator *vib = dev_get_drvdata(dev);

	hrtimer_cancel(&vib->timer);
	cancel_work_sync(&vib->work);
	mutex_lock(&vib->lock);
	vib->active = false;
	gpiod_set_value_cansleep(vib->en_gpio, 0);
	mutex_unlock(&vib->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(gpio_vibrator_pm_ops, gpio_vibrator_suspend, NULL);

static const struct of_device_id gpio_vibrator_of_match[] = {
	{ .compatible = "gpio-vibrator" },
	{ }
};
MODULE_DEVICE_TABLE(of, gpio_vibrator_of_match);

static struct platform_driver gpio_vibrator_driver = {
	.driver = {
		.name = "gpio-vibrator",
		.of_match_table = gpio_vibrator_of_match,
		.pm = pm_sleep_ptr(&gpio_vibrator_pm_ops),
	},
	.probe = gpio_vibrator_probe,
	.remove = gpio_vibrator_remove,
};
module_platform_driver(gpio_vibrator_driver);

MODULE_DESCRIPTION("GPIO LDO vibrator driver");
MODULE_LICENSE("GPL");
