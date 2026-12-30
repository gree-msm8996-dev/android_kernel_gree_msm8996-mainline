// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goodix Fingerprint AP power/reset/IRQ/SPI-clock driver
 * matching the Gree G0345D stock /dev/goodix_fp ioctl & SIGIO fasync ABI.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/uaccess.h>

#define GF_IOC_MAGIC		'G'

struct gf_key {
	u32 key;
	u32 value;
};

#define GF_IOC_DISABLE_IRQ	_IO(GF_IOC_MAGIC, 0)
#define GF_IOC_ENABLE_IRQ	_IO(GF_IOC_MAGIC, 1)
#define GF_IOC_SETSPEED		_IOW(GF_IOC_MAGIC, 2, u32)
#define GF_IOC_RESET		_IOW(GF_IOC_MAGIC, 3, u32)
#define GF_IOC_COOL_BOOT	_IO(GF_IOC_MAGIC, 4)
#define GF_IOC_SEND_KEY		_IOW(GF_IOC_MAGIC, 5, struct gf_key)
#define GF_IOC_READ_PM_FB	_IO(GF_IOC_MAGIC, 8)
#define GF_IOC_POWER_ON		_IO(GF_IOC_MAGIC, 9)
#define GF_IOC_POWER_OFF	_IO(GF_IOC_MAGIC, 10)

struct goodix_fp_dev {
	struct device *dev;
	struct miscdevice misc;
	struct input_dev *input;
	struct gpio_desc *pwr_gpio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *irq_gpio;
	struct clk *core_clk;
	struct clk *iface_clk;
	struct fasync_struct *async;
	struct mutex lock;
	int irq;
	bool irq_enabled;
	bool powered;
	bool clk_enabled;
};

static int gf_clk_enable(struct goodix_fp_dev *gf)
{
	int ret;

	if (gf->clk_enabled)
		return 0;
	ret = clk_prepare_enable(gf->iface_clk);
	if (ret) {
		dev_err(gf->dev, "failed to enable iface_clk: %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(gf->core_clk);
	if (ret) {
		dev_err(gf->dev, "failed to enable core_clk: %d\n", ret);
		clk_disable_unprepare(gf->iface_clk);
		return ret;
	}
	gf->clk_enabled = true;
	return 0;
}

static void gf_clk_disable(struct goodix_fp_dev *gf)
{
	if (!gf->clk_enabled)
		return;
	clk_disable_unprepare(gf->core_clk);
	clk_disable_unprepare(gf->iface_clk);
	gf->clk_enabled = false;
}

static int gf_power_on(struct goodix_fp_dev *gf)
{
	int ret;

	if (gf->powered)
		return 0;
	if (gf->pwr_gpio)
		gpiod_set_value_cansleep(gf->pwr_gpio, 1);
	msleep(10);
	ret = gf_clk_enable(gf);
	if (ret)
		return ret;
	gf->powered = true;
	dev_info(gf->dev, "power on ok\n");
	return 0;
}

static void gf_power_off(struct goodix_fp_dev *gf)
{
	if (!gf->powered)
		return;
	gf_clk_disable(gf);
	if (gf->pwr_gpio)
		gpiod_set_value_cansleep(gf->pwr_gpio, 0);
	msleep(10);
	gf->powered = false;
	dev_info(gf->dev, "power off\n");
}

static void gf_hw_reset(struct goodix_fp_dev *gf, u32 delay_ms)
{
	if (!gf->reset_gpio)
		return;
	if (delay_ms < 3)
		delay_ms = 3;
	if (delay_ms > 500)
		delay_ms = 500;
	gpiod_set_value_cansleep(gf->reset_gpio, 0);
	msleep(delay_ms);
	gpiod_set_value_cansleep(gf->reset_gpio, 1);
	msleep(10);
}

static void gf_enable_irq_locked(struct goodix_fp_dev *gf)
{
	if (!gf->irq_enabled && gf->irq > 0) {
		enable_irq(gf->irq);
		gf->irq_enabled = true;
	}
}

static void gf_disable_irq_locked(struct goodix_fp_dev *gf)
{
	if (gf->irq_enabled && gf->irq > 0) {
		disable_irq_nosync(gf->irq);
		gf->irq_enabled = false;
	}
}

static irqreturn_t gf_irq_handler(int irq, void *handle)
{
	struct goodix_fp_dev *gf = handle;

	pm_wakeup_event(gf->dev, 1000);
	if (gf->async)
		kill_fasync(&gf->async, SIGIO, POLL_IN);
	return IRQ_HANDLED;
}

static int gf_fasync(int fd, struct file *filp, int mode)
{
	struct goodix_fp_dev *gf = container_of(filp->private_data,
						struct goodix_fp_dev, misc);

	return fasync_helper(fd, filp, mode, &gf->async);
}

static int gf_open(struct inode *inode, struct file *filp)
{
	struct goodix_fp_dev *gf = container_of(filp->private_data,
						struct goodix_fp_dev, misc);

	mutex_lock(&gf->lock);
	gf_power_on(gf);
	gf_hw_reset(gf, 5);
	mutex_unlock(&gf->lock);
	return 0;
}

static int gf_release(struct inode *inode, struct file *filp)
{
	struct goodix_fp_dev *gf = container_of(filp->private_data,
						struct goodix_fp_dev, misc);

	fasync_helper(-1, filp, 0, &gf->async);
	return 0;
}

static long gf_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct goodix_fp_dev *gf = container_of(filp->private_data,
						struct goodix_fp_dev, misc);
	int ret = 0;

	mutex_lock(&gf->lock);
	switch (cmd) {
	case GF_IOC_DISABLE_IRQ:
		gf_disable_irq_locked(gf);
		break;
	case GF_IOC_ENABLE_IRQ:
		gf_enable_irq_locked(gf);
		break;
	case GF_IOC_SETSPEED: {
		u32 speed = 0;

		if (copy_from_user(&speed, (void __user *)arg, sizeof(speed))) {
			ret = -EFAULT;
			break;
		}
		if (speed == 0)
			speed = 1000000;
		if (speed < 1000)
			speed *= 1000000;
		if (speed > 8000000)
			speed = 8000000;
		clk_set_rate(gf->core_clk, speed);
		break;
	}
	case GF_IOC_RESET: {
		u32 delay_ms = 5;

		if (arg && copy_from_user(&delay_ms, (void __user *)arg, sizeof(delay_ms))) {
			ret = -EFAULT;
			break;
		}
		gf_hw_reset(gf, delay_ms);
		break;
	}
	case GF_IOC_COOL_BOOT:
		gf_power_off(gf);
		msleep(10);
		ret = gf_power_on(gf);
		if (!ret)
			gf_hw_reset(gf, 5);
		break;
	case GF_IOC_SEND_KEY: {
		struct gf_key gk;

		if (copy_from_user(&gk, (void __user *)arg, sizeof(gk))) {
			ret = -EFAULT;
			break;
		}
		if (gf->input) {
			input_report_key(gf->input, gk.key, gk.value);
			input_sync(gf->input);
		}
		break;
	}
	case GF_IOC_READ_PM_FB: {
		u32 fb_state = 0;

		if (arg && copy_to_user((void __user *)arg, &fb_state, sizeof(fb_state)))
			ret = -EFAULT;
		break;
	}
	case GF_IOC_POWER_ON:
		ret = gf_power_on(gf);
		break;
	case GF_IOC_POWER_OFF:
		gf_power_off(gf);
		break;
	default:
		dev_warn(gf->dev, "unsupported ioctl 0x%x\n", cmd);
		ret = -ENOTTY;
		break;
	}
	mutex_unlock(&gf->lock);
	return ret;
}

static const struct file_operations gf_fops = {
	.owner = THIS_MODULE,
	.open = gf_open,
	.release = gf_release,
	.unlocked_ioctl = gf_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.fasync = gf_fasync,
};

static int goodix_fp_probe(struct platform_device *pdev)
{
	struct goodix_fp_dev *gf;
	int ret;

	gf = devm_kzalloc(&pdev->dev, sizeof(*gf), GFP_KERNEL);
	if (!gf)
		return -ENOMEM;

	gf->dev = &pdev->dev;
	mutex_init(&gf->lock);
	platform_set_drvdata(pdev, gf);

	gf->core_clk = devm_clk_get(&pdev->dev, "core_clk");
	if (IS_ERR(gf->core_clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(gf->core_clk), "missing core_clk\n");

	gf->iface_clk = devm_clk_get(&pdev->dev, "iface_clk");
	if (IS_ERR(gf->iface_clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(gf->iface_clk), "missing iface_clk\n");

	clk_set_rate(gf->core_clk, 1000000);

	gf->pwr_gpio = devm_gpiod_get_optional(&pdev->dev, "pwr", GPIOD_OUT_LOW);
	if (IS_ERR(gf->pwr_gpio))
		return dev_err_probe(&pdev->dev, PTR_ERR(gf->pwr_gpio), "missing pwr gpio\n");

	gf->reset_gpio = devm_gpiod_get_optional(&pdev->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gf->reset_gpio))
		return dev_err_probe(&pdev->dev, PTR_ERR(gf->reset_gpio), "missing reset gpio\n");

	gf->irq_gpio = devm_gpiod_get(&pdev->dev, "irq", GPIOD_IN);
	if (IS_ERR(gf->irq_gpio))
		return dev_err_probe(&pdev->dev, PTR_ERR(gf->irq_gpio), "missing irq gpio\n");

	gf->irq = gpiod_to_irq(gf->irq_gpio);
	if (gf->irq < 0)
		return dev_err_probe(&pdev->dev, gf->irq, "failed to get irq\n");

	device_init_wakeup(&pdev->dev, true);

	ret = devm_request_threaded_irq(&pdev->dev, gf->irq, NULL, gf_irq_handler,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					"goodix_fp", gf);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "failed to request irq %d\n", gf->irq);

	disable_irq_nosync(gf->irq);
	gf->irq_enabled = false;
	enable_irq_wake(gf->irq);

	gf->input = devm_input_allocate_device(&pdev->dev);
	if (gf->input) {
		gf->input->name = "qwerty";
		__set_bit(EV_KEY, gf->input->evbit);
		__set_bit(KEY_HOME, gf->input->keybit);
		__set_bit(KEY_POWER, gf->input->keybit);
		__set_bit(KEY_LEFT, gf->input->keybit);
		__set_bit(KEY_RIGHT, gf->input->keybit);
		if (input_register_device(gf->input))
			gf->input = NULL;
	}

	gf->misc.minor = MISC_DYNAMIC_MINOR;
	gf->misc.name = "goodix_fp";
	gf->misc.fops = &gf_fops;
	gf->misc.mode = 0660;
	ret = misc_register(&gf->misc);
	if (ret)
		return ret;

	dev_info(&pdev->dev, "probed /dev/goodix_fp (irq=%d)\n", gf->irq);
	return 0;
}

static void goodix_fp_remove(struct platform_device *pdev)
{
	struct goodix_fp_dev *gf = platform_get_drvdata(pdev);

	misc_deregister(&gf->misc);
	gf_power_off(gf);
}

static const struct of_device_id goodix_fp_of_match[] = {
	{ .compatible = "goodix,fingerprint" },
	{ }
};
MODULE_DEVICE_TABLE(of, goodix_fp_of_match);

static struct platform_driver goodix_fp_driver = {
	.probe = goodix_fp_probe,
	.remove = goodix_fp_remove,
	.driver = {
		.name = "goodix_fp",
		.of_match_table = goodix_fp_of_match,
	},
};
module_platform_driver(goodix_fp_driver);

MODULE_DESCRIPTION("Goodix Fingerprint AP power/reset/IRQ/SPI-clock driver");
MODULE_LICENSE("GPL");
