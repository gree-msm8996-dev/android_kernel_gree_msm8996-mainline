// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PMI8994 QPNP Flash LED driver (SPMI peripheral @ 0xd300).
 *
 * Exposes a standard led-class-flash device (/sys/class/leds/white:flash)
 * driving both dual-tone LED channels (LED0 + LED1) in torch and flash modes.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/led-class-flash.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define FLASH_TYPE_REG			0x04
#define FLASH_TYPE_VAL			0x18

#define FLASH_SUBTYPE_REG		0x05
#define FLASH_SUBTYPE_DUAL		0x01
#define FLASH_SUBTYPE_SINGLE		0x02

#define FLASH_STATUS1_REG		0x08
#define FLASH_STATUS2_REG		0x09
#define FLASH_INT_RT_STS_REG		0x10

#define FLASH_SAFETY_TIMER_REG		0x40
#define FLASH_MAX_CURRENT_REG		0x41
#define FLASH_LED0_CURRENT_REG		0x42
#define FLASH_LED1_CURRENT_REG		0x43
#define FLASH_CLAMP_CURRENT_REG		0x44
#define FLASH_MODULE_ENABLE_CTRL_REG	0x46
#define FLASH_STROBE_CTRL_REG		0x47
#define FLASH_TMR_CTRL_REG		0x48
#define FLASH_HEADROOM_REG		0x4a
#define FLASH_STARTUP_DELAY_REG		0x4b
#define FLASH_MASK_ENABLE_REG		0x4c
#define FLASH_VREG_OK_FORCE_REG		0x4f
#define FLASH_FAULT_DETECT_REG		0x51
#define FLASH_THERMAL_DERATE_REG	0x52
#define FLASH_CURRENT_RAMP_REG		0x54
#define FLASH_VPH_PWR_DROOP_REG		0x5a
#define FLASH_HDRM_SNS_CTRL0_REG	0x5c
#define FLASH_HDRM_SNS_CTRL1_REG	0x5d
#define FLASH_UNLOCK_SECURE_REG		0xd0
#define FLASH_TORCH_REG			0xe4

#define FLASH_CURRENT_MASK		0x7f
#define FLASH_SAFETY_TIMER_MASK		0x7f
#define FLASH_MODULE_ENABLE_MASK	0xe0
#define FLASH_MODULE_ENABLE		0x80
#define FLASH_MODULE_CTRL_DEFAULT	0x60

#define FLASH_STROBE_MASK		0xc0
#define FLASH_LED0_TRIGGER		0x80
#define FLASH_LED1_TRIGGER		0x40
#define FLASH_LED_DISABLE		0x00

#define FLASH_TMR_MASK			0x03
#define FLASH_TMR_SAFETY		0x00

#define FLASH_HEADROOM_MASK		0x03
#define FLASH_STARTUP_DLY_MASK		0x03
#define FLASH_MASK_ENABLE_MASK		0xe0
#define FLASH_MASK_MODULE_MASK2_EN	0x20

#define FLASH_VREG_OK_FORCE_MASK	0xc0
#define FLASH_HW_VREG_OK		0x40
#define FLASH_SW_VREG_OK		0x80

#define FLASH_FAULT_DETECT_MASK		0x80
#define FLASH_THERMAL_DERATE_MASK	0xbf
#define FLASH_CURRENT_RAMP_MASK		0xbf
#define FLASH_VPH_PWR_DROOP_MASK	0xf3

#define FLASH_HDRM_SNS_MASK		0x81
#define FLASH_HDRM_SNS_EN		0x81
#define FLASH_HDRM_SNS_DIS		0x01

#define FLASH_UNLOCK_SECURE_VAL		0xa5
#define FLASH_TORCH_MASK		0x03
#define FLASH_TORCH_ENABLE		0x00
#define FLASH_TORCH_DISABLE		0x03

#define FLASH_TORCH_MAX_LEVEL		0x0f	/* 200 mA */
#define FLASH_MAX_LEVEL			0x4f	/* 1000 mA */
#define FLASH_TORCH_MAX_MA		200
#define FLASH_MAX_MA			1000
#define FLASH_MIN_MA			13

#define FLASH_RAMP_UP_DELAY_US		1000
#define FLASH_RAMP_DN_DELAY_US		2200

struct pmi8994_flash {
	struct device *dev;
	struct regmap *regmap;
	struct regulator *vdd;
	struct led_classdev_flash fled;
	struct mutex lock;
	u32 base;
	u8 subtype;
	bool dual_ch;
	bool vdd_enabled;
	bool torch_on;
	bool flash_on;
	bool sw_vreg_ok;
	u32 ch0_torch_max_ma;
	u32 ch1_torch_max_ma;
	u32 flash_ua;
	u32 flash_timeout_us;
};

static inline int pmi8994_flash_write(struct pmi8994_flash *fl, u16 offset,
				      u8 mask, u8 val)
{
	return regmap_update_bits(fl->regmap, fl->base + offset, mask, val);
}

static int pmi8994_flash_vdd_set(struct pmi8994_flash *fl, bool enable)
{
	int rc;

	if (!fl->vdd)
		return 0;

	if (enable && !fl->vdd_enabled) {
		if (regulator_count_voltages(fl->vdd) > 0) {
			rc = regulator_set_voltage(fl->vdd, 3600000, 3600000);
			if (rc)
				dev_warn(fl->dev, "vdd set_voltage(3.6V) failed: %d\n", rc);
		}
		rc = regulator_enable(fl->vdd);
		if (rc) {
			dev_err(fl->dev, "vdd enable failed: %d\n", rc);
			return rc;
		}
		fl->vdd_enabled = true;
	} else if (!enable && fl->vdd_enabled) {
		regulator_disable(fl->vdd);
		fl->vdd_enabled = false;
	}

	return 0;
}

static int pmi8994_flash_init_hw(struct pmi8994_flash *fl)
{
	int rc;
	u8 vreg_val = fl->sw_vreg_ok ? FLASH_SW_VREG_OK : FLASH_HW_VREG_OK;

	/* Disable module and strobe initially */
	rc = pmi8994_flash_write(fl, FLASH_MODULE_ENABLE_CTRL_REG,
				 FLASH_MODULE_ENABLE_MASK, FLASH_MODULE_CTRL_DEFAULT);
	if (rc)
		return rc;

	rc = pmi8994_flash_write(fl, FLASH_STROBE_CTRL_REG,
				 FLASH_STROBE_MASK, FLASH_LED_DISABLE);
	if (rc)
		return rc;

	/* Safety timer mode */
	rc = pmi8994_flash_write(fl, FLASH_TMR_CTRL_REG,
				 FLASH_TMR_MASK, FLASH_TMR_SAFETY);
	if (rc)
		return rc;

	/* Headroom 500 mV -> (500/100) - 2 = 3 */
	rc = pmi8994_flash_write(fl, FLASH_HEADROOM_REG,
				 FLASH_HEADROOM_MASK, 3);
	if (rc)
		return rc;

	/* Startup delay 128 us -> 3 */
	rc = pmi8994_flash_write(fl, FLASH_STARTUP_DELAY_REG,
				 FLASH_STARTUP_DLY_MASK, 3);
	if (rc)
		return rc;

	/* Clamp current 200 mA -> 200 * 0x4F / 1000 = 0x0F */
	rc = pmi8994_flash_write(fl, FLASH_CLAMP_CURRENT_REG,
				 FLASH_CURRENT_MASK, 0x0f);
	if (rc)
		return rc;

	/* VREG_OK source (HW or SW) */
	rc = pmi8994_flash_write(fl, FLASH_VREG_OK_FORCE_REG,
				 FLASH_VREG_OK_FORCE_MASK, vreg_val);
	if (rc)
		return rc;

	/* Self-check fault detection enabled */
	rc = pmi8994_flash_write(fl, FLASH_FAULT_DETECT_REG,
				 FLASH_FAULT_DETECT_MASK, FLASH_MODULE_ENABLE);
	if (rc)
		return rc;

	/* Mask module control */
	rc = pmi8994_flash_write(fl, FLASH_MASK_ENABLE_REG,
				 FLASH_MASK_ENABLE_MASK, FLASH_MASK_MODULE_MASK2_EN);
	if (rc)
		return rc;

	/* Thermal derate: enabled, 5% rate (4 << 3), 105 C ((105-80)/10 = 2) */
	rc = pmi8994_flash_write(fl, FLASH_THERMAL_DERATE_REG,
				 FLASH_THERMAL_DERATE_MASK,
				 BIT(7) | (4 << 3) | 2);
	if (rc)
		return rc;

	/* Current ramp: enabled, 27 us up (7 << 3), 27 us down (7) */
	rc = pmi8994_flash_write(fl, FLASH_CURRENT_RAMP_REG,
				 FLASH_CURRENT_RAMP_MASK,
				 BIT(7) | (7 << 3) | 7);
	if (rc)
		return rc;

	/* VPH droop: enabled, 3000 mV (((3000-2500)/100)<<4 = 5<<4), 10 us (1) */
	rc = pmi8994_flash_write(fl, FLASH_VPH_PWR_DROOP_REG,
				 FLASH_VPH_PWR_DROOP_MASK,
				 BIT(7) | (5 << 4) | 1);
	if (rc)
		return rc;

	/* Headroom sense initially disabled */
	pmi8994_flash_write(fl, FLASH_HDRM_SNS_CTRL0_REG,
			    FLASH_HDRM_SNS_MASK, FLASH_HDRM_SNS_DIS);
	if (fl->dual_ch)
		pmi8994_flash_write(fl, FLASH_HDRM_SNS_CTRL1_REG,
				    FLASH_HDRM_SNS_MASK, FLASH_HDRM_SNS_DIS);

	return 0;
}

static int pmi8994_flash_disable_locked(struct pmi8994_flash *fl)
{
	int rc;

	rc = pmi8994_flash_write(fl, FLASH_STROBE_CTRL_REG,
				 FLASH_STROBE_MASK, FLASH_LED_DISABLE);
	if (rc)
		return rc;

	usleep_range(FLASH_RAMP_DN_DELAY_US, FLASH_RAMP_DN_DELAY_US + 300);

	pmi8994_flash_write(fl, FLASH_HDRM_SNS_CTRL0_REG,
			    FLASH_HDRM_SNS_MASK, FLASH_HDRM_SNS_DIS);
	if (fl->dual_ch)
		pmi8994_flash_write(fl, FLASH_HDRM_SNS_CTRL1_REG,
				    FLASH_HDRM_SNS_MASK, FLASH_HDRM_SNS_DIS);

	if (fl->torch_on) {
		regmap_write(fl->regmap, fl->base + FLASH_UNLOCK_SECURE_REG,
			     FLASH_UNLOCK_SECURE_VAL);
		pmi8994_flash_write(fl, FLASH_TORCH_REG,
				    FLASH_TORCH_MASK, FLASH_TORCH_DISABLE);
	}

	pmi8994_flash_write(fl, FLASH_MODULE_ENABLE_CTRL_REG,
			    FLASH_MODULE_ENABLE_MASK, FLASH_MODULE_CTRL_DEFAULT);
	pmi8994_flash_write(fl, FLASH_LED0_CURRENT_REG, FLASH_CURRENT_MASK, 0);
	if (fl->dual_ch)
		pmi8994_flash_write(fl, FLASH_LED1_CURRENT_REG, FLASH_CURRENT_MASK, 0);

	fl->torch_on = false;
	fl->flash_on = false;
	pmi8994_flash_vdd_set(fl, false);
	return 0;
}

static int pmi8994_flash_torch_set(struct led_classdev *led_cdev,
				   enum led_brightness brightness)
{
	struct led_classdev_flash *fled_cdev = lcdev_to_flcdev(led_cdev);
	struct pmi8994_flash *fl = container_of(fled_cdev, struct pmi8994_flash, fled);
	u32 ch0_ma, ch1_ma;
	u8 val0, val1, trig;
	int rc;

	mutex_lock(&fl->lock);

	if (brightness == LED_OFF) {
		rc = pmi8994_flash_disable_locked(fl);
		mutex_unlock(&fl->lock);
		return rc;
	}

	rc = pmi8994_flash_vdd_set(fl, true);
	if (rc) {
		mutex_unlock(&fl->lock);
		return rc;
	}

	/* Unlock secure register and enable torch mode */
	rc = regmap_write(fl->regmap, fl->base + FLASH_UNLOCK_SECURE_REG,
			  FLASH_UNLOCK_SECURE_VAL);
	if (rc)
		goto err_disable;

	rc = pmi8994_flash_write(fl, FLASH_TORCH_REG,
				 FLASH_TORCH_MASK, FLASH_TORCH_ENABLE);
	if (rc)
		goto err_disable;

	ch0_ma = clamp_t(u32, DIV_ROUND_CLOSEST(brightness * fl->ch0_torch_max_ma, 255),
			 FLASH_MIN_MA, FLASH_TORCH_MAX_MA);
	val0 = max_t(u8, 1, (u8)(ch0_ma * FLASH_TORCH_MAX_LEVEL / FLASH_TORCH_MAX_MA));
	rc = pmi8994_flash_write(fl, FLASH_LED0_CURRENT_REG, FLASH_CURRENT_MASK, val0);
	if (rc)
		goto err_disable;

	trig = FLASH_LED0_TRIGGER;
	if (fl->dual_ch && fl->ch1_torch_max_ma > 0) {
		ch1_ma = clamp_t(u32, DIV_ROUND_CLOSEST(brightness * fl->ch1_torch_max_ma, 255),
				 FLASH_MIN_MA, FLASH_TORCH_MAX_MA);
		val1 = max_t(u8, 1, (u8)(ch1_ma * FLASH_TORCH_MAX_LEVEL / FLASH_TORCH_MAX_MA));
		rc = pmi8994_flash_write(fl, FLASH_LED1_CURRENT_REG, FLASH_CURRENT_MASK, val1);
		if (rc)
			goto err_disable;
		trig |= FLASH_LED1_TRIGGER;
	}

	rc = pmi8994_flash_write(fl, FLASH_MAX_CURRENT_REG,
				 FLASH_CURRENT_MASK, FLASH_TORCH_MAX_LEVEL);
	if (rc)
		goto err_disable;

	rc = pmi8994_flash_write(fl, FLASH_MODULE_ENABLE_CTRL_REG,
				 FLASH_MODULE_ENABLE_MASK, FLASH_MODULE_ENABLE);
	if (rc)
		goto err_disable;

	pmi8994_flash_write(fl, FLASH_HDRM_SNS_CTRL0_REG,
			    FLASH_HDRM_SNS_MASK, FLASH_HDRM_SNS_EN);
	if (trig & FLASH_LED1_TRIGGER)
		pmi8994_flash_write(fl, FLASH_HDRM_SNS_CTRL1_REG,
				    FLASH_HDRM_SNS_MASK, FLASH_HDRM_SNS_EN);

	rc = pmi8994_flash_write(fl, FLASH_STROBE_CTRL_REG, FLASH_STROBE_MASK, trig);
	if (rc)
		goto err_disable;

	fl->torch_on = true;
	fl->flash_on = false;
	mutex_unlock(&fl->lock);
	return 0;

err_disable:
	fl->torch_on = true;
	pmi8994_flash_disable_locked(fl);
	mutex_unlock(&fl->lock);
	return rc;
}

static int pmi8994_flash_strobe_set(struct led_classdev_flash *fled_cdev, bool state)
{
	struct pmi8994_flash *fl = container_of(fled_cdev, struct pmi8994_flash, fled);
	u32 ma, dur_ms;
	u8 cur_val, tmr_val, trig;
	int rc;

	mutex_lock(&fl->lock);

	if (!state) {
		rc = pmi8994_flash_disable_locked(fl);
		mutex_unlock(&fl->lock);
		return rc;
	}

	if (fl->torch_on)
		pmi8994_flash_disable_locked(fl);

	rc = pmi8994_flash_vdd_set(fl, true);
	if (rc) {
		mutex_unlock(&fl->lock);
		return rc;
	}

	/* Ensure torch bit is disabled before flash strobe */
	regmap_write(fl->regmap, fl->base + FLASH_UNLOCK_SECURE_REG,
		     FLASH_UNLOCK_SECURE_VAL);
	pmi8994_flash_write(fl, FLASH_TORCH_REG, FLASH_TORCH_MASK, FLASH_TORCH_DISABLE);

	ma = clamp_t(u32, fl->flash_ua / 1000, FLASH_MIN_MA, FLASH_MAX_MA);
	if (fl->dual_ch)
		ma = max_t(u32, FLASH_MIN_MA, ma / 2);
	cur_val = max_t(u8, 1, (u8)(ma * FLASH_MAX_LEVEL / FLASH_MAX_MA));

	rc = pmi8994_flash_write(fl, FLASH_LED0_CURRENT_REG, FLASH_CURRENT_MASK, cur_val);
	if (rc)
		goto err_disable;

	trig = FLASH_LED0_TRIGGER;
	if (fl->dual_ch) {
		rc = pmi8994_flash_write(fl, FLASH_LED1_CURRENT_REG, FLASH_CURRENT_MASK, cur_val);
		if (rc)
			goto err_disable;
		trig |= FLASH_LED1_TRIGGER;
	}

	dur_ms = clamp_t(u32, fl->flash_timeout_us / 1000, 10, 1280);
	tmr_val = (u8)((dur_ms - 10) / 10);
	rc = pmi8994_flash_write(fl, FLASH_SAFETY_TIMER_REG, FLASH_SAFETY_TIMER_MASK, tmr_val);
	if (rc)
		goto err_disable;

	rc = pmi8994_flash_write(fl, FLASH_MAX_CURRENT_REG, FLASH_CURRENT_MASK, FLASH_MAX_LEVEL);
	if (rc)
		goto err_disable;

	rc = pmi8994_flash_write(fl, FLASH_MODULE_ENABLE_CTRL_REG,
				 FLASH_MODULE_ENABLE, FLASH_MODULE_ENABLE);
	if (rc)
		goto err_disable;

	usleep_range(FLASH_RAMP_UP_DELAY_US, FLASH_RAMP_UP_DELAY_US + 200);

	pmi8994_flash_write(fl, FLASH_HDRM_SNS_CTRL0_REG,
			    FLASH_HDRM_SNS_MASK, FLASH_HDRM_SNS_EN);
	if (fl->dual_ch)
		pmi8994_flash_write(fl, FLASH_HDRM_SNS_CTRL1_REG,
				    FLASH_HDRM_SNS_MASK, FLASH_HDRM_SNS_EN);

	rc = pmi8994_flash_write(fl, FLASH_STROBE_CTRL_REG, FLASH_STROBE_MASK, trig);
	if (rc)
		goto err_disable;

	fl->flash_on = true;
	mutex_unlock(&fl->lock);
	return 0;

err_disable:
	pmi8994_flash_disable_locked(fl);
	mutex_unlock(&fl->lock);
	return rc;
}

static int pmi8994_flash_strobe_get(struct led_classdev_flash *fled_cdev, bool *state)
{
	struct pmi8994_flash *fl = container_of(fled_cdev, struct pmi8994_flash, fled);
	unsigned int val = 0;
	int rc;

	rc = regmap_read(fl->regmap, fl->base + FLASH_STROBE_CTRL_REG, &val);
	if (rc)
		return rc;

	*state = !!(val & FLASH_STROBE_MASK);
	return 0;
}

static int pmi8994_flash_brightness_set(struct led_classdev_flash *fled_cdev,
					u32 brightness)
{
	struct pmi8994_flash *fl = container_of(fled_cdev, struct pmi8994_flash, fled);

	mutex_lock(&fl->lock);
	fl->flash_ua = brightness;
	mutex_unlock(&fl->lock);
	return 0;
}

static int pmi8994_flash_timeout_set(struct led_classdev_flash *fled_cdev,
				     u32 timeout)
{
	struct pmi8994_flash *fl = container_of(fled_cdev, struct pmi8994_flash, fled);

	mutex_lock(&fl->lock);
	fl->flash_timeout_us = timeout;
	mutex_unlock(&fl->lock);
	return 0;
}

static int pmi8994_flash_fault_get(struct led_classdev_flash *fled_cdev, u32 *fault)
{
	struct pmi8994_flash *fl = container_of(fled_cdev, struct pmi8994_flash, fled);
	unsigned int st1 = 0, st2 = 0;
	int rc;

	rc = regmap_read(fl->regmap, fl->base + FLASH_STATUS1_REG, &st1);
	if (rc)
		return rc;
	rc = regmap_read(fl->regmap, fl->base + FLASH_STATUS2_REG, &st2);
	if (rc)
		return rc;

	*fault = 0;
	if (st1 & BIT(2))
		*fault |= LED_FAULT_SHORT_CIRCUIT;
	if (st1 & BIT(3))
		*fault |= LED_FAULT_TIMEOUT;
	if (st2 & BIT(0))
		*fault |= LED_FAULT_OVER_TEMPERATURE;
	return 0;
}

static const struct led_flash_ops pmi8994_flash_ops = {
	.flash_brightness_set = pmi8994_flash_brightness_set,
	.strobe_set = pmi8994_flash_strobe_set,
	.strobe_get = pmi8994_flash_strobe_get,
	.timeout_set = pmi8994_flash_timeout_set,
	.fault_get = pmi8994_flash_fault_get,
};

static ssize_t reg_dump_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	static const u16 regs[] = {
		0x04, 0x05, 0x08, 0x09, 0x10,
		0x40, 0x41, 0x42, 0x43, 0x44, 0x46, 0x47,
		0x48, 0x4a, 0x4b, 0x4c, 0x4f, 0x51, 0x52, 0x54, 0x5a, 0x5c, 0x5d,
		0xe4,
	};
	struct led_classdev *led_cdev = dev_get_drvdata(dev);
	struct led_classdev_flash *fled_cdev = lcdev_to_flcdev(led_cdev);
	struct pmi8994_flash *fl = container_of(fled_cdev, struct pmi8994_flash, fled);
	int i, len = 0;
	unsigned int val;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		if (regmap_read(fl->regmap, fl->base + regs[i], &val) == 0)
			len += sysfs_emit_at(buf, len, "0x%04x=0x%02x\n",
					     fl->base + regs[i], val);
	}
	return len;
}
static DEVICE_ATTR_RO(reg_dump);

static ssize_t sw_vreg_ok_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct led_classdev *led_cdev = dev_get_drvdata(dev);
	struct led_classdev_flash *fled_cdev = lcdev_to_flcdev(led_cdev);
	struct pmi8994_flash *fl = container_of(fled_cdev, struct pmi8994_flash, fled);

	return sysfs_emit(buf, "%u\n", fl->sw_vreg_ok ? 1 : 0);
}

static ssize_t sw_vreg_ok_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct led_classdev *led_cdev = dev_get_drvdata(dev);
	struct led_classdev_flash *fled_cdev = lcdev_to_flcdev(led_cdev);
	struct pmi8994_flash *fl = container_of(fled_cdev, struct pmi8994_flash, fled);
	bool val;
	int rc;

	rc = kstrtobool(buf, &val);
	if (rc)
		return rc;

	mutex_lock(&fl->lock);
	fl->sw_vreg_ok = val;
	pmi8994_flash_write(fl, FLASH_VREG_OK_FORCE_REG,
			    FLASH_VREG_OK_FORCE_MASK,
			    val ? FLASH_SW_VREG_OK : FLASH_HW_VREG_OK);
	mutex_unlock(&fl->lock);
	return count;
}
static DEVICE_ATTR_RW(sw_vreg_ok);

static struct attribute *pmi8994_flash_attrs[] = {
	&dev_attr_reg_dump.attr,
	&dev_attr_sw_vreg_ok.attr,
	NULL,
};
ATTRIBUTE_GROUPS(pmi8994_flash);

static int pmi8994_flash_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pmi8994_flash *fl;
	struct led_classdev *lcdev;
	struct led_flash_setting *s;
	unsigned int type = 0, subtype = 0;
	int rc;

	fl = devm_kzalloc(dev, sizeof(*fl), GFP_KERNEL);
	if (!fl)
		return -ENOMEM;

	fl->dev = dev;
	mutex_init(&fl->lock);

	fl->regmap = dev_get_regmap(dev->parent, NULL);
	if (!fl->regmap)
		return dev_err_probe(dev, -ENODEV, "Failed to get parent regmap\n");

	rc = fwnode_property_read_u32(dev->fwnode, "reg", &fl->base);
	if (rc)
		return dev_err_probe(dev, rc, "Missing reg property\n");

	rc = regmap_read(fl->regmap, fl->base + FLASH_TYPE_REG, &type);
	if (rc)
		return dev_err_probe(dev, rc, "Failed to read flash type\n");
	if (type != FLASH_TYPE_VAL)
		return dev_err_probe(dev, -ENODEV, "Unexpected flash type 0x%02x\n", type);

	rc = regmap_read(fl->regmap, fl->base + FLASH_SUBTYPE_REG, &subtype);
	if (rc)
		return dev_err_probe(dev, rc, "Failed to read flash subtype\n");

	fl->subtype = (u8)subtype;
	fl->dual_ch = (subtype == FLASH_SUBTYPE_DUAL);
	fl->sw_vreg_ok = fwnode_property_read_bool(dev->fwnode, "qcom,sw-vreg-ok");

	/* Default dual-tone torch currents: at brightness=127 (half), ~80mA + ~20mA */
	fl->ch0_torch_max_ma = 160;
	fl->ch1_torch_max_ma = 40;
	fwnode_property_read_u32(dev->fwnode, "qcom,ch0-torch-max-ma", &fl->ch0_torch_max_ma);
	fwnode_property_read_u32(dev->fwnode, "qcom,ch1-torch-max-ma", &fl->ch1_torch_max_ma);

	fl->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(fl->vdd)) {
		rc = PTR_ERR(fl->vdd);
		if (rc == -ENODEV)
			fl->vdd = NULL;
		else
			return dev_err_probe(dev, rc, "Failed to get vdd regulator\n");
	}

	rc = pmi8994_flash_init_hw(fl);
	if (rc)
		return dev_err_probe(dev, rc, "Failed to init flash hardware\n");

	fl->flash_ua = 625000;
	fl->flash_timeout_us = 1280000;

	s = &fl->fled.brightness;
	s->min = 25000;
	s->max = fl->dual_ch ? 1500000 : 1000000;
	s->step = 12500;
	s->val = fl->flash_ua;

	s = &fl->fled.timeout;
	s->min = 10000;
	s->max = 1280000;
	s->step = 10000;
	s->val = fl->flash_timeout_us;

	fl->fled.ops = &pmi8994_flash_ops;

	lcdev = &fl->fled.led_cdev;
	lcdev->name = "white:flash";
	lcdev->max_brightness = 255;
	lcdev->brightness_set_blocking = pmi8994_flash_torch_set;
	lcdev->flags = LED_DEV_CAP_FLASH;
	lcdev->groups = pmi8994_flash_groups;

	rc = devm_led_classdev_flash_register(dev, &fl->fled);
	if (rc)
		return dev_err_probe(dev, rc, "Failed to register flash LED\n");

	platform_set_drvdata(pdev, fl);
	dev_info(dev, "PMI8994 flash LED registered @0x%04x (subtype=0x%02x dual=%d vdd=%s sw_vreg=%d)\n",
		 fl->base, fl->subtype, fl->dual_ch, fl->vdd ? "yes" : "no", fl->sw_vreg_ok);
	return 0;
}

static void pmi8994_flash_remove(struct platform_device *pdev)
{
	struct pmi8994_flash *fl = platform_get_drvdata(pdev);

	mutex_lock(&fl->lock);
	pmi8994_flash_disable_locked(fl);
	mutex_unlock(&fl->lock);
}

static const struct of_device_id pmi8994_flash_of_match[] = {
	{ .compatible = "qcom,pmi8994-flash-led" },
	{ }
};
MODULE_DEVICE_TABLE(of, pmi8994_flash_of_match);

static struct platform_driver pmi8994_flash_driver = {
	.driver = {
		.name = "leds-qcom-pmi8994-flash",
		.of_match_table = pmi8994_flash_of_match,
	},
	.probe = pmi8994_flash_probe,
	.remove = pmi8994_flash_remove,
};
module_platform_driver(pmi8994_flash_driver);

MODULE_DESCRIPTION("Qualcomm PMI8994 QPNP Flash LED driver");
MODULE_LICENSE("GPL");
