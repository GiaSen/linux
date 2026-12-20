// SPDX-License-Identifier: GPL-2.0-only
/*
 * Battery charger driver for RT5033
 *
 * Copyright (C) 2014 Samsung Electronics, Co., Ltd.
 * Author: Beomho Seo <beomho.seo@samsung.com>
 */

#include <linux/devm-helpers.h>
#include <linux/extcon.h>
#include <linux/iio/consumer.h>
#include <linux/iio/types.h>
#include <linux/interrupt.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <linux/mfd/rt5033-private.h>

#define RT5033_TEMP_POLL_MS		30000
#define RT5033_TEMP_HYSTERESIS_DC	20

struct rt5033_charger_data {
	unsigned int pre_uamp;
	unsigned int pre_uvolt;
	unsigned int const_uvolt;
	unsigned int eoc_uamp;
	unsigned int fast_uamp;
};

struct rt5033_chg_irq_desc {
	const char *name;
	int health;
	bool fault;
};

static const struct rt5033_chg_irq_desc rt5033_chg_irqs[] = {
	{ .name = "vin-ovp", .health = POWER_SUPPLY_HEALTH_OVERVOLTAGE, .fault = true },
	{ .name = "bat-ovp", .health = POWER_SUPPLY_HEALTH_OVERVOLTAGE, .fault = true },
	{ .name = "thermal-shutdown", .health = POWER_SUPPLY_HEALTH_OVERHEAT, .fault = true },
	{ .name = "thermal-reg", .health = POWER_SUPPLY_HEALTH_OVERHEAT, .fault = true },
	{
		.name = "safety-timer",
		.health = POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE,
		.fault = true,
	},
	{ .name = "chg-term", .health = POWER_SUPPLY_HEALTH_GOOD, .fault = false },
	{ .name = "ieoc", .health = POWER_SUPPLY_HEALTH_GOOD, .fault = false },
};

struct rt5033_charger {
	struct device			*dev;
	struct regmap			*regmap;
	struct power_supply		*psy;
	struct rt5033_charger_data	chg;
	struct extcon_dev		*edev;
	struct notifier_block		extcon_nb;
	struct work_struct		extcon_work;
	struct iio_channel		*batt_therm;
	struct delayed_work		temp_work;
	struct mutex			lock;
	int virqs[ARRAY_SIZE(rt5033_chg_irqs)];
	int health;
	int temp_health;
	int temp_min_dc;
	int temp_max_dc;
	bool online;
	bool otg;
	bool mivr_enabled;
	bool user_inhibit;
	bool temp_inhibit;
	u8 cv_regval;
};

static int rt5033_charger_update_chgenb_locked(struct rt5033_charger *charger)
{
	unsigned int val = (charger->user_inhibit || charger->temp_inhibit) ?
			   RT5033_CHG_STAT_CHGENB_MASK : 0;

	return regmap_update_bits(charger->regmap, RT5033_REG_CHG_STAT,
				  RT5033_CHG_STAT_CHGENB_MASK, val);
}

static bool rt5033_charger_has_temp_limits(const struct rt5033_charger *charger)
{
	return charger->batt_therm &&
	       (charger->temp_min_dc != INT_MIN ||
		charger->temp_max_dc != INT_MAX);
}

static int rt5033_charger_get_temp(struct rt5033_charger *charger, int *temp_dc)
{
	int temp_mc, ret;

	if (!IS_ENABLED(CONFIG_IIO) || !charger->batt_therm)
		return -ENODATA;

	ret = iio_read_channel_processed(charger->batt_therm, &temp_mc);
	if (ret < 0)
		return ret;

	*temp_dc = DIV_ROUND_CLOSEST(temp_mc, 100);
	return 0;
}

static int rt5033_charger_set_aicr_locked(struct rt5033_charger *charger,
					  unsigned int aicr)
{
	return regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL1,
				  RT5033_CHGCTRL1_IAICR_MASK, aicr);
}

static int rt5033_get_charger_state(struct rt5033_charger *charger)
{
	struct regmap *regmap = charger->regmap;
	unsigned int reg_data;
	int state;

	if (!regmap)
		return POWER_SUPPLY_STATUS_UNKNOWN;

	regmap_read(regmap, RT5033_REG_CHG_STAT, &reg_data);

	switch (reg_data & RT5033_CHG_STAT_MASK) {
	case RT5033_CHG_STAT_DISCHARGING:
		state = POWER_SUPPLY_STATUS_DISCHARGING;
		break;
	case RT5033_CHG_STAT_CHARGING:
		state = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case RT5033_CHG_STAT_FULL:
		state = POWER_SUPPLY_STATUS_FULL;
		break;
	case RT5033_CHG_STAT_NOT_CHARGING:
		state = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	default:
		state = POWER_SUPPLY_STATUS_UNKNOWN;
	}

	/* For OTG mode, RT5033 would still report "charging" */
	if (charger->otg)
		state = POWER_SUPPLY_STATUS_DISCHARGING;

	return state;
}

static int rt5033_get_charger_type(struct rt5033_charger *charger)
{
	struct regmap *regmap = charger->regmap;
	unsigned int reg_data;
	int state;

	regmap_read(regmap, RT5033_REG_CHG_STAT, &reg_data);

	switch (reg_data & RT5033_CHG_STAT_TYPE_MASK) {
	case RT5033_CHG_STAT_TYPE_FAST:
		state = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	case RT5033_CHG_STAT_TYPE_PRE:
		state = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	default:
		state = POWER_SUPPLY_CHARGE_TYPE_NONE;
	}

	return state;
}

static int rt5033_get_charger_current_limit(struct rt5033_charger *charger)
{
	struct regmap *regmap = charger->regmap;
	unsigned int state, reg_data, data;

	regmap_read(regmap, RT5033_REG_CHG_CTRL5, &reg_data);

	state = (reg_data & RT5033_CHGCTRL5_ICHG_MASK)
		 >> RT5033_CHGCTRL5_ICHG_SHIFT;

	data = RT5033_CHARGER_FAST_CURRENT_MIN +
		RT5033_CHARGER_FAST_CURRENT_STEP_NUM * state;

	return data;
}

static int rt5033_get_charger_input_current_limit(struct rt5033_charger *charger)
{
	unsigned int reg_data;
	int ret;

	ret = regmap_read(charger->regmap, RT5033_REG_CHG_CTRL1, &reg_data);
	if (ret)
		return ret;

	switch (reg_data & RT5033_CHGCTRL1_IAICR_MASK) {
	case RT5033_AICR_100_MODE:
		return 100000;
	case RT5033_AICR_500_MODE:
		return 500000;
	case RT5033_AICR_700_MODE:
		return 700000;
	case RT5033_AICR_900_MODE:
		return 900000;
	case RT5033_AICR_1000_MODE:
		return 1000000;
	case RT5033_AICR_1500_MODE:
		return 1500000;
	case RT5033_AICR_2000_MODE:
	case RT5033_AICR_DISABLE:
	default:
		return 2000000;
	}
}

static u8 rt5033_charger_cv_to_reg(unsigned int uvolt)
{
	if (uvolt <= RT5033_CHARGER_CONST_VOLTAGE_LIMIT_MIN)
		return 0x00;
	if (uvolt >= RT5033_CHARGER_CONST_VOLTAGE_LIMIT_MAX)
		return RT5033_CV_MAX_VOLTAGE;

	return (uvolt - RT5033_CHARGER_CONST_VOLTAGE_LIMIT_MIN) /
	       RT5033_CHARGER_CONST_VOLTAGE_STEP_NUM;
}

static int rt5033_get_charger_const_voltage(struct rt5033_charger *charger)
{
	struct regmap *regmap = charger->regmap;
	unsigned int state, reg_data, data;

	mutex_lock(&charger->lock);
	if (charger->otg) {
		state = charger->cv_regval;
		mutex_unlock(&charger->lock);
	} else {
		mutex_unlock(&charger->lock);
		regmap_read(regmap, RT5033_REG_CHG_CTRL2, &reg_data);
		state = (reg_data & RT5033_CHGCTRL2_CV_MASK) >>
			RT5033_CHGCTRL2_CV_SHIFT;
	}

	data = RT5033_CHARGER_CONST_VOLTAGE_LIMIT_MIN +
		RT5033_CHARGER_CONST_VOLTAGE_STEP_NUM * state;

	return data;
}

static int rt5033_charger_set_const_voltage(struct rt5033_charger *charger,
					    int uvolt)
{
	u8 reg_data;
	int ret;

	if (uvolt < (int)RT5033_CHARGER_CONST_VOLTAGE_LIMIT_MIN ||
	    uvolt > (int)charger->chg.const_uvolt)
		return -EINVAL;

	reg_data = rt5033_charger_cv_to_reg(uvolt);

	mutex_lock(&charger->lock);
	if (!charger->otg) {
		ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL2,
					 RT5033_CHGCTRL2_CV_MASK,
					 reg_data << RT5033_CHGCTRL2_CV_SHIFT);
		if (ret) {
			mutex_unlock(&charger->lock);
			return ret;
		}
	}
	charger->cv_regval = reg_data;
	mutex_unlock(&charger->lock);

	power_supply_changed(charger->psy);
	return 0;
}

static inline int rt5033_init_const_charge(struct rt5033_charger *charger)
{
	struct rt5033_charger_data *chg = &charger->chg;
	int ret;
	unsigned int val;
	u8 reg_data;

	/* Set constant voltage mode */
	if (chg->const_uvolt < RT5033_CHARGER_CONST_VOLTAGE_LIMIT_MIN ||
	    chg->const_uvolt > RT5033_CHARGER_CONST_VOLTAGE_LIMIT_MAX) {
		dev_err(charger->dev,
			"Value 'constant-charge-voltage-max-microvolt' out of range\n");
		return -EINVAL;
	}

	reg_data = rt5033_charger_cv_to_reg(chg->const_uvolt);

	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL2,
			RT5033_CHGCTRL2_CV_MASK,
			reg_data << RT5033_CHGCTRL2_CV_SHIFT);
	if (ret) {
		dev_err(charger->dev, "Failed regmap update\n");
		return -EINVAL;
	}

	/* Store that value for later usage */
	charger->cv_regval = reg_data;

	/* Set end of charge current */
	if (chg->eoc_uamp < RT5033_CHARGER_EOC_MIN ||
	    chg->eoc_uamp > RT5033_CHARGER_EOC_MAX) {
		dev_err(charger->dev,
			"Value 'charge-term-current-microamp' out of range\n");
		return -EINVAL;
	}

	if (chg->eoc_uamp == RT5033_CHARGER_EOC_MIN)
		reg_data = 0x01;
	else if (chg->eoc_uamp == RT5033_CHARGER_EOC_MAX)
		reg_data = 0x07;
	else {
		val = chg->eoc_uamp;
		if (val < RT5033_CHARGER_EOC_REF) {
			val -= RT5033_CHARGER_EOC_MIN;
			val /= RT5033_CHARGER_EOC_STEP_NUM1;
			reg_data = 0x01 + val;
		} else if (val > RT5033_CHARGER_EOC_REF) {
			val -= RT5033_CHARGER_EOC_REF;
			val /= RT5033_CHARGER_EOC_STEP_NUM2;
			reg_data = 0x04 + val;
		} else {
			reg_data = 0x04;
		}
	}

	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL4,
			RT5033_CHGCTRL4_EOC_MASK, reg_data);
	if (ret) {
		dev_err(charger->dev, "Failed regmap update\n");
		return -EINVAL;
	}

	return 0;
}

static inline int rt5033_init_fast_charge(struct rt5033_charger *charger)
{
	struct rt5033_charger_data *chg = &charger->chg;
	int ret;
	unsigned int val;
	u8 reg_data;

	/* Set limit input current */
	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL1,
			RT5033_CHGCTRL1_IAICR_MASK, RT5033_AICR_2000_MODE);
	if (ret) {
		dev_err(charger->dev, "Failed regmap update\n");
		return -EINVAL;
	}

	/* Set fast-charge mode charging current */
	if (chg->fast_uamp < RT5033_CHARGER_FAST_CURRENT_MIN ||
	    chg->fast_uamp > RT5033_CHARGER_FAST_CURRENT_MAX) {
		dev_err(charger->dev,
			"Value 'constant-charge-current-max-microamp' out of range\n");
		return -EINVAL;
	}

	if (chg->fast_uamp == RT5033_CHARGER_FAST_CURRENT_MIN)
		reg_data = 0x00;
	else if (chg->fast_uamp == RT5033_CHARGER_FAST_CURRENT_MAX)
		reg_data = RT5033_CHG_MAX_CURRENT;
	else {
		val = chg->fast_uamp;
		val -= RT5033_CHARGER_FAST_CURRENT_MIN;
		val /= RT5033_CHARGER_FAST_CURRENT_STEP_NUM;
		reg_data = val;
	}

	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL5,
			RT5033_CHGCTRL5_ICHG_MASK,
			reg_data << RT5033_CHGCTRL5_ICHG_SHIFT);
	if (ret) {
		dev_err(charger->dev, "Failed regmap update\n");
		return -EINVAL;
	}

	return 0;
}

static inline int rt5033_init_pre_charge(struct rt5033_charger *charger)
{
	struct rt5033_charger_data *chg = &charger->chg;
	int ret;
	unsigned int val;
	u8 reg_data;

	/* Set pre-charge threshold voltage */
	if (chg->pre_uvolt < RT5033_CHARGER_PRE_THRESHOLD_LIMIT_MIN ||
	    chg->pre_uvolt > RT5033_CHARGER_PRE_THRESHOLD_LIMIT_MAX) {
		dev_err(charger->dev,
			"Value 'precharge-upper-limit-microvolt' out of range\n");
		return -EINVAL;
	}

	if (chg->pre_uvolt == RT5033_CHARGER_PRE_THRESHOLD_LIMIT_MIN)
		reg_data = 0x00;
	else if (chg->pre_uvolt == RT5033_CHARGER_PRE_THRESHOLD_LIMIT_MAX)
		reg_data = 0x0f;
	else {
		val = chg->pre_uvolt;
		val -= RT5033_CHARGER_PRE_THRESHOLD_LIMIT_MIN;
		val /= RT5033_CHARGER_PRE_THRESHOLD_STEP_NUM;
		reg_data = val;
	}

	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL5,
			RT5033_CHGCTRL5_VPREC_MASK, reg_data);
	if (ret) {
		dev_err(charger->dev, "Failed regmap update\n");
		return -EINVAL;
	}

	/* Set pre-charge mode charging current */
	if (chg->pre_uamp < RT5033_CHARGER_PRE_CURRENT_LIMIT_MIN ||
	    chg->pre_uamp > RT5033_CHARGER_PRE_CURRENT_LIMIT_MAX) {
		dev_err(charger->dev,
			"Value 'precharge-current-microamp' out of range\n");
		return -EINVAL;
	}

	if (chg->pre_uamp == RT5033_CHARGER_PRE_CURRENT_LIMIT_MIN)
		reg_data = 0x00;
	else if (chg->pre_uamp == RT5033_CHARGER_PRE_CURRENT_LIMIT_MAX)
		reg_data = RT5033_CHG_MAX_PRE_CURRENT;
	else {
		val = chg->pre_uamp;
		val -= RT5033_CHARGER_PRE_CURRENT_LIMIT_MIN;
		val /= RT5033_CHARGER_PRE_CURRENT_STEP_NUM;
		reg_data = val;
	}

	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL4,
			RT5033_CHGCTRL4_IPREC_MASK,
			reg_data << RT5033_CHGCTRL4_IPREC_SHIFT);
	if (ret) {
		dev_err(charger->dev, "Failed regmap update\n");
		return -EINVAL;
	}

	return 0;
}

static int rt5033_charger_reg_init(struct rt5033_charger *charger)
{
	int ret = 0;

	/* Enable charging termination */
	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL1,
			RT5033_CHGCTRL1_TE_EN_MASK, RT5033_TE_ENABLE);
	if (ret) {
		dev_err(charger->dev, "Failed to enable charging termination.\n");
		return -EINVAL;
	}

	/* Enable 8-hour hardware fast-charge safety timer */
	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL3,
				 RT5033_CHGCTRL3_TIMER_MASK |
				 RT5033_CHGCTRL3_TIMER_EN_MASK,
				 RT5033_FAST_CHARGE_TIMER8 |
				 RT5033_INT_TIMER_ENABLE);
	if (ret) {
		dev_err(charger->dev, "Failed to enable safety timer.\n");
		return -EINVAL;
	}

	/* Ensure charging is enabled in hardware (CHGENB = 0) */
	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_STAT,
				 RT5033_CHG_STAT_CHGENB_MASK, 0);
	if (ret) {
		dev_err(charger->dev, "Failed to clear charge inhibit.\n");
		return -EINVAL;
	}

	/*
	 * Disable minimum input voltage regulation (MIVR), this improves
	 * the charging performance.
	 */
	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL4,
			RT5033_CHGCTRL4_MIVR_MASK, RT5033_CHARGER_MIVR_DISABLE);
	if (ret) {
		dev_err(charger->dev, "Failed to disable MIVR.\n");
		return -EINVAL;
	}

	ret = rt5033_init_pre_charge(charger);
	if (ret)
		return ret;

	ret = rt5033_init_fast_charge(charger);
	if (ret)
		return ret;

	ret = rt5033_init_const_charge(charger);
	if (ret)
		return ret;

	return 0;
}

static int rt5033_charger_set_otg(struct rt5033_charger *charger)
{
	int ret;

	mutex_lock(&charger->lock);

	/* Set OTG boost v_out to 5 volts */
	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL2,
			RT5033_CHGCTRL2_CV_MASK,
			0x37 << RT5033_CHGCTRL2_CV_SHIFT);
	if (ret) {
		dev_err(charger->dev, "Failed set OTG boost v_out\n");
		ret = -EINVAL;
		goto out_unlock;
	}

	/* Set operation mode to OTG */
	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL1,
			RT5033_CHGCTRL1_MODE_MASK, RT5033_BOOST_MODE);
	if (ret) {
		dev_err(charger->dev, "Failed to update OTG mode.\n");
		ret = -EINVAL;
		goto out_unlock;
	}

	/* In case someone switched from charging to OTG directly */
	if (charger->online)
		charger->online = false;
	charger->health = POWER_SUPPLY_HEALTH_GOOD;
	if (charger->temp_inhibit) {
		charger->temp_inhibit = false;
		rt5033_charger_update_chgenb_locked(charger);
	}
	charger->temp_health = POWER_SUPPLY_HEALTH_GOOD;

	charger->otg = true;

out_unlock:
	mutex_unlock(&charger->lock);

	if (!ret && rt5033_charger_has_temp_limits(charger))
		cancel_delayed_work_sync(&charger->temp_work);

	return ret;
}

static int rt5033_charger_unset_otg(struct rt5033_charger *charger)
{
	int ret;
	u8 data;

	/* Restore constant voltage for charging */
	data = charger->cv_regval;
	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL2,
			RT5033_CHGCTRL2_CV_MASK,
			data << RT5033_CHGCTRL2_CV_SHIFT);
	if (ret) {
		dev_err(charger->dev, "Failed to restore constant voltage\n");
		return -EINVAL;
	}

	/* Set operation mode to charging */
	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL1,
			RT5033_CHGCTRL1_MODE_MASK, RT5033_CHARGER_MODE);
	if (ret) {
		dev_err(charger->dev, "Failed to update charger mode.\n");
		return -EINVAL;
	}

	charger->otg = false;

	return 0;
}

static int rt5033_charger_set_charging(struct rt5033_charger *charger,
				       unsigned int aicr)
{
	int ret;

	mutex_lock(&charger->lock);

	/* In case someone switched from OTG to charging directly */
	if (charger->otg) {
		ret = rt5033_charger_unset_otg(charger);
		if (ret) {
			mutex_unlock(&charger->lock);
			return -EINVAL;
		}
	}

	ret = rt5033_charger_set_aicr_locked(charger, aicr);
	if (ret) {
		dev_err(charger->dev, "Failed to set input current limit.\n");
		mutex_unlock(&charger->lock);
		return -EINVAL;
	}

	charger->online = true;

	if (rt5033_charger_has_temp_limits(charger))
		mod_delayed_work(system_wq, &charger->temp_work, 0);

	mutex_unlock(&charger->lock);

	return 0;
}

static int rt5033_charger_set_mivr(struct rt5033_charger *charger,
				   unsigned int aicr)
{
	int ret;

	mutex_lock(&charger->lock);

	/*
	 * When connected via USB connector type SDP (Standard Downstream Port),
	 * the minimum input voltage regulation (MIVR) should be enabled. It
	 * prevents an input voltage drop due to insufficient current provided
	 * by the adapter or USB input. As a downside, it may reduces the
	 * charging current and thus slows the charging.
	 */
	ret = regmap_update_bits(charger->regmap, RT5033_REG_CHG_CTRL4,
			RT5033_CHGCTRL4_MIVR_MASK, RT5033_CHARGER_MIVR_4600MV);
	if (ret) {
		dev_err(charger->dev, "Failed to set MIVR level.\n");
		mutex_unlock(&charger->lock);
		return -EINVAL;
	}

	charger->mivr_enabled = true;

	mutex_unlock(&charger->lock);

	/* Beyond this, do the same steps like setting charging */
	return rt5033_charger_set_charging(charger, aicr);
}

static int rt5033_charger_set_disconnect(struct rt5033_charger *charger)
{
	int ret = 0;

	mutex_lock(&charger->lock);

	/* Disable MIVR if enabled */
	if (charger->mivr_enabled) {
		ret = regmap_update_bits(charger->regmap,
				RT5033_REG_CHG_CTRL4,
				RT5033_CHGCTRL4_MIVR_MASK,
				RT5033_CHARGER_MIVR_DISABLE);
		if (ret) {
			dev_err(charger->dev, "Failed to disable MIVR.\n");
			ret = -EINVAL;
			goto out_unlock;
		}

		charger->mivr_enabled = false;
	}

	if (charger->otg) {
		ret = rt5033_charger_unset_otg(charger);
		if (ret) {
			ret = -EINVAL;
			goto out_unlock;
		}
	}

	/* Reset input current limit to USB 2.0 safe 500 mA default */
	ret = rt5033_charger_set_aicr_locked(charger, RT5033_AICR_500_MODE);
	if (ret) {
		dev_err(charger->dev, "Failed to reset input current limit.\n");
		ret = -EINVAL;
		goto out_unlock;
	}

	if (charger->online)
		charger->online = false;
	charger->health = POWER_SUPPLY_HEALTH_GOOD;
	if (charger->temp_inhibit) {
		charger->temp_inhibit = false;
		rt5033_charger_update_chgenb_locked(charger);
	}
	charger->temp_health = POWER_SUPPLY_HEALTH_GOOD;

out_unlock:
	mutex_unlock(&charger->lock);

	if (!ret && rt5033_charger_has_temp_limits(charger))
		cancel_delayed_work_sync(&charger->temp_work);

	return ret;
}

static enum power_supply_property rt5033_charger_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_ONLINE,
};

static enum power_supply_property rt5033_charger_temp_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_ONLINE,
};

static int rt5033_charger_get_property(struct power_supply *psy,
			enum power_supply_property psp,
			union power_supply_propval *val)
{
	struct rt5033_charger *charger = power_supply_get_drvdata(psy);
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = rt5033_get_charger_state(charger);
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		mutex_lock(&charger->lock);
		if (charger->health != POWER_SUPPLY_HEALTH_GOOD)
			val->intval = charger->health;
		else
			val->intval = charger->temp_health;
		mutex_unlock(&charger->lock);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = rt5033_get_charger_type(charger);
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = rt5033_get_charger_current_limit(charger);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = rt5033_get_charger_input_current_limit(charger);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		val->intval = rt5033_get_charger_const_voltage(charger);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = charger->chg.const_uvolt;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		mutex_lock(&charger->lock);
		val->intval = charger->user_inhibit ?
			      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE :
			      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		mutex_unlock(&charger->lock);
		break;
	case POWER_SUPPLY_PROP_TEMP:
		return rt5033_charger_get_temp(charger, &val->intval);
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = RT5033_CHARGER_MODEL;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = RT5033_MANUFACTURER;
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = charger->online;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int rt5033_charger_set_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       const union power_supply_propval *val)
{
	struct rt5033_charger *charger = power_supply_get_drvdata(psy);
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return rt5033_charger_set_const_voltage(charger, val->intval);
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		if (val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO &&
		    val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)
			return -EINVAL;

		mutex_lock(&charger->lock);
		charger->user_inhibit =
			val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
		ret = rt5033_charger_update_chgenb_locked(charger);
		mutex_unlock(&charger->lock);
		if (!ret)
			power_supply_changed(charger->psy);
		return ret;
	default:
		return -EINVAL;
	}
}

static int rt5033_charger_property_is_writeable(struct power_supply *psy,
						enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR ||
	       psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE;
}

static int rt5033_charger_dt_init(struct rt5033_charger *charger)
{
	struct rt5033_charger_data *chg = &charger->chg;
	struct power_supply_battery_info *info;
	int temp_min, temp_max;
	int ret;

	ret = power_supply_get_battery_info(charger->psy, &info);
	if (ret)
		return dev_err_probe(charger->dev, -EINVAL,
				     "missing battery info\n");

	/* Assign data. Validity will be checked in the init functions. */
	chg->pre_uamp = info->precharge_current_ua;
	chg->fast_uamp = info->constant_charge_current_max_ua;
	chg->eoc_uamp = info->charge_term_current_ua;
	chg->pre_uvolt = info->precharge_voltage_max_uv;
	chg->const_uvolt = info->constant_charge_voltage_max_uv;

	temp_min = info->temp_alert_min != INT_MIN ?
		   info->temp_alert_min : info->temp_min;
	temp_max = info->temp_alert_max != INT_MAX ?
		   info->temp_alert_max : info->temp_max;

	if (temp_min != INT_MIN && temp_max != INT_MAX && temp_min >= temp_max) {
		dev_warn(charger->dev,
			 "ignoring invalid battery temperature range [%d, %d] C\n",
			 temp_min, temp_max);
	} else {
		if (temp_min != INT_MIN)
			charger->temp_min_dc = temp_min * 10;
		if (temp_max != INT_MAX)
			charger->temp_max_dc = temp_max * 10;
	}

	return 0;
}

static void rt5033_charger_temp_work(struct work_struct *work)
{
	struct rt5033_charger *charger =
		container_of(work, struct rt5033_charger, temp_work.work);
	int temp_dc, hyst, ret;
	bool changed = false;

	ret = rt5033_charger_get_temp(charger, &temp_dc);
	if (ret) {
		dev_warn_ratelimited(charger->dev,
				     "failed to read battery temperature: %d\n",
				     ret);
		mutex_lock(&charger->lock);
		if (charger->online)
			schedule_delayed_work(&charger->temp_work,
					      msecs_to_jiffies(RT5033_TEMP_POLL_MS));
		mutex_unlock(&charger->lock);
		return;
	}

	mutex_lock(&charger->lock);
	if (!charger->online) {
		mutex_unlock(&charger->lock);
		return;
	}

	hyst = RT5033_TEMP_HYSTERESIS_DC;
	if (charger->temp_min_dc != INT_MIN &&
	    charger->temp_max_dc != INT_MAX &&
	    charger->temp_max_dc - charger->temp_min_dc <= 2 * hyst)
		hyst = 0;

	if (charger->temp_min_dc != INT_MIN && temp_dc < charger->temp_min_dc) {
		if (!charger->temp_inhibit ||
		    charger->temp_health != POWER_SUPPLY_HEALTH_COLD) {
			dev_warn(charger->dev,
				 "battery temperature %s%d.%d C below minimum, inhibiting charge\n",
				 temp_dc < 0 ? "-" : "",
				 abs(temp_dc) / 10, abs(temp_dc) % 10);
			charger->temp_inhibit = true;
			charger->temp_health = POWER_SUPPLY_HEALTH_COLD;
			rt5033_charger_update_chgenb_locked(charger);
			changed = true;
		}
	} else if (charger->temp_max_dc != INT_MAX &&
		   temp_dc > charger->temp_max_dc) {
		if (!charger->temp_inhibit ||
		    charger->temp_health != POWER_SUPPLY_HEALTH_OVERHEAT) {
			dev_warn(charger->dev,
				 "battery temperature %s%d.%d C above maximum, inhibiting charge\n",
				 temp_dc < 0 ? "-" : "",
				 abs(temp_dc) / 10, abs(temp_dc) % 10);
			charger->temp_inhibit = true;
			charger->temp_health = POWER_SUPPLY_HEALTH_OVERHEAT;
			rt5033_charger_update_chgenb_locked(charger);
			changed = true;
		}
	} else if (charger->temp_inhibit) {
		bool cold_ok = charger->temp_min_dc == INT_MIN ||
			       temp_dc >= charger->temp_min_dc + hyst;
		bool hot_ok = charger->temp_max_dc == INT_MAX ||
			      temp_dc <= charger->temp_max_dc - hyst;

		if (cold_ok && hot_ok) {
			dev_info(charger->dev,
				 "battery temperature %s%d.%d C back in safe range, resuming charge\n",
				 temp_dc < 0 ? "-" : "",
				 abs(temp_dc) / 10, abs(temp_dc) % 10);
			charger->temp_inhibit = false;
			charger->temp_health = POWER_SUPPLY_HEALTH_GOOD;
			rt5033_charger_update_chgenb_locked(charger);
			changed = true;
		}
	}

	schedule_delayed_work(&charger->temp_work,
			      msecs_to_jiffies(RT5033_TEMP_POLL_MS));
	mutex_unlock(&charger->lock);

	if (changed)
		power_supply_changed(charger->psy);
}

static void rt5033_charger_extcon_work(struct work_struct *work)
{
	struct rt5033_charger *charger =
		container_of(work, struct rt5033_charger, extcon_work);
	struct extcon_dev *edev = charger->edev;
	int connector, state;
	int ret;

	for (connector = EXTCON_USB_HOST; connector <= EXTCON_CHG_USB_PD;
	     connector++) {
		state = extcon_get_state(edev, connector);
		if (state == 1)
			break;
	}

	/*
	 * Adding a delay between extcon notification and extcon action. This
	 * makes extcon action execution more reliable. Without the delay the
	 * execution sometimes fails, possibly because the chip is busy or not
	 * ready.
	 */
	msleep(100);

	switch (connector) {
	case EXTCON_CHG_USB_SDP:
	case EXTCON_CHG_USB_SLOW:
		ret = rt5033_charger_set_mivr(charger, RT5033_AICR_500_MODE);
		if (ret) {
			dev_err(charger->dev, "failed to set USB mode\n");
			break;
		}
		dev_info(charger->dev, "USB mode. connector type: %d\n",
			 connector);
		break;
	case EXTCON_CHG_USB_CDP:
		ret = rt5033_charger_set_charging(charger, RT5033_AICR_1500_MODE);
		if (ret) {
			dev_err(charger->dev, "failed to set CDP charging\n");
			break;
		}
		dev_info(charger->dev, "charging. connector type: %d\n",
			 connector);
		break;
	case EXTCON_CHG_USB_DCP:
	case EXTCON_CHG_USB_ACA:
	case EXTCON_CHG_USB_FAST:
	case EXTCON_CHG_WPT:
	case EXTCON_CHG_USB_PD:
		ret = rt5033_charger_set_charging(charger, RT5033_AICR_2000_MODE);
		if (ret) {
			dev_err(charger->dev, "failed to set charging\n");
			break;
		}
		dev_info(charger->dev, "charging. connector type: %d\n",
			 connector);
		break;
	case EXTCON_USB_HOST:
		ret = rt5033_charger_set_otg(charger);
		if (ret) {
			dev_err(charger->dev, "failed to set OTG\n");
			break;
		}
		dev_info(charger->dev, "OTG enabled\n");
		break;
	default:
		ret = rt5033_charger_set_disconnect(charger);
		if (ret) {
			dev_err(charger->dev, "failed to set disconnect\n");
			break;
		}
		dev_info(charger->dev, "disconnected\n");
		break;
	}

	power_supply_changed(charger->psy);
}

static int rt5033_charger_extcon_notifier(struct notifier_block *nb,
					  unsigned long event, void *param)
{
	struct rt5033_charger *charger =
		container_of(nb, struct rt5033_charger, extcon_nb);

	schedule_work(&charger->extcon_work);

	return NOTIFY_OK;
}

static const struct power_supply_desc rt5033_charger_desc = {
	.name = "rt5033-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.properties = rt5033_charger_props,
	.num_properties = ARRAY_SIZE(rt5033_charger_props),
	.get_property = rt5033_charger_get_property,
	.set_property = rt5033_charger_set_property,
	.property_is_writeable = rt5033_charger_property_is_writeable,
};

static const struct power_supply_desc rt5033_charger_temp_desc = {
	.name = "rt5033-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.properties = rt5033_charger_temp_props,
	.num_properties = ARRAY_SIZE(rt5033_charger_temp_props),
	.get_property = rt5033_charger_get_property,
	.set_property = rt5033_charger_set_property,
	.property_is_writeable = rt5033_charger_property_is_writeable,
};

static irqreturn_t rt5033_charger_irq_handler(int irq, void *data)
{
	struct rt5033_charger *charger = data;
	const struct rt5033_chg_irq_desc *desc = NULL;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(rt5033_chg_irqs); i++) {
		if (charger->virqs[i] == irq) {
			desc = &rt5033_chg_irqs[i];
			break;
		}
	}

	if (!desc)
		return IRQ_NONE;

	if (desc->fault) {
		dev_warn(charger->dev, "charger fault event: %s\n", desc->name);
		mutex_lock(&charger->lock);
		charger->health = desc->health;
		mutex_unlock(&charger->lock);
	} else {
		dev_dbg(charger->dev, "charger status event: %s\n", desc->name);
	}

	power_supply_changed(charger->psy);
	return IRQ_HANDLED;
}

static int rt5033_charger_request_irqs(struct platform_device *pdev,
				       struct rt5033_charger *charger)
{
	unsigned int i;
	int irq, ret;

	for (i = 0; i < ARRAY_SIZE(rt5033_chg_irqs); i++) {
		const char *name = rt5033_chg_irqs[i].name;

		irq = platform_get_irq_byname_optional(pdev, name);
		if (irq < 0)
			continue;

		charger->virqs[i] = irq;
		ret = devm_request_threaded_irq(charger->dev, irq, NULL,
						rt5033_charger_irq_handler,
						IRQF_ONESHOT, name, charger);
		if (ret)
			return dev_err_probe(charger->dev, ret,
					     "failed to request irq %s\n", name);
	}

	return 0;
}

static int rt5033_charger_probe(struct platform_device *pdev)
{
	struct rt5033_charger *charger;
	const struct power_supply_desc *desc;
	struct power_supply_config psy_cfg = {};
	struct device_node *np_conn, *np_edev;
	int ret;

	charger = devm_kzalloc(&pdev->dev, sizeof(*charger), GFP_KERNEL);
	if (!charger)
		return -ENOMEM;

	platform_set_drvdata(pdev, charger);
	charger->dev = &pdev->dev;
	charger->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	mutex_init(&charger->lock);
	charger->health = POWER_SUPPLY_HEALTH_GOOD;
	charger->temp_health = POWER_SUPPLY_HEALTH_GOOD;
	charger->temp_min_dc = INT_MIN;
	charger->temp_max_dc = INT_MAX;

	if (IS_ENABLED(CONFIG_IIO)) {
		struct iio_channel *chan;
		enum iio_chan_type type;

		chan = devm_iio_channel_get(charger->dev, "batt-therm");
		if (IS_ERR(chan)) {
			ret = PTR_ERR(chan);
			if (ret != -ENODEV)
				return dev_err_probe(charger->dev, ret,
						     "failed to get batt-therm IIO channel\n");
		} else {
			ret = iio_get_channel_type(chan, &type);
			if (ret)
				return dev_err_probe(charger->dev, ret,
						     "failed to get batt-therm channel type\n");
			if (type != IIO_TEMP)
				return dev_err_probe(charger->dev, -EINVAL,
						     "batt-therm channel is not a temperature channel\n");
			charger->batt_therm = chan;
		}
	}

	desc = charger->batt_therm ? &rt5033_charger_temp_desc : &rt5033_charger_desc;

	psy_cfg.fwnode = dev_fwnode(&pdev->dev);
	psy_cfg.drv_data = charger;

	charger->psy = devm_power_supply_register(charger->dev, desc, &psy_cfg);
	if (IS_ERR(charger->psy))
		return dev_err_probe(charger->dev, PTR_ERR(charger->psy),
				     "Failed to register power supply\n");

	ret = devm_delayed_work_autocancel(charger->dev, &charger->temp_work,
					   rt5033_charger_temp_work);
	if (ret)
		return dev_err_probe(charger->dev, ret,
				     "failed to initialize thermal monitor work\n");

	ret = rt5033_charger_dt_init(charger);
	if (ret)
		return ret;

	ret = rt5033_charger_reg_init(charger);
	if (ret)
		return ret;

	ret = rt5033_charger_request_irqs(pdev, charger);
	if (ret)
		return ret;

	/*
	 * Extcon support is not vital for the charger to work. If no extcon
	 * is available, just emit a warning and leave the probe function.
	 */
	np_conn = of_parse_phandle(pdev->dev.of_node, "richtek,usb-connector", 0);
	np_edev = of_get_parent(np_conn);
	charger->edev = extcon_find_edev_by_node(np_edev);
	of_node_put(np_edev);
	of_node_put(np_conn);
	if (IS_ERR(charger->edev)) {
		dev_warn(charger->dev, "no extcon device found in device-tree\n");
		goto out;
	}

	ret = devm_work_autocancel(charger->dev, &charger->extcon_work,
				   rt5033_charger_extcon_work);
	if (ret) {
		dev_err(charger->dev, "failed to initialize extcon work\n");
		return ret;
	}

	charger->extcon_nb.notifier_call = rt5033_charger_extcon_notifier;
	ret = devm_extcon_register_notifier_all(charger->dev, charger->edev,
						&charger->extcon_nb);
	if (ret) {
		dev_err(charger->dev, "failed to register extcon notifier\n");
		return ret;
	}

	schedule_work(&charger->extcon_work);
out:
	return 0;
}

static const struct platform_device_id rt5033_charger_id[] = {
	{ "rt5033-charger", },
	{ }
};
MODULE_DEVICE_TABLE(platform, rt5033_charger_id);

static const struct of_device_id rt5033_charger_of_match[] = {
	{ .compatible = "richtek,rt5033-charger", },
	{ }
};
MODULE_DEVICE_TABLE(of, rt5033_charger_of_match);

static struct platform_driver rt5033_charger_driver = {
	.driver = {
		.name = "rt5033-charger",
		.of_match_table = rt5033_charger_of_match,
	},
	.probe = rt5033_charger_probe,
	.id_table = rt5033_charger_id,
};
module_platform_driver(rt5033_charger_driver);

MODULE_DESCRIPTION("Richtek RT5033 battery charger driver");
MODULE_AUTHOR("Beomho Seo <beomho.seo@samsung.com>");
MODULE_LICENSE("GPL");
