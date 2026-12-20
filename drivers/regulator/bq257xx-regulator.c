// SPDX-License-Identifier: GPL-2.0
/*
 * BQ257XX Battery Charger Driver
 * Copyright (C) 2025 Chris Morgan <macromorgan@hotmail.com>
 */

#include <linux/bitfield.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/mfd/bq257xx.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

struct bq257xx_reg_data {
	struct bq257xx_device *bq;
	struct regulator_dev *bq257xx_reg;
	struct gpio_desc *otg_en_gpio;
	struct regulator_desc desc;
	unsigned int otg_ua;
};

static int bq25703_vbus_get_cur_limit(struct regulator_dev *rdev)
{
	struct regmap *regmap = rdev_get_regmap(rdev);
	int ret;
	unsigned int reg;

	ret = regmap_read(regmap, BQ25703_OTG_CURRENT, &reg);
	if (ret)
		return ret;
	return FIELD_GET(BQ25703_OTG_CUR_MASK, reg) * BQ25703_OTG_CUR_STEP_UA;
}

/*
 * Check if the minimum current and maximum current requested are
 * sane values, then set the register accordingly.
 */
static int bq25703_vbus_set_cur_limit(struct regulator_dev *rdev,
				      int min_uA, int max_uA)
{
	struct regmap *regmap = rdev_get_regmap(rdev);
	unsigned int reg;

	if ((min_uA > BQ25703_OTG_CUR_MAX_UA) || (max_uA < 0))
		return -EINVAL;

	reg = (max_uA / BQ25703_OTG_CUR_STEP_UA);

	/* Catch rounding errors since our step is 50000uA. */
	if ((reg * BQ25703_OTG_CUR_STEP_UA) < min_uA)
		return -EINVAL;

	return regmap_write(regmap, BQ25703_OTG_CURRENT,
			    FIELD_PREP(BQ25703_OTG_CUR_MASK, reg));
}

static int bq25703_vbus_enable(struct regulator_dev *rdev)
{
	struct bq257xx_reg_data *pdata = rdev_get_drvdata(rdev);

	if (pdata->otg_en_gpio)
		gpiod_set_value_cansleep(pdata->otg_en_gpio, 1);
	return regulator_enable_regmap(rdev);
}

static int bq25703_vbus_disable(struct regulator_dev *rdev)
{
	struct bq257xx_reg_data *pdata = rdev_get_drvdata(rdev);

	if (pdata->otg_en_gpio)
		gpiod_set_value_cansleep(pdata->otg_en_gpio, 0);
	return regulator_disable_regmap(rdev);
}

static const struct regulator_ops bq25703_vbus_ops = {
	.enable = bq25703_vbus_enable,
	.disable = bq25703_vbus_disable,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_current_limit = bq25703_vbus_get_cur_limit,
	.set_current_limit = bq25703_vbus_set_cur_limit,
};

static const struct regulator_desc bq25703_vbus_desc = {
	.name = "vbus",
	.of_match = of_match_ptr("vbus"),
	.regulators_node = of_match_ptr("regulators"),
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &bq25703_vbus_ops,
	.min_uV = BQ25703_OTG_VOLT_MIN_UV,
	.uV_step = BQ25703_OTG_VOLT_STEP_UV,
	.n_voltages = BQ25703_OTG_VOLT_NUM_VOLT,
	.enable_mask = BQ25703_EN_OTG_MASK,
	.enable_reg = BQ25703_CHARGE_OPTION_3,
	.enable_val = BQ25703_EN_OTG_MASK,
	.disable_val = 0,
	.vsel_reg = BQ25703_OTG_VOLT,
	.vsel_mask = BQ25703_OTG_VOLT_MASK,
};

/* Fixed 5 V USB source, rounded down to the nearest SC8886 step. */
#define SC8886_VBUS_SEL		(SC8886_OTG_VOLT_MIN_REG + \
				 (5000000 - SC8886_OTG_VOLT_MIN_UV) / SC8886_OTG_VOLT_STEP_UV)
#define SC8886_VBUS_UV		(SC8886_OTG_VOLT_MIN_UV + \
				 (SC8886_VBUS_SEL - SC8886_OTG_VOLT_MIN_REG) * \
				 SC8886_OTG_VOLT_STEP_UV)
#define SC8886_VBUS_MAX_UA	1500000

static int sc8886_set_current_limit(struct regulator_dev *rdev, int min_ua, int max_ua)
{
	struct bq257xx_reg_data *pdata = rdev_get_drvdata(rdev);
	int ret;

	if (min_ua <= 0 || min_ua != max_ua || max_ua > SC8886_VBUS_MAX_UA ||
	    max_ua % BQ25703_OTG_CUR_STEP_UA)
		return -EINVAL;

	guard(mutex)(&pdata->bq->role_lock);
	if (pdata->bq->sourcing)
		return -EBUSY;
	ret = bq25703_vbus_set_cur_limit(rdev, min_ua, max_ua);
	if (!ret)
		pdata->otg_ua = max_ua;

	return ret;
}

static int sc8886_vbus_off(struct bq257xx_reg_data *pdata)
{
	struct bq257xx_device *bq = pdata->bq;
	unsigned int val;
	int ret, err;

	lockdep_assert_held(&bq->role_lock);
	ret = gpiod_set_value_cansleep(pdata->otg_en_gpio, 0);
	err = regmap_clear_bits(bq->regmap, BQ25703_CHARGE_OPTION_3, BQ25703_EN_OTG_MASK);
	ret = ret ?: err;
	ret = ret ?: regmap_read(bq->regmap, BQ25703_CHARGE_OPTION_3, &val);
	if (!ret && (val & BQ25703_EN_OTG_MASK))
		ret = -EIO;
	/* Don't hand control back to the charger on an uncertain shutdown. */
	bq->sourcing = !!ret;

	return ret;
}

static int sc8886_vbus_disable(struct regulator_dev *rdev)
{
	struct bq257xx_reg_data *pdata = rdev_get_drvdata(rdev);

	guard(mutex)(&pdata->bq->role_lock);
	return sc8886_vbus_off(pdata);
}

static int sc8886_check_source(struct regmap *map, unsigned int reg, unsigned int mask,
			       unsigned int expected)
{
	unsigned int val;
	int ret;

	ret = regmap_read(map, reg, &val);
	if (ret)
		return ret;

	return (val & mask) == expected ? 0 : -EIO;
}

static int sc8886_vbus_enable(struct regulator_dev *rdev)
{
	struct bq257xx_reg_data *pdata = rdev_get_drvdata(rdev);
	struct bq257xx_device *bq = pdata->bq;
	struct regmap *map = bq->regmap;
	unsigned int status;
	int ret;

	guard(mutex)(&bq->role_lock);
	if (bq->source_blocked || bq->sourcing || !pdata->otg_ua)
		return -EBUSY;

	/* Never take the input path away from an active charger. */
	ret = sc8886_check_source(map, BQ25703_MANUFACT_DEV_ID, 0xffff, 0x6601);
	ret = ret ?: sc8886_check_source(map, BQ25703_CHARGE_OPTION_0, SC8886_CHRG_INHIBIT,
					SC8886_CHRG_INHIBIT);
	ret = ret ?: sc8886_check_source(map, BQ25703_CHARGE_CURRENT, BQ25703_ICHG_MASK, 0);
	ret = ret ?: sc8886_check_source(map, BQ25703_CHARGE_OPTION_1,
					SC8886_AUTO_WAKEUP_EN | SC8886_RSNS_RAC, 0);
	ret = ret ?: sc8886_check_source(map, BQ25703_CHARGE_OPTION_3, BQ25703_EN_OTG_MASK, 0);
	if (ret)
		return ret;

	ret = regulator_set_voltage_sel_regmap(rdev, SC8886_VBUS_SEL);
	ret = ret ?: bq25703_vbus_set_cur_limit(rdev, pdata->otg_ua, pdata->otg_ua);
	if (ret)
		return ret;
	if (regulator_get_voltage_sel_regmap(rdev) != SC8886_VBUS_SEL ||
	    bq25703_vbus_get_cur_limit(rdev) != pdata->otg_ua)
		return -EIO;

	ret = sc8886_check_source(map, BQ25703_CHARGER_STATUS,
				  BQ25703_STS_AC_STAT | BQ25703_STS_IN_FCHRG |
				  BQ25703_STS_IN_PCHRG | SC8886_STATUS_OTG |
				  SC8886_STATUS_FAULTS, 0);
	if (ret)
		return ret;

	bq->sourcing = true;
	ret = gpiod_set_value_cansleep(pdata->otg_en_gpio, 1);
	ret = ret ?: regulator_enable_regmap(rdev);
	if (!ret)
		ret = regmap_read_poll_timeout(map, BQ25703_CHARGER_STATUS, status,
					       status & (SC8886_STATUS_OTG | SC8886_STATUS_FAULTS),
					       1000, 100000);
	if (!ret && (status & SC8886_STATUS_FAULTS))
		ret = -EIO;
	if (ret && sc8886_vbus_off(pdata))
		dev_err(&bq->client->dev, "Failed to turn off VBUS after boost failure\n");

	return ret;
}

static const struct regulator_ops sc8886_vbus_ops = {
	.enable = sc8886_vbus_enable,
	.disable = sc8886_vbus_disable,
	.is_enabled = regulator_is_enabled_regmap,
	.get_current_limit = bq25703_vbus_get_cur_limit,
	.set_current_limit = sc8886_set_current_limit,
};

/* Get optional GPIO for OTG regulator enable. */
static int bq257xx_reg_dt_parse_gpio(struct platform_device *pdev)
{
	struct device_node *child, *subchild;
	struct bq257xx_reg_data *pdata = platform_get_drvdata(pdev);

	child = of_get_child_by_name(pdev->dev.of_node,
				     pdata->desc.regulators_node);
	if (!child)
		return 0;

	subchild = of_get_child_by_name(child, pdata->desc.of_match);
	of_node_put(child);
	if (!subchild)
		return 0;

	pdata->otg_en_gpio = devm_fwnode_gpiod_get_index(&pdev->dev,
							 of_fwnode_handle(subchild),
							 "enable", 0,
							 GPIOD_OUT_LOW,
							 pdata->desc.of_match);

	of_node_put(subchild);

	if (IS_ERR(pdata->otg_en_gpio) && PTR_ERR(pdata->otg_en_gpio) == -ENOENT)
		pdata->otg_en_gpio = NULL;

	return PTR_ERR_OR_ZERO(pdata->otg_en_gpio);
}

static int bq257xx_regulator_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bq257xx_device *bq = dev_get_drvdata(dev->parent);
	struct bq257xx_reg_data *pdata;
	struct regulator_config cfg = {};
	int ret;

	device_set_of_node_from_dev(&pdev->dev, pdev->dev.parent);

	pdata = devm_kzalloc_obj(&pdev->dev, struct bq257xx_reg_data);
	if (!pdata)
		return -ENOMEM;

	pdata->bq = bq;
	pdata->desc = bq25703_vbus_desc;
	if (bq->type == SC8886) {
		pdata->desc.ops = &sc8886_vbus_ops;
		pdata->desc.fixed_uV = SC8886_VBUS_UV;
		pdata->desc.n_voltages = 1;
	}

	platform_set_drvdata(pdev, pdata);
	ret = bq257xx_reg_dt_parse_gpio(pdev);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get OTG enable GPIO\n");
	if (bq->type == SC8886) {
		guard(mutex)(&bq->role_lock);

		if (!pdata->otg_en_gpio)
			return dev_err_probe(dev, -EINVAL, "Missing SC8886 OTG enable GPIO\n");
		ret = sc8886_vbus_off(pdata);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to disable SC8886 boost\n");
	}

	cfg.dev = &pdev->dev;
	cfg.driver_data = pdata;
	cfg.regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!cfg.regmap)
		return -ENODEV;

	pdata->bq257xx_reg = devm_regulator_register(dev, &pdata->desc, &cfg);
	if (IS_ERR(pdata->bq257xx_reg)) {
		return dev_err_probe(&pdev->dev, PTR_ERR(pdata->bq257xx_reg),
				     "error registering bq257xx regulator");
	}

	return 0;
}

static void bq257xx_regulator_shutdown(struct platform_device *pdev)
{
	struct bq257xx_reg_data *pdata = platform_get_drvdata(pdev);

	if (pdata->bq->type == SC8886 && sc8886_vbus_disable(pdata->bq257xx_reg))
		dev_err(&pdev->dev, "Failed to disable SC8886 boost\n");
}

static struct platform_driver bq257xx_reg_driver = {
	.driver = {
		.name = "bq257xx-regulator",
	},
	.probe = bq257xx_regulator_probe,
	.remove = bq257xx_regulator_shutdown,
	.shutdown = bq257xx_regulator_shutdown,
};

module_platform_driver(bq257xx_reg_driver);

MODULE_DESCRIPTION("bq257xx regulator driver");
MODULE_AUTHOR("Chris Morgan <macromorgan@hotmail.com>");
MODULE_LICENSE("GPL");
