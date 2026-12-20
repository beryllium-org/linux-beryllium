// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Rockchip RK805 PMIC Power Key driver
 *
 * Copyright (c) 2017, Fuzhou Rockchip Electronics Co., Ltd
 *
 * Author: Joseph Chen <chenjh@rock-chips.com>
 */

#include <linux/atomic.h>
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/slab.h>

struct rk805_wake_filter {
	int pmic_irq;
	atomic_t armed;
};

static irqreturn_t pwrkey_fall_irq(int irq, void *_pwr)
{
	struct input_dev *pwr = _pwr;
	struct rk805_wake_filter *filter = input_get_drvdata(pwr);

	/* The input core drops the unmatched release, even after resume. */
	if (filter && atomic_xchg(&filter->armed, 0))
		return IRQ_HANDLED;

	input_report_key(pwr, KEY_POWER, 1);
	input_sync(pwr);

	return IRQ_HANDLED;
}

static irqreturn_t pwrkey_rise_irq(int irq, void *_pwr)
{
	struct input_dev *pwr = _pwr;

	input_report_key(pwr, KEY_POWER, 0);
	input_sync(pwr);

	return IRQ_HANDLED;
}

static int rk805_pwrkey_probe(struct platform_device *pdev)
{
	struct input_dev *pwr;
	int fall_irq, rise_irq;
	int err;

	pwr = devm_input_allocate_device(&pdev->dev);
	if (!pwr) {
		dev_err(&pdev->dev, "Can't allocate power button\n");
		return -ENOMEM;
	}

	pwr->name = "rk805 pwrkey";
	pwr->phys = "rk805_pwrkey/input0";
	pwr->id.bustype = BUS_HOST;
	input_set_capability(pwr, EV_KEY, KEY_POWER);

	if (device_property_read_bool(pdev->dev.parent, "rockchip,suppress-wakeup-key")) {
		struct rk805_wake_filter *filter;

		filter = devm_kzalloc(&pwr->dev, sizeof(*filter), GFP_KERNEL);
		if (!filter)
			return -ENOMEM;

		filter->pmic_irq = fwnode_irq_get(dev_fwnode(pdev->dev.parent), 0);
		if (filter->pmic_irq <= 0)
			return dev_err_probe(&pdev->dev, filter->pmic_irq ?: -EINVAL,
					     "Can't get PMIC interrupt\n");

		input_set_drvdata(pwr, filter);
		platform_set_drvdata(pdev, filter);
	}

	fall_irq = platform_get_irq(pdev, 0);
	if (fall_irq < 0)
		return fall_irq;

	rise_irq = platform_get_irq(pdev, 1);
	if (rise_irq < 0)
		return rise_irq;

	err = devm_request_any_context_irq(&pwr->dev, fall_irq,
					   pwrkey_fall_irq,
					   IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					   "rk805_pwrkey_fall", pwr);
	if (err < 0) {
		dev_err(&pdev->dev, "Can't register fall irq: %d\n", err);
		return err;
	}

	err = devm_request_any_context_irq(&pwr->dev, rise_irq,
					   pwrkey_rise_irq,
					   IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					   "rk805_pwrkey_rise", pwr);
	if (err < 0) {
		dev_err(&pdev->dev, "Can't register rise irq: %d\n", err);
		return err;
	}

	err = input_register_device(pwr);
	if (err) {
		dev_err(&pdev->dev, "Can't register power button: %d\n", err);
		return err;
	}

	return devm_device_init_wakeup(&pdev->dev);
}

static int rk805_pwrkey_set_wake(struct device *dev, bool enable)
{
	int irq;

	if (!device_may_wakeup(dev))
		return 0;

	/* The falling edge is the press. regmap propagates wake to the PMIC IRQ. */
	irq = platform_get_irq(to_platform_device(dev), 0);
	if (irq < 0)
		return irq;

	return irq_set_irq_wake(irq, enable);
}

static int rk805_pwrkey_suspend(struct device *dev)
{
	return rk805_pwrkey_set_wake(dev, true);
}

static int rk805_pwrkey_resume(struct device *dev)
{
	return rk805_pwrkey_set_wake(dev, false);
}

static int rk805_pwrkey_suspend_noirq(struct device *dev)
{
	struct rk805_wake_filter *filter = dev_get_drvdata(dev);

	/* Only a press pending across sleep should be consumed as wake. */
	if (filter && device_may_wakeup(dev))
		atomic_set(&filter->armed, 1);

	return 0;
}

static int rk805_pwrkey_resume_early(struct device *dev)
{
	struct rk805_wake_filter *filter = dev_get_drvdata(dev);

	if (filter && atomic_read(&filter->armed)) {
		/* The parent regmap thread dispatches the nested key IRQs. */
		synchronize_irq(filter->pmic_irq);
		atomic_set(&filter->armed, 0);
	}

	return 0;
}

static const struct dev_pm_ops rk805_pwrkey_pm = {
	/* Changing wake on a nested regmap IRQ may access the bus. */
	SYSTEM_SLEEP_PM_OPS(rk805_pwrkey_suspend, rk805_pwrkey_resume)
	.suspend_noirq = rk805_pwrkey_suspend_noirq,
	.resume_early = rk805_pwrkey_resume_early,
};

static struct platform_driver rk805_pwrkey_driver = {
	.probe	= rk805_pwrkey_probe,
	.driver	= {
		.name = "rk805-pwrkey",
		.pm = pm_sleep_ptr(&rk805_pwrkey_pm),
	},
};
module_platform_driver(rk805_pwrkey_driver);

MODULE_ALIAS("platform:rk805-pwrkey");
MODULE_AUTHOR("Joseph Chen <chenjh@rock-chips.com>");
MODULE_DESCRIPTION("RK805 PMIC Power Key driver");
MODULE_LICENSE("GPL");
