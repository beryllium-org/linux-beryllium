// SPDX-License-Identifier: GPL-2.0
/*
 * BQ257XX Battery Charger Driver
 * Copyright (C) 2025 Chris Morgan <macromorgan@hotmail.com>
 */

#include <linux/bitfield.h>
#include <linux/byteorder/generic.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/mfd/bq257xx.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/timekeeping.h>
#include <linux/types.h>
#include <linux/workqueue.h>

/* Forward declaration of driver data. */
struct bq257xx_chg;

/**
 * struct bq257xx_chip_info - chip specific routines
 * @default_iindpm_uA: default input current limit in microamps
 * @bq257xx_hw_init: init function for hw
 * @bq257xx_hw_shutdown: shutdown function for hw
 * @bq257xx_get_state: get and update state of hardware
 * @bq257xx_get_ichg: get maximum charge current (in uA)
 * @bq257xx_set_ichg: set maximum charge current (in uA)
 * @bq257xx_get_vbatreg: get maximum charge voltage (in uV)
 * @bq257xx_set_vbatreg: set maximum charge voltage (in uV)
 * @bq257xx_get_iindpm: get maximum input current (in uA)
 * @bq257xx_set_iindpm: set maximum input current (in uA)
 * @bq257xx_get_cur: get battery current from ADC (in uA)
 * @bq257xx_get_vbat: get battery voltage from ADC (in uV)
 * @bq257xx_get_min_vsys: get minimum system voltage (in uV)
 */
struct bq257xx_chip_info {
	int default_iindpm_uA;
	int (*bq257xx_hw_init)(struct bq257xx_chg *pdata);
	void (*bq257xx_hw_shutdown)(struct bq257xx_chg *pdata);
	int (*bq257xx_get_state)(struct bq257xx_chg *pdata);
	int (*bq257xx_get_ichg)(struct bq257xx_chg *pdata, int *intval);
	int (*bq257xx_set_ichg)(struct bq257xx_chg *pdata, int ichg);
	int (*bq257xx_get_vbatreg)(struct bq257xx_chg *pdata, int *intval);
	int (*bq257xx_set_vbatreg)(struct bq257xx_chg *pdata, int vbatreg);
	int (*bq257xx_get_iindpm)(struct bq257xx_chg *pdata, int *intval);
	int (*bq257xx_set_iindpm)(struct bq257xx_chg *pdata, int iindpm);
	int (*bq257xx_get_cur)(struct bq257xx_chg *pdata, int *intval);
	int (*bq257xx_get_vbat)(struct bq257xx_chg *pdata, int *intval);
	int (*bq257xx_get_min_vsys)(struct bq257xx_chg *pdata, int *intval);
};

/* Charge policy and active register settings, protected by the MFD role_lock. */
struct sc8886_session {
	struct delayed_work monitor;
	const char *battery_model;
	int precharge_uv;
	int precharge_ua;
	time64_t precharge_deadline;
	bool precharging;
	bool precharge_timed_out;
	int temp_min;
	int temp_max;
	enum {
		SC8886_NORMAL,
		SC8886_COLD,
		SC8886_COOL,
		SC8886_WARM,
		SC8886_HOT,
	} zone;
	bool warm_full;
	int target_uv;
	int limit_ua;
	int current_ua;
	int voltage_uv;
	int end_threshold;
	int input_uv;
	int input_ua;
	bool ready;
	bool inhibited;
	bool full;
	bool active;
	bool charging_seen;
	bool fault;
	bool inhibit_failed;
	bool suspended;
};

/**
 * struct bq257xx_chg - driver data for charger
 * @chip: hw specific functions
 * @bq: parent MFD device
 * @charger: power supply device
 * @dev: charger platform device
 * @online: charger input is present
 * @charging: charger is actively charging the battery
 * @fast_charge: charger is in fast charge mode
 * @pre_charge: charger is in pre-charge mode
 * @overvoltage: overvoltage fault detected
 * @ov_fault: charger reports over voltage fault
 * @batoc_fault: charger reports battery over current fault
 * @oc_fault: charger reports over current fault
 * @usb_type: USB type reported from parent power supply
 * @supplied: Status of parent power supply
 * @iindpm_max: maximum input current limit (uA)
 * @vbat_max: maximum charge voltage (uV)
 * @ichg_max: maximum charge current (uA)
 * @vsys_min: minimum system voltage (uV)
 * @input_stopped: ignore late supplier notifications during teardown
 * @session: SC8886 charging policy and watchdog
 */
struct bq257xx_chg {
	const struct bq257xx_chip_info *chip;
	struct bq257xx_device *bq;
	struct power_supply *charger;
	struct device *dev;
	bool online;
	bool charging;
	bool fast_charge;
	bool pre_charge;
	bool overvoltage;
	bool ov_fault;
	bool batoc_fault;
	bool oc_fault;
	int usb_type;
	int supplied;
	u32 iindpm_max;
	u32 vbat_max;
	u32 ichg_max;
	u32 vsys_min;
	bool input_stopped;
	struct sc8886_session session;
};

/**
 * bq25792_read16() - Read a 16-bit value from device register
 * @pdata: driver platform data
 * @reg: register address to read from
 * @val: pointer to store the register value
 *
 * Read a 16-bit big-endian value from the BQ25792 device via regmap
 * and convert to CPU byte order.
 *
 * Return: Returns 0 on success or error on failure to read.
 */
static int bq25792_read16(struct bq257xx_chg *pdata, unsigned int reg, u16 *val)
{
	__be16 regval;
	int ret;

	ret = regmap_raw_read(pdata->bq->regmap, reg, &regval, sizeof(regval));
	if (ret)
		return ret;

	*val = be16_to_cpu(regval);
	return 0;
}

/**
 * bq25792_write16() - Write a 16-bit value to device register
 * @pdata: driver platform data
 * @reg: register address to write to
 * @val: 16-bit value to write in CPU byte order
 *
 * Convert the value to big-endian and write a 16-bit value to the
 * BQ25792 device via regmap.
 *
 * Return: Returns 0 on success or error on failure to write.
 */
static int bq25792_write16(struct bq257xx_chg *pdata, unsigned int reg, u16 val)
{
	__be16 regval = cpu_to_be16(val);
	int ret;

	ret = regmap_raw_write(pdata->bq->regmap, reg, &regval, sizeof(regval));
	if (ret)
		return ret;

	return 0;
}

/**
 * bq25703_get_state() - Get the current state of the device
 * @pdata: driver platform data
 *
 * Get the current state of the charger. Check if the charger is
 * powered, what kind of charge state (if any) the device is in,
 * and if there are any active faults.
 *
 * Return: Returns 0 on success, or error on failure to read device.
 */
static int bq25703_get_state(struct bq257xx_chg *pdata)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(pdata->bq->regmap, BQ25703_CHARGER_STATUS, &reg);
	if (ret)
		return ret;

	/* Faults can clear on read. Don't let a status query hide a trip. */
	if (pdata->bq->type == SC8886 && pdata->session.ready &&
	    (reg & SC8886_STATUS_FAULTS)) {
		pdata->session.fault = true;
		if (pdata->session.active)
			mod_delayed_work(system_highpri_wq, &pdata->session.monitor, 0);
	}

	pdata->online = reg & BQ25703_STS_AC_STAT;
	pdata->fast_charge = reg & BQ25703_STS_IN_FCHRG;
	pdata->pre_charge = reg & BQ25703_STS_IN_PCHRG;
	pdata->charging = pdata->fast_charge || pdata->pre_charge;
	pdata->ov_fault = reg & BQ25703_STS_FAULT_ACOV;
	pdata->batoc_fault = reg & BQ25703_STS_FAULT_BATOC;
	pdata->overvoltage = pdata->ov_fault || pdata->batoc_fault;
	pdata->oc_fault = reg & BQ25703_STS_FAULT_ACOC;

	return 0;
}

/**
 * bq25792_get_state() - Get the current state of the device
 * @pdata: driver platform data
 *
 * Get the current state of the BQ25792 charger by reading status
 * registers. Updates the online, charging, overvoltage, and fault
 * status fields in the driver data structure.
 *
 * Return: Returns 0 on success or error on failure to read device.
 */
static int bq25792_get_state(struct bq257xx_chg *pdata)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(pdata->bq->regmap, BQ25792_REG1B_CHARGER_STATUS_0, &reg);
	if (ret)
		return ret;

	pdata->online = reg & BQ25792_REG1B_PG_STAT;

	ret = regmap_read(pdata->bq->regmap, BQ25792_REG1C_CHARGER_STATUS_1, &reg);
	if (ret)
		return ret;

	pdata->charging = reg & BQ25792_REG1C_CHG_STAT_MASK;

	ret = regmap_read(pdata->bq->regmap, BQ25792_REG20_FAULT_STATUS_0, &reg);
	if (ret)
		return ret;

	pdata->overvoltage = reg & BQ25792_REG20_OVERVOLTAGE_MASK;
	pdata->oc_fault = reg & BQ25792_REG20_OVERCURRENT_MASK;

	return 0;
}

/**
 * bq25703_get_min_vsys() - Get the minimum system voltage
 * @pdata: driver platform data
 * @intval: value for minimum voltage
 *
 * Return: Returns 0 on success or error on failure to read.
 */
static int bq25703_get_min_vsys(struct bq257xx_chg *pdata, int *intval)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(pdata->bq->regmap, BQ25703_MIN_VSYS,
			  &reg);
	if (ret)
		return ret;

	reg = FIELD_GET(BQ25703_MINVSYS_MASK, reg);
	*intval = (reg * BQ25703_MINVSYS_STEP_UV) + BQ25703_MINVSYS_MIN_UV;

	return ret;
}

/**
 * bq25792_get_min_vsys() - Get the minimum system voltage
 * @pdata: driver platform data
 * @intval: pointer to store the minimum voltage value
 *
 * Read the current minimum system voltage setting from the device
 * and return it in microvolts.
 *
 * Return: Returns 0 on success or error on failure to read.
 */
static int bq25792_get_min_vsys(struct bq257xx_chg *pdata, int *intval)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(pdata->bq->regmap, BQ25792_REG00_MIN_SYS_VOLTAGE, &reg);
	if (ret)
		return ret;

	reg = FIELD_GET(BQ25792_REG00_VSYSMIN_MASK, reg);
	*intval = (reg * BQ25792_MINVSYS_STEP_UV) + BQ25792_MINVSYS_MIN_UV;

	return ret;
}

/**
 * bq25703_set_min_vsys() - Set the minimum system voltage
 * @pdata: driver platform data
 * @vsys: voltage value to set in uV.
 *
 * This function takes a requested minimum system voltage value, clamps
 * it between the user defined minimum system value and the maximum supported
 * value by the charger, and then writes the value to the appropriate register.
 *
 * Return: Returns 0 on success or error if an error occurs.
 */
static int bq25703_set_min_vsys(struct bq257xx_chg *pdata, int vsys)
{
	unsigned int reg;
	int vsys_min = pdata->vsys_min;

	vsys = clamp(vsys, vsys_min, BQ25703_MINVSYS_MAX_UV);
	reg = ((vsys - BQ25703_MINVSYS_MIN_UV) / BQ25703_MINVSYS_STEP_UV);
	reg = FIELD_PREP(BQ25703_MINVSYS_MASK, reg);

	return regmap_write(pdata->bq->regmap, BQ25703_MIN_VSYS,
			    reg);
}

/**
 * bq25792_set_min_vsys() - Set the minimum system voltage
 * @pdata: driver platform data
 * @vsys: voltage value to set in uV
 *
 * Set the minimum system voltage by clamping the requested value
 * between device limits and writing to the appropriate register.
 *
 * Return: Returns 0 on success or error on failure to write.
 */
static int bq25792_set_min_vsys(struct bq257xx_chg *pdata, int vsys)
{
	unsigned int reg;
	int vsys_min = pdata->vsys_min;

	vsys = clamp(vsys, vsys_min, BQ25792_MINVSYS_MAX_UV);
	reg = ((vsys - BQ25792_MINVSYS_MIN_UV) / BQ25792_MINVSYS_STEP_UV);
	reg = FIELD_PREP(BQ25792_REG00_VSYSMIN_MASK, reg);

	return regmap_write(pdata->bq->regmap,
			    BQ25792_REG00_MIN_SYS_VOLTAGE, reg);
}

/**
 * bq25703_get_cur() - Get the reported current from the battery
 * @pdata: driver platform data
 * @intval: value of reported battery current
 *
 * Read the reported current from the battery. Since value is always
 * positive set sign to negative if discharging.
 *
 * Return: Returns 0 on success or error if unable to read value.
 */
static int bq25703_get_cur(struct bq257xx_chg *pdata, int *intval)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(pdata->bq->regmap, BQ25703_ADCIBAT_CHG, &reg);
	if (ret < 0)
		return ret;

	if (pdata->online)
		*intval = FIELD_GET(BQ25703_ADCIBAT_CHG_MASK, reg) *
			  BQ25703_ADCIBAT_CHG_STEP_UA;
	else
		*intval = -(FIELD_GET(BQ25703_ADCIBAT_DISCHG_MASK, reg) *
			    BQ25703_ADCIBAT_DIS_STEP_UA);

	return ret;
}

/**
 * bq25792_get_cur() - Get the reported current from the battery
 * @pdata: driver platform data
 * @intval: pointer to store the battery current value
 *
 * Read the current ADC value from the device representing the battery
 * charge or discharge current and return it in microamps.
 *
 * Return: Returns 0 on success or error on failure to read.
 */
static int bq25792_get_cur(struct bq257xx_chg *pdata, int *intval)
{
	u16 reg;
	int ret;

	ret = bq25792_read16(pdata, BQ25792_REG33_IBAT_ADC, &reg);
	if (ret < 0)
		return ret;

	*intval = (s16)reg * BQ25792_ADCIBAT_STEP_UA;

	return ret;
}

/**
 * bq25703_get_ichg_cur() - Get the maximum reported charge current
 * @pdata: driver platform data
 * @intval: value of maximum reported charge current
 *
 * Get the maximum reported charge current from the battery.
 *
 * Return: Returns 0 on success or error if unable to read value.
 */
static int bq25703_get_ichg_cur(struct bq257xx_chg *pdata, int *intval)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(pdata->bq->regmap, BQ25703_CHARGE_CURRENT, &reg);
	if (ret)
		return ret;

	*intval = FIELD_GET(BQ25703_ICHG_MASK, reg) * BQ25703_ICHG_STEP_UA;

	return ret;
}

/**
 * bq25792_get_ichg_cur() - Get the maximum reported charge current
 * @pdata: driver platform data
 * @intval: pointer to store the maximum charge current value
 *
 * Read the programmed maximum charge current limit from the device.
 *
 * Return: Returns 0 on success or error on failure to read value.
 */
static int bq25792_get_ichg_cur(struct bq257xx_chg *pdata, int *intval)
{
	u16 reg;
	int ret;

	ret = bq25792_read16(pdata, BQ25792_REG03_CHARGE_CURRENT_LIMIT, &reg);
	if (ret)
		return ret;

	*intval = FIELD_GET(BQ25792_REG03_ICHG_MASK, reg) *
		  BQ25792_ICHG_STEP_UA;

	return ret;
}

/**
 * bq25703_set_ichg_cur() - Set the maximum charge current
 * @pdata: driver platform data
 * @ichg: current value to set in uA.
 *
 * This function takes a requested maximum charge current value, clamps
 * it between the minimum supported value by the charger and a user
 * defined maximum charging value, and then writes the value to the
 * appropriate register.
 *
 * Return: Returns 0 on success or error if an error occurs.
 */
static int bq25703_set_ichg_cur(struct bq257xx_chg *pdata, int ichg)
{
	unsigned int reg;
	int ichg_max = pdata->ichg_max;

	ichg = clamp(ichg, BQ25703_ICHG_MIN_UA, ichg_max);
	reg = FIELD_PREP(BQ25703_ICHG_MASK, (ichg / BQ25703_ICHG_STEP_UA));

	return regmap_write(pdata->bq->regmap, BQ25703_CHARGE_CURRENT,
			    reg);
}

/**
 * bq25792_set_ichg_cur() - Set the maximum charge current
 * @pdata: driver platform data
 * @ichg: current value to set in uA
 *
 * Set the maximum charge current by clamping the requested value
 * between device limits and writing to the appropriate register.
 *
 * Return: Returns 0 on success or error on failure to write.
 */
static int bq25792_set_ichg_cur(struct bq257xx_chg *pdata, int ichg)
{
	int ichg_max = pdata->ichg_max;
	u16 reg;

	ichg = clamp(ichg, BQ25792_ICHG_MIN_UA, ichg_max);
	reg = FIELD_PREP(BQ25792_REG03_ICHG_MASK,
			 (ichg / BQ25792_ICHG_STEP_UA));

	return bq25792_write16(pdata, BQ25792_REG03_CHARGE_CURRENT_LIMIT, reg);
}

/**
 * bq25703_get_chrg_volt() - Get the maximum set charge voltage
 * @pdata: driver platform data
 * @intval: maximum charge voltage value
 *
 * Return: Returns 0 on success or error if unable to read value.
 */
static int bq25703_get_chrg_volt(struct bq257xx_chg *pdata, int *intval)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(pdata->bq->regmap, BQ25703_MAX_CHARGE_VOLT,
			  &reg);
	if (ret)
		return ret;

	*intval = FIELD_GET(BQ25703_MAX_CHARGE_VOLT_MASK, reg) *
		  BQ25703_VBATREG_STEP_UV;

	return ret;
}

/**
 * bq25792_get_chrg_volt() - Get the maximum set charge voltage
 * @pdata: driver platform data
 * @intval: pointer to store the maximum charge voltage value
 *
 * Read the current charge voltage limit from the device.
 *
 * Return: Returns 0 on success or error on failure to read value.
 */
static int bq25792_get_chrg_volt(struct bq257xx_chg *pdata, int *intval)
{
	u16 reg;
	int ret;

	ret = bq25792_read16(pdata, BQ25792_REG01_CHARGE_VOLTAGE_LIMIT, &reg);
	if (ret)
		return ret;

	*intval = FIELD_GET(BQ25792_REG01_VREG_MASK, reg) *
		  BQ25792_VBATREG_STEP_UV;

	return ret;
}

/**
 * bq25703_set_chrg_volt() - Set the maximum charge voltage
 * @pdata: driver platform data
 * @vbat: voltage value to set in uV.
 *
 * This function takes a requested maximum charge voltage value, clamps
 * it between the minimum supported value by the charger and a user
 * defined maximum charging value, and then writes the value to the
 * appropriate register.
 *
 * Return: Returns 0 on success or error if an error occurs.
 */
static int bq25703_set_chrg_volt(struct bq257xx_chg *pdata, int vbat)
{
	unsigned int reg;
	int vbat_max = pdata->vbat_max;

	vbat = clamp(vbat, BQ25703_VBATREG_MIN_UV, vbat_max);

	reg = FIELD_PREP(BQ25703_MAX_CHARGE_VOLT_MASK,
			 (vbat / BQ25703_VBATREG_STEP_UV));

	return regmap_write(pdata->bq->regmap, BQ25703_MAX_CHARGE_VOLT,
			    reg);
}

/**
 * bq25792_set_chrg_volt() - Set the maximum charge voltage
 * @pdata: driver platform data
 * @vbat: voltage value to set in uV
 *
 * Set the maximum charge voltage by clamping the requested value
 * between device limits and writing to the appropriate register.
 *
 * Return: Returns 0 on success or error on failure to write.
 */
static int bq25792_set_chrg_volt(struct bq257xx_chg *pdata, int vbat)
{
	int vbat_max = pdata->vbat_max;
	u16 reg;

	vbat = clamp(vbat, BQ25792_VBATREG_MIN_UV, vbat_max);

	reg = FIELD_PREP(BQ25792_REG01_VREG_MASK,
			 (vbat / BQ25792_VBATREG_STEP_UV));

	return bq25792_write16(pdata, BQ25792_REG01_CHARGE_VOLTAGE_LIMIT, reg);
}

/**
 * bq25703_get_iindpm() - Get the maximum set input current
 * @pdata: driver platform data
 * @intval: maximum input current value
 *
 * Read the actual input current limit from the device into intval.
 * This can differ from the value programmed due to some autonomous
 * functions that may be enabled (but are not currently). This is why
 * there is a different register used.
 *
 * Return: Returns 0 on success or error if unable to read register
 * value.
 */
static int bq25703_get_iindpm(struct bq257xx_chg *pdata, int *intval)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(pdata->bq->regmap, BQ25703_IIN_DPM, &reg);
	if (ret)
		return ret;

	reg = FIELD_GET(BQ25703_IINDPM_MASK, reg);
	*intval = (reg * BQ25703_IINDPM_STEP_UA) + BQ25703_IINDPM_OFFSET_UA;

	return ret;
}

/**
 * bq25792_get_iindpm() - Get the maximum set input current
 * @pdata: driver platform data
 * @intval: pointer to store the maximum input current value
 *
 * Read the current input current limit from the device.
 *
 * Return: Returns 0 on success or error on failure to read value.
 */
static int bq25792_get_iindpm(struct bq257xx_chg *pdata, int *intval)
{
	u16 reg;
	int ret;

	ret = bq25792_read16(pdata, BQ25792_REG06_INPUT_CURRENT_LIMIT, &reg);
	if (ret)
		return ret;

	reg = FIELD_GET(BQ25792_REG06_IINDPM_MASK, reg);
	*intval = reg * BQ25792_IINDPM_STEP_UA;

	return ret;
}

/**
 * bq25703_set_iindpm() - Set the maximum input current
 * @pdata: driver platform data
 * @iindpm: current value in uA.
 *
 * This function takes a requested maximum input current value, clamps
 * it between the minimum supported value by the charger and a user
 * defined maximum input value, and then writes the value to the
 * appropriate register.
 *
 * Return: Returns 0 on success or error if an error occurs.
 */
static int bq25703_set_iindpm(struct bq257xx_chg *pdata, int iindpm)
{
	unsigned int reg;
	int iindpm_max = pdata->iindpm_max;

	iindpm = clamp(iindpm, BQ25703_IINDPM_MIN_UA, iindpm_max);

	reg = ((iindpm - BQ25703_IINDPM_OFFSET_UA) / BQ25703_IINDPM_STEP_UA);

	return regmap_write(pdata->bq->regmap, BQ25703_IIN_HOST,
			    FIELD_PREP(BQ25703_IINDPM_MASK, reg));
}

/**
 * bq25792_set_iindpm() - Set the maximum input current
 * @pdata: driver platform data
 * @iindpm: current value in uA
 *
 * Set the maximum input current by clamping the requested value
 * between device limits and writing to the appropriate register.
 *
 * Return: Returns 0 on success or error on failure to write.
 */
static int bq25792_set_iindpm(struct bq257xx_chg *pdata, int iindpm)
{
	u16 reg;
	int iindpm_max = pdata->iindpm_max;

	iindpm = clamp(iindpm, BQ25792_IINDPM_MIN_UA, iindpm_max);

	reg = iindpm / BQ25792_IINDPM_STEP_UA;

	return bq25792_write16(pdata, BQ25792_REG06_INPUT_CURRENT_LIMIT,
			       FIELD_PREP(BQ25792_REG06_IINDPM_MASK, reg));
}

static int sc8886_expect(struct regmap *map, unsigned int reg, unsigned int mask,
			 unsigned int expected)
{
	unsigned int value;
	int ret;

	ret = regmap_read(map, reg, &value);
	if (ret)
		return ret;

	return (value & mask) == expected ? 0 : -EIO;
}

/* Do not rely on either the inhibit bit or zero ICHG alone. */
static int sc8886_inhibit(struct bq257xx_chg *pdata)
{
	struct regmap *map = pdata->bq->regmap;
	int ret, err;

	pdata->session.active = false;
	pdata->session.charging_seen = false;
	ret = regmap_set_bits(map, BQ25703_CHARGE_OPTION_0,
			      SC8886_CHRG_INHIBIT | SC8886_EN_IDPM);
	err = regmap_clear_bits(map, BQ25703_CHARGE_CURRENT, BQ25703_ICHG_MASK);
	ret = ret ?: err;
	err = regmap_clear_bits(map, BQ25703_CHARGE_OPTION_1, SC8886_AUTO_WAKEUP_EN);
	ret = ret ?: err;
	ret = ret ?: sc8886_expect(map, BQ25703_CHARGE_OPTION_0, SC8886_CHRG_INHIBIT,
				    SC8886_CHRG_INHIBIT);
	ret = ret ?: sc8886_expect(map, BQ25703_CHARGE_CURRENT, BQ25703_ICHG_MASK, 0);
	ret = ret ?: sc8886_expect(map, BQ25703_CHARGE_OPTION_1, SC8886_AUTO_WAKEUP_EN, 0);
	pdata->session.inhibit_failed = !!ret;
	if (ret) {
		pdata->session.fault = true;
		dev_err_ratelimited(pdata->dev, "Charge inhibit not verified: %d\n", ret);
		if (pdata->session.ready && !pdata->session.suspended)
			mod_delayed_work(system_highpri_wq, &pdata->session.monitor,
					 msecs_to_jiffies(500));
	}

	return ret;
}

/* Every supplier or ACOK event ends the session, even on a rapid replug. */
static int sc8886_set_input(struct bq257xx_chg *pdata, int uv, int ua)
{
	struct regmap *map = pdata->bq->regmap;
	unsigned int limit;
	int ret, err;

	ret = sc8886_inhibit(pdata);
	err = regmap_update_bits(map, BQ25703_CHARGE_OPTION_3,
				 SC8886_EN_ICO_MODE | BQ25703_EN_OTG_MASK, 0);
	ret = ret ?: err;

	/* Leave about 10% headroom for cable drop on each fixed supply. */
	switch (uv) {
	case 20000000:
		limit = 18048000;
		/* Limit the input power to 50 W at 20 V. */
		ua = min(ua, 2500000);
		break;
	case 15000000:
		limit = 13504000;
		break;
	case 12000000:
		limit = 10816000;
		break;
	case 9000000:
		limit = 8192000;
		break;
	default:
		/* Unknown or disconnected supply: use the minimum current. */
		ua = 0;
		fallthrough;
	case 5000000:
		limit = 4544000;
		break;
	}
	limit = (limit - SC8886_VINDPM_OFFSET_UV) / SC8886_VINDPM_STEP_UV;
	err = regmap_update_bits(map, BQ25703_INPUT_VOLTAGE, SC8886_VINDPM_MASK,
				 FIELD_PREP(SC8886_VINDPM_MASK, limit));
	ret = ret ?: err;

	/* The BQ25703 encoding reserves one 50 mA step versus rkr3. */
	err = bq25703_set_iindpm(pdata, ret ? 0 : ua);
	pdata->session.input_uv = uv;
	pdata->session.input_ua = ret || err ? 0 : min_t(int, ua, pdata->iindpm_max);
	return ret ?: err;
}

static int sc8886_sync_input(struct bq257xx_chg *pdata, struct power_supply *psy)
{
	union power_supply_propval val;
	int ret, uv = 0, ua = 0;

	pdata->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	/* TCPM reports ONLINE=1 for fixed contracts, not active PPS or AVS. */
	ret = power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_ONLINE, &val);
	if (ret || val.intval != 1)
		goto apply;

	ret = power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_USB_TYPE, &val);
	if (ret)
		goto apply;
	/* USB_TYPE also describes advertised capabilities of a fixed source. */
	switch (val.intval) {
	case POWER_SUPPLY_USB_TYPE_C:
	case POWER_SUPPLY_USB_TYPE_PD:
	case POWER_SUPPLY_USB_TYPE_PD_DRP:
	case POWER_SUPPLY_USB_TYPE_PD_PPS:
	case POWER_SUPPLY_USB_TYPE_PD_SPR_AVS:
	case POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS:
		break;
	default:
		goto apply;
	}
	pdata->usb_type = val.intval;

	ret = power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val);
	if (ret)
		goto apply;
	uv = val.intval;
	if (uv != 5000000 && pdata->usb_type == POWER_SUPPLY_USB_TYPE_C)
		goto apply;

	ret = power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_CURRENT_MAX, &val);
	if (ret || val.intval <= 0)
		goto apply;
	ua = val.intval;

	/* A change of contract can race the individual property reads. */
	ret = power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_ONLINE, &val);
	if (ret || val.intval != 1) {
		ua = 0;
		goto apply;
	}
	ret = power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val);
	if (ret || val.intval != uv) {
		ua = 0;
		goto apply;
	}
	/* TCPM can reduce the current budget without changing voltage. */
	ret = power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_CURRENT_MAX, &val);
	if (ret || val.intval <= 0)
		ua = 0;
	else
		ua = min(ua, val.intval);

apply:
	/* Code zero is the minimum input limit, not an electrical disconnect. */
	if (!ret)
		ret = sc8886_set_input(pdata, uv, ua);
	if (ret) {
		int err = sc8886_set_input(pdata, 0, 0);

		if (err)
			dev_err_ratelimited(pdata->dev, "Cannot restore minimum input: %d\n", err);
	}

	return ret;
}

/**
 * bq25703_get_vbat() - Get the reported voltage from the battery
 * @pdata: driver platform data
 * @intval: value of reported battery voltage
 *
 * Read value of battery voltage into intval.
 *
 * Return: Returns 0 on success or error if unable to read value.
 */
static int bq25703_get_vbat(struct bq257xx_chg *pdata, int *intval)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(pdata->bq->regmap, BQ25703_ADCVSYSVBAT, &reg);
	if (ret)
		return ret;

	reg = FIELD_GET(BQ25703_ADCVBAT_MASK, reg);
	*intval = (reg * BQ25703_ADCVSYSVBAT_STEP) + BQ25703_ADCVSYSVBAT_OFFSET_UV;

	return ret;
}

/**
 * bq25792_get_vbat() - Get the reported voltage from the battery
 * @pdata: driver platform data
 * @intval: pointer to store the battery voltage value
 *
 * Read the current ADC value representing the battery voltage
 * and return it in microvolts.
 *
 * Return: Returns 0 on success or error on failure to read value.
 */
static int bq25792_get_vbat(struct bq257xx_chg *pdata, int *intval)
{
	u16 reg;
	int ret;

	ret = bq25792_read16(pdata, BQ25792_REG3B_VBAT_ADC, &reg);
	if (ret)
		return ret;

	*intval = reg * BQ25792_ADCVSYSVBAT_STEP_UV;

	return ret;
}

/**
 * bq25703_hw_init() - Set all the required registers to init the charger
 * @pdata: driver platform data
 *
 * Initialize the BQ25703 by first disabling the watchdog timer (which
 * shuts off the charger in the absence of periodic writes). Then, set
 * the charge current, charge voltage, minimum system voltage, and
 * input current limit. Disable low power mode to allow ADCs and
 * interrupts. Enable the ADC, start the ADC, set the ADC scale to
 * full, and enable each individual ADC channel.
 *
 * Return: Returns 0 on success or error code on error.
 */
static int bq25703_hw_init(struct bq257xx_chg *pdata)
{
	struct regmap *regmap = pdata->bq->regmap;
	int ret = 0;

	regmap_update_bits(regmap, BQ25703_CHARGE_OPTION_0,
			   BQ25703_WDTMR_ADJ_MASK,
			   FIELD_PREP(BQ25703_WDTMR_ADJ_MASK,
			   BQ25703_WDTMR_DISABLE));

	ret = pdata->chip->bq257xx_set_ichg(pdata, pdata->ichg_max);
	if (ret)
		return ret;

	ret = pdata->chip->bq257xx_set_vbatreg(pdata, pdata->vbat_max);
	if (ret)
		return ret;

	ret = bq25703_set_min_vsys(pdata, pdata->vsys_min);
	if (ret)
		return ret;

	ret = pdata->chip->bq257xx_set_iindpm(pdata, pdata->iindpm_max);
	if (ret)
		return ret;

	/* Disable low power mode by writing 0 to the register. */
	regmap_update_bits(regmap, BQ25703_CHARGE_OPTION_0,
			   BQ25703_EN_LWPWR, 0);

	/* Enable the ADC. */
	regmap_update_bits(regmap, BQ25703_ADC_OPTION,
			   BQ25703_ADC_CONV_EN, BQ25703_ADC_CONV_EN);

	/* Start the ADC. */
	regmap_update_bits(regmap, BQ25703_ADC_OPTION,
			   BQ25703_ADC_START, BQ25703_ADC_START);

	/* Set the scale of the ADC. */
	regmap_update_bits(regmap, BQ25703_ADC_OPTION,
			   BQ25703_ADC_FULL_SCALE, BQ25703_ADC_FULL_SCALE);

	/* Enable each of the ADC channels available. */
	regmap_update_bits(regmap, BQ25703_ADC_OPTION,
			   BQ25703_ADC_CH_MASK,
			   (BQ25703_ADC_CMPIN_EN | BQ25703_ADC_VBUS_EN |
			   BQ25703_ADC_PSYS_EN | BQ25703_ADC_IIN_EN |
			   BQ25703_ADC_IDCHG_EN | BQ25703_ADC_ICHG_EN |
			   BQ25703_ADC_VSYS_EN | BQ25703_ADC_VBAT_EN));

	return ret;
}

/**
 * bq25792_hw_init() - Initialize BQ25792 hardware
 * @pdata: driver platform data
 *
 * Initialize the BQ25792 by disabling the watchdog, enabling discharge
 * current sensing with 5A limit, and configuring input current regulation.
 * Set the charge current, charge voltage, minimum system voltage, and
 * input current limit from platform data. Enable and configure the ADC
 * to measure all available channels.
 *
 * Return: Returns 0 on success or error code on error.
 */
static int bq25792_hw_init(struct bq257xx_chg *pdata)
{
	struct regmap *regmap = pdata->bq->regmap;
	int ret = 0;
	u8 reg;

	/* Disable watchdog (TODO: make it work instead) */
	ret = regmap_write(regmap, BQ25792_REG10_CHARGER_CONTROL_1, 0);
	if (ret)
		return ret;

	/*
	 * Enable battery discharge current sensing, 5A discharge current
	 * limit, input current regulation and ship FET functions
	 */
	ret = regmap_write(regmap, BQ25792_REG14_CHARGER_CONTROL_5,
			   BQ25792_REG14_SFET_PRESENT |
			   BQ25792_REG14_EN_IBAT |
			   BQ25792_IBAT_5A |
			   BQ25792_REG14_EN_IINDPM);
	if (ret)
		return ret;

	if (pdata->vbat_max < 5000000) {
		/* 1S batteries */
		reg = FIELD_PREP(BQ25792_REG0A_CELL_MASK, BQ25792_CELL_1S);
	} else if (pdata->vbat_max < 10000000) {
		/* 2S batteries */
		reg = FIELD_PREP(BQ25792_REG0A_CELL_MASK, BQ25792_CELL_2S);
	} else if (pdata->vbat_max < 14000000) {
		/* 3S batteries */
		reg = FIELD_PREP(BQ25792_REG0A_CELL_MASK, BQ25792_CELL_3S);
	} else {
		/* 4S batteries */
		reg = FIELD_PREP(BQ25792_REG0A_CELL_MASK, BQ25792_CELL_4S);
	}

	/* Recharge voltage detection deglitch time (default 1024ms) */
	reg |= FIELD_PREP(BQ25792_REG0A_TRECHG_MASK, BQ25792_TRECHG_1024MS);

	/* Recharge voltage offset: 5% of the set charge voltage */
	reg |= FIELD_PREP(BQ25792_REG0A_VRECHG_MASK,
			  (pdata->vbat_max / 20 - BQ25792_VRECHG_MIN_UV) / BQ25792_VRECHG_STEP_UV);

	ret = regmap_write(regmap, BQ25792_REG0A_RECHARGE_CONTROL, reg);
	if (ret)
		return ret;

	ret = pdata->chip->bq257xx_set_ichg(pdata, pdata->ichg_max);
	if (ret)
		return ret;

	ret = pdata->chip->bq257xx_set_vbatreg(pdata, pdata->vbat_max);
	if (ret)
		return ret;

	ret = bq25792_set_min_vsys(pdata, pdata->vsys_min);
	if (ret)
		return ret;

	ret = pdata->chip->bq257xx_set_iindpm(pdata, pdata->iindpm_max);
	if (ret)
		return ret;

	/* Enable the Input Current Optimizer (the rest is at POR value) */
	ret = regmap_write(regmap, BQ25792_REG0F_CHARGER_CONTROL_0,
			   BQ25792_REG0F_EN_AUTO_IBATDIS |
			   BQ25792_REG0F_EN_CHG |
			   BQ25792_REG0F_EN_ICO |
			   BQ25792_REG0F_EN_TERM);
	if (ret)
		return ret;

	/* Enable the ADC. */
	ret = regmap_write(regmap, BQ25792_REG2E_ADC_CONTROL, BQ25792_REG2E_ADC_EN);
	if (ret)
		return ret;

	/* Clear per-channel ADC disable bits - enable all channels */
	ret = regmap_write(regmap, BQ25792_REG2F_ADC_FUNCTION_DISABLE_0, 0);
	if (ret)
		return ret;

	ret = regmap_write(regmap, BQ25792_REG30_ADC_FUNCTION_DISABLE_1, 0);
	if (ret)
		return ret;

	return ret;
}

/**
 * bq25703_hw_shutdown() - Set registers for shutdown
 * @pdata: driver platform data
 *
 * Enable low power mode for the device while in shutdown.
 */
static void bq25703_hw_shutdown(struct bq257xx_chg *pdata)
{
	regmap_update_bits(pdata->bq->regmap, BQ25703_CHARGE_OPTION_0,
			   BQ25703_EN_LWPWR, BQ25703_EN_LWPWR);
}

/**
 * bq25792_hw_shutdown() - Shutdown BQ25792 hardware
 * @pdata: driver platform data
 *
 * Perform hardware shutdown for the BQ25792. Currently a no-op
 * as the device does not require special shutdown configuration.
 */
static void bq25792_hw_shutdown(struct bq257xx_chg *pdata)
{
	/* Nothing to do here */
}

/**
 * bq257xx_set_charger_property() - Set a power supply property
 * @psy: power supply device
 * @prop: power supply property to set
 * @val: value to set for the property
 *
 * Handle requests to set power supply properties such as input current
 * limit, constant charge voltage, and constant charge current. Routes
 * the request to the chip-specific implementation.
 *
 * Return: Returns 0 on success or -EINVAL if property is not supported.
 */
static int bq257xx_set_charger_property(struct power_supply *psy,
		enum power_supply_property prop,
		const union power_supply_propval *val)
{
	struct bq257xx_chg *pdata = power_supply_get_drvdata(psy);

	switch (prop) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return pdata->chip->bq257xx_set_iindpm(pdata, val->intval);

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		return pdata->chip->bq257xx_set_vbatreg(pdata, val->intval);

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		return pdata->chip->bq257xx_set_ichg(pdata, val->intval);

	default:
		break;
	}

	return -EINVAL;
}

/**
 * bq257xx_get_charger_property() - Get a power supply property
 * @psy: power supply device
 * @psp: power supply property to get
 * @val: pointer to store the property value
 *
 * Handle requests to get power supply properties, including status,
 * health, manufacturer, online state, and various voltage/current
 * measurements. Reads current device state and routes chip-specific
 * property requests to appropriate handlers.
 *
 * Return: Returns 0 on success or -EINVAL if property is not supported.
 */
static int bq257xx_get_charger_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct bq257xx_chg *pdata = power_supply_get_drvdata(psy);
	int ret = 0;

	ret = pdata->chip->bq257xx_get_state(pdata);
	if (ret)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		if (!pdata->online)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (pdata->charging)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;

	case POWER_SUPPLY_PROP_HEALTH:
		if (pdata->overvoltage)
			val->intval = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		else if (pdata->oc_fault)
			val->intval = POWER_SUPPLY_HEALTH_OVERCURRENT;
		else
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		break;

	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Texas Instruments";
		break;

	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = pdata->online;
		break;

	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return pdata->chip->bq257xx_get_iindpm(pdata, &val->intval);

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		return pdata->chip->bq257xx_get_vbatreg(pdata, &val->intval);

	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return pdata->chip->bq257xx_get_cur(pdata, &val->intval);

	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return pdata->chip->bq257xx_get_vbat(pdata, &val->intval);

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		return pdata->chip->bq257xx_get_ichg(pdata, &val->intval);

	case POWER_SUPPLY_PROP_VOLTAGE_MIN:
		return pdata->chip->bq257xx_get_min_vsys(pdata, &val->intval);

	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = pdata->usb_type;
		break;

	default:
		return -EINVAL;
	}

	return ret;
}

static enum power_supply_property bq257xx_power_supply_props[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_MIN,
	POWER_SUPPLY_PROP_USB_TYPE,
};

/**
 * bq257xx_property_is_writeable() - Check if a property is writeable
 * @psy: power supply device
 * @prop: power supply property to check
 *
 * Determines which power supply properties can be written to. Only
 * charge current limit, charge voltage limit, and input current
 * limit are writeable.
 *
 * Return: Returns 1 if property is writeable, 0 otherwise.
 */
static int bq257xx_property_is_writeable(struct power_supply *psy,
					 enum power_supply_property prop)
{
	switch (prop) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return true;
	default:
		return false;
	}
}

/**
 * bq257xx_external_power_changed() - Handler for external power change
 * @psy: Power supply data
 *
 * When the external power into the charger is changed, check the USB
 * type so that it can be reported. Additionally, update the max input
 * current and max charging current to the value reported if it is a
 * USB PD charger, otherwise use the default value. Note that each time
 * a charger is removed the max charge current register is erased, so
 * it must be set again each time the input changes or the device will
 * not charge.
 */
static void bq257xx_external_power_changed(struct power_supply *psy)
{
	struct bq257xx_chg *pdata = power_supply_get_drvdata(psy);
	union power_supply_propval val;
	int ret;
	int imax = pdata->iindpm_max;

	pdata->chip->bq257xx_get_state(pdata);

	pdata->supplied = power_supply_am_i_supplied(psy);
	if (pdata->supplied < 0)
		return;

	if (pdata->supplied == 0)
		goto out;

	ret = power_supply_get_property_from_supplier(psy,
						      POWER_SUPPLY_PROP_USB_TYPE,
						      &val);
	if (ret)
		return;

	pdata->usb_type = val.intval;

	if ((pdata->usb_type == POWER_SUPPLY_USB_TYPE_PD) ||
	    (pdata->usb_type == POWER_SUPPLY_USB_TYPE_PD_DRP) ||
	    (pdata->usb_type == POWER_SUPPLY_USB_TYPE_PD_PPS)) {
		ret = power_supply_get_property_from_supplier(psy,
							      POWER_SUPPLY_PROP_CURRENT_MAX,
							      &val);
		if (ret)
			return;

		if (val.intval)
			imax = val.intval;
	}

	if (pdata->supplied) {
		pdata->chip->bq257xx_set_ichg(pdata, pdata->ichg_max);
		pdata->chip->bq257xx_set_iindpm(pdata, imax);
		pdata->chip->bq257xx_set_vbatreg(pdata, pdata->vbat_max);
	}

out:
	power_supply_changed(psy);
}

/**
 * bq257xx_irq_handler_thread() - Handle charger interrupt
 * @irq: interrupt number
 * @private: pointer to driver private data
 *
 * Thread handler for charger interrupts. Triggers re-evaluation of
 * external power status and updates power supply state in response
 * to charger events.
 *
 * Return: Returns IRQ_HANDLED if interrupt was processed.
 */
static irqreturn_t bq257xx_irq_handler_thread(int irq, void *private)
{
	struct bq257xx_chg *pdata = private;

	power_supply_external_power_changed(pdata->charger);
	return IRQ_HANDLED;
}

/**
 * bq257xx_charger_init() - Initialization for charger power supply device
 * @psy: power supply device
 *
 * Set device parameters during registration, before the power supply becomes
 * accessible to the broader system.
 *
 * Return: Returns 0 on success or error code on failure.
 */
static int bq257xx_charger_init(struct power_supply *psy)
{
	struct bq257xx_chg *pdata = power_supply_get_drvdata(psy);
	struct power_supply_battery_info *bat_info;
	struct device *dev = pdata->dev;
	int ret;

	ret = power_supply_get_battery_info(psy, &bat_info);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Unable to get battery info\n");

	if ((bat_info->voltage_min_design_uv <= 0) ||
	    (bat_info->constant_charge_voltage_max_uv <= 0) ||
	    (bat_info->constant_charge_current_max_ua <= 0)) {
		power_supply_put_battery_info(psy, bat_info);
		return dev_err_probe(dev, -EINVAL,
				     "Required bat info missing or invalid\n");
	}

	pdata->vsys_min = bat_info->voltage_min_design_uv;
	pdata->vbat_max = bat_info->constant_charge_voltage_max_uv;
	pdata->ichg_max = bat_info->constant_charge_current_max_ua;

	power_supply_put_battery_info(psy, bat_info);

	ret = device_property_read_u32(dev,
				       "input-current-limit-microamp",
				       &pdata->iindpm_max);
	if (ret)
		pdata->iindpm_max = pdata->chip->default_iindpm_uA;

	ret = pdata->chip->bq257xx_hw_init(pdata);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot initialize the charger\n");

	return 0;
}

/* Leave three percentage points between stopping and topping up. */
#define SC8886_RECHARGE_DELTA	3
#define SC8886_WDT		FIELD_PREP(BQ25703_WDTMR_ADJ_MASK, BQ25703_WDTMR_5_SEC)

/* Positive results are policy decisions, never errors from a supplier. */
#define SC8886_PAUSE		1
#define SC8886_RESELECT		2

/* Supervised 3S recovery, not autonomous wake-up of a silent pack. */
#define SC8886_RECOVERY_MIN_UV	9000000
#define SC8886_RECOVERY_MAX_UA	128000
#define SC8886_RECOVERY_SECONDS	(30 * 60)
#define SC8886_RECOVERY_HYST_UV	200000

/* SBS temperatures are in tenths of a degree Celsius. */
#define SC8886_COOL_TEMP	100
#define SC8886_WARM_TEMP	420
#define SC8886_TEMP_HYST	20

static void sc8886_update_zone(struct sc8886_session *s, int temp)
{
	int old = s->zone;

	if (temp < s->temp_min)
		s->zone = SC8886_COLD;
	else if (temp >= s->temp_max)
		s->zone = SC8886_HOT;
	else if ((old == SC8886_COLD && temp < s->temp_min + SC8886_TEMP_HYST) ||
		 (old == SC8886_HOT && temp > s->temp_max - SC8886_TEMP_HYST))
		return;
	else if (temp < SC8886_COOL_TEMP ||
		 (old == SC8886_COOL && temp < SC8886_COOL_TEMP + SC8886_TEMP_HYST))
		s->zone = SC8886_COOL;
	else if (temp >= SC8886_WARM_TEMP ||
		 (old == SC8886_WARM && temp > SC8886_WARM_TEMP - SC8886_TEMP_HYST))
		s->zone = SC8886_WARM;
	else
		s->zone = SC8886_NORMAL;

	if (s->zone != SC8886_WARM && s->zone != SC8886_HOT)
		s->warm_full = false;
}

static int sc8886_check_pack(struct sc8886_session *s, struct power_supply *bat,
			     int *max_ua, int *target_uv, bool *precharge)
{
	union power_supply_propval val;
	int min_uv = s->precharge_ua ? SC8886_RECOVERY_MIN_UV : s->precharge_uv;
	bool can_wait = s->precharge_ua && !s->current_ua;
	int ret, temp, voltage, old_zone;

	ret = power_supply_get_property(bat, POWER_SUPPLY_PROP_PRESENT, &val);
	if (ret || !val.intval)
		return ret ?: -ENODEV;
	ret = power_supply_get_property(bat, POWER_SUPPLY_PROP_MODEL_NAME, &val);
	if (ret || !val.strval || strcmp(val.strval, s->battery_model))
		return ret ?: -ENODEV;
	ret = power_supply_get_property(bat, POWER_SUPPLY_PROP_CAPACITY, &val);
	if (ret)
		return ret;
	if (val.intval < 0 || val.intval > 100) {
		dev_warn_ratelimited(&bat->dev, "Invalid capacity: %d%%\n", val.intval);
		return -ERANGE;
	}
	if (val.intval >= s->end_threshold ||
	    (s->full && val.intval > max(1, s->end_threshold - SC8886_RECHARGE_DELTA)))
		return -EALREADY;
	*precharge = !val.intval;
	ret = power_supply_get_property(bat, POWER_SUPPLY_PROP_CAPACITY_LEVEL, &val);
	if (ret)
		return ret;
	if (val.intval == POWER_SUPPLY_CAPACITY_LEVEL_FULL)
		return -EALREADY;
	/* Wait for SBS initialization only while no current is staged. */
	if (can_wait && val.intval == POWER_SUPPLY_CAPACITY_LEVEL_UNKNOWN)
		return -EAGAIN;
	/* SBS FULLY_DISCHARGED is not a request to terminate charging. */
	if (val.intval == POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL)
		*precharge = true;
	else if (val.intval != POWER_SUPPLY_CAPACITY_LEVEL_NORMAL)
		return -EPERM;
	if (*precharge && !s->precharge_ua)
		return -EPERM;
	/* Generic SBS reports UNKNOWN when no specific alarm is asserted. */
	ret = power_supply_get_property(bat, POWER_SUPPLY_PROP_HEALTH, &val);
	if (ret || (val.intval != POWER_SUPPLY_HEALTH_UNKNOWN &&
		    val.intval != POWER_SUPPLY_HEALTH_GOOD))
		return ret ?: -EPERM;
	ret = power_supply_get_property(bat, POWER_SUPPLY_PROP_TEMP, &val);
	if (ret)
		return ret;
	temp = val.intval;
	ret = power_supply_get_property(bat, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val);
	if (ret)
		return ret;
	voltage = val.intval;
	/* Allow load sag to settle on external power, with ICHG still zero. */
	if (can_wait && voltage > 0 && voltage < min_uv)
		return -EAGAIN;
	if (voltage < min_uv || voltage >= s->voltage_uv) {
		dev_warn_ratelimited(&bat->dev, "Pack voltage %d uV outside [%d, %d)\n",
				     voltage, min_uv, s->voltage_uv);
		return -ERANGE;
	}
	if (voltage < s->precharge_uv ||
	    (s->precharge_deadline && voltage < s->precharge_uv + SC8886_RECOVERY_HYST_UV))
		*precharge = true;
	ret = power_supply_get_property(bat, POWER_SUPPLY_PROP_CURRENT_NOW, &val);
	if (ret)
		return ret;
	if (s->active && val.intval > s->current_ua + 2 * BQ25703_ICHG_STEP_UA) {
		dev_warn_ratelimited(&bat->dev, "Pack current %d uA, programmed %d uA\n",
				     val.intval, s->current_ua);
		return -ERANGE;
	}

	old_zone = s->zone;
	sc8886_update_zone(s, temp);
	if (old_zone != s->zone)
		dev_info_ratelimited(&bat->dev, "Charge zone %d -> %d at %d deci-C\n",
				     old_zone, s->zone, temp);
	if (s->zone == SC8886_COLD || s->zone == SC8886_HOT)
		return SC8886_PAUSE;
	if (!s->active && val.intval > 0)
		return -EAGAIN;

	ret = power_supply_get_property(bat, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX, &val);
	if (ret)
		return ret;
	if (can_wait && *precharge && !val.intval)
		return -EAGAIN;
	if (val.intval < BQ25703_ICHG_MIN_UA || val.intval >= U16_MAX * 1000) {
		dev_warn_ratelimited(&bat->dev, "Invalid charge request: %d uA\n", val.intval);
		return -ERANGE;
	}
	*max_ua = rounddown(val.intval, BQ25703_ICHG_STEP_UA);
	ret = power_supply_get_property(bat, POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX, &val);
	if (ret)
		return ret;
	if (can_wait && *precharge && !val.intval)
		return -EAGAIN;
	/* A reduced SBS voltage must never qualify the pack for fast charge. */
	if (val.intval < min_uv || val.intval > s->voltage_uv ||
	    (val.intval != s->voltage_uv && !*precharge && !s->precharge_deadline)) {
		dev_warn_ratelimited(&bat->dev, "Invalid charge request: %d uV\n", val.intval);
		return -ERANGE;
	}
	*target_uv = rounddown(val.intval, SC8886_CHARGE_VOLT_STEP_UV);
	if (*target_uv < s->voltage_uv) {
		*precharge = true;
		if (voltage >= *target_uv)
			return SC8886_PAUSE;
	}
	if (s->zone == SC8886_WARM) {
		/* Limit the 3S pack to 4.1 V per cell, rounded down. */
		*target_uv = min(*target_uv, rounddown(12300000, SC8886_CHARGE_VOLT_STEP_UV));
		if (voltage >= *target_uv)
			s->warm_full = true;
		/* Do not cycle on voltage relaxation while still warm. */
		if (s->warm_full)
			return SC8886_PAUSE;
	}

	return 0;
}

/* Reserve 20% for conversion losses and 5 W for the system. */
static int sc8886_available_current(struct sc8886_session *s, int ua)
{
	int uw = (s->input_uv / 1000) * (ua / 1000) * 4 / 5 - 5000000;

	if (uw <= 0)
		return 0;

	return rounddown(uw / (s->voltage_uv / 1000) * 1000, BQ25703_ICHG_STEP_UA);
}

static int sc8886_check_hardware(struct bq257xx_chg *pdata, bool precharge)
{
	struct regmap *map = pdata->bq->regmap;
	unsigned int status;
	int ret;

	ret = sc8886_expect(map, BQ25703_MANUFACT_DEV_ID, 0xffff, 0x6601);
	ret = ret ?: sc8886_expect(map, BQ25703_CHARGE_OPTION_1,
				    SC8886_AUTO_WAKEUP_EN | SC8886_RSNS_RS2, 0);
	ret = ret ?: sc8886_expect(map, BQ25703_CHARGE_OPTION_2, SC8886_EN_EXTILIM,
				    SC8886_EN_EXTILIM);
	ret = ret ?: sc8886_expect(map, BQ25703_CHARGE_OPTION_3,
				    BQ25703_EN_OTG_MASK | SC8886_EN_ICO_MODE | BIT(15), 0);
	ret = ret ?: regmap_read(map, BQ25703_CHARGER_STATUS, &status);
	if (ret)
		return ret;
	if (!(status & BQ25703_STS_AC_STAT) ||
	    (status & (SC8886_STATUS_FAULTS | SC8886_STATUS_OTG)) ||
	    ((status & BQ25703_STS_IN_PCHRG) &&
	     (!precharge || (status & BQ25703_STS_IN_FCHRG)))) {
		dev_warn_ratelimited(pdata->dev, "Unexpected charger status: %#x\n", status);
		return -EIO;
	}

	/* Either phase can start after charging is enabled. */
	pdata->session.charging_seen = status & (BQ25703_STS_IN_FCHRG | BQ25703_STS_IN_PCHRG);
	return 0;
}

static int sc8886_check_session(struct bq257xx_chg *pdata)
{
	struct sc8886_session *s = &pdata->session;
	struct power_supply *psy = pdata->charger;
	struct power_supply *bat;
	union power_supply_propval val;
	int ret, ua, max_ua, target_uv, thermal_ua;
	int old_zone = s->zone;
	bool precharge;

	/* Look up the gauge only on demand: it depends on this supply at probe. */
	bat = power_supply_get_by_reference(dev_fwnode(pdata->dev), "southchip,fuel-gauge");
	if (IS_ERR_OR_NULL(bat))
		return bat ? PTR_ERR(bat) : -EAGAIN;
	ret = sc8886_check_pack(s, bat, &max_ua, &target_uv, &precharge);
	power_supply_put(bat);
	/* A simultaneous hardware trip must not become an automatic retry. */
	if (ret == SC8886_PAUSE && s->current_ua)
		return sc8886_check_hardware(pdata, s->precharging) ?: ret;
	if (ret)
		return ret;

	ret = power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_ONLINE, &val);
	if (ret || val.intval != 1)
		return ret ?: -ENOLINK;
	ret = power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val);
	if (ret || val.intval != s->input_uv)
		return ret ?: -ENOLINK;
	ret = power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_CURRENT_MAX, &val);
	if (ret || val.intval < s->input_ua)
		return ret ?: -ENOLINK;
	ret = bq25703_get_iindpm(pdata, &ua);
	if (ret || ua > s->input_ua)
		return ret ?: -ENOLINK;
	/* Keep loss of input headroom distinct from a new SBS request. */
	ua = min(s->limit_ua, sc8886_available_current(s, ua));
	if (!ua || s->current_ua > ua || (!precharge && s->current_ua > max_ua))
		return -ENOSPC;
	max_ua = min(max_ua, ua);

	ret = sc8886_check_hardware(pdata, precharge || (s->active && s->precharging));
	if (ret)
		return ret;

	if (precharge) {
		if (s->precharge_deadline &&
		    ktime_get_boottime_seconds() >= s->precharge_deadline) {
			s->precharge_timed_out = true;
			dev_warn_ratelimited(pdata->dev, "Precharge timed out; disconnect input\n");
			return -ETIMEDOUT;
		}
		max_ua = min(max_ua, s->precharge_ua);
	}

	thermal_ua = pdata->ichg_max;
	if (s->zone == SC8886_COOL)
		thermal_ua /= 5;
	else if (s->zone == SC8886_WARM)
		thermal_ua /= 2;
	thermal_ua = rounddown(thermal_ua, BQ25703_ICHG_STEP_UA);
	if (!thermal_ua)
		return SC8886_PAUSE;

	/* Never replace settings in place, even on the final pre-enable check. */
	if (s->current_ua) {
		if (old_zone != s->zone || s->target_uv != target_uv ||
		    s->precharging != precharge || s->current_ua > max_ua)
			return SC8886_RESELECT;
	} else {
		s->precharging = precharge;
		s->current_ua = min(max_ua, thermal_ua);
		s->target_uv = target_uv;
	}
	return 0;
}

static int sc8886_check_settings(struct bq257xx_chg *pdata, bool inhibited)
{
	struct sc8886_session *s = &pdata->session;
	struct regmap *map = pdata->bq->regmap;
	unsigned int mask = SC8886_CHRG_INHIBIT | SC8886_EN_IDPM | BQ25703_WDTMR_ADJ_MASK;
	unsigned int bits = SC8886_EN_IDPM | SC8886_WDT;
	int ret;

	if (inhibited)
		bits |= SC8886_CHRG_INHIBIT;
	ret = sc8886_expect(map, BQ25703_CHARGE_OPTION_0, mask, bits);
	ret = ret ?: sc8886_expect(map, BQ25703_MAX_CHARGE_VOLT, SC8886_CHARGE_VOLT_MASK,
				    s->target_uv / 1000);
	return ret ?: sc8886_expect(map, BQ25703_CHARGE_CURRENT, BQ25703_ICHG_MASK,
				     s->current_ua / 1000);
}

static int sc8886_start(struct bq257xx_chg *pdata)
{
	struct sc8886_session *s = &pdata->session;
	struct regmap *map = pdata->bq->regmap;
	int ret;

	/* Program and read back both ceilings before releasing inhibit. */
	ret = sc8886_inhibit(pdata);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, BQ25703_CHARGE_OPTION_0, BQ25703_WDTMR_ADJ_MASK,
				 SC8886_WDT);
	ret = ret ?: regmap_write_bits(map, BQ25703_MAX_CHARGE_VOLT,
				       SC8886_CHARGE_VOLT_MASK, s->target_uv / 1000);
	ret = ret ?: regmap_write_bits(map, BQ25703_CHARGE_CURRENT,
				       BQ25703_ICHG_MASK, s->current_ua / 1000);
	ret = ret ?: sc8886_check_settings(pdata, true);
	ret = ret ?: sc8886_check_session(pdata);
	if (!ret)
		ret = regmap_clear_bits(map, BQ25703_CHARGE_OPTION_0, SC8886_CHRG_INHIBIT);
	ret = ret ?: sc8886_check_settings(pdata, false);
	s->active = !ret;
	/* Keep the same deadline across input notifications and reselection. */
	if (s->active && s->precharging && !s->precharge_deadline)
		s->precharge_deadline = ktime_get_boottime_seconds() + SC8886_RECOVERY_SECONDS;
	else if (s->active && !s->precharging)
		s->precharge_deadline = 0;
	return ret;
}

static void sc8886_queue_check(struct sc8886_session *s, unsigned int delay_ms)
{
	if (s->ready && !s->suspended && !s->inhibited && !s->fault &&
	    s->input_ua && s->limit_ua && s->end_threshold)
		mod_delayed_work(system_highpri_wq, &s->monitor, msecs_to_jiffies(delay_ms));
}

static void sc8886_monitor(struct work_struct *work)
{
	struct sc8886_session *s = container_of(to_delayed_work(work), struct sc8886_session,
					       monitor);
	struct bq257xx_chg *pdata = container_of(s, struct bq257xx_chg, session);
	bool was_active, was_charging;
	int ret;

	guard(mutex)(&pdata->bq->role_lock);
	if (!s->ready || s->suspended || pdata->bq->sourcing)
		return;
	if (s->inhibit_failed) {
		sc8886_inhibit(pdata);
		return;
	}
	if (s->inhibited || !s->input_ua || !s->limit_ua || !s->end_threshold)
		return;

	was_active = s->active;
	was_charging = s->charging_seen;
	if (!was_active) {
		if (s->fault)
			return;
		s->current_ua = 0;
	}

	ret = s->fault ? -EIO : sc8886_check_session(pdata);
	if (ret == SC8886_PAUSE || ret == SC8886_RESELECT) {
		if (was_active) {
			int err = sc8886_check_settings(pdata, false);

			if (err) {
				ret = err;
				goto fault;
			}
		}
		goto recheck;
	}
	if (ret == -EALREADY) {
		s->full = true;
		if (was_active)
			sc8886_inhibit(pdata);
		sc8886_queue_check(s, 30000);
		goto notify;
	}
	if (!was_active && ret == -EAGAIN) {
		/* The gauge can register after the charger or still be settling. */
		sc8886_queue_check(s, 2000);
		return;
	}
	/* A weak input can still power the system until a new contract arrives. */
	if (!was_active && ret == -ENOSPC)
		return;
	if (ret)
		goto fault;
	s->full = false;
	if (was_active) {
		/* Refresh the watchdog without restoring ICHG after a trip. */
		ret = sc8886_check_settings(pdata, false);
		ret = ret ?: regmap_write_bits(pdata->bq->regmap, BQ25703_MAX_CHARGE_VOLT,
					       SC8886_CHARGE_VOLT_MASK, s->target_uv / 1000);
	} else {
		ret = sc8886_start(pdata);
		if (ret == SC8886_PAUSE || ret == SC8886_RESELECT)
			goto recheck;
	}
	if (ret)
		goto fault;
	sc8886_queue_check(s, 500);
	goto notify;

recheck:
	/* A second sample in sc8886_start() can veto an already staged ICHG. */
	if ((was_active || s->current_ua) && sc8886_inhibit(pdata))
		goto notify;
	sc8886_queue_check(s, ret == SC8886_RESELECT ? 500 : 5000);
	goto notify;

fault:
	s->fault = true;
	sc8886_inhibit(pdata);
	dev_warn_ratelimited(pdata->dev, "Charging inhibited: %pe\n", ERR_PTR(ret));
notify:
	if (was_active != s->active || was_charging != s->charging_seen)
		power_supply_changed(pdata->charger);
}

static int sc8886_input_init(struct power_supply *psy)
{
	struct bq257xx_chg *pdata = power_supply_get_drvdata(psy);
	struct sc8886_session *s = &pdata->session;
	struct power_supply_battery_info *info;
	struct device *dev = pdata->dev;
	int ret;

	guard(mutex)(&pdata->bq->role_lock);
	if (pdata->bq->sourcing)
		return -EBUSY;
	INIT_DELAYED_WORK(&s->monitor, sc8886_monitor);
	ret = sc8886_inhibit(pdata);
	if (ret)
		return ret;
	ret = device_property_read_u32(dev, "input-current-limit-microamp", &pdata->iindpm_max);
	if (ret)
		return ret;
	if (pdata->iindpm_max < BQ25703_IINDPM_MIN_UA || pdata->iindpm_max > 3000000)
		return -EINVAL;

	ret = sc8886_set_input(pdata, 0, 0);
	if (ret)
		return ret;
	/* Older firmware describes only the input path. Keep charging off. */
	if (!device_property_present(dev, "southchip,fuel-gauge"))
		return 0;
	ret = device_property_read_string(dev, "southchip,battery-model", &s->battery_model);
	if (ret)
		return ret;
	ret = power_supply_get_battery_info(psy, &info);
	if (ret)
		return ret;

	if (info->constant_charge_current_max_ua < BQ25703_ICHG_MIN_UA ||
	    info->constant_charge_current_max_ua > BQ25703_ICHG_MAX_UA ||
	    info->constant_charge_voltage_max_uv < BQ25703_VBATREG_MIN_UV ||
	    info->constant_charge_voltage_max_uv > BQ25703_VBATREG_MAX_UV ||
	    info->constant_charge_voltage_max_uv % SC8886_CHARGE_VOLT_STEP_UV ||
	    info->precharge_voltage_max_uv <= 0 ||
	    info->precharge_voltage_max_uv >= info->constant_charge_voltage_max_uv ||
	    info->temp_alert_min < 0 || info->temp_alert_max > 50 ||
	    info->temp_alert_min >= info->temp_alert_max) {
		power_supply_put_battery_info(psy, info);
		return -EINVAL;
	}

	pdata->ichg_max = rounddown(info->constant_charge_current_max_ua, BQ25703_ICHG_STEP_UA);
	s->limit_ua = pdata->ichg_max;
	s->voltage_uv = info->constant_charge_voltage_max_uv;
	s->precharge_uv = info->precharge_voltage_max_uv;
	/* Only opt in the 3S profile. Older firmware allows fast charge only. */
	if (s->voltage_uv == 13200000 && s->precharge_uv > SC8886_RECOVERY_MIN_UV &&
	    info->precharge_current_ua >= BQ25703_ICHG_MIN_UA)
		s->precharge_ua = rounddown(min(info->precharge_current_ua, SC8886_RECOVERY_MAX_UA),
					    BQ25703_ICHG_STEP_UA);
	s->temp_min = info->temp_alert_min * 10;
	s->temp_max = info->temp_alert_max * 10;
	s->end_threshold = 100;
	power_supply_put_battery_info(psy, info);
	return 0;
}

static void sc8886_quiesce(void *data)
{
	struct bq257xx_chg *pdata = data;
	int ret;

	scoped_guard(mutex, &pdata->bq->role_lock) {
		pdata->input_stopped = true;
		pdata->session.ready = false;
		pdata->bq->source_blocked = true;
		ret = pdata->bq->sourcing ? 0 : sc8886_set_input(pdata, 0, 0);
	}
	cancel_delayed_work_sync(&pdata->session.monitor);
	if (ret)
		dev_err(pdata->dev, "Failed to restore minimum input: %d\n", ret);
}

static void sc8886_power_changed(struct power_supply *psy)
{
	struct bq257xx_chg *pdata = power_supply_get_drvdata(psy);
	struct sc8886_session *s = &pdata->session;
	union power_supply_propval online;
	int ret;

	scoped_guard(mutex, &pdata->bq->role_lock) {
		if (pdata->input_stopped || s->suspended)
			return;
		/* ACOK and supplier events also occur while we drive VBUS. */
		if (pdata->bq->sourcing) {
			s->input_uv = 0;
			s->input_ua = 0;
			pdata->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
			return;
		}
		if (s->active)
			sc8886_inhibit(pdata);
		ret = sc8886_sync_input(pdata, psy);
		/* Do not clear a trip on a mere change of the PD contract. */
		if (!ret && !s->input_ua &&
		    !power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_ONLINE,
							     &online) && !online.intval) {
			s->fault = false;
			s->precharge_deadline = 0;
			s->precharge_timed_out = false;
		}
		if (!ret)
			sc8886_queue_check(s, 1000);
	}
	if (ret)
		dev_err_ratelimited(pdata->dev, "Failed to sync input limits: %d\n", ret);
	power_supply_changed(psy);
}

static int sc8886_get_property(struct power_supply *psy, enum power_supply_property prop,
			       union power_supply_propval *val)
{
	struct bq257xx_chg *pdata = power_supply_get_drvdata(psy);
	struct sc8886_session *s = &pdata->session;

	guard(mutex)(&pdata->bq->role_lock);
	switch (prop) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		if (s->inhibit_failed)
			return -EIO;
		val->intval = s->active ? s->current_ua : 0;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		val->intval = s->active ? s->target_uv : s->voltage_uv;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
		val->intval = s->limit_ua;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX:
		val->intval = pdata->ichg_max;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		val->intval = s->inhibited ? POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE :
					     POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = s->end_threshold;
		return 0;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Southchip";
		return 0;
	default:
		return bq257xx_get_charger_property(psy, prop, val);
	}
}

static int sc8886_set_property(struct power_supply *psy, enum power_supply_property prop,
			       const union power_supply_propval *val)
{
	struct bq257xx_chg *pdata = power_supply_get_drvdata(psy);
	struct sc8886_session *s = &pdata->session;
	int value = val->intval;
	int ret;

	guard(mutex)(&pdata->bq->role_lock);
	if (pdata->input_stopped || !s->ready)
		return -ENODEV;
	if (s->suspended || pdata->bq->sourcing)
		return -EBUSY;

	switch (prop) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
		if (value < 0 || value > (int)pdata->ichg_max ||
		    (value && value < BQ25703_ICHG_MIN_UA))
			return -ERANGE;
		value = rounddown(value, BQ25703_ICHG_STEP_UA);
		if (s->limit_ua == value && !s->inhibit_failed)
			return 0;
		s->limit_ua = value;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		if (value != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO &&
		    value != POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)
			return -EINVAL;
		/* Only a verified disconnect can clear a recovery timeout. */
		if (value == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO && s->precharge_timed_out)
			return -ETIMEDOUT;
		s->inhibited = value == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
		if (!s->inhibited)
			s->fault = false;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (value < 0 || value > 100)
			return -ERANGE;
		if (s->end_threshold == value && !s->inhibit_failed)
			return 0;
		s->end_threshold = value;
		s->full = false;
		break;
	default:
		return -EINVAL;
	}
	/* Never change ICHG in place: requalify the pack and input first. */
	ret = sc8886_inhibit(pdata);
	if (!ret)
		sc8886_queue_check(s, 0);
	power_supply_changed(psy);
	return ret;
}

static int sc8886_property_is_writeable(struct power_supply *psy,
					enum power_supply_property prop)
{
	return prop == POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT ||
	       prop == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR ||
	       prop == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
}

static const enum power_supply_property sc8886_props[] = {
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static const struct power_supply_desc sc8886_supply_desc = {
	.name = "sc8886-input",
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) | BIT(POWER_SUPPLY_USB_TYPE_C) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD) | BIT(POWER_SUPPLY_USB_TYPE_PD_DRP) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS) | BIT(POWER_SUPPLY_USB_TYPE_PD_SPR_AVS) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS),
	.properties = sc8886_props,
	.num_properties = ARRAY_SIZE(sc8886_props),
	.get_property = sc8886_get_property,
	.set_property = sc8886_set_property,
	.property_is_writeable = sc8886_property_is_writeable,
	.external_power_changed = sc8886_power_changed,
	.init = sc8886_input_init,
};

static const struct power_supply_desc bq257xx_power_supply_desc = {
	.name = "bq257xx-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_C) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_DRP) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties = bq257xx_power_supply_props,
	.num_properties = ARRAY_SIZE(bq257xx_power_supply_props),
	.get_property = bq257xx_get_charger_property,
	.set_property = bq257xx_set_charger_property,
	.property_is_writeable = bq257xx_property_is_writeable,
	.external_power_changed = bq257xx_external_power_changed,
	.init = bq257xx_charger_init,
};

static const struct bq257xx_chip_info bq25703_chip_info = {
		.default_iindpm_uA = BQ25703_IINDPM_DEFAULT_UA,
		.bq257xx_hw_init = &bq25703_hw_init,
		.bq257xx_hw_shutdown = &bq25703_hw_shutdown,
		.bq257xx_get_state = &bq25703_get_state,
		.bq257xx_get_ichg = &bq25703_get_ichg_cur,
		.bq257xx_set_ichg = &bq25703_set_ichg_cur,
		.bq257xx_get_vbatreg = &bq25703_get_chrg_volt,
		.bq257xx_set_vbatreg = &bq25703_set_chrg_volt,
		.bq257xx_get_iindpm = &bq25703_get_iindpm,
		.bq257xx_set_iindpm = &bq25703_set_iindpm,
		.bq257xx_get_cur = &bq25703_get_cur,
		.bq257xx_get_vbat = &bq25703_get_vbat,
		.bq257xx_get_min_vsys = &bq25703_get_min_vsys,
};

static const struct bq257xx_chip_info bq25792_chip_info = {
		.default_iindpm_uA = BQ25792_IINDPM_DEFAULT_UA,
		.bq257xx_hw_init = &bq25792_hw_init,
		.bq257xx_hw_shutdown = &bq25792_hw_shutdown,
		.bq257xx_get_state = &bq25792_get_state,
		.bq257xx_get_ichg = &bq25792_get_ichg_cur,
		.bq257xx_set_ichg = &bq25792_set_ichg_cur,
		.bq257xx_get_vbatreg = &bq25792_get_chrg_volt,
		.bq257xx_set_vbatreg = &bq25792_set_chrg_volt,
		.bq257xx_get_iindpm = &bq25792_get_iindpm,
		.bq257xx_set_iindpm = &bq25792_set_iindpm,
		.bq257xx_get_cur = &bq25792_get_cur,
		.bq257xx_get_vbat = &bq25792_get_vbat,
		.bq257xx_get_min_vsys = &bq25792_get_min_vsys,
};

/**
 * bq257xx_charger_probe() - Probe routine for charger platform device
 * @pdev: platform device
 *
 * Probe the charger device, allocate driver data structure, select the
 * appropriate chip-specific function pointers, register the power supply,
 * and set up the interrupt handler if available.
 *
 * Return: Returns 0 on success or error code on failure.
 */
static int bq257xx_charger_probe(struct platform_device *pdev)
{
	const struct power_supply_desc *desc = &bq257xx_power_supply_desc;
	struct device *dev = &pdev->dev;
	struct bq257xx_device *bq = dev_get_drvdata(pdev->dev.parent);
	struct bq257xx_chg *pdata;
	struct power_supply_config psy_cfg = { };
	int ret;

	device_set_of_node_from_dev(dev, pdev->dev.parent);

	pdata = devm_kzalloc_obj(&pdev->dev, *pdata);
	if (!pdata)
		return -ENOMEM;

	pdata->bq = bq;
	pdata->dev = dev;

	switch (bq->type) {
	case SC8886:
		desc = &sc8886_supply_desc;
		fallthrough;
	case BQ25703A:
		pdata->chip = &bq25703_chip_info;
		break;
	case BQ25792:
		pdata->chip = &bq25792_chip_info;
		break;
	default:
		return dev_err_probe(dev, -EINVAL, "Unknown chip type\n");
	}

	platform_set_drvdata(pdev, pdata);

	psy_cfg.drv_data = pdata;
	psy_cfg.fwnode = dev_fwnode(dev);

	pdata->charger = devm_power_supply_register(dev, desc, &psy_cfg);
	if (IS_ERR(pdata->charger))
		return dev_err_probe(dev, PTR_ERR(pdata->charger),
				     "Power supply register charger failed\n");

	if (bq->type == SC8886) {
		ret = devm_add_action_or_reset(dev, sc8886_quiesce, pdata);
		if (ret)
			return ret;

		/* TCPM may have negotiated before this driver registered. */
		power_supply_external_power_changed(pdata->charger);
	}

	if (bq->client->irq) {
		ret = devm_request_threaded_irq(dev, bq->client->irq, NULL,
						bq257xx_irq_handler_thread,
						IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING |
						IRQF_ONESHOT, dev_name(&bq->client->dev), pdata);
		if (ret)
			return ret;
	}

	if (bq->type == SC8886 && pdata->ichg_max && bq->client->irq) {
		guard(mutex)(&bq->role_lock);
		pdata->session.ready = true;
		bq->source_blocked = false;
		sc8886_queue_check(&pdata->session, 1000);
	}

	return 0;
}

/**
 * bq257xx_charger_shutdown() - Shutdown routine for charger platform device
 * @pdev: platform device
 *
 * Called during system shutdown to perform charger cleanup, including
 * disabling watchdog timers or other chip-specific shutdown procedures.
 */
static void bq257xx_charger_shutdown(struct platform_device *pdev)
{
	struct bq257xx_chg *pdata = platform_get_drvdata(pdev);

	if (pdata->bq->type == SC8886)
		sc8886_quiesce(pdata);
	else
		pdata->chip->bq257xx_hw_shutdown(pdata);
}

static int bq257xx_charger_suspend(struct device *dev)
{
	struct bq257xx_chg *pdata = dev_get_drvdata(dev);
	int ret;

	if (pdata->bq->type != SC8886)
		return 0;

	guard(mutex)(&pdata->bq->role_lock);
	/* Don't leave a powered port without detach handling in deep sleep. */
	if (pdata->bq->sourcing)
		return -EBUSY;
	ret = sc8886_inhibit(pdata);
	pdata->session.suspended = !ret;
	if (!ret)
		pdata->bq->source_blocked = true;
	return ret;
}

static int bq257xx_charger_resume(struct device *dev)
{
	struct bq257xx_chg *pdata = dev_get_drvdata(dev);

	if (pdata->bq->type == SC8886) {
		scoped_guard(mutex, &pdata->bq->role_lock) {
			pdata->session.suspended = false;
			pdata->bq->source_blocked = !pdata->session.ready;
		}
		power_supply_external_power_changed(pdata->charger);
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(bq257xx_charger_pm, bq257xx_charger_suspend,
				bq257xx_charger_resume);

static struct platform_driver bq257xx_chg_driver = {
	.driver = {
		.name = "bq257xx-charger",
		.pm = pm_sleep_ptr(&bq257xx_charger_pm),
	},
	.probe = bq257xx_charger_probe,
	.shutdown = bq257xx_charger_shutdown,
};
module_platform_driver(bq257xx_chg_driver);

MODULE_DESCRIPTION("bq257xx charger driver");
MODULE_AUTHOR("Chris Morgan <macromorgan@hotmail.com>");
MODULE_LICENSE("GPL");
