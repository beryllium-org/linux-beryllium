// SPDX-License-Identifier: GPL-2.0-only
/* MicroArray SPI fingerprint sensor identification. */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/string.h>

#define MAFP_RESET	0x8c
#define MAFP_STATUS	0x00
#define MAFP_CHIP_ID	0x04
#define MAFP_FRAME_LEN	4
#define MAFP_MAX_HZ	6000000

#define MAFP_ID_FP36	0x24
#define MAFP_ID_40	0x40	/* Accepted by Fyde, geometry unknown */
#define MAFP_ID_FP88	0x58

struct mafp_result {
	u8 status;
	u8 id;
};

/* One full-duplex frame per chip select, not a write followed by a read. */
static int mafp_command(struct spi_device *spi, u8 *tx, u8 *rx, u8 cmd)
{
	struct spi_transfer xfer = {
		.tx_buf = tx,
		.rx_buf = rx,
		.len = MAFP_FRAME_LEN,
		.bits_per_word = 8,
	};
	struct spi_message msg;
	int ret;

	tx[0] = cmd;
	spi_message_init_with_transfers(&msg, &xfer, 1);
	ret = spi_sync(spi, &msg);
	if (!ret && msg.actual_length != MAFP_FRAME_LEN)
		ret = -EIO;
	if (ret)
		return dev_err_probe(&spi->dev, ret, "SPI command 0x%02x failed\n", cmd);

	return 0;
}

static bool mafp_ready(u8 status)
{
	return status == 0x41 || status == 0x45;
}

static bool mafp_known_id(u8 id)
{
	return id == MAFP_ID_FP36 || id == MAFP_ID_40 || id == MAFP_ID_FP88;
}

static int mafp_identify(struct spi_device *spi, struct mafp_result *result)
{
	struct device *dev = &spi->dev;
	u8 status[MAFP_FRAME_LEN], first[MAFP_FRAME_LEN];
	int i, ret;

	u8 *tx __free(kfree) = kzalloc(MAFP_FRAME_LEN, GFP_KERNEL);
	if (!tx)
		return -ENOMEM;

	u8 *rx __free(kfree) = kmalloc(MAFP_FRAME_LEN, GFP_KERNEL);
	if (!rx)
		return -ENOMEM;

	/* Fyde's HAL sends the register followed by three zero bytes. */
	ret = mafp_command(spi, tx, rx, MAFP_RESET);
	if (ret)
		return ret;

	/* Match the vendor kernel's delay before the first status read. */
	usleep_range(8000, 9000);
	for (i = 0; i < 20; i++) {
		if (i)
			usleep_range(1000, 1500);
		ret = mafp_command(spi, tx, rx, MAFP_STATUS);
		if (ret)
			return ret;
		if (mafp_ready(rx[3]))
			break;
	}

	if (!mafp_ready(rx[3]))
		return dev_err_probe(dev, -ETIMEDOUT,
				     "reset status bytes %02x %02x\n", rx[2], rx[3]);

	memcpy(status, rx, sizeof(status));
	ret = mafp_command(spi, tx, rx, MAFP_CHIP_ID);
	if (ret)
		return ret;
	memcpy(first, rx, sizeof(first));

	ret = mafp_command(spi, tx, rx, MAFP_CHIP_ID);
	if (ret)
		return ret;

	/*
	 * Fyde's identification path reads byte 3. Byte 2 is useful for
	 * diagnosing framing differences, not an alternative ID source.
	 */
	if (first[3] != rx[3] || !mafp_known_id(rx[3]))
		return dev_err_probe(dev, -ENODEV,
				     "status %02x %02x, ID reads %02x %02x / %02x %02x\n",
				     status[2], status[3], first[2], first[3], rx[2], rx[3]);
	if (mafp_ready(status[2]) && first[2] == rx[2] &&
	    mafp_known_id(rx[2]) && rx[2] != rx[3])
		return dev_err_probe(dev, -ENODEV, "conflicting IDs %02x %02x\n",
				     rx[2], rx[3]);

	result->status = status[3];
	result->id = rx[3];
	return 0;
}

/* Check the configured fixed rails, not a measurement of their outputs. */
static int mafp_check_supply(struct device *dev, struct regulator *supply,
			     const char *name, int expected_uv)
{
	int uv = regulator_get_voltage(supply);

	if (uv < 0)
		return dev_err_probe(dev, uv, "cannot read %s voltage\n", name);
	if (uv != expected_uv)
		return dev_err_probe(dev, -EINVAL, "unexpected %s voltage: %d uV\n",
				     name, uv);

	return 0;
}

static int mafp_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct pinctrl_state *parked, *active;
	struct regulator *vddio, *vdda;
	struct mafp_result result = {};
	struct gpio_desc *reset;
	struct pinctrl *pins;
	int ret, err;

	/* Don't power the reader if we can't issue intact mode 3 frames. */
	if (spi->mode != SPI_MODE_3 || !spi->max_speed_hz ||
	    spi->max_speed_hz < spi->controller->min_speed_hz ||
	    spi->max_speed_hz > MAFP_MAX_HZ ||
	    spi_max_transfer_size(spi) < MAFP_FRAME_LEN ||
	    (spi->controller->flags & (SPI_CONTROLLER_HALF_DUPLEX |
				       SPI_CONTROLLER_NO_TX | SPI_CONTROLLER_NO_RX)))
		return dev_err_probe(dev, -EINVAL, "unsupported SPI configuration\n");

	pins = devm_pinctrl_get(dev);
	if (IS_ERR(pins))
		return dev_err_probe(dev, PTR_ERR(pins), "missing pinctrl\n");

	parked = pinctrl_lookup_state(pins, PINCTRL_STATE_DEFAULT);
	if (IS_ERR(parked))
		return dev_err_probe(dev, PTR_ERR(parked), "missing default pins\n");

	active = pinctrl_lookup_state(pins, "active");
	if (IS_ERR(active))
		return dev_err_probe(dev, PTR_ERR(active), "missing active pins\n");

	ret = pinctrl_select_state(pins, parked);
	if (ret)
		return dev_err_probe(dev, ret, "cannot park SPI pins\n");

	/* Both supplies are required. Never substitute a dummy regulator. */
	vddio = devm_regulator_get_optional(dev, "vddio");
	if (IS_ERR(vddio))
		return dev_err_probe(dev, PTR_ERR(vddio), "missing VDDIO\n");

	vdda = devm_regulator_get_optional(dev, "vdda");
	if (IS_ERR(vdda))
		return dev_err_probe(dev, PTR_ERR(vdda), "missing VDDA\n");

	ret = mafp_check_supply(dev, vddio, "VDDIO", 1800000);
	if (ret)
		return ret;
	ret = mafp_check_supply(dev, vdda, "VDDA", 2800000);
	if (ret)
		return ret;

	reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "missing reset GPIO\n");
	if (!gpiod_is_active_low(reset))
		return dev_err_probe(dev, -EINVAL, "reset must be active low\n");

	ret = gpiod_direction_output(reset, 1);
	if (ret)
		return dev_err_probe(dev, ret, "cannot assert initial reset\n");

	ret = regulator_enable(vddio);
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable VDDIO\n");

	ret = regulator_enable(vdda);
	if (ret) {
		dev_err_probe(dev, ret, "cannot enable VDDA\n");
		goto disable_vddio;
	}

	/* Provisional settling intervals; keep reset asserted during ramp. */
	usleep_range(5000, 6000);
	ret = pinctrl_select_state(pins, active);
	if (ret) {
		dev_err_probe(dev, ret, "cannot activate SPI pins\n");
		goto park_pins;
	}

	ret = gpiod_set_value_cansleep(reset, 0);
	if (ret) {
		dev_err(dev, "cannot deassert reset: %d\n", ret);
	} else {
		msleep(20);
		ret = mafp_identify(spi, &result);
	}

	/* Identification only. Do not leave an idle sensor powered. */
	err = gpiod_set_value_cansleep(reset, 1);
	if (err) {
		dev_err(dev, "cannot assert reset: %d\n", err);
		ret = ret ?: err;
	}

park_pins:
	/* Do not leave CS, clock or pull-ups driving an unpowered reader. */
	err = pinctrl_select_state(pins, parked);
	if (err) {
		dev_err(dev, "cannot restore parked SPI pins: %d\n", err);
		ret = ret ?: err;
	}
	err = regulator_disable(vdda);
	if (err) {
		dev_err(dev, "cannot disable VDDA: %d\n", err);
		ret = ret ?: err;
	}

disable_vddio:
	err = regulator_disable(vddio);
	if (err)
		dev_err(dev, "cannot disable VDDIO: %d\n", err);

	if (ret || err) {
		if (result.id)
			dev_err(dev, "ID 0x%02x read but cleanup failed\n", result.id);
		return ret ?: err;
	}

	dev_info(dev, "identification complete: status 0x%02x, chip ID 0x%02x at byte 3\n",
		 result.status, result.id);
	return 0;
}

static const struct of_device_id mafp_of_match[] = {
	{ .compatible = "microarray,microarray-fp" },
	{ }
};
MODULE_DEVICE_TABLE(of, mafp_of_match);

static const struct spi_device_id mafp_ids[] = {
	{ "microarray-fp" },
	{ }
};
MODULE_DEVICE_TABLE(spi, mafp_ids);

static struct spi_driver mafp_driver = {
	.driver = {
		.name = "microarray-fp",
		.of_match_table = mafp_of_match,
	},
	.probe = mafp_probe,
	.id_table = mafp_ids,
};
module_spi_driver(mafp_driver);

MODULE_DESCRIPTION("MicroArray SPI fingerprint sensor identification");
MODULE_LICENSE("GPL");
