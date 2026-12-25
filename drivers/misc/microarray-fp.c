// SPDX-License-Identifier: GPL-2.0-only
/* MicroArray SPI fingerprint sensor identification. */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/string.h>

#define MAFP_RESET	0x8c
#define MAFP_STATUS	0x00
#define MAFP_CHIP_ID	0x04
#define MAFP_FRAME_LEN	4

#define MAFP_ID_FP36	0x24
#define MAFP_ID_40	0x40	/* Accepted by Fyde, geometry unknown */
#define MAFP_ID_FP88	0x58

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

static int mafp_identify(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	u8 status[MAFP_FRAME_LEN], first[MAFP_FRAME_LEN];
	int lane = -1;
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

	for (i = 0; i < 20; i++) {
		usleep_range(1000, 1500);
		ret = mafp_command(spi, tx, rx, MAFP_STATUS);
		if (ret)
			return ret;
		if (mafp_ready(rx[3]) || mafp_ready(rx[2]))
			break;
	}

	if (!mafp_ready(rx[3]) && !mafp_ready(rx[2]))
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
	 * Fyde reads byte 3; other MicroArray hosts sample byte 2. Require
	 * readiness and two matching ID reads at the same offset. Never
	 * choose between conflicting IDs by guessing the sensor geometry.
	 */
	for (i = 3; i >= 2; i--) {
		if (!mafp_ready(status[i]) || first[i] != rx[i] ||
		    !mafp_known_id(rx[i]))
			continue;
		if (lane >= 0 && rx[lane] != rx[i])
			return dev_err_probe(dev, -ENODEV,
					     "conflicting IDs %02x %02x\n", rx[2], rx[3]);
		if (lane < 0)
			lane = i;
	}
	if (lane < 0)
		return dev_err_probe(dev, -ENODEV,
				     "status %02x %02x, ID reads %02x %02x / %02x %02x\n",
				     status[2], status[3], first[2], first[3], rx[2], rx[3]);

	dev_info(dev, "status 0x%02x, chip ID 0x%02x at byte %d\n",
		 status[lane], rx[lane], lane);
	return 0;
}

static int mafp_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct regulator *vddio, *vdda;
	struct gpio_desc *reset;
	int ret, err;

	/* Both supplies are required. Never substitute a dummy regulator. */
	vddio = devm_regulator_get_optional(dev, "vddio");
	if (IS_ERR(vddio))
		return dev_err_probe(dev, PTR_ERR(vddio), "missing VDDIO\n");

	vdda = devm_regulator_get_optional(dev, "vdda");
	if (IS_ERR(vdda))
		return dev_err_probe(dev, PTR_ERR(vdda), "missing VDDA\n");

	reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "missing reset GPIO\n");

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
	ret = gpiod_set_value_cansleep(reset, 0);
	if (ret) {
		dev_err(dev, "cannot deassert reset: %d\n", ret);
	} else {
		msleep(20);
		ret = mafp_identify(spi);
	}

	/* Identification only. Do not leave an idle sensor powered. */
	err = gpiod_set_value_cansleep(reset, 1);
	if (err) {
		dev_err(dev, "cannot assert reset: %d\n", err);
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

	return ret ?: err;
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
