// SPDX-License-Identifier: GPL-2.0+
/*
 * Willsemi WL2864C camera power management IC: seven LDOs over I2C.
 *
 * Based on the downstream Motorola driver (wl2864c-regulator.c,
 * Copyright (C) 2019 Motorola Mobility LLC, author ChengLong).
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>

#define WL2864C_CHIP_REV		0x00
#define WL2864C_CURRENT_LIMITSEL	0x01
#define WL2864C_LDO1_VOUT		0x03
#define WL2864C_LDO_EN			0x0e
#define WL2864C_SEQ_STATUS		0x0f

enum wl2864c_regulators {
	WL2864C_LDO1,
	WL2864C_LDO2,
	WL2864C_LDO3,
	WL2864C_LDO4,
	WL2864C_LDO5,
	WL2864C_LDO6,
	WL2864C_LDO7,
	WL2864C_NUM_REGULATORS,
};

static const struct regmap_range wl2864c_writeable_ranges[] = {
	regmap_reg_range(WL2864C_CURRENT_LIMITSEL, WL2864C_SEQ_STATUS),
};

static const struct regmap_access_table wl2864c_writeable_table = {
	.yes_ranges = wl2864c_writeable_ranges,
	.n_yes_ranges = ARRAY_SIZE(wl2864c_writeable_ranges),
};

static const struct regmap_config wl2864c_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = WL2864C_SEQ_STATUS,
	.wr_table = &wl2864c_writeable_table,
	.cache_type = REGCACHE_NONE,
};

static const struct regulator_ops wl2864c_ldo_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
};

/* LDO1/2 (digital rails) run from vin1, LDO3-7 from vin2; 12.5 mV steps */
#define WL2864C_LDO(_id, _name, _supply, _min)			\
	[WL2864C_##_id] = {					\
		.name = _name,					\
		.of_match = of_match_ptr(_name),		\
		.regulators_node = of_match_ptr("regulators"),	\
		.supply_name = _supply,				\
		.id = WL2864C_##_id,				\
		.ops = &wl2864c_ldo_ops,			\
		.type = REGULATOR_VOLTAGE,			\
		.owner = THIS_MODULE,				\
		.n_voltages = 256,				\
		.min_uV = _min,					\
		.uV_step = 12500,				\
		.vsel_reg = WL2864C_LDO1_VOUT + WL2864C_##_id,	\
		.vsel_mask = 0xff,				\
		.enable_reg = WL2864C_LDO_EN,			\
		.enable_mask = BIT(WL2864C_##_id),		\
	}

static const struct regulator_desc wl2864c_regulators[WL2864C_NUM_REGULATORS] = {
	WL2864C_LDO(LDO1, "ldo1", "vin1", 600000),
	WL2864C_LDO(LDO2, "ldo2", "vin1", 600000),
	WL2864C_LDO(LDO3, "ldo3", "vin2", 1200000),
	WL2864C_LDO(LDO4, "ldo4", "vin2", 1200000),
	WL2864C_LDO(LDO5, "ldo5", "vin2", 1200000),
	WL2864C_LDO(LDO6, "ldo6", "vin2", 1200000),
	WL2864C_LDO(LDO7, "ldo7", "vin2", 1200000),
};

static int wl2864c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regulator_config config = { };
	struct gpio_desc *enable;
	struct regmap *regmap;
	unsigned int rev;
	int i, ret;

	/* The chip only answers with its enable pin asserted */
	enable = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(enable))
		return dev_err_probe(dev, PTR_ERR(enable), "failed to get enable GPIO\n");
	if (enable)
		usleep_range(10000, 11000);

	regmap = devm_regmap_init_i2c(client, &wl2864c_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap), "failed to init regmap\n");

	ret = regmap_read(regmap, WL2864C_CHIP_REV, &rev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the chip revision\n");
	dev_info(dev, "chip revision %#x\n", rev);

	/* Start with all outputs off, as downstream does */
	ret = regmap_write(regmap, WL2864C_LDO_EN, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to disable the LDOs\n");

	config.dev = dev;
	config.regmap = regmap;

	for (i = 0; i < WL2864C_NUM_REGULATORS; i++) {
		struct regulator_dev *rdev;

		rdev = devm_regulator_register(dev, &wl2864c_regulators[i], &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev), "failed to register %s\n",
					     wl2864c_regulators[i].name);
	}

	return 0;
}

static const struct of_device_id wl2864c_of_match[] = {
	{ .compatible = "willsemi,wl2864c" },
	{ }
};
MODULE_DEVICE_TABLE(of, wl2864c_of_match);

static const struct i2c_device_id wl2864c_i2c_id[] = {
	{ "wl2864c" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, wl2864c_i2c_id);

static struct i2c_driver wl2864c_driver = {
	.driver = {
		.name = "wl2864c-regulator",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table = wl2864c_of_match,
	},
	.probe = wl2864c_probe,
	.id_table = wl2864c_i2c_id,
};
module_i2c_driver(wl2864c_driver);

MODULE_DESCRIPTION("Willsemi WL2864C camera PMIC regulator driver");
MODULE_LICENSE("GPL");
