// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm LCD bias (LCDB) regulators
 *
 * The LCDB block of PM8150L generates the positive (LDO) and negative (NCP)
 * bias supplies of LCD panels from one boost stage. The two outputs have
 * their own voltage, but a single module enable. Register layout and enable
 * sequence follow the downstream qpnp-lcdb-regulator driver.
 */

#include <linux/delay.h>
#include <linux/linear_range.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define LCDB_INT_RT_STS			0x10
#define  LCDB_VREG_OK			BIT(0)
#define LCDB_BST_OUTPUT_VOLTAGE		0x41
#define  LCDB_BST_VOLTAGE_MASK		GENMASK(5, 0)
#define LCDB_ENABLE_CTL1		0x46
#define  LCDB_MODULE_EN			BIT(7)
#define LCDB_LDO_OUTPUT_VOLTAGE		0x71
#define LCDB_LDO_FORCE_PD_CTL		0x79
#define  LCDB_LDO_FORCE_PD_EN		BIT(0)
#define  LCDB_LDO_FORCE_PD_MODE		BIT(7)
#define LCDB_NCP_OUTPUT_VOLTAGE		0x81
#define  LCDB_OUTPUT_VOLTAGE_MASK	GENMASK(4, 0)

#define LCDB_BST_MIN_UV			4700000
#define LCDB_BST_MAX_UV			6275000
#define LCDB_BST_STEP_UV		25000
#define LCDB_BST_HEADROOM_UV		150000

enum { LCDB_LDO, LCDB_NCP, LCDB_NUM };

struct qcom_lcdb {
	struct device *dev;
	struct regmap *regmap;
	u16 base;
	struct mutex lock;
	unsigned long enabled;		/* one bit per output */
	int uv[LCDB_NUM];
};

/* 4.0-4.9 V in 100 mV steps, then 4.95-6.0 V in 50 mV steps */
static const struct linear_range lcdb_output_ranges[] = {
	REGULATOR_LINEAR_RANGE(4000000, 0, 9, 100000),
	REGULATOR_LINEAR_RANGE(4950000, 10, 31, 50000),
};

static const u8 lcdb_voltage_reg[LCDB_NUM] = {
	[LCDB_LDO] = LCDB_LDO_OUTPUT_VOLTAGE,
	[LCDB_NCP] = LCDB_NCP_OUTPUT_VOLTAGE,
};

static int lcdb_module_enable(struct qcom_lcdb *lcdb)
{
	unsigned int sts;
	int ret;

	ret = regmap_write(lcdb->regmap, lcdb->base + LCDB_ENABLE_CTL1,
			   LCDB_MODULE_EN);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(lcdb->regmap,
				       lcdb->base + LCDB_INT_RT_STS, sts,
				       sts & LCDB_VREG_OK, 1000, 20000);
	if (ret)
		dev_err(lcdb->dev, "outputs did not reach regulation\n");

	return ret;
}

static int lcdb_module_disable(struct qcom_lcdb *lcdb)
{
	int ret;

	/* Force the pull-down so that the outputs discharge quickly */
	ret = regmap_write(lcdb->regmap, lcdb->base + LCDB_LDO_FORCE_PD_CTL,
			   LCDB_LDO_FORCE_PD_EN | LCDB_LDO_FORCE_PD_MODE);
	if (ret)
		return ret;

	ret = regmap_write(lcdb->regmap, lcdb->base + LCDB_ENABLE_CTL1, 0);
	if (ret)
		return ret;

	usleep_range(10000, 11000);

	return regmap_write(lcdb->regmap, lcdb->base + LCDB_LDO_FORCE_PD_CTL, 0);
}

static int lcdb_enable(struct regulator_dev *rdev)
{
	struct qcom_lcdb *lcdb = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	int ret = 0;

	mutex_lock(&lcdb->lock);
	if (!lcdb->enabled)
		ret = lcdb_module_enable(lcdb);
	if (!ret)
		set_bit(id, &lcdb->enabled);
	mutex_unlock(&lcdb->lock);

	return ret;
}

static int lcdb_disable(struct regulator_dev *rdev)
{
	struct qcom_lcdb *lcdb = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	int ret = 0;

	mutex_lock(&lcdb->lock);
	clear_bit(id, &lcdb->enabled);
	if (!lcdb->enabled)
		ret = lcdb_module_disable(lcdb);
	if (ret)
		set_bit(id, &lcdb->enabled);
	mutex_unlock(&lcdb->lock);

	return ret;
}

static int lcdb_is_enabled(struct regulator_dev *rdev)
{
	struct qcom_lcdb *lcdb = rdev_get_drvdata(rdev);

	return test_bit(rdev_get_id(rdev), &lcdb->enabled);
}

/* The boost must stay a headroom above the higher of the two outputs */
static int lcdb_set_boost(struct qcom_lcdb *lcdb)
{
	int uv = max(lcdb->uv[LCDB_LDO], lcdb->uv[LCDB_NCP]) + LCDB_BST_HEADROOM_UV;
	unsigned int sel;

	uv = clamp(uv, LCDB_BST_MIN_UV, LCDB_BST_MAX_UV);
	sel = DIV_ROUND_UP(uv - LCDB_BST_MIN_UV, LCDB_BST_STEP_UV);

	return regmap_update_bits(lcdb->regmap,
				  lcdb->base + LCDB_BST_OUTPUT_VOLTAGE,
				  LCDB_BST_VOLTAGE_MASK, sel);
}

static int lcdb_set_voltage_sel(struct regulator_dev *rdev, unsigned int sel)
{
	struct qcom_lcdb *lcdb = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	int uv, old, ret;

	uv = regulator_list_voltage_linear_range(rdev, sel);
	if (uv < 0)
		return uv;

	mutex_lock(&lcdb->lock);
	old = lcdb->uv[id];
	lcdb->uv[id] = uv;

	/* Raise the boost before an output, lower it after */
	if (uv > old) {
		ret = lcdb_set_boost(lcdb);
		if (ret)
			goto out;
	}

	ret = regmap_update_bits(lcdb->regmap, lcdb->base + lcdb_voltage_reg[id],
				 LCDB_OUTPUT_VOLTAGE_MASK, sel);
	if (!ret && uv < old)
		ret = lcdb_set_boost(lcdb);
out:
	if (ret)
		lcdb->uv[id] = old;
	mutex_unlock(&lcdb->lock);

	return ret;
}

static int lcdb_get_voltage_sel(struct regulator_dev *rdev)
{
	struct qcom_lcdb *lcdb = rdev_get_drvdata(rdev);
	unsigned int val;
	int ret;

	ret = regmap_read(lcdb->regmap,
			  lcdb->base + lcdb_voltage_reg[rdev_get_id(rdev)], &val);
	if (ret)
		return ret;

	return val & LCDB_OUTPUT_VOLTAGE_MASK;
}

static const struct regulator_ops lcdb_ops = {
	.enable = lcdb_enable,
	.disable = lcdb_disable,
	.is_enabled = lcdb_is_enabled,
	.list_voltage = regulator_list_voltage_linear_range,
	.map_voltage = regulator_map_voltage_linear_range,
	.set_voltage_sel = lcdb_set_voltage_sel,
	.get_voltage_sel = lcdb_get_voltage_sel,
};

static const struct regulator_desc lcdb_desc[LCDB_NUM] = {
	[LCDB_LDO] = {
		.name = "ldo",
		.of_match = "ldo",
		.id = LCDB_LDO,
		.ops = &lcdb_ops,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.n_voltages = 32,
		.linear_ranges = lcdb_output_ranges,
		.n_linear_ranges = ARRAY_SIZE(lcdb_output_ranges),
	},
	[LCDB_NCP] = {
		.name = "ncp",
		.of_match = "ncp",
		.id = LCDB_NCP,
		.ops = &lcdb_ops,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.n_voltages = 32,
		.linear_ranges = lcdb_output_ranges,
		.n_linear_ranges = ARRAY_SIZE(lcdb_output_ranges),
	},
};

static int qcom_lcdb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config cfg = {};
	struct regulator_dev *rdev;
	struct qcom_lcdb *lcdb;
	unsigned int val;
	int i, ret;

	lcdb = devm_kzalloc(dev, sizeof(*lcdb), GFP_KERNEL);
	if (!lcdb)
		return -ENOMEM;

	lcdb->dev = dev;
	lcdb->base = (uintptr_t)device_get_match_data(dev);
	lcdb->regmap = dev_get_regmap(dev->parent, NULL);
	if (!lcdb->regmap)
		return dev_err_probe(dev, -ENODEV, "no parent regmap\n");

	ret = devm_mutex_init(dev, &lcdb->lock);
	if (ret)
		return ret;

	/* Adopt the state the bootloader left, for both outputs */
	ret = regmap_read(lcdb->regmap, lcdb->base + LCDB_ENABLE_CTL1, &val);
	if (ret)
		return ret;
	if (val & LCDB_MODULE_EN)
		lcdb->enabled = BIT(LCDB_LDO) | BIT(LCDB_NCP);

	for (i = 0; i < LCDB_NUM; i++) {
		ret = regmap_read(lcdb->regmap, lcdb->base + lcdb_voltage_reg[i], &val);
		if (ret)
			return ret;
		ret = linear_range_get_value_array(lcdb_output_ranges,
						   ARRAY_SIZE(lcdb_output_ranges),
						   val & LCDB_OUTPUT_VOLTAGE_MASK,
						   (unsigned int *)&lcdb->uv[i]);
		if (ret)
			return ret;
	}

	cfg.dev = dev;
	cfg.regmap = lcdb->regmap;
	cfg.driver_data = lcdb;

	for (i = 0; i < LCDB_NUM; i++) {
		rdev = devm_regulator_register(dev, &lcdb_desc[i], &cfg);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "failed to register %s\n",
					     lcdb_desc[i].name);
	}

	return 0;
}

static const struct of_device_id qcom_lcdb_match[] = {
	{ .compatible = "qcom,pm8150l-lcdb", .data = (void *)0xec00 },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_lcdb_match);

static struct platform_driver qcom_lcdb_driver = {
	.probe = qcom_lcdb_probe,
	.driver = {
		.name = "qcom-lcdb-regulator",
		.of_match_table = qcom_lcdb_match,
	},
};
module_platform_driver(qcom_lcdb_driver);

MODULE_DESCRIPTION("Qualcomm LCD bias (LCDB) regulators");
MODULE_LICENSE("GPL");
