// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2020 MediaTek Inc.
/*
 * Dongwoon DW9767 and Giantec GT9772 voice coil lens driver, based on the
 * DW9768 driver. Initialisation from Motorola's stock camera module
 * configuration for the moto g 5G plus.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define DW9767_NAME				"dw9767"
#define DW9767_MAX_FOCUS_POS			(1024 - 1)
/*
 * This sets the minimum granularity for the focus positions.
 * A value of 1 gives maximum accuracy for a desired focus position
 */
#define DW9767_FOCUS_STEPS			1

/* Power control: bit 0 is power down */
#define DW9767_PD_CONTROL_REG			0x02
#define DW9767_PD_MODE_OFF			0x00
#define DW9767_PD_MODE_EN			BIT(0)

/* 10-bit lens position, MSB first */
#define DW9767_MSB_ADDR				0x03

/* Drive mode, clock prescaler and settle timing */
#define DW9767_MODE_REG				0x06
#define DW9767_PRESC_REG			0x07
#define DW9767_TIMING_REG			0x08

/* GT9772: unlocks the mode registers */
#define GT9772_ADVANCE_REG			0xed
#define GT9772_ADVANCE_VAL			0xab

struct dw9767_cfg {
	bool advance;		/* GT9772 register unlock */
	u8 mode;
	u8 presc;
	u8 timing;
};

/* Values as stock programs them */
static const struct dw9767_cfg dw9767_cfg = {
	.mode = 0x0b,
	.presc = 0x01,
	.timing = 0x42,
};

static const struct dw9767_cfg gt9772_cfg = {
	.advance = true,
	.mode = 0x84,
	.presc = 0x01,
	.timing = 0x49,
};

/* Wait after leaving power down */
#define DW9767_T_OPR_US				1000
/* Step and delay when moving the lens to and from rest */
#define DW9767_MOVE_STEPS			16
#define DW9767_MOVE_DELAY_US			2000

static const char * const dw9767_supply_names[] = {
	"vin",	/* Digital I/O power */
	"vdd",	/* VCM power */
};

/* dw9767 device structure */
struct dw9767 {
	struct regulator_bulk_data supplies[ARRAY_SIZE(dw9767_supply_names)];
	const struct dw9767_cfg *cfg;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *focus;
	struct v4l2_subdev sd;

};

static inline struct dw9767 *sd_to_dw9767(struct v4l2_subdev *subdev)
{
	return container_of(subdev, struct dw9767, sd);
}

static int dw9767_set_dac(struct dw9767 *dw9767, u16 val)
{
	struct i2c_client *client = v4l2_get_subdevdata(&dw9767->sd);

	/* Write VCM position to registers */
	return i2c_smbus_write_word_swapped(client, DW9767_MSB_ADDR, val);
}

static int dw9767_init(struct dw9767 *dw9767)
{
	struct i2c_client *client = v4l2_get_subdevdata(&dw9767->sd);
	const struct dw9767_cfg *cfg = dw9767->cfg;
	int ret, val;

	if (cfg->advance) {
		ret = i2c_smbus_write_byte_data(client, GT9772_ADVANCE_REG,
						GT9772_ADVANCE_VAL);
		if (ret < 0)
			return ret;
	}

	ret = i2c_smbus_write_byte_data(client, DW9767_PD_CONTROL_REG,
					DW9767_PD_MODE_EN);
	if (ret < 0)
		return ret;

	usleep_range(DW9767_T_OPR_US, DW9767_T_OPR_US + 100);

	ret = i2c_smbus_write_byte_data(client, DW9767_PD_CONTROL_REG,
					DW9767_PD_MODE_OFF);
	if (ret < 0)
		return ret;

	usleep_range(DW9767_T_OPR_US, DW9767_T_OPR_US + 100);

	ret = i2c_smbus_write_byte_data(client, DW9767_MODE_REG, cfg->mode);
	if (!ret)
		ret = i2c_smbus_write_byte_data(client, DW9767_PRESC_REG,
						cfg->presc);
	if (!ret)
		ret = i2c_smbus_write_byte_data(client, DW9767_TIMING_REG,
						cfg->timing);
	if (ret < 0)
		return ret;

	for (val = dw9767->focus->val % DW9767_MOVE_STEPS;
	     val <= dw9767->focus->val;
	     val += DW9767_MOVE_STEPS) {
		ret = dw9767_set_dac(dw9767, val);
		if (ret) {
			dev_err(&client->dev, "I2C failure: %d", ret);
			return ret;
		}
		usleep_range(DW9767_MOVE_DELAY_US, DW9767_MOVE_DELAY_US + 1000);
	}

	return 0;
}

static int dw9767_release(struct dw9767 *dw9767)
{
	struct i2c_client *client = v4l2_get_subdevdata(&dw9767->sd);
	int ret, val;

	val = round_down(dw9767->focus->val, DW9767_MOVE_STEPS);
	for ( ; val >= 0; val -= DW9767_MOVE_STEPS) {
		ret = dw9767_set_dac(dw9767, val);
		if (ret) {
			dev_err(&client->dev, "I2C write fail: %d", ret);
			return ret;
		}
		usleep_range(DW9767_MOVE_DELAY_US, DW9767_MOVE_DELAY_US + 1000);
	}

	ret = i2c_smbus_write_byte_data(client, DW9767_PD_CONTROL_REG,
					DW9767_PD_MODE_EN);
	if (ret < 0)
		return ret;

	/*
	 * DW9769 requires waiting delay time of t_OPR
	 * after PD reset takes place.
	 */
	usleep_range(DW9767_T_OPR_US, DW9767_T_OPR_US + 100);

	return 0;
}

static int dw9767_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct dw9767 *dw9767 = sd_to_dw9767(sd);

	dw9767_release(dw9767);
	regulator_bulk_disable(ARRAY_SIZE(dw9767_supply_names),
			       dw9767->supplies);

	return 0;
}

static int dw9767_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct dw9767 *dw9767 = sd_to_dw9767(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(dw9767_supply_names),
				    dw9767->supplies);
	if (ret < 0) {
		dev_err(dev, "failed to enable regulators\n");
		return ret;
	}

	/*
	 * The datasheet refers to t_OPR that needs to be waited before sending
	 * I2C commands after power-up.
	 */
	usleep_range(DW9767_T_OPR_US, DW9767_T_OPR_US + 100);

	ret = dw9767_init(dw9767);
	if (ret < 0)
		goto disable_regulator;

	return 0;

disable_regulator:
	regulator_bulk_disable(ARRAY_SIZE(dw9767_supply_names),
			       dw9767->supplies);

	return ret;
}

static int dw9767_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct dw9767 *dw9767 = container_of(ctrl->handler,
					     struct dw9767, ctrls);

	if (ctrl->id == V4L2_CID_FOCUS_ABSOLUTE)
		return dw9767_set_dac(dw9767, ctrl->val);

	return 0;
}

static const struct v4l2_ctrl_ops dw9767_ctrl_ops = {
	.s_ctrl = dw9767_set_ctrl,
};

static int dw9767_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int dw9767_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put_autosuspend(sd->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops dw9767_int_ops = {
	.open = dw9767_open,
	.close = dw9767_close,
};

static const struct v4l2_subdev_ops dw9767_ops = { };

static int dw9767_init_controls(struct dw9767 *dw9767)
{
	struct v4l2_ctrl_handler *hdl = &dw9767->ctrls;
	const struct v4l2_ctrl_ops *ops = &dw9767_ctrl_ops;

	v4l2_ctrl_handler_init(hdl, 1);

	dw9767->focus = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_FOCUS_ABSOLUTE, 0,
					  DW9767_MAX_FOCUS_POS,
					  DW9767_FOCUS_STEPS, 0);

	if (hdl->error)
		return hdl->error;

	dw9767->sd.ctrl_handler = hdl;

	return 0;
}

static int dw9767_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct dw9767 *dw9767;
	bool full_power;
	unsigned int i;
	int ret;

	dw9767 = devm_kzalloc(dev, sizeof(*dw9767), GFP_KERNEL);
	if (!dw9767)
		return -ENOMEM;

	/* Initialize subdev */
	v4l2_i2c_subdev_init(&dw9767->sd, client, &dw9767_ops);

	dw9767->cfg = device_get_match_data(dev);
	if (!dw9767->cfg)
		return -ENODEV;

	for (i = 0; i < ARRAY_SIZE(dw9767_supply_names); i++)
		dw9767->supplies[i].supply = dw9767_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(dw9767_supply_names),
				      dw9767->supplies);
	if (ret) {
		dev_err(dev, "failed to get regulators\n");
		return ret;
	}

	/* Initialize controls */
	ret = dw9767_init_controls(dw9767);
	if (ret)
		goto err_free_handler;

	/* Initialize subdev */
	dw9767->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	dw9767->sd.internal_ops = &dw9767_int_ops;

	ret = media_entity_pads_init(&dw9767->sd.entity, 0, NULL);
	if (ret < 0)
		goto err_free_handler;

	dw9767->sd.entity.function = MEDIA_ENT_F_LENS;

	/*
	 * Figure out whether we're going to power up the device here. Generally
	 * this is done if CONFIG_PM is disabled in a DT system or the device is
	 * to be powered on in an ACPI system. Similarly for power off in
	 * remove.
	 */
	full_power = (is_acpi_node(dev_fwnode(dev)) &&
		      acpi_dev_state_d0(dev)) ||
		     (is_of_node(dev_fwnode(dev)) && !IS_ENABLED(CONFIG_PM));
	if (full_power) {
		ret = dw9767_runtime_resume(dev);
		if (ret < 0) {
			dev_err(dev, "failed to power on: %d\n", ret);
			goto err_clean_entity;
		}
		pm_runtime_set_active(dev);
	}

	pm_runtime_enable(dev);
	ret = v4l2_async_register_subdev(&dw9767->sd);
	if (ret < 0) {
		dev_err(dev, "failed to register V4L2 subdev: %d", ret);
		goto err_power_off;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

err_power_off:
	pm_runtime_disable(dev);
	if (full_power) {
		dw9767_runtime_suspend(dev);
		pm_runtime_set_suspended(dev);
	}
err_clean_entity:
	media_entity_cleanup(&dw9767->sd.entity);
err_free_handler:
	v4l2_ctrl_handler_free(&dw9767->ctrls);

	return ret;
}

static void dw9767_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct dw9767 *dw9767 = sd_to_dw9767(sd);
	struct device *dev = &client->dev;

	v4l2_async_unregister_subdev(&dw9767->sd);
	v4l2_ctrl_handler_free(&dw9767->ctrls);
	media_entity_cleanup(&dw9767->sd.entity);
	pm_runtime_disable(dev);
	if ((is_acpi_node(dev_fwnode(dev)) && acpi_dev_state_d0(dev)) ||
	    (is_of_node(dev_fwnode(dev)) && !IS_ENABLED(CONFIG_PM))) {
		dw9767_runtime_suspend(dev);
		pm_runtime_set_suspended(dev);
	}
}

static const struct of_device_id dw9767_of_table[] = {
	{ .compatible = "dongwoon,dw9767", .data = &dw9767_cfg },
	{ .compatible = "giantec,gt9772", .data = &gt9772_cfg },
	{}
};
MODULE_DEVICE_TABLE(of, dw9767_of_table);

static const struct dev_pm_ops dw9767_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				pm_runtime_force_resume)
	SET_RUNTIME_PM_OPS(dw9767_runtime_suspend, dw9767_runtime_resume, NULL)
};

static struct i2c_driver dw9767_i2c_driver = {
	.driver = {
		.name = DW9767_NAME,
		.pm = &dw9767_pm_ops,
		.of_match_table = dw9767_of_table,
	},
	.probe = dw9767_probe,
	.remove = dw9767_remove,
};
module_i2c_driver(dw9767_i2c_driver);

MODULE_AUTHOR("Dongchun Zhu");
MODULE_DESCRIPTION("DW9767/GT9772 VCM driver");
MODULE_LICENSE("GPL v2");
