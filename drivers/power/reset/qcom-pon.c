// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2017-18 Linaro Limited

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/reboot-mode.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spmi.h>
#include <linux/workqueue.h>

#define PON_DVDD_RB_SPARE		0x8d
#define PON_SOFT_RB_SPARE		0x8f

#define GEN1_REASON_SHIFT		2
#define GEN2_REASON_SHIFT		1

#define NO_REASON_SHIFT			0

struct qcom_pon {
	struct device *dev;
	struct regmap *regmap;
	struct reboot_mode_driver reboot_mode;
	long reason_shift;
	u32 bootloader_magic;
	u32 bootloader_flag;
};

static int qcom_pon_reboot_mode_write(struct reboot_mode_driver *reboot,
				    unsigned int magic)
{
	struct qcom_pon *pon = container_of
			(reboot, struct qcom_pon, reboot_mode);
	int ret;

	ret = regmap_update_bits(pon->regmap,
				 PON_SOFT_RB_SPARE,
				 GENMASK(7, pon->reason_shift),
				 magic << pon->reason_shift);
	if (ret < 0)
		dev_err(pon->dev, "update reboot mode bits failed\n");

	/*
	 * Some bootloaders (Motorola) only enter fastboot when an extra flag is
	 * set in DVDD_RB_SPARE as well; keep it in step with the mode.
	 */
	if (!ret && pon->bootloader_flag)
		ret = regmap_update_bits(pon->regmap,
					 PON_DVDD_RB_SPARE,
					 pon->bootloader_flag,
					 magic == pon->bootloader_magic ?
					 pon->bootloader_flag : 0);

	return ret;
}

/*
 * Power + volume up + volume down: warm reboot to recovery, so the pstore
 * records of a hung boot survive and can be read there. pm8941-pwrkey sets
 * the PS_HOLD reset type to warm reset when reboot_mode is REBOOT_WARM.
 */
static bool combo_power, combo_vol_down, combo_vol_up;

static void combo_work_func(struct work_struct *work)
{
	reboot_mode = REBOOT_WARM;
	kernel_restart("recovery");
}

static DECLARE_WORK(combo_work, combo_work_func);

static void combo_event(struct input_handle *handle, unsigned int type,
			unsigned int code, int value)
{
	if (type != EV_KEY)
		return;

	switch (code) {
	case KEY_POWER:
		combo_power = value;
		break;
	case KEY_VOLUMEDOWN:
		combo_vol_down = value;
		break;
	case KEY_VOLUMEUP:
		combo_vol_up = value;
		break;
	default:
		return;
	}

	if (combo_power && combo_vol_down && combo_vol_up)
		schedule_work(&combo_work);
}

static int combo_connect(struct input_handler *handler, struct input_dev *dev,
			 const struct input_device_id *id)
{
	struct input_handle *handle;
	int error;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = handler->name;

	error = input_register_handle(handle);
	if (error)
		goto err_free;

	error = input_open_device(handle);
	if (error)
		goto err_unregister;

	return 0;

err_unregister:
	input_unregister_handle(handle);
err_free:
	kfree(handle);
	return error;
}

static void combo_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id combo_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT,
		.evbit = { BIT_MASK(EV_KEY) },
	},
	{ },
};

static struct input_handler combo_handler = {
	.event = combo_event,
	.connect = combo_connect,
	.disconnect = combo_disconnect,
	.name = "qcom-pon-combo",
	.id_table = combo_ids,
};

static bool combo_registered;

static void combo_unregister(void *data)
{
	input_unregister_handler(&combo_handler);
	cancel_work_sync(&combo_work);
	combo_registered = false;
}

static int qcom_pon_probe(struct platform_device *pdev)
{
	struct regmap_config qcom_pon_regmap_config = {
		.reg_bits = 16,
		.val_bits = 8,
		.max_register = 0xff,
		.fast_io = true,
	};
	struct device *dev = &pdev->dev;
	struct spmi_subdevice *sub_sdev;
	struct spmi_device *sparent;
	struct qcom_pon *pon;
	long reason_shift;
	int error;

	pon = devm_kzalloc(&pdev->dev, sizeof(*pon), GFP_KERNEL);
	if (!pon)
		return -ENOMEM;

	pon->dev = &pdev->dev;

	sparent = spmi_get_parent_spmi_device(dev);
	if (!sparent)
		return -ENODEV;

	sub_sdev = devm_spmi_subdevice_alloc_and_add(dev, sparent);
	if (IS_ERR(sub_sdev))
		return PTR_ERR(sub_sdev);

	error = device_property_read_u32(dev, "reg", &qcom_pon_regmap_config.reg_base);
	if (error)
		return error;

	pon->regmap = devm_regmap_init_spmi_ext(&sub_sdev->sdev, &qcom_pon_regmap_config);
	if (IS_ERR(pon->regmap))
		return PTR_ERR(pon->regmap);

	reason_shift = (long)of_device_get_match_data(&pdev->dev);

	if (reason_shift != NO_REASON_SHIFT) {
		of_property_read_u32(pdev->dev.of_node, "mode-bootloader",
				     &pon->bootloader_magic);
		of_property_read_u32(pdev->dev.of_node,
				     "motorola,bootloader-spare-flag",
				     &pon->bootloader_flag);
		pon->bootloader_flag &= 0xff;
		pon->reboot_mode.dev = &pdev->dev;
		pon->reason_shift = reason_shift;
		pon->reboot_mode.write = qcom_pon_reboot_mode_write;
		error = devm_reboot_mode_register(&pdev->dev, &pon->reboot_mode);
		if (error) {
			dev_err(&pdev->dev, "can't register reboot mode\n");
			return error;
		}

		/* one handler, even with several PON devices */
		if (!combo_registered && !input_register_handler(&combo_handler)) {
			combo_registered = true;
			devm_add_action_or_reset(&pdev->dev, combo_unregister,
						 NULL);
		}
	}

	platform_set_drvdata(pdev, pon);

	return devm_of_platform_populate(&pdev->dev);
}

static const struct of_device_id qcom_pon_id_table[] = {
	{ .compatible = "qcom,pm8916-pon", .data = (void *)GEN1_REASON_SHIFT },
	{ .compatible = "qcom,pm8941-pon", .data = (void *)NO_REASON_SHIFT },
	{ .compatible = "qcom,pms405-pon", .data = (void *)GEN1_REASON_SHIFT },
	{ .compatible = "qcom,pm8998-pon", .data = (void *)GEN2_REASON_SHIFT },
	{ .compatible = "qcom,pmk8350-pon", .data = (void *)GEN2_REASON_SHIFT },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_pon_id_table);

static struct platform_driver qcom_pon_driver = {
	.probe = qcom_pon_probe,
	.driver = {
		.name = "qcom-pon",
		.of_match_table = qcom_pon_id_table,
	},
};
module_platform_driver(qcom_pon_driver);

MODULE_DESCRIPTION("Qualcomm Power On driver");
MODULE_LICENSE("GPL v2");
MODULE_IMPORT_NS("SPMI");
