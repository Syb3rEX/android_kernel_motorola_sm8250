// SPDX-License-Identifier: GPL-2.0-only
/*
 * Novatek NT36672C DriverIC panels driver
 *
 * Init sequence, timings and DSC parameters from the downstream
 * "mipi_mot_vid_tm_1080x2520_670" panel of the Motorola moto g 5G plus.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct nt36672c {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;
	bool handoff;
	struct delayed_work esd_work;
	unsigned int esd_failures;
};

/* As downstream: read the power mode in LP mode, expect booster/sleep out/normal/display on */
#define NT36672C_ESD_PERIOD_MS		5000
#define NT36672C_ESD_POWER_MODE		0x9c
#define NT36672C_ESD_MAX_FAILURES	2

/* In power-up order */
static const struct regulator_bulk_data nt36672c_supplies[] = {
	{ .supply = "vddio" }, /* 1.8 V */
	{ .supply = "vsp" },   /* +5.5 V LCD bias */
	{ .supply = "vsn" },   /* -5.5 V LCD bias */
};

static inline struct nt36672c *to_nt36672c(struct drm_panel *panel)
{
	return container_of(panel, struct nt36672c, panel);
}

static void nt36672c_reset(struct nt36672c *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

static int nt36672c_on(struct nt36672c *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	struct drm_dsc_picture_parameter_set pps;

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x25);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x18, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3b, 0x03, 0x20, 0x20, 0x04, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc2, 0x1b, 0xa0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5a, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xc0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9c, 0x11);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9d, 0x11);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xe0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x82);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	/* DSC on */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc0, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0xcc);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x24);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x01);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 101);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 41);

	/* As downstream: PPS after the on sequence; DSC is enabled by c0 03 */
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	mipi_dsi_picture_parameter_set_multi(&dsi_ctx, &pps);

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	return dsi_ctx.accum_err;
}

static int nt36672c_off(struct nt36672c *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 21);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 61);

	return dsi_ctx.accum_err;
}

static int nt36672c_prepare(struct drm_panel *panel)
{
	struct nt36672c *ctx = to_nt36672c(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	/* As downstream: 1 ms after vddio, 10 ms after the bias rails */
	ret = regulator_enable(ctx->supplies[0].consumer);
	if (ret < 0)
		return ret;
	usleep_range(1000, 2000);

	ret = regulator_enable(ctx->supplies[1].consumer);
	if (ret < 0)
		goto err_vddio;
	ret = regulator_enable(ctx->supplies[2].consumer);
	if (ret < 0)
		goto err_vsp;
	usleep_range(10000, 11000);

	/*
	 * The bootloader leaves the panel initialized and running: keep it
	 * that way the first time instead of resetting it, which also resets
	 * the touch controller of this TDDI chip.
	 */
	if (ctx->handoff) {
		struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

		ctx->handoff = false;
		dev_info(dev, "keeping the panel state from the bootloader\n");

		/*
		 * The bootloader leaves the panel brightness at its maximum (the
		 * downstream high brightness mode): use the normal level of the
		 * init sequence, so that a later re-init doesn't dim the screen.
		 */
		ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0xcc);
		ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
		return 0;
	}

	nt36672c_reset(ctx);

	ret = nt36672c_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_disable(ctx->supplies[2].consumer);
		goto err_vsp;
	}

	return 0;

err_vsp:
	regulator_disable(ctx->supplies[1].consumer);
err_vddio:
	regulator_disable(ctx->supplies[0].consumer);
	return ret;
}

static int nt36672c_unprepare(struct drm_panel *panel)
{
	struct nt36672c *ctx = to_nt36672c(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = nt36672c_off(ctx);
	if (ret < 0)
		dev_err(dev, "Failed to un-initialize panel: %d\n", ret);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);

	regulator_disable(ctx->supplies[2].consumer);
	regulator_disable(ctx->supplies[1].consumer);
	regulator_disable(ctx->supplies[0].consumer);

	return 0;
}

/*
 * The panel changes refresh rate with the vertical front porch, as the
 * downstream dfps_immediate_porch_mode_vfp: 1316 lines at 60 Hz, 27 at
 * 90 Hz. The clock is per mode so that each reports its exact rate (one
 * fixed clock gives 90.0115 Hz, which Android's 90 Hz limits leave out).
 */
#define NT36672C_MODE(fps, vfp) {					\
	.clock = (1080 + 172 + 8 + 152) * (2520 + (vfp) + 4 + 26) * (fps) / 1000, \
	.hdisplay = 1080,						\
	.hsync_start = 1080 + 172,					\
	.hsync_end = 1080 + 172 + 8,					\
	.htotal = 1080 + 172 + 8 + 152,					\
	.vdisplay = 2520,						\
	.vsync_start = 2520 + (vfp),					\
	.vsync_end = 2520 + (vfp) + 4,					\
	.vtotal = 2520 + (vfp) + 4 + 26,				\
	.width_mm = 67,							\
	.height_mm = 157,						\
}

static const struct drm_display_mode nt36672c_tianma_modes[] = {
	NT36672C_MODE(90, 27),	/* preferred */
	NT36672C_MODE(60, 1316),
};

static int nt36672c_get_modes(struct drm_panel *panel,
			      struct drm_connector *connector)
{
	struct drm_display_mode *mode;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(nt36672c_tianma_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &nt36672c_tianma_modes[i]);
		if (!mode)
			return -ENOMEM;

		drm_mode_set_name(mode);
		mode->type = DRM_MODE_TYPE_DRIVER;
		if (i == 0)
			mode->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = nt36672c_tianma_modes[0].width_mm;
	connector->display_info.height_mm = nt36672c_tianma_modes[0].height_mm;

	return ARRAY_SIZE(nt36672c_tianma_modes);
}

/*
 * Panel health check: an ESD event can leave the panel blank while the DSI
 * link keeps running. Poll the power mode like the downstream driver does,
 * and power-cycle the panel when it is wrong twice in a row. The cycle goes
 * through drm_panel_unprepare/prepare, so the touch controller (a panel
 * follower) is reinitialized with it.
 */
static void nt36672c_esd_work(struct work_struct *work)
{
	struct nt36672c *ctx = container_of(to_delayed_work(work),
					    struct nt36672c, esd_work);
	struct device *dev = &ctx->dsi->dev;
	u8 mode = 0;
	int ret;

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_get_power_mode(ctx->dsi, &mode);
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	if (!ret && mode == NT36672C_ESD_POWER_MODE) {
		ctx->esd_failures = 0;
	} else if (++ctx->esd_failures >= NT36672C_ESD_MAX_FAILURES) {
		dev_warn(dev, "panel not responding (ret %d, power mode 0x%02x): resetting it\n",
			 ret, mode);
		ctx->esd_failures = 0;
		drm_panel_unprepare(&ctx->panel);
		drm_panel_prepare(&ctx->panel);
	}

	schedule_delayed_work(&ctx->esd_work, msecs_to_jiffies(NT36672C_ESD_PERIOD_MS));
}

static int nt36672c_enable(struct drm_panel *panel)
{
	struct nt36672c *ctx = to_nt36672c(panel);

	ctx->esd_failures = 0;
	schedule_delayed_work(&ctx->esd_work, msecs_to_jiffies(NT36672C_ESD_PERIOD_MS));

	return 0;
}

static int nt36672c_disable(struct drm_panel *panel)
{
	struct nt36672c *ctx = to_nt36672c(panel);

	cancel_delayed_work_sync(&ctx->esd_work);

	return 0;
}

static const struct drm_panel_funcs nt36672c_panel_funcs = {
	.prepare = nt36672c_prepare,
	.unprepare = nt36672c_unprepare,
	.enable = nt36672c_enable,
	.disable = nt36672c_disable,
	.get_modes = nt36672c_get_modes,
};

static int nt36672c_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct nt36672c *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct nt36672c, panel,
				   &nt36672c_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(nt36672c_supplies),
					    nt36672c_supplies, &ctx->supplies);
	if (ret < 0)
		return ret;

	/* The bootloader leaves the panel running: don't reset it at probe */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	/* Reset deasserted at probe: the bootloader has the panel running */
	ctx->handoff = gpiod_get_value_cansleep(ctx->reset_gpio) == 0;

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);
	INIT_DELAYED_WORK(&ctx->esd_work, nt36672c_esd_work);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;

	/* DSC 1.1, 8 bpc, 8 bpp, two 540x20 slices per line */
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.slice_height = 20;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_count = 1080 / ctx->dsc.slice_width;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;
	dsi->dsc = &ctx->dsc;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get backlight\n");

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to add panel\n");

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");

	return 0;
}

static const struct of_device_id nt36672c_of_match[] = {
	{ .compatible = "motorola,nairo-tianma-nt36672c" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, nt36672c_of_match);

static struct mipi_dsi_driver nt36672c_driver = {
	.probe = nt36672c_probe,
	.driver = {
		.name = "panel-novatek-nt36672c",
		.of_match_table = nt36672c_of_match,
	},
};
module_mipi_dsi_driver(nt36672c_driver);

MODULE_DESCRIPTION("DRM driver for Novatek NT36672C based MIPI DSI panels");
MODULE_LICENSE("GPL");
