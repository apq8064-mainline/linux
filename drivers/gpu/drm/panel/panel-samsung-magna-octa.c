// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung OCTA FHD panel driver - Galaxy S4.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/string.h>
#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#include "panel-samsung-magna-octa-dimming.h"

#define MAGNA_OCTA_ID3_EARLY_REVB	0x85

enum magna_octa_revision {
	MAGNA_OCTA_REV_UNKNOWN,
	MAGNA_OCTA_REV_EARLY_REVB,
	MAGNA_OCTA_REV_DEFAULT_REVF,
};

/* The brightness commands an LSI controller is sent. */
struct magna_octa_lsi_state {
	u8 aor[MAGNA_OCTA_DIMMING_CMD_MAX];
	u8 elvss[MAGNA_OCTA_DIMMING_CMD_MAX];
	u8 gamma[MAGNA_OCTA_GAMMA_LEN + 1];
};

struct magna_octa {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	u32 panel_id;
	struct backlight_device *backlight;
	u16 brightness;
	/* In mcd/m2, for a panel driven with smart dimming. */
	u32 luminance;
	u8 mtp[MAGNA_OCTA_MTP_LEN];
	struct magna_octa_dimming dimming;
	/* The controller the board reports, and the one it is driven as. */
	enum magna_octa_controller board_controller;
	enum magna_octa_controller controller;
	/* What an LSI controller holds, if lsi_configured is set. */
	struct magna_octa_lsi_state lsi_state;
	bool lsi_configured;
	bool prepared;
	bool dimming_ready;
	bool sleeping;
	bool panel_id_valid;
	enum magna_octa_revision revision;
};

static inline struct magna_octa *to_magna_octa(struct drm_panel *panel)
{
	return container_of(panel, struct magna_octa, panel);
}

static enum magna_octa_revision magna_octa_classify_revision(u32 panel_id)
{
	u8 id3 = panel_id & 0xff;

	if (id3 == MAGNA_OCTA_ID3_EARLY_REVB)
		return MAGNA_OCTA_REV_EARLY_REVB;

	return MAGNA_OCTA_REV_DEFAULT_REVF;
}

static const char *magna_octa_revision_name(enum magna_octa_revision revision)
{
	switch (revision) {
	case MAGNA_OCTA_REV_EARLY_REVB:
		return "early-revb";
	case MAGNA_OCTA_REV_DEFAULT_REVF:
		return "default-revf";
	case MAGNA_OCTA_REV_UNKNOWN:
	default:
		return "unknown";
	}
}

static const u8 magna_test_key_on1[] = {
	0xF0, 0x5A, 0x5A,
};

static const u8 magna_test_key_on2[] = {
	0xF1, 0x5A, 0x5A,
};

static const u8 magna_test_key_on3[] = {
	0xFC, 0x5A, 0x5A,
};

static const u8 magna_test_key_off1[] = {
	0xF0, 0xA5, 0xA5,
};

static const u8 magna_test_key_off2[] = {
	0xF1, 0xA5, 0xA5,
};

static const u8 magna_ready_on_revf_first[] = {
	0xD2, 0xDD, 0x21, 0x24, 0xFF, 0x11,
	0x0B, 0x73, 0x00, 0x00, 0x26, 0x20,
};

static const u8 magna_manual_bootsing[] = {
	0xF3, 0x00, 0x01,
};

static const u8 magna_soft_reset[] = { 0x01 };

static const u8 magna_gamma_update[] = {
	0xF7, 0x01,
};

static const u8 lsi_gamma_update[] = {
	0xF7, 0x03, 0x00,
};

/* Automatic current limiting: configured, and then left off. */
static const u8 lsi_acl_setup[] = {
	0xB5, 0x03, 0x99, 0x35,
};

static const u8 lsi_acl_off[] = {
	0x55, 0x00,
};

static int magna_octa_read_panel_id(struct magna_octa *ctx, u8 *id1, u8 *id2,
				    u8 *id3)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	int ret;

	ret = mipi_dsi_dcs_read(dsi, 0xda, id1, 1);
	if (ret < 0)
		return dev_err_probe(&dsi->dev, ret, "failed to read panel ID1\n");

	ret = mipi_dsi_dcs_read(dsi, 0xdb, id2, 1);
	if (ret < 0)
		return dev_err_probe(&dsi->dev, ret, "failed to read panel ID2\n");

	ret = mipi_dsi_dcs_read(dsi, 0xdc, id3, 1);
	if (ret < 0)
		return dev_err_probe(&dsi->dev, ret, "failed to read panel ID3\n");

	ctx->panel_id = (*id1 << 16) | (*id2 << 8) | *id3;
	ctx->revision = magna_octa_classify_revision(ctx->panel_id);

	dev_info(&dsi->dev, "panel ID %02x %02x %02x rev=%s\n",
		 *id1, *id2, *id3, magna_octa_revision_name(ctx->revision));

	return 0;
}

static int magna_octa_set_maximum_return_packet_size(struct magna_octa *ctx,
						     u16 size)
{
	int ret;

	ret = mipi_dsi_set_maximum_return_packet_size(ctx->dsi, size);
	if (ret < 0)
		dev_err(&ctx->dsi->dev,
			"failed to set max return packet size %u: %d\n",
			size, ret);

	return ret;
}

static int magna_octa_write_buffer(struct magna_octa *ctx, const void *data,
				   size_t len, const char *what)
{
	int ret;

	ret = mipi_dsi_dcs_write_buffer(ctx->dsi, data, len);
	if (ret < 0)
		return dev_err_probe(&ctx->dsi->dev, ret, "failed %s\n", what);

	return 0;
}

static int magna_octa_read_reg_chunked(struct magna_octa *ctx, u8 reg,
				       u8 read_from, void *buf, size_t len)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	u8 *data = buf;
	u8 read_pos_buf[] = { 0xB0, 0x00 };
	size_t offset = 0;
	int ret;

	ret = magna_octa_set_maximum_return_packet_size(ctx, 6);
	if (ret < 0)
		return ret;

	while (offset < len) {
		size_t chunk_len = min_t(size_t, len - offset, 6);

		read_pos_buf[1] = read_from + offset;
		ret = mipi_dsi_dcs_write_buffer(dsi, read_pos_buf,
						sizeof(read_pos_buf));
		if (ret < 0)
			return dev_err_probe(&dsi->dev, ret,
					     "failed to set read position\n");

		ret = mipi_dsi_dcs_read(dsi, reg, &data[offset], chunk_len);
		if (ret < 0)
			return dev_err_probe(&dsi->dev, ret,
					     "failed register read\n");
		if (ret != chunk_len)
			return dev_err_probe(&dsi->dev, -EIO,
					     "short register read\n");

		offset += chunk_len;
	}

	return 0;
}

static int magna_octa_read_magna_mtp(struct magna_octa *ctx)
{
	int ret;

	ret = magna_octa_write_buffer(ctx, magna_test_key_on1,
				      sizeof(magna_test_key_on1),
				      "mtp key on1");
	if (ret < 0)
		return ret;

	ret = magna_octa_write_buffer(ctx, magna_test_key_on3,
				      sizeof(magna_test_key_on3),
				      "mtp key on3");
	if (ret < 0)
		return ret;

	ret = magna_octa_read_reg_chunked(ctx, 0xC8, 0, ctx->mtp,
					  sizeof(ctx->mtp));
	if (ret < 0)
		return ret;

	return 0;
}

static int magna_octa_load_dimming(struct magna_octa *ctx,
				   enum magna_octa_controller controller)
{
	int ret;

	ret = magna_octa_dimming_init(&ctx->dimming, controller,
				      ctx->panel_id & 0xff, ctx->mtp);
	if (ret < 0)
		return ret;

	ctx->controller = controller;

	return 0;
}

static int magna_octa_prepare_revf_dimming(struct magna_octa *ctx)
{
	int ret;

	if (ctx->revision != MAGNA_OCTA_REV_DEFAULT_REVF)
		return 0;

	if (ctx->dimming_ready)
		return 0;

	ret = magna_octa_read_magna_mtp(ctx);
	if (ret < 0)
		return ret;

	ret = magna_octa_load_dimming(ctx, ctx->board_controller);
	if (ret == -EOPNOTSUPP) {
		dev_warn(&ctx->dsi->dev,
			 "unsupported LSI revision, driving it as Magna\n");
		ret = magna_octa_load_dimming(ctx, MAGNA_OCTA_CONTROLLER_MAGNA);
	}
	if (ret < 0)
		return dev_err_probe(&ctx->dsi->dev, ret,
				     "failed to set up dimming\n");

	dev_info(&ctx->dsi->dev, "brightness controller: %s\n",
		 ctx->controller == MAGNA_OCTA_CONTROLLER_LSI ? "LSI" :
								"Magna");
	ctx->dimming_ready = true;

	return 0;
}

/*
 * Each command takes two frames to send in video mode, so only send what
 * changes. As with Samsung's driver, the F0 command level stays unlocked and
 * automatic current limiting is only set up once.
 */
static int magna_octa_write_lsi_brightness(struct magna_octa *ctx)
{
	struct magna_octa_lsi_state next = { .gamma = { 0xCA } };
	bool configured = ctx->lsi_configured;
	size_t aor_len, elvss_len;
	int ret;

	aor_len = magna_octa_dimming_aor_cmd(&ctx->dimming, ctx->luminance,
					     next.aor);
	elvss_len = magna_octa_dimming_elvss_cmd(&ctx->dimming, ctx->luminance,
						 next.elvss);
	magna_octa_dimming_gamma(&ctx->dimming, ctx->luminance, &next.gamma[1]);

	if (configured && !memcmp(&next, &ctx->lsi_state, sizeof(next)))
		return 0;

	/* Until every write succeeds, the controller's state is unknown. */
	ctx->lsi_configured = false;

	if (!configured) {
		ret = magna_octa_write_buffer(ctx, magna_test_key_on1,
					      sizeof(magna_test_key_on1),
					      "brightness key on1");
		if (ret < 0)
			return ret;
	}

	if (!configured ||
	    memcmp(next.aor, ctx->lsi_state.aor, sizeof(next.aor))) {
		ret = magna_octa_write_buffer(ctx, next.aor, aor_len,
					      "AOR value");
		if (ret < 0)
			return ret;
	}

	if (!configured ||
	    memcmp(next.elvss, ctx->lsi_state.elvss, sizeof(next.elvss))) {
		ret = magna_octa_write_buffer(ctx, next.elvss, elvss_len,
					      "ELVSS value");
		if (ret < 0)
			return ret;
	}

	if (!configured) {
		ret = magna_octa_write_buffer(ctx, lsi_acl_setup,
					      sizeof(lsi_acl_setup),
					      "ACL setup");
		if (ret < 0)
			return ret;

		ret = magna_octa_write_buffer(ctx, lsi_acl_off,
					      sizeof(lsi_acl_off), "ACL off");
		if (ret < 0)
			return ret;
	}

	/* The update command also applies a new AOR or ELVSS value. */
	ret = magna_octa_write_buffer(ctx, next.gamma, sizeof(next.gamma),
				      "generated gamma");
	if (ret < 0)
		return ret;

	ret = magna_octa_write_buffer(ctx, lsi_gamma_update,
				      sizeof(lsi_gamma_update),
				      "gamma update");
	if (ret < 0)
		return ret;

	ctx->lsi_state = next;
	ctx->lsi_configured = true;

	return 0;
}

static int magna_octa_write_revf_brightness(struct magna_octa *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	u8 aor[MAGNA_OCTA_DIMMING_CMD_MAX];
	u8 elvss[MAGNA_OCTA_DIMMING_CMD_MAX];
	u8 gamma[MAGNA_OCTA_GAMMA_LEN + 1] = { 0xCA };
	u8 ctrl = magna_octa_dimming_ctrl(ctx->luminance);
	size_t aor_len, elvss_len;
	int ret;

	aor_len = magna_octa_dimming_aor_cmd(&ctx->dimming, ctx->luminance, aor);
	elvss_len = magna_octa_dimming_elvss_cmd(&ctx->dimming, ctx->luminance,
						 elvss);
	magna_octa_dimming_gamma(&ctx->dimming, ctx->luminance, &gamma[1]);

	ret = magna_octa_write_buffer(ctx, magna_test_key_on1,
				      sizeof(magna_test_key_on1),
				      "brightness key on1");
	if (ret < 0)
		return ret;

	ret = magna_octa_write_buffer(ctx, magna_test_key_on2,
				      sizeof(magna_test_key_on2),
				      "brightness key on2");
	if (ret < 0)
		return ret;

	ret = mipi_dsi_dcs_write(dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY, &ctrl, 1);
	if (ret < 0)
		return ret;

	ret = magna_octa_write_buffer(ctx, aor, aor_len, "AOR value");
	if (ret < 0)
		return ret;

	ret = magna_octa_write_buffer(ctx, elvss, elvss_len, "ELVSS value");
	if (ret < 0)
		return ret;

	ret = magna_octa_write_buffer(ctx, gamma, sizeof(gamma),
				      "generated gamma");
	if (ret < 0)
		return ret;

	ret = magna_octa_write_buffer(ctx, magna_gamma_update,
				      sizeof(magna_gamma_update),
				      "gamma update");
	if (ret < 0)
		return ret;

	ret = magna_octa_write_buffer(ctx, magna_test_key_off1,
				      sizeof(magna_test_key_off1),
				      "brightness key off1");
	if (ret < 0)
		return ret;

	ret = magna_octa_write_buffer(ctx, magna_test_key_off2,
				      sizeof(magna_test_key_off2),
				      "brightness key off2");
	if (ret < 0)
		return ret;

	return 0;
}

static int magna_octa_push_brightness(struct magna_octa *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	int ret;

	if (!ctx->prepared)
		return 0;

	if (ctx->revision == MAGNA_OCTA_REV_DEFAULT_REVF) {
		if (ctx->controller == MAGNA_OCTA_CONTROLLER_LSI)
			return magna_octa_write_lsi_brightness(ctx);

		return magna_octa_write_revf_brightness(ctx);
	}

	ret = mipi_dsi_dcs_write(dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				 (u8[]){ 0x20 }, 1);
	if (ret < 0)
		return dev_err_probe(&dsi->dev, ret,
				     "failed to enable brightness control\n");

	ret = mipi_dsi_dcs_set_display_brightness(dsi,
		magna_octa_dimming_dcs_brightness(ctx->brightness));
	if (ret < 0)
		return dev_err_probe(&dsi->dev, ret,
				     "failed to set display brightness\n");

	return 0;
}

static int magna_octa_bl_update_status(struct backlight_device *bl)
{
	struct magna_octa *ctx = bl_get_data(bl);

	ctx->brightness = backlight_get_brightness(bl);
	ctx->luminance = magna_octa_dimming_luminance(ctx->brightness);

	return magna_octa_push_brightness(ctx);
}

static int magna_octa_bl_get_brightness(struct backlight_device *bl)
{
	struct magna_octa *ctx = bl_get_data(bl);

	return ctx->brightness;
}

static const struct backlight_ops magna_octa_bl_ops = {
	.update_status = magna_octa_bl_update_status,
	.get_brightness = magna_octa_bl_get_brightness,
};

static const struct drm_display_mode magna_octa_mode = {
	.clock = 149000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 145,
	.hsync_end = 1080 + 145 + 10,
	.htotal = 1080 + 145 + 10 + 50,
	.vdisplay = 1920,
	.vsync_start = 1920 + 14,
	.vsync_end = 1920 + 14 + 2,
	.vtotal = 1920 + 14 + 2,
	.width_mm = 62,
	.height_mm = 111,
};

static void magna_octa_reset(struct magna_octa *ctx)
{
	if (!ctx->reset_gpio)
		return;

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(7000, 8000);
}

static int magna_octa_prepare(struct drm_panel *panel)
{
	struct magna_octa *ctx = to_magna_octa(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;
	u8 id1, id2, id3;
	int ret;

	if (ctx->prepared)
		return 0;

	magna_octa_reset(ctx);
	msleep(20);

	if (!ctx->panel_id_valid) {
		ret = magna_octa_read_panel_id(ctx, &id1, &id2, &id3);
		if (ret < 0)
			return ret;

		ctx->panel_id_valid = true;
	}

	ret = magna_octa_prepare_revf_dimming(ctx);
	if (ret < 0)
		return ret;

	ret = mipi_dsi_dcs_exit_sleep_mode(dsi);
	if (ret < 0)
		return dev_err_probe(&dsi->dev, ret, "failed to exit sleep mode\n");

	ctx->sleeping = false;
	ctx->prepared = true;
	msleep(120);
	ctx->lsi_configured = false;

	return 0;
}

static int magna_octa_enable(struct drm_panel *panel)
{
	struct magna_octa *ctx = to_magna_octa(panel);
	int ret;

	if (ctx->sleeping) {
		ret = mipi_dsi_dcs_exit_sleep_mode(ctx->dsi);
		if (ret < 0)
			return dev_err_probe(&ctx->dsi->dev, ret,
					     "failed to exit sleep mode\n");

		ctx->sleeping = false;
		msleep(120);
		ctx->lsi_configured = false;
	}

	ret = mipi_dsi_dcs_set_display_on(ctx->dsi);
	if (ret < 0)
		return dev_err_probe(&ctx->dsi->dev, ret, "failed to set display on\n");


	return 0;
}

static int magna_octa_disable(struct drm_panel *panel)
{
	struct magna_octa *ctx = to_magna_octa(panel);
	int ret;

	ret = mipi_dsi_dcs_set_display_off(ctx->dsi);
	if (ret < 0)
		dev_err(&ctx->dsi->dev, "failed to set display off: %d\n", ret);

	msleep(40);

	ret = mipi_dsi_dcs_enter_sleep_mode(ctx->dsi);
	if (ret < 0)
		dev_err(&ctx->dsi->dev, "failed to enter sleep mode: %d\n", ret);
	else
		ctx->sleeping = true;

	msleep(120);

	return 0;
}

static int magna_octa_unprepare(struct drm_panel *panel)
{
	struct magna_octa *ctx = to_magna_octa(panel);

	if (!ctx->prepared)
		return 0;

	ctx->sleeping = false;
	ctx->prepared = false;
	if (ctx->reset_gpio)
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);

	return 0;
}

static int magna_octa_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &magna_octa_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;

	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;

	drm_mode_probed_add(connector, mode);

	return 1;
}

static const struct drm_panel_funcs magna_octa_panel_funcs = {
	.prepare = magna_octa_prepare,
	.enable = magna_octa_enable,
	.disable = magna_octa_disable,
	.unprepare = magna_octa_unprepare,
	.get_modes = magna_octa_get_modes,
};

static int magna_octa_detect_controller(struct magna_octa *ctx,
					struct device *dev)
{
	struct gpio_desc *id_gpio;
	int value;

	id_gpio = devm_gpiod_get_optional(dev, "samsung,controller-id",
					  GPIOD_IN);
	if (IS_ERR(id_gpio))
		return dev_err_probe(dev, PTR_ERR(id_gpio),
				     "failed to get the controller ID GPIO\n");

	/* Without the pin, assume Magna. */
	ctx->board_controller = MAGNA_OCTA_CONTROLLER_MAGNA;
	if (!id_gpio)
		return 0;

	value = gpiod_get_value_cansleep(id_gpio);
	if (value < 0)
		return dev_err_probe(dev, value,
				     "failed to read the controller ID GPIO\n");

	if (value)
		ctx->board_controller = MAGNA_OCTA_CONTROLLER_LSI;

	return 0;
}

static int magna_octa_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct magna_octa *ctx;
	struct backlight_properties bl_props = {
		.type = BACKLIGHT_RAW,
		.brightness = MAGNA_OCTA_BRIGHTNESS_MAX,
		.max_brightness = MAGNA_OCTA_BRIGHTNESS_MAX,
		/* The driver's own curve is made to be used as it is. */
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct magna_octa, panel,
				   &magna_octa_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->brightness = MAGNA_OCTA_BRIGHTNESS_MAX;
	ctx->luminance = magna_octa_dimming_luminance(ctx->brightness);
	ctx->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get optional reset GPIO\n");

	ret = magna_octa_detect_controller(ctx, dev);
	if (ret < 0)
		return ret;

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO |
			  MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_VIDEO_NO_HFP;
	dsi->hs_rate = 898000000;

	ctx->panel.prepare_prev_first = true;

	ctx->backlight = devm_backlight_device_register(dev, dev_name(dev), dev,
							ctx, &magna_octa_bl_ops,
							&bl_props);
	if (IS_ERR(ctx->backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->backlight),
				     "failed to register backlight\n");

	ctx->backlight->props.brightness = ctx->brightness;
	ctx->panel.backlight = ctx->backlight;

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		dev_err(dev, "Failed to attach to DSI host: %d\n", ret);
		drm_panel_remove(&ctx->panel);
		return ret;
	}

	return 0;
}

static void magna_octa_shutdown_panel(struct magna_octa *ctx)
{
	if (ctx->panel.enabled)
		drm_panel_disable(&ctx->panel);
	if (ctx->panel.prepared)
		drm_panel_unprepare(&ctx->panel);
}

static void magna_octa_remove(struct mipi_dsi_device *dsi)
{
	struct magna_octa *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	magna_octa_shutdown_panel(ctx);

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static void magna_octa_shutdown(struct mipi_dsi_device *dsi)
{
	struct magna_octa *ctx = mipi_dsi_get_drvdata(dsi);

	magna_octa_shutdown_panel(ctx);
}

static const struct of_device_id magna_octa_of_match[] = {
	{ .compatible = "samsung,magna-octa-fhd" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, magna_octa_of_match);

static struct mipi_dsi_driver magna_octa_driver = {
	.probe = magna_octa_probe,
	.remove = magna_octa_remove,
	.shutdown = magna_octa_shutdown,
	.driver = {
		.name = "panel-samsung-magna-octa",
		.of_match_table = magna_octa_of_match,
	},
};
module_mipi_dsi_driver(magna_octa_driver);

MODULE_AUTHOR("Alexandre MINETTE <contact@alex-min.fr>");
MODULE_DESCRIPTION("DRM driver for Samsung jflte OCTA FHD panel");
MODULE_LICENSE("GPL");
