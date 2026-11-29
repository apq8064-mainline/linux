/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Brightness calculation for the Samsung OCTA FHD panel of the Galaxy S4.
 *
 * This code touches no hardware, so that it can also be built and tested in
 * userspace.
 */

#ifndef _PANEL_SAMSUNG_MAGNA_OCTA_DIMMING_H_
#define _PANEL_SAMSUNG_MAGNA_OCTA_DIMMING_H_

#include <linux/types.h>

/* Factory calibration (MTP) of one panel, as read from register 0xC8. */
#define MAGNA_OCTA_MTP_LEN		33
/* Parameters of the gamma register 0xCA. */
#define MAGNA_OCTA_GAMMA_LEN		33

/* The highest backlight brightness. */
#define MAGNA_OCTA_BRIGHTNESS_MAX	1023

/* The longest AOR or ELVSS command, including its register byte. */
#define MAGNA_OCTA_DIMMING_CMD_MAX	17

/* Red, green and blue. */
#define MAGNA_OCTA_CHANNELS		3
/* Gray levels the gamma registers describe: V0, V3, V11, ... V255. */
#define MAGNA_OCTA_GAMMA_POINTS		10

/* The panels come with a display controller from one of two makers. */
enum magna_octa_controller {
	MAGNA_OCTA_CONTROLLER_MAGNA,
	MAGNA_OCTA_CONTROLLER_LSI,
};

struct magna_octa_dimming_variant;

struct magna_octa_dimming {
	const struct magna_octa_dimming_variant *variant;
	/* MTP offsets, from V255 down to V3. */
	s16 offset[MAGNA_OCTA_GAMMA_POINTS - 1][MAGNA_OCTA_CHANNELS];
	/* Reference voltage of each channel. */
	u32 vt[MAGNA_OCTA_CHANNELS];
	/* Voltage at each gamma point, from V0 up to V255. */
	u32 voltage[MAGNA_OCTA_GAMMA_POINTS][MAGNA_OCTA_CHANNELS];
	/* Luminance of each gray level, on a gamma 2.2 curve up to 300 cd. */
	u32 curve[256];
};

/*
 * Returns -EOPNOTSUPP for an LSI revision that is not implemented. Every
 * revision of a Magna controller is.
 */
int magna_octa_dimming_init(struct magna_octa_dimming *dim,
			    enum magna_octa_controller controller, u8 id3,
			    const u8 mtp[MAGNA_OCTA_MTP_LEN]);

/*
 * The luminance, in mcd/m2, for a backlight brightness: 10 to 300 cd/m2, in
 * steps which all look alike.
 */
u32 magna_octa_dimming_luminance(unsigned int brightness);

/* For a panel which takes the standard DCS brightness command instead. */
u8 magna_octa_dimming_dcs_brightness(unsigned int brightness);

/* The control display register of a Magna controller. */
u8 magna_octa_dimming_ctrl(u32 luminance);

/* The calibrated luminances, in cd/m2. */
unsigned int magna_octa_dimming_level_count(void);
unsigned int magna_octa_dimming_level_candela(unsigned int level);

/* @luminance is in mcd/m2, here and below. */
void magna_octa_dimming_gamma(const struct magna_octa_dimming *dim,
			      u32 luminance, u8 gamma[MAGNA_OCTA_GAMMA_LEN]);

/* These write a whole command to @cmd and return its length. */
size_t magna_octa_dimming_aor_cmd(const struct magna_octa_dimming *dim,
				  u32 luminance,
				  u8 cmd[MAGNA_OCTA_DIMMING_CMD_MAX]);
size_t magna_octa_dimming_elvss_cmd(const struct magna_octa_dimming *dim,
				    u32 luminance,
				    u8 cmd[MAGNA_OCTA_DIMMING_CMD_MAX]);

#endif
