// SPDX-License-Identifier: GPL-2.0-only
/*
 * Brightness calculation for the Samsung OCTA FHD panel of the Galaxy S4,
 * based on Samsung's "smart dimming".
 *
 * Each brightness level is a luminance in cd/m2, set with three things: the
 * gamma registers, the share of each frame during which the pixels are off
 * (AOR), and a supply voltage (ELVSS).
 *
 * The gamma registers set the voltage of ten gray levels, the gamma points.
 * Each panel has factory-measured offsets (MTP) for them. From the offsets
 * we derive the voltage of every point at the panel's nominal settings, and
 * interpolate between points. For a given luminance we then find, for each
 * point, the gray level at which a nominal 300 cd/m2 gamma 2.2 panel emits
 * the wanted light, and encode the voltage of that gray level back into
 * register values. Samsung's hand-tuned corrections are applied on top.
 *
 * That is calibrated for 54 luminances. Between two of them we interpolate
 * the register values. Where the way AOR is used changes between the two,
 * both ends have to use it the same way: the upper level's, with its gamma
 * curve scaled down to stand in for the lower one.
 *
 * Where the gamma curve does the dimming, one step of the V255 registers
 * changes the light by about 1.5 %, which is a lot more than one step of the
 * backlight. There they are rounded up, and AOR, which is much finer, takes
 * away the light that is too much.
 */

#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/string.h>

#include "panel-samsung-magna-octa-dimming.h"
#include "panel-samsung-magna-octa-dimming-data.h"

#define MIN_CANDELA		10
#define MAX_CANDELA		300
/* Reference voltage, 6.3 V in 10.22 fixed point. */
#define VREF			26424115
#define FRACTION_BITS		22

#define CORRECTION_LEN		24

enum gamma_point {
	POINT_V0,
	POINT_V3,
	POINT_V11,
	POINT_V23,
	POINT_V35,
	POINT_V51,
	POINT_V87,
	POINT_V151,
	POINT_V203,
	POINT_V255,
};

static const u8 point_gray[MAGNA_OCTA_GAMMA_POINTS] = {
	0, 3, 11, 23, 35, 51, 87, 151, 203, 255,
};

/* How the gamma registers for one luminance are derived. */
struct gamma_target {
	/* Scales the curve; AOR dims the result further. */
	unsigned int scale;
	/* Gamma exponent, in hundredths. */
	unsigned int exponent;
	/* Added to the gray level found for each point, from V255 down. */
	const s8 *gray_shift;
	/* Added to the gray level found for V3. */
	int v3_shift;
	/* Added to the registers of V255 down to V11, or NULL. */
	const s8 *correction;
};

struct magna_octa_dimming_variant {
	/* Fixed values replacing the MTP reference voltage selection. */
	const u8 *vt_override;
	/*
	 * Samsung derives the voltage of V3 from VREF, unlike the other
	 * points. The Magna variants use VT instead, as the driver always
	 * has: VREF is untried on such a panel.
	 */
	bool v3_from_vref;
	void (*target)(unsigned int candela, struct gamma_target *target);
	size_t (*aor_cmd)(unsigned int candela, u16 off_time, u16 extra,
			  u8 *cmd);
	size_t (*elvss_cmd)(unsigned int candela, u8 *cmd);
};

/* The built-in luminance levels, in cd/m2. */
static const u16 level_candela[] = {
	MIN_CANDELA, 11, 12, 13, 14, 15, 16, 17, 19, 20,
	21, 22, 24, 25, 27, 29, 30, 32, 34, 37,
	39, 41, 44, 47, 50, 53, 56, 60, 64, 68,
	72, 77, 82, 87, 93, 98, 105, 111, 119, 126,
	134, 143, 152, 162, 172, 183, 195, 207, 220, 234,
	249, 265, 282, MAX_CANDELA,
};

unsigned int magna_octa_dimming_level_count(void)
{
	return ARRAY_SIZE(level_candela);
}

unsigned int magna_octa_dimming_level_candela(unsigned int level)
{
	return level_candela[level];
}

/* The first level at least as bright as @candela, or the last one. */
static unsigned int candela_to_level(unsigned int candela)
{
	unsigned int level;

	for (level = 0; level < ARRAY_SIZE(level_candela) - 1; level++)
		if (candela <= level_candela[level])
			break;

	return level;
}

/*
 * Samsung's gamma tables are power curves. These two functions compute them
 * in fixed point, closely enough to pick the same gray levels.
 */

/* log2(x) with 30 fraction bits, for x >= 1. */
static u64 log2_q30(u32 x)
{
	unsigned int exponent = fls(x) - 1;
	/* The mantissa, in [1, 2) with 31 fraction bits. */
	u64 mantissa = (u64)x << (31 - exponent);
	u64 result = (u64)exponent << 30;
	int bit;

	for (bit = 29; bit >= 0; bit--) {
		mantissa = (mantissa * mantissa) >> 31;
		if (mantissa >> 32) {
			mantissa >>= 1;
			result |= 1U << bit;
		}
	}

	return result;
}

/* top * 2 ^ -power, rounded, for a power with 30 fraction bits. */
static u32 scale_down(u32 top, u64 power)
{
	/* 2 ^ -(1 / 2), then the square root of each previous value. */
	u64 root = int_sqrt64(1ULL << 61);
	/* 1.0 with 31 fraction bits. */
	u64 factor = 1ULL << 31;
	unsigned int shift;
	int bit;

	for (bit = 29; bit >= 0; bit--) {
		if (power & (1U << bit))
			factor = (factor * root) >> 31;
		root = int_sqrt64(root << 31);
	}

	shift = 31 + (power >> 30);

	return (top * factor + (1ULL << (shift - 1))) >> shift;
}

/* top * (gray / 255) ^ (exponent / 100), rounded. */
static u32 power_curve(unsigned int gray, unsigned int exponent, u32 top)
{
	if (!gray)
		return 0;

	return scale_down(top, div_u64((log2_q30(255) - log2_q30(gray)) *
				       exponent, 100));
}

/*
 * The value for @brightness on a curve from @bottom to @top over the backlight
 * range, on which every step changes the value by the same ratio.
 */
static u32 exponential(u32 bottom, u32 top, unsigned int brightness)
{
	u64 range = log2_q30(top) - log2_q30(bottom);

	if (brightness > MAGNA_OCTA_BRIGHTNESS_MAX)
		brightness = MAGNA_OCTA_BRIGHTNESS_MAX;

	return scale_down(top,
			  div_u64(range * (MAGNA_OCTA_BRIGHTNESS_MAX -
					   brightness),
				  MAGNA_OCTA_BRIGHTNESS_MAX));
}

u32 magna_octa_dimming_luminance(unsigned int brightness)
{
	return exponential(MIN_CANDELA * 1000, MAX_CANDELA * 1000, brightness);
}

u8 magna_octa_dimming_dcs_brightness(unsigned int brightness)
{
	/*
	 * Nothing says what light these values give. Desktops put such a
	 * 0 to 255 range on a logarithmic slider, from 2 up, so do the same.
	 */
	return brightness ? exponential(2, 255, brightness) : 0;
}

u8 magna_octa_dimming_ctrl(u32 luminance)
{
	/* Set in the upper part of the range, from 126 cd/m2. */
	return luminance >= 126000 ? 0xa0 : 0x00;
}

/* The gray level whose luminance on the curve is closest to @luminance. */
static int curve_gray(const struct magna_octa_dimming *dim, u32 luminance)
{
	int low = 0, high = ARRAY_SIZE(dim->curve) - 1;

	while (high - low > 1) {
		int middle = (low + high) / 2;

		if (dim->curve[middle] < luminance)
			low = middle;
		else
			high = middle;
	}

	return luminance - dim->curve[low] <= dim->curve[high] - luminance ?
	       low : high;
}

/* value * numerator / denominator, with Samsung's fixed-point rounding. */
static u32 scale_voltage(u32 value, u32 numerator, u32 denominator)
{
	u64 ratio = div_u64((u64)numerator << FRACTION_BITS, denominator);

	return (value * ratio) >> FRACTION_BITS;
}

/* The MTP stores most offsets as a sign bit and a magnitude. */
static int sign_magnitude(u8 value)
{
	return value & 0x80 ? -(value & 0x7f) : value;
}

/*
 * The MTP holds V255 as a sign byte and a magnitude byte for each channel,
 * then one byte per channel for each point from V203 down to V3, and last the
 * reference voltage selection.
 */
static void parse_mtp(struct magna_octa_dimming *dim, const u8 *mtp,
		      u8 vt_select[MAGNA_OCTA_CHANNELS])
{
	unsigned int channel, i;

	for (channel = 0; channel < MAGNA_OCTA_CHANNELS; channel++) {
		const u8 *v255 = &mtp[2 * channel];

		dim->offset[0][channel] = v255[0] ? -v255[1] : v255[1];

		for (i = 1; i < MAGNA_OCTA_GAMMA_POINTS - 1; i++)
			dim->offset[i][channel] =
				sign_magnitude(mtp[3 * i + 3 + channel]);

		vt_select[channel] = mtp[30 + channel];
	}
}

/* The voltages of the gamma points at the panel's nominal settings. */
static void compute_voltages(struct magna_octa_dimming *dim,
			     const u8 vt_select[MAGNA_OCTA_CHANNELS])
{
	static const u8 vt_coefficient[] = {
		0, 12, 24, 36, 48, 60, 72, 84,
		96, 108, 138, 148, 158, 168, 178, 186,
	};
	unsigned int channel;
	int point;

	for (channel = 0; channel < MAGNA_OCTA_CHANNELS; channel++) {
		int select = sign_magnitude(vt_select[channel]);
		u32 vt;

		select = clamp(select, 0, (int)ARRAY_SIZE(vt_coefficient) - 1);
		vt = VREF - scale_voltage(VREF, vt_coefficient[select], 860);
		dim->vt[channel] = vt;

		dim->voltage[POINT_V0][channel] = VREF;
		dim->voltage[POINT_V255][channel] = VREF -
			scale_voltage(VREF, 72 + 256 + dim->offset[0][channel],
				      860);

		/* Each point lies between VT and the point above it. */
		for (point = POINT_V203; point >= POINT_V3; point--) {
			int offset = dim->offset[POINT_V255 - point][channel];
			u32 above = dim->voltage[point + 1][channel];
			u32 top = vt;

			if (point == POINT_V3 && dim->variant->v3_from_vref)
				top = VREF;

			dim->voltage[point][channel] = top -
				scale_voltage(top - above, 64 + 128 + offset,
					      320);
		}
	}
}

/* The voltage of a gray level, interpolated between the gamma points. */
static u32 gray_voltage(const struct magna_octa_dimming *dim, int gray,
			unsigned int channel)
{
	unsigned int point = POINT_V3;
	u32 above, below, length;

	while (point_gray[point] < gray)
		point++;

	above = dim->voltage[point - 1][channel];
	below = dim->voltage[point][channel];
	length = point_gray[point] - point_gray[point - 1];

	return below + (above - below) * (point_gray[point] - gray) / length;
}

/* Find the gray level for each gamma point, from V3 up to V255. */
static void find_grays(const struct magna_octa_dimming *dim,
		       const struct gamma_target *target,
		       int gray[MAGNA_OCTA_GAMMA_POINTS])
{
	int point;

	for (point = POINT_V3; point <= POINT_V255; point++) {
		u32 coefficient = power_curve(point_gray[point],
					      target->exponent,
					      1 << FRACTION_BITS);

		gray[point] = curve_gray(dim, coefficient * target->scale);
	}

	gray[POINT_V3] += target->v3_shift;

	if (!target->gray_shift)
		return;

	for (point = POINT_V3; point <= POINT_V255; point++) {
		gray[point] += target->gray_shift[POINT_V255 - point];
		if (!gray[point])
			gray[point] = 1;
	}
}

/* V255 takes two bytes per channel, high byte first. */
static void put_v255(u8 *gamma, unsigned int channel, int value)
{
	/* Samsung's code divides, which rounds towards zero. */
	gamma[2 * channel] = value / 256;
	gamma[2 * channel + 1] = value;
}

static int get_v255(const u8 *gamma, unsigned int channel)
{
	return gamma[2 * channel] << 8 | gamma[2 * channel + 1];
}

/* The registers of V203 down to V3 follow those of V255. */
static unsigned int register_index(unsigned int point, unsigned int channel)
{
	return 6 + 3 * (POINT_V203 - point) + channel;
}

/* Turn the voltages of the chosen gray levels into register values. */
static void encode_grays(const struct magna_octa_dimming *dim,
			 const int gray[MAGNA_OCTA_GAMMA_POINTS], u8 *gamma)
{
	unsigned int channel, point;

	for (channel = 0; channel < MAGNA_OCTA_CHANNELS; channel++) {
		u32 voltage = gray_voltage(dim, gray[POINT_V255], channel);

		put_v255(gamma, channel,
			 (u16)(div_u64((u64)(VREF - voltage) * 860, VREF) -
			       72));

		for (point = POINT_V3; point <= POINT_V203; point++) {
			/* V3 is relative to VREF, the others to VT. */
			u32 top = point == POINT_V3 ? VREF : dim->vt[channel];
			u32 above = gray_voltage(dim, gray[point + 1], channel);
			s32 delta;

			voltage = gray_voltage(dim, gray[point], channel);
			delta = top - voltage;

			/* Only nonsense calibration makes them equal. */
			gamma[register_index(point, channel)] =
				div_u64((u64)(s64)delta * 320,
					top - above ?: 1) - 64;
		}
	}
}

/* Corrections cover V255 down to V11. */
static void apply_correction(u8 *gamma, const s8 *correction)
{
	unsigned int channel, i;

	for (channel = 0; channel < MAGNA_OCTA_CHANNELS; channel++)
		put_v255(gamma, channel,
			 get_v255(gamma, channel) + correction[channel]);

	for (i = MAGNA_OCTA_CHANNELS; i < CORRECTION_LEN; i++)
		gamma[i + 3] += correction[i];
}

/* The panel adds the MTP offsets itself, so take them out again. */
static void subtract_mtp(const struct magna_octa_dimming *dim, u8 *gamma)
{
	unsigned int channel, point;

	for (channel = 0; channel < MAGNA_OCTA_CHANNELS; channel++) {
		put_v255(gamma, channel,
			 get_v255(gamma, channel) - dim->offset[0][channel]);

		for (point = POINT_V3; point <= POINT_V203; point++) {
			int offset = dim->offset[POINT_V255 - point][channel];
			u8 *value = &gamma[register_index(point, channel)];

			*value = clamp(*value - offset, 0, 255);
		}
	}
}

/* The settings for the maximum luminance: the panel's nominal ones. */
static void nominal_gamma(u8 *gamma)
{
	unsigned int channel;

	for (channel = 0; channel < MAGNA_OCTA_CHANNELS; channel++)
		put_v255(gamma, channel, 256);

	/* V203 down to V3, then the reference voltage registers. */
	memset(&gamma[6], 0x80, 24);
	memset(&gamma[30], 0, MAGNA_OCTA_CHANNELS);
}

/*
 * The gamma registers with the settings of the calibrated level @candela,
 * emitting @emitted cd/m2 when AOR is set as for that level.
 */
static void level_gamma(const struct magna_octa_dimming *dim,
			unsigned int candela, unsigned int emitted,
			u8 gamma[MAGNA_OCTA_GAMMA_LEN])
{
	struct gamma_target target = { .exponent = 220 };
	int gray[MAGNA_OCTA_GAMMA_POINTS] = { 0 };

	if (candela >= MAX_CANDELA) {
		nominal_gamma(gamma);
		return;
	}

	dim->variant->target(candela, &target);
	target.scale = DIV_ROUND_CLOSEST(target.scale * emitted, candela);
	find_grays(dim, &target, gray);
	encode_grays(dim, gray, gamma);
	if (target.correction)
		apply_correction(gamma, target.correction);
	subtract_mtp(dim, gamma);
	memset(&gamma[30], 0, MAGNA_OCTA_CHANNELS);
}

/* The calibrated levels around a luminance, both the same if it is one. */
struct level_pair {
	unsigned int below, above;
	/* How far the luminance is past @below, and @above is, in mcd/m2. */
	int position, span;
};

static struct level_pair levels_around(u32 luminance)
{
	struct level_pair pair;
	unsigned int level;

	luminance = clamp(luminance, (u32)MIN_CANDELA * 1000,
			  (u32)MAX_CANDELA * 1000);
	level = candela_to_level(DIV_ROUND_UP(luminance, 1000));
	pair.above = level_candela[level];
	pair.below = luminance == pair.above * 1000 ? pair.above :
						      level_candela[level - 1];
	pair.position = luminance - pair.below * 1000;
	pair.span = (pair.above - pair.below) * 1000;

	return pair;
}

/* The value at @pair, given those at its two levels. */
static int interpolate(int below, int above, const struct level_pair *pair)
{
	if (!pair->span)
		return above;

	return below + DIV_ROUND_CLOSEST((above - below) * pair->position,
					 pair->span);
}

/*
 * Above 180 cd/m2 the gamma curve alone sets the luminance. From 110 to
 * 180 cd/m2 the curve is scaled up and AOR dims the result by a fixed share.
 * Below, the curve stays put and AOR does the dimming.
 */
#define AOR_FIXED_MAX_CANDELA	180
#define AOR_FIXED_MIN_CANDELA	110
/* A whole frame in AOR's units, of which Samsung calls 0x0306 a 40 % share. */
#define AOR_FRAME		1935

static bool same_aor_use(const struct level_pair *pair)
{
	return (pair->below < AOR_FIXED_MIN_CANDELA) ==
		       (pair->above < AOR_FIXED_MIN_CANDELA) &&
	       (pair->below > AOR_FIXED_MAX_CANDELA) ==
		       (pair->above > AOR_FIXED_MAX_CANDELA);
}

static void vt888_target(unsigned int candela, struct gamma_target *target)
{
	static const u16 aor_fixed_scale[] = {
		170, 184, 199, 213, 227, 241, 256, 270,
	};

	if (candela > AOR_FIXED_MAX_CANDELA)
		target->scale = candela;
	else if (candela >= AOR_FIXED_MIN_CANDELA)
		target->scale = aor_fixed_scale[candela / 10 - 11];
	else
		target->scale = AOR_FIXED_MIN_CANDELA;

	if (candela >= 190 && candela <= 210)
		target->v3_shift = 1;
	if (candela <= 130)
		target->v3_shift = 1;

	if (candela >= AOR_FIXED_MIN_CANDELA &&
	    candela <= AOR_FIXED_MAX_CANDELA)
		target->correction = vt888_corrections_110_180cd[0];
	else if (candela <= 100)
		target->correction =
			vt888_corrections_10_100cd[10 - candela / 10];
}

static unsigned int evt1_third_scale(unsigned int candela)
{
	if (candela > AOR_FIXED_MAX_CANDELA)
		return candela;
	if (candela < AOR_FIXED_MIN_CANDELA)
		return AOR_FIXED_MIN_CANDELA;

	switch (candela) {
	case 111:
		return 181;
	case 119:
		return 192;
	case 126:
		return 202;
	case 134:
		return 213;
	case 143:
		return 226;
	case 152:
		return 239;
	case 162:
		return 253;
	default:
		return 267;
	}
}

static unsigned int evt1_third_exponent(unsigned int candela)
{
	static const struct {
		u16 min_candela;
		u16 exponent;
	} bands[] = {
		{ 183, 215 }, { 111, 210 }, { 77, 215 }, { 68, 210 },
		{ 56, 205 }, { 14, 200 }, { 10, 195 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(bands); i++)
		if (candela >= bands[i].min_candela)
			return bands[i].exponent;

	return 220;
}

static void evt1_third_target(unsigned int candela,
			      struct gamma_target *target)
{
	unsigned int level = candela_to_level(candela);

	target->scale = evt1_third_scale(candela);
	target->exponent = evt1_third_exponent(candela);
	target->gray_shift = evt1_third_gray_shifts[level];
	target->correction = evt1_third_corrections[level];
}

/* How long the pixels are off in each frame, in the controller's units. */
static u16 aor_off_time(unsigned int candela)
{
	static const struct {
		u16 min_candela;
		u16 off_time;
	} table[] = {
		{ 183, 0x0008 }, { 111, 0x0306 }, { 105, 0x0020 },
		{ 98, 0x00a5 }, { 93, 0x0103 }, { 87, 0x0172 },
		{ 82, 0x01cc }, { 77, 0x0227 }, { 72, 0x0283 },
		{ 68, 0x02ce }, { 64, 0x031b }, { 60, 0x0369 },
		{ 56, 0x03ae }, { 53, 0x03e2 }, { 50, 0x0416 },
		{ 47, 0x044e }, { 44, 0x0486 }, { 41, 0x04bf },
		{ 39, 0x04e3 }, { 37, 0x0506 }, { 34, 0x053b },
		{ 32, 0x055e }, { 30, 0x0582 }, { 29, 0x0592 },
		{ 27, 0x05b3 }, { 25, 0x05d4 }, { 24, 0x05e5 },
		{ 22, 0x0606 }, { 21, 0x0616 }, { 20, 0x0627 },
		{ 19, 0x0638 }, { 17, 0x065b }, { 16, 0x066c },
		{ 15, 0x067d }, { 14, 0x068f }, { 13, 0x06a0 },
		{ 12, 0x06b2 }, { 11, 0x06c3 }, { 0, 0x06d5 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(table) - 1; i++)
		if (candela >= table[i].min_candela)
			break;

	return table[i].off_time;
}

/* How far to move ELVSS from the controller's base value. */
static u8 elvss_offset(unsigned int candela)
{
	static const struct {
		u16 max_candela;
		u8 offset;
	} table[] = {
		{ 105, 0x0f }, { 111, 0x0b }, { 119, 0x0a }, { 126, 0x09 },
		{ 134, 0x08 }, { 143, 0x07 }, { 152, 0x06 }, { 172, 0x05 },
		{ 183, 0x09 }, { 195, 0x08 }, { 207, 0x07 }, { 220, 0x06 },
		{ 234, 0x05 }, { 249, 0x04 }, { 265, 0x03 }, { 282, 0x01 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(table); i++)
		if (candela <= table[i].max_candela)
			return table[i].offset;

	return 0;
}

static size_t magna_aor_cmd(unsigned int candela, u16 off_time, u16 extra,
			    u8 *cmd)
{
	off_time += extra;

	cmd[0] = 0xb2;
	cmd[1] = 0x00;
	cmd[2] = 0x00;
	cmd[3] = off_time >> 8;
	cmd[4] = off_time;

	return 5;
}

static size_t magna_elvss_cmd(unsigned int candela, u8 *cmd)
{
	cmd[0] = 0xb6;
	cmd[1] = 0x2b + (elvss_offset(candela) << 2);

	return 2;
}

/* The LSI controller takes the off time in the last two of seven bytes. */
static size_t lsi_aor_cmd(unsigned int candela, u16 off_time, u16 extra,
			  u8 *cmd)
{
	bool full_on = candela > AOR_FIXED_MAX_CANDELA;

	if (full_on)
		off_time = 0x0006;
	else
		off_time += extra;

	cmd[0] = 0xb2;
	cmd[1] = full_on ? 0x01 : 0x09;
	memset(&cmd[2], 0, 4);
	cmd[6] = off_time >> 8;
	cmd[7] = off_time;

	return 8;
}

static size_t lsi_elvss_cmd(unsigned int candela, u8 *cmd)
{
	/* Only the second parameter depends on the luminance. */
	static const u8 defaults[] = {
		0xb6, 0x2c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x09, 0x99, 0x9f, 0x0f,
	};

	memcpy(cmd, defaults, sizeof(defaults));
	cmd[2] = 0x0a + elvss_offset(candela);

	return sizeof(defaults);
}

static const u8 magna_vt_override[MAGNA_OCTA_CHANNELS] = { 2, 3, 2 };

static const struct magna_octa_dimming_variant magna_vt888_variant = {
	.vt_override = magna_vt_override,
	.target = vt888_target,
	.aor_cmd = magna_aor_cmd,
	.elvss_cmd = magna_elvss_cmd,
};

static const struct magna_octa_dimming_variant magna_evt1_third_variant = {
	.vt_override = magna_vt_override,
	.target = evt1_third_target,
	.aor_cmd = magna_aor_cmd,
	.elvss_cmd = magna_elvss_cmd,
};

static const struct magna_octa_dimming_variant lsi_evt1_third_variant = {
	.v3_from_vref = true,
	.target = evt1_third_target,
	.aor_cmd = lsi_aor_cmd,
	.elvss_cmd = lsi_elvss_cmd,
};

static const struct magna_octa_dimming_variant *
find_variant(enum magna_octa_controller controller, u8 id3)
{
	if (controller == MAGNA_OCTA_CONTROLLER_MAGNA)
		return id3 == 0x85 || id3 == 0x86 ? &magna_evt1_third_variant :
						    &magna_vt888_variant;

	switch (id3) {
	/* Revisions H and I. */
	case 0x26:
	case 0x46:
	case 0x27:
	case 0x47:
		return &lsi_evt1_third_variant;
	default:
		return NULL;
	}
}

int magna_octa_dimming_init(struct magna_octa_dimming *dim,
			    enum magna_octa_controller controller, u8 id3,
			    const u8 mtp[MAGNA_OCTA_MTP_LEN])
{
	const struct magna_octa_dimming_variant *variant;
	u8 vt_select[MAGNA_OCTA_CHANNELS];
	unsigned int gray;

	variant = find_variant(controller, id3);
	if (!variant)
		return -EOPNOTSUPP;

	memset(dim, 0, sizeof(*dim));
	dim->variant = variant;

	parse_mtp(dim, mtp, vt_select);
	if (variant->vt_override)
		memcpy(vt_select, variant->vt_override, sizeof(vt_select));
	compute_voltages(dim, vt_select);

	for (gray = 0; gray < ARRAY_SIZE(dim->curve); gray++)
		dim->curve[gray] = power_curve(gray, 220,
					       MAX_CANDELA << FRACTION_BITS);

	return 0;
}

/*
 * How much more light V255 gives after rounding up than the luminance asks
 * for, weighted over the three channels.
 */
struct excess {
	/* In register steps times mcd/m2 of the pair's span. */
	u32 light;
	/* The register steps between the pair's two levels. */
	int steps;
};

/* Between two levels, whether it takes the gamma curve to get the light. */
static bool gamma_dims(const struct level_pair *pair)
{
	return pair->above > AOR_FIXED_MIN_CANDELA &&
	       pair->below != pair->above;
}

static void blend_gamma(const struct magna_octa_dimming *dim,
			const struct level_pair *pair,
			u8 gamma[MAGNA_OCTA_GAMMA_LEN], struct excess *excess)
{
	/* The share of red, green and blue in the light of white. */
	static const u8 weight[MAGNA_OCTA_CHANNELS] = { 21, 72, 7 };
	u8 below[MAGNA_OCTA_GAMMA_LEN];
	int light = 0, steps = 0;
	unsigned int i;

	excess->light = 0;
	excess->steps = 0;

	level_gamma(dim, pair->above, pair->above, gamma);
	if (pair->below == pair->above)
		return;

	level_gamma(dim, same_aor_use(pair) ? pair->below : pair->above,
		    pair->below, below);

	for (i = 0; i < MAGNA_OCTA_CHANNELS; i++) {
		int from = get_v255(below, i);
		int to = get_v255(gamma, i);
		int value = interpolate(from, to, pair);

		if (gamma_dims(pair)) {
			/* In register steps times the span. */
			int exact = (to - from) * pair->position;

			if ((value - from) * pair->span < exact)
				value++;
			light += weight[i] * ((value - from) * pair->span -
					      exact);
			steps += weight[i] * (to - from);
		}
		put_v255(gamma, i, value);
	}
	for (i = 2 * MAGNA_OCTA_CHANNELS; i < MAGNA_OCTA_GAMMA_LEN; i++)
		gamma[i] = interpolate(below[i], gamma[i], pair);

	if (steps > 0) {
		/* Never more than there is between the two levels. */
		excess->light = light / pair->span < steps ?
					light : steps * pair->span;
		excess->steps = steps;
	}
}

void magna_octa_dimming_gamma(const struct magna_octa_dimming *dim,
			      u32 luminance, u8 gamma[MAGNA_OCTA_GAMMA_LEN])
{
	struct level_pair pair = levels_around(luminance);
	struct excess excess;

	blend_gamma(dim, &pair, gamma, &excess);
}

/* How much longer the pixels have to be off to take away @excess. */
static u32 off_time_for_excess(const struct magna_octa_dimming *dim,
			       const struct level_pair *pair, u16 off_time)
{
	u32 luminance = pair->below * 1000 + pair->position;
	u8 gamma[MAGNA_OCTA_GAMMA_LEN];
	struct excess excess;
	u32 time;

	if (!gamma_dims(pair))
		return 0;

	blend_gamma(dim, pair, gamma, &excess);
	if (!excess.steps)
		return 0;

	time = div_u64((u64)(AOR_FRAME - off_time) * excess.light,
		       excess.steps);

	return (time + luminance / 2) / luminance;
}

size_t magna_octa_dimming_aor_cmd(const struct magna_octa_dimming *dim,
				  u32 luminance,
				  u8 cmd[MAGNA_OCTA_DIMMING_CMD_MAX])
{
	struct level_pair pair = levels_around(luminance);
	u16 off_time = aor_off_time(pair.above);

	if (same_aor_use(&pair))
		off_time = interpolate(aor_off_time(pair.below), off_time,
				       &pair);

	return dim->variant->aor_cmd(pair.above, off_time,
				     off_time_for_excess(dim, &pair, off_time),
				     cmd);
}

size_t magna_octa_dimming_elvss_cmd(const struct magna_octa_dimming *dim,
				    u32 luminance,
				    u8 cmd[MAGNA_OCTA_DIMMING_CMD_MAX])
{
	return dim->variant->elvss_cmd(levels_around(luminance).above, cmd);
}
