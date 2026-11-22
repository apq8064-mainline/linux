// SPDX-License-Identifier: GPL-2.0-only
/* SPS/PPS synthesis and slice-header prefix parsing. See h264_headers.h. */

#include <string.h>

#include "h264_headers.h"

struct bitwriter {
	uint8_t *buf;
	size_t cap;
	size_t bits;
	int err;
};

static void bw_init(struct bitwriter *w, uint8_t *buf, size_t cap)
{
	memset(buf, 0, cap);
	w->buf = buf;
	w->cap = cap;
	w->bits = 0;
	w->err = 0;
}

/* Append the low n bits of v, most significant first. */
static void bw_u(struct bitwriter *w, uint32_t v, unsigned int n)
{
	while (n--) {
		if ((w->bits >> 3) >= w->cap) {
			w->err = 1;
			return;
		}
		if ((v >> n) & 1)
			w->buf[w->bits >> 3] |= 0x80 >> (w->bits & 7);
		w->bits++;
	}
}

static void bw_ue(struct bitwriter *w, uint32_t v)
{
	uint32_t x = v + 1;
	unsigned int len = 32 - __builtin_clz(x);

	bw_u(w, 0, len - 1);
	bw_u(w, x, len);
}

static void bw_se(struct bitwriter *w, int v)
{
	bw_ue(w, v > 0 ? 2 * v - 1 : -2 * v);
}

/* rbsp_trailing_bits(); returns the length in bytes. */
static size_t bw_finish(struct bitwriter *w)
{
	bw_u(w, 1, 1);
	while (w->bits & 7)
		bw_u(w, 0, 1);
	return w->bits >> 3;
}

/* Insert emulation_prevention_three_byte; returns the output length or 0. */
static size_t escape_rbsp(const uint8_t *in, size_t n, uint8_t *out, size_t max)
{
	unsigned int zeros = 0;
	size_t o = 0, i;

	for (i = 0; i < n; i++) {
		if (zeros >= 2 && in[i] <= 3) {
			if (o >= max)
				return 0;
			out[o++] = 3;
			zeros = 0;
		}
		if (o >= max)
			return 0;
		out[o++] = in[i];
		zeros = in[i] == 0 ? zeros + 1 : 0;
	}
	return o;
}

int h264_pick_level(const struct h264_seq *seq)
{
	static const struct {
		int level;
		unsigned int max_dpb_mbs;
		unsigned int max_fs;
	} levels[] = {
		{ 31, 18000, 3600 }, { 40, 32768, 8192 }, { 42, 34816, 8704 },
		{ 50, 110400, 22080 }, { 51, 184320, 36864 },
	};
	unsigned int mbs = (seq->width_mbs_minus1 + 1) * (seq->height_map_units_minus1 + 1);
	unsigned int need = seq->num_ref_frames > 1 ? seq->num_ref_frames : 1;
	size_t i;

	for (i = 0; i < sizeof(levels) / sizeof(levels[0]); i++) {
		unsigned int dpb = levels[i].max_dpb_mbs / mbs;

		if (dpb > 16)
			dpb = 16;
		if (mbs <= levels[i].max_fs && dpb >= need)
			return levels[i].level;
	}
	return -1;
}

size_t h264_write_sps(const struct h264_seq *seq, int level, uint8_t *out, size_t max)
{
	uint8_t rbsp[64];
	struct bitwriter w;
	size_t n, escaped;

	if (seq->profile_idc != 66 && seq->profile_idc != 77 && seq->profile_idc != 100)
		return 0;
	if (seq->poc_type == 1)
		return 0;
	bw_init(&w, rbsp, sizeof(rbsp));
	bw_u(&w, seq->profile_idc, 8);
	/* Constrained baseline sets constraint_set1_flag. */
	bw_u(&w, seq->profile_idc == 66 ? 0x40 : 0, 8);
	bw_u(&w, level, 8);
	bw_ue(&w, 0);				/* seq_parameter_set_id */
	if (seq->profile_idc == 100) {
		bw_ue(&w, 1);			/* chroma_format_idc: 4:2:0 */
		bw_ue(&w, 0);			/* bit_depth_luma_minus8 */
		bw_ue(&w, 0);			/* bit_depth_chroma_minus8 */
		bw_u(&w, 0, 1);			/* qpprime_y_zero_transform_bypass_flag */
		bw_u(&w, 0, 1);			/* seq_scaling_matrix_present_flag */
	}
	bw_ue(&w, seq->log2_max_frame_num_minus4);
	bw_ue(&w, seq->poc_type);
	if (seq->poc_type == 0)
		bw_ue(&w, seq->log2_max_poc_lsb_minus4);
	bw_ue(&w, seq->num_ref_frames);
	bw_u(&w, 0, 1);				/* gaps_in_frame_num_value_allowed_flag */
	bw_ue(&w, seq->width_mbs_minus1);
	bw_ue(&w, seq->height_map_units_minus1);
	bw_u(&w, 1, 1);				/* frame_mbs_only_flag */
	bw_u(&w, seq->direct_8x8, 1);
	bw_u(&w, 0, 1);				/* no cropping: the application crops */
	bw_u(&w, 0, 1);				/* no VUI */
	n = bw_finish(&w);
	if (w.err || max < 2)
		return 0;
	out[0] = 0x67;				/* nal_ref_idc 3, SPS */
	escaped = escape_rbsp(rbsp, n, out + 1, max - 1);
	return escaped ? escaped + 1 : 0;
}

size_t h264_write_pps(const struct h264_seq *seq, const struct h264_pic *pic,
		      unsigned int pps_id, int def_l0_minus1, int def_l1_minus1,
		      uint8_t *out, size_t max)
{
	uint8_t rbsp[64];
	struct bitwriter w;
	size_t n, escaped;

	bw_init(&w, rbsp, sizeof(rbsp));
	bw_ue(&w, pps_id);
	bw_ue(&w, 0);				/* seq_parameter_set_id */
	bw_u(&w, pic->cabac, 1);
	bw_u(&w, pic->bottom_poc_present, 1);
	bw_ue(&w, 0);				/* num_slice_groups_minus1 */
	bw_ue(&w, def_l0_minus1);
	bw_ue(&w, def_l1_minus1);
	bw_u(&w, pic->weighted_pred, 1);
	bw_u(&w, pic->weighted_bipred, 2);
	bw_se(&w, pic->init_qp_minus26);
	bw_se(&w, pic->init_qs_minus26);
	bw_se(&w, pic->chroma_qp_offset);
	bw_u(&w, pic->deblock_ctrl, 1);
	bw_u(&w, pic->constrained_intra, 1);
	bw_u(&w, pic->redundant_pic_cnt, 1);
	if (seq->profile_idc == 100) {
		bw_u(&w, pic->transform_8x8, 1);
		bw_u(&w, 0, 1);			/* pic_scaling_matrix_present_flag */
		bw_se(&w, pic->second_chroma_qp_offset);
	}
	n = bw_finish(&w);
	if (w.err || max < 2)
		return 0;
	out[0] = 0x68;				/* nal_ref_idc 3, PPS */
	escaped = escape_rbsp(rbsp, n, out + 1, max - 1);
	return escaped ? escaped + 1 : 0;
}

struct bitreader {
	const uint8_t *d;
	size_t nbits;
	size_t pos;
	int err;
};

static uint32_t br_u(struct bitreader *r, unsigned int n)
{
	uint32_t v = 0;

	while (n--) {
		if (r->pos >= r->nbits) {
			r->err = 1;
			return 0;
		}
		v = (v << 1) | ((r->d[r->pos >> 3] >> (7 - (r->pos & 7))) & 1);
		r->pos++;
	}
	return v;
}

static uint32_t br_ue(struct bitreader *r)
{
	unsigned int zeros = 0;

	while (!br_u(r, 1)) {
		if (r->err || ++zeros > 31) {
			r->err = 1;
			return 0;
		}
	}
	return ((1u << zeros) - 1) + (zeros ? br_u(r, zeros) : 0);
}

/* Remove emulation_prevention_three_byte from the first n bytes. */
static size_t unescape(const uint8_t *in, size_t n, uint8_t *out)
{
	unsigned int zeros = 0;
	size_t o = 0, i;

	for (i = 0; i < n; i++) {
		if (zeros >= 2 && in[i] == 3) {
			zeros = 0;
			continue;
		}
		out[o++] = in[i];
		zeros = in[i] == 0 ? zeros + 1 : 0;
	}
	return o;
}

int h264_parse_slice(const uint8_t *nal, size_t len, const struct h264_seq *seq,
		     const struct h264_pic *pic, struct h264_slice_info *out)
{
	uint8_t rbsp[96];
	struct bitreader r;
	unsigned int nal_type;
	size_t n;

	if (len < 2 || seq->poc_type == 1)
		return -1;
	nal_type = nal[0] & 31;
	n = len - 1 < 96 ? len - 1 : 96;
	n = unescape(nal + 1, n, rbsp);
	r = (struct bitreader) { .d = rbsp, .nbits = n * 8 };

	out->first_mb = br_ue(&r);
	out->slice_type = br_ue(&r) % 5;
	out->pps_id = br_ue(&r);
	br_u(&r, seq->log2_max_frame_num_minus4 + 4);		/* frame_num */
	if (nal_type == 5)
		br_ue(&r);					/* idr_pic_id */
	if (seq->poc_type == 0) {
		br_u(&r, seq->log2_max_poc_lsb_minus4 + 4);	/* pic_order_cnt_lsb */
		if (pic->bottom_poc_present)
			br_ue(&r);				/* delta_pic_order_cnt_bottom */
	}
	if (pic->redundant_pic_cnt)
		br_ue(&r);
	if (out->slice_type == 1)
		br_u(&r, 1);					/* direct_spatial_mv_pred_flag */
	out->override = 0;
	if (out->slice_type == 0 || out->slice_type == 1 || out->slice_type == 3)
		out->override = br_u(&r, 1);
	return r.err ? -1 : 0;
}
