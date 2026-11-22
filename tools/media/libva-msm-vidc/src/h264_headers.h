/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * SPS/PPS synthesis for the VIDC VA-API backend.
 *
 * VA-API applications send parsed parameters, never SPS/PPS NAL units, but the
 * firmware wants a real Annex-B stream. These helpers rebuild the parameter
 * sets from the fields VA-API carries.
 */

#ifndef H264_HEADERS_H
#define H264_HEADERS_H

#include <stddef.h>
#include <stdint.h>

/* Fields of the SPS that VAPictureParameterBufferH264 carries. */
struct h264_seq {
	int profile_idc;		/* 66 (constrained baseline), 77 or 100 */
	int log2_max_frame_num_minus4;
	int poc_type;			/* 0 or 2; type 1 is not representable */
	int log2_max_poc_lsb_minus4;
	int num_ref_frames;
	int width_mbs_minus1;
	int height_map_units_minus1;	/* equals the height in MBs: progressive only */
	int direct_8x8;
};

/* Fields of the PPS that VA-API carries. */
struct h264_pic {
	int cabac;
	int bottom_poc_present;		/* VA pic_order_present_flag */
	int weighted_pred;
	int weighted_bipred;
	int init_qp_minus26;
	int init_qs_minus26;
	int chroma_qp_offset;
	int second_chroma_qp_offset;
	int deblock_ctrl;
	int constrained_intra;
	int redundant_pic_cnt;
	int transform_8x8;
};

/* What the start of a slice header tells us. */
struct h264_slice_info {
	unsigned int first_mb;
	unsigned int slice_type;	/* 0 P, 1 B, 2 I, 3 SP, 4 SI */
	unsigned int pps_id;
	int override;			/* num_ref_idx_active_override_flag */
};

/* Lowest level whose DPB holds num_ref_frames at this size, or -1. */
int h264_pick_level(const struct h264_seq *seq);

/* Write a NAL unit (header byte included, no start code); return its length or 0. */
size_t h264_write_sps(const struct h264_seq *seq, int level, uint8_t *out, size_t max);
size_t h264_write_pps(const struct h264_seq *seq, const struct h264_pic *pic,
		      unsigned int pps_id, int def_l0_minus1, int def_l1_minus1,
		      uint8_t *out, size_t max);

/*
 * Parse a slice NAL (header byte included, emulation prevention intact) up to
 * num_ref_idx_active_override_flag. Return 0 on success, -1 if the header is
 * truncated or uses a feature the backend cannot represent.
 */
int h264_parse_slice(const uint8_t *nal, size_t len, const struct h264_seq *seq,
		     const struct h264_pic *pic, struct h264_slice_info *out);

#endif /* H264_HEADERS_H */
