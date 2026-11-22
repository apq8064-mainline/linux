// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm APQ8064 VIDC H.264 encoder and decoder.
 *
 * This is the register-mailbox codec, not Venus/HFI. The startup sequence
 * follows downstream drivers/video/msm/vidc/1080p/ddl/{vidc,vcd_ddl_vidc}.c.
 * Pictures are copied between the client buffers and the codec's firmware
 * arena by the CPU.
 */

#include <linux/align.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/kref.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <linux/msm8960-vidc.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-vmalloc.h>

#define VIDC_FIRMWARE			"vidc_1080p.fw"
#define VIDC_FW_SIZE			SZ_1M
#define VIDC_FW_ALIGN			SZ_128K
#define VIDC_GLOBAL_CONTEXT_SIZE		(800 * SZ_1K)
#define VIDC_ENC_CONTEXT_SIZE		(20 * SZ_1K)
#define VIDC_DEC_CONTEXT_SIZE		(800 * SZ_1K)
#define VIDC_DEC_DESC_SIZE		SZ_128K
#define VIDC_DEC_STREAM_SIZE		SZ_512K
#define VIDC_DEC_MAX_DPB		32
/*
 * CAPTURE buffers clients should keep queued. Complex pictures (large
 * intra frames) take the firmware 60-100 ms against a 33-ms frame time, so
 * clients need a deep pool and pipeline latency to hide them; GStreamer
 * derives both from this value.
 */
#define VIDC_DEC_CAPTURE_MIN		8
/* De-tiling uses up to this many CPUs for pictures at least this tall. */
#define VIDC_DETILE_THREADS		4
#define VIDC_DETILE_MIN_HEIGHT		720
/* Smallest width the decoder's firmware arena is sized for. */
#define VIDC_DEC_MIN_ARENA_WIDTH	256
/* Largest supported coded size: 1920x1088 is 8160 macroblocks, level 4.0. */
#define VIDC_DEC_MAX_WIDTH		1920
#define VIDC_DEC_MAX_HEIGHT		1088
/* Upper bound for coherent DPB storage; the slot count follows from it. */
#define VIDC_DEC_DPB_BUDGET		(56 * SZ_1M)
/*
 * Offsets of the decoder's shared command memory, descriptor buffer, coded
 * picture buffer and work areas from the firmware base, in arena order.
 */
#define VIDC_DEC_SHARED_OFFSET		(VIDC_FW_SIZE + VIDC_DEC_CONTEXT_SIZE)
#define VIDC_DEC_DESC_OFFSET		(VIDC_DEC_SHARED_OFFSET + SZ_4K)
#define VIDC_DEC_STREAM_OFFSET		(VIDC_DEC_DESC_OFFSET + VIDC_DEC_DESC_SIZE)
#define VIDC_DEC_VERT_NBOR_OFFSET	ALIGN(VIDC_DEC_STREAM_OFFSET + VIDC_DEC_STREAM_SIZE, SZ_8K)
#define VIDC_DEC_NBOR_IP_OFFSET		(VIDC_DEC_VERT_NBOR_OFFSET + SZ_16K)
#define VIDC_DEC_DPB_OFFSET		(VIDC_DEC_NBOR_IP_OFFSET + SZ_32K)

/*
 * Encoder shared command memory and header buffer, relative to the firmware
 * base. The frame arena below grows with the negotiated dimensions.
 */
#define VIDC_ENC_SHARED_OFFSET		(VIDC_FW_SIZE + VIDC_ENC_CONTEXT_SIZE)
#define VIDC_ENC_STREAM_OFFSET		(VIDC_ENC_SHARED_OFFSET + SZ_4K)

#define VIDC_DEFAULT_WIDTH		128
#define VIDC_DEFAULT_HEIGHT		128
#define VIDC_DEFAULT_QP			26
#define VIDC_DEFAULT_GOP		30
#define VIDC_DEFAULT_FPS		30
/*
 * The decoder picks its core clock before the stream's frame rate is known.
 * Assume 60 fps so 720p60 (216000 MB/s) gets the 200 MHz tier instead of
 * 133 MHz, where a 720p picture needs 14 ms and 60 fps cannot be sustained.
 */
#define VIDC_DEC_ASSUMED_FPS		60
/* Firmware errors that only reject one input; downstream carries on with the next one. */
#define VIDC_ERR_SYNC_POINT_NOT_RECEIVED	171	/* no IDR or recovery point yet */
#define VIDC_ERR_NON_FRAME_DATA_RECEIVED	123	/* input holds no slice data */
#define VIDC_RET_ERROR			32
#define VIDC_LOW_RATE_MAX_MBPS		37900
#define VIDC_HD_RATE_MAX_MBPS		108000
#define VIDC_RC_RATE_SCALE		1000
#define VIDC_TIME_RESOLUTION		30000
#define VIDC_MIN_WIDTH			128
#define VIDC_MIN_HEIGHT			128
#define VIDC_MAX_WIDTH			1920
#define VIDC_MAX_HEIGHT			1088
#define VIDC_MAX_STRIDE			2048
#define VIDC_MIN_BITRATE			16000
#define VIDC_MAX_BITRATE			10000000
#define VIDC_DEFAULT_BITRATE		128000

#define VIDC_SW_RESET			0x0000
#define VIDC_INTERRUPT			0x0008
#define VIDC_HOST2RISC_CMD		0x0030
#define VIDC_HOST2RISC_ARG(n)		(0x0034 + 4 * (n))
#define VIDC_RISC2HOST_CMD		0x0044
#define VIDC_RISC2HOST_ARG(n)		(0x0048 + 4 * (n))
#define VIDC_FW_STATUS			0x0080
#define VIDC_DRAM_BASE_A			0x0508
#define VIDC_DRAM_BASE_B			0x050c
#define VIDC_MC_STATUS			0x0510
#define VIDC_ENC_MV			0x0600
#define VIDC_ENC_NBOR			0x0604
#define VIDC_ENC_MD			0x0608
#define VIDC_ENC_COLZERO			0x0610
#define VIDC_ENC_LUMA0			0x061c
#define VIDC_ENC_LUMA2			0x0620
#define VIDC_ENC_CHROMA0			0x0700
#define VIDC_ENC_CHROMA2			0x0704
#define VIDC_ENC_CHROMA1			0x0708
#define VIDC_ENC_CHROMA3			0x070c
#define VIDC_ENC_LUMA1			0x0710
#define VIDC_ENC_LUMA3			0x0714
#define VIDC_DEC_VERT_NBOR		0x068c
#define VIDC_DEC_NBOR_IP			0x0690
#define VIDC_DEC_LUMA(n)			(0x0700 + 4 * (n))
#define VIDC_DEC_CHROMA(n)			(0x0600 + 4 * (n))
#define VIDC_DEC_MV(n)			(0x0780 + 4 * (n))
#define VIDC_ENC_MBINFO			0x0720
#define VIDC_ENC_PRED			0x0740
#define VIDC_ENC_WIDTH			0x0818
#define VIDC_ENC_HEIGHT			0x081c
#define VIDC_ENC_PROFILE_LEVEL		0x0830
#define VIDC_ENC_FIELD			0x083c
#define VIDC_ENC_LOOP_FILTER		0x0848
#define VIDC_ENC_ALPHA			0x084c
#define VIDC_ENC_BETA			0x0850
#define VIDC_DEC_HEIGHT			0x2004
#define VIDC_DEC_WIDTH			0x2008
#define VIDC_DEC_MIN_DPB			0x200c
#define VIDC_DEC_CONSUMED			0x2018
#define VIDC_DEC_DISPLAY_STATUS		0x201c
#define VIDC_DEC_DECODE_STATUS		0x202c
/* Coding bit 3 and resolution-change bits 7:6; bit 8 only flags crop. */
#define VIDC_DEC_DECODE_UNSUPPORTED	(BIT(3) | GENMASK(7, 6))
#define VIDC_DEC_DISPLAY_Y		0x2010
#define VIDC_DEC_DISPLAY_C		0x2014
#define VIDC_DEC_FRAME_TYPE		0x2020
#define VIDC_DEC_DECODE_Y			0x2024
#define VIDC_DEC_DECODE_C			0x2028
#define VIDC_RETURNED_INST_ID		0x2000
#define VIDC_ENC_HEADER_SIZE		0x2004
#define VIDC_ENC_PICTURE_COUNT		0x2008
#define VIDC_ENC_FRAME_TYPE		0x2010
#define VIDC_ENC_RETURNED_Y		0x2014
#define VIDC_ENC_RETURNED_C		0x2018
#define VIDC_CH0_INST_ID			0x2040
#define VIDC_CH0_STREAM			0x2044
#define VIDC_CH0_STREAM_SIZE		0x204c
#define VIDC_CH0_INPUT_Y			0x2050
#define VIDC_CH0_INPUT_C			0x2054
#define VIDC_CH0_INTRA			0x2058
#define VIDC_CH0_SHARED			0x2064
#define VIDC_CH0_INPUT_CTRL		0x2068
#define VIDC_CH0_CMD_SEQ			0x206c
/* Decoder channel registers alias encoder header/input registers. */
#define VIDC_DEC_CH0_STREAM_SIZE		0x2048
#define VIDC_DEC_CH0_DESC			0x204c
#define VIDC_DEC_CH0_HEIGHT		0x2050
#define VIDC_DEC_CH0_WIDTH			0x2054
#define VIDC_DEC_CH0_CPB_SIZE		0x2058
#define VIDC_DEC_CH0_DESC_SIZE		0x205c
#define VIDC_DEC_CH0_RELEASE		0x2060
#define VIDC_CH1_INST_ID			0x2080
#define VIDC_INVALID_INST_ID		0xffff
#define VIDC_ENC_PICTURE			0xc504
#define VIDC_ENC_SLICE_MODE		0xc50c
#define VIDC_ENC_SLICE_MB			0xc510
#define VIDC_ENC_SLICE_BITS		0xc514
#define VIDC_ENC_INTRA_REFRESH		0xc518
#define VIDC_ENC_INPUT_FORMAT		0xc51c
#define VIDC_ENC_PADDING			0xc520
#define VIDC_ENC_NV21			0xc548
#define VIDC_ENC_RC			0xc5a0
#define VIDC_ENC_RC_FRAME_ENABLE		BIT(9)
#define VIDC_ENC_BITRATE			0xc5a8
#define VIDC_ENC_QP_BOUNDS		0xc5ac
#define VIDC_ENC_RC_REACTION		0xc5b0
#define VIDC_ENC_ENTROPY			0xd004
#define VIDC_ENC_REFERENCES		0xd010
#define VIDC_ENC_TRANSFORM8X8		0xd034
#define VIDC_ENC_RC_FRAME_RATE		0xd0d0
#define VIDC_AXI_READ_ORDER		0x80004
#define VIDC_AXI_WRITE_ORDER		0x80008
#define VIDC_AXI_CTRL			0x80014
#define VIDC_AXI_STATUS			0x80018
#define VIDC_AXI_ERROR_A			0x8001c
#define VIDC_AXI_ERROR_B			0x80020
#define VIDC_AXI_BURST			0x8003c
#define VIDC_AXI_HALT			BIT(0)
#define VIDC_AXI_RESET			BIT(4)
#define VIDC_AXI_INTERRUPT_CLEAR		BIT(31)
#define VIDC_AXI_ERRORS			(GENMASK(9, 8) | GENMASK(13, 12))
#define VIDC_AXI_HALT_ACK			GENMASK(1, 0)
#define VIDC_PCACHE_RESET			0xc0014
#define VIDC_PCACHE_CONFIG		0xc0018
#define VIDC_PCACHE_FRAME_SIZE		0xc001c
#define VIDC_PCACHE_FRAME_RANGE		0xc0020
#define VIDC_PCACHE_LUMA(n)		(0xc0024 + 4 * (n))
#define VIDC_PCACHE_CHROMA(n)		(0xc0070 + 4 * (n))
#define VIDC_PCACHE_STATUS		0xc00bc
#define VIDC_PCACHE_TAG_CLEAR		BIT(0)
#define VIDC_PCACHE_ENABLE		BIT(1)
#define VIDC_PCACHE_PREFETCH		BIT(3)
#define VIDC_PCACHE_PORT_B		BIT(4)
#define VIDC_PCACHE_HALT			BIT(12)
#define VIDC_PCACHE_IDLE			BIT(0)
#define VIDC_PCACHE_UNUSED		0xfffffff8
#define VIDC_PCACHE_SLOTS			19

/* Shared command memory fields use byte offsets, unlike buffer registers. */
#define VIDC_SHARED_VOP_TIMING		0x30
#define VIDC_VOP_TIMING_ENABLE		BIT(31)
#define VIDC_SHARED_PB_QP			0x70
#define VIDC_SHARED_INIT_RC		0x11c
#define VIDC_SHARED_DEC_LUMA_SIZE		0xb0
#define VIDC_SHARED_DEC_CHROMA_SIZE	0xbc
#define VIDC_SHARED_CONCEAL_COLOR		0xf0
#define VIDC_SHARED_CONCEAL_CONFIG	0x154
#define VIDC_SHARED_DEC_SEI		0x180
#define VIDC_SHARED_DEC_CROP_LR		0x20
#define VIDC_SHARED_DEC_CROP_TB		0x24
#define VIDC_SHARED_DEC_ALLOC_LUMA	0x64
#define VIDC_SHARED_DEC_ALLOC_CHROMA	0x68
#define VIDC_SHARED_DEC_ALLOC_MV		0x6c
#define VIDC_SHARED_DEC_START_BYTE	0x18
#define VIDC_SHARED_DEC_SET_TAG		0x04
#define VIDC_SHARED_DEC_TOP_TAG		0x08

#define VIDC_CMD_OPEN_CH			1
#define VIDC_CMD_CLOSE_CH			2
#define VIDC_CMD_SYS_INIT			3
#define VIDC_RET_OPEN_CH			1
#define VIDC_RET_CLOSE_CH			2
#define VIDC_RET_SEQ_DONE			4
#define VIDC_RET_FRAME_DONE		5
#define VIDC_RET_SYS_INIT			8
#define VIDC_RET_FW_STATUS		9
#define VIDC_RET_INIT_BUFFERS		15
#define VIDC_CODEC_H264_ENCODE		16
#define VIDC_CODEC_H264_DECODE		0
#define VIDC_CONTEXT_INITIALIZED		BIT(29)
#define VIDC_ENC_PCACHE_ENABLE		0
#define VIDC_DEC_PCACHE_DISABLE		3
#define VIDC_DEC_SEQ_HEADER		BIT(16)
#define VIDC_DEC_INIT_BUFFERS		(4 << 16)
#define VIDC_DEC_FRAME_DATA		(2 << 16)
#define VIDC_DEC_LAST_FRAME		(3 << 16)
#define VIDC_DEC_DISPLAY_ONLY		2
#define VIDC_DEC_DPB_EMPTY			3
#define VIDC_DEC_NOOP			4
#define VIDC_ENC_SEQ_HEADER		BIT(16)
#define VIDC_ENC_FRAME_DATA		(2 << 16)
#define VIDC_ENC_FRAME_I			1
#define VIDC_ENC_FRAME_P			2

struct vidc_picture {
	unsigned int index;
	bool force_keyframe;
	u16 delta;
	u32 size;
	u32 type;
	u32 count;
};

struct vidc_layout {
	u32 width, height, level;
	u32 luma[4], chroma[4];
	u32 recon_y_size, recon_c_size;
	u32 mv, colzero, md, pred, nbor, mbinfo;
	u32 work_end;
	u32 input_y, input_c, input_y_size, input_c_size;
	u32 stream, stream_size, end;
};

/*
 * Downstream ddl_get_yuv_buf_size() and ddl_calc_enc_hw_buffers_size().
 * Callers bound dimensions before calculating these offsets. Four tiled
 * reconstruction surfaces are kept and MB info is reserved even when
 * disabled.
 */
static void vidc_layout_init(struct vidc_layout *l, u32 width, u32 height)
{
	u32 mb_x = DIV_ROUND_UP(width, 16), mb_y = DIV_ROUND_UP(height, 16);
	u32 mbs = mb_x * mb_y;
	u32 y_size = ALIGN(ALIGN(width, 128) * ALIGN(height, 32), SZ_8K);
	u32 c_size = ALIGN(ALIGN(width, 128) * ALIGN(height / 2, 32), SZ_8K);
	u32 cursor = ALIGN(VIDC_ENC_STREAM_OFFSET + SZ_4K, SZ_8K);
	unsigned int i;

	*l = (struct vidc_layout) {
		.width = width,
		.height = height,
		.recon_y_size = y_size,
		.recon_c_size = c_size,
		/* Conservative 30-fps ceiling: 1.1 through 100 MBs,
		 * 1.3 through 396, 3.0 through 1350, 3.1 through 3600.
		 * Level 3.0 also limits either dimension to 113 macroblocks.
		 * 1920x1088 is 8160 MBs and 244800 MB/s, within level 4.0.
		 */
		.level = mbs <= 100 ? 11 : mbs <= 396 ? 13 :
			 mbs <= 1350 && max(mb_x, mb_y) <= 113 ? 30 :
			 mbs <= 3600 ? 31 : 40,
	};
	for (i = 0; i < ARRAY_SIZE(l->luma); i++) {
		l->luma[i] = cursor;
		cursor += y_size;
	}
	for (i = 0; i < ARRAY_SIZE(l->chroma); i++) {
		l->chroma[i] = cursor;
		cursor += c_size;
	}
	l->mv = cursor;
	cursor += ALIGN(2 * mb_x * 8, SZ_2K);
	l->colzero = cursor;
	cursor += ALIGN(DIV_ROUND_UP(mb_x * mb_y, 8) * 8, SZ_2K);
	l->md = cursor;
	cursor += ALIGN(mb_x * 48, SZ_2K);
	l->pred = cursor;
	cursor += SZ_16K;
	l->nbor = cursor;
	cursor += ALIGN(8 * 8 * mb_x, SZ_2K);
	l->mbinfo = cursor;
	cursor += ALIGN(mb_x * mb_y * 6 * 8, SZ_2K);
	l->work_end = cursor;
	l->input_y_size = ALIGN(width * height, SZ_2K);
	l->input_c_size = ALIGN(width * (height / 2), SZ_2K);
	l->input_y = ALIGN(cursor, SZ_8K);
	l->input_c = l->input_y + l->input_y_size;
	l->stream = l->input_c + l->input_c_size;
	/* Give compressed data twice the aligned raw size, at least 64 KiB. */
	l->stream_size = max_t(u32, SZ_64K,
			       ALIGN(2 * (l->input_y_size + l->input_c_size), SZ_4K));
	l->end = l->stream + l->stream_size;
}

struct vidc_enc_params {
	u32 qp_i;
	u32 qp_p;
	u32 gop_size;
	u32 bitrate;
	u32 fps;
	u32 level;
	bool frame_rc;
	bool nv21;
};

static const struct vidc_enc_params vidc_default_params = {
	.qp_i = VIDC_DEFAULT_QP,
	.qp_p = VIDC_DEFAULT_QP,
	.gop_size = VIDC_DEFAULT_GOP,
	.bitrate = VIDC_DEFAULT_BITRATE,
	.fps = VIDC_DEFAULT_FPS,
};

/* Exact frame intervals on the 30000 Hz VOP clock; keep 30 fps at index 0. */
static const u32 vidc_frame_rates[] = { 30, 25, 24, 15 };

struct vidc_session {
	struct vidc_layout layout;
	struct vidc_enc_params params;
	const struct firmware *fw;
	void *buffer;
	void *fw_buffer;
	dma_addr_t dma_addr;
	dma_addr_t fw_addr;
	size_t alloc_size;
	u32 dec_luma_max, dec_chroma_max, dec_mv_max, dec_guard;
	u32 dec_width, dec_height, dec_slots;
	u32 stream_dirty;	/* bytes of the stream buffer that may be non-zero */
	u32 dec_hold;		/* DPB slots the next command must not release */
	bool powered;
	bool pixel_cache;
};

struct vidc_ctx;

struct vidc_dec_info {
	u32 width;
	u32 height;
	u32 header_consumed;
	u32 dpb_count;
	u32 luma_size;
	u32 chroma_size;
	u32 mv_size;
	u32 crop_left, crop_right, crop_top, crop_bottom;
};

/* GPU and display importers need 32/64-byte aligned pitches. */
static u32 vidc_dec_stride(u32 width)
{
	return ALIGN(width, 64);
}

static u32 vidc_decoder_plane_size(u32 width, u32 height)
{
	return ALIGN(ALIGN(width, 128) * ALIGN(height, 32), SZ_8K);
}

/* Coded sizes are whole macroblocks; display sizes come from the crop rectangle. */
static bool vidc_decoder_geometry(u32 width, u32 height)
{
	return IS_ALIGNED(width, 16) && IS_ALIGNED(height, 16) &&
	       width >= VIDC_MIN_WIDTH && width <= VIDC_DEC_MAX_WIDTH &&
	       height >= VIDC_MIN_HEIGHT && height <= VIDC_DEC_MAX_HEIGHT;
}

static bool vidc_dec_has_crop(const struct vidc_dec_info *info)
{
	return info->crop_left || info->crop_right || info->crop_top || info->crop_bottom;
}

struct vidc_dec_result {
	u32 decoded_y, decoded_c;
	u32 display_y, display_c;
	u32 display_status, decode_status;
	u32 type, consumed, tag;
};

/*
 * Decoder jobs and their de-tile helpers run on a high priority unbound
 * workqueue. On the normal per-CPU queue a job could wait a whole scheduler
 * slice behind a busy browser thread (up to 11 ms between two pictures),
 * which costs real-time 720p60 its margin.
 */
static struct workqueue_struct *vidc_wq;

struct msm8960_vidc {
	struct device *dev;
	struct kref ref;
	struct v4l2_device v4l2;
	struct video_device *vdev;
	struct video_device *dec_vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex video_lock;
	struct vidc_ctx *owner;
	bool removing;
	void __iomem *base;
	struct clk *core_clk;
	struct mutex lock;
	struct completion response;
	u32 cmd;
	u32 args[4];
	int response_error;
	int irq;
	bool irq_enabled;
	bool system_sleep;
	u8 header[SZ_4K];
	size_t header_size;
};

static void vidc_dump(struct msm8960_vidc *vidc, const char *stage)
{
	dev_err(vidc->dev,
		"%s: reset=%#x fw=%#x hostcmd=%#x risccmd=%#x mc=%#x axi=%#x\n",
		stage, readl(vidc->base + VIDC_SW_RESET),
		readl(vidc->base + VIDC_FW_STATUS),
		readl(vidc->base + VIDC_HOST2RISC_CMD),
		readl(vidc->base + VIDC_RISC2HOST_CMD),
		readl(vidc->base + VIDC_MC_STATUS),
		readl(vidc->base + VIDC_AXI_STATUS));
	dev_err(vidc->dev,
		"%s: dram-a=%#x dram-b=%#x axi-ctrl=%#x error-a=%#x error-b=%#x\n",
		stage, readl(vidc->base + VIDC_DRAM_BASE_A),
		readl(vidc->base + VIDC_DRAM_BASE_B),
		readl(vidc->base + VIDC_AXI_CTRL),
		readl(vidc->base + VIDC_AXI_ERROR_A),
		readl(vidc->base + VIDC_AXI_ERROR_B));
}

static irqreturn_t vidc_irq_thread(int irq, void *data)
{
	struct msm8960_vidc *vidc = data;
	u32 cmd = readl(vidc->base + VIDC_RISC2HOST_CMD);
	u32 axi = readl(vidc->base + VIDC_AXI_STATUS);
	u32 ctrl;
	unsigned int i;

	if (axi & VIDC_AXI_ERRORS) {
		vidc->response_error = -EIO;
		vidc_dump(vidc, "AXI fault interrupt");
		/* Stop further firmware fetches before acknowledging the fault.
		 * Downstream holds the MGEN2AXI interrupt-clear bit for 20 ms.
		 */
		writel(0x3fe, vidc->base + VIDC_SW_RESET);
		ctrl = readl(vidc->base + VIDC_AXI_CTRL);
		writel(ctrl | VIDC_AXI_INTERRUPT_CLEAR, vidc->base + VIDC_AXI_CTRL);
		msleep(20);
		writel(ctrl & ~VIDC_AXI_INTERRUPT_CLEAR, vidc->base + VIDC_AXI_CTRL);
		writel(0, vidc->base + VIDC_RISC2HOST_CMD);
		writel(0, vidc->base + VIDC_INTERRUPT);
		complete(&vidc->response);
		return IRQ_HANDLED;
	}

	if (!cmd) {
		if (!(readl(vidc->base + VIDC_INTERRUPT) & BIT(0)))
			return IRQ_NONE;
		writel(0, vidc->base + VIDC_INTERRUPT);
		dev_warn_ratelimited(vidc->dev, "Interrupt without firmware response\n");
		return IRQ_HANDLED;
	}
	vidc->cmd = cmd;
	for (i = 0; i < ARRAY_SIZE(vidc->args); i++)
		vidc->args[i] = readl(vidc->base + VIDC_RISC2HOST_ARG(i));
	/* Firmware waits for the previous channel result to be consumed
	 * before publishing the next picture result. Clearing only the
	 * mailbox and interrupt leaves it polling the returned instance ID.
	 */
	if (cmd == VIDC_RET_SEQ_DONE || cmd == VIDC_RET_FRAME_DONE ||
	    cmd == VIDC_RET_INIT_BUFFERS)
		writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_RETURNED_INST_ID);
	writel(0, vidc->base + VIDC_RISC2HOST_CMD);
	writel(0, vidc->base + VIDC_INTERRUPT);
	complete(&vidc->response);
	return IRQ_HANDLED;
}

static int vidc_wait(struct msm8960_vidc *vidc, u32 expected)
{
	if (READ_ONCE(vidc->response_error))
		return READ_ONCE(vidc->response_error);

	if (!wait_for_completion_timeout(&vidc->response, msecs_to_jiffies(1000))) {
		if (READ_ONCE(vidc->response_error))
			return READ_ONCE(vidc->response_error);
		dev_err(vidc->dev, "Timed out waiting for firmware response %u\n",
			expected);
		vidc_dump(vidc, "mailbox timeout");
		return -ETIMEDOUT;
	}
	if (vidc->response_error)
		return vidc->response_error;

	/*
	 * Downstream treats both as recoverable per-input errors
	 * (VCD_ERR_IFRAME_EXPECTED, VCD_ERR_BITSTREAM_ERR). The first comes back
	 * as a frame response with an error status, the second as an error
	 * response.
	 */
	if (expected == VIDC_RET_FRAME_DONE) {
		u32 status = vidc->args[1] & 0xffff;

		if ((vidc->cmd == VIDC_RET_FRAME_DONE &&
		     status == VIDC_ERR_SYNC_POINT_NOT_RECEIVED) ||
		    (vidc->cmd == VIDC_RET_ERROR &&
		     status == VIDC_ERR_NON_FRAME_DATA_RECEIVED))
			return -ENODATA;
	}
	if (vidc->cmd != expected || (vidc->args[1] & 0xffff)) {
		dev_err(vidc->dev, "Unexpected firmware response %u (expected %u): %#x %#x %#x %#x\n",
			vidc->cmd, expected, vidc->args[0], vidc->args[1],
			vidc->args[2], vidc->args[3]);
		return -EIO;
	}
	return 0;
}

static int vidc_axi_halt(struct msm8960_vidc *vidc)
{
	u32 status;

	writel(VIDC_AXI_HALT, vidc->base + VIDC_AXI_CTRL);
	return readl_poll_timeout(vidc->base + VIDC_AXI_STATUS, status,
				 (status & VIDC_AXI_HALT_ACK) == VIDC_AXI_HALT_ACK,
				 10, 100000);
}

static int vidc_command(struct msm8960_vidc *vidc, u32 cmd, u32 expected,
			u32 arg0, u32 arg1, u32 arg2, u32 arg3)
{
	u32 value;
	int ret;

	if (READ_ONCE(vidc->response_error))
		return READ_ONCE(vidc->response_error);
	ret = readl_poll_timeout(vidc->base + VIDC_HOST2RISC_CMD, value,
				 !value, 10, 100000);
	if (ret) {
		vidc_dump(vidc, "host mailbox busy");
		return ret;
	}

	reinit_completion(&vidc->response);
	writel(arg0, vidc->base + VIDC_HOST2RISC_ARG(0));
	writel(arg1, vidc->base + VIDC_HOST2RISC_ARG(1));
	writel(arg2, vidc->base + VIDC_HOST2RISC_ARG(2));
	writel(arg3, vidc->base + VIDC_HOST2RISC_ARG(3));
	writel(cmd, vidc->base + VIDC_HOST2RISC_CMD);
	return vidc_wait(vidc, expected);
}

static void vidc_pixel_cache_start(struct msm8960_vidc *vidc)
{
	u32 value = readl(vidc->base + VIDC_PCACHE_RESET);

	writel(value | BIT(1), vidc->base + VIDC_PCACHE_RESET);
	value = readl(vidc->base + VIDC_PCACHE_RESET);
	writel(value & ~BIT(1), vidc->base + VIDC_PCACHE_RESET);
	/* Downstream: cache/prefetch on, port B, 1 KiB pages, statistics off. */
	writel(VIDC_PCACHE_ENABLE | VIDC_PCACHE_PREFETCH | VIDC_PCACHE_PORT_B,
	       vidc->base + VIDC_PCACHE_CONFIG);
}

static int vidc_pixel_cache_halt(struct msm8960_vidc *vidc)
{
	u32 value = readl(vidc->base + VIDC_PCACHE_CONFIG);

	writel(value | VIDC_PCACHE_HALT, vidc->base + VIDC_PCACHE_CONFIG);
	return readl_poll_timeout(vidc->base + VIDC_PCACHE_STATUS, value,
				 value & VIDC_PCACHE_IDLE, 10, 100000);
}

static void vidc_set_vop_time(void *fw_buffer, u16 delta)
{
	__le32 *shared = fw_buffer + VIDC_ENC_SHARED_OFFSET;
	u32 timing = VIDC_VOP_TIMING_ENABLE |
		     (VIDC_TIME_RESOLUTION << 16) | delta;

	shared[VIDC_SHARED_VOP_TIMING / sizeof(*shared)] = cpu_to_le32(timing);
}

static int vidc_encoder_header(struct msm8960_vidc *vidc, u32 instance,
			       struct vidc_session *session)
{
	static const u32 luma_regs[] = {
		VIDC_ENC_LUMA0, VIDC_ENC_LUMA1, VIDC_ENC_LUMA2, VIDC_ENC_LUMA3,
	};
	static const u32 chroma_regs[] = {
		VIDC_ENC_CHROMA0, VIDC_ENC_CHROMA1,
		VIDC_ENC_CHROMA2, VIDC_ENC_CHROMA3,
	};
	const struct vidc_layout *l = &session->layout;
	const struct vidc_enc_params *params = &session->params;
	static const u32 work_regs[] = {
		VIDC_ENC_MV, VIDC_ENC_COLZERO, VIDC_ENC_MD,
		VIDC_ENC_PRED, VIDC_ENC_NBOR, VIDC_ENC_MBINFO,
	};
	const u32 work_offsets[] = { l->mv, l->colzero, l->md, l->pred, l->nbor, l->mbinfo };
	void *fw_buffer = session->fw_buffer;
	__le32 *shared = fw_buffer + VIDC_ENC_SHARED_OFFSET;
	u32 size, level = max(params->level, params->frame_rc ? max(l->level, 30U) : l->level);
	u32 qp_i = params->frame_rc ? max(params->qp_i, 1U) : params->qp_i;
	unsigned int i;
	int ret;

	/* Constrained baseline, progressive, CAVLC, one reference,
	 * periodic IDRs, no B frames, slices, padding or metadata.
	 * RC uses at least level 3.0 for targets through 10 Mbit/s;
	 * the dimension-dependent minimum also covers the 30-fps ceiling.
	 * Userspace may select a higher supported level before starting.
	 */
	writel((level << 8) | 3, vidc->base + VIDC_ENC_PROFILE_LEVEL);
	writel(l->width, vidc->base + VIDC_ENC_WIDTH);
	writel(l->height, vidc->base + VIDC_ENC_HEIGHT);
	writel((51 << 8) | (params->frame_rc ? 1 : 0),
	       vidc->base + VIDC_ENC_QP_BOUNDS);
	writel(qp_i | (params->frame_rc ? VIDC_ENC_RC_FRAME_ENABLE : 0),
	       vidc->base + VIDC_ENC_RC);
	/* Downstream VBR_CFR reaction coefficient, with MB RC and skipping off. */
	writel(params->frame_rc ? params->fps * VIDC_RC_RATE_SCALE : 0,
	       vidc->base + VIDC_ENC_RC_FRAME_RATE);
	writel(params->frame_rc ? params->bitrate : 0, vidc->base + VIDC_ENC_BITRATE);
	writel(params->frame_rc ? 500 : 0, vidc->base + VIDC_ENC_RC_REACTION);
	shared[VIDC_SHARED_INIT_RC / sizeof(*shared)] =
		cpu_to_le32(params->frame_rc ? params->bitrate : 0);
	writel(0, vidc->base + VIDC_ENC_ENTROPY);
	writel(0, vidc->base + VIDC_ENC_LOOP_FILTER);
	writel(0, vidc->base + VIDC_ENC_ALPHA);
	writel(0, vidc->base + VIDC_ENC_BETA);
	writel(1 << 5, vidc->base + VIDC_ENC_REFERENCES);
	writel(0, vidc->base + VIDC_ENC_TRANSFORM8X8);
	writel(BIT(18) | params->gop_size, vidc->base + VIDC_ENC_PICTURE);
	writel(0, vidc->base + VIDC_ENC_INTRA_REFRESH);
	writel(0, vidc->base + VIDC_ENC_SLICE_MODE);
	writel(0, vidc->base + VIDC_ENC_SLICE_MB);
	writel(0, vidc->base + VIDC_ENC_SLICE_BITS);
	writel(0, vidc->base + VIDC_ENC_INPUT_FORMAT);
	writel(params->nv21, vidc->base + VIDC_ENC_NV21);
	writel(0, vidc->base + VIDC_ENC_PADDING);
	writel(0, vidc->base + VIDC_ENC_FIELD);
	shared[VIDC_SHARED_PB_QP / sizeof(*shared)] =
		cpu_to_le32(params->frame_rc ? 0 : (params->qp_p << 6) | params->qp_p);
	/* Downstream supplies VOP timing even for fixed-QP H.264 sessions. */
	vidc_set_vop_time(fw_buffer, 0);

	/* Four distinct tiled recon surfaces. Both DRAM bases are identical. */
	for (i = 0; i < ARRAY_SIZE(luma_regs); i++) {
		writel(l->luma[i] >> 11, vidc->base + luma_regs[i]);
		writel(l->chroma[i] >> 11,
		       vidc->base + chroma_regs[i]);
	}
	for (i = 0; i < ARRAY_SIZE(work_regs); i++)
		writel(work_offsets[i] >> 11, vidc->base + work_regs[i]);

	reinit_completion(&vidc->response);
	writel(0, vidc->base + VIDC_RISC2HOST_CMD);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_CH0_INST_ID);
	writel(VIDC_ENC_STREAM_OFFSET >> 11, vidc->base + VIDC_CH0_STREAM);
	writel(SZ_4K, vidc->base + VIDC_CH0_STREAM_SIZE);
	writel(VIDC_ENC_SHARED_OFFSET, vidc->base + VIDC_CH0_SHARED);
	writel(1, vidc->base + VIDC_CH0_CMD_SEQ);
	/* writel orders the shared-memory setup before the channel command. */
	writel(VIDC_ENC_SEQ_HEADER | instance, vidc->base + VIDC_CH0_INST_ID);
	ret = vidc_wait(vidc, VIDC_RET_SEQ_DONE);
	if (ret)
		return ret;
	if (vidc->args[0] != instance)
		return -EIO;
	size = readl(vidc->base + VIDC_ENC_HEADER_SIZE);
	if (!size || size > sizeof(vidc->header)) {
		dev_err(vidc->dev, "Invalid sequence header size %u\n", size);
		return -EOVERFLOW;
	}
	memcpy(vidc->header, fw_buffer + VIDC_ENC_STREAM_OFFSET, size);
	vidc->header_size = size;
	return 0;
}

static int vidc_encode_picture(struct msm8960_vidc *vidc, u32 instance,
			       struct vidc_session *session,
			       struct vidc_picture *picture)
{
	const struct vidc_layout *l = &session->layout;
	void *fw_buffer = session->fw_buffer;
	dma_addr_t fw_addr = session->fw_addr;
	u32 value, size, type, count, y_offset, c_offset;
	u32 input_y = l->input_y;
	u32 input_c = l->input_c;
	u32 luma, chroma;
	unsigned int i;
	int ret;

	vidc_set_vop_time(fw_buffer, picture->delta);
	/* With one reference and no B frames, downstream uses two recon
	 * surfaces and places the linear input in pixel-cache slot 2.
	 * Cache base registers take full IOVAs, not 2 KiB offsets.
	 */
	for (i = 0; i < VIDC_PCACHE_SLOTS; i++) {
		luma = VIDC_PCACHE_UNUSED;
		chroma = VIDC_PCACHE_UNUSED;
		if (i < 2) {
			chroma = fw_addr + l->chroma[i];
		} else if (i == 2) {
			luma = fw_addr + input_y;
			chroma = fw_addr + input_c;
		}
		writel(luma, vidc->base + VIDC_PCACHE_LUMA(i));
		writel(chroma, vidc->base + VIDC_PCACHE_CHROMA(i));
	}
	writel((l->height << 16) | l->width,
	       vidc->base + VIDC_PCACHE_FRAME_SIZE);
	/* Cache address matching covers each tiled recon plane in 8 KiB units. */
	writel(((l->recon_y_size / SZ_8K) << 8) | (l->recon_c_size / SZ_8K),
	       vidc->base + VIDC_PCACHE_FRAME_RANGE);
	value = readl(vidc->base + VIDC_PCACHE_CONFIG);
	writel(value | VIDC_PCACHE_TAG_CLEAR, vidc->base + VIDC_PCACHE_CONFIG);
	value = readl(vidc->base + VIDC_PCACHE_CONFIG);
	writel(value & ~VIDC_PCACHE_TAG_CLEAR, vidc->base + VIDC_PCACHE_CONFIG);

	reinit_completion(&vidc->response);
	writel(0, vidc->base + VIDC_RISC2HOST_CMD);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_CH0_INST_ID);
	writel(l->stream >> 11, vidc->base + VIDC_CH0_STREAM);
	writel(l->stream_size, vidc->base + VIDC_CH0_STREAM_SIZE);
	writel(input_y >> 11, vidc->base + VIDC_CH0_INPUT_Y);
	writel(input_c >> 11, vidc->base + VIDC_CH0_INPUT_C);
	/* Firmware selects the first GOP picture. Later explicit requests use
	 * downstream's intra_frame_insertion flag on that input buffer.
	 */
	writel(picture->index && picture->force_keyframe,
	       vidc->base + VIDC_CH0_INTRA);
	writel(VIDC_ENC_SHARED_OFFSET, vidc->base + VIDC_CH0_SHARED);
	writel(0, vidc->base + VIDC_CH0_INPUT_CTRL);
	writel(picture->index + 2, vidc->base + VIDC_CH0_CMD_SEQ);
	writel(VIDC_ENC_FRAME_DATA | instance, vidc->base + VIDC_CH0_INST_ID);
	ret = vidc_wait(vidc, VIDC_RET_FRAME_DONE);
	if (ret)
		return ret;
	if (vidc->args[0] != instance) {
		dev_err(vidc->dev, "FRAME_DONE instance %u does not match %u\n",
			vidc->args[0], instance);
		return -EIO;
	}
	size = readl(vidc->base + VIDC_ENC_HEADER_SIZE);
	type = readl(vidc->base + VIDC_ENC_FRAME_TYPE);
	count = readl(vidc->base + VIDC_ENC_PICTURE_COUNT);
	y_offset = readl(vidc->base + VIDC_ENC_RETURNED_Y) << 11;
	c_offset = readl(vidc->base + VIDC_ENC_RETURNED_C) << 11;
	if (!size || size > l->stream_size ||
	    (type != VIDC_ENC_FRAME_P && type != VIDC_ENC_FRAME_I) ||
	    (!picture->index && type != VIDC_ENC_FRAME_I) ||
	    y_offset != input_y || c_offset != input_c) {
		dev_err(vidc->dev,
			"Invalid FRAME_DONE: bytes=%u type=%u count=%u input Y=%#x C=%#x\n",
			size, type, count, y_offset, c_offset);
		return -EIO;
	}

	picture->size = size;
	picture->type = type;
	picture->count = count;
	return 0;
}

static int vidc_open_channel(struct msm8960_vidc *vidc, u32 *id)
{
	u32 instance;
	int ret;

	/*
	 * The zeroed encoder context follows the full 1 MiB firmware region.
	 * OPEN_CH takes its offset from DRAM base A in 2 KiB units, and its
	 * size in bytes. OPEN_CH itself does not use shared command memory.
	 */
	ret = vidc_command(vidc, VIDC_CMD_OPEN_CH, VIDC_RET_OPEN_CH,
			   VIDC_CODEC_H264_ENCODE | VIDC_CONTEXT_INITIALIZED,
			   VIDC_ENC_PCACHE_ENABLE, VIDC_FW_SIZE >> 11,
			   VIDC_ENC_CONTEXT_SIZE);
	if (ret)
		return ret;
	instance = vidc->args[0];
	if (instance >= VIDC_INVALID_INST_ID) {
		dev_err(vidc->dev, "Invalid encoder instance ID %#x\n", instance);
		return -EIO;
	}
	*id = instance;
	return 0;
}

static int vidc_close_channel(struct msm8960_vidc *vidc, u32 instance)
{
	int ret;

	ret = vidc_command(vidc, VIDC_CMD_CLOSE_CH, VIDC_RET_CLOSE_CH,
			   instance, 0, 0, 0);
	if (ret)
		return ret;
	if (vidc->args[0] != instance) {
		dev_err(vidc->dev, "CLOSE_CH returned instance %u, expected %u\n",
			vidc->args[0], instance);
		return -EIO;
	}
	return 0;
}

static int vidc_decoder_parse(struct msm8960_vidc *vidc, u32 instance,
			      struct vidc_session *session, const u8 *data, u32 size,
			      struct vidc_dec_info *info)
{
	__le32 *shared = session->fw_buffer + VIDC_DEC_SHARED_OFFSET;
	u32 width, height, dpb, consumed, display, decode, luma, chroma;
	int ret;

	if (!data || !size || size > VIDC_DEC_STREAM_SIZE)
		return -EINVAL;
	memset(session->fw_buffer + VIDC_DEC_STREAM_OFFSET, 0, VIDC_DEC_STREAM_SIZE);
	memcpy(session->fw_buffer + VIDC_DEC_STREAM_OFFSET, data, size);
	session->stream_dirty = size;
	/*
	 * Downstream defaults: black concealment, inter-slice MB copy,
	 * intra-slice color concealment, recovery-point SEI, no metadata.
	 */
	shared[VIDC_SHARED_CONCEAL_COLOR / sizeof(*shared)] = cpu_to_le32(0x1080);
	shared[VIDC_SHARED_CONCEAL_CONFIG / sizeof(*shared)] = cpu_to_le32(0xb);
	shared[VIDC_SHARED_DEC_SEI / sizeof(*shared)] = cpu_to_le32(1);
	writel(0, vidc->base + VIDC_ENC_LOOP_FILTER);
	writel(0, vidc->base + VIDC_DEC_CH0_HEIGHT);
	writel(0, vidc->base + VIDC_DEC_CH0_WIDTH);

	reinit_completion(&vidc->response);
	writel(0, vidc->base + VIDC_RISC2HOST_CMD);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_CH0_INST_ID);
	writel(VIDC_DEC_STREAM_OFFSET >> 11, vidc->base + VIDC_CH0_STREAM);
	writel(size, vidc->base + VIDC_DEC_CH0_STREAM_SIZE);
	writel(VIDC_DEC_DESC_OFFSET >> 11, vidc->base + VIDC_DEC_CH0_DESC);
	writel(VIDC_DEC_STREAM_SIZE, vidc->base + VIDC_DEC_CH0_CPB_SIZE);
	writel(VIDC_DEC_DESC_SIZE, vidc->base + VIDC_DEC_CH0_DESC_SIZE);
	writel(VIDC_DEC_SHARED_OFFSET, vidc->base + VIDC_CH0_SHARED);
	writel(0, vidc->base + VIDC_CH0_INPUT_CTRL);
	writel(1, vidc->base + VIDC_CH0_CMD_SEQ);
	/* Header parsing only: no DPB addresses or frame command are issued. */
	writel(VIDC_DEC_SEQ_HEADER | instance, vidc->base + VIDC_CH0_INST_ID);
	ret = vidc_wait(vidc, VIDC_RET_SEQ_DONE);

	width = readl(vidc->base + VIDC_DEC_WIDTH);
	height = readl(vidc->base + VIDC_DEC_HEIGHT);
	dpb = readl(vidc->base + VIDC_DEC_MIN_DPB);
	consumed = readl(vidc->base + VIDC_DEC_CONSUMED);
	display = readl(vidc->base + VIDC_DEC_DISPLAY_STATUS);
	decode = readl(vidc->base + VIDC_DEC_DECODE_STATUS);
	luma = le32_to_cpu(shared[VIDC_SHARED_DEC_LUMA_SIZE / sizeof(*shared)]);
	chroma = le32_to_cpu(shared[VIDC_SHARED_DEC_CHROMA_SIZE / sizeof(*shared)]);
	if (ret)
		return ret;
	if (vidc->args[0] != instance)
		return -EIO;
	if (!vidc_decoder_geometry(width, height) ||
	    width > session->dec_width || height > session->dec_height ||
	    !dpb || dpb > VIDC_DEC_MAX_DPB || consumed > size ||
	    (display & BIT(3)) || (decode & BIT(3))) {
		dev_err(vidc->dev,
			"Unexpected H.264 decoder sequence result: reserved %ux%u, %u slots\n",
			session->dec_width, session->dec_height, session->dec_slots);
		return -EIO;
	}
	if (dpb > session->dec_slots) {
		dev_err(vidc->dev, "Decoder needs %u DPBs but only %u are reserved\n",
			dpb, session->dec_slots);
		return -EOVERFLOW;
	}
	*info = (struct vidc_dec_info) { };
	if (display & BIT(6)) {
		u32 lr = le32_to_cpu(shared[VIDC_SHARED_DEC_CROP_LR / sizeof(*shared)]);
		u32 tb = le32_to_cpu(shared[VIDC_SHARED_DEC_CROP_TB / sizeof(*shared)]);

		info->crop_left = lr & 0xffff;
		info->crop_right = lr >> 16;
		info->crop_top = tb & 0xffff;
		info->crop_bottom = tb >> 16;
		if (info->crop_left + info->crop_right >= width ||
		    info->crop_top + info->crop_bottom >= height) {
			dev_err(vidc->dev, "Invalid decoder crop %u/%u/%u/%u for %ux%u\n",
				info->crop_left, info->crop_right, info->crop_top,
				info->crop_bottom, width, height);
			return -EIO;
		}
	}
	info->width = width;
	info->height = height;
	info->header_consumed = consumed;
	info->dpb_count = dpb;
	info->luma_size = luma;
	info->chroma_size = chroma;
	info->mv_size = vidc_decoder_plane_size(width, height / 4);

	return 0;
}

static int vidc_decoder_buffers(struct msm8960_vidc *vidc, u32 instance,
				struct vidc_session *session,
				const struct vidc_dec_info *info)
{
	__le32 *shared = session->fw_buffer + VIDC_DEC_SHARED_OFFSET;
	u8 *guard = session->fw_buffer + session->dec_guard;
	u32 cursor = VIDC_DEC_DPB_OFFSET;
	u32 luma, chroma, mv;
	unsigned int i;
	int ret;

	/* Use firmware plane sizes within the arena reserved for this session.
	 * Downstream H.264 MV storage uses tiled(width, height / 4).
	 */
	if (!vidc_decoder_geometry(info->width, info->height) ||
	    !info->dpb_count || info->dpb_count > VIDC_DEC_MAX_DPB ||
	    !info->luma_size || info->luma_size > session->dec_luma_max ||
	    !info->chroma_size || info->chroma_size > session->dec_chroma_max ||
	    !info->mv_size || info->mv_size > session->dec_mv_max ||
	    info->luma_size != vidc_decoder_plane_size(info->width, info->height) ||
	    info->chroma_size != vidc_decoder_plane_size(info->width, info->height / 2) ||
	    !IS_ALIGNED(info->luma_size, SZ_8K) ||
	    !IS_ALIGNED(info->chroma_size, SZ_8K) || !IS_ALIGNED(info->mv_size, SZ_8K) ||
	    cursor + info->dpb_count * (info->luma_size + info->chroma_size + info->mv_size) >
	    session->dec_guard) {
		dev_err(vidc->dev, "Decoder DPB requirements exceed session arena\n");
		return -EOVERFLOW;
	}

	memset(guard, 0xa5, SZ_8K);
	writel(VIDC_DEC_VERT_NBOR_OFFSET >> 11, vidc->base + VIDC_DEC_VERT_NBOR);
	writel(VIDC_DEC_NBOR_IP_OFFSET >> 11, vidc->base + VIDC_DEC_NBOR_IP);
	for (i = 0; i < info->dpb_count; i++) {
		luma = cursor;
		chroma = luma + info->luma_size;
		mv = chroma + info->chroma_size;
		cursor = mv + info->mv_size;
		memset(session->fw_buffer + luma, 16, info->luma_size);
		memset(session->fw_buffer + chroma, 128, info->chroma_size);
		writel(luma >> 11, vidc->base + VIDC_DEC_LUMA(i));
		writel(chroma >> 11, vidc->base + VIDC_DEC_CHROMA(i));
		writel(mv >> 11, vidc->base + VIDC_DEC_MV(i));
	}
	shared[VIDC_SHARED_DEC_ALLOC_LUMA / sizeof(*shared)] =
		cpu_to_le32(info->luma_size);
	shared[VIDC_SHARED_DEC_ALLOC_CHROMA / sizeof(*shared)] =
		cpu_to_le32(info->chroma_size);
	shared[VIDC_SHARED_DEC_ALLOC_MV / sizeof(*shared)] =
		cpu_to_le32(info->mv_size);

	reinit_completion(&vidc->response);
	writel(0, vidc->base + VIDC_RISC2HOST_CMD);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_CH0_INST_ID);
	writel(VIDC_DEC_SHARED_OFFSET, vidc->base + VIDC_CH0_SHARED);
	/* The existing hardware demux remains enabled, matching downstream. */
	writel(info->dpb_count, vidc->base + VIDC_CH0_INPUT_CTRL);
	writel(2, vidc->base + VIDC_CH0_CMD_SEQ);
	writel(VIDC_DEC_INIT_BUFFERS | instance, vidc->base + VIDC_CH0_INST_ID);
	ret = vidc_wait(vidc, VIDC_RET_INIT_BUFFERS);
	if (memchr_inv(guard, 0xa5, SZ_8K)) {
		dev_err(vidc->dev, "Decoder DMA guard was overwritten\n");
		return ret ? ret : -EOVERFLOW;
	}
	if (ret)
		return ret;
	if (vidc->args[0] != instance)
		return -EIO;
	return 0;
}

static int vidc_decoder_submit(struct msm8960_vidc *vidc, u32 instance,
			       struct vidc_session *session,
			       const struct vidc_dec_info *info, const u8 *data,
			       u32 size, u32 sequence, u32 tag, bool draining,
			       struct vidc_dec_result *result)
{
	__le32 *shared = session->fw_buffer + VIDC_DEC_SHARED_OFFSET;
	u32 command = draining ? VIDC_DEC_LAST_FRAME : VIDC_DEC_FRAME_DATA;
	int ret;

	memset(result, 0, sizeof(*result));
	if (!info->dpb_count || info->dpb_count > VIDC_DEC_MAX_DPB ||
	    (draining ? data || size : !data || !size || size > VIDC_DEC_STREAM_SIZE))
		return -EINVAL;
	if (!draining) {
		/*
		 * The firmware wants zeroes after the access unit. The buffer is
		 * uncached, so clear only what the previous unit dirtied instead
		 * of all 512 KiB.
		 */
		if (session->stream_dirty > size)
			memset(session->fw_buffer + VIDC_DEC_STREAM_OFFSET + size, 0,
			       session->stream_dirty - size);
		memcpy(session->fw_buffer + VIDC_DEC_STREAM_OFFSET, data, size);
		session->stream_dirty = size;
		shared[VIDC_SHARED_DEC_START_BYTE / sizeof(*shared)] = 0;
		shared[VIDC_SHARED_DEC_SET_TAG / sizeof(*shared)] = cpu_to_le32(tag);
	}
	reinit_completion(&vidc->response);
	writel(0, vidc->base + VIDC_RISC2HOST_CMD);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_CH0_INST_ID);
	writel(draining ? 0 : VIDC_DEC_STREAM_OFFSET >> 11, vidc->base + VIDC_CH0_STREAM);
	writel(size, vidc->base + VIDC_DEC_CH0_STREAM_SIZE);
	writel(draining ? 0 : VIDC_DEC_STREAM_SIZE, vidc->base + VIDC_DEC_CH0_CPB_SIZE);
	writel(VIDC_DEC_DESC_OFFSET >> 11, vidc->base + VIDC_DEC_CH0_DESC);
	writel(VIDC_DEC_DESC_SIZE, vidc->base + VIDC_DEC_CH0_DESC_SIZE);
	writel(GENMASK(info->dpb_count - 1, 0) & ~session->dec_hold,
	       vidc->base + VIDC_DEC_CH0_RELEASE);
	writel(VIDC_DEC_SHARED_OFFSET, vidc->base + VIDC_CH0_SHARED);
	writel(info->dpb_count, vidc->base + VIDC_CH0_INPUT_CTRL);
	writel(sequence, vidc->base + VIDC_CH0_CMD_SEQ);
	writel(command | instance, vidc->base + VIDC_CH0_INST_ID);
	ret = vidc_wait(vidc, VIDC_RET_FRAME_DONE);
	result->decoded_y = readl(vidc->base + VIDC_DEC_DECODE_Y);
	result->decoded_c = readl(vidc->base + VIDC_DEC_DECODE_C);
	result->display_y = readl(vidc->base + VIDC_DEC_DISPLAY_Y);
	result->display_c = readl(vidc->base + VIDC_DEC_DISPLAY_C);
	result->display_status = readl(vidc->base + VIDC_DEC_DISPLAY_STATUS);
	result->decode_status = readl(vidc->base + VIDC_DEC_DECODE_STATUS);
	result->type = readl(vidc->base + VIDC_DEC_FRAME_TYPE);
	result->consumed = readl(vidc->base + VIDC_DEC_CONSUMED);
	result->tag = le32_to_cpu(shared[VIDC_SHARED_DEC_TOP_TAG / sizeof(*shared)]);
	if (memchr_inv(session->fw_buffer + session->dec_guard, 0xa5, SZ_8K)) {
		dev_err(vidc->dev, "Decoder command DMA guard was overwritten\n");
		return ret ? ret : -EOVERFLOW;
	}
	if (ret)
		return ret;
	if (vidc->args[0] != instance || (!draining && result->consumed > size))
		return -EIO;
	return 0;
}

struct vidc_detile {
	const struct vidc_dec_info *info;
	const u8 *tiled;
	u8 *linear;
	u32 stride;
};

struct vidc_detile_work {
	struct work_struct work;
	const struct vidc_detile *job;
	unsigned int first, step;
};

/* Convert one row of 64x32 tiles; every row writes a disjoint output region. */
static void vidc_detile_row(const struct vidc_detile *job, u32 plane, u32 y)
{
	const struct vidc_dec_info *info = job->info;
	u32 cols = ALIGN(info->width, 128) / 64;
	u32 height = info->height >> plane;
	u32 rows = DIV_ROUND_UP(height, 32);
	u32 tiled_offset = plane ? info->luma_size : 0;
	u32 linear_offset = plane ? job->stride * info->height : 0;
	u32 x, row, tile;
	const u8 *src;
	u8 *dst;

	for (x = 0; x < DIV_ROUND_UP(info->width, 64); x++) {
		/* Alternating 2x2 Z and flipped-Z groups. */
		tile = (y / 2) * cols * 2 + (x / 2) * 4 + ((y ^ (x / 2)) & 1) * 2 + (x & 1);
		/* A final unpaired tile row uses plain horizontal order. */
		if ((rows & 1) && y == rows - 1)
			tile = y * cols + x;
		dst = job->linear + linear_offset + y * 32 * job->stride + x * 64;
		src = job->tiled + tiled_offset + tile * 2048;
		for (row = 0; row < min_t(u32, 32, height - y * 32); row++)
			memcpy(dst + row * job->stride, src + row * 64,
			       min_t(u32, 64, info->width - x * 64));
	}
}

/* Rows are numbered luma first, then chroma. */
static void vidc_detile_units(const struct vidc_detile *job, unsigned int first,
			      unsigned int step)
{
	u32 luma_rows = DIV_ROUND_UP(job->info->height, 32);
	u32 units = luma_rows + DIV_ROUND_UP(job->info->height >> 1, 32);
	u32 unit;

	for (unit = first; unit < units; unit += step) {
		if (unit < luma_rows)
			vidc_detile_row(job, 0, unit);
		else
			vidc_detile_row(job, 1, unit - luma_rows);
	}
}

static void vidc_detile_work_fn(struct work_struct *work)
{
	struct vidc_detile_work *w = container_of(work, struct vidc_detile_work, work);

	vidc_detile_units(w->job, w->first, w->step);
}

/*
 * The firmware planes sit in uncached memory, so reads dominate. Large
 * pictures are split across the online CPUs to overlap those reads.
 */
static int vidc_decoder_to_nv12(const struct vidc_dec_info *info,
				const u8 *tiled, u8 *linear, u32 stride)
{
	const struct vidc_detile job = {
		.info = info, .tiled = tiled, .linear = linear, .stride = stride,
	};
	struct vidc_detile_work works[VIDC_DETILE_THREADS - 1];
	unsigned int threads = 1, i;

	if (!vidc_decoder_geometry(info->width, info->height) ||
	    info->luma_size != vidc_decoder_plane_size(info->width, info->height) ||
	    info->chroma_size != vidc_decoder_plane_size(info->width, info->height / 2))
		return -EOPNOTSUPP;
	if (info->height >= VIDC_DETILE_MIN_HEIGHT)
		threads = clamp_t(unsigned int, num_online_cpus(), 1, VIDC_DETILE_THREADS);
	for (i = 1; i < threads; i++) {
		INIT_WORK_ONSTACK(&works[i - 1].work, vidc_detile_work_fn);
		works[i - 1].job = &job;
		works[i - 1].first = i;
		works[i - 1].step = threads;
		queue_work(vidc_wq, &works[i - 1].work);
	}
	vidc_detile_units(&job, 0, threads);
	for (i = 1; i < threads; i++) {
		flush_work(&works[i - 1].work);
		destroy_work_on_stack(&works[i - 1].work);
	}
	return 0;
}

static int vidc_start(struct msm8960_vidc *vidc, dma_addr_t fw_addr,
		      phys_addr_t expected_phys)
{
	phys_addr_t phys;
	u32 value = readl(vidc->base + VIDC_SW_RESET);
	int ret;

	/* Assert VI, RISC, then core/demux in the downstream order. */
	value &= ~BIT(3);
	writel(value, vidc->base + VIDC_SW_RESET);
	value &= ~BIT(0);
	writel(value, vidc->base + VIDC_SW_RESET);
	value &= ~(BIT(2) | BIT(4));
	writel(value, vidc->base + VIDC_SW_RESET);
	usleep_range(1000, 1500);
	writel(0, vidc->base + VIDC_SW_RESET);
	writel(0x3fe, vidc->base + VIDC_SW_RESET);

	writel(fw_addr, vidc->base + VIDC_DRAM_BASE_A);
	writel(fw_addr, vidc->base + VIDC_DRAM_BASE_B);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_RETURNED_INST_ID);
	writel(1, vidc->base + VIDC_AXI_READ_ORDER);
	writel(1, vidc->base + VIDC_AXI_WRITE_ORDER);
	ret = vidc_axi_halt(vidc);
	if (ret) {
		vidc_dump(vidc, "startup AXI halt timeout");
		return ret;
	}
	writel(VIDC_AXI_RESET, vidc->base + VIDC_AXI_CTRL);
	writel(0, vidc->base + VIDC_AXI_CTRL);
	writel(0x808, vidc->base + VIDC_AXI_BURST);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_CH0_INST_ID);
	writel(VIDC_INVALID_INST_ID, vidc->base + VIDC_CH1_INST_ID);
	writel(0, vidc->base + VIDC_HOST2RISC_CMD);
	writel(0, vidc->base + VIDC_RISC2HOST_CMD);
	writel(0, vidc->base + VIDC_INTERRUPT);
	phys = iommu_iova_to_phys(iommu_get_domain_for_dev(vidc->dev), fw_addr);
	if (phys != expected_phys) {
		dev_err(vidc->dev, "Firmware translation changed from %pa\n",
			&expected_phys);
		return -EFAULT;
	}
	vidc->response_error = 0;
	reinit_completion(&vidc->response);
	enable_irq(vidc->irq);
	vidc->irq_enabled = true;
	/* writel orders the coherent firmware copy before releasing the RISC. */
	writel(0x3ff, vidc->base + VIDC_SW_RESET);

	ret = vidc_wait(vidc, VIDC_RET_FW_STATUS);
	if (ret)
		return ret;

	ret = vidc_command(vidc, VIDC_CMD_SYS_INIT, VIDC_RET_SYS_INIT,
			   VIDC_GLOBAL_CONTEXT_SIZE, 0, 0, 0);
	if (ret)
		return ret;
	if (vidc->args[0] > VIDC_GLOBAL_CONTEXT_SIZE)
		return -ENOSPC;

	return 0;
}

static int vidc_set_core_rate(struct msm8960_vidc *vidc,
			      const struct vidc_session *session)
{
	unsigned long rate;
	u32 mbps;

	mbps = DIV_ROUND_UP(session->layout.width, 16) *
	       DIV_ROUND_UP(session->layout.height, 16) * session->params.fps;
	/*
	 * Downstream uses 48 MHz through 37900 MB/s, 133.33 MHz through
	 * 108000 MB/s and 200 MHz for the 244800 MB/s 1080p tier.
	 */
	if (mbps <= VIDC_LOW_RATE_MAX_MBPS)
		rate = 48000000;
	else if (mbps <= VIDC_HD_RATE_MAX_MBPS)
		rate = 133333333;
	else
		rate = 200000000;

	return clk_set_rate(vidc->core_clk, rate);
}

static int vidc_runtime_resume(struct device *dev)
{
	struct msm8960_vidc *vidc = dev_get_drvdata(dev);

	/*
	 * genpd has enabled the clocks and released external resets.
	 * Park the internal RISC before any firmware arena is installed.
	 */
	writel(0, vidc->base + VIDC_SW_RESET);
	readl(vidc->base + VIDC_SW_RESET);
	return 0;
}

static int vidc_runtime_suspend(struct device *dev)
{
	struct msm8960_vidc *vidc = dev_get_drvdata(dev);

	/*
	 * The owner must stop the RISC and synchronize the IRQ first.
	 * genpd releases the power resources after this callback returns.
	 */
	if (vidc->irq_enabled)
		return -EBUSY;
	return 0;
}

static int vidc_pm_prepare(struct device *dev)
{
	struct msm8960_vidc *vidc = dev_get_drvdata(dev);
	int ret;

	if (!mutex_trylock(&vidc->lock))
		return -EBUSY;
	if (vidc->owner || READ_ONCE(vidc->removing)) {
		mutex_unlock(&vidc->lock);
		return -EBUSY;
	}
	vidc->system_sleep = true;
	/*
	 * genpd otherwise restores even an idle domain during resume_noirq,
	 * when RPM's acknowledgment IRQ is disabled. Pin the idle codec now
	 * and let the provider reject power-off until complete has run.
	 */
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		vidc->system_sleep = false;
	mutex_unlock(&vidc->lock);
	return ret;
}

static void vidc_pm_complete(struct device *dev)
{
	struct msm8960_vidc *vidc = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&vidc->lock);
	if (vidc->system_sleep) {
		ret = pm_runtime_put_sync_suspend(dev);
		if (ret < 0)
			dev_err(dev, "Cannot release sleep power reference: %d\n", ret);
		vidc->system_sleep = false;
	}
	mutex_unlock(&vidc->lock);
}

static int vidc_session_begin(struct msm8960_vidc *vidc,
			      struct vidc_session *session, bool decoder,
			      const struct vidc_layout *layout,
			      const struct vidc_enc_params *params)
{
	phys_addr_t fw_phys;
	u32 dec_width, dec_height, dpb_size;
	size_t offset;
	int ret;

	session->layout = *layout;
	session->params = *params;
	ret = vidc_set_core_rate(vidc, session);
	if (ret)
		return ret;

	if (decoder) {
		/* The DPB arena is sized for the largest picture of the session. */
		dec_width = max_t(u32, ALIGN(layout->width, 16), VIDC_DEC_MIN_ARENA_WIDTH);
		dec_height = max_t(u32, ALIGN(layout->height, 16), VIDC_DEFAULT_HEIGHT);
		session->dec_width = dec_width;
		session->dec_height = dec_height;
		session->dec_luma_max = vidc_decoder_plane_size(dec_width, dec_height);
		session->dec_chroma_max = vidc_decoder_plane_size(dec_width, dec_height / 2);
		session->dec_mv_max = vidc_decoder_plane_size(dec_width, dec_height / 4);
		dpb_size = session->dec_luma_max + session->dec_chroma_max + session->dec_mv_max;
		session->dec_slots = clamp_t(u32, VIDC_DEC_DPB_BUDGET / dpb_size, 1,
					     VIDC_DEC_MAX_DPB);
		session->dec_guard = VIDC_DEC_DPB_OFFSET + session->dec_slots * dpb_size;
		session->alloc_size = session->dec_guard + SZ_8K + VIDC_FW_ALIGN;
	} else {
		session->alloc_size = layout->end + VIDC_FW_ALIGN;
	}

	ret = request_firmware(&session->fw, VIDC_FIRMWARE, vidc->dev);
	if (ret)
		return dev_err_probe(vidc->dev, ret, "Cannot load %s\n", VIDC_FIRMWARE);
	if (!session->fw->size || session->fw->size > VIDC_GLOBAL_CONTEXT_SIZE) {
		dev_err(vidc->dev, "Firmware size is outside the global context\n");
		return -EINVAL;
	}

	session->buffer = dma_alloc_coherent(vidc->dev, session->alloc_size,
					     &session->dma_addr, GFP_KERNEL);
	if (!session->buffer)
		return -ENOMEM;
	/* Keep IOVA zero unused and satisfy the codec's 128 KiB alignment. */
	session->fw_addr = ALIGN(session->dma_addr + 1, VIDC_FW_ALIGN);
	offset = session->fw_addr - session->dma_addr;
	session->fw_buffer = session->buffer + offset;
	memset(session->buffer, 0, session->alloc_size);
	memcpy(session->buffer + offset, session->fw->data, session->fw->size);
	fw_phys = iommu_iova_to_phys(iommu_get_domain_for_dev(vidc->dev), session->fw_addr);
	if (!fw_phys)
		return -EFAULT;

	ret = pm_runtime_resume_and_get(vidc->dev);
	if (ret)
		return ret;

	session->powered = true;
	ret = vidc_start(vidc, session->fw_addr, fw_phys);
	if (!ret && !decoder) {
		vidc_pixel_cache_start(vidc);
		session->pixel_cache = true;
	}
	return ret;
}

static int vidc_session_end(struct msm8960_vidc *vidc,
			    struct vidc_session *session)
{
	int ret = 0, err;

	if (!session->powered)
		goto free_buffer;
	/* Stop instruction fetch before draining AXI and freeing firmware. */
	writel(0x3fe, vidc->base + VIDC_SW_RESET);
	readl(vidc->base + VIDC_SW_RESET);
	if (vidc->irq_enabled) {
		disable_irq(vidc->irq);
		vidc->irq_enabled = false;
	}
	if (session->pixel_cache) {
		err = vidc_pixel_cache_halt(vidc);
		if (err) {
			dev_err(vidc->dev, "Pixel cache halt timed out\n");
			if (!ret)
				ret = err;
		}
	}
	err = vidc_axi_halt(vidc);
	if (err) {
		vidc_dump(vidc, "shutdown AXI halt timeout");
		if (!ret)
			ret = err;
	}
	writel(0, vidc->base + VIDC_SW_RESET);
	readl(vidc->base + VIDC_SW_RESET);

	err = pm_runtime_put_sync_suspend(vidc->dev);
	if (err < 0 && !ret)
		ret = err;
free_buffer:
	if (session->buffer)
		dma_free_coherent(vidc->dev, session->alloc_size, session->buffer,
				  session->dma_addr);
	release_firmware(session->fw);
	memset(session, 0, sizeof(*session));
	return ret;
}

/* Copied-input V4L2 codecs share one hardware owner. */
struct vidc_buffer {
	struct v4l2_m2m_buffer m2m;
	bool force_keyframe;
	bool cpu_access;
};

struct vidc_colorimetry {
	u32 colorspace;
	u32 ycbcr_enc;
	u32 quantization;
	u32 xfer_func;
};

struct vidc_dec_stamp {
	struct v4l2_timecode timecode;
	u64 timestamp;
	u32 tag, flags;
	bool valid;
};

static const struct vidc_colorimetry vidc_default_colorimetry = {
	.colorspace = V4L2_COLORSPACE_REC709,
	.ycbcr_enc = V4L2_YCBCR_ENC_709,
	.quantization = V4L2_QUANTIZATION_LIM_RANGE,
	.xfer_func = V4L2_XFER_FUNC_709,
};

struct vidc_ctx {
	struct v4l2_fh fh;
	struct v4l2_ctrl_handler controls;
	struct v4l2_ctrl *qp_i;
	struct v4l2_ctrl *qp_p;
	struct v4l2_ctrl *gop;
	struct v4l2_ctrl *frame_rc;
	struct v4l2_ctrl *bitrate;
	struct v4l2_ctrl *level;
	struct msm8960_vidc *vidc;
	struct work_struct work;
	spinlock_t state_lock;
	struct vidc_session session;
	struct vidc_layout layout;
	struct vidc_colorimetry colorimetry;
	u32 stride;
	u32 pixelformat;
	u32 fps;
	bool force_keyframe;
	u32 instance;
	unsigned int sequence;
	bool streaming[2];
	bool started;
	bool failed;
	bool decoder;
	struct vidc_dec_info dec_info;
	struct vidc_dec_stamp dec_stamps[VIDC_DEC_MAX_DPB];
	struct vb2_v4l2_buffer *dec_last_src;
	u32 dec_input, dec_source_sequence, dec_offset, dec_command, dec_drain_steps;
	u32 dec_noop_runs;
	bool dec_header, dec_stopping, dec_draining;
	bool dec_format_known;
	/* Output decoded pictures in decode order (V4L2_CID_MSM8960_VIDC_DECODE_ORDER). */
	bool dec_decode_order;
	/*
	 * Decode-order mode de-tiles the previous picture on a worker while the
	 * firmware decodes the next one. The slot being read is held back from
	 * the firmware (dec_hold) until the worker is done.
	 */
	struct work_struct dt_work;
	struct vb2_v4l2_buffer *dt_src, *dt_dst;
	const u8 *dt_pixels;
	u32 dt_type, dt_slot, dt_sequence;
	int dt_ret;
	bool dt_pending;
};

static struct vidc_ctx *vidc_file_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct vidc_ctx, fh);
}

#define VIDC_H264_LEVEL_MASK (BIT_ULL(V4L2_MPEG_VIDEO_H264_LEVEL_1_1) | \
			     BIT_ULL(V4L2_MPEG_VIDEO_H264_LEVEL_1_3) | \
			     BIT_ULL(V4L2_MPEG_VIDEO_H264_LEVEL_3_0) | \
			     BIT_ULL(V4L2_MPEG_VIDEO_H264_LEVEL_3_1) | \
			     BIT_ULL(V4L2_MPEG_VIDEO_H264_LEVEL_4_0))

static const u32 vidc_h264_levels[] = {
	[V4L2_MPEG_VIDEO_H264_LEVEL_1_1] = 11,
	[V4L2_MPEG_VIDEO_H264_LEVEL_1_3] = 13,
	[V4L2_MPEG_VIDEO_H264_LEVEL_3_0] = 30,
	[V4L2_MPEG_VIDEO_H264_LEVEL_3_1] = 31,
	[V4L2_MPEG_VIDEO_H264_LEVEL_4_0] = 40,
};

static enum v4l2_mpeg_video_h264_level
vidc_min_level(struct vidc_ctx *ctx, bool frame_rc)
{
	u32 level = frame_rc ? max(ctx->layout.level, 30U) : ctx->layout.level;
	enum v4l2_mpeg_video_h264_level value;

	switch (level) {
	case 11:
		value = V4L2_MPEG_VIDEO_H264_LEVEL_1_1;
		break;
	case 13:
		value = V4L2_MPEG_VIDEO_H264_LEVEL_1_3;
		break;
	case 30:
		value = V4L2_MPEG_VIDEO_H264_LEVEL_3_0;
		break;
	case 31:
		value = V4L2_MPEG_VIDEO_H264_LEVEL_3_1;
		break;
	default:
		value = V4L2_MPEG_VIDEO_H264_LEVEL_4_0;
		break;
	}
	return value;
}

/* Keep capability bounds stable; normalize requests to the session minimum. */
static int vidc_try_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vidc_ctx *ctx = container_of(ctrl->handler, struct vidc_ctx, controls);

	if (ctrl->id == V4L2_CID_MPEG_VIDEO_H264_LEVEL)
		ctrl->val = max(ctrl->val, (s32)vidc_min_level(ctx, ctx->frame_rc->cur.val));
	return 0;
}

/* Caller holds the control-handler lock; retain a selected higher level. */
static int vidc_update_level(struct vidc_ctx *ctx, bool frame_rc)
{
	s32 value = vidc_min_level(ctx, frame_rc);
	int ret;

	ret = __v4l2_ctrl_modify_range(ctx->level, V4L2_MPEG_VIDEO_H264_LEVEL_1_1,
				       V4L2_MPEG_VIDEO_H264_LEVEL_4_0,
				       ~VIDC_H264_LEVEL_MASK, value);
	if (ret)
		return ret;
	return __v4l2_ctrl_s_ctrl(ctx->level, max(ctx->level->cur.val, value));
}

static int vidc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vidc_ctx *ctx = container_of(ctrl->handler, struct vidc_ctx, controls);
	unsigned long flags;

	if (ctrl->id == V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME) {
		spin_lock_irqsave(&ctx->state_lock, flags);
		ctx->force_keyframe = true;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		return 0;
	}
	/* Header parameters stay fixed until CAPTURE stops the session. */
	if (READ_ONCE(ctx->started))
		return -EBUSY;
	if (ctrl->id == V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE)
		return vidc_update_level(ctx, ctrl->val);
	return 0;
}

static const struct v4l2_ctrl_ops vidc_ctrl_ops = {
	.try_ctrl = vidc_try_ctrl,
	.s_ctrl = vidc_s_ctrl,
};

static int vidc_controls_init(struct vidc_ctx *ctx)
{
	const struct v4l2_ctrl_config level = {
		.ops = &vidc_ctrl_ops,
		.id = V4L2_CID_MPEG_VIDEO_H264_LEVEL,
		.min = V4L2_MPEG_VIDEO_H264_LEVEL_1_1,
		.max = V4L2_MPEG_VIDEO_H264_LEVEL_4_0,
		.def = V4L2_MPEG_VIDEO_H264_LEVEL_1_1,
		.menu_skip_mask = ~VIDC_H264_LEVEL_MASK,
	};
	struct v4l2_ctrl_handler *handler = &ctx->controls;
	struct v4l2_ctrl *ctrl;
	int ret;

	ret = v4l2_ctrl_handler_init(handler, 10);
	if (ret)
		return ret;
	ctx->qp_i = v4l2_ctrl_new_std(handler, &vidc_ctrl_ops,
				      V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP,
				      0, 51, 1, VIDC_DEFAULT_QP);
	ctx->qp_p = v4l2_ctrl_new_std(handler, &vidc_ctrl_ops,
				      V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP,
				      0, 51, 1, VIDC_DEFAULT_QP);
	ctx->gop = v4l2_ctrl_new_std(handler, &vidc_ctrl_ops,
				     V4L2_CID_MPEG_VIDEO_GOP_SIZE,
				     0, 65535, 1, VIDC_DEFAULT_GOP);
	v4l2_ctrl_new_std(handler, &vidc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
	ctrl = v4l2_ctrl_new_std(handler, NULL,
				 V4L2_CID_MPEG_VIDEO_B_FRAMES, 0, 0, 1, 0);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctx->frame_rc = v4l2_ctrl_new_std(handler, &vidc_ctrl_ops,
					  V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 0, 1, 1, 0);
	ctx->bitrate = v4l2_ctrl_new_std(handler, &vidc_ctrl_ops,
					 V4L2_CID_MPEG_VIDEO_BITRATE,
					 VIDC_MIN_BITRATE, VIDC_MAX_BITRATE, 1,
					 VIDC_DEFAULT_BITRATE);
	ctrl = v4l2_ctrl_new_std_menu(handler, NULL,
				      V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
				      V4L2_MPEG_VIDEO_BITRATE_MODE_VBR, 0,
				      V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	/* Applications negotiate by selecting this single supported profile. */
	v4l2_ctrl_new_std_menu(handler, NULL,
			       V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			       V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE,
			       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE),
			       V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE);
	/* Advertise all supported levels before userspace sets the raw format. */
	ctx->level = v4l2_ctrl_new_custom(handler, &level, NULL);
	return handler->error;
}

/* The control handler has its own lock. Callbacks never take lock. */
static void vidc_controls_grab(struct vidc_ctx *ctx, bool grabbed)
{
	if (ctx->decoder)
		return;
	v4l2_ctrl_grab(ctx->qp_i, grabbed);
	v4l2_ctrl_grab(ctx->qp_p, grabbed);
	v4l2_ctrl_grab(ctx->gop, grabbed);
	v4l2_ctrl_grab(ctx->frame_rc, grabbed);
	v4l2_ctrl_grab(ctx->bitrate, grabbed);
	v4l2_ctrl_grab(ctx->level, grabbed);
}

static void vidc_eos(struct vidc_ctx *ctx)
{
	static const struct v4l2_event event = { .type = V4L2_EVENT_EOS };

	v4l2_event_queue_fh(&ctx->fh, &event);
}

static void vidc_return_buffers(struct vidc_ctx *ctx, enum v4l2_buf_type type,
				enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *buf;

	for (;;) {
		buf = V4L2_TYPE_IS_OUTPUT(type) ?
			v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
			v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!buf)
			break;
		v4l2_m2m_buf_done(buf, state);
	}
}

/* Caller holds the device lock; running jobs have completed before streamoff. */
static void vidc_dec_dt_wait(struct vidc_ctx *ctx);

static void vidc_ctx_end(struct vidc_ctx *ctx)
{
	struct msm8960_vidc *vidc = ctx->vidc;
	unsigned long flags;
	int ret = 0, err;

	if (!ctx->started)
		return;
	/* The firmware reads nothing after this, but the worker still owns buffers. */
	if (ctx->decoder)
		vidc_dec_dt_wait(ctx);
	if (!ctx->failed)
		ret = vidc_close_channel(vidc, ctx->instance);
	err = vidc_session_end(vidc, &ctx->session);
	if (!ret)
		ret = err;
	WRITE_ONCE(ctx->started, false);
	if (ctx->decoder) {
		ctx->dec_header = false;
		ctx->dec_stopping = false;
		ctx->dec_draining = false;
		ctx->dec_last_src = NULL;
	}
	vidc_controls_grab(ctx, false);
	spin_lock_irqsave(&ctx->state_lock, flags);
	ctx->force_keyframe = false;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	vidc->owner = NULL;
	if (ret)
		dev_err(vidc->dev, "%s session cleanup failed: %d\n",
			ctx->decoder ? "Decoder" : "Encoder", ret);
}

static unsigned int vidc_queue_size(struct vidc_ctx *ctx, enum v4l2_buf_type type)
{
	if (ctx->decoder)
		return V4L2_TYPE_IS_OUTPUT(type) ? VIDC_DEC_STREAM_SIZE :
		       vidc_dec_stride(ctx->layout.width) * ctx->layout.height * 3 / 2;
	return V4L2_TYPE_IS_OUTPUT(type) ?
	       ctx->stride * ctx->layout.height * 3 / 2 :
	       SZ_4K + ctx->layout.stream_size;
}

static void vidc_copy_input(struct vidc_ctx *ctx, const u8 *input)
{
	const struct vidc_layout *l = &ctx->session.layout;
	u8 *output = ctx->session.fw_buffer + l->input_y;
	unsigned int y;

	if (ctx->stride == l->width) {
		size_t y_size = l->width * l->height;

		memcpy(output, input, y_size);
		memcpy(ctx->session.fw_buffer + l->input_c, input + y_size, y_size / 2);
		return;
	}

	for (y = 0; y < l->height; y++)
		memcpy(output + y * l->width, input + y * ctx->stride, l->width);
	input += ctx->stride * l->height;
	output = ctx->session.fw_buffer + l->input_c;
	for (y = 0; y < l->height / 2; y++)
		memcpy(output + y * l->width, input + y * ctx->stride, l->width);
}

static int vidc_queue_setup(struct vb2_queue *q, unsigned int *nbufs,
			    unsigned int *nplanes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct vidc_ctx *ctx = vb2_get_drv_priv(q);
	unsigned int size = vidc_queue_size(ctx, q->type);

	if (*nplanes)
		return *nplanes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int vidc_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *buf = to_vb2_v4l2_buffer(vb);
	struct vidc_buffer *buffer = container_of(buf, struct vidc_buffer, m2m.vb);
	bool output = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type);
	struct vidc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	unsigned int size = vidc_queue_size(ctx, vb->vb2_queue->type);
	int ret;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	if (ctx->decoder && output) {
		if (!vb2_get_plane_payload(vb, 0) || vb2_get_plane_payload(vb, 0) > size)
			return -EINVAL;
		if (buf->field != V4L2_FIELD_ANY && buf->field != V4L2_FIELD_NONE)
			return -EINVAL;
		buf->field = V4L2_FIELD_NONE;
		return 0;
	}
	if (output) {
		if (vb2_get_plane_payload(vb, 0) < size)
			return -EINVAL;
		if (buf->field == V4L2_FIELD_ANY)
			buf->field = V4L2_FIELD_NONE;
		if (buf->field != V4L2_FIELD_NONE)
			return -EINVAL;
		if (vb->memory == VB2_MEMORY_DMABUF) {
			if (!vb2_plane_vaddr(vb, 0))
				return -EFAULT;
			/*
			 * Wait for implicit producers in the calling ioctl, before
			 * scheduling work or taking the device lock.
			 */
			ret = dma_buf_begin_cpu_access(vb->planes[0].dbuf, DMA_FROM_DEVICE);
			if (ret)
				return ret;
			buffer->cpu_access = true;
		}
	} else {
		vb2_set_plane_payload(vb, 0, 0);
		buf->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
				V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	}
	return 0;
}

static int vidc_end_cpu_access(struct vb2_buffer *vb)
{
	struct vidc_buffer *buffer = container_of(to_vb2_v4l2_buffer(vb),
						struct vidc_buffer, m2m.vb);
	struct vidc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	int ret;

	if (!buffer->cpu_access)
		return 0;
	buffer->cpu_access = false;
	ret = dma_buf_end_cpu_access(vb->planes[0].dbuf, DMA_FROM_DEVICE);
	if (ret)
		dev_err(ctx->vidc->dev, "DMA-BUF CPU access completion failed: %d\n", ret);
	return ret;
}

static int vidc_prepare_input(struct vidc_ctx *ctx, struct vb2_buffer *vb)
{
	const void *input = vb2_plane_vaddr(vb, 0);

	if (!input)
		return -EFAULT;
	vidc_copy_input(ctx, input);
	return vidc_end_cpu_access(vb);
}

static void vidc_buf_finish(struct vb2_buffer *vb)
{
	/* Also covers cancellation and PREPARE_BUF without a later QBUF. */
	vidc_end_cpu_access(vb);
}

static void vidc_buf_queue(struct vb2_buffer *vb)
{
	struct vidc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *buf = to_vb2_v4l2_buffer(vb);
	unsigned long flags;

	spin_lock_irqsave(&ctx->state_lock, flags);
	if (V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type) &&
	    vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx)) {
		vb2_set_plane_payload(vb, 0, 0);
		buf->field = V4L2_FIELD_NONE;
		buf->sequence = ctx->sequence;
		v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, buf);
		vidc_eos(ctx);
	} else {
		v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, buf);
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

static int vidc_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vidc_ctx *ctx = vb2_get_drv_priv(q);
	struct msm8960_vidc *vidc = ctx->vidc;
	struct vidc_enc_params params;
	unsigned int index = V4L2_TYPE_IS_OUTPUT(q->type);
	unsigned long flags;
	int ret = 0;

	ctx->streaming[index] = true;
	spin_lock_irqsave(&ctx->state_lock, flags);
	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, q);
	if (index) {
		v4l2_m2m_clear_state(ctx->fh.m2m_ctx);
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	if (!ctx->streaming[0] || !ctx->streaming[1] || ctx->started)
		return 0;

	mutex_lock(&vidc->lock);
	if (vidc->owner || vidc->system_sleep || READ_ONCE(vidc->removing)) {
		ret = -EBUSY;
		goto unlock;
	}
	vidc->owner = ctx;
	WRITE_ONCE(ctx->failed, false);
	ctx->sequence = 0;
	vidc->header_size = 0;
	v4l2_ctrl_lock(ctx->qp_i);
	params = (struct vidc_enc_params) {
		.qp_i = ctx->qp_i->cur.val,
		.qp_p = ctx->qp_p->cur.val,
		.gop_size = ctx->gop->cur.val,
		.bitrate = ctx->bitrate->cur.val,
		.fps = ctx->fps,
		.level = vidc_h264_levels[ctx->level->cur.val],
		.frame_rc = ctx->frame_rc->cur.val,
		.nv21 = ctx->pixelformat == V4L2_PIX_FMT_NV21,
	};
	v4l2_ctrl_unlock(ctx->qp_i);
	ret = vidc_session_begin(vidc, &ctx->session, false, &ctx->layout, &params);
	if (!ret)
		ret = vidc_open_channel(vidc, &ctx->instance);
	if (!ret)
		ret = vidc_encoder_header(vidc, ctx->instance, &ctx->session);
	if (ret) {
		vidc_session_end(vidc, &ctx->session);
		goto release_owner;
	}
	WRITE_ONCE(ctx->started, true);
	vidc_controls_grab(ctx, true);
	goto unlock;

release_owner:
	vidc->owner = NULL;
unlock:
	mutex_unlock(&vidc->lock);
	if (ret) {
		ctx->streaming[index] = false;
		vidc_return_buffers(ctx, q->type, VB2_BUF_STATE_QUEUED);
	}
	return ret;
}

static void vidc_stop_streaming(struct vb2_queue *q)
{
	struct vidc_ctx *ctx = vb2_get_drv_priv(q);
	unsigned long flags;
	bool stopped;

	/* mem2mem has canceled this context's job. Wait for the bounded
	 * worker to return completely before changing its session or queues.
	 */
	flush_work(&ctx->work);
	ctx->streaming[V4L2_TYPE_IS_OUTPUT(q->type)] = false;
	mutex_lock(&ctx->vidc->lock);
	if (V4L2_TYPE_IS_CAPTURE(q->type) || !ctx->streaming[0])
		vidc_ctx_end(ctx);
	mutex_unlock(&ctx->vidc->lock);
	vidc_return_buffers(ctx, q->type, VB2_BUF_STATE_ERROR);
	spin_lock_irqsave(&ctx->state_lock, flags);
	ctx->force_keyframe = false;
	stopped = v4l2_m2m_has_stopped(ctx->fh.m2m_ctx);
	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, q);
	if (!stopped && v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		vidc_eos(ctx);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

/* Decoder queues own CPU storage; firmware retains its internal tiled DPBs. */
static int vidc_dec_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vidc_ctx *ctx = vb2_get_drv_priv(q);
	struct msm8960_vidc *vidc = ctx->vidc;
	bool output = V4L2_TYPE_IS_OUTPUT(q->type);
	struct vidc_enc_params dec_params;
	int ret = 0;

	mutex_lock(&vidc->lock);
	if (!output) {
		/* A seek may rearm an existing capture pool before OUTPUT. */
		if (!ctx->dec_format_known || ctx->failed)
			ret = -EPIPE;
		goto unlock;
	}
	if (vidc->owner || vidc->system_sleep || READ_ONCE(vidc->removing)) {
		ret = -EBUSY;
		goto unlock;
	}
	vidc->owner = ctx;
	ctx->failed = false;
	ctx->sequence = 0;
	ctx->dec_input = 0;
	ctx->dec_source_sequence = 0;
	ctx->dec_offset = 0;
	ctx->dec_command = 3;
	ctx->dec_drain_steps = 0;
	ctx->dec_noop_runs = 0;
	ctx->dt_ret = 0;
	ctx->dt_pending = false;
	ctx->dec_header = false;
	ctx->dec_stopping = false;
	ctx->dec_draining = false;
	ctx->dec_last_src = NULL;
	memset(ctx->dec_stamps, 0, sizeof(ctx->dec_stamps));
	memset(&ctx->dec_info, 0, sizeof(ctx->dec_info));
	dec_params = vidc_default_params;
	dec_params.fps = VIDC_DEC_ASSUMED_FPS;
	ret = vidc_session_begin(vidc, &ctx->session, true, &ctx->layout, &dec_params);
	if (!ret)
		ret = vidc_command(vidc, VIDC_CMD_OPEN_CH, VIDC_RET_OPEN_CH,
				   VIDC_CODEC_H264_DECODE | VIDC_CONTEXT_INITIALIZED,
				   VIDC_DEC_PCACHE_DISABLE, VIDC_FW_SIZE >> 11,
				   VIDC_DEC_CONTEXT_SIZE);
	if (!ret && vidc->args[0] >= VIDC_INVALID_INST_ID)
		ret = -EIO;
	if (ret) {
		vidc_session_end(vidc, &ctx->session);
		vidc->owner = NULL;
		goto unlock;
	}
	ctx->instance = vidc->args[0];
	WRITE_ONCE(ctx->started, true);
	v4l2_m2m_clear_state(ctx->fh.m2m_ctx);
	vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
unlock:
	if (!ret)
		WRITE_ONCE(ctx->streaming[output], true);
	mutex_unlock(&vidc->lock);
	if (ret)
		vidc_return_buffers(ctx, q->type, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void vidc_dec_stop_streaming(struct vb2_queue *q)
{
	struct vidc_ctx *ctx = vb2_get_drv_priv(q);
	bool output = V4L2_TYPE_IS_OUTPUT(q->type);

	flush_work(&ctx->work);
	mutex_lock(&ctx->vidc->lock);
	WRITE_ONCE(ctx->streaming[output], false);
	vidc_ctx_end(ctx);
	if (output) {
		/* Drop old EOS state before the first post-seek OUTPUT QBUF. */
		v4l2_m2m_clear_state(ctx->fh.m2m_ctx);
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	} else if (ctx->streaming[1]) {
		/*
		 * CAPTURE-only cancellation in the middle of decoding still
		 * requires restarting OUTPUT. Reinitializing CAPTURE before the
		 * first picture, or after a drain delivered LAST, is the normal
		 * stateful-decoder flow that follows SOURCE_CHANGE.
		 */
		bool stopped = v4l2_m2m_has_stopped(ctx->fh.m2m_ctx);

		if (ctx->dec_input && !stopped) {
			WRITE_ONCE(ctx->failed, true);
			vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
		}
	}
	mutex_unlock(&ctx->vidc->lock);
	vidc_return_buffers(ctx, q->type, VB2_BUF_STATE_ERROR);
}

static int vidc_dec_surface(struct vidc_ctx *ctx, u32 y, u32 c, const u8 **pixels)
{
	const struct vidc_dec_info *info = &ctx->dec_info;
	u32 stride = info->luma_size + info->chroma_size + info->mv_size;
	u32 offset;
	unsigned int i;

	for (i = 0; i < info->dpb_count; i++) {
		offset = VIDC_DEC_DPB_OFFSET + i * stride;
		if (((u64)y << 11) == ctx->session.fw_addr + offset &&
		    ((u64)c << 11) == ctx->session.fw_addr + offset + info->luma_size) {
			*pixels = ctx->session.fw_buffer + offset;
			return 0;
		}
	}
	return -EIO;
}

/* Return a copied display picture, or an empty LAST buffer at DPB_EMPTY. */
static int vidc_dec_display(struct vidc_ctx *ctx, const struct vidc_dec_result *result)
{
	struct vb2_v4l2_buffer *dst;
	struct vidc_dec_stamp *stamp;
	const u8 *pixels;
	void *output;
	u32 status = result->display_status & 7;
	u32 size = vidc_dec_stride(ctx->dec_info.width) * ctx->dec_info.height * 3 / 2;
	bool empty = status == VIDC_DEC_DPB_EMPTY;
	int ret;

	/* Bit 6 flags the sequence crop; coding and resolution-change bits are errors. */
	if (result->display_status & (BIT(3) | GENMASK(5, 4)))
		return -EIO;
	if ((result->display_status & BIT(6)) && !vidc_dec_has_crop(&ctx->dec_info))
		return -EIO;
	if (status == VIDC_DEC_NOOP || (!ctx->dec_draining && status == 0))
		return 0;
	if (empty) {
		if (!ctx->dec_draining || ctx->sequence != ctx->dec_input)
			return -EIO;
	} else if (status != VIDC_DEC_DISPLAY_ONLY &&
		   (ctx->dec_draining || status != 1)) {
		return -EIO;
	}
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!dst || vb2_plane_size(&dst->vb2_buf, 0) < size)
		return -ENOSPC;
	dst->field = V4L2_FIELD_NONE;
	dst->sequence = ctx->sequence;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST | V4L2_BUF_FLAG_TIMECODE |
			V4L2_BUF_FLAG_TSTAMP_SRC_MASK);
	if (empty) {
		dst->vb2_buf.timestamp = 0;
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
		v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
		ctx->dec_draining = false;
		ctx->dec_stopping = false;
		vidc_eos(ctx);
		return 0;
	}
	/* Display order may differ from decode order for B pictures. */
	if (!result->tag || result->tag > ctx->dec_input || ctx->sequence >= ctx->dec_input) {
		dev_err(ctx->vidc->dev, "Invalid display tag %u: accepted=%u displayed=%u\n",
			result->tag, ctx->dec_input, ctx->sequence);
		return -EIO;
	}
	stamp = &ctx->dec_stamps[(result->tag - 1) % VIDC_DEC_MAX_DPB];
	if (!stamp->valid || stamp->tag != result->tag) {
		dev_err(ctx->vidc->dev, "Display tag %u has no outstanding source\n", result->tag);
		return -EIO;
	}
	ret = vidc_dec_surface(ctx, result->display_y, result->display_c, &pixels);
	if (ret)
		return ret;
	output = vb2_plane_vaddr(&dst->vb2_buf, 0);
	if (!output)
		return -EFAULT;
	ret = vidc_decoder_to_nv12(&ctx->dec_info, pixels, output,
				   vidc_dec_stride(ctx->dec_info.width));
	if (ret)
		return ret;
	dst->vb2_buf.timestamp = stamp->timestamp;
	dst->vb2_buf.copied_timestamp = true;
	dst->timecode = stamp->timecode;
	dst->flags |= stamp->flags;
	vb2_set_plane_payload(&dst->vb2_buf, 0, size);
	stamp->valid = false;
	ctx->sequence++;
	v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
	return 0;
}

/*
 * Decode-order output: return the picture the firmware just decoded for this
 * input in the CAPTURE buffer queued for it, with that input's timestamp.
 */
static void vidc_dec_source_done(struct vidc_ctx *ctx, struct vb2_v4l2_buffer *src)
{
	if (ctx->dec_stopping && ctx->dec_last_src == src) {
		ctx->dec_draining = true;
		ctx->dec_last_src = NULL;
	}
	ctx->dec_offset = 0;
	src->sequence = ctx->dec_source_sequence++;
	v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	v4l2_m2m_buf_done(src, VB2_BUF_STATE_DONE);
}

/* De-tile the held picture into its CAPTURE buffer and complete both buffers. */
static void vidc_dec_detile_work(struct work_struct *work)
{
	struct vidc_ctx *ctx = container_of(work, struct vidc_ctx, dt_work);
	struct vb2_v4l2_buffer *src = ctx->dt_src, *dst = ctx->dt_dst;
	u32 stride = vidc_dec_stride(ctx->dec_info.width);
	u32 size = stride * ctx->dec_info.height * 3 / 2;
	void *output = vb2_plane_vaddr(&dst->vb2_buf, 0);
	int ret = output ? 0 : -EFAULT;

	if (!ret)
		ret = vidc_decoder_to_nv12(&ctx->dec_info, ctx->dt_pixels, output, stride);
	if (ret) {
		ctx->dt_ret = ret;
		v4l2_m2m_buf_done(dst, VB2_BUF_STATE_ERROR);
		v4l2_m2m_buf_done(src, VB2_BUF_STATE_ERROR);
		return;
	}
	dst->field = V4L2_FIELD_NONE;
	dst->sequence = ctx->dt_sequence;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST | V4L2_BUF_FLAG_TIMECODE |
			V4L2_BUF_FLAG_TSTAMP_SRC_MASK);
	dst->flags |= src->flags & (V4L2_BUF_FLAG_TIMECODE | V4L2_BUF_FLAG_TSTAMP_SRC_MASK);
	dst->flags |= (ctx->dt_type & 7) == 1 ? V4L2_BUF_FLAG_KEYFRAME :
		      (ctx->dt_type & 7) == 2 ? V4L2_BUF_FLAG_PFRAME : V4L2_BUF_FLAG_BFRAME;
	dst->vb2_buf.timestamp = src->vb2_buf.timestamp;
	dst->vb2_buf.copied_timestamp = true;
	dst->timecode = src->timecode;
	vb2_set_plane_payload(&dst->vb2_buf, 0, size);
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
	v4l2_m2m_buf_done(src, VB2_BUF_STATE_DONE);
}

/* Wait for the previous picture's de-tile; its DPB slot is free afterwards. */
static void vidc_dec_dt_wait(struct vidc_ctx *ctx)
{
	if (!ctx->dt_pending)
		return;
	flush_work(&ctx->dt_work);
	ctx->dt_pending = false;
	ctx->session.dec_hold = 0;
}

/*
 * Decode-order output: take ownership of the picture's buffers, queue the
 * de-tile and return, so the next firmware command overlaps with it.
 */
static int vidc_dec_emit_async(struct vidc_ctx *ctx, struct vb2_v4l2_buffer *src,
			       const u8 *pixels, u32 type)
{
	u32 size = vidc_dec_stride(ctx->dec_info.width) * ctx->dec_info.height * 3 / 2;
	u32 dpb = ctx->dec_info.luma_size + ctx->dec_info.chroma_size + ctx->dec_info.mv_size;
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	if (!dst || vb2_plane_size(&dst->vb2_buf, 0) < size)
		return -ENOSPC;
	if (!vb2_plane_vaddr(&dst->vb2_buf, 0))
		return -EFAULT;
	/* The previous picture must be complete first: ordering and slot reuse. */
	vidc_dec_dt_wait(ctx);
	if (ctx->dt_ret)
		return ctx->dt_ret;
	ctx->dt_src = src;
	ctx->dt_dst = dst;
	ctx->dt_pixels = pixels;
	ctx->dt_type = type;
	ctx->dt_slot = (pixels - (const u8 *)ctx->session.fw_buffer - VIDC_DEC_DPB_OFFSET) / dpb;
	ctx->dt_sequence = ctx->sequence++;
	ctx->dec_input++;
	if (ctx->dec_stopping && ctx->dec_last_src == src) {
		ctx->dec_draining = true;
		ctx->dec_last_src = NULL;
	}
	ctx->dec_offset = 0;
	src->sequence = ctx->dec_source_sequence++;
	v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	ctx->dt_pending = true;
	queue_work(vidc_wq, &ctx->dt_work);
	return 0;
}

/*
 * The firmware cannot decode until the stream shows an IDR picture or a
 * recovery point (a decoder started at a non-IDR keyframe, or after a seek).
 * Return a black picture for the input so the client keeps going and the
 * session stays alive until the next IDR, as downstream does.
 */
static int vidc_dec_emit_skipped(struct vidc_ctx *ctx, struct vb2_v4l2_buffer *src)
{
	u32 stride = vidc_dec_stride(ctx->dec_info.width);
	u32 luma = stride * ctx->dec_info.height;
	u32 size = luma * 3 / 2;
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	u8 *output;

	if (!dst || vb2_plane_size(&dst->vb2_buf, 0) < size)
		return -ENOSPC;
	output = vb2_plane_vaddr(&dst->vb2_buf, 0);
	if (!output)
		return -EFAULT;
	/* Keep completion order: the previous picture must be returned first. */
	vidc_dec_dt_wait(ctx);
	if (ctx->dt_ret)
		return ctx->dt_ret;
	memset(output, 0x10, luma);
	memset(output + luma, 0x80, luma / 2);
	dst->field = V4L2_FIELD_NONE;
	dst->sequence = ctx->sequence++;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST | V4L2_BUF_FLAG_TIMECODE |
			V4L2_BUF_FLAG_TSTAMP_SRC_MASK);
	dst->flags |= (src->flags & (V4L2_BUF_FLAG_TIMECODE | V4L2_BUF_FLAG_TSTAMP_SRC_MASK)) |
		      V4L2_BUF_FLAG_PFRAME;
	dst->vb2_buf.timestamp = src->vb2_buf.timestamp;
	dst->vb2_buf.copied_timestamp = true;
	dst->timecode = src->timecode;
	vb2_set_plane_payload(&dst->vb2_buf, 0, size);
	ctx->dec_input++;
	if (ctx->dec_stopping && ctx->dec_last_src == src) {
		ctx->dec_draining = true;
		ctx->dec_last_src = NULL;
	}
	ctx->dec_offset = 0;
	src->sequence = ctx->dec_source_sequence++;
	v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
	v4l2_m2m_buf_done(src, VB2_BUF_STATE_DONE);
	return 0;
}

static void vidc_dec_device_work(struct work_struct *work)
{
	static const struct v4l2_event source_change = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};
	struct vidc_ctx *ctx = container_of(work, struct vidc_ctx, work);
	struct msm8960_vidc *vidc = ctx->vidc;
	struct vb2_v4l2_buffer *src;
	struct vidc_dec_result result;
	struct vidc_dec_stamp *stamp;
	const u8 *input, *pixels;
	u32 size, tag;
	int ret = -EIO;

	mutex_lock(&vidc->lock);
	if (!ctx->started || ctx->failed || READ_ONCE(vidc->removing))
		goto failed;
	if (ctx->dec_draining) {
		/* Every picture must be returned before the end marker. */
		vidc_dec_dt_wait(ctx);
		if (ctx->dt_ret) {
			ret = ctx->dt_ret;
			goto failed;
		}
		if (++ctx->dec_drain_steps > VIDC_DEC_MAX_DPB + 1) {
			ret = -ETIMEDOUT;
			goto failed;
		}
		ret = vidc_decoder_submit(vidc, ctx->instance, &ctx->session, &ctx->dec_info,
					  NULL, 0, ctx->dec_command++, 0, true, &result);
		/* Decode-order pictures were already returned; only the end marker remains. */
		if (!ret && (!ctx->dec_decode_order ||
			     (result.display_status & 7) == VIDC_DEC_DPB_EMPTY))
			ret = vidc_dec_display(ctx, &result);
		if (ret)
			goto failed;
		goto unlock;
	}
	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	if (!src)
		goto failed;
	input = vb2_plane_vaddr(&src->vb2_buf, 0);
	size = vb2_get_plane_payload(&src->vb2_buf, 0);
	if (!input || ctx->dec_offset >= size)
		goto failed;
	if (!ctx->dec_header) {
		bool known = ctx->dec_format_known;

		ret = vidc_decoder_parse(vidc, ctx->instance, &ctx->session, input, size,
					 &ctx->dec_info);
		if (ret)
			goto failed;
		/* Preserve the existing pool only for a fixed-format seek. */
		if (known && (ctx->dec_info.width != ctx->layout.width ||
			      ctx->dec_info.height != ctx->layout.height)) {
			ret = -EOPNOTSUPP;
			goto failed;
		}
		ret = vidc_decoder_buffers(vidc, ctx->instance, &ctx->session, &ctx->dec_info);
		if (ret)
			goto failed;
		vidc_layout_init(&ctx->layout, ctx->dec_info.width, ctx->dec_info.height);
		ctx->stride = ctx->dec_info.width;
		ctx->dec_offset = ctx->dec_info.header_consumed;
		ctx->dec_format_known = true;
		WRITE_ONCE(ctx->dec_header, true);
		if (ctx->dec_offset == size)
			vidc_dec_source_done(ctx, src);
		if (!known)
			v4l2_event_queue_fh(&ctx->fh, &source_change);
		goto unlock;
	}
	input += ctx->dec_offset;
	size -= ctx->dec_offset;
	if (ctx->dec_input == U32_MAX - 1) {
		ret = -EOVERFLOW;
		goto failed;
	}
	tag = ctx->dec_input + 1;
	stamp = &ctx->dec_stamps[ctx->dec_input % VIDC_DEC_MAX_DPB];
	if (stamp->valid) {
		ret = -ENOSPC;
		goto failed;
	}
	ctx->session.dec_hold = ctx->dt_pending ? BIT(ctx->dt_slot) : 0;
	ret = vidc_decoder_submit(vidc, ctx->instance, &ctx->session, &ctx->dec_info,
				  input, size, ctx->dec_command++, tag, false, &result);
	if (ret == -ENODATA) {
		/* No usable picture in this input (no sync point or no slice data). */
		if (ctx->dec_decode_order) {
			/* One picture per input: return a black one. */
			ret = vidc_dec_emit_skipped(ctx, src);
			if (ret)
				goto failed;
			goto unlock;
		}
		/* Display order: nothing is displayed for this input, just drop it. */
		ctx->dec_noop_runs = 0;
		ctx->dec_input++;
		vidc_dec_source_done(ctx, src);
		goto unlock;
	}
	if (ret)
		goto failed;
	/*
	 * With deeper reordering the firmware may display a held picture and
	 * leave the input unconsumed (decode NOOP, display DISPLAY_ONLY).
	 * Downstream reruns the same input after each such display. Keep the
	 * source buffer queued and let the next job resubmit it.
	 */
	if (!result.consumed && (result.decode_status & 7) == VIDC_DEC_NOOP &&
	    (result.display_status & 7) == VIDC_DEC_DISPLAY_ONLY) {
		if (++ctx->dec_noop_runs > VIDC_DEC_MAX_DPB) {
			dev_err(vidc->dev, "Decoder input %u made no progress after %u displays\n",
				ctx->dec_input, ctx->dec_noop_runs - 1);
			ret = -EIO;
			goto failed;
		}
		if (!ctx->dec_decode_order) {
			ret = vidc_dec_display(ctx, &result);
			if (ret)
				goto failed;
		}
		goto unlock;
	}
	ctx->dec_noop_runs = 0;
	/* One complete access unit per OUTPUT buffer; reject unsupported output. */
	if (result.consumed != size || (result.decode_status & 7) > 1 ||
	    (result.decode_status & VIDC_DEC_DECODE_UNSUPPORTED) ||
	    ((result.type & 7) < 1 || (result.type & 7) > 3)) {
		dev_err(vidc->dev,
			"Unsupported decoder result: input=%u consumed=%u/%u type=%#x decode=%#x display=%#x\n",
			ctx->dec_input, result.consumed, size, result.type,
			result.decode_status, result.display_status);
		ret = -EOPNOTSUPP;
		goto failed;
	}
	ret = vidc_dec_surface(ctx, result.decoded_y, result.decoded_c, &pixels);
	if (ret)
		goto failed;
	if (ctx->dec_decode_order) {
		ret = vidc_dec_emit_async(ctx, src, pixels, result.type);
		if (ret)
			goto failed;
		goto unlock;
	}
	stamp->timestamp = src->vb2_buf.timestamp;
	stamp->timecode = src->timecode;
	stamp->tag = tag;
	stamp->flags = src->flags & (V4L2_BUF_FLAG_TIMECODE | V4L2_BUF_FLAG_TSTAMP_SRC_MASK);
	stamp->flags |= (result.type & 7) == 1 ? V4L2_BUF_FLAG_KEYFRAME :
			(result.type & 7) == 2 ? V4L2_BUF_FLAG_PFRAME : V4L2_BUF_FLAG_BFRAME;
	stamp->valid = true;
	ctx->dec_input++;
	ret = vidc_dec_display(ctx, &result);
	if (ret)
		goto failed;
	vidc_dec_source_done(ctx, src);
	goto unlock;

failed:
	dev_err(vidc->dev, "V4L2 decoder input %u failed: %d\n", ctx->dec_input, ret);
	WRITE_ONCE(ctx->failed, true);
	vidc_ctx_end(ctx);
	vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
	vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	vidc_return_buffers(ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT, VB2_BUF_STATE_ERROR);
	vidc_return_buffers(ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE, VB2_BUF_STATE_ERROR);
unlock:
	mutex_unlock(&vidc->lock);
	v4l2_m2m_job_finish(vidc->m2m_dev, ctx->fh.m2m_ctx);
}

static const struct vb2_ops vidc_dec_queue_ops = {
	.queue_setup = vidc_queue_setup,
	.buf_prepare = vidc_buf_prepare,
	.buf_queue = vidc_buf_queue,
	.start_streaming = vidc_dec_start_streaming,
	.stop_streaming = vidc_dec_stop_streaming,
};

static const struct vb2_ops vidc_queue_ops = {
	.queue_setup = vidc_queue_setup,
	.buf_prepare = vidc_buf_prepare,
	.buf_finish = vidc_buf_finish,
	.buf_queue = vidc_buf_queue,
	.start_streaming = vidc_start_streaming,
	.stop_streaming = vidc_stop_streaming,
};

static int vidc_queue_init(void *priv, struct vb2_queue *src,
			   struct vb2_queue *dst)
{
	struct vidc_ctx *ctx = priv;
	struct vb2_queue *queues[] = { src, dst };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(queues); i++) {
		struct vb2_queue *q = queues[i];

		q->type = i ? V4L2_BUF_TYPE_VIDEO_CAPTURE : V4L2_BUF_TYPE_VIDEO_OUTPUT;
		q->io_modes = VB2_MMAP | (i || ctx->decoder ? 0 : VB2_DMABUF);
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct vidc_buffer);
		q->ops = ctx->decoder ? &vidc_dec_queue_ops : &vidc_queue_ops;
		/* Decoder pictures are exported as DMA-BUFs; the CPU only writes them. */
		if (i && ctx->decoder)
			q->mem_ops = &vb2_dma_contig_memops;
		else
			q->mem_ops = &vb2_vmalloc_memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->vidc->video_lock;
		q->dev = ctx->vidc->dev;
		q->max_num_buffers = 32;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static void vidc_device_work(struct work_struct *work)
{
	struct vidc_ctx *ctx = container_of(work, struct vidc_ctx, work);
	struct msm8960_vidc *vidc = ctx->vidc;
	struct vb2_v4l2_buffer *src, *dst;
	struct vidc_picture picture = { .index = ctx->sequence };
	struct vidc_buffer *buffer;
	enum vb2_buffer_state state = VB2_BUF_STATE_DONE;
	unsigned long flags;
	void *output;
	size_t size = 0;
	int ret = -EIO;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (WARN_ON(!src || !dst))
		goto finish;
	mutex_lock(&vidc->lock);
	buffer = container_of(src, struct vidc_buffer, m2m.vb);
	if (!ctx->started || ctx->failed || READ_ONCE(vidc->removing))
		goto failed;
	output = vb2_plane_vaddr(&dst->vb2_buf, 0);
	if (!output)
		goto failed;
	ret = vidc_prepare_input(ctx, &src->vb2_buf);
	if (ret)
		goto failed;
	picture.force_keyframe = buffer->force_keyframe;
	picture.delta = ctx->sequence ? VIDC_TIME_RESOLUTION / ctx->session.params.fps : 0;
	ret = vidc_encode_picture(vidc, ctx->instance, &ctx->session, &picture);
	if (ret)
		goto failed;
	if (!ctx->sequence) {
		memcpy(output, vidc->header, vidc->header_size);
		size = vidc->header_size;
	}
	memcpy(output + size, ctx->session.fw_buffer + ctx->session.layout.stream,
	       picture.size);
	size += picture.size;
	mutex_unlock(&vidc->lock);
	goto done;

failed:
	vidc_end_cpu_access(&src->vb2_buf);
	dev_err(vidc->dev, "V4L2 picture %u failed: %d\n", ctx->sequence, ret);
	WRITE_ONCE(ctx->failed, true);
	vidc_ctx_end(ctx);
	mutex_unlock(&vidc->lock);
	vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
	vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	state = VB2_BUF_STATE_ERROR;
done:
	spin_lock_irqsave(&ctx->state_lock, flags);
	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->sequence;
	dst->sequence = ctx->sequence++;
	dst->field = V4L2_FIELD_NONE;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	if (state == VB2_BUF_STATE_DONE)
		dst->flags |= picture.type == VIDC_ENC_FRAME_I ?
			      V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;
	vb2_set_plane_payload(&dst->vb2_buf, 0, size);
	if (state == VB2_BUF_STATE_DONE &&
	    v4l2_m2m_is_last_draining_src_buf(ctx->fh.m2m_ctx, src)) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
		vidc_eos(ctx);
	}
	v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	v4l2_m2m_buf_done(dst, state);
	v4l2_m2m_buf_done(src, state);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
finish:
	v4l2_m2m_job_finish(vidc->m2m_dev, ctx->fh.m2m_ctx);
}

static void vidc_device_run(void *priv)
{
	struct vidc_ctx *ctx = priv;

	queue_work(vidc_wq, &ctx->work);
}

static int vidc_job_ready(void *priv)
{
	struct vidc_ctx *ctx = priv;

	if (ctx->decoder) {
		if (!READ_ONCE(ctx->started) || READ_ONCE(ctx->failed) ||
		    READ_ONCE(ctx->vidc->removing))
			return 0;
		if (!READ_ONCE(ctx->dec_header))
			return v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) != 0;
		/* Hold pictures until userspace has seen SOURCE_CHANGE and rearmed CAPTURE. */
		if (v4l2_event_pending(&ctx->fh))
			return 0;
		return READ_ONCE(ctx->streaming[0]) &&
		       v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx) &&
		       (READ_ONCE(ctx->dec_draining) ||
			v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx));
	}
	return READ_ONCE(ctx->started) && !READ_ONCE(ctx->failed) &&
	       !READ_ONCE(ctx->vidc->removing);
}

static const struct v4l2_m2m_ops vidc_m2m_ops = {
	.device_run = vidc_device_run,
	.job_ready = vidc_job_ready,
};

static int vidc_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct msm8960_vidc *vidc = video_drvdata(file);

	strscpy(cap->driver, "msm8960-vidc", sizeof(cap->driver));
	strscpy(cap->card, video_devdata(file) == vidc->dec_vdev ?
		"APQ8064 VIDC H.264 decoder" : "APQ8064 VIDC H.264 encoder", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", dev_name(vidc->dev));
	return 0;
}

static int vidc_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	bool output = V4L2_TYPE_IS_OUTPUT(f->type);

	if (f->index > (output ? 1 : 0))
		return -EINVAL;
	f->pixelformat = output ? (f->index ? V4L2_PIX_FMT_NV21 : V4L2_PIX_FMT_NV12) :
				 V4L2_PIX_FMT_H264;
	f->flags = V4L2_TYPE_IS_CAPTURE(f->type) ? V4L2_FMT_FLAG_COMPRESSED : 0;
	return 0;
}

static struct vidc_colorimetry vidc_colorimetry(const struct v4l2_pix_format *pix)
{
	struct vidc_colorimetry color;

	color.colorspace = v4l2_is_colorspace_valid(pix->colorspace) ?
			   pix->colorspace : V4L2_COLORSPACE_REC709;
	color.ycbcr_enc = pix->ycbcr_enc;
	if (!color.ycbcr_enc || color.ycbcr_enc >= V4L2_YCBCR_ENC_LAST)
		color.ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(color.colorspace);
	color.quantization = pix->quantization;
	if (color.quantization != V4L2_QUANTIZATION_FULL_RANGE &&
	    color.quantization != V4L2_QUANTIZATION_LIM_RANGE)
		color.quantization =
			V4L2_MAP_QUANTIZATION_DEFAULT(false, color.colorspace, color.ycbcr_enc);
	color.xfer_func = v4l2_is_xfer_func_valid(pix->xfer_func) ?
			  pix->xfer_func : V4L2_MAP_XFER_FUNC_DEFAULT(color.colorspace);
	return color;
}

static void vidc_fill_format(struct v4l2_pix_format *pix, bool output,
			     const struct vidc_layout *l, u32 stride, u32 input_format,
			     const struct vidc_colorimetry *color)
{
	memset(pix, 0, sizeof(*pix));
	pix->width = l->width;
	pix->height = l->height;
	pix->pixelformat = output ? input_format : V4L2_PIX_FMT_H264;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = output ? stride : 0;
	pix->sizeimage = output ? stride * l->height * 3 / 2 :
				 SZ_4K + l->stream_size;
	/* Compression preserves the input samples; there is no color conversion. */
	pix->colorspace = color->colorspace;
	pix->ycbcr_enc = color->ycbcr_enc;
	pix->quantization = color->quantization;
	pix->xfer_func = color->xfer_func;
}

static int vidc_get_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	bool output = f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT;

	if (!output && f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	vidc_fill_format(&f->fmt.pix, output, &ctx->layout, ctx->stride,
			 ctx->pixelformat, &ctx->colorimetry);
	return 0;
}

static int vidc_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	struct vidc_layout l = ctx->layout;
	struct vidc_colorimetry color = ctx->colorimetry;
	struct v4l2_pix_format *pix = &f->fmt.pix;
	bool output = f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT;
	u32 width, height, stride = ctx->stride;
	u32 input_format = ctx->pixelformat;

	if (!output && f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	if (output) {
		color = vidc_colorimetry(pix);
		input_format = pix->pixelformat == V4L2_PIX_FMT_NV21 ?
			       V4L2_PIX_FMT_NV21 : V4L2_PIX_FMT_NV12;
		width = ALIGN(clamp_t(u32, pix->width, VIDC_MIN_WIDTH, VIDC_MAX_WIDTH), 16);
		height = ALIGN(clamp_t(u32, pix->height, VIDC_MIN_HEIGHT, VIDC_MAX_HEIGHT), 2);
		vidc_layout_init(&l, width, height);
		/* Userspace may pad rows; the worker packs them into the hardware
		 * stride (width aligned to 16) and its separately aligned planes.
		 */
		stride = ALIGN(clamp_t(u32, pix->bytesperline, width, VIDC_MAX_STRIDE), 16);
	}
	vidc_fill_format(pix, output, &l, stride, input_format, &color);
	return 0;
}

static int vidc_set_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	int ret;

	if (vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;
	ret = vidc_try_fmt(file, priv, f);
	if (ret)
		return ret;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		mutex_lock(ctx->controls.lock);
		vidc_layout_init(&ctx->layout, f->fmt.pix.width, f->fmt.pix.height);
		ctx->stride = f->fmt.pix.bytesperline;
		ctx->pixelformat = f->fmt.pix.pixelformat;
		ctx->colorimetry = vidc_colorimetry(&f->fmt.pix);
		ret = vidc_update_level(ctx, ctx->frame_rc->val);
		mutex_unlock(ctx->controls.lock);
	}
	return ret;
}

static int vidc_enum_framesizes(struct file *file, void *priv,
				struct v4l2_frmsizeenum *f)
{
	if (f->index || (f->pixel_format != V4L2_PIX_FMT_NV12 &&
			 f->pixel_format != V4L2_PIX_FMT_NV21 &&
			 f->pixel_format != V4L2_PIX_FMT_H264))
		return -EINVAL;
	f->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	f->stepwise.min_width = VIDC_MIN_WIDTH;
	f->stepwise.max_width = VIDC_MAX_WIDTH;
	f->stepwise.step_width = 16;
	f->stepwise.min_height = VIDC_MIN_HEIGHT;
	f->stepwise.max_height = VIDC_MAX_HEIGHT;
	f->stepwise.step_height = 2;
	return 0;
}

static int vidc_enum_frameintervals(struct file *file, void *priv,
				    struct v4l2_frmivalenum *f)
{
	if (f->index >= ARRAY_SIZE(vidc_frame_rates) ||
	    (f->pixel_format != V4L2_PIX_FMT_NV12 &&
	     f->pixel_format != V4L2_PIX_FMT_NV21 &&
	     f->pixel_format != V4L2_PIX_FMT_H264) ||
	    f->width < VIDC_MIN_WIDTH || f->width > VIDC_MAX_WIDTH ||
	    f->height < VIDC_MIN_HEIGHT || f->height > VIDC_MAX_HEIGHT ||
	    !IS_ALIGNED(f->width, 16) || !IS_ALIGNED(f->height, 2))
		return -EINVAL;
	f->type = V4L2_FRMIVAL_TYPE_DISCRETE;
	f->discrete.numerator = 1;
	f->discrete.denominator = vidc_frame_rates[f->index];
	return 0;
}

static int vidc_get_parm(struct file *file, void *priv, struct v4l2_streamparm *p)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);

	if (p->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	memset(&p->parm.output, 0, sizeof(p->parm.output));
	p->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	p->parm.output.timeperframe.numerator = 1;
	p->parm.output.timeperframe.denominator = ctx->fps;
	return 0;
}

static int vidc_set_parm(struct file *file, void *priv, struct v4l2_streamparm *p)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	struct v4l2_fract *tpf = &p->parm.output.timeperframe;
	u64 distance, scaled, best = U64_MAX;
	u32 fps = VIDC_DEFAULT_FPS;
	unsigned int i;

	if (p->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	/* OUTPUT streamoff retains the session and its timing parameters. */
	if (READ_ONCE(ctx->started))
		return -EBUSY;
	if (tpf->numerator && tpf->denominator) {
		for (i = 0; i < ARRAY_SIZE(vidc_frame_rates); i++) {
			/* Compare rates with a common denominator, without division
			 * or overflow from untrusted 32-bit rational components.
			 * An equal distance retains the higher, earlier-listed rate.
			 */
			scaled = (u64)tpf->numerator * vidc_frame_rates[i];
			distance = scaled > tpf->denominator ? scaled - tpf->denominator :
				   tpf->denominator - scaled;
			if (distance < best) {
				best = distance;
				fps = vidc_frame_rates[i];
			}
		}
	}
	ctx->fps = fps;
	return vidc_get_parm(file, priv, p);
}

static int vidc_encoder_cmd(struct file *file, void *priv, struct v4l2_encoder_cmd *cmd)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	unsigned long flags;
	bool stopped;
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, cmd);
	if (ret)
		return ret;
	if (!ctx->streaming[0] || !ctx->streaming[1])
		return 0;
	if (READ_ONCE(ctx->failed))
		return -EIO;
	spin_lock_irqsave(&ctx->state_lock, flags);
	stopped = v4l2_m2m_has_stopped(ctx->fh.m2m_ctx);
	ret = v4l2_m2m_encoder_cmd(file, ctx->fh.m2m_ctx, cmd);
	if (!ret && cmd->cmd == V4L2_ENC_CMD_STOP && !stopped &&
	    v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		vidc_eos(ctx);
	if (!ret && cmd->cmd == V4L2_ENC_CMD_START)
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	if (!ret)
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	return ret;
}

static int vidc_subscribe_event(struct v4l2_fh *fh,
				const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 1, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(fh, sub);
	default:
		return -EINVAL;
	}
}

static int vidc_qbuf(struct file *file, void *priv, struct v4l2_buffer *buf)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	struct vidc_buffer *buffer;
	struct vb2_buffer *vb;
	unsigned long flags;
	bool requested, previous;
	int ret;

	if (buf->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return v4l2_m2m_ioctl_qbuf(file, priv, buf);
	vb = vb2_get_buffer(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx), buf->index);
	if (!vb || READ_ONCE(vb->state) != VB2_BUF_STATE_DEQUEUED)
		return v4l2_m2m_ioctl_qbuf(file, priv, buf);
	buffer = container_of(to_vb2_v4l2_buffer(vb), struct vidc_buffer, m2m.vb);
	/* Tag at QBUF, including before STREAMON and after PREPARE_BUF.
	 * The generic helper may schedule a worker before returning.
	 */
	spin_lock_irqsave(&ctx->state_lock, flags);
	requested = ctx->force_keyframe;
	previous = buffer->force_keyframe;
	buffer->force_keyframe = requested;
	ctx->force_keyframe = false;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	ret = v4l2_m2m_ioctl_qbuf(file, priv, buf);
	if (ret) {
		spin_lock_irqsave(&ctx->state_lock, flags);
		buffer->force_keyframe = previous;
		ctx->force_keyframe |= requested;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
	}
	return ret;
}

static int vidc_dec_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_TYPE_IS_OUTPUT(f->type) ? V4L2_PIX_FMT_H264 : V4L2_PIX_FMT_NV12;
	/* The decoder raises SOURCE_CHANGE after header parsing, before CAPTURE setup. */
	f->flags = V4L2_TYPE_IS_OUTPUT(f->type) ?
		   V4L2_FMT_FLAG_COMPRESSED | V4L2_FMT_FLAG_DYN_RESOLUTION : 0;
	return 0;
}

static void vidc_dec_format(struct v4l2_format *f, u32 width, u32 height)
{
	bool output = V4L2_TYPE_IS_OUTPUT(f->type);
	struct v4l2_pix_format *pix = &f->fmt.pix;

	memset(pix, 0, sizeof(*pix));
	pix->width = width;
	pix->height = height;
	pix->pixelformat = output ? V4L2_PIX_FMT_H264 : V4L2_PIX_FMT_NV12;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = output ? 0 : vidc_dec_stride(width);
	pix->sizeimage = output ? VIDC_DEC_STREAM_SIZE :
			 vidc_dec_stride(width) * height * 3 / 2;
	pix->colorspace = V4L2_COLORSPACE_DEFAULT;
}

static int vidc_dec_get_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);

	if (f->type != V4L2_BUF_TYPE_VIDEO_OUTPUT && f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	mutex_lock(&ctx->vidc->lock);
	vidc_dec_format(f, ctx->layout.width, ctx->layout.height);
	mutex_unlock(&ctx->vidc->lock);
	return 0;
}

static int vidc_dec_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	u32 width, height;

	if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return vidc_dec_get_fmt(file, priv, f);
	if (f->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	/* The OUTPUT size only selects the DPB reservation; the stream header wins. */
	width = ALIGN(clamp_t(u32, f->fmt.pix.width, VIDC_MIN_WIDTH, VIDC_DEC_MAX_WIDTH), 2);
	height = ALIGN(clamp_t(u32, f->fmt.pix.height, VIDC_MIN_HEIGHT, VIDC_DEC_MAX_HEIGHT), 2);
	vidc_dec_format(f, width, height);
	return 0;
}

static int vidc_dec_set_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	int ret;

	if (f->type != V4L2_BUF_TYPE_VIDEO_OUTPUT && f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;
	if (V4L2_TYPE_IS_OUTPUT(f->type) &&
	    vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;
	ret = vidc_dec_try_fmt(file, priv, f);
	if (ret || !V4L2_TYPE_IS_OUTPUT(f->type))
		return ret;
	mutex_lock(&ctx->vidc->lock);
	vidc_layout_init(&ctx->layout, f->fmt.pix.width, f->fmt.pix.height);
	ctx->stride = f->fmt.pix.width;
	ctx->dec_format_known = false;
	mutex_unlock(&ctx->vidc->lock);
	return 0;
}

static int vidc_dec_reqbufs(struct file *file, void *priv, struct v4l2_requestbuffers *req)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_reqbufs(file, priv, req);
	if (!ret && req->type == V4L2_BUF_TYPE_VIDEO_OUTPUT && !req->count) {
		mutex_lock(&ctx->vidc->lock);
		ctx->dec_format_known = false;
		mutex_unlock(&ctx->vidc->lock);
	}
	return ret;
}

static int vidc_dec_enum_framesizes(struct file *file, void *priv,
				    struct v4l2_frmsizeenum *f)
{
	if (f->index ||
	    (f->pixel_format != V4L2_PIX_FMT_H264 && f->pixel_format != V4L2_PIX_FMT_NV12))
		return -EINVAL;
	f->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	f->stepwise.min_width = VIDC_MIN_WIDTH;
	f->stepwise.max_width = VIDC_DEC_MAX_WIDTH;
	f->stepwise.step_width = 2;
	f->stepwise.min_height = VIDC_MIN_HEIGHT;
	f->stepwise.max_height = VIDC_DEC_MAX_HEIGHT;
	f->stepwise.step_height = 2;
	return 0;
}

static int vidc_dec_get_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE ||
	    (s->target != V4L2_SEL_TGT_COMPOSE && s->target != V4L2_SEL_TGT_COMPOSE_DEFAULT &&
	     s->target != V4L2_SEL_TGT_COMPOSE_BOUNDS))
		return -EINVAL;
	mutex_lock(&ctx->vidc->lock);
	s->r = (struct v4l2_rect) { .width = ctx->layout.width, .height = ctx->layout.height };
	/* The buffer holds the coded size; the sequence crop is the visible rectangle. */
	if (s->target != V4L2_SEL_TGT_COMPOSE_BOUNDS && ctx->dec_format_known) {
		const struct vidc_dec_info *info = &ctx->dec_info;

		s->r.left = info->crop_left;
		s->r.top = info->crop_top;
		s->r.width = info->width - info->crop_left - info->crop_right;
		s->r.height = info->height - info->crop_top - info->crop_bottom;
	}
	mutex_unlock(&ctx->vidc->lock);
	return 0;
}

static int vidc_dec_cmd(struct file *file, void *priv, struct v4l2_decoder_cmd *cmd)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_decoder_cmd(file, priv, cmd);
	if (ret)
		return ret;
	mutex_lock(&ctx->vidc->lock);
	if (ctx->failed) {
		ret = -EIO;
	} else if (cmd->cmd == V4L2_DEC_CMD_START) {
		/* Initial adapter restarts through both queues after a complete drain. */
		if (v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
			ret = -EPIPE;
		else if (ctx->dec_stopping)
			ret = -EBUSY;
	} else if (ctx->started && ctx->dec_header) {
		if (ctx->dec_stopping) {
			ret = -EBUSY;
		} else if (!v4l2_m2m_has_stopped(ctx->fh.m2m_ctx)) {
			ctx->dec_stopping = true;
			ctx->dec_last_src = v4l2_m2m_last_src_buf(ctx->fh.m2m_ctx);
			ctx->dec_draining = !ctx->dec_last_src;
			ctx->dec_drain_steps = 0;
		}
	}
	mutex_unlock(&ctx->vidc->lock);
	if (!ret)
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	return ret;
}

static int vidc_dec_qbuf(struct file *file, void *priv, struct v4l2_buffer *buf)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	bool stopped;

	if (V4L2_TYPE_IS_OUTPUT(buf->type)) {
		mutex_lock(&ctx->vidc->lock);
		stopped = ctx->dec_stopping || v4l2_m2m_has_stopped(ctx->fh.m2m_ctx);
		mutex_unlock(&ctx->vidc->lock);
		if (stopped)
			return -EPIPE;
	}
	return v4l2_m2m_ioctl_qbuf(file, priv, buf);
}

static int vidc_dec_subscribe_event(struct v4l2_fh *fh,
				    const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_SOURCE_CHANGE)
		return v4l2_src_change_event_subscribe(fh, sub);
	return vidc_subscribe_event(fh, sub);
}

static const struct v4l2_ioctl_ops vidc_dec_ioctl_ops = {
	.vidioc_querycap = vidc_querycap,
	.vidioc_enum_fmt_vid_cap = vidc_dec_enum_fmt,
	.vidioc_enum_fmt_vid_out = vidc_dec_enum_fmt,
	.vidioc_g_fmt_vid_cap = vidc_dec_get_fmt,
	.vidioc_g_fmt_vid_out = vidc_dec_get_fmt,
	.vidioc_try_fmt_vid_cap = vidc_dec_try_fmt,
	.vidioc_try_fmt_vid_out = vidc_dec_try_fmt,
	.vidioc_s_fmt_vid_cap = vidc_dec_set_fmt,
	.vidioc_s_fmt_vid_out = vidc_dec_set_fmt,
	.vidioc_enum_framesizes = vidc_dec_enum_framesizes,
	.vidioc_g_selection = vidc_dec_get_selection,
	.vidioc_reqbufs = vidc_dec_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = vidc_dec_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_try_decoder_cmd,
	.vidioc_decoder_cmd = vidc_dec_cmd,
	.vidioc_subscribe_event = vidc_dec_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_ioctl_ops vidc_ioctl_ops = {
	.vidioc_querycap = vidc_querycap,
	.vidioc_enum_fmt_vid_cap = vidc_enum_fmt,
	.vidioc_enum_fmt_vid_out = vidc_enum_fmt,
	.vidioc_g_fmt_vid_cap = vidc_get_fmt,
	.vidioc_g_fmt_vid_out = vidc_get_fmt,
	.vidioc_try_fmt_vid_cap = vidc_try_fmt,
	.vidioc_try_fmt_vid_out = vidc_try_fmt,
	.vidioc_s_fmt_vid_cap = vidc_set_fmt,
	.vidioc_s_fmt_vid_out = vidc_set_fmt,
	.vidioc_enum_framesizes = vidc_enum_framesizes,
	.vidioc_enum_frameintervals = vidc_enum_frameintervals,
	.vidioc_g_parm = vidc_get_parm,
	.vidioc_s_parm = vidc_set_parm,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = vidc_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = vidc_encoder_cmd,
	.vidioc_subscribe_event = vidc_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int vidc_dec_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vidc_ctx *ctx = container_of(ctrl->handler, struct vidc_ctx, controls);

	if (ctrl->id != V4L2_CID_MSM8960_VIDC_DECODE_ORDER)
		return -EINVAL;
	/* Changing the output order mid-stream would reorder pictures already queued. */
	if (READ_ONCE(ctx->started))
		return -EBUSY;
	WRITE_ONCE(ctx->dec_decode_order, ctrl->val);
	return 0;
}

static const struct v4l2_ctrl_ops vidc_dec_ctrl_ops = {
	.s_ctrl = vidc_dec_s_ctrl,
};

static const struct v4l2_ctrl_config vidc_dec_order_config = {
	.ops = &vidc_dec_ctrl_ops,
	.id = V4L2_CID_MSM8960_VIDC_DECODE_ORDER,
	.name = "Decode Order Output",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.min = 0,
	.max = 1,
	.step = 1,
	.def = 0,
};

static int vidc_open(struct file *file)
{
	struct msm8960_vidc *vidc = video_drvdata(file);
	struct vidc_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->vidc = vidc;
	ctx->decoder = video_devdata(file) == vidc->dec_vdev;
	vidc_layout_init(&ctx->layout, VIDC_DEFAULT_WIDTH, VIDC_DEFAULT_HEIGHT);
	ctx->stride = VIDC_DEFAULT_WIDTH;
	ctx->pixelformat = V4L2_PIX_FMT_NV12;
	ctx->colorimetry = vidc_default_colorimetry;
	ctx->fps = VIDC_DEFAULT_FPS;
	INIT_WORK(&ctx->work, ctx->decoder ? vidc_dec_device_work : vidc_device_work);
	INIT_WORK(&ctx->dt_work, vidc_dec_detile_work);
	spin_lock_init(&ctx->state_lock);
	mutex_lock(&vidc->video_lock);
	if (vidc->removing) {
		ret = -ENODEV;
		goto free_ctx;
	}
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	if (ctx->decoder) {
		struct v4l2_ctrl *minimum;

		ret = v4l2_ctrl_handler_init(&ctx->controls, 2);
		if (!ret) {
			minimum = v4l2_ctrl_new_std(&ctx->controls, NULL,
						    V4L2_CID_MIN_BUFFERS_FOR_CAPTURE,
						    VIDC_DEC_CAPTURE_MIN, VIDC_DEC_CAPTURE_MIN,
						    1, VIDC_DEC_CAPTURE_MIN);
			if (minimum)
				minimum->flags |= V4L2_CTRL_FLAG_READ_ONLY;
			v4l2_ctrl_new_custom(&ctx->controls, &vidc_dec_order_config, NULL);
			ret = ctx->controls.error;
		}
	} else {
		ret = vidc_controls_init(ctx);
	}
	if (ret)
		goto free_controls;
	ctx->fh.ctrl_handler = &ctx->controls;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(vidc->m2m_dev, ctx, vidc_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto free_controls;
	}
	if (ctx->decoder) {
		ctx->fh.m2m_ctx->ignore_cap_streaming = true;
		v4l2_m2m_set_src_buffered(ctx->fh.m2m_ctx, true);
		v4l2_m2m_set_dst_buffered(ctx->fh.m2m_ctx, true);
	}
	v4l2_fh_add(&ctx->fh, file);
	mutex_unlock(&vidc->video_lock);
	return 0;

free_controls:
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->controls);
free_ctx:
	mutex_unlock(&vidc->video_lock);
	kfree(ctx);
	return ret;
}

static int vidc_release(struct file *file)
{
	struct vidc_ctx *ctx = vidc_file_ctx(file);
	struct msm8960_vidc *vidc = ctx->vidc;

	mutex_lock(&vidc->video_lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	flush_work(&ctx->work);
	flush_work(&ctx->dt_work);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->controls);
	mutex_unlock(&vidc->video_lock);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations vidc_fops = {
	.owner = THIS_MODULE,
	.open = vidc_open,
	.release = vidc_release,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static void vidc_free(struct kref *ref)
{
	struct msm8960_vidc *vidc = container_of(ref, struct msm8960_vidc, ref);

	if (vidc->m2m_dev)
		v4l2_m2m_release(vidc->m2m_dev);
	if (vidc_wq) {
		destroy_workqueue(vidc_wq);
		vidc_wq = NULL;
	}
	put_device(vidc->dev);
	kfree(vidc);
}

static void vidc_put(void *data)
{
	struct msm8960_vidc *vidc = data;

	kref_put(&vidc->ref, vidc_free);
}

static void vidc_video_release(struct video_device *vdev)
{
	struct msm8960_vidc *vidc = video_get_drvdata(vdev);

	video_device_release(vdev);
	vidc_put(vidc);
}

static int vidc_video_register(struct msm8960_vidc *vidc)
{
	struct video_device *vdev;
	int ret;

	ret = v4l2_device_register(vidc->dev, &vidc->v4l2);
	if (ret)
		return ret;
	vidc_wq = alloc_workqueue("msm8960-vidc", WQ_HIGHPRI | WQ_UNBOUND, 0);
	if (!vidc_wq) {
		ret = -ENOMEM;
		goto unregister;
	}
	vidc->m2m_dev = v4l2_m2m_init(&vidc_m2m_ops);
	if (IS_ERR(vidc->m2m_dev)) {
		ret = PTR_ERR(vidc->m2m_dev);
		vidc->m2m_dev = NULL;
		goto unregister;
	}
	vdev = video_device_alloc();
	if (!vdev) {
		ret = -ENOMEM;
		goto unregister;
	}
	strscpy(vdev->name, "msm8960-vidc-encoder", sizeof(vdev->name));
	vdev->v4l2_dev = &vidc->v4l2;
	vdev->fops = &vidc_fops;
	vdev->ioctl_ops = &vidc_ioctl_ops;
	vdev->lock = &vidc->video_lock;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	vdev->release = vidc_video_release;
	video_set_drvdata(vdev, vidc);
	kref_get(&vidc->ref);
	vidc->vdev = vdev;
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		vidc->vdev = NULL;
		video_device_release(vdev);
		vidc_put(vidc);
		goto unregister;
	}
	vdev = video_device_alloc();
	if (!vdev) {
		ret = -ENOMEM;
		goto unregister_encoder;
	}
	strscpy(vdev->name, "msm8960-vidc-decoder", sizeof(vdev->name));
	vdev->v4l2_dev = &vidc->v4l2;
	vdev->fops = &vidc_fops;
	vdev->ioctl_ops = &vidc_dec_ioctl_ops;
	vdev->lock = &vidc->video_lock;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	vdev->release = vidc_video_release;
	video_set_drvdata(vdev, vidc);
	kref_get(&vidc->ref);
	vidc->dec_vdev = vdev;
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		vidc->dec_vdev = NULL;
		video_device_release(vdev);
		vidc_put(vidc);
		goto unregister_encoder;
	}
	return 0;

unregister_encoder:
	video_unregister_device(vidc->vdev);
	vidc->vdev = NULL;
unregister:
	v4l2_device_unregister(&vidc->v4l2);
	return ret;
}

static void msm8960_vidc_remove(struct platform_device *pdev)
{
	struct msm8960_vidc *vidc = platform_get_drvdata(pdev);
	struct vidc_ctx *ctx;

	mutex_lock(&vidc->video_lock);
	WRITE_ONCE(vidc->removing, true);
	video_unregister_device(vidc->vdev);
	video_unregister_device(vidc->dec_vdev);
	v4l2_m2m_suspend(vidc->m2m_dev);
	mutex_lock(&vidc->lock);
	ctx = vidc->owner;
	if (ctx) {
		WRITE_ONCE(ctx->failed, true);
		vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
		vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
		vidc_ctx_end(ctx);
	}
	mutex_unlock(&vidc->lock);
	v4l2_device_unregister(&vidc->v4l2);
	mutex_unlock(&vidc->video_lock);
}

static int msm8960_vidc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct msm8960_vidc *vidc;
	struct iommu_domain *domain;
	int ret;

	if (!dev->pm_domain)
		return dev_err_probe(dev, -ENODEV, "VIDC power domain required\n");

	vidc = kzalloc_obj(*vidc);
	if (!vidc)
		return -ENOMEM;
	vidc->dev = get_device(dev);
	kref_init(&vidc->ref);
	ret = devm_add_action_or_reset(dev, vidc_put, vidc);
	if (ret)
		return ret;
	mutex_init(&vidc->video_lock);
	mutex_init(&vidc->lock);
	platform_set_drvdata(pdev, vidc);
	vidc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(vidc->base))
		return PTR_ERR(vidc->base);
	vidc->core_clk = devm_clk_get(dev, "core");
	if (IS_ERR(vidc->core_clk))
		return dev_err_probe(dev, PTR_ERR(vidc->core_clk), "Cannot get core clock\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	/*
	 * ARM's DMA setup must have attached both codec ports. Never hand a
	 * physical allocation to firmware while its IOMMUs are translating.
	 */
	domain = iommu_get_domain_for_dev(dev);
	if (!domain || !(domain->type & __IOMMU_DOMAIN_PAGING))
		return dev_err_probe(dev, -ENODEV, "No translating codec IOMMU domain\n");

	init_completion(&vidc->response);
	vidc->irq = platform_get_irq(pdev, 0);
	if (vidc->irq < 0)
		return vidc->irq;
	ret = devm_request_threaded_irq(dev, vidc->irq, NULL, vidc_irq_thread,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), vidc);
	if (ret)
		return ret;

	/*
	 * Platform attachment has powered the domain with resets asserted.
	 * Complete a resume/idle cycle first, so that a session may change the
	 * core rate once the powered domain no longer protects it.
	 */
	ret = pm_runtime_set_suspended(dev);
	if (ret)
		return ret;
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;
	ret = pm_runtime_put_sync_suspend(dev);
	if (ret < 0)
		return ret;
	/* Publish both nodes before open can claim the shared hardware. */
	mutex_lock(&vidc->video_lock);
	ret = vidc_video_register(vidc);
	if (ret)
		WRITE_ONCE(vidc->removing, true);
	mutex_unlock(&vidc->video_lock);
	return ret;
}

static const struct of_device_id msm8960_vidc_of_match[] = {
	{ .compatible = "qcom,apq8064-vidc" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm8960_vidc_of_match);

static const struct dev_pm_ops msm8960_vidc_pm_ops = {
	.prepare = vidc_pm_prepare,
	.complete = vidc_pm_complete,
	RUNTIME_PM_OPS(vidc_runtime_suspend, vidc_runtime_resume, NULL)
};

static struct platform_driver msm8960_vidc_driver = {
	.probe = msm8960_vidc_probe,
	.remove = msm8960_vidc_remove,
	.driver = {
		.name = "msm8960-vidc",
		.pm = pm_ptr(&msm8960_vidc_pm_ops),
		.of_match_table = msm8960_vidc_of_match,
	},
};
module_platform_driver(msm8960_vidc_driver);

MODULE_DESCRIPTION("Qualcomm APQ8064 VIDC H.264 encoder and decoder");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(VIDC_FIRMWARE);
MODULE_IMPORT_NS("DMA_BUF");
