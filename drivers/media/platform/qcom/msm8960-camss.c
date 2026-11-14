// SPDX-License-Identifier: GPL-2.0
/* Set clock rates while the branches are disabled to avoid hanging MMSS. */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-subdev.h>
#include <media/media-device.h>
#include <media/media-entity.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>
#include <linux/of_graph.h>

#define CSID_RESET_RETRIES	1000
#define CAMSS_RESET_RETRIES	5000
#define M10MO_FPS	30
#define VFE_WM_ENABLE	3
#define VFE_IRQ_ACK	1
#define CSID_REG_STRIDE	4

#define MMCC_RDI_RESET_MASK				0x3
#define CSIPHY_POWER_ALL_LANES				((0xf << 2) | 0x3)
#define CSIPHY_LANE_STRIDE				0x40
#define CSIPHY_IRQ_STRIDE				4
#define CSIPHY_DATA_IRQ_MASK				0x6f
#define CSIPHY_LANE_CFG2_DEFAULT			0x10
#define CSID_CORE_CTRL0_DEFAULT				((4 - 1) | (0xe4 << 2) | (0xf << 10))
#define CSID_CID_LUT_DEFAULT				(0x30 | (0x31 << 8) | (0x23 << 16))
#define CSID_CID_LUT_EXT_DEFAULT			0x32
#define CSID_CID_CFG_DEFAULT				((CSI_DECODE_8BIT << 4) | 0x3)
#define CSID_IRQ_ENABLE_MASK				(0x7f010800 | (0xf << 20))
#define ISPIF_RESET_DONE				BIT(27)
#define VFE_RESET_DONE					BIT(23)
#define CAMSS_PHY_RESET_MIN_US				5000
#define CAMSS_PHY_RESET_MAX_US				8000
#define CAMSS_CSID_RESET_POLL_MIN_US			100
#define CAMSS_CSID_RESET_POLL_MAX_US			200
#define CAMSS_RESET_POLL_MIN_US				200
#define CAMSS_RESET_POLL_MAX_US				400
#define CAMSS_IRQ_MAX_PASSES				4
#define CAMSS_PHY_SETTLE_MS				20

#define MMCC_SW_RESET_CORE2				0x214
#define CSI_ISPIF_OFFSET				0x800
#define CSI_CSIPHY_OFFSET				0xc00
#define VFE_IRQ_COMPOSITE_MASK				0x34
#define VFE_BUS_CFG					0x3c
/* One data source byte per write master: WM0-WM3, then WM4-WM6. */
#define VFE_BUS_XBAR_CFG0				0x40
#define VFE_RAW_IO_FORMAT				0x6f8
#define VFE_BUS_XBAR_CFG1				0x44
#define VFE_BUS_OUTPUT_CFG_1				0x48
#define VFE_XBAR_WM(wm, src)				((u32)(src) << (((wm) % 4) * 8))
#define VFE_XBAR_SRC_RDI0				0xa1
#define VFE_XBAR_SRC_RDI1				0xc1
#define VFE_XBAR_SRC_RDI2				0xe1
/* Pixel pipeline outputs; the CbCr source also selects the chroma order. */
#define VFE_XBAR_SRC_PIX_Y				0x00
#define VFE_XBAR_SRC_PIX_CBCR				0x1a

/* Seven write masters with identical register blocks. */
#define VFE_WM_COUNT					7
#define VFE_WM_CFG(n)					(0x4c + 0x18 * (n))
#define VFE_WM_PING(n)					(VFE_WM_CFG(n) + 0x04)
#define VFE_WM_PONG(n)					(VFE_WM_CFG(n) + 0x08)
#define VFE_WM_UB(n)					(VFE_WM_CFG(n) + 0x0c)
#define VFE_WM_IMAGE_SIZE(n)				(VFE_WM_CFG(n) + 0x10)
#define VFE_WM_BUFFER_CFG(n)				(VFE_WM_CFG(n) + 0x14)
/* Without bit 1 (frame based, as RDI uses) the writer counts lines. */
#define VFE_WM_CFG_LINE_BASED_ENABLE			BIT(0)
/* Line width in 128-bit units and height in lines, both minus one. */
#define VFE_WM_IMAGE_SIZE_VAL(bytes, lines) \
	(((bytes) / 16 - 1) << 16 | ((lines) - 1))
/* Line stride in 64-bit words, height minus one and burst length code. */
#define VFE_WM_BUFFER_CFG_VAL(stride, lines) \
	((stride) / 8 << 16 | ((lines) - 1) << 4 | VFE_WM_BURST)
#define VFE_WM_BURST					2
/* Makes writer n load its settings. Line based writers need this to start. */
#define VFE_BUS_CMD_RELOAD_WM(n)			BIT(n)
/* Status 0 bit set when writer n has finished a frame. */
#define VFE_WM_DONE_IRQ(n)				BIT(6 + (n))
#define VFE_WM2_IMAGE_SIZE				0x8c
#define VFE_WM2_BUFFER_CFG				0x90
#define VFE_WM3_IMAGE_SIZE				0xa4
#define VFE_WM3_BUFFER_CFG				0xa8
#define VFE_WM4_CFG					0xac
#define VFE_WM4_PING					0xb0
#define VFE_WM4_PONG					0xb4
#define VFE_WM4_UB					0xb8
#define VFE_WM4_IMAGE_SIZE				0xbc
#define VFE_WM4_BUFFER_CFG				0xc0
#define CSIPHY_LNCK_CFG2_VALUE				0x10
#define CSIPHY_IRQ_MASK0_VALUE				0x24
#define CSIPHY_IRQ_CLEAR0_VALUE				0x24
#define CSID_RST_CMD_VALUE				0x7fff
#define ISPIF_RDI1_CID_MASK_VALUE			0xff
#define ISPIF_RDI2_CID_MASK_VALUE			0xff
#define ISPIF_RST_CMD_VALUE				0x000c30c1
#define ISPIF_INTF_CMD_VALUE				0xfdfffdff
#define ISPIF_INTF_CMD_1_VALUE				0x0000f700
/* Two bits per interface and channel: start PIX0 VC0 on a frame boundary. */
#define ISPIF_INTF_CMD_PIX0_START			0xfffffffd
#define VFE_RESET_DONE_MASK				0x800000
#define VFE_IRQ_ALL					0xffffffff
#define VFE_CGC_OVERRIDE_VALUE				0xfffff
#define VFE_IRQ_MASK_0_VALUE				0x00800700
#define VFE_IRQ_MASK_1_VALUE				0x1c800000
#define VFE_IRQ_COMPOSITE_MASK_VALUE			0x000c0000
#define VFE_BUS_CFG_DEFAULT				0x02aaa771
#define VFE_BUS_XBAR_CFG0_VALUE				(VFE_XBAR_WM(2, VFE_XBAR_SRC_RDI0) | \
							 VFE_XBAR_WM(3, VFE_XBAR_SRC_RDI1))
#define VFE_BUS_XBAR_CFG1_VALUE				VFE_XBAR_WM(4, VFE_XBAR_SRC_RDI2)
#define VFE_BUS_OUTPUT_CFG_1_VALUE			0x00000000
#define VFE_RDI0_CFG_DEFAULT				0x30000014
#define VFE_RDI1_CFG_DEFAULT				0x60000044
#define VFE_WM2_UB_VALUE				0x0168013f
#define VFE_WM2_IMAGE_SIZE_VALUE			0x00590437
#define VFE_WM2_BUFFER_CFG_DEFAULT			0x00b44373
#define VFE_WM3_UB_VALUE				0x02a80077
#define VFE_WM3_IMAGE_SIZE_VALUE			0x0059021b
#define VFE_WM3_BUFFER_CFG_DEFAULT			0x00b421b3
#define VFE_WM4_UB_VALUE				0x0320009f
/* FIFO space for the pixel pipeline writers: offset, then depth minus one. */
#define VFE_PIX_Y_UB_VALUE				0x0000013f
#define VFE_PIX_CBCR_UB_VALUE				0x0140009f
#define VFE_WM4_IMAGE_SIZE_VALUE			0x00af0004
#define VFE_WM4_BUFFER_CFG_DEFAULT			0x01600043
#define VFE_CAMIF_COMMAND_VALUE				0x1
#define VFE_AXI_CFG_DEFAULT				0x80000000
#define VFE_PIXEL_IF_CFG_DEFAULT			0x00070007
#define VFE_BUS_CMD_VALUE				0x10
#define VFE_REG_UPDATE_CMD_VALUE			0x0e
#define VFE_WM4_SLOT_SIZE				0x80000
#define VFE_WM4_SCRATCH_SIZE				0x100000
#define CAMSS_CSI_RATE					177780000
#define CAMSS_VFE_RATE					128000000

#define CSIPHY_LNn_CFG2					0x004
#define CSIPHY_LNn_CFG3					0x008
#define CSIPHY_LNCK_CFG2				0x104
#define CSIPHY_LNCK_CFG3				0x108
#define CSIPHY_GLBL_RESET				0x140
#define CSIPHY_GLBL_PWR_CFG				0x144
#define CSIPHY_IRQ_MASK0				0x1a0
#define CSIPHY_IRQ_MASK					0x1a4
#define CSIPHY_IRQ_CLEAR0				0x1c0
#define CSIPHY_IRQ_CLEAR				0x1c4
#define CSIPHY_GLBL_T_INIT				0x1e0
#define CSIPHY_T_WAKEUP					0x1e8
#define CSIPHY_SETTLE_CNT				0x14

#define CSID_HW_VERSION					0x000
#define CSID_CORE_CTRL0					0x004
#define CSID_RST_CMD					0x008
#define CSID_CID_LUT_VC0				0x00c
#define CSID_CID_n_CFG					0x01c
#define CSID_IRQ_CLEAR					0x05c
#define CSID_IRQ_MASK					0x060
#define CSID_IRQ_STATUS					0x064
#define CSID_RST_DONE_BIT				BIT(11)
#define CSI_DECODE_8BIT					1

#define ISPIF_RST_CMD					0x000
#define ISPIF_INTF_CMD					0x004
#define ISPIF_INTF_CMD_1				0x030
#define ISPIF_INPUT_SEL					0x00c
#define ISPIF_INPUT_SEL_PIX0_CSID(n)			(n)
#define ISPIF_PIX0_CID_MASK				0x010
#define ISPIF_RDI0_CID_MASK				0x014
#define ISPIF_RDI1_CID_MASK				0x03c
#define ISPIF_RDI2_CID_MASK				0x044
#define ISPIF_IRQ_MASK					0x100
#define ISPIF_IRQ_STATUS				0x108
#define ISPIF_IRQ_CLEAR					0x104
#define ISPIF_IRQ_MASK_1				0x10c
#define ISPIF_IRQ_CLEAR_1				0x110
#define ISPIF_IRQ_MASK_2				0x118
#define ISPIF_IRQ_CLEAR_2				0x11c
#define ISPIF_RST_CMD_MASK				0xfe0f1fff
#define ISPIF_IRQ_STATUS_MASK				0x0a493249
#define ISPIF_IRQ_STATUS_1_MASK				0x02493249
#define ISPIF_IRQ_STATUS_2_MASK				0x00001249

#define VFE_GLOBAL_RESET				0x004
#define VFE_CGC_OVERRIDE				0x00c
#define VFE_IRQ_CMD					0x018
#define VFE_IRQ_MASK_0					0x01c
#define VFE_IRQ_MASK_1					0x020
#define VFE_IRQ_CLEAR_0					0x024
#define VFE_IRQ_CLEAR_1					0x028
#define VFE_IRQ_STATUS_0				0x02c
#define VFE_IRQ_STATUS_1				0x030
#define VFE_BUS_CMD					0x038
#define VFE_BUS_PING_PONG_STATUS			0x180
#define VFE_CAMIF_COMMAND				0x1e0
#define VFE_CAMIF_CFG					0x1e4
/* BIT(6) is "VFE output enable" in the mainline VFE 4.1 driver too. */
#define VFE_CAMIF_CFG_OUTPUT_TO_VFE			BIT(6)
#define VFE_CAMIF_EFS_CFG				0x1e8
/* Lines per frame in the upper half, pixels per line in the lower. */
#define VFE_CAMIF_FRAME_CFG				0x1ec
/* First pixel or line in the upper half, last one in the lower. */
#define VFE_CAMIF_WINDOW_WIDTH_CFG			0x1f0
#define VFE_CAMIF_WINDOW_HEIGHT_CFG			0x1f4
#define VFE_CAMIF_SUBSAMPLE_CFG				0x1f8
#define VFE_CAMIF_SUBSAMPLE2_CFG			0x1fc
#define VFE_CAMIF_IRQ_SUBSAMPLE_CFG			0x200
#define VFE_REG_UPDATE_CMD				0x260
#define VFE_REG_UPDATE_PIX				BIT(0)

/* Pixel pipeline. Blocks not listed stay disabled. */
#define VFE_MODULE_CFG					0x010
#define VFE_MODULE_CFG_LINEARIZATION			BIT(0)
#define VFE_MODULE_CFG_DEMUX				BIT(2)
#define VFE_MODULE_CFG_DEMOSAIC				BIT(4)
#define VFE_MODULE_CFG_COLOR_CORRECTION		BIT(14)
#define VFE_MODULE_CFG_GAMMA				BIT(15)
#define VFE_MODULE_CFG_RGB_TO_YCBCR			BIT(18)
/*
 * The vendor library always sets this bit. Without it 4:2:0 output fails:
 * the chroma writer overflows and the VFE reports a violation.
 */
#define VFE_MODULE_CFG_CHROMA_420			BIT(23)
#define VFE_CORE_CFG					0x014
#define VFE_CORE_CFG_PATTERN_GRBG			1

/*
 * Linearization applies a curve with eight knee points to each of the four
 * Bayer channels. Within each of the nine segments:
 *   out = base + (in - segment start) * slope / 512
 * Samples are 12 bits wide here. The knees are in registers, four words for
 * each channel, and the base and slope of every segment are in a table.
 */
#define VFE_LINEARIZATION_BANK_SEL			0x264
#define VFE_LINEARIZATION_KNEE(n)			\
	((n) < 3 ? 0x268 + 4 * (n) : 0x67c + 4 * ((n) - 3))
#define VFE_LINEARIZATION_KNEE_WORDS			16
#define VFE_LINEARIZATION_KNEE_PAIR(first, second)	((first) << 16 | (second))
#define VFE_LINEARIZATION_KNEES				8
#define VFE_LINEARIZATION_CHANNELS			4
#define VFE_LINEARIZATION_ENTRY(base, slope)		((slope) << 12 | (base))
#define VFE_LINEARIZATION_SLOPE_UNITY			512
#define VFE_LINEARIZATION_MAX				4095
/* Spacing of the knees above the black level. */
#define VFE_LINEARIZATION_KNEE_STEP			480

/*
 * One gamma table for each RGB channel. An entry holds an 8-bit output value
 * and the step to the next one, and covers 16 points of a 1024 point curve.
 */
#define VFE_GAMMA_BANK_SEL				0x3bc
#define VFE_GAMMA_CHANNELS				3
#define VFE_GAMMA_ENTRIES				64
#define VFE_GAMMA_ENTRY(value, step)			((step) << 8 | (value))

/* Port for loading the lookup tables of the pixel pipeline. */
#define VFE_DMI_CFG					0x598
#define VFE_DMI_CFG_AUTO_INCREMENT			BIT(8)
#define VFE_DMI_NONE					0
#define VFE_DMI_LINEARIZATION_BANK0			1
#define VFE_DMI_GAMMA_BANK0(channel)			(8 + 2 * (channel))
#define VFE_DMI_ADDR					0x59c
#define VFE_DMI_DATA_LO					0x5a4

/* The demux splits the Bayer samples into colours and applies gains. */
#define VFE_DEMUX_CFG					0x284
#define VFE_DEMUX_CFG_PERIOD_BAYER			1
#define VFE_DEMUX_GAIN_RB				0x288
#define VFE_DEMUX_GAIN_G				0x28c
/* Unity gain in both 10-bit fields of a gain register. */
#define VFE_DEMUX_GAIN_UNITY				0x00800080
#define VFE_DEMUX_EVEN_CFG				0x290
#define VFE_DEMUX_ODD_CFG				0x294
#define VFE_DEMUX_EVEN_CFG_GRBG				0xca
#define VFE_DEMUX_ODD_CFG_GRBG				0x9c

#define VFE_DEMOSAIC_CFG				0x298

/*
 * Colour correction: nine 12-bit coefficients, three offsets and the
 * coefficient format, 0 for 7 fractional bits. Rows, columns and offsets are
 * in the order green, blue, red.
 */
#define VFE_COLOR_CORRECT(n)				(0x388 + 4 * (n))
#define VFE_COLOR_CORRECT_COEFS				9
#define VFE_COLOR_CORRECT_WORDS				13
#define VFE_COLOR_CORRECT_COEF_MASK			0xfff

/*
 * TEMPORARY, DO NOT UPSTREAM: fixed colour settings for one lighting
 * condition. White balance gains of 1.29 for red (low field) and 1.70 for
 * blue (high field), measured on a white surface under indoor light.
 */
#define TEMP_FRONT_WB_GAIN_RB				0x00da00a5

/*
 * RGB to YCbCr, with 8 fractional bits:
 *   Y  = R_to_Y * R + G_to_Y * G + B_to_Y * B + luma_offset
 *   Cb = A * ((B - G) + B_COEF * (R - G)) + cb_offset
 *   Cr = C * ((R - G) + D_COEF * (B - G)) + cr_offset
 * A to D each hold a 12-bit value for negative and one for positive input.
 */
#define VFE_CSC_R_TO_Y					0x3c4
#define VFE_CSC_G_TO_Y					0x3c8
#define VFE_CSC_B_TO_Y					0x3cc
#define VFE_CSC_LUMA_OFFSET				0x3d0
#define VFE_CSC_A					0x3d4
#define VFE_CSC_B_COEF					0x3d8
#define VFE_CSC_C					0x3dc
#define VFE_CSC_D_COEF					0x3e0
#define VFE_CSC_CHROMA_OFFSET				0x3e4
#define VFE_CSC_PAIR(v)					(((v) & 0xfff) << 16 | ((v) & 0xfff))

#define VFE_CHROMA_SUBSAMPLE_CFG			0x4f8
#define VFE_CHROMA_SUBSAMPLE_H				BIT(4)
#define VFE_CHROMA_SUBSAMPLE_V				BIT(5)
#define VFE_CHROMA_SUBSAMPLE_CROP_0			0x4fc
#define VFE_CHROMA_SUBSAMPLE_CROP_1			0x500

/*
 * Frame dropping for the two processed outputs: for each one, the luma and
 * chroma periods followed by their keep patterns. A zero pattern drops all.
 */
#define VFE_FRAMEDROP_OUTPUT(n)				(0x504 + 0x10 * (n))
#define VFE_FRAMEDROP_OUTPUTS				2
#define VFE_FRAMEDROP_PERIOD_MAX			31

#define VFE_CLAMP_MAX_CFG				0x524
#define VFE_CLAMP_MIN_CFG				0x528
/* One byte for each of the three components. */
#define VFE_CLAMP_FULL_RANGE_MAX			0x00ffffff
#define VFE_AXI_CFG					0x600
#define VFE_PIXEL_IF_CFG				0x6fc
#define VFE_RDI0_CFG					0x734
#define VFE_RDI1_CFG					0x7a4
#define VFE_WM2_CFG					0x07c
#define VFE_WM2_UB					0x088
#define VFE_WM3_CFG					0x094
#define VFE_WM3_UB					0x0a0

#define M10MO_WIDTH					1440
#define M10MO_HEIGHT					1080
#define M10MO_Y_SIZE					(M10MO_WIDTH * M10MO_HEIGHT)
#define M10MO_UV_OFFSET					M10MO_Y_SIZE
#define M10MO_FRAME_SIZE				(M10MO_Y_SIZE * 3 / 2)

#define VFE_COMPOSITE2_DONE				BIT(23)

struct camss_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

static struct camss_buffer *to_camss_buffer(struct vb2_v4l2_buffer *vbuf)
{
	return container_of(vbuf, struct camss_buffer, vb);
}

#define FRONT_WIDTH 1936
#define FRONT_HEIGHT 1090
/*
 * Value of a black pixel in the sensor's 10-bit samples, measured with the
 * lens covered, and the same level in the 12-bit pixel pipeline.
 */
#define FRONT_BLACK_LEVEL 64
#define FRONT_PIPE_BLACK_LEVEL (FRONT_BLACK_LEVEL << 2)
/* The RDI writer pads RAW10 rows to 64-bit words, not 128-bit beats. */
#define FRONT_STRIDE ALIGN(DIV_ROUND_UP(FRONT_WIDTH * 10, 8), 8)
#define FRONT_FRAME_SIZE (FRONT_STRIDE * FRONT_HEIGHT)
/*
 * Lines are padded so that a GPU can import the planes: Adreno 3xx needs a
 * pitch of 32 pixels, which is 64 bytes for the two-byte chroma plane.
 */
#define FRONT_NV12_STRIDE ALIGN(FRONT_WIDTH, 64)
#define FRONT_NV12_UV_OFFSET (FRONT_NV12_STRIDE * FRONT_HEIGHT)
#define FRONT_NV12_FRAME_SIZE (FRONT_NV12_UV_OFFSET * 3 / 2)
/* The writers store the image width in whole 128-bit units. */
static_assert(IS_ALIGNED(FRONT_WIDTH, 16));

/* The writers a capture format uses, and what tells that a frame is complete. */
struct camss_output {
	u8 luma_wm;
	u8 chroma_wm;
	/* Offset of the chroma plane in the buffer, 0 with a single writer. */
	u32 chroma_offset;
	/* Status 0 bits; a frame is complete once all of them were seen. */
	u32 done_irqs;
	u32 irq_mask0;
};

static const struct camss_output camss_rear_nv21 = {
	.luma_wm = 2,
	.chroma_wm = 3,
	.chroma_offset = M10MO_UV_OFFSET,
	/* Composite of WM2 (Y) and WM3 (VU). */
	.done_irqs = VFE_COMPOSITE2_DONE,
	.irq_mask0 = VFE_IRQ_MASK_0_VALUE,
};

static const struct camss_output camss_front_raw = {
	.luma_wm = 2,
	.done_irqs = VFE_WM_DONE_IRQ(2),
	.irq_mask0 = VFE_IRQ_MASK_0_VALUE,
};

static const struct camss_output camss_front_nv12 = {
	.luma_wm = 0,
	.chroma_wm = 1,
	.chroma_offset = FRONT_NV12_UV_OFFSET,
	.done_irqs = VFE_WM_DONE_IRQ(0) | VFE_WM_DONE_IRQ(1),
	.irq_mask0 = VFE_WM_DONE_IRQ(0) | VFE_WM_DONE_IRQ(1),
};

struct camss_connection {
	struct v4l2_async_connection asc;
	unsigned int input;
};

struct camss {
	struct device *dev;
	void __iomem *csiphy;
	void __iomem *csid;
	void __iomem *ispif;
	void __iomem *vfe;
	void __iomem *mmcc;
	struct regulator *vdda;
	struct clk_bulk_data *clks;
	int nclks;

	struct v4l2_device v4l2;
	struct video_device vdev;
	struct vb2_queue vbq;
	struct v4l2_async_notifier notifier;
	struct v4l2_subdev *sensor;
	struct v4l2_subdev *sensors[2];
	unsigned int input;
	void __iomem *csi_base;
	struct media_device mdev;
	struct media_pad vpad;

	struct mutex lock;
	spinlock_t buf_lock;
	struct reset_control *rsts;
	struct list_head buf_list;
	struct vb2_v4l2_buffer *slot[2];
	int irq;
	/* Set for the running stream. */
	const struct camss_output *output;
	u32 done_irqs_seen;
	/* The format chosen for the front camera. */
	const struct v4l2_pix_format *front_fmt;
	bool clks_on;
	unsigned int skip_frames;
	unsigned int sequence;

	void *wm4_scratch;
	dma_addr_t wm4_scratch_dma;
	void *sink;
	dma_addr_t sink_dma;
};

#define SLOT_PING					0
#define SLOT_PONG					1

static const struct v4l2_pix_format m10mo_pix_fmt = {
	.width = M10MO_WIDTH,
	.height = M10MO_HEIGHT,
	.pixelformat = V4L2_PIX_FMT_NV21,
	.field = V4L2_FIELD_NONE,
	.bytesperline = M10MO_WIDTH,
	.sizeimage = M10MO_FRAME_SIZE,
	.colorspace = V4L2_COLORSPACE_SRGB,
};

static const struct v4l2_pix_format front_pix_fmt = {
	.width = FRONT_WIDTH,
	.height = FRONT_HEIGHT,
	.pixelformat = V4L2_PIX_FMT_SGRBG10P,
	.field = V4L2_FIELD_NONE,
	.bytesperline = FRONT_STRIDE,
	.sizeimage = FRONT_FRAME_SIZE,
	.colorspace = V4L2_COLORSPACE_RAW,
	.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	.xfer_func = V4L2_XFER_FUNC_NONE,
};

/*
 * Processed by the VFE: sRGB gamma, then a BT.601 full range matrix. White
 * balance and colour correction are temporary fixed values.
 */
static const struct v4l2_pix_format front_nv12_pix_fmt = {
	.width = FRONT_WIDTH,
	.height = FRONT_HEIGHT,
	.pixelformat = V4L2_PIX_FMT_NV12,
	.field = V4L2_FIELD_NONE,
	.bytesperline = FRONT_NV12_STRIDE,
	.sizeimage = FRONT_NV12_FRAME_SIZE,
	.colorspace = V4L2_COLORSPACE_SRGB,
	.ycbcr_enc = V4L2_YCBCR_ENC_601,
	.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	.xfer_func = V4L2_XFER_FUNC_SRGB,
};

/* The format of the enabled input. */
static const struct v4l2_pix_format *camss_current_format(struct camss *cam)
{
	return cam->input ? cam->front_fmt : &m10mo_pix_fmt;
}

/* Whether the enabled input goes through the VFE pixel pipeline. */
static bool camss_uses_pix(struct camss *cam)
{
	return camss_current_format(cam) == &front_nv12_pix_fmt;
}

static unsigned int camss_frame_size(struct camss *cam)
{
	return camss_current_format(cam)->sizeimage;
}

static int camss_select_csi(struct camss *cam)
{
	struct clk *rdi = NULL, *csi = NULL, *pix = NULL;
	int i, ret;

	for (i = 0; i < cam->nclks; i++) {
		if (!strcmp(cam->clks[i].id, "csi_rdi"))
			rdi = cam->clks[i].clk;
		if (!strcmp(cam->clks[i].id, "csi_pix"))
			pix = cam->clks[i].clk;
		if (!strcmp(cam->clks[i].id, cam->input ? "csi1" : "csi0"))
			csi = cam->clks[i].clk;
	}
	if (!rdi || !csi)
		return -ENODEV;
	/* The VFE/ISPIF is shared: route only the selected CSI to one input. */
	cam->csid = cam->csi_base + (cam->input ? 0x400 : 0);
	cam->csiphy = cam->csi_base + (cam->input ? 0x1000 : 0xc00);
	if (camss_uses_pix(cam)) {
		if (!pix)
			return -ENODEV;
		ret = clk_set_parent(pix, csi);
		if (ret)
			return ret;
	}
	return clk_set_parent(rdi, csi);
}

static void camss_release_rdi_resets(struct camss *cam)
{
	writel(readl(cam->mmcc + MMCC_SW_RESET_CORE2) & ~MMCC_RDI_RESET_MASK,
	       cam->mmcc + MMCC_SW_RESET_CORE2);
}

/* Set clock rates while the branches are disabled to avoid hanging MMSS. */
static int camss_clks_on(struct camss *cam)
{
	int ret;

	if (cam->clks_on)
		return 0;
	ret = regulator_enable(cam->vdda);
	if (ret)
		return dev_err_probe(cam->dev, ret, "receiver analog supply enable\n");
	ret = clk_bulk_prepare_enable(cam->nclks, cam->clks);
	if (ret) {
		int err = regulator_disable(cam->vdda);

		if (err)
			dev_err(cam->dev, "receiver analog supply disable failed: %d\n", err);
		return ret;
	}
	cam->clks_on = true;
	return 0;
}

static void camss_clks_off(struct camss *cam)
{
	int ret;

	if (!cam->clks_on)
		return;
	clk_bulk_disable_unprepare(cam->nclks, cam->clks);
	ret = regulator_disable(cam->vdda);
	if (ret)
		dev_err(cam->dev, "receiver analog supply disable failed: %d\n", ret);
	cam->clks_on = false;
}

static void camss_csiphy_config(struct camss *cam)
{
	void __iomem *b = cam->csiphy;
	int i;

	writel(1, b + CSIPHY_GLBL_RESET);
	usleep_range(CAMSS_PHY_RESET_MIN_US, CAMSS_PHY_RESET_MAX_US);
	writel(0, b + CSIPHY_GLBL_RESET);
	writel(1, b + CSIPHY_GLBL_T_INIT);
	writel(1, b + CSIPHY_T_WAKEUP);

	writel(cam->input ? 0x7 : CSIPHY_POWER_ALL_LANES,
	       b + CSIPHY_GLBL_PWR_CFG);
	writel(CSIPHY_LNCK_CFG2_VALUE, b + CSIPHY_LNCK_CFG2);
	writel(CSIPHY_SETTLE_CNT, b + CSIPHY_LNCK_CFG3);
	writel(CSIPHY_IRQ_MASK0_VALUE, b + CSIPHY_IRQ_MASK0);
	writel(CSIPHY_IRQ_CLEAR0_VALUE, b + CSIPHY_IRQ_CLEAR0);
	for (i = 0; i < (cam->input ? 1 : 4); i++) {
		writel(CSIPHY_LANE_CFG2_DEFAULT, b + CSIPHY_LNn_CFG2 + CSIPHY_LANE_STRIDE * i);
		writel(CSIPHY_SETTLE_CNT, b + CSIPHY_LNn_CFG3 + CSIPHY_LANE_STRIDE * i);
		writel(CSIPHY_DATA_IRQ_MASK, b + CSIPHY_IRQ_MASK + CSIPHY_IRQ_STRIDE * i);
		writel(CSIPHY_DATA_IRQ_MASK, b + CSIPHY_IRQ_CLEAR + CSIPHY_IRQ_STRIDE * i);
	}
	msleep(CAMSS_PHY_SETTLE_MS);
}

static void camss_csid_config(struct camss *cam)
{
	void __iomem *b = cam->csid;
	u32 val;
	int i;

	writel(CSID_RST_CMD_VALUE, b + CSID_RST_CMD);
	for (i = 0; i < CSID_RESET_RETRIES; i++) {
		if (readl(b + CSID_IRQ_STATUS) & CSID_RST_DONE_BIT)
			break;
		usleep_range(CAMSS_CSID_RESET_POLL_MIN_US, CAMSS_CSID_RESET_POLL_MAX_US);
	}
	writel(CSID_RST_DONE_BIT, b + CSID_IRQ_CLEAR);

	val = cam->input ? (0xe4 << 2) | (0xf << 10) : CSID_CORE_CTRL0_DEFAULT;
	writel(val, b + CSID_CORE_CTRL0);

	if (cam->input) {
		/* VC0, CID0: RAW10, decoded to 10 bits (downstream CSI_DECODE_10BIT). */
		writel(0x2b, b + CSID_CID_LUT_VC0);
		writel(0, b + CSID_CID_LUT_VC0 + CSID_REG_STRIDE);
		for (i = 0; i < 16; i++)
			writel(i ? 0 : 0x23, b + CSID_CID_n_CFG + i * CSID_REG_STRIDE);
		writel(CSID_IRQ_ENABLE_MASK, b + CSID_IRQ_MASK);
		writel(CSID_IRQ_ENABLE_MASK, b + CSID_IRQ_CLEAR);
		return;
	}
	writel(CSID_CID_LUT_DEFAULT, b + CSID_CID_LUT_VC0);
	writel(CSID_CID_LUT_EXT_DEFAULT, b + CSID_CID_LUT_VC0 + CSID_REG_STRIDE);
	writel(CSID_CID_CFG_DEFAULT, b + CSID_CID_n_CFG);
	writel(CSID_CID_CFG_DEFAULT, b + CSID_CID_n_CFG + CSID_REG_STRIDE);
	writel(CSID_CID_CFG_DEFAULT, b + CSID_CID_n_CFG + 2 * CSID_REG_STRIDE);
	writel(CSID_CID_CFG_DEFAULT, b + CSID_CID_n_CFG + 4 * CSID_REG_STRIDE);

	writel(CSID_IRQ_ENABLE_MASK, b + CSID_IRQ_MASK);
	writel(CSID_IRQ_ENABLE_MASK, b + CSID_IRQ_CLEAR);
}

static void camss_ispif_config(struct camss *cam)
{
	void __iomem *b = cam->ispif;
	bool pix = camss_uses_pix(cam);
	int i;

	writel(ISPIF_RST_CMD_MASK, b + ISPIF_RST_CMD);
	for (i = 0; i < CAMSS_RESET_RETRIES; i++) {
		if (readl(b + ISPIF_IRQ_STATUS) & ISPIF_RESET_DONE)
			break;
		usleep_range(CAMSS_RESET_POLL_MIN_US, CAMSS_RESET_POLL_MAX_US);
	}
	writel(ISPIF_RESET_DONE, b + ISPIF_IRQ_CLEAR);

	if (pix)
		writel(ISPIF_INPUT_SEL_PIX0_CSID(1), b + ISPIF_INPUT_SEL);
	else
		writel(cam->input ? BIT(4) : 0, b + ISPIF_INPUT_SEL);
	writel(pix ? 1 : 0, b + ISPIF_PIX0_CID_MASK);
	writel(pix ? 0 : 1, b + ISPIF_RDI0_CID_MASK);
	writel(cam->input ? 0 : ISPIF_RDI1_CID_MASK_VALUE, b + ISPIF_RDI1_CID_MASK);
	writel(cam->input ? 0 : ISPIF_RDI2_CID_MASK_VALUE, b + ISPIF_RDI2_CID_MASK);

	writel(ISPIF_RESET_DONE, b + ISPIF_IRQ_CLEAR);
	writel(ISPIF_RST_CMD_VALUE, b + ISPIF_RST_CMD);
	for (i = 0; i < CAMSS_RESET_RETRIES; i++) {
		if (readl(b + ISPIF_IRQ_STATUS) & ISPIF_RESET_DONE)
			break;
		usleep_range(CAMSS_RESET_POLL_MIN_US, CAMSS_RESET_POLL_MAX_US);
	}

	writel(ISPIF_IRQ_STATUS_MASK, b + ISPIF_IRQ_MASK);
	writel(ISPIF_IRQ_STATUS_MASK, b + ISPIF_IRQ_CLEAR);
	writel(ISPIF_IRQ_STATUS_1_MASK, b + ISPIF_IRQ_MASK_1);
	writel(ISPIF_IRQ_STATUS_1_MASK, b + ISPIF_IRQ_CLEAR_1);
	writel(ISPIF_IRQ_STATUS_2_MASK, b + ISPIF_IRQ_MASK_2);
	writel(ISPIF_IRQ_STATUS_2_MASK, b + ISPIF_IRQ_CLEAR_2);

	if (pix)
		writel(ISPIF_INTF_CMD_PIX0_START, b + ISPIF_INTF_CMD);
	else
		writel(cam->input ? 0xfffffdff : ISPIF_INTF_CMD_VALUE,
		       b + ISPIF_INTF_CMD);
	writel(cam->input ? 0xffffffff : ISPIF_INTF_CMD_1_VALUE, b + ISPIF_INTF_CMD_1);
}

static void camss_vfe_program_buffers(struct camss *cam, int slot, int chroma_slot,
				      dma_addr_t dma)
{
	const struct camss_output *out = cam->output;
	void __iomem *b = cam->vfe;

	writel(dma, b + (slot == SLOT_PING ? VFE_WM_PING(out->luma_wm) :
					     VFE_WM_PONG(out->luma_wm)));
	if (out->chroma_offset)
		writel(dma + out->chroma_offset,
		       b + (chroma_slot == SLOT_PING ?
			    VFE_WM_PING(out->chroma_wm) :
			    VFE_WM_PONG(out->chroma_wm)));
}

static u32 camss_vfe_reg_update_value(struct camss *cam)
{
	return camss_uses_pix(cam) ? VFE_REG_UPDATE_PIX : VFE_REG_UPDATE_CMD_VALUE;
}

/* Raw dump interface: the sensor data goes to memory unprocessed. */
static void camss_vfe_config_rdi(struct camss *cam)
{
	void __iomem *b = cam->vfe;

	writel(VFE_IRQ_COMPOSITE_MASK_VALUE, b + VFE_IRQ_COMPOSITE_MASK);
	writel(VFE_BUS_CFG_DEFAULT, b + VFE_BUS_CFG);
	writel(VFE_BUS_XBAR_CFG0_VALUE, b + VFE_BUS_XBAR_CFG0);
	writel(VFE_BUS_XBAR_CFG1_VALUE, b + VFE_BUS_XBAR_CFG1);
	writel(VFE_BUS_OUTPUT_CFG_1_VALUE, b + VFE_BUS_OUTPUT_CFG_1);

	writel(VFE_RDI0_CFG_DEFAULT, b + VFE_RDI0_CFG);
	writel(VFE_RDI1_CFG_DEFAULT, b + VFE_RDI1_CFG);

	writel(VFE_WM_ENABLE, b + VFE_WM2_CFG);
	writel(VFE_WM2_UB_VALUE, b + VFE_WM2_UB);
	writel(VFE_WM2_IMAGE_SIZE_VALUE, b + VFE_WM2_IMAGE_SIZE);
	writel(VFE_WM2_BUFFER_CFG_DEFAULT, b + VFE_WM2_BUFFER_CFG);
	writel(VFE_WM_ENABLE, b + VFE_WM3_CFG);
	writel(VFE_WM3_UB_VALUE, b + VFE_WM3_UB);
	writel(VFE_WM3_IMAGE_SIZE_VALUE, b + VFE_WM3_IMAGE_SIZE);
	writel(VFE_WM3_BUFFER_CFG_DEFAULT, b + VFE_WM3_BUFFER_CFG);

	writel(VFE_WM_ENABLE, b + VFE_WM4_CFG);
	writel(cam->wm4_scratch_dma, b + VFE_WM4_PING);
	writel(cam->wm4_scratch_dma + VFE_WM4_SLOT_SIZE, b + VFE_WM4_PONG);
	writel(VFE_WM4_UB_VALUE, b + VFE_WM4_UB);
	writel(VFE_WM4_IMAGE_SIZE_VALUE, b + VFE_WM4_IMAGE_SIZE);
	writel(VFE_WM4_BUFFER_CFG_DEFAULT, b + VFE_WM4_BUFFER_CFG);

	if (cam->input) {
		/* One RDI0 stream, CID0, using WM2 only. */
		writel(0, b + VFE_WM3_CFG);
		writel(0, b + VFE_WM4_CFG);
		writel(0, b + VFE_RDI1_CFG);
		writel(BIT(2), b + VFE_RDI0_CFG);
		/* RDI0 -> WM2; the rear profile uses the same writer. */
		writel(VFE_BUS_XBAR_CFG1_VALUE, b + VFE_BUS_XBAR_CFG1);
		writel(0, b + VFE_IRQ_COMPOSITE_MASK);
		writel((DIV_ROUND_UP(FRONT_WIDTH * 10, 128) - 1) << 16 |
		       (FRONT_HEIGHT - 1), b + VFE_WM2_IMAGE_SIZE);
		writel((FRONT_STRIDE / 8) << 16 | (FRONT_HEIGHT - 1) << 4 | 3,
		       b + VFE_WM2_BUFFER_CFG);
		/* VFE 3.3 BUS_IO_FORMAT_CFG lives at 0x6f8 (downstream). */
		writel(0, b + VFE_RAW_IO_FORMAT);
	}
}

static void camss_vfe_dmi_select(struct camss *cam, u32 table)
{
	writel(VFE_DMI_CFG_AUTO_INCREMENT | table, cam->vfe + VFE_DMI_CFG);
	writel(0, cam->vfe + VFE_DMI_ADDR);
}

/*
 * Subtract the sensor's black level and stretch the remaining range back to
 * full scale. All four Bayer channels use the same curve.
 */
static void camss_vfe_load_black_level(struct camss *cam)
{
	const u32 black = FRONT_PIPE_BLACK_LEVEL;
	const u32 range = VFE_LINEARIZATION_MAX - black;
	const u32 slope = DIV_ROUND_CLOSEST(VFE_LINEARIZATION_MAX *
					    VFE_LINEARIZATION_SLOPE_UNITY,
					    range);
	u32 knee[VFE_LINEARIZATION_KNEES];
	unsigned int i, channel;

	for (i = 0; i < VFE_LINEARIZATION_KNEES; i++)
		knee[i] = black + i * VFE_LINEARIZATION_KNEE_STEP;

	writel(0, cam->vfe + VFE_LINEARIZATION_BANK_SEL);
	/* Each word holds two knees, so a channel repeats every four words. */
	for (i = 0; i < VFE_LINEARIZATION_KNEE_WORDS; i++) {
		unsigned int first = 2 * (i % 4);

		writel(VFE_LINEARIZATION_KNEE_PAIR(knee[first], knee[first + 1]),
		       cam->vfe + VFE_LINEARIZATION_KNEE(i));
	}

	camss_vfe_dmi_select(cam, VFE_DMI_LINEARIZATION_BANK0);
	/* The segment below the first knee, the black level, stays at zero. */
	for (i = 0; i <= VFE_LINEARIZATION_KNEES; i++) {
		u32 entry = 0;

		if (i) {
			u32 base = DIV_ROUND_CLOSEST((knee[i - 1] - black) *
						     VFE_LINEARIZATION_MAX,
						     range);

			entry = VFE_LINEARIZATION_ENTRY(base, slope);
		}
		for (channel = 0; channel < VFE_LINEARIZATION_CHANNELS; channel++)
			writel(entry, cam->vfe + VFE_DMI_DATA_LO);
	}
	camss_vfe_dmi_select(cam, VFE_DMI_NONE);
}

/*
 * The sRGB transfer function, 255 * srgb(i / 1023), at i = 0, 16, 32, ...,
 * 1008 and at 1023.
 */
static const u8 camss_srgb_curve[VFE_GAMMA_ENTRIES + 1] = {
	0, 34, 49, 61, 71, 79, 86, 93, 99, 105, 110, 115,
	120, 125, 129, 133, 137, 141, 145, 148, 152, 155, 158, 162,
	165, 168, 171, 174, 177, 179, 182, 185, 188, 190, 193, 195,
	198, 200, 203, 205, 207, 210, 212, 214, 216, 218, 221, 223,
	225, 227, 229, 231, 233, 235, 237, 239, 241, 242, 244, 246,
	248, 250, 252, 253, 255,
};

static void camss_vfe_load_gamma(struct camss *cam)
{
	unsigned int i, channel;

	writel(0, cam->vfe + VFE_GAMMA_BANK_SEL);
	for (channel = 0; channel < VFE_GAMMA_CHANNELS; channel++) {
		camss_vfe_dmi_select(cam, VFE_DMI_GAMMA_BANK0(channel));
		for (i = 0; i < VFE_GAMMA_ENTRIES; i++) {
			u32 value = camss_srgb_curve[i];
			u32 step = camss_srgb_curve[i + 1] - value;

			writel(VFE_GAMMA_ENTRY(value, step),
			       cam->vfe + VFE_DMI_DATA_LO);
		}
		camss_vfe_dmi_select(cam, VFE_DMI_NONE);
	}
}

/*
 * TEMPORARY, DO NOT UPSTREAM: one colour matrix from the vendor's proprietary
 * S5K6B2YX preview tuning library. Userspace should provide the matrix, and
 * these values must not be redistributed.
 */
static const s16 temp_front_colour_matrix[VFE_COLOR_CORRECT_COEFS] = {
	/* from G,  B,    R */
	181,	-10,	-43,	/* G out */
	-115,	232,	11,	/* B out */
	-133,	23,	238,	/* R out */
};

static void camss_vfe_load_temp_colour_matrix(struct camss *cam)
{
	unsigned int i;

	for (i = 0; i < VFE_COLOR_CORRECT_WORDS; i++) {
		u32 value = 0;

		if (i < VFE_COLOR_CORRECT_COEFS)
			value = temp_front_colour_matrix[i] &
				VFE_COLOR_CORRECT_COEF_MASK;
		writel(value, cam->vfe + VFE_COLOR_CORRECT(i));
	}
}

/*
 * Pixel pipeline for the front camera: CAMIF, linearization, demux, demosaic,
 * colour correction, gamma, colour conversion and 4:2:0 subsampling, written as NV12 by WM0 (Y)
 * and WM1 (CbCr).
 * The demosaic coefficient registers are left at their reset value of zero.
 */
static void camss_vfe_config_pix(struct camss *cam)
{
	void __iomem *b = cam->vfe;
	unsigned int i;

	writel(0, b + VFE_RDI0_CFG);
	writel(0, b + VFE_RDI1_CFG);
	writel(0, b + VFE_IRQ_COMPOSITE_MASK);
	writel(VFE_BUS_CFG_DEFAULT, b + VFE_BUS_CFG);
	writel(VFE_XBAR_WM(0, VFE_XBAR_SRC_PIX_Y) |
	       VFE_XBAR_WM(1, VFE_XBAR_SRC_PIX_CBCR), b + VFE_BUS_XBAR_CFG0);
	writel(0, b + VFE_BUS_XBAR_CFG1);
	writel(0, b + VFE_BUS_OUTPUT_CFG_1);
	writel(0, b + VFE_RAW_IO_FORMAT);

	writel(VFE_PIX_Y_UB_VALUE, b + VFE_WM_UB(0));
	writel(VFE_WM_IMAGE_SIZE_VAL(FRONT_WIDTH, FRONT_HEIGHT),
	       b + VFE_WM_IMAGE_SIZE(0));
	writel(VFE_WM_BUFFER_CFG_VAL(FRONT_NV12_STRIDE, FRONT_HEIGHT),
	       b + VFE_WM_BUFFER_CFG(0));
	writel(VFE_WM_CFG_LINE_BASED_ENABLE, b + VFE_WM_CFG(0));
	writel(VFE_PIX_CBCR_UB_VALUE, b + VFE_WM_UB(1));
	writel(VFE_WM_IMAGE_SIZE_VAL(FRONT_WIDTH, FRONT_HEIGHT / 2),
	       b + VFE_WM_IMAGE_SIZE(1));
	writel(VFE_WM_BUFFER_CFG_VAL(FRONT_NV12_STRIDE, FRONT_HEIGHT / 2),
	       b + VFE_WM_BUFFER_CFG(1));
	writel(VFE_WM_CFG_LINE_BASED_ENABLE, b + VFE_WM_CFG(1));

	/* The whole sensor frame goes into the pipeline. */
	writel(VFE_CAMIF_CFG_OUTPUT_TO_VFE, b + VFE_CAMIF_CFG);
	writel(0, b + VFE_CAMIF_EFS_CFG);
	writel(FRONT_HEIGHT << 16 | FRONT_WIDTH, b + VFE_CAMIF_FRAME_CFG);
	writel(FRONT_WIDTH - 1, b + VFE_CAMIF_WINDOW_WIDTH_CFG);
	writel(FRONT_HEIGHT - 1, b + VFE_CAMIF_WINDOW_HEIGHT_CFG);
	writel(0xffffffff, b + VFE_CAMIF_SUBSAMPLE_CFG);
	writel(0, b + VFE_CAMIF_SUBSAMPLE2_CFG);
	writel(0x3fff3fff, b + VFE_CAMIF_IRQ_SUBSAMPLE_CFG);

	writel(VFE_CORE_CFG_PATTERN_GRBG, b + VFE_CORE_CFG);
	writel(VFE_MODULE_CFG_LINEARIZATION |
	       VFE_MODULE_CFG_DEMUX | VFE_MODULE_CFG_DEMOSAIC |
	       VFE_MODULE_CFG_COLOR_CORRECTION |
	       VFE_MODULE_CFG_GAMMA | VFE_MODULE_CFG_RGB_TO_YCBCR |
	       VFE_MODULE_CFG_CHROMA_420,
	       b + VFE_MODULE_CFG);

	writel(VFE_DEMUX_CFG_PERIOD_BAYER, b + VFE_DEMUX_CFG);
	writel(TEMP_FRONT_WB_GAIN_RB, b + VFE_DEMUX_GAIN_RB);
	writel(VFE_DEMUX_GAIN_UNITY, b + VFE_DEMUX_GAIN_G);
	writel(VFE_DEMUX_EVEN_CFG_GRBG, b + VFE_DEMUX_EVEN_CFG);
	writel(VFE_DEMUX_ODD_CFG_GRBG, b + VFE_DEMUX_ODD_CFG);
	writel(0, b + VFE_DEMOSAIC_CFG);

	/*
	 * BT.601 full range in 1/256 units: Y = .299 R + .587 G + .114 B,
	 * A = C = .5, B_COEF = -.3375 and D_COEF = -.1626.
	 */
	writel(77, b + VFE_CSC_R_TO_Y);
	writel(150, b + VFE_CSC_G_TO_Y);
	writel(29, b + VFE_CSC_B_TO_Y);
	writel(0, b + VFE_CSC_LUMA_OFFSET);
	writel(VFE_CSC_PAIR(128), b + VFE_CSC_A);
	writel(VFE_CSC_PAIR(-86), b + VFE_CSC_B_COEF);
	writel(VFE_CSC_PAIR(128), b + VFE_CSC_C);
	writel(VFE_CSC_PAIR(-42), b + VFE_CSC_D_COEF);
	writel(128 << 16 | 128, b + VFE_CSC_CHROMA_OFFSET);

	writel(VFE_CHROMA_SUBSAMPLE_H | VFE_CHROMA_SUBSAMPLE_V,
	       b + VFE_CHROMA_SUBSAMPLE_CFG);
	writel(0, b + VFE_CHROMA_SUBSAMPLE_CROP_0);
	writel(0, b + VFE_CHROMA_SUBSAMPLE_CROP_1);

	for (i = 0; i < VFE_FRAMEDROP_OUTPUTS; i++) {
		writel(VFE_FRAMEDROP_PERIOD_MAX, b + VFE_FRAMEDROP_OUTPUT(i));
		writel(VFE_FRAMEDROP_PERIOD_MAX, b + VFE_FRAMEDROP_OUTPUT(i) + 4);
		writel(~0U, b + VFE_FRAMEDROP_OUTPUT(i) + 8);
		writel(~0U, b + VFE_FRAMEDROP_OUTPUT(i) + 12);
	}

	writel(VFE_CLAMP_FULL_RANGE_MAX, b + VFE_CLAMP_MAX_CFG);
	writel(0, b + VFE_CLAMP_MIN_CFG);

	camss_vfe_load_black_level(cam);
	camss_vfe_load_gamma(cam);
	camss_vfe_load_temp_colour_matrix(cam);

	/* Line based writers have to load their sizes before CAMIF starts. */
	writel(VFE_BUS_CMD_RELOAD_WM(0) | VFE_BUS_CMD_RELOAD_WM(1),
	       b + VFE_BUS_CMD);
}

static int camss_vfe_config(struct camss *cam)
{
	void __iomem *b = cam->vfe;
	int i, wm;

	writel(0, b + VFE_IRQ_MASK_0);
	writel(0, b + VFE_IRQ_MASK_1);
	writel(1, b + VFE_GLOBAL_RESET);
	for (i = 0; i < CAMSS_RESET_RETRIES; i++) {
		if (readl(b + VFE_IRQ_STATUS_1) & VFE_RESET_DONE)
			break;
		usleep_range(CAMSS_RESET_POLL_MIN_US, CAMSS_RESET_POLL_MAX_US);
	}
	writel(VFE_RESET_DONE_MASK, b + VFE_IRQ_CLEAR_1);

	/*
	 * The global reset leaves the write masters as they were. One left
	 * enabled by an earlier stream would keep its old buffer address and
	 * FIFO space, so disable them all before setting up this stream.
	 */
	for (wm = 0; wm < VFE_WM_COUNT; wm++)
		writel(0, b + VFE_WM_CFG(wm));

	writel(VFE_IRQ_ALL, b + VFE_IRQ_CLEAR_0);
	writel(VFE_IRQ_ALL, b + VFE_IRQ_CLEAR_1);
	writel(VFE_IRQ_ACK, b + VFE_IRQ_CMD);
	writel(VFE_CGC_OVERRIDE_VALUE, b + VFE_CGC_OVERRIDE);
	writel(cam->output->irq_mask0, b + VFE_IRQ_MASK_0);
	writel(VFE_IRQ_MASK_1_VALUE, b + VFE_IRQ_MASK_1);

	if (!cam->slot[SLOT_PING])
		return -EINVAL;
	camss_vfe_program_buffers(cam, SLOT_PING, SLOT_PING,
		vb2_dma_contig_plane_dma_addr(&cam->slot[SLOT_PING]->vb2_buf, 0));

	camss_vfe_program_buffers(cam, SLOT_PONG, SLOT_PONG,
		cam->slot[SLOT_PONG] ?
		vb2_dma_contig_plane_dma_addr(&cam->slot[SLOT_PONG]->vb2_buf, 0) :
		cam->sink_dma);

	if (camss_uses_pix(cam))
		camss_vfe_config_pix(cam);
	else
		camss_vfe_config_rdi(cam);

	writel(VFE_CAMIF_COMMAND_VALUE, b + VFE_CAMIF_COMMAND);
	writel(VFE_AXI_CFG_DEFAULT, b + VFE_AXI_CFG);
	writel(VFE_PIXEL_IF_CFG_DEFAULT, b + VFE_PIXEL_IF_CFG);
	writel(VFE_BUS_CMD_VALUE, b + VFE_BUS_CMD);
	writel(camss_vfe_reg_update_value(cam), b + VFE_REG_UPDATE_CMD);

	return i < CAMSS_RESET_RETRIES ? 0 : -ETIMEDOUT;
}

/* A writer's set ping/pong bit identifies pong as its active slot. */
static void camss_frame_done(struct camss *cam, u64 timestamp)
{
	struct vb2_v4l2_buffer *done;
	struct camss_buffer *buf;
	dma_addr_t dma;
	u32 pp;
	int completed, chroma_completed;

	pp = readl(cam->vfe + VFE_BUS_PING_PONG_STATUS);
	completed = (pp & BIT(cam->output->luma_wm)) ? SLOT_PING : SLOT_PONG;
	chroma_completed = (pp & BIT(cam->output->chroma_wm)) ?
		SLOT_PING : SLOT_PONG;

	/* Prime both rear bank pairs before returning complete frames. */
	if (cam->skip_frames) {
		cam->skip_frames--;
		if (!cam->input) {
			done = cam->slot[completed];
			dma = done ?
				vb2_dma_contig_plane_dma_addr(&done->vb2_buf, 0) :
				cam->sink_dma;
			camss_vfe_program_buffers(cam, completed,
						  chroma_completed, dma);
		}
		return;
	}

	spin_lock(&cam->buf_lock);
	done = cam->slot[completed];
	buf = list_first_entry_or_null(&cam->buf_list,
				       struct camss_buffer, list);
	if (buf)
		list_del(&buf->list);
	cam->slot[completed] = buf ? &buf->vb : NULL;
	/* Ping/pong addresses are live; REG_UPDATE races the SOF address latch. */
	dma = buf ?
		vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0) :
		cam->sink_dma;
	camss_vfe_program_buffers(cam, completed, chroma_completed, dma);
	spin_unlock(&cam->buf_lock);

	if (done) {
		done->vb2_buf.timestamp = timestamp;
		done->sequence = cam->sequence;
		vb2_buffer_done(&done->vb2_buf, VB2_BUF_STATE_DONE);
	}
	/* A frame written to the sink buffer was dropped: count it. */
	cam->sequence++;
}

/* Only enabled while streaming: the VFE registers need their clocks. */
static irqreturn_t camss_vfe_isr(int irq, void *dev_id)
{
	struct camss *cam = dev_id;
	const struct camss_output *out = cam->output;
	irqreturn_t ret = IRQ_NONE;
	unsigned int pass;

	/* Look again so that an event raised meanwhile cannot be left pending. */
	for (pass = 0; pass < CAMSS_IRQ_MAX_PASSES; pass++) {
		u32 status0 = readl(cam->vfe + VFE_IRQ_STATUS_0);
		u32 status1 = readl(cam->vfe + VFE_IRQ_STATUS_1);
		u64 timestamp = ktime_get_ns();

		if (!(status0 & out->irq_mask0) &&
		    !(status1 & VFE_IRQ_MASK_1_VALUE))
			break;

		writel(status0, cam->vfe + VFE_IRQ_CLEAR_0);
		writel(status1, cam->vfe + VFE_IRQ_CLEAR_1);
		writel(VFE_IRQ_ACK, cam->vfe + VFE_IRQ_CMD);
		ret = IRQ_HANDLED;

		/* Separate writers can finish in different interrupts. */
		cam->done_irqs_seen |= status0 & out->done_irqs;
		if (cam->done_irqs_seen == out->done_irqs) {
			cam->done_irqs_seen = 0;
			camss_frame_done(cam, timestamp);
		}
	}

	return ret;
}

static int camss_queue_setup(struct vb2_queue *q,
			     unsigned int *num_buffers,
			     unsigned int *num_planes,
			     unsigned int sizes[],
			     struct device *alloc_devs[])
{
	struct camss *cam = vb2_get_drv_priv(q);

	if (*num_planes)
		return *num_planes != 1 || sizes[0] < camss_frame_size(cam) ? -EINVAL : 0;
	*num_planes = 1;
	sizes[0] = camss_frame_size(cam);
	return 0;
}

static int camss_buf_prepare(struct vb2_buffer *vb)
{
	struct camss *cam = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < camss_frame_size(cam))
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, camss_frame_size(cam));
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static void camss_buf_queue(struct vb2_buffer *vb)
{
	struct camss *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct camss_buffer *buf = to_camss_buffer(to_vb2_v4l2_buffer(vb));
	unsigned long flags;

	spin_lock_irqsave(&cam->buf_lock, flags);
	list_add_tail(&buf->list, &cam->buf_list);
	spin_unlock_irqrestore(&cam->buf_lock, flags);
}

static void camss_return_buffers(struct camss *cam, unsigned int state)
{
	struct camss_buffer *buf, *tmp;
	int i;

	list_for_each_entry_safe(buf, tmp, &cam->buf_list, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	for (i = 0; i < 2; i++) {
		if (cam->slot[i]) {
			vb2_buffer_done(&cam->slot[i]->vb2_buf, state);
			cam->slot[i] = NULL;
		}
	}
}

static int camss_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct camss *cam = vb2_get_drv_priv(q);
	struct camss_buffer *buf;
	unsigned long flags;
	int ret = 0, i;

	if (!cam->sensor) {
		ret = -ENODEV;
		goto err_return;
	}
	if (!cam->input)
		cam->output = &camss_rear_nv21;
	else if (camss_uses_pix(cam))
		cam->output = &camss_front_nv12;
	else
		cam->output = &camss_front_raw;
	cam->done_irqs_seen = 0;
	ret = camss_select_csi(cam);
	if (ret)
		goto err_return;

	spin_lock_irqsave(&cam->buf_lock, flags);
	for (i = 0; i < 2; i++) {
		buf = list_first_entry_or_null(&cam->buf_list,
					       struct camss_buffer, list);
		if (!buf)
			break;
		list_del(&buf->list);
		cam->slot[i] = &buf->vb;
	}
	spin_unlock_irqrestore(&cam->buf_lock, flags);
	if (!cam->slot[SLOT_PING]) {
		ret = -EINVAL;
		goto err_return;
	}

	ret = camss_clks_on(cam);
	if (ret)
		goto err_return;

	camss_csiphy_config(cam);
	camss_csid_config(cam);
	camss_ispif_config(cam);
	ret = camss_vfe_config(cam);
	if (ret)
		goto err_clks_off;

	cam->skip_frames = cam->input ? 1 : 2;
	cam->sequence = 0;
	enable_irq(cam->irq);

	ret = v4l2_subdev_call(cam->sensor, video, s_stream, 1);
	if (ret)
		goto err_irq_off;

	writel(VFE_BUS_CMD_VALUE, cam->vfe + VFE_BUS_CMD);
	writel(camss_vfe_reg_update_value(cam), cam->vfe + VFE_REG_UPDATE_CMD);

	return 0;

err_irq_off:
	disable_irq(cam->irq);
err_clks_off:
	camss_clks_off(cam);
err_return:
	camss_return_buffers(cam, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void camss_stop_streaming(struct vb2_queue *q)
{
	struct camss *cam = vb2_get_drv_priv(q);

	/* Waits for a running handler, which must not outlive the clocks. */
	disable_irq(cam->irq);
	v4l2_subdev_call(cam->sensor, video, s_stream, 0);
	camss_clks_off(cam);
	camss_return_buffers(cam, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops camss_vb2_ops = {
	.queue_setup = camss_queue_setup,
	.buf_prepare = camss_buf_prepare,
	.buf_queue = camss_buf_queue,
	.start_streaming = camss_start_streaming,
	.stop_streaming = camss_stop_streaming,
};

static int camss_vidioc_querycap(struct file *file, void *priv,
				 struct v4l2_capability *cap)
{
	struct camss *cam = video_drvdata(file);

	strscpy(cap->driver, "msm8960-camss", sizeof(cap->driver));
	strscpy(cap->card, "msm8960-camss", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(cam->dev));
	cap->capabilities = cap->device_caps | V4L2_CAP_DEVICE_CAPS;
	return 0;
}

static const struct v4l2_pix_format *camss_format_by_fourcc(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_NV21:
		return &m10mo_pix_fmt;
	case V4L2_PIX_FMT_SGRBG10P:
		return &front_pix_fmt;
	case V4L2_PIX_FMT_NV12:
		return &front_nv12_pix_fmt;
	default:
		return NULL;
	}
}

static int camss_link_setup(struct media_entity *entity,
			    const struct media_pad *local,
			    const struct media_pad *remote, u32 flags)
{
	struct video_device *vdev = container_of(entity, struct video_device, entity);
	struct camss *cam = video_get_drvdata(vdev);
	unsigned int input;
	int ret = 0;

	mutex_lock(&cam->lock);
	if (vb2_is_busy(&cam->vbq)) {
		ret = -EBUSY;
		goto unlock;
	}
	for (input = 0; input < ARRAY_SIZE(cam->sensors); input++)
		if (cam->sensors[input] && &cam->sensors[input]->entity == remote->entity)
			break;
	if (input == ARRAY_SIZE(cam->sensors)) {
		ret = -EINVAL;
		goto unlock;
	}
	if (flags & MEDIA_LNK_FL_ENABLED) {
		if (cam->sensor && cam->sensor != cam->sensors[input]) {
			ret = -EBUSY;
			goto unlock;
		}
		cam->input = input;
		cam->sensor = cam->sensors[input];
		cam->sequence = 0;
	} else if (cam->sensor == cam->sensors[input]) {
		cam->sensor = NULL;
	}
unlock:
	mutex_unlock(&cam->lock);
	return ret;
}

static const struct media_entity_operations camss_entity_ops = {
	.link_setup = camss_link_setup,
};

static int camss_vidioc_enum_fmt(struct file *file, void *priv,
				 struct v4l2_fmtdesc *f)
{
	static const u32 all[] = {
		V4L2_PIX_FMT_NV21, V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_SGRBG10P,
	};

	/* MC enumeration describes capabilities, independent of active links. */
	switch (f->mbus_code) {
	case 0:
		if (f->index >= ARRAY_SIZE(all))
			return -EINVAL;
		f->pixelformat = all[f->index];
		break;
	case MEDIA_BUS_FMT_UYVY8_2X8:
		if (f->index)
			return -EINVAL;
		f->pixelformat = V4L2_PIX_FMT_NV21;
		break;
	case MEDIA_BUS_FMT_SGRBG10_1X10:
		if (f->index > 1)
			return -EINVAL;
		f->pixelformat = f->index ? V4L2_PIX_FMT_SGRBG10P :
					    V4L2_PIX_FMT_NV12;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int camss_vidioc_g_fmt(struct file *file, void *priv,
			      struct v4l2_format *f)
{
	f->fmt.pix = *camss_current_format(video_drvdata(file));
	return 0;
}

static int camss_vidioc_try_fmt(struct file *file, void *priv,
				struct v4l2_format *f)
{
	const struct v4l2_pix_format *fmt =
		camss_format_by_fourcc(f->fmt.pix.pixelformat);

	/* Format probing must not depend on which sensor link is enabled. */
	f->fmt.pix = fmt ? *fmt : *camss_current_format(video_drvdata(file));
	return 0;
}

static int camss_vidioc_s_fmt(struct file *file, void *priv,
			      struct v4l2_format *f)
{
	struct camss *cam = video_drvdata(file);
	const struct v4l2_pix_format *fmt =
		camss_format_by_fourcc(f->fmt.pix.pixelformat);

	if (vb2_is_busy(&cam->vbq))
		return -EBUSY;
	/*
	 * The enabled sensor link selects the camera. Only the front one has a
	 * choice of formats.
	 */
	if (cam->input && (fmt == &front_pix_fmt || fmt == &front_nv12_pix_fmt))
		cam->front_fmt = fmt;
	f->fmt.pix = *camss_current_format(cam);
	return 0;
}

static int camss_vidioc_enum_framesizes(struct file *file, void *priv,
					struct v4l2_frmsizeenum *fsize)
{
	const struct v4l2_pix_format *fmt = camss_format_by_fourcc(fsize->pixel_format);

	if (fsize->index || !fmt)
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fsize->discrete.width = fmt->width;
	fsize->discrete.height = fmt->height;
	return 0;
}

static int camss_vidioc_enum_frameintervals(struct file *file, void *priv,
					    struct v4l2_frmivalenum *fival)
{
	const struct v4l2_pix_format *fmt = camss_format_by_fourcc(fival->pixel_format);

	if (fival->index || !fmt || fival->width != fmt->width ||
	    fival->height != fmt->height)
		return -EINVAL;
	fival->type = V4L2_FRMIVAL_TYPE_DISCRETE;
	fival->discrete.numerator = 1;
	fival->discrete.denominator = M10MO_FPS;
	return 0;
}

static int camss_vidioc_g_parm(struct file *file, void *priv,
			       struct v4l2_streamparm *parm)
{
	if (parm->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	memset(&parm->parm, 0, sizeof(parm->parm));
	parm->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	parm->parm.capture.timeperframe.numerator = 1;
	parm->parm.capture.timeperframe.denominator = M10MO_FPS;
	return 0;
}

static int camss_vidioc_s_parm(struct file *file, void *priv,
			       struct v4l2_streamparm *parm)
{

	return camss_vidioc_g_parm(file, priv, parm);
}

static const struct v4l2_ioctl_ops camss_ioctl_ops = {
	.vidioc_querycap = camss_vidioc_querycap,
	.vidioc_enum_fmt_vid_cap = camss_vidioc_enum_fmt,
	.vidioc_g_fmt_vid_cap = camss_vidioc_g_fmt,
	.vidioc_try_fmt_vid_cap = camss_vidioc_try_fmt,
	.vidioc_s_fmt_vid_cap = camss_vidioc_s_fmt,
	.vidioc_enum_framesizes = camss_vidioc_enum_framesizes,
	.vidioc_enum_frameintervals = camss_vidioc_enum_frameintervals,
	.vidioc_g_parm = camss_vidioc_g_parm,
	.vidioc_s_parm = camss_vidioc_s_parm,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations camss_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
	.poll = vb2_fop_poll,
};

static int camss_bound(struct v4l2_async_notifier *nf,
		       struct v4l2_subdev *sd,
		       struct v4l2_async_connection *asc)
{
	struct camss *cam = container_of(nf, struct camss, notifier);
	struct camss_connection *conn = container_of(asc, struct camss_connection, asc);
	int ret;

	ret = media_create_pad_link(&sd->entity, 0, &cam->vdev.entity, 0,
				   cam->input == conn->input ? MEDIA_LNK_FL_ENABLED : 0);
	if (ret)
		return ret;
	cam->sensors[conn->input] = sd;
	if (cam->input == conn->input)
		cam->sensor = sd;
	dev_info(cam->dev, "input %u bound to %s\n", conn->input, sd->name);
	return v4l2_device_register_subdev_nodes(&cam->v4l2);
}

static void camss_unbind(struct v4l2_async_notifier *nf,
			 struct v4l2_subdev *sd,
			 struct v4l2_async_connection *asc)
{
	struct camss *cam = container_of(nf, struct camss, notifier);
	struct camss_connection *conn = container_of(asc, struct camss_connection, asc);

	cam->sensors[conn->input] = NULL;
	if (cam->input == conn->input)
		cam->sensor = NULL;
}

static const struct v4l2_async_notifier_operations camss_notifier_ops = {
	.bound = camss_bound,
	.unbind = camss_unbind,
};

static int camss_parse_sensor(struct camss *cam)
{
	struct camss_connection *conn;
	struct device_node *ep;
	int input = 0;

	v4l2_async_nf_init(&cam->notifier, &cam->v4l2);
	cam->notifier.ops = &camss_notifier_ops;
	for_each_endpoint_of_node(cam->dev->of_node, ep) {
		if (input >= ARRAY_SIZE(cam->sensors)) {
			of_node_put(ep);
			return -EINVAL;
		}
		conn = v4l2_async_nf_add_fwnode_remote(&cam->notifier,
					      of_fwnode_handle(ep),
					      struct camss_connection);
		if (IS_ERR(conn)) {
			of_node_put(ep);
			return PTR_ERR(conn);
		}
		conn->input = input++;
	}
	if (!input)
		return -ENODEV;
	return v4l2_async_nf_register(&cam->notifier);
}

static int camss_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *mmcc_np;
	struct camss *cam;
	struct resource *res;
	int ret, i;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	cam->dev = dev;
	cam->front_fmt = &front_nv12_pix_fmt;
	cam->vdda = devm_regulator_get(dev, "vdda");
	if (IS_ERR(cam->vdda))
		return dev_err_probe(dev, PTR_ERR(cam->vdda), "receiver analog supply\n");
	platform_set_drvdata(pdev, cam);
	mutex_init(&cam->lock);
	spin_lock_init(&cam->buf_lock);
	INIT_LIST_HEAD(&cam->buf_list);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	cam->vfe = devm_ioremap_resource(dev, res);
	if (IS_ERR(cam->vfe))
		return PTR_ERR(cam->vfe);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	cam->csid = devm_ioremap_resource(dev, res);
	if (IS_ERR(cam->csid))
		return PTR_ERR(cam->csid);
	cam->csi_base = cam->csid;
	cam->ispif = cam->csid + CSI_ISPIF_OFFSET;
	cam->csiphy = cam->csid + CSI_CSIPHY_OFFSET;

	cam->irq = platform_get_irq(pdev, 0);
	if (cam->irq < 0)
		return cam->irq;
	ret = devm_request_irq(dev, cam->irq, camss_vfe_isr, IRQF_NO_AUTOEN,
			       "msm8960-camss", cam);
	if (ret)
		return dev_err_probe(dev, ret, "VFE interrupt\n");

	mmcc_np = of_find_compatible_node(NULL, NULL, "qcom,mmcc-apq8064");
	if (!mmcc_np)
		return -ENODEV;
	cam->mmcc = of_iomap(mmcc_np, 0);
	of_node_put(mmcc_np);
	if (IS_ERR(cam->mmcc))
		return PTR_ERR(cam->mmcc);

	ret = devm_clk_bulk_get_all(dev, &cam->clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "clocks\n");
	cam->nclks = ret;
	for (i = 0; i < cam->nclks; i++) {
		const char *id = cam->clks[i].id;

		if (!strcmp(id, "csiphy_timer_src") || !strcmp(id, "csi0_src") ||
		    !strcmp(id, "csi1_src")) {
			clk_set_rate(cam->clks[i].clk, CAMSS_CSI_RATE);
		} else if (!strcmp(id, "vfe")) {

			ret = clk_set_rate(cam->clks[i].clk, CAMSS_VFE_RATE);
			if (ret) {
				ret = dev_err_probe(dev, ret, "vfe rate\n");
				goto err_mmcc;
			}
		}
	}
	camss_release_rdi_resets(cam);

	cam->rsts = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(cam->rsts)) {
		ret = PTR_ERR(cam->rsts);
		dev_err_probe(dev, ret, "resets\n");
		goto err_mmcc;
	}
	reset_control_deassert(cam->rsts);

	cam->wm4_scratch = dmam_alloc_coherent(dev, VFE_WM4_SCRATCH_SIZE,
					       &cam->wm4_scratch_dma,
					       GFP_KERNEL);
	if (!cam->wm4_scratch) {
		ret = -ENOMEM;
		goto err_mmcc;
	}

	cam->sink = dmam_alloc_coherent(dev,
					max3(M10MO_FRAME_SIZE, FRONT_FRAME_SIZE,
					     FRONT_NV12_FRAME_SIZE),
					&cam->sink_dma, GFP_KERNEL);
	if (!cam->sink) {
		ret = -ENOMEM;
		goto err_mmcc;
	}

	media_device_init(&cam->mdev);
	cam->mdev.dev = dev;
	strscpy(cam->mdev.model, "msm8960-camss", sizeof(cam->mdev.model));
	snprintf(cam->mdev.bus_info, sizeof(cam->mdev.bus_info),
		 "platform:%s", dev_name(dev));

	strscpy(cam->mdev.driver_name, "qcom-camss",
		sizeof(cam->mdev.driver_name));
	cam->v4l2.mdev = &cam->mdev;
	ret = v4l2_device_register(dev, &cam->v4l2);
	if (ret)
		goto err_mdev;
	ret = media_device_register(&cam->mdev);
	if (ret)
		goto err_v4l2;

	cam->vbq.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	cam->vbq.io_modes = VB2_MMAP | VB2_DMABUF;
	cam->vbq.dev = dev;
	cam->vbq.lock = &cam->lock;
	cam->vbq.drv_priv = cam;
	cam->vbq.buf_struct_size = sizeof(struct camss_buffer);
	cam->vbq.ops = &camss_vb2_ops;
	cam->vbq.mem_ops = &vb2_dma_contig_memops;
	cam->vbq.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	/* Park unused slots on scratch memory to protect userspace buffers. */
	cam->vbq.min_queued_buffers = 1;
	cam->vbq.gfp_flags = GFP_DMA32;
	ret = vb2_queue_init(&cam->vbq);
	if (ret)
		goto err_media;

	strscpy(cam->vdev.name, "msm8960-camss", sizeof(cam->vdev.name));
	cam->vdev.v4l2_dev = &cam->v4l2;
	cam->vdev.queue = &cam->vbq;
	cam->vdev.lock = &cam->lock;
	cam->vdev.fops = &camss_fops;
	cam->vdev.ioctl_ops = &camss_ioctl_ops;
	cam->vdev.release = video_device_release_empty;
	cam->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
		V4L2_CAP_IO_MC;

	cam->vdev.entity.function = MEDIA_ENT_F_IO_V4L;
	cam->vdev.entity.ops = &camss_entity_ops;
	cam->vpad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&cam->vdev.entity, 1, &cam->vpad);
	if (ret)
		goto err_media;

	video_set_drvdata(&cam->vdev, cam);
	ret = video_register_device(&cam->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_media;

	ret = camss_parse_sensor(cam);
	if (ret)
		dev_warn(dev, "no sensor endpoint: %d\n", ret);

	return 0;

err_media:
	media_device_unregister(&cam->mdev);
err_v4l2:
	v4l2_device_unregister(&cam->v4l2);
err_mdev:
	media_device_cleanup(&cam->mdev);
err_mmcc:
	iounmap(cam->mmcc);
	return ret;
}

static void camss_remove(struct platform_device *pdev)
{
	struct camss *cam = platform_get_drvdata(pdev);

	v4l2_async_nf_unregister(&cam->notifier);
	v4l2_async_nf_cleanup(&cam->notifier);
	video_unregister_device(&cam->vdev);
	vb2_queue_release(&cam->vbq);
	v4l2_device_unregister(&cam->v4l2);
	media_device_unregister(&cam->mdev);
	media_device_cleanup(&cam->mdev);
	camss_clks_off(cam);
	iounmap(cam->mmcc);
}

static const struct of_device_id camss_of_match[] = {
	{ .compatible = "qcom,msm8960-camss" },
	{ }
};
MODULE_DEVICE_TABLE(of, camss_of_match);

static struct platform_driver camss_driver = {
	.driver = {
		.name = "msm8960-camss",
		.of_match_table = camss_of_match,
	},
	.probe = camss_probe,
	.remove = camss_remove,
};
module_platform_driver(camss_driver);

MODULE_DESCRIPTION("Qualcomm MSM8960/APQ8064 camera datapath (CSIPHY/CSID/ISPIF/VFE)");
MODULE_LICENSE("GPL");
