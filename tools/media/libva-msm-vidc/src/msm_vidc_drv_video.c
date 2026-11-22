// SPDX-License-Identifier: GPL-2.0-only
/*
 * VA-API backend for the Qualcomm APQ8064 VIDC H.264 decoder.
 *
 * libva loads this file as msm_drv_video.so: it derives the name from the DRM
 * driver of the GPU (msm). The backend declines to initialise when the VIDC
 * decoder node does not exist, so installing it on another Qualcomm SoC is
 * harmless.
 *
 * A VA surface is a CAPTURE buffer of the msm8960-vidc V4L2 decoder, which runs
 * in decode-order mode. For every picture the backend rebuilds a valid Annex-B
 * access unit (synthesised SPS/PPS, then the application's slice NAL units
 * unchanged), queues it with the target surface's CAPTURE buffer and waits for
 * the picture. See README.md for the design.
 *
 * Only one decode context can exist at a time (the codec allows one session).
 */

#include <dirent.h>
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <fcntl.h>
#include <linux/dma-buf.h>
#include <linux/videodev2.h>

#include <va/va.h>
#include <va/va_backend.h>
#include <va/va_drmcommon.h>

#include "h264_headers.h"
#include "v4l2_session.h"

#define VIDC_DECODER_NAME	"msm8960-vidc-decoder"
#define VIDC_MIN_SIZE		128
#define VIDC_MAX_WIDTH		1920
#define VIDC_MAX_HEIGHT		1088
#define MAX_CONFIGS		8
#define MAX_SURFACES		128
#define MAX_BUFFERS		256
#define MAX_IMAGES		16
#define MAX_SLICES		128
#define MAX_TARGETS		VS_MAX_CAP
#define DEFAULT_SLOTS		20	/* CAPTURE buffers when the application gives no render targets */
#define ARRAY_SIZE(a)		(sizeof(a) / sizeof((a)[0]))

#define DRM_FORMAT_R8		0x20203852	/* 'R' '8' ' ' ' ' */
#define DRM_FORMAT_GR88		0x38385247	/* 'G' 'R' '8' '8' */

/* Token pasting helpers so the init symbol follows the libva version we build for. */
#define VIDC_CAT_(a, b, c)	a##_##b##_##c
#define VIDC_CAT(a, b, c)	VIDC_CAT_(a, b, c)
#define VIDC_INIT_NAME		VIDC_CAT(__vaDriverInit, VA_MAJOR_VERSION, VA_MINOR_VERSION)

static int vidc_debug;
static int vidc_trace;		/* MSM_VIDC_VA_DEBUG=2: one line per decoded picture */
#define DBG(fmt, ...) \
	do { \
		if (vidc_debug) \
			fprintf(stderr, "msm_vidc_va: " fmt "\n", ##__VA_ARGS__); \
	} while (0)

static const VAProfile vidc_profiles[] = {
	VAProfileH264ConstrainedBaseline,
	VAProfileH264Main,
	VAProfileH264High,
};

struct vidc_config {
	int used;
	VAProfile profile;
	VAEntrypoint entrypoint;
};

struct vidc_surface {
	int used;
	unsigned int width, height;
	int rt_index;			/* CAPTURE buffer index in the context, -1 if unbound */
};

struct vidc_vabuf {
	int used;
	VABufferType type;
	unsigned int size, num;		/* size of one element and element count */
	uint8_t *data;
	VASurfaceID surface;		/* VAImageBufferType only */
};

struct vidc_image {
	int used;
	VABufferID buf;
	unsigned int width, height, pitch, uv_offset;
};

struct vidc_slice {
	VASliceParameterBufferH264 param;
};

struct vidc_context {
	int used;
	int failed;
	VAProfile profile;
	unsigned int width, height;
	struct vs vs;
	VASurfaceID targets[MAX_TARGETS];	/* surface bound to each CAPTURE slot, 0 if free */
	unsigned int num_targets;		/* number of CAPTURE slots */
	int def_l0, def_l1;		/* inferred PPS num_ref_idx defaults, minus 1 */
	int synced;			/* the firmware has decoded a picture of this stream */
	uint8_t *au;			/* access unit assembly buffer */

	/* Picture under construction. */
	int in_picture;
	VASurfaceID target;
	int have_pic, have_iq;
	VAPictureParameterBufferH264 pic;
	VAIQMatrixBufferH264 iq;
	struct vidc_slice slices[MAX_SLICES];
	unsigned int nslices;
	uint8_t *dbuf[MAX_SLICES];
	size_t dsize[MAX_SLICES];
	unsigned int ndata;
};

struct vidc_driver {
	char video_path[64];
	pthread_mutex_t lock;
	struct vidc_config configs[MAX_CONFIGS];
	struct vidc_surface surfaces[MAX_SURFACES];
	struct vidc_vabuf bufs[MAX_BUFFERS];
	struct vidc_image images[MAX_IMAGES];
	struct vidc_context ctx;
};

static struct vidc_driver *vidc_drv(VADriverContextP ctx)
{
	return ctx->pDriverData;
}

static int vidc_profile_supported(VAProfile profile)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(vidc_profiles); i++)
		if (vidc_profiles[i] == profile)
			return 1;
	return 0;
}

static struct vidc_surface *vidc_get_surface(struct vidc_driver *drv, VASurfaceID id)
{
	if (id < 1 || id > MAX_SURFACES || !drv->surfaces[id - 1].used)
		return NULL;
	return &drv->surfaces[id - 1];
}

static struct vidc_vabuf *vidc_get_buf(struct vidc_driver *drv, VABufferID id)
{
	if (id < 1 || id > MAX_BUFFERS || !drv->bufs[id - 1].used)
		return NULL;
	return &drv->bufs[id - 1];
}

static VAStatus vidc_wait_surface(struct vidc_context *c, struct vidc_surface *s);

/* Find /dev/videoN whose V4L2 device name is the VIDC decoder. */
static int vidc_find_decoder(char *path, size_t len)
{
	struct dirent *entry;
	DIR *dir = opendir("/sys/class/video4linux");
	int found = 0;

	if (!dir)
		return 0;
	while (!found && (entry = readdir(dir))) {
		char node[320], name[64] = "";
		FILE *file;

		if (strncmp(entry->d_name, "video", 5))
			continue;
		snprintf(node, sizeof(node), "/sys/class/video4linux/%s/name", entry->d_name);
		file = fopen(node, "r");
		if (!file)
			continue;
		if (fgets(name, sizeof(name), file)) {
			name[strcspn(name, "\n")] = '\0';
			if (!strcmp(name, VIDC_DECODER_NAME)) {
				snprintf(path, len, "/dev/%s", entry->d_name);
				found = 1;
			}
		}
		fclose(file);
	}
	closedir(dir);
	return found;
}

/*
 * Sandboxed processes (Firefox's RDD) can open /dev/video* but not read sysfs,
 * so ask the nodes themselves.
 */
static int vidc_find_decoder_by_caps(char *path, size_t len)
{
	unsigned int i;

	for (i = 0; i < 64; i++) {
		struct v4l2_capability cap;
		char node[32];
		int fd, ok;

		snprintf(node, sizeof(node), "/dev/video%u", i);
		fd = open(node, O_RDWR | O_NONBLOCK | O_CLOEXEC);
		if (fd < 0)
			continue;
		memset(&cap, 0, sizeof(cap));
		ok = !ioctl(fd, VIDIOC_QUERYCAP, &cap) &&
		     !strcmp((char *)cap.driver, "msm8960-vidc") &&
		     !strcmp((char *)cap.card, "APQ8064 VIDC H.264 decoder");
		close(fd);
		if (ok) {
			snprintf(path, len, "%s", node);
			return 1;
		}
	}
	return 0;
}

/* ---- Pictures under construction ---------------------------------------- */

static void vidc_reset_picture(struct vidc_context *c)
{
	unsigned int i;

	for (i = 0; i < c->ndata; i++) {
		free(c->dbuf[i]);
		c->dbuf[i] = NULL;
	}
	c->ndata = 0;
	c->nslices = 0;
	c->have_pic = 0;
	c->have_iq = 0;
}

static void vidc_destroy_context_locked(struct vidc_driver *drv)
{
	struct vidc_context *c = &drv->ctx;
	unsigned int i;

	if (!c->used)
		return;
	vidc_reset_picture(c);
	for (i = 0; i < c->num_targets; i++) {
		struct vidc_surface *s = vidc_get_surface(drv, c->targets[i]);

		if (s)
			s->rt_index = -1;
	}
	vs_close(&c->vs);
	free(c->au);
	memset(c, 0, sizeof(*c));
}

static VAStatus vidc_terminate(VADriverContextP ctx)
{
	struct vidc_driver *drv = vidc_drv(ctx);

	if (drv) {
		vidc_destroy_context_locked(drv);
		pthread_mutex_destroy(&drv->lock);
		free(drv);
	}
	ctx->pDriverData = NULL;
	return VA_STATUS_SUCCESS;
}

/* ---- Capabilities ------------------------------------------------------- */

static VAStatus vidc_query_config_profiles(VADriverContextP ctx, VAProfile *profile_list,
					   int *num_profiles)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(vidc_profiles); i++)
		profile_list[i] = vidc_profiles[i];
	*num_profiles = ARRAY_SIZE(vidc_profiles);
	return VA_STATUS_SUCCESS;
}

static VAStatus vidc_query_config_entrypoints(VADriverContextP ctx, VAProfile profile,
					      VAEntrypoint *entrypoint_list,
					      int *num_entrypoints)
{
	if (!vidc_profile_supported(profile))
		return VA_STATUS_ERROR_UNSUPPORTED_PROFILE;
	entrypoint_list[0] = VAEntrypointVLD;
	*num_entrypoints = 1;
	return VA_STATUS_SUCCESS;
}

static VAStatus vidc_get_config_attributes(VADriverContextP ctx, VAProfile profile,
					   VAEntrypoint entrypoint,
					   VAConfigAttrib *attrib_list, int num_attribs)
{
	int i;

	if (!vidc_profile_supported(profile))
		return VA_STATUS_ERROR_UNSUPPORTED_PROFILE;
	if (entrypoint != VAEntrypointVLD)
		return VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT;
	for (i = 0; i < num_attribs; i++) {
		if (attrib_list[i].type == VAConfigAttribRTFormat)
			attrib_list[i].value = VA_RT_FORMAT_YUV420;
		else
			attrib_list[i].value = VA_ATTRIB_NOT_SUPPORTED;
	}
	return VA_STATUS_SUCCESS;
}

static VAStatus vidc_create_config(VADriverContextP ctx, VAProfile profile,
				   VAEntrypoint entrypoint, VAConfigAttrib *attrib_list,
				   int num_attribs, VAConfigID *config_id)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	VAStatus status = VA_STATUS_ERROR_ALLOCATION_FAILED;
	int i;

	if (!vidc_profile_supported(profile))
		return VA_STATUS_ERROR_UNSUPPORTED_PROFILE;
	if (entrypoint != VAEntrypointVLD)
		return VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT;
	for (i = 0; i < num_attribs; i++)
		if (attrib_list[i].type == VAConfigAttribRTFormat &&
		    !(attrib_list[i].value & VA_RT_FORMAT_YUV420))
			return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;

	pthread_mutex_lock(&drv->lock);
	for (i = 0; i < MAX_CONFIGS; i++) {
		if (drv->configs[i].used)
			continue;
		drv->configs[i] = (struct vidc_config) {
			.used = 1, .profile = profile, .entrypoint = entrypoint,
		};
		*config_id = i + 1;
		status = VA_STATUS_SUCCESS;
		break;
	}
	pthread_mutex_unlock(&drv->lock);
	return status;
}

static VAStatus vidc_destroy_config(VADriverContextP ctx, VAConfigID config_id)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	VAStatus status = VA_STATUS_ERROR_INVALID_CONFIG;

	pthread_mutex_lock(&drv->lock);
	if (config_id >= 1 && config_id <= MAX_CONFIGS && drv->configs[config_id - 1].used) {
		drv->configs[config_id - 1].used = 0;
		status = VA_STATUS_SUCCESS;
	}
	pthread_mutex_unlock(&drv->lock);
	return status;
}

static VAStatus vidc_query_config_attributes(VADriverContextP ctx, VAConfigID config_id,
					     VAProfile *profile, VAEntrypoint *entrypoint,
					     VAConfigAttrib *attrib_list, int *num_attribs)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	VAStatus status = VA_STATUS_ERROR_INVALID_CONFIG;

	pthread_mutex_lock(&drv->lock);
	if (config_id >= 1 && config_id <= MAX_CONFIGS && drv->configs[config_id - 1].used) {
		*profile = drv->configs[config_id - 1].profile;
		*entrypoint = drv->configs[config_id - 1].entrypoint;
		attrib_list[0].type = VAConfigAttribRTFormat;
		attrib_list[0].value = VA_RT_FORMAT_YUV420;
		*num_attribs = 1;
		status = VA_STATUS_SUCCESS;
	}
	pthread_mutex_unlock(&drv->lock);
	return status;
}

/* Surface constraints; applications call this before creating surfaces. */
static VAStatus vidc_query_surface_attributes(VADriverContextP ctx, VAConfigID config,
					      VASurfaceAttrib *attrib_list,
					      unsigned int *num_attribs)
{
	VASurfaceAttrib attribs[5];
	unsigned int n = 0;

	attribs[n].type = VASurfaceAttribPixelFormat;
	attribs[n].flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE;
	attribs[n].value.type = VAGenericValueTypeInteger;
	attribs[n++].value.value.i = VA_FOURCC_NV12;
	attribs[n].type = VASurfaceAttribMinWidth;
	attribs[n].flags = VA_SURFACE_ATTRIB_GETTABLE;
	attribs[n].value.type = VAGenericValueTypeInteger;
	attribs[n++].value.value.i = VIDC_MIN_SIZE;
	attribs[n].type = VASurfaceAttribMaxWidth;
	attribs[n].flags = VA_SURFACE_ATTRIB_GETTABLE;
	attribs[n].value.type = VAGenericValueTypeInteger;
	attribs[n++].value.value.i = VIDC_MAX_WIDTH;
	attribs[n].type = VASurfaceAttribMinHeight;
	attribs[n].flags = VA_SURFACE_ATTRIB_GETTABLE;
	attribs[n].value.type = VAGenericValueTypeInteger;
	attribs[n++].value.value.i = VIDC_MIN_SIZE;
	attribs[n].type = VASurfaceAttribMaxHeight;
	attribs[n].flags = VA_SURFACE_ATTRIB_GETTABLE;
	attribs[n].value.type = VAGenericValueTypeInteger;
	attribs[n++].value.value.i = VIDC_MAX_HEIGHT;

	if (!attrib_list) {
		*num_attribs = n;
		return VA_STATUS_SUCCESS;
	}
	if (*num_attribs < n) {
		*num_attribs = n;
		return VA_STATUS_ERROR_MAX_NUM_EXCEEDED;
	}
	memcpy(attrib_list, attribs, n * sizeof(attribs[0]));
	*num_attribs = n;
	return VA_STATUS_SUCCESS;
}

static VAStatus vidc_query_image_formats(VADriverContextP ctx, VAImageFormat *format_list,
					 int *num_formats)
{
	memset(&format_list[0], 0, sizeof(format_list[0]));
	format_list[0].fourcc = VA_FOURCC_NV12;
	format_list[0].byte_order = VA_LSB_FIRST;
	format_list[0].bits_per_pixel = 12;
	*num_formats = 1;
	return VA_STATUS_SUCCESS;
}

static VAStatus vidc_query_subpicture_formats(VADriverContextP ctx, VAImageFormat *format_list,
					      unsigned int *flags, unsigned int *num_formats)
{
	*num_formats = 0;
	return VA_STATUS_SUCCESS;
}

static VAStatus vidc_query_display_attributes(VADriverContextP ctx, VADisplayAttribute *attr_list,
					      int *num_attributes)
{
	*num_attributes = 0;
	return VA_STATUS_SUCCESS;
}

/* ---- Surfaces ------------------------------------------------------------ */

static VAStatus vidc_alloc_surfaces(struct vidc_driver *drv, unsigned int width,
				    unsigned int height, unsigned int num,
				    VASurfaceID *surfaces)
{
	unsigned int i, k = 0;

	if (!num || width < 1 || height < 1 || width > 4096 || height > 4096)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	pthread_mutex_lock(&drv->lock);
	for (i = 0; i < MAX_SURFACES && k < num; i++) {
		if (drv->surfaces[i].used)
			continue;
		drv->surfaces[i] = (struct vidc_surface) {
			.used = 1, .width = width, .height = height, .rt_index = -1,
		};
		surfaces[k++] = i + 1;
	}
	if (k < num) {
		while (k--)
			drv->surfaces[surfaces[k] - 1].used = 0;
		pthread_mutex_unlock(&drv->lock);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}
	pthread_mutex_unlock(&drv->lock);
	return VA_STATUS_SUCCESS;
}

static VAStatus vidc_create_surfaces2(VADriverContextP ctx, unsigned int format,
				      unsigned int width, unsigned int height,
				      VASurfaceID *surfaces, unsigned int num_surfaces,
				      VASurfaceAttrib *attrib_list, unsigned int num_attribs)
{
	unsigned int i;

	if (format != VA_RT_FORMAT_YUV420)
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
	for (i = 0; i < num_attribs; i++) {
		if (!(attrib_list[i].flags & VA_SURFACE_ATTRIB_SETTABLE))
			continue;
		switch (attrib_list[i].type) {
		case VASurfaceAttribPixelFormat:
			if (attrib_list[i].value.value.i != VA_FOURCC_NV12)
				return VA_STATUS_ERROR_INVALID_PARAMETER;
			break;
		case VASurfaceAttribMemoryType:
			if (attrib_list[i].value.value.i != VA_SURFACE_ATTRIB_MEM_TYPE_VA)
				return VA_STATUS_ERROR_INVALID_PARAMETER;
			break;
		case VASurfaceAttribExternalBufferDescriptor:
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		default:
			break;
		}
	}
	return vidc_alloc_surfaces(vidc_drv(ctx), width, height, num_surfaces, surfaces);
}

static VAStatus vidc_create_surfaces(VADriverContextP ctx, int width, int height, int format,
				     int num_surfaces, VASurfaceID *surfaces)
{
	return vidc_create_surfaces2(ctx, format, width, height, surfaces, num_surfaces, NULL, 0);
}

static VAStatus vidc_destroy_surfaces(VADriverContextP ctx, VASurfaceID *surface_list,
				      int num_surfaces)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	int i;

	pthread_mutex_lock(&drv->lock);
	for (i = 0; i < num_surfaces; i++) {
		struct vidc_surface *s = vidc_get_surface(drv, surface_list[i]);

		if (!s)
			continue;
		if (s->rt_index >= 0 && drv->ctx.used)
			drv->ctx.targets[s->rt_index] = 0;
		s->used = 0;
	}
	pthread_mutex_unlock(&drv->lock);
	return VA_STATUS_SUCCESS;
}

/* ---- Contexts -------------------------------------------------------------- */

static VAStatus vidc_create_context(VADriverContextP ctx, VAConfigID config_id,
				    int picture_width, int picture_height, int flag,
				    VASurfaceID *render_targets, int num_render_targets,
				    VAContextID *context)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	struct vidc_context *c = &drv->ctx;
	VAStatus status = VA_STATUS_SUCCESS;
	int i, ret;

	DBG("create_context: config %u, %dx%d, %d render targets", config_id, picture_width,
	    picture_height, num_render_targets);
	pthread_mutex_lock(&drv->lock);
	if (config_id < 1 || config_id > MAX_CONFIGS || !drv->configs[config_id - 1].used) {
		status = VA_STATUS_ERROR_INVALID_CONFIG;
		goto out;
	}
	if (picture_width < VIDC_MIN_SIZE || picture_height < VIDC_MIN_SIZE ||
	    picture_width > VIDC_MAX_WIDTH || picture_height > VIDC_MAX_HEIGHT) {
		status = VA_STATUS_ERROR_RESOLUTION_NOT_SUPPORTED;
		goto out;
	}
	/* Newer ffmpeg uses a dynamic pool and passes no render targets: bind lazily. */
	if (num_render_targets < 0 || num_render_targets > MAX_TARGETS) {
		status = VA_STATUS_ERROR_INVALID_PARAMETER;
		goto out;
	}
	for (i = 0; i < num_render_targets; i++) {
		if (!vidc_get_surface(drv, render_targets[i])) {
			status = VA_STATUS_ERROR_INVALID_SURFACE;
			goto out;
		}
	}
	if (c->used) {
		/* One decode session at a time: the application falls back to software. */
		DBG("context refused: a decode session is already open");
		status = VA_STATUS_ERROR_ALLOCATION_FAILED;
		goto out;
	}

	memset(c, 0, sizeof(*c));
	c->profile = drv->configs[config_id - 1].profile;
	c->width = picture_width;
	c->height = picture_height;
	ret = vs_open(&c->vs, drv->video_path, picture_width, picture_height);
	if (ret) {
		DBG("vs_open failed: %d", ret);
		memset(c, 0, sizeof(*c));
		status = ret == -EBUSY ? VA_STATUS_ERROR_ALLOCATION_FAILED :
					 VA_STATUS_ERROR_OPERATION_FAILED;
		goto out;
	}
	c->au = malloc(c->vs.out_size);
	if (!c->au) {
		vs_close(&c->vs);
		memset(c, 0, sizeof(*c));
		status = VA_STATUS_ERROR_ALLOCATION_FAILED;
		goto out;
	}
	for (i = 0; i < num_render_targets; i++) {
		c->targets[i] = render_targets[i];
		drv->surfaces[render_targets[i] - 1].rt_index = i;
	}
	c->num_targets = num_render_targets ? num_render_targets : DEFAULT_SLOTS;
	c->used = 1;
	*context = 1;
	DBG("context created: %dx%d, %d render targets", picture_width, picture_height,
	    num_render_targets);
out:
	pthread_mutex_unlock(&drv->lock);
	return status;
}

static VAStatus vidc_destroy_context(VADriverContextP ctx, VAContextID context)
{
	struct vidc_driver *drv = vidc_drv(ctx);

	pthread_mutex_lock(&drv->lock);
	if (context == 1)
		vidc_destroy_context_locked(drv);
	pthread_mutex_unlock(&drv->lock);
	return VA_STATUS_SUCCESS;
}

/* ---- Buffers ----------------------------------------------------------------- */

static void vidc_unmap_image_buffer(struct vidc_driver *drv, struct vidc_vabuf *b)
{
	struct vidc_context *c = &drv->ctx;
	struct vidc_surface *s = vidc_get_surface(drv, b->surface);

	if (!b->data || b->surface == VA_INVALID_ID)
		return;			/* created images own their memory */
	if (s && s->rt_index >= 0 && c->used) {
		struct dma_buf_sync sync = { .flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ };

		ioctl(c->vs.cap_fd[s->rt_index], DMA_BUF_IOCTL_SYNC, &sync);
	}
	munmap(b->data, b->size);
	b->data = NULL;
}

static VAStatus vidc_create_buffer(VADriverContextP ctx, VAContextID context, VABufferType type,
				   unsigned int size, unsigned int num_elements, void *data,
				   VABufferID *buf_id)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	VAStatus status = VA_STATUS_ERROR_ALLOCATION_FAILED;
	size_t total = (size_t)size * num_elements;
	unsigned int i;

	pthread_mutex_lock(&drv->lock);
	for (i = 0; i < MAX_BUFFERS; i++) {
		struct vidc_vabuf *b = &drv->bufs[i];

		if (b->used)
			continue;
		b->data = calloc(1, total ? total : 1);
		if (!b->data)
			break;
		if (data && total)
			memcpy(b->data, data, total);
		b->used = 1;
		b->type = type;
		b->size = size;
		b->num = num_elements;
		b->surface = VA_INVALID_ID;
		*buf_id = i + 1;
		status = VA_STATUS_SUCCESS;
		break;
	}
	pthread_mutex_unlock(&drv->lock);
	return status;
}

static VAStatus vidc_buffer_set_num_elements(VADriverContextP ctx, VABufferID buf_id,
					     unsigned int num_elements)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	struct vidc_vabuf *b;
	VAStatus status = VA_STATUS_ERROR_INVALID_BUFFER;

	pthread_mutex_lock(&drv->lock);
	b = vidc_get_buf(drv, buf_id);
	if (b && b->type != VAImageBufferType && num_elements <= b->num) {
		b->num = num_elements;
		status = VA_STATUS_SUCCESS;
	}
	pthread_mutex_unlock(&drv->lock);
	return status;
}

static VAStatus vidc_map_buffer(VADriverContextP ctx, VABufferID buf_id, void **pbuf)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	struct vidc_context *c = &drv->ctx;
	struct vidc_vabuf *b;
	VAStatus status = VA_STATUS_SUCCESS;

	pthread_mutex_lock(&drv->lock);
	b = vidc_get_buf(drv, buf_id);
	if (!b) {
		status = VA_STATUS_ERROR_INVALID_BUFFER;
	} else if (b->type == VAImageBufferType && b->surface != VA_INVALID_ID) {
		struct vidc_surface *s = vidc_get_surface(drv, b->surface);

		if (!s || s->rt_index < 0 || !c->used || !c->vs.cap_ready) {
			status = VA_STATUS_ERROR_INVALID_SURFACE;
		} else if (vidc_wait_surface(c, s) != VA_STATUS_SUCCESS) {
			status = VA_STATUS_ERROR_DECODING_ERROR;
		} else if (!b->data) {
			void *map = mmap(NULL, b->size, PROT_READ, MAP_SHARED,
					 c->vs.cap_fd[s->rt_index], 0);

			if (map == MAP_FAILED) {
				status = VA_STATUS_ERROR_OPERATION_FAILED;
			} else {
				struct dma_buf_sync sync = {
					.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ,
				};

				ioctl(c->vs.cap_fd[s->rt_index], DMA_BUF_IOCTL_SYNC, &sync);
				b->data = map;
			}
		}
		if (status == VA_STATUS_SUCCESS)
			*pbuf = b->data;
	} else {
		*pbuf = b->data;
	}
	pthread_mutex_unlock(&drv->lock);
	return status;
}

static VAStatus vidc_unmap_buffer(VADriverContextP ctx, VABufferID buf_id)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	struct vidc_vabuf *b;
	VAStatus status = VA_STATUS_SUCCESS;

	pthread_mutex_lock(&drv->lock);
	b = vidc_get_buf(drv, buf_id);
	if (!b)
		status = VA_STATUS_ERROR_INVALID_BUFFER;
	else if (b->type == VAImageBufferType && b->surface != VA_INVALID_ID)
		vidc_unmap_image_buffer(drv, b);
	pthread_mutex_unlock(&drv->lock);
	return status;
}

static void vidc_free_buffer(struct vidc_driver *drv, struct vidc_vabuf *b)
{
	if (b->type == VAImageBufferType && b->surface != VA_INVALID_ID)
		vidc_unmap_image_buffer(drv, b);
	else
		free(b->data);
	memset(b, 0, sizeof(*b));
}

static VAStatus vidc_destroy_buffer(VADriverContextP ctx, VABufferID buffer_id)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	struct vidc_vabuf *b;
	VAStatus status = VA_STATUS_SUCCESS;

	pthread_mutex_lock(&drv->lock);
	b = vidc_get_buf(drv, buffer_id);
	if (b)
		vidc_free_buffer(drv, b);
	else
		status = VA_STATUS_ERROR_INVALID_BUFFER;
	pthread_mutex_unlock(&drv->lock);
	return status;
}

static double vidc_now_ms(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

/* Wait until the picture queued for the surface is done (decoding is asynchronous). */
static VAStatus vidc_wait_surface(struct vidc_context *c, struct vidc_surface *s)
{
	double t0 = vidc_now_ms();
	int ret;

	if (!c->used || s->rt_index < 0)
		return VA_STATUS_SUCCESS;
	ret = vs_wait(&c->vs, s->rt_index);
	if (vidc_trace)
		fprintf(stderr, "msm_vidc_va: wait t=%.3f slot=%d waited=%.1f ms ret=%d\n",
			t0 / 1e3, s->rt_index, vidc_now_ms() - t0, ret);
	if (ret) {
		DBG("picture failed: %d", ret);
		c->failed = 1;
		return VA_STATUS_ERROR_DECODING_ERROR;
	}
	return VA_STATUS_SUCCESS;
}

/* ---- Decoding ---------------------------------------------------------------- */

static VAStatus vidc_begin_picture(VADriverContextP ctx, VAContextID context,
				   VASurfaceID render_target)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	struct vidc_context *c = &drv->ctx;
	struct vidc_surface *s;
	VAStatus status = VA_STATUS_SUCCESS;

	pthread_mutex_lock(&drv->lock);
	s = vidc_get_surface(drv, render_target);
	if (context != 1 || !c->used) {
		status = VA_STATUS_ERROR_INVALID_CONTEXT;
	} else if (!s) {
		status = VA_STATUS_ERROR_INVALID_SURFACE;
	} else if (c->failed) {
		status = VA_STATUS_ERROR_DECODING_ERROR;
	} else {
		unsigned int i;

		/* Bind a surface that was created after the context to a free slot. */
		for (i = 0; s->rt_index < 0 && i < c->num_targets; i++) {
			if (!c->targets[i]) {
				c->targets[i] = render_target;
				s->rt_index = i;
			}
		}
		if (s->rt_index < 0) {
			DBG("no free CAPTURE slot for surface %u", render_target);
			status = VA_STATUS_ERROR_ALLOCATION_FAILED;
		} else {
			vidc_reset_picture(c);
			c->in_picture = 1;
			c->target = render_target;
		}
	}
	pthread_mutex_unlock(&drv->lock);
	return status;
}

/* Copy what is needed out of the buffers; the application owns and destroys them. */
static VAStatus vidc_render_picture(VADriverContextP ctx, VAContextID context,
				    VABufferID *buffers, int num_buffers)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	struct vidc_context *c = &drv->ctx;
	VAStatus status = VA_STATUS_SUCCESS;
	int i;

	pthread_mutex_lock(&drv->lock);
	if (context != 1 || !c->used || !c->in_picture) {
		pthread_mutex_unlock(&drv->lock);
		return VA_STATUS_ERROR_INVALID_CONTEXT;
	}
	for (i = 0; i < num_buffers; i++) {
		struct vidc_vabuf *b = vidc_get_buf(drv, buffers[i]);
		unsigned int k;

		if (!b) {
			status = VA_STATUS_ERROR_INVALID_BUFFER;
			continue;
		}
		switch (b->type) {
		case VAPictureParameterBufferType:
			if (b->size < sizeof(c->pic)) {
				status = VA_STATUS_ERROR_INVALID_PARAMETER;
				break;
			}
			memcpy(&c->pic, b->data, sizeof(c->pic));
			c->have_pic = 1;
			break;
		case VAIQMatrixBufferType:
			if (b->size < sizeof(c->iq)) {
				status = VA_STATUS_ERROR_INVALID_PARAMETER;
				break;
			}
			memcpy(&c->iq, b->data, sizeof(c->iq));
			c->have_iq = 1;
			break;
		case VASliceParameterBufferType:
			if (b->size < sizeof(VASliceParameterBufferH264)) {
				status = VA_STATUS_ERROR_INVALID_PARAMETER;
				break;
			}
			for (k = 0; k < b->num && c->nslices < MAX_SLICES; k++)
				memcpy(&c->slices[c->nslices++].param, b->data + k * b->size,
				       sizeof(VASliceParameterBufferH264));
			break;
		case VASliceDataBufferType: {
			size_t total = (size_t)b->size * b->num;

			if (c->ndata >= MAX_SLICES) {
				status = VA_STATUS_ERROR_ALLOCATION_FAILED;
				break;
			}
			c->dbuf[c->ndata] = malloc(total ? total : 1);
			if (!c->dbuf[c->ndata]) {
				status = VA_STATUS_ERROR_ALLOCATION_FAILED;
				break;
			}
			memcpy(c->dbuf[c->ndata], b->data, total);
			c->dsize[c->ndata++] = total;
			break;
		}
		default:
			break;
		}
		/* The application destroys its buffers (ffmpeg does, and says so loudly). */
	}
	pthread_mutex_unlock(&drv->lock);
	return status;
}

static int vidc_iq_is_flat(const VAIQMatrixBufferH264 *iq)
{
	size_t i;

	for (i = 0; i < sizeof(iq->ScalingList4x4); i++)
		if (((const uint8_t *)iq->ScalingList4x4)[i] != 16)
			return 0;
	for (i = 0; i < sizeof(iq->ScalingList8x8); i++)
		if (((const uint8_t *)iq->ScalingList8x8)[i] != 16)
			return 0;
	return 1;
}

static int vidc_put_nal(uint8_t *au, size_t cap, size_t *pos, const uint8_t *nal, size_t len)
{
	if (*pos + 4 + len > cap)
		return -1;
	au[(*pos)++] = 0;
	au[(*pos)++] = 0;
	au[(*pos)++] = 0;
	au[(*pos)++] = 1;
	memcpy(au + *pos, nal, len);
	*pos += len;
	return 0;
}

/*
 * Build the access unit for the current picture: a synthesised SPS and PPS, then
 * the application's slice NAL units untouched. Returns 0 or a VA error.
 */
static VAStatus vidc_build_au(struct vidc_context *c, size_t *au_len)
{
	const VAPictureParameterBufferH264 *p = &c->pic;
	const size_t cap = c->vs.out_size;
	struct h264_seq seq;
	struct h264_pic pic;
	const uint8_t *nal[MAX_SLICES];
	size_t nal_len[MAX_SLICES];
	unsigned int pps_id = 0, k;
	uint8_t tmp[128];
	size_t n, pos = 0;
	int level;

	if (!c->have_pic || !c->nslices || !c->ndata)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	if (p->pic_fields.bits.field_pic_flag || !p->seq_fields.bits.frame_mbs_only_flag ||
	    p->seq_fields.bits.mb_adaptive_frame_field_flag ||
	    p->seq_fields.bits.chroma_format_idc != 1 || p->bit_depth_luma_minus8 ||
	    p->bit_depth_chroma_minus8) {
		DBG("unsupported stream: interlaced, non 4:2:0 or high bit depth");
		return VA_STATUS_ERROR_UNIMPLEMENTED;
	}
	if (c->have_iq && !vidc_iq_is_flat(&c->iq)) {
		DBG("unsupported stream: scaling matrices");
		return VA_STATUS_ERROR_UNIMPLEMENTED;
	}

	seq = (struct h264_seq) {
		.profile_idc = c->profile == VAProfileH264High ? 100 :
			       c->profile == VAProfileH264Main ? 77 : 66,
		.log2_max_frame_num_minus4 = p->seq_fields.bits.log2_max_frame_num_minus4,
		.poc_type = p->seq_fields.bits.pic_order_cnt_type,
		.log2_max_poc_lsb_minus4 = p->seq_fields.bits.log2_max_pic_order_cnt_lsb_minus4,
		.num_ref_frames = p->num_ref_frames,
		.width_mbs_minus1 = p->picture_width_in_mbs_minus1,
		.height_map_units_minus1 = p->picture_height_in_mbs_minus1,
		.direct_8x8 = p->seq_fields.bits.direct_8x8_inference_flag,
	};
	pic = (struct h264_pic) {
		.cabac = p->pic_fields.bits.entropy_coding_mode_flag,
		.bottom_poc_present = p->pic_fields.bits.pic_order_present_flag,
		.weighted_pred = p->pic_fields.bits.weighted_pred_flag,
		.weighted_bipred = p->pic_fields.bits.weighted_bipred_idc,
		.init_qp_minus26 = p->pic_init_qp_minus26,
		.init_qs_minus26 = p->pic_init_qs_minus26,
		.chroma_qp_offset = p->chroma_qp_index_offset,
		.second_chroma_qp_offset = p->second_chroma_qp_index_offset,
		.deblock_ctrl = p->pic_fields.bits.deblocking_filter_control_present_flag,
		.constrained_intra = p->pic_fields.bits.constrained_intra_pred_flag,
		.redundant_pic_cnt = p->pic_fields.bits.redundant_pic_cnt_present_flag,
		.transform_8x8 = p->pic_fields.bits.transform_8x8_mode_flag,
	};

	/* Slice NAL units, and the PPS defaults they imply. */
	for (k = 0; k < c->nslices; k++) {
		const VASliceParameterBufferH264 *sp = &c->slices[k].param;
		unsigned int di = k < c->ndata ? k : c->ndata - 1;
		struct h264_slice_info info;

		if ((size_t)sp->slice_data_offset + sp->slice_data_size > c->dsize[di])
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		nal[k] = c->dbuf[di] + sp->slice_data_offset;
		nal_len[k] = sp->slice_data_size;
		if (h264_parse_slice(nal[k], nal_len[k], &seq, &pic, &info)) {
			DBG("slice %u header not parseable", k);
			return VA_STATUS_ERROR_DECODING_ERROR;
		}
		if (k == 0) {
			pps_id = info.pps_id;
			if (vidc_trace)
				fprintf(stderr,
					"msm_vidc_va: au nal=%#04x slice_type=%u first_mb=%u frame_num_bits=%d refs=%d poc_type=%d cabac=%d\n",
					nal[k][0], info.slice_type, info.first_mb,
					seq.log2_max_frame_num_minus4 + 4, seq.num_ref_frames,
					seq.poc_type, pic.cabac);
		}
		else if (info.pps_id != pps_id)
			return VA_STATUS_ERROR_UNIMPLEMENTED;
		/* Without the override flag the slice shows the PPS default count. */
		if (!info.override && (info.slice_type == 0 || info.slice_type == 1 ||
				       info.slice_type == 3)) {
			c->def_l0 = sp->num_ref_idx_l0_active_minus1;
			if (info.slice_type == 1)
				c->def_l1 = sp->num_ref_idx_l1_active_minus1;
		}
	}

	level = h264_pick_level(&seq);
	if (level < 0)
		return VA_STATUS_ERROR_RESOLUTION_NOT_SUPPORTED;
	n = h264_write_sps(&seq, level, tmp, sizeof(tmp));
	if (!n || vidc_put_nal(c->au, cap, &pos, tmp, n))
		return VA_STATUS_ERROR_UNIMPLEMENTED;
	n = h264_write_pps(&seq, &pic, pps_id, c->def_l0, c->def_l1, tmp, sizeof(tmp));
	if (!n || vidc_put_nal(c->au, cap, &pos, tmp, n))
		return VA_STATUS_ERROR_UNIMPLEMENTED;
	/*
	 * The firmware only starts at an IDR picture or a recovery point SEI.
	 * Browsers start a new decoder at any keyframe, often a non-IDR intra
	 * picture, and the SEI message that would mark it is not part of the VA
	 * data. Mark the first picture as a recovery point (count 0, exact match).
	 */
	if (!c->synced && (nal[0][0] & 31) != 5) {
		static const uint8_t recovery_sei[] = { 0x06, 0x06, 0x01, 0xc4, 0x80 };

		if (vidc_put_nal(c->au, cap, &pos, recovery_sei, sizeof(recovery_sei)))
			return VA_STATUS_ERROR_DECODING_ERROR;
		DBG("first picture is not an IDR: added a recovery point SEI");
	}
	for (k = 0; k < c->nslices; k++)
		if (vidc_put_nal(c->au, cap, &pos, nal[k], nal_len[k])) {
			DBG("access unit exceeds the %zu byte input buffer", cap);
			return VA_STATUS_ERROR_DECODING_ERROR;
		}
	*au_len = pos;
	return VA_STATUS_SUCCESS;
}

static VAStatus vidc_end_picture(VADriverContextP ctx, VAContextID context)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	struct vidc_context *c = &drv->ctx;
	struct vidc_surface *s;
	VAStatus status;
	size_t au_len = 0;
	int ret;

	pthread_mutex_lock(&drv->lock);
	if (context != 1 || !c->used || !c->in_picture) {
		pthread_mutex_unlock(&drv->lock);
		return VA_STATUS_ERROR_INVALID_CONTEXT;
	}
	c->in_picture = 0;
	s = vidc_get_surface(drv, c->target);
	if (!s || s->rt_index < 0) {
		status = VA_STATUS_ERROR_INVALID_SURFACE;
		goto out;
	}
	status = vidc_build_au(c, &au_len);
	if (status != VA_STATUS_SUCCESS)
		goto out;
	{
		double t0 = vidc_now_ms();

		ret = vs_submit(&c->vs, c->au, au_len, c->num_targets, s->rt_index);
		if (!ret)
			c->synced = 1;	/* the first submit completes synchronously */
		if (vidc_trace)
			fprintf(stderr, "msm_vidc_va: pic t=%.3f bytes=%zu slices=%u slot=%d submit=%.1f ms\n",
				t0 / 1e3, au_len, c->nslices, s->rt_index, vidc_now_ms() - t0);
	}
	if (ret) {
		DBG("decode failed: %d (%zu bytes)", ret, au_len);
		c->failed = 1;
		status = VA_STATUS_ERROR_DECODING_ERROR;
		goto out;
	}
	/* The surface must be able to hold the coded picture. */
	if (s->width < c->vs.cap_width || s->height < c->vs.cap_height) {
		DBG("surface %ux%u is smaller than the coded %ux%u", s->width, s->height,
		    c->vs.cap_width, c->vs.cap_height);
		c->failed = 1;
		status = VA_STATUS_ERROR_DECODING_ERROR;
	}
out:
	vidc_reset_picture(c);
	pthread_mutex_unlock(&drv->lock);
	return status;
}

/* Decoding is asynchronous: vaEndPicture queues the picture, this waits for it. */
static VAStatus vidc_sync_surface(VADriverContextP ctx, VASurfaceID render_target)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	VAStatus status = VA_STATUS_SUCCESS;

	struct vidc_surface *s;

	pthread_mutex_lock(&drv->lock);
	s = vidc_get_surface(drv, render_target);
	if (!s)
		status = VA_STATUS_ERROR_INVALID_SURFACE;
	else
		status = vidc_wait_surface(&drv->ctx, s);
	pthread_mutex_unlock(&drv->lock);
	return status;
}

static VAStatus vidc_query_surface_status(VADriverContextP ctx, VASurfaceID render_target,
					  VASurfaceStatus *status)
{
	*status = VASurfaceReady;
	return VA_STATUS_SUCCESS;
}

static VAStatus vidc_query_surface_error(VADriverContextP ctx, VASurfaceID render_target,
					 VAStatus error_status, void **error_info)
{
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

/* ---- Export and CPU access ------------------------------------------------- */

static VAStatus vidc_export_surface_handle(VADriverContextP ctx, VASurfaceID surface_id,
					   uint32_t mem_type, uint32_t flags, void *descriptor)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	struct vidc_context *c = &drv->ctx;
	VADRMPRIMESurfaceDescriptor *d = descriptor;
	struct vidc_surface *s;
	VAStatus status = VA_STATUS_SUCCESS;
	uint32_t stride, uv_offset;
	int fd;

	if (mem_type != VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	pthread_mutex_lock(&drv->lock);
	s = vidc_get_surface(drv, surface_id);
	if (!s || s->rt_index < 0 || !c->used || !c->vs.cap_ready) {
		status = VA_STATUS_ERROR_INVALID_SURFACE;
		goto out;
	}
	status = vidc_wait_surface(c, s);
	if (status != VA_STATUS_SUCCESS)
		goto out;
	fd = dup(c->vs.cap_fd[s->rt_index]);
	if (fd < 0) {
		status = VA_STATUS_ERROR_ALLOCATION_FAILED;
		goto out;
	}
	stride = c->vs.cap_stride;
	uv_offset = stride * c->vs.cap_height;

	memset(d, 0, sizeof(*d));
	d->fourcc = VA_FOURCC_NV12;
	d->width = s->width;
	d->height = s->height;
	d->num_objects = 1;
	d->objects[0].fd = fd;
	d->objects[0].size = c->vs.cap_size;
	d->objects[0].drm_format_modifier = 0;		/* linear */
	if (flags & VA_EXPORT_SURFACE_SEPARATE_LAYERS) {
		d->num_layers = 2;
		d->layers[0].drm_format = DRM_FORMAT_R8;
		d->layers[0].num_planes = 1;
		d->layers[0].pitch[0] = stride;
		d->layers[1].drm_format = DRM_FORMAT_GR88;
		d->layers[1].num_planes = 1;
		d->layers[1].offset[0] = uv_offset;
		d->layers[1].pitch[0] = stride;
	} else {
		d->num_layers = 1;
		d->layers[0].drm_format = VA_FOURCC_NV12;	/* equals DRM_FORMAT_NV12 */
		d->layers[0].num_planes = 2;
		d->layers[0].offset[1] = uv_offset;
		d->layers[0].pitch[0] = stride;
		d->layers[0].pitch[1] = stride;
	}
out:
	pthread_mutex_unlock(&drv->lock);
	return status;
}

static VAStatus vidc_derive_image(VADriverContextP ctx, VASurfaceID surface, VAImage *image)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	struct vidc_context *c = &drv->ctx;
	struct vidc_surface *s;
	VAStatus status = VA_STATUS_ERROR_ALLOCATION_FAILED;
	unsigned int i, j;

	pthread_mutex_lock(&drv->lock);
	s = vidc_get_surface(drv, surface);
	if (!s || s->rt_index < 0 || !c->used || !c->vs.cap_ready) {
		status = VA_STATUS_ERROR_INVALID_SURFACE;
		goto out;
	}
	status = vidc_wait_surface(c, s);
	if (status != VA_STATUS_SUCCESS)
		goto out;
	status = VA_STATUS_ERROR_ALLOCATION_FAILED;
	for (i = 0; i < MAX_IMAGES && drv->images[i].used; i++)
		;
	for (j = 0; j < MAX_BUFFERS && drv->bufs[j].used; j++)
		;
	if (i == MAX_IMAGES || j == MAX_BUFFERS)
		goto out;

	drv->bufs[j] = (struct vidc_vabuf) {
		.used = 1, .type = VAImageBufferType, .size = c->vs.cap_size, .num = 1,
		.surface = surface,
	};
	drv->images[i] = (struct vidc_image) {
		.used = 1, .buf = j + 1, .width = s->width, .height = s->height,
		.pitch = c->vs.cap_stride, .uv_offset = c->vs.cap_stride * c->vs.cap_height,
	};

	memset(image, 0, sizeof(*image));
	image->image_id = i + 1;
	image->format.fourcc = VA_FOURCC_NV12;
	image->format.byte_order = VA_LSB_FIRST;
	image->format.bits_per_pixel = 12;
	image->buf = j + 1;
	image->width = s->width;
	image->height = s->height;
	image->data_size = c->vs.cap_size;
	image->num_planes = 2;
	image->pitches[0] = c->vs.cap_stride;
	image->pitches[1] = c->vs.cap_stride;
	image->offsets[0] = 0;
	image->offsets[1] = c->vs.cap_stride * c->vs.cap_height;
	status = VA_STATUS_SUCCESS;
out:
	pthread_mutex_unlock(&drv->lock);
	return status;
}

static VAStatus vidc_destroy_image(VADriverContextP ctx, VAImageID image)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	VAStatus status = VA_STATUS_ERROR_INVALID_IMAGE;

	pthread_mutex_lock(&drv->lock);
	if (image >= 1 && image <= MAX_IMAGES && drv->images[image - 1].used) {
		struct vidc_vabuf *b = vidc_get_buf(drv, drv->images[image - 1].buf);

		if (b)
			vidc_free_buffer(drv, b);
		drv->images[image - 1].used = 0;
		status = VA_STATUS_SUCCESS;
	}
	pthread_mutex_unlock(&drv->lock);
	return status;
}

/* A plain NV12 image in application memory, filled by vaGetImage(). */
static VAStatus vidc_create_image(VADriverContextP ctx, VAImageFormat *format, int width,
				  int height, VAImage *image)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	VAStatus status = VA_STATUS_ERROR_ALLOCATION_FAILED;
	unsigned int pitch, rows, i, j;

	if (format->fourcc != VA_FOURCC_NV12)
		return VA_STATUS_ERROR_INVALID_IMAGE_FORMAT;
	if (width < 1 || height < 1 || width > 4096 || height > 4096)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	pitch = (width + 15) & ~15u;
	rows = (height + 15) & ~15u;

	pthread_mutex_lock(&drv->lock);
	for (i = 0; i < MAX_IMAGES && drv->images[i].used; i++)
		;
	for (j = 0; j < MAX_BUFFERS && drv->bufs[j].used; j++)
		;
	if (i == MAX_IMAGES || j == MAX_BUFFERS)
		goto out;
	drv->bufs[j] = (struct vidc_vabuf) {
		.used = 1, .type = VAImageBufferType, .size = pitch * rows * 3 / 2, .num = 1,
		.surface = VA_INVALID_ID,
	};
	drv->bufs[j].data = calloc(1, drv->bufs[j].size);
	if (!drv->bufs[j].data) {
		memset(&drv->bufs[j], 0, sizeof(drv->bufs[j]));
		goto out;
	}
	drv->images[i] = (struct vidc_image) {
		.used = 1, .buf = j + 1, .width = width, .height = height,
		.pitch = pitch, .uv_offset = pitch * rows,
	};

	memset(image, 0, sizeof(*image));
	image->image_id = i + 1;
	image->format = *format;
	image->buf = j + 1;
	image->width = width;
	image->height = height;
	image->data_size = drv->bufs[j].size;
	image->num_planes = 2;
	image->pitches[0] = pitch;
	image->pitches[1] = pitch;
	image->offsets[1] = pitch * rows;
	status = VA_STATUS_SUCCESS;
out:
	pthread_mutex_unlock(&drv->lock);
	return status;
}

/* Copy a decoded surface (CPU read of the dma-buf) into an image made by vaCreateImage(). */
static VAStatus vidc_get_image(VADriverContextP ctx, VASurfaceID surface, int x, int y,
			       unsigned int width, unsigned int height, VAImageID image_id)
{
	struct vidc_driver *drv = vidc_drv(ctx);
	struct vidc_context *c = &drv->ctx;
	struct vidc_surface *s;
	struct vidc_image *img;
	struct vidc_vabuf *b;
	VAStatus status = VA_STATUS_SUCCESS;
	struct dma_buf_sync sync;
	const uint8_t *src;
	unsigned int row, w;
	int fd;

	pthread_mutex_lock(&drv->lock);
	s = vidc_get_surface(drv, surface);
	if (image_id < 1 || image_id > MAX_IMAGES || !drv->images[image_id - 1].used) {
		status = VA_STATUS_ERROR_INVALID_IMAGE;
		goto out;
	}
	img = &drv->images[image_id - 1];
	b = vidc_get_buf(drv, img->buf);
	if (!s || s->rt_index < 0 || !c->used || !c->vs.cap_ready || !b || !b->data) {
		status = VA_STATUS_ERROR_INVALID_SURFACE;
		goto out;
	}
	status = vidc_wait_surface(c, s);
	if (status != VA_STATUS_SUCCESS)
		goto out;
	if (x < 0 || y < 0 || (x | y) & 1 || x + width > c->vs.cap_width ||
	    y + height > c->vs.cap_height || x + width > img->width ||
	    y + height > img->height) {
		status = VA_STATUS_ERROR_INVALID_PARAMETER;
		goto out;
	}
	fd = c->vs.cap_fd[s->rt_index];
	src = mmap(NULL, c->vs.cap_size, PROT_READ, MAP_SHARED, fd, 0);
	if (src == MAP_FAILED) {
		status = VA_STATUS_ERROR_OPERATION_FAILED;
		goto out;
	}
	sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
	ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
	w = width;
	for (row = 0; row < height; row++)
		memcpy(b->data + (size_t)(y + row) * img->pitch + x,
		       src + (size_t)(y + row) * c->vs.cap_stride + x, w);
	for (row = 0; row < (height + 1) / 2; row++)
		memcpy(b->data + img->uv_offset + (size_t)(y / 2 + row) * img->pitch + x,
		       src + (size_t)c->vs.cap_stride * c->vs.cap_height +
		       (size_t)(y / 2 + row) * c->vs.cap_stride + x, w);
	sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
	ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
	munmap((void *)src, c->vs.cap_size);
out:
	pthread_mutex_unlock(&drv->lock);
	return status;
}

/*
 * libva refuses a backend whose function table has NULL entries for these
 * legacy functions, although nothing here uses them.
 */
static VAStatus vidc_set_image_palette(VADriverContextP ctx, VAImageID image,
				       unsigned char *palette)
{
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus vidc_put_image(VADriverContextP ctx, VASurfaceID surface, VAImageID image,
			       int src_x, int src_y, unsigned int src_width,
			       unsigned int src_height, int dest_x, int dest_y,
			       unsigned int dest_width, unsigned int dest_height)
{
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus vidc_create_subpicture(VADriverContextP ctx, VAImageID image,
				       VASubpictureID *subpicture)
{
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus vidc_destroy_subpicture(VADriverContextP ctx, VASubpictureID subpicture)
{
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus vidc_set_subpicture_image(VADriverContextP ctx, VASubpictureID subpicture,
					  VAImageID image)
{
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus vidc_set_subpicture_chromakey(VADriverContextP ctx, VASubpictureID subpicture,
					      unsigned int chromakey_min,
					      unsigned int chromakey_max,
					      unsigned int chromakey_mask)
{
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus vidc_set_subpicture_global_alpha(VADriverContextP ctx,
						 VASubpictureID subpicture, float global_alpha)
{
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus vidc_associate_subpicture(VADriverContextP ctx, VASubpictureID subpicture,
					  VASurfaceID *target_surfaces, int num_surfaces,
					  short src_x, short src_y, unsigned short src_width,
					  unsigned short src_height, short dest_x, short dest_y,
					  unsigned short dest_width, unsigned short dest_height,
					  unsigned int flags)
{
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus vidc_deassociate_subpicture(VADriverContextP ctx, VASubpictureID subpicture,
					    VASurfaceID *target_surfaces, int num_surfaces)
{
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus vidc_get_display_attributes(VADriverContextP ctx, VADisplayAttribute *attr_list,
					    int num_attributes)
{
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static VAStatus vidc_set_display_attributes(VADriverContextP ctx, VADisplayAttribute *attr_list,
					    int num_attributes)
{
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

static void vidc_fill_vtable(struct VADriverVTable *vtable)
{
	vtable->vaTerminate = vidc_terminate;
	vtable->vaQueryConfigProfiles = vidc_query_config_profiles;
	vtable->vaQueryConfigEntrypoints = vidc_query_config_entrypoints;
	vtable->vaGetConfigAttributes = vidc_get_config_attributes;
	vtable->vaCreateConfig = vidc_create_config;
	vtable->vaDestroyConfig = vidc_destroy_config;
	vtable->vaQueryConfigAttributes = vidc_query_config_attributes;
	vtable->vaQuerySurfaceAttributes = vidc_query_surface_attributes;
	vtable->vaQueryImageFormats = vidc_query_image_formats;
	vtable->vaQuerySubpictureFormats = vidc_query_subpicture_formats;
	vtable->vaQueryDisplayAttributes = vidc_query_display_attributes;

	vtable->vaCreateSurfaces = vidc_create_surfaces;
	vtable->vaCreateSurfaces2 = vidc_create_surfaces2;
	vtable->vaDestroySurfaces = vidc_destroy_surfaces;
	vtable->vaCreateContext = vidc_create_context;
	vtable->vaDestroyContext = vidc_destroy_context;
	vtable->vaCreateBuffer = vidc_create_buffer;
	vtable->vaBufferSetNumElements = vidc_buffer_set_num_elements;
	vtable->vaMapBuffer = vidc_map_buffer;
	vtable->vaUnmapBuffer = vidc_unmap_buffer;
	vtable->vaDestroyBuffer = vidc_destroy_buffer;
	vtable->vaBeginPicture = vidc_begin_picture;
	vtable->vaRenderPicture = vidc_render_picture;
	vtable->vaEndPicture = vidc_end_picture;
	vtable->vaSyncSurface = vidc_sync_surface;
	vtable->vaQuerySurfaceStatus = vidc_query_surface_status;
	vtable->vaQuerySurfaceError = vidc_query_surface_error;
	vtable->vaExportSurfaceHandle = vidc_export_surface_handle;
	vtable->vaCreateImage = vidc_create_image;
	vtable->vaDeriveImage = vidc_derive_image;
	vtable->vaDestroyImage = vidc_destroy_image;
	vtable->vaGetImage = vidc_get_image;
	vtable->vaSetImagePalette = vidc_set_image_palette;
	vtable->vaPutImage = vidc_put_image;
	vtable->vaCreateSubpicture = vidc_create_subpicture;
	vtable->vaDestroySubpicture = vidc_destroy_subpicture;
	vtable->vaSetSubpictureImage = vidc_set_subpicture_image;
	vtable->vaSetSubpictureChromakey = vidc_set_subpicture_chromakey;
	vtable->vaSetSubpictureGlobalAlpha = vidc_set_subpicture_global_alpha;
	vtable->vaAssociateSubpicture = vidc_associate_subpicture;
	vtable->vaDeassociateSubpicture = vidc_deassociate_subpicture;
	vtable->vaGetDisplayAttributes = vidc_get_display_attributes;
	vtable->vaSetDisplayAttributes = vidc_set_display_attributes;
}

VAStatus VIDC_INIT_NAME(VADriverContextP ctx);

__attribute__((visibility("default")))
VAStatus VIDC_INIT_NAME(VADriverContextP ctx)
{
	struct vidc_driver *drv;

	vidc_debug = getenv("MSM_VIDC_VA_DEBUG") != NULL;
	vidc_trace = vidc_debug && getenv("MSM_VIDC_VA_DEBUG")[0] == '2';
	drv = calloc(1, sizeof(*drv));
	if (!drv)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	if (!vidc_find_decoder(drv->video_path, sizeof(drv->video_path)) &&
	    !vidc_find_decoder_by_caps(drv->video_path, sizeof(drv->video_path))) {
		DBG("no msm8960-vidc decoder node found");
		free(drv);
		return VA_STATUS_ERROR_OPERATION_FAILED;
	}
	pthread_mutex_init(&drv->lock, NULL);

	ctx->pDriverData = drv;
	ctx->version_major = VA_MAJOR_VERSION;
	ctx->version_minor = VA_MINOR_VERSION;
	ctx->max_profiles = ARRAY_SIZE(vidc_profiles);
	ctx->max_entrypoints = 1;
	ctx->max_attributes = 1;
	ctx->max_image_formats = 1;
	ctx->max_subpic_formats = 1;
	ctx->max_display_attributes = 1;
	ctx->str_vendor = "msm8960-vidc VA-API backend (H.264 decode)";
	vidc_fill_vtable(ctx->vtable);
	DBG("initialised, decoder node %s", drv->video_path);
	return VA_STATUS_SUCCESS;
}
