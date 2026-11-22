/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * One decode session on the msm8960-vidc V4L2 decoder, used in decode-order
 * mode: every OUTPUT access unit comes back, synchronously, as the picture in
 * the CAPTURE buffer queued for it.
 */

#ifndef V4L2_SESSION_H
#define V4L2_SESSION_H

#include <stddef.h>
#include <stdint.h>

#define VS_NUM_OUT	3
#define VS_MAX_CAP	32

struct vs {
	int fd;
	size_t out_size;
	struct {
		void *map;
		size_t len;
		int queued;
	} out[VS_NUM_OUT];
	unsigned int num_out;
	int cap_ready;			/* CAPTURE configured and streaming */
	unsigned int cap_count;
	unsigned int cap_width, cap_height, cap_stride, cap_size;
	int cap_fd[VS_MAX_CAP];		/* exported dma-bufs, owned by the session */
	uint32_t seq;
	/* Pictures in flight, oldest first: the codec completes them in submission order. */
	unsigned int pend[VS_MAX_CAP];
	unsigned int pend_head, pend_count;
	unsigned char cap_pending[VS_MAX_CAP];
	uint32_t cap_seq[VS_MAX_CAP];
	int cap_err[VS_MAX_CAP];	/* result of the last picture, 0 or -errno */
};

/*
 * Open the node, enable decode-order output, set the compressed size and start
 * OUTPUT streaming. Returns 0 or -errno; -EBUSY means another session owns the
 * codec.
 */
int vs_open(struct vs *s, const char *path, unsigned int width, unsigned int height);

/*
 * Queue one access unit for decoding into CAPTURE buffer cap_index and return
 * without waiting for the picture (use vs_wait()). The first call also waits
 * for the stream header to be parsed, configures num_cap CAPTURE buffers
 * (exporting each as a dma-buf) and completes synchronously. Returns 0 or -errno.
 */
int vs_submit(struct vs *s, const uint8_t *au, size_t size, unsigned int num_cap,
	      unsigned int cap_index);

/* Block until the picture queued for cap_index is done. Returns 0 or -errno. */
int vs_wait(struct vs *s, unsigned int cap_index);

void vs_close(struct vs *s);

#endif /* V4L2_SESSION_H */
