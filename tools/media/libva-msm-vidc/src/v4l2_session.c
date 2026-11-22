// SPDX-License-Identifier: GPL-2.0-only
/* One decode session on the msm8960-vidc V4L2 decoder. See v4l2_session.h. */

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include <linux/videodev2.h>

#include "v4l2_session.h"

/* V4L2_CID_MSM8960_VIDC_DECODE_ORDER, include/uapi/linux/msm8960-vidc.h */
#define VIDC_CID_DECODE_ORDER	(V4L2_CID_USER_BASE + 0x1f00)
#define DECODE_TIMEOUT_MS	5000

static int xioctl(int fd, unsigned long request, void *arg)
{
	int ret;

	do {
		ret = ioctl(fd, request, arg);
	} while (ret < 0 && errno == EINTR);
	return ret;
}

static long long now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * 1000LL + ts.tv_nsec / 1000000;
}

/* Dequeue every finished OUTPUT buffer so it can be reused. */
static void vs_reap_output(struct vs *s)
{
	struct v4l2_buffer buf;

	for (;;) {
		memset(&buf, 0, sizeof(buf));
		buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
		buf.memory = V4L2_MEMORY_MMAP;
		if (xioctl(s->fd, VIDIOC_DQBUF, &buf) < 0)
			return;
		if (buf.index < s->num_out)
			s->out[buf.index].queued = 0;
	}
}

int vs_open(struct vs *s, const char *path, unsigned int width, unsigned int height)
{
	struct v4l2_event_subscription sub;
	struct v4l2_requestbuffers req;
	struct v4l2_format fmt;
	struct v4l2_control ctl;
	enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	unsigned int i;
	int err;

	memset(s, 0, sizeof(*s));
	s->fd = -1;
	for (i = 0; i < VS_MAX_CAP; i++)
		s->cap_fd[i] = -1;
	s->fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
	if (s->fd < 0)
		return -errno;

	memset(&ctl, 0, sizeof(ctl));
	ctl.id = VIDC_CID_DECODE_ORDER;
	ctl.value = 1;
	if (xioctl(s->fd, VIDIOC_S_CTRL, &ctl) < 0)
		goto fail;

	memset(&sub, 0, sizeof(sub));
	sub.type = V4L2_EVENT_SOURCE_CHANGE;
	if (xioctl(s->fd, VIDIOC_SUBSCRIBE_EVENT, &sub) < 0)
		goto fail;

	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	fmt.fmt.pix.width = width;
	fmt.fmt.pix.height = height;
	fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_H264;
	if (xioctl(s->fd, VIDIOC_S_FMT, &fmt) < 0)
		goto fail;
	s->out_size = fmt.fmt.pix.sizeimage;

	memset(&req, 0, sizeof(req));
	req.count = VS_NUM_OUT;
	req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	req.memory = V4L2_MEMORY_MMAP;
	if (xioctl(s->fd, VIDIOC_REQBUFS, &req) < 0)
		goto fail;
	if (req.count < 2 || req.count > VS_NUM_OUT) {
		errno = ENOMEM;
		goto fail;
	}
	s->num_out = req.count;
	for (i = 0; i < s->num_out; i++) {
		struct v4l2_buffer buf;

		memset(&buf, 0, sizeof(buf));
		buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
		buf.memory = V4L2_MEMORY_MMAP;
		buf.index = i;
		if (xioctl(s->fd, VIDIOC_QUERYBUF, &buf) < 0)
			goto fail;
		s->out[i].len = buf.length;
		s->out[i].map = mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED,
				     s->fd, buf.m.offset);
		if (s->out[i].map == MAP_FAILED) {
			s->out[i].map = NULL;
			goto fail;
		}
	}
	if (xioctl(s->fd, VIDIOC_STREAMON, &type) < 0)
		goto fail;
	return 0;

fail:
	err = -errno;
	vs_close(s);
	return err ? err : -EIO;
}

/* Called after SOURCE_CHANGE: size CAPTURE from the parsed stream and export it. */
static int vs_setup_capture(struct vs *s, unsigned int num_cap)
{
	struct v4l2_requestbuffers req;
	struct v4l2_format fmt;
	unsigned int i;

	if (num_cap == 0 || num_cap > VS_MAX_CAP)
		return -EINVAL;
	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	if (xioctl(s->fd, VIDIOC_G_FMT, &fmt) < 0)
		return -errno;
	s->cap_width = fmt.fmt.pix.width;
	s->cap_height = fmt.fmt.pix.height;
	s->cap_stride = fmt.fmt.pix.bytesperline;
	s->cap_size = fmt.fmt.pix.sizeimage;

	memset(&req, 0, sizeof(req));
	req.count = num_cap;
	req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	req.memory = V4L2_MEMORY_MMAP;
	if (xioctl(s->fd, VIDIOC_REQBUFS, &req) < 0)
		return -errno;
	if (req.count < num_cap)
		return -ENOMEM;
	s->cap_count = num_cap;
	for (i = 0; i < num_cap; i++) {
		struct v4l2_exportbuffer eb;

		memset(&eb, 0, sizeof(eb));
		eb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		eb.index = i;
		eb.flags = O_RDWR | O_CLOEXEC;
		if (xioctl(s->fd, VIDIOC_EXPBUF, &eb) < 0)
			return -errno;
		s->cap_fd[i] = eb.fd;
	}
	return 0;
}

/* Wait for the SOURCE_CHANGE event that follows the first stream header. */
static int vs_wait_source_change(struct vs *s)
{
	long long deadline = now_ms() + DECODE_TIMEOUT_MS;

	for (;;) {
		struct pollfd pfd = { .fd = s->fd, .events = POLLPRI };
		long long left = deadline - now_ms();
		struct v4l2_event ev;

		if (left <= 0)
			return -ETIMEDOUT;
		if (poll(&pfd, 1, (int)left) < 0) {
			if (errno == EINTR)
				continue;
			return -errno;
		}
		if (!(pfd.revents & POLLPRI))
			continue;
		memset(&ev, 0, sizeof(ev));
		if (xioctl(s->fd, VIDIOC_DQEVENT, &ev) < 0)
			continue;
		if (ev.type == V4L2_EVENT_SOURCE_CHANGE)
			return 0;
	}
}

/* Dequeue one finished CAPTURE buffer; the oldest pending picture must come back. */
static int vs_reap_capture(struct vs *s)
{
	struct v4l2_buffer buf;
	unsigned int idx;

	memset(&buf, 0, sizeof(buf));
	buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	buf.memory = V4L2_MEMORY_MMAP;
	if (xioctl(s->fd, VIDIOC_DQBUF, &buf) < 0)
		return -errno;
	if (!s->pend_count)
		return -EPROTO;
	idx = s->pend[s->pend_head];
	s->pend_head = (s->pend_head + 1) % VS_MAX_CAP;
	s->pend_count--;
	s->cap_pending[idx] = 0;
	/* The picture must be the one decoded from the access unit queued for it. */
	if (buf.index != idx || buf.timestamp.tv_usec != (long)s->cap_seq[idx])
		s->cap_err[idx] = -EPROTO;
	else if (buf.flags & V4L2_BUF_FLAG_ERROR)
		s->cap_err[idx] = -EIO;
	else
		s->cap_err[idx] = 0;
	vs_reap_output(s);
	return 0;
}

int vs_wait(struct vs *s, unsigned int cap_index)
{
	long long deadline = now_ms() + DECODE_TIMEOUT_MS;

	if (cap_index >= VS_MAX_CAP)
		return -EINVAL;
	while (s->cap_pending[cap_index]) {
		struct pollfd pfd = { .fd = s->fd, .events = POLLIN | POLLPRI };
		long long left = deadline - now_ms();
		int ret;

		if (left <= 0)
			return -ETIMEDOUT;
		if (poll(&pfd, 1, (int)left) < 0) {
			if (errno == EINTR)
				continue;
			return -errno;
		}
		if (pfd.revents & POLLPRI) {
			struct v4l2_event ev;

			memset(&ev, 0, sizeof(ev));
			if (!xioctl(s->fd, VIDIOC_DQEVENT, &ev) &&
			    ev.type == V4L2_EVENT_SOURCE_CHANGE)
				return -EPROTO;	/* mid-stream resolution change */
		}
		if (!(pfd.revents & POLLIN))
			continue;
		ret = vs_reap_capture(s);
		if (ret && ret != -EAGAIN)
			return ret;
	}
	return s->cap_err[cap_index];
}

int vs_submit(struct vs *s, const uint8_t *au, size_t size, unsigned int num_cap,
	      unsigned int cap_index)
{
	enum v4l2_buf_type cap_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	struct v4l2_buffer buf;
	unsigned int out = VS_NUM_OUT, i;
	int ret, first = !s->cap_ready;

	if (size == 0 || size > s->out_size)
		return -EMSGSIZE;
	if (cap_index < VS_MAX_CAP && s->cap_pending[cap_index]) {
		/* The application reuses a surface it never synchronised. */
		ret = vs_wait(s, cap_index);
		if (ret && ret != -EIO)
			return ret;
	}

	for (;;) {
		vs_reap_output(s);
		for (i = 0; i < s->num_out; i++) {
			if (!s->out[i].queued) {
				out = i;
				break;
			}
		}
		if (out != VS_NUM_OUT)
			break;
		if (!s->pend_count)
			return -EBUSY;
		ret = vs_wait(s, s->pend[s->pend_head]);	/* frees one input buffer */
		if (ret && ret != -EIO)
			return ret;
	}

	memcpy(s->out[out].map, au, size);
	s->seq++;
	memset(&buf, 0, sizeof(buf));
	buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	buf.memory = V4L2_MEMORY_MMAP;
	buf.index = out;
	buf.bytesused = size;
	buf.field = V4L2_FIELD_NONE;
	buf.timestamp.tv_sec = 0;
	buf.timestamp.tv_usec = s->seq;
	if (xioctl(s->fd, VIDIOC_QBUF, &buf) < 0)
		return -errno;
	s->out[out].queued = 1;

	if (first) {
		ret = vs_wait_source_change(s);
		if (!ret)
			ret = vs_setup_capture(s, num_cap);
		if (ret)
			return ret;
	}
	if (cap_index >= s->cap_count)
		return -EINVAL;

	memset(&buf, 0, sizeof(buf));
	buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	buf.memory = V4L2_MEMORY_MMAP;
	buf.index = cap_index;
	if (xioctl(s->fd, VIDIOC_QBUF, &buf) < 0)
		return -errno;
	s->cap_seq[cap_index] = s->seq;
	s->cap_pending[cap_index] = 1;
	s->cap_err[cap_index] = 0;
	s->pend[(s->pend_head + s->pend_count) % VS_MAX_CAP] = cap_index;
	s->pend_count++;
	if (first) {
		if (xioctl(s->fd, VIDIOC_STREAMON, &cap_type) < 0)
			return -errno;
		s->cap_ready = 1;
		return vs_wait(s, cap_index);	/* the first picture completes synchronously */
	}
	return 0;
}

void vs_close(struct vs *s)
{
	enum v4l2_buf_type out = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	enum v4l2_buf_type cap = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	unsigned int i;

	if (s->fd < 0)
		return;
	if (s->cap_ready)
		xioctl(s->fd, VIDIOC_STREAMOFF, &cap);
	xioctl(s->fd, VIDIOC_STREAMOFF, &out);
	for (i = 0; i < VS_MAX_CAP; i++) {
		if (s->cap_fd[i] >= 0)
			close(s->cap_fd[i]);
		s->cap_fd[i] = -1;
	}
	for (i = 0; i < VS_NUM_OUT; i++) {
		if (s->out[i].map)
			munmap(s->out[i].map, s->out[i].len);
		s->out[i].map = NULL;
	}
	close(s->fd);
	s->fd = -1;
	s->cap_ready = 0;
}
