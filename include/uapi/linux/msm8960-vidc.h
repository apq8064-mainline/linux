/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Userspace API of the APQ8064 VIDC video codec driver (msm8960-vidc).
 */

#ifndef _UAPI_LINUX_MSM8960_VIDC_H
#define _UAPI_LINUX_MSM8960_VIDC_H

#include <linux/v4l2-controls.h>

/*
 * Decoder only, boolean, default 0. When set before OUTPUT streaming starts,
 * each OUTPUT buffer (one complete access unit) returns its own decoded
 * picture in the CAPTURE buffer queued for it, in decode order and
 * synchronously, instead of the usual display-order output with a reorder
 * delay. Pictures the firmware holds for display are discarded. This is the
 * order a VA-API backend needs: the application chooses the target surface and
 * does its own reordering. Setting it after streaming has started fails with
 * EBUSY.
 */
#define V4L2_CID_MSM8960_VIDC_DECODE_ORDER	(V4L2_CID_USER_BASE + 0x1f00)

#endif /* _UAPI_LINUX_MSM8960_VIDC_H */
