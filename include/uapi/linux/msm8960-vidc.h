/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Userspace API of the APQ8064 VIDC video codec driver (msm8960-vidc).
 */

#ifndef _UAPI_LINUX_MSM8960_VIDC_H
#define _UAPI_LINUX_MSM8960_VIDC_H

#include <linux/v4l2-controls.h>

/*
 * Decoder boolean, default 0. Set before OUTPUT streaming to return each
 * access unit's picture in its queued CAPTURE buffer, in decode order.
 * Discard display-only pictures; the client handles reordering. Changes while
 * streaming return EBUSY.
 */
#define V4L2_CID_MSM8960_VIDC_DECODE_ORDER	(V4L2_CID_USER_BASE + 0x1f00)

#endif /* _UAPI_LINUX_MSM8960_VIDC_H */
