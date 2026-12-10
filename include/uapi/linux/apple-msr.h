/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */

#ifndef __UAPI_APPLE_MSR_H__
#define __UAPI_APPLE_MSR_H__

#include <linux/v4l2-controls.h>

/*
 * Check Documentation/userspace-api/media/drivers/apple-msr.rst for control details.
 */
#define V4L2_CID_APPLE_MSR_FILL			(V4L2_CID_USER_APPLE_MSR_BASE + 0)
#define V4L2_CID_APPLE_MSR_HISTOGRAM_MODE	(V4L2_CID_USER_APPLE_MSR_BASE + 1)
#define V4L2_CID_APPLE_MSR_HISTOGRAM_EDGES	(V4L2_CID_USER_APPLE_MSR_BASE + 2)
#define V4L2_CID_APPLE_MSR_HISTOGRAM_WINDOW	(V4L2_CID_USER_APPLE_MSR_BASE + 3)
#define V4L2_CID_APPLE_MSR_HISTOGRAM		(V4L2_CID_USER_APPLE_MSR_BASE + 4)
#define V4L2_CID_APPLE_MSR_TONE_CURVE		(V4L2_CID_USER_APPLE_MSR_BASE + 5)

enum v4l2_apple_msr_histogram_mode {
	V4L2_APPLE_MSR_HISTOGRAM_OFF		= 0,
	V4L2_APPLE_MSR_HISTOGRAM_64_BINS	= 1,
	V4L2_APPLE_MSR_HISTOGRAM_9_BINS		= 2,
};

#endif
