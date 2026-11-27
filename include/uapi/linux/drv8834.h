/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_DRV8834_H
#define _UAPI_LINUX_DRV8834_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* Signed microstep count and pulse rate in steps per second. */
struct drv8834_jog {
	__s32 steps;
	__u32 rate_hz;
};

enum drv8834_state {
	DRV8834_IDLE,
	DRV8834_MOVING,
	DRV8834_COMPLETE,
	DRV8834_STOPPED,
};

/* emitted_steps counts signed STEP edges, independent of shaft motion. */
struct drv8834_status {
	__u32 state;
	__s32 requested_steps;
	__s32 emitted_steps;
	__u32 energized;
};

/* STATUS acknowledges a pending completion or stop notification. */
#define DRV8834_IOC_JOG		_IOW('F', 0x80, struct drv8834_jog)
#define DRV8834_IOC_STOP	_IO('F', 0x81)
#define DRV8834_IOC_STATUS	_IOR('F', 0x82, struct drv8834_status)

#endif
