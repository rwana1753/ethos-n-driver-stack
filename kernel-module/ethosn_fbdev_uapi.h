/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Shared fbdev front-end ioctls for the Arm Ethos-N NPU.
 *
 * Included by both the kernel front-end (ethosn_fbdev.c) and the userspace
 * fbdev transport backend (driver_library FbdevBuffer/FbdevNetwork), so the
 * ioctl numbers cannot drift. Resolved via kernel_module_dir on the
 * driver_library CPPPATH, like ethosn_v4l2_ctrls.h.
 */

#ifndef _ETHOSN_FBDEV_UAPI_H_
#define _ETHOSN_FBDEV_UAPI_H_

#include <linux/ioctl.h>

/* Input node: push fb contents into this node's ethosn_buffer. */
#define ETHOSN_FBIO_SYNC _IO('E', 0x50)
/* Output node: block until the next inference result is copied in. */
#define ETHOSN_FBIO_WAIT _IO('E', 0x51)

#endif /* _ETHOSN_FBDEV_UAPI_H_ */
