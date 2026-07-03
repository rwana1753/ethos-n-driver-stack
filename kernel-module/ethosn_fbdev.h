/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Framebuffer (fbdev) front-end for the Arm Ethos-N NPU.
 *
 * This does NOT drive a display. Two independent /dev/fbN nodes are registered
 * from the start, one per direction, each with its own vmalloc buffer and its
 * own bridge to a native ethosn_buffer (no shared region, no split window):
 *
 *   INPUT  fb : userspace WRITES the input tensor (e.g. image or mel), then
 *               issues ETHOSN_FBIO_SYNC to copy it into this node's
 *               ethosn_buffer, which is used as an inference input.
 *   OUTPUT fb : on inference completion the result is copied from this node's
 *               ethosn_buffer into the fb; userspace READs it, and may block on
 *               ETHOSN_FBIO_WAIT until the next result.
 *
 * Bridge: unlike V4L2 (VIDIOC_EXPBUF), fbdev has no standard dma-buf export, so
 * each node copies between its vmalloc fb and a native ethosn_buffer
 * (CREATE_BUFFER), covering both SMMU and carveout. Scheduling reuses the
 * generic kernel entry points; completion reuses the ethosn_set_inference_done
 * hook. Open points mirror the V4L2/ALSA front-ends (see the .c).
 */

#ifndef _ETHOSN_FBDEV_H_
#define _ETHOSN_FBDEV_H_

struct ethosn_device;
struct ethosn_core;
struct ethosn_inference;

/* Register both /dev/fbN nodes (input + output). Non-fatal on failure. */
int ethosn_fbdev_init(struct ethosn_device *ethosn);

/* Tear down both framebuffers. Safe if init failed or was never called. */
void ethosn_fbdev_cleanup(struct ethosn_device *ethosn);

/*
 * Completion hook, called from ethosn_set_inference_done() alongside the V4L2
 * and ALSA hooks. Copies the result into the output fb and wakes any waiter.
 */
void ethosn_fbdev_inference_done(struct ethosn_core *core,
				 struct ethosn_inference *inference,
				 int new_status);

#endif /* _ETHOSN_FBDEV_H_ */
