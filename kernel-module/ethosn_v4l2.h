/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * V4L2 front-end for the Arm Ethos-N NPU kernel module.
 *
 * This adds a V4L2 video device (/dev/videoN) alongside the existing Ethos-N
 * character-device / fd / poll interface (coexistence; the native path is not
 * modified). It follows the mapping pattern proven by the ENLIGHT NPU V4L2
 * port:
 *
 *   - INPUT buffers  -> V4L2_BUF_TYPE_META_OUTPUT queue (userspace writes).
 *                       Ethos-N's variable num_inputs are multiplexed within
 *                       this single queue by v4l2_buffer.index (index i maps to
 *                       network->inputs[i]).
 *   - OUTPUT image   -> V4L2_BUF_TYPE_VIDEO_CAPTURE queue, RGB pixel format,
 *                       for image-output models (e.g. text-to-image). Maps to
 *                       the first output (network->outputs[0]) by default.
 *   - OUTPUT (other) -> V4L2_BUF_TYPE_META_CAPTURE queue, remaining outputs
 *                       multiplexed by index (network->outputs[1..]).
 *
 * Inference scheduling is triggered by STREAMON; completion is delivered by
 * hooking ethosn_set_inference_done(), which mirrors ENLIGHT completing its
 * vb2 buffers from the inference work path.
 *
 * The exact per-model buffer<->index binding is a userspace contract; the
 * kernel only moves bytes and never interprets buffer contents.
 */

#ifndef _ETHOSN_V4L2_H_
#define _ETHOSN_V4L2_H_

struct ethosn_device;
struct ethosn_core;
struct ethosn_inference;

/*
 * Register a V4L2 device for the given Ethos-N device. Non-fatal on failure:
 * the driver keeps working through its native interface. Call after the
 * Ethos-N device has been set up.
 */
int ethosn_v4l2_init(struct ethosn_device *ethosn);

/* Tear down the V4L2 device. Safe if init failed or was never called. */
void ethosn_v4l2_cleanup(struct ethosn_device *ethosn);

/*
 * Completion hook, called from ethosn_set_inference_done() in addition to the
 * existing poll wakeup. If a V4L2 streaming session is mirroring this
 * inference, completes the corresponding capture buffers. No-op otherwise.
 */
void ethosn_v4l2_inference_done(struct ethosn_core *core,
				struct ethosn_inference *inference,
				int new_status);

#endif /* _ETHOSN_V4L2_H_ */
