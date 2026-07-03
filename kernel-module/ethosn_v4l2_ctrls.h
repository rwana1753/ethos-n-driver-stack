/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Custom V4L2 control IDs for the Ethos-N V4L2 front-end.
 *
 * Modelled on the ENLIGHT NPU V4L2 port, which exposes NPU operations
 * (load network, run, register access) as V4L2 user controls rather than
 * bespoke ioctls. Payload structs are passed through the control's .ptr
 * (compound / V4L2_CTRL_TYPE_U8 array), matching ENLIGHT's net_load_req_t
 * approach.
 */

#ifndef _ETHOSN_V4L2_CTRLS_H_
#define _ETHOSN_V4L2_CTRLS_H_

#include <linux/videodev2.h>
#include <linux/types.h>

#include "uapi/ethosn.h"

#define V4L2_CID_USER_ETHOSN_BASE (V4L2_CID_USER_BASE + 0x1100)

/*
 * Register a network. Payload: struct ethosn_network_req (the compiled
 * command stream + constant data produced by the userspace support library).
 * The handler forwards this to the existing in-kernel network registration
 * path; it does not reimplement the DMA/IOMMU mapping.
 */
#define V4L2_CID_ETHOSN_LOAD_NETWORK   (V4L2_CID_USER_ETHOSN_BASE + 0)

/*
 * Create a process-memory allocator. Payload:
 * struct ethosn_proc_mem_allocator_req.
 */
#define V4L2_CID_ETHOSN_CREATE_ALLOC   (V4L2_CID_USER_ETHOSN_BASE + 1)

/*
 * Schedule an inference on the currently loaded network using the buffers
 * currently queued on the V4L2 queues. Payload: struct ethosn_v4l2_run_req
 * (see below) describing which queued buffer index maps to which network
 * input/output slot.
 */
#define V4L2_CID_ETHOSN_RUN            (V4L2_CID_USER_ETHOSN_BASE + 2)

/*
 * Describes a single inference run. Under the A-2 design, userspace has
 * already turned each V4L2 (vb2) buffer into an ethosn_buffer fd via
 * VIDIOC_EXPBUF -> ETHOSN_IOCTL_IMPORT_BUFFER (SMMU), or via a native
 * CREATE_BUFFER + copy (carveout). Those ethosn_buffer fds are passed here and
 * handed to the existing inference_create()/read_buffer_fds() path unchanged.
 *
 * The accompanying vb2 buffer indices are also provided so the kernel can
 * associate the resulting inference with the capture buffers to complete on
 * DQBUF.
 */
#define ETHOSN_V4L2_MAX_IO 16

struct ethosn_v4l2_run_req {
	__u32 num_inputs;
	__u32 num_outputs;
	__s32 in_fd[ETHOSN_V4L2_MAX_IO];       /* imported ethosn_buffer fds  */
	__s32 out_fd[ETHOSN_V4L2_MAX_IO];      /* imported ethosn_buffer fds  */
	__u32 out_cap_index[ETHOSN_V4L2_MAX_IO]; /* vb2 index to complete     */
};

#endif /* _ETHOSN_V4L2_CTRLS_H_ */
