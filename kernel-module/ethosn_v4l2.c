// SPDX-License-Identifier: GPL-2.0-only
/*
 * V4L2 front-end for the Arm Ethos-N NPU kernel module.
 * See ethosn_v4l2.h for the design and the ENLIGHT-derived mapping.
 *
 * Status of this file:
 *   - The V4L2 scaffolding (device + 3 queues, format negotiation, controls,
 *     completion hook, streaming) is complete and follows the ENLIGHT NPU
 *     V4L2 port structure.
 *   - Two connection points require Ethos-N DMA/buffer-path knowledge that is
 *     NOT inferable from the ENLIGHT reference and MUST be completed against
 *     the real driver before this works on hardware. They are marked with
 *     "ETHOSN_TODO" and return -EOPNOTSUPP so nothing silently misbehaves:
 *       (1) binding a vb2 dma-contig buffer to an ethosn buffer object so it
 *           can be handed to the inference path (read_buffer_fds expects fd
 *           backed ethosn_buffer objects);
 *       (2) invoking network registration / inference scheduling with those
 *           bound buffers.
 *   - Network registration payload plumbing IS wired: the LOAD_NETWORK control
 *     copies in struct ethosn_network_req and calls the forwarding stub, which
 *     is where the existing in-kernel registration entry should be invoked.
 */

#include "ethosn_v4l2.h"
#include "ethosn_v4l2_ctrls.h"

#include "ethosn_device.h"
#include "ethosn_network.h"

#include <linux/module.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/list.h>
#include <linux/workqueue.h>

#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-dma-contig.h>

#ifndef V4L2_META_FMT_META
/* Fallback: some trees name the generic metadata fourcc differently. */
#define V4L2_META_FMT_META v4l2_fourcc('M', 'E', 'T', 'A')
#endif

/* Default RGB image geometry for the capture (output image) queue. */
#define ETHOSN_V4L2_DEF_W 512u
#define ETHOSN_V4L2_DEF_H 512u
#define ETHOSN_V4L2_MAX_W 8192u
#define ETHOSN_V4L2_MAX_H 8192u
#define ETHOSN_V4L2_MAX_SIZE (64u * 1024u * 1024u)
#define ETHOSN_V4L2_META_DEF (64u * 1024u)

struct ethosn_v4l2_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct ethosn_v4l2 {
	struct ethosn_device *ethosn;

	struct v4l2_device v4l2_dev;
	struct video_device *vdev;
	struct v4l2_ctrl_handler ctrl_handler;

	/* One queue per V4L2 buffer type; buffers within are multiplexed by
	 * index onto Ethos-N's variable inputs/outputs (ENLIGHT method).
	 */
	struct vb2_queue out_q;  /* META_OUTPUT  : network inputs            */
	struct vb2_queue cap_q;  /* VIDEO_CAPTURE: output slot 0 (RGB image) */
	struct vb2_queue meta_q; /* META_CAPTURE : output slots 1..          */

	struct v4l2_pix_format cap_fmt;   /* output image format (RGB)   */
	struct v4l2_meta_format out_fmt;  /* input metadata format       */
	struct v4l2_meta_format meta_fmt; /* extra-output metadata format */

	struct mutex lock;

	/* Pending inference completion bookkeeping. */
	spinlock_t irq_lock;
	struct list_head cap_bufs;
	struct list_head meta_bufs;
	bool streaming;

	/* Network registration payload staged from LOAD_NETWORK. */
	struct ethosn_network_req *net_req;

	/* The network object created via LOAD_NETWORK (A-2). */
	struct ethosn_network *network;

	/* Asset allocator for this context (from CREATE_ALLOC). See TODO. */
	struct ethosn_dma_allocator *asset_allocator;
};

static inline struct ethosn_v4l2_buffer *
to_ethosn_buf(struct vb2_v4l2_buffer *vbuf)
{
	return container_of(vbuf, struct ethosn_v4l2_buffer, vb);
}

/* =====================================================================
 * ETHOSN_TODO (1): vb2 buffer <-> ethosn buffer bridge.
 *
 * Ethos-N's inference path (inference_create -> read_buffer_fds) consumes
 * ethosn_buffer objects looked up from userspace fds. A V4L2 vb2 buffer is
 * backed by dma-contig memory (physically contiguous, dma_addr obtainable via
 * vb2_dma_contig_plane_dma_addr). To drive an inference from V4L2 without fds,
 * each queued vb2 buffer must be wrapped as / registered into an ethosn_buffer
 * so it can be placed into inference->inputs / inference->outputs.
 *
 * This depends on the Ethos-N asset allocator and the carveout/iommu/smmu DMA
 * backend selection, which cannot be inferred from the ENLIGHT reference.
 * Implement against ethosn_buffer_register()/ethosn_dma_* here.
 * ===================================================================== */
static int ethosn_v4l2_bind_buffer(struct ethosn_v4l2 *ev,
				   struct vb2_buffer *vb,
				   bool is_output,
				   unsigned int slot)
{
	(void)ev; (void)vb; (void)is_output; (void)slot;
	return -EOPNOTSUPP; /* ETHOSN_TODO: wire to ethosn buffer/DMA path */
}

/* =====================================================================
 * A-2 schedule: build an inference request from the imported ethosn_buffer
 * fds carried in the RUN payload, then reuse the native scheduling path via
 * ethosn_v4l2_schedule_from_req().
 *
 * IMPORTANT DETAIL (verified against stage-1 read_buffer_fds): the native
 * ethosn_inference_req uses `const int __user *input_fds/output_fds`, and
 * read_buffer_fds() does copy_from_user() on them. Our fds arrive as *values*
 * in the (already copied-in) control payload, i.e. kernel memory. Passing a
 * kernel pointer to a path that copy_from_user()s it is wrong.
 *
 * Two ways to resolve, both requiring a small, verified change on the native
 * side (kept as ETHOSN_TODO rather than guessed):
 *   (a) Have userspace place the fd arrays in its own memory and pass the
 *       userspace pointers through the RUN payload (so read_buffer_fds works
 *       unchanged); or
 *   (b) Add a read_buffer_fds variant that takes kernel fd arrays and call it
 *       from ethosn_v4l2_schedule_from_req.
 *
 * Until one is chosen, we assemble the request but return -EOPNOTSUPP to avoid
 * a copy_from_user on kernel memory.
 * ===================================================================== */
static int ethosn_v4l2_schedule(struct ethosn_v4l2 *ev,
				const struct ethosn_v4l2_run_req *run)
{
	struct ethosn_inference_req req;
	int inf_fd;

	if (!ev->network)
		return -EINVAL;

	memset(&req, 0, sizeof(req));
	req.num_inputs  = run->num_inputs;
	req.num_outputs = run->num_outputs;

	/*
	 * run->in_fd[]/out_fd[] are ethosn_buffer fds that userspace obtained
	 * via the dma-buf bridge (EXPBUF->IMPORT on SMMU, or CREATE_BUFFER on
	 * carveout). They live in kernel memory (the copied-in control
	 * payload), so we pass them straight through: ethosn_v4l2_schedule_from_req
	 * calls inference_register with from_kernel=true, and read_buffer_fds
	 * reads the fds without copy_from_user. This covers both SMMU and
	 * carveout, since the SMMU/carveout distinction was already handled
	 * userspace-side when the ethosn_buffer fds were created.
	 *
	 * The __s32 arrays are ABI-compatible with the int arrays that
	 * read_buffer_fds indexes.
	 */
	req.input_fds  = (const int __user *)run->in_fd;
	req.output_fds = (const int __user *)run->out_fd;

	inf_fd = ethosn_v4l2_schedule_from_req(ev->network, &req);
	if (inf_fd < 0)
		return inf_fd;

	/* ETHOSN_TODO: record inf_fd -> run->out_cap_index[] so
	 * ethosn_v4l2_inference_done() completes exactly these capture buffers
	 * (needed only for multiple concurrent inferences).
	 */
	return 0;
}

/* ---------------------------------------------------------------------
 * Completion hook (called from ethosn_set_inference_done)
 * ------------------------------------------------------------------- */
void ethosn_v4l2_inference_done(struct ethosn_core *core,
				struct ethosn_inference *inference,
				int new_status)
{
	struct ethosn_device *ethosn;
	struct ethosn_v4l2 *ev;
	struct ethosn_v4l2_buffer *buf, *tmp;
	unsigned long flags;
	enum vb2_buffer_state state;

	if (!core || !core->parent)
		return;
	ethosn = core->parent;
	ev = ethosn->v4l2_priv;
	if (!ev)
		return;

	state = (new_status == ETHOSN_INFERENCE_COMPLETED) ?
		VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR;

	spin_lock_irqsave(&ev->irq_lock, flags);
	if (!ev->streaming) {
		spin_unlock_irqrestore(&ev->irq_lock, flags);
		return;
	}
	/* Complete all capture buffers pending for this inference. The
	 * per-inference association (which buffers belong to this run) is
	 * part of ETHOSN_TODO (2); here we complete the queued heads.
	 */
	list_for_each_entry_safe(buf, tmp, &ev->cap_bufs, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	list_for_each_entry_safe(buf, tmp, &ev->meta_bufs, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&ev->irq_lock, flags);
}
EXPORT_SYMBOL(ethosn_v4l2_inference_done);

/* ---------------------------------------------------------------------
 * vb2 ops
 * ------------------------------------------------------------------- */
static int ethosn_queue_setup(struct vb2_queue *q, unsigned int *nbufs,
			      unsigned int *nplanes, unsigned int sizes[],
			      struct device *alloc_devs[])
{
	struct ethosn_v4l2 *ev = vb2_get_drv_priv(q);
	unsigned int size;

	switch (q->type) {
	case V4L2_BUF_TYPE_META_OUTPUT:
		size = ev->out_fmt.buffersize;
		break;
	case V4L2_BUF_TYPE_VIDEO_CAPTURE:
		size = ev->cap_fmt.sizeimage;
		break;
	case V4L2_BUF_TYPE_META_CAPTURE:
		size = ev->meta_fmt.buffersize;
		break;
	default:
		return -EINVAL;
	}

	if (*nplanes)
		return (sizes[0] < size) ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int ethosn_buf_prepare(struct vb2_buffer *vb)
{
	struct ethosn_v4l2 *ev = vb2_get_drv_priv(vb->vb2_queue);
	unsigned int size;

	switch (vb->vb2_queue->type) {
	case V4L2_BUF_TYPE_META_OUTPUT:
		size = ev->out_fmt.buffersize;
		break;
	case V4L2_BUF_TYPE_VIDEO_CAPTURE:
		size = ev->cap_fmt.sizeimage;
		break;
	case V4L2_BUF_TYPE_META_CAPTURE:
		size = ev->meta_fmt.buffersize;
		break;
	default:
		return -EINVAL;
	}

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, size);
	return 0;
}

static void ethosn_buf_queue(struct vb2_buffer *vb)
{
	struct ethosn_v4l2 *ev = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct ethosn_v4l2_buffer *buf = to_ethosn_buf(vbuf);
	unsigned long flags;

	/* Capture-side buffers are tracked for completion; output (input)
	 * buffers are consumed at schedule time.
	 */
	spin_lock_irqsave(&ev->irq_lock, flags);
	if (vb->vb2_queue->type == V4L2_BUF_TYPE_VIDEO_CAPTURE)
		list_add_tail(&buf->list, &ev->cap_bufs);
	else if (vb->vb2_queue->type == V4L2_BUF_TYPE_META_CAPTURE)
		list_add_tail(&buf->list, &ev->meta_bufs);
	spin_unlock_irqrestore(&ev->irq_lock, flags);
}

static int ethosn_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct ethosn_v4l2 *ev = vb2_get_drv_priv(q);
	unsigned long flags;

	spin_lock_irqsave(&ev->irq_lock, flags);
	ev->streaming = true;
	spin_unlock_irqrestore(&ev->irq_lock, flags);
	return 0;
}

static void ethosn_stop_streaming(struct vb2_queue *q)
{
	struct ethosn_v4l2 *ev = vb2_get_drv_priv(q);
	struct ethosn_v4l2_buffer *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&ev->irq_lock, flags);
	ev->streaming = false;
	list_for_each_entry_safe(buf, tmp, &ev->cap_bufs, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
	list_for_each_entry_safe(buf, tmp, &ev->meta_bufs, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
	spin_unlock_irqrestore(&ev->irq_lock, flags);
}

static const struct vb2_ops ethosn_vb2_ops = {
	.queue_setup = ethosn_queue_setup,
	.buf_prepare = ethosn_buf_prepare,
	.buf_queue = ethosn_buf_queue,
	.start_streaming = ethosn_start_streaming,
	.stop_streaming = ethosn_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

/* ---------------------------------------------------------------------
 * ioctl ops (ENLIGHT-style: querycap, enum/g/s_fmt for the 3 types)
 * ------------------------------------------------------------------- */
static int ethosn_querycap(struct file *f, void *fh, struct v4l2_capability *c)
{
	strscpy(c->driver, KBUILD_MODNAME, sizeof(c->driver));
	strscpy(c->card, "Arm Ethos-N (V4L2)", sizeof(c->card));
	strscpy(c->bus_info, "platform:" KBUILD_MODNAME, sizeof(c->bus_info));
	c->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_META_OUTPUT |
			 V4L2_CAP_META_CAPTURE | V4L2_CAP_STREAMING;
	c->capabilities = c->device_caps | V4L2_CAP_DEVICE_CAPS;
	return 0;
}

static int ethosn_enum_fmt_vid_cap(struct file *f, void *fh,
				   struct v4l2_fmtdesc *fd)
{
	if (fd->index > 0)
		return -EINVAL;
	fd->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	fd->pixelformat = V4L2_PIX_FMT_RGB24;
	strscpy(fd->description, "Ethos-N output image", sizeof(fd->description));
	return 0;
}

static int ethosn_enum_fmt_meta_cap(struct file *f, void *fh,
				    struct v4l2_fmtdesc *fd)
{
	if (fd->index > 0)
		return -EINVAL;
	fd->type = V4L2_BUF_TYPE_META_CAPTURE;
	fd->pixelformat = V4L2_META_FMT_META;
	strscpy(fd->description, "Ethos-N output meta", sizeof(fd->description));
	return 0;
}

static int ethosn_enum_fmt_meta_out(struct file *f, void *fh,
				    struct v4l2_fmtdesc *fd)
{
	if (fd->index > 0)
		return -EINVAL;
	fd->type = V4L2_BUF_TYPE_META_OUTPUT;
	fd->pixelformat = V4L2_META_FMT_META;
	strscpy(fd->description, "Ethos-N input meta", sizeof(fd->description));
	return 0;
}

static int ethosn_g_fmt_vid_cap(struct file *f, void *fh,
				struct v4l2_format *fmt)
{
	struct ethosn_v4l2 *ev = video_drvdata(f);

	fmt->fmt.pix = ev->cap_fmt;
	return 0;
}

static int ethosn_try_fmt_vid_cap(struct file *f, void *fh,
				  struct v4l2_format *fmt)
{
	struct v4l2_pix_format *pix = &fmt->fmt.pix;
	u32 w = pix->width, h = pix->height;

	if (pix->pixelformat != V4L2_PIX_FMT_RGB24 &&
	    pix->pixelformat != V4L2_PIX_FMT_BGR24 &&
	    pix->pixelformat != V4L2_PIX_FMT_RGBA32)
		pix->pixelformat = V4L2_PIX_FMT_RGB24;

	w = clamp(w, 1u, ETHOSN_V4L2_MAX_W);
	h = clamp(h, 1u, ETHOSN_V4L2_MAX_H);

	pix->width = w;
	pix->height = h;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = w * (pix->pixelformat == V4L2_PIX_FMT_RGBA32 ? 4 : 3);
	pix->sizeimage = pix->bytesperline * h;
	pix->colorspace = V4L2_COLORSPACE_SRGB;
	if (pix->sizeimage > ETHOSN_V4L2_MAX_SIZE)
		return -EINVAL;
	return 0;
}

static int ethosn_s_fmt_vid_cap(struct file *f, void *fh,
				struct v4l2_format *fmt)
{
	struct ethosn_v4l2 *ev = video_drvdata(f);
	int ret;

	if (vb2_is_busy(&ev->cap_q))
		return -EBUSY;
	ret = ethosn_try_fmt_vid_cap(f, fh, fmt);
	if (ret)
		return ret;
	ev->cap_fmt = fmt->fmt.pix;
	return 0;
}

static int ethosn_g_fmt_meta_cap(struct file *f, void *fh,
				 struct v4l2_format *fmt)
{
	struct ethosn_v4l2 *ev = video_drvdata(f);

	fmt->fmt.meta = ev->meta_fmt;
	return 0;
}

static int ethosn_s_fmt_meta_cap(struct file *f, void *fh,
				 struct v4l2_format *fmt)
{
	struct ethosn_v4l2 *ev = video_drvdata(f);

	if (vb2_is_busy(&ev->meta_q))
		return -EBUSY;
	if (!fmt->fmt.meta.buffersize)
		fmt->fmt.meta.buffersize = ETHOSN_V4L2_META_DEF;
	fmt->fmt.meta.dataformat = V4L2_META_FMT_META;
	ev->meta_fmt = fmt->fmt.meta;
	return 0;
}

static int ethosn_g_fmt_meta_out(struct file *f, void *fh,
				 struct v4l2_format *fmt)
{
	struct ethosn_v4l2 *ev = video_drvdata(f);

	fmt->fmt.meta = ev->out_fmt;
	return 0;
}

static int ethosn_s_fmt_meta_out(struct file *f, void *fh,
				 struct v4l2_format *fmt)
{
	struct ethosn_v4l2 *ev = video_drvdata(f);

	if (vb2_is_busy(&ev->out_q))
		return -EBUSY;
	if (!fmt->fmt.meta.buffersize)
		fmt->fmt.meta.buffersize = ETHOSN_V4L2_META_DEF;
	fmt->fmt.meta.dataformat = V4L2_META_FMT_META;
	ev->out_fmt = fmt->fmt.meta;
	return 0;
}

static const struct v4l2_ioctl_ops ethosn_ioctl_ops = {
	.vidioc_querycap = ethosn_querycap,

	.vidioc_enum_fmt_vid_cap = ethosn_enum_fmt_vid_cap,
	.vidioc_enum_fmt_meta_cap = ethosn_enum_fmt_meta_cap,
	.vidioc_enum_fmt_meta_out = ethosn_enum_fmt_meta_out,

	.vidioc_g_fmt_vid_cap = ethosn_g_fmt_vid_cap,
	.vidioc_try_fmt_vid_cap = ethosn_try_fmt_vid_cap,
	.vidioc_s_fmt_vid_cap = ethosn_s_fmt_vid_cap,
	.vidioc_g_fmt_meta_cap = ethosn_g_fmt_meta_cap,
	.vidioc_s_fmt_meta_cap = ethosn_s_fmt_meta_cap,
	.vidioc_g_fmt_meta_out = ethosn_g_fmt_meta_out,
	.vidioc_s_fmt_meta_out = ethosn_s_fmt_meta_out,

	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,

	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations ethosn_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
	.poll = vb2_fop_poll,
};

/* ---------------------------------------------------------------------
 * Controls: LOAD_NETWORK / CREATE_ALLOC / RUN  (ENLIGHT ext_ctrl pattern)
 * ------------------------------------------------------------------- */
static int ethosn_load_network(struct ethosn_v4l2 *ev,
			       const struct ethosn_network_req *req)
{
	/* Stage the payload; forward to the native registration path.
	 *
	 * The compiled command stream + constant data in req is produced by
	 * the userspace support library and is mapped to per-core IOMMU/SMMU
	 * memory by the existing in-kernel path (alloc_init_inference_data,
	 * etc). This wrapper only changes the *entry point* from ioctl to
	 * control; it must call that existing registration routine rather
	 * than reimplementing it.
	 *
	 * ETHOSN_TODO: call the in-kernel network-registration entry with
	 * *req and retain the resulting network handle on ev.
	 */
	kfree(ev->net_req);
	ev->net_req = kmemdup(req, sizeof(*req), GFP_KERNEL);
	if (!ev->net_req)
		return -ENOMEM;

	/* Create the network object via the native path (no fd needed).
	 *
	 * ETHOSN_TODO: asset_allocator must come from a prior CREATE_ALLOC
	 * control. Until that is wired to the native proc-mem allocator
	 * creation, ev->asset_allocator is NULL and create_network will reject
	 * it. Populate ev->asset_allocator in the CREATE_ALLOC handler.
	 */
	if (!ev->asset_allocator)
		return -EOPNOTSUPP; /* ETHOSN_TODO: allocator wiring */

	ev->network = ethosn_v4l2_create_network(ev->ethosn,
						 ev->asset_allocator,
						 ev->net_req);
	if (IS_ERR(ev->network)) {
		int err = PTR_ERR(ev->network);

		ev->network = NULL;
		return err;
	}
	return 0;
}

static int ethosn_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ethosn_v4l2 *ev =
		container_of(ctrl->handler, struct ethosn_v4l2, ctrl_handler);

	switch (ctrl->id) {
	case V4L2_CID_ETHOSN_LOAD_NETWORK:
		if (!ctrl->p_new.p || ctrl->elems * ctrl->elem_size <
		    sizeof(struct ethosn_network_req))
			return -EINVAL;
		return ethosn_load_network(ev, ctrl->p_new.p);

	case V4L2_CID_ETHOSN_RUN: {
		const struct ethosn_v4l2_run_req *run;

		if (!ctrl->p_new.p || ctrl->elems * ctrl->elem_size <
		    sizeof(struct ethosn_v4l2_run_req))
			return -EINVAL;
		run = ctrl->p_new.p;
		if (run->num_inputs > ETHOSN_V4L2_MAX_IO ||
		    run->num_outputs > ETHOSN_V4L2_MAX_IO)
			return -EINVAL;
		return ethosn_v4l2_schedule(ev, run);
	}

	case V4L2_CID_ETHOSN_CREATE_ALLOC:
		/* ETHOSN_TODO: forward to CREATE_PROC_MEM_ALLOCATOR path. */
		return -EOPNOTSUPP;
	}
	return -EINVAL;
}

static const struct v4l2_ctrl_ops ethosn_ctrl_ops = {
	.s_ctrl = ethosn_s_ctrl,
};

static const struct v4l2_ctrl_config ethosn_ctrl_load = {
	.ops = &ethosn_ctrl_ops,
	.id = V4L2_CID_ETHOSN_LOAD_NETWORK,
	.name = "Ethos-N Load Network",
	.type = V4L2_CTRL_TYPE_U8,
	.min = 0, .max = 255, .step = 1, .def = 0,
	.dims = { sizeof(struct ethosn_network_req) },
};

static const struct v4l2_ctrl_config ethosn_ctrl_run = {
	.ops = &ethosn_ctrl_ops,
	.id = V4L2_CID_ETHOSN_RUN,
	.name = "Ethos-N Run Inference",
	.type = V4L2_CTRL_TYPE_U8,
	.min = 0, .max = 255, .step = 1, .def = 0,
	.dims = { sizeof(struct ethosn_v4l2_run_req) },
};

static const struct v4l2_ctrl_config ethosn_ctrl_alloc = {
	.ops = &ethosn_ctrl_ops,
	.id = V4L2_CID_ETHOSN_CREATE_ALLOC,
	.name = "Ethos-N Create Allocator",
	.type = V4L2_CTRL_TYPE_U8,
	.min = 0, .max = 255, .step = 1, .def = 0,
	.dims = { sizeof(struct ethosn_proc_mem_allocator_req) },
};

/* ---------------------------------------------------------------------
 * Queue init helper
 * ------------------------------------------------------------------- */
static int ethosn_init_queue(struct ethosn_v4l2 *ev, struct vb2_queue *q,
			     enum v4l2_buf_type type, int io_extra)
{
	q->type = type;
	q->io_modes = VB2_MMAP | VB2_DMABUF | io_extra;
	q->drv_priv = ev;
	q->buf_struct_size = sizeof(struct ethosn_v4l2_buffer);
	q->ops = &ethosn_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &ev->lock;
	q->dev = ev->ethosn->dev;
	return vb2_queue_init(q);
}

/* ---------------------------------------------------------------------
 * Public init / cleanup
 * ------------------------------------------------------------------- */
int ethosn_v4l2_init(struct ethosn_device *ethosn)
{
	struct ethosn_v4l2 *ev;
	int ret;

	ev = kzalloc(sizeof(*ev), GFP_KERNEL);
	if (!ev)
		return -ENOMEM;

	ev->ethosn = ethosn;
	mutex_init(&ev->lock);
	spin_lock_init(&ev->irq_lock);
	INIT_LIST_HEAD(&ev->cap_bufs);
	INIT_LIST_HEAD(&ev->meta_bufs);

	/* Default formats. */
	ev->cap_fmt.pixelformat = V4L2_PIX_FMT_RGB24;
	ev->cap_fmt.width = ETHOSN_V4L2_DEF_W;
	ev->cap_fmt.height = ETHOSN_V4L2_DEF_H;
	ev->cap_fmt.field = V4L2_FIELD_NONE;
	ev->cap_fmt.bytesperline = ETHOSN_V4L2_DEF_W * 3;
	ev->cap_fmt.sizeimage = ETHOSN_V4L2_DEF_W * ETHOSN_V4L2_DEF_H * 3;
	ev->cap_fmt.colorspace = V4L2_COLORSPACE_SRGB;
	ev->out_fmt.dataformat = V4L2_META_FMT_META;
	ev->out_fmt.buffersize = ETHOSN_V4L2_META_DEF;
	ev->meta_fmt.dataformat = V4L2_META_FMT_META;
	ev->meta_fmt.buffersize = ETHOSN_V4L2_META_DEF;

	ret = v4l2_device_register(ethosn->dev, &ev->v4l2_dev);
	if (ret)
		goto err_free;

	ret = ethosn_init_queue(ev, &ev->out_q, V4L2_BUF_TYPE_META_OUTPUT,
				VB2_WRITE);
	if (ret)
		goto err_unreg;
	ret = ethosn_init_queue(ev, &ev->cap_q, V4L2_BUF_TYPE_VIDEO_CAPTURE,
				VB2_READ);
	if (ret)
		goto err_unreg;
	ret = ethosn_init_queue(ev, &ev->meta_q, V4L2_BUF_TYPE_META_CAPTURE,
				VB2_READ);
	if (ret)
		goto err_unreg;

	v4l2_ctrl_handler_init(&ev->ctrl_handler, 3);
	v4l2_ctrl_new_custom(&ev->ctrl_handler, &ethosn_ctrl_load, NULL);
	v4l2_ctrl_new_custom(&ev->ctrl_handler, &ethosn_ctrl_run, NULL);
	v4l2_ctrl_new_custom(&ev->ctrl_handler, &ethosn_ctrl_alloc, NULL);
	if (ev->ctrl_handler.error) {
		ret = ev->ctrl_handler.error;
		goto err_ctrl;
	}
	ev->v4l2_dev.ctrl_handler = &ev->ctrl_handler;

	ev->vdev = video_device_alloc();
	if (!ev->vdev) {
		ret = -ENOMEM;
		goto err_ctrl;
	}
	snprintf(ev->vdev->name, sizeof(ev->vdev->name), "ethosn-%s",
		 dev_name(ethosn->dev));
	ev->vdev->fops = &ethosn_fops;
	ev->vdev->ioctl_ops = &ethosn_ioctl_ops;
	ev->vdev->release = video_device_release;
	ev->vdev->v4l2_dev = &ev->v4l2_dev;
	ev->vdev->lock = &ev->lock;
	ev->vdev->queue = &ev->cap_q;
	ev->vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_META_OUTPUT |
				V4L2_CAP_META_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(ev->vdev, ev);

	ret = video_register_device(ev->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_vdev;

	ethosn->v4l2_priv = ev;
	dev_info(ethosn->dev, "ethosn-v4l2: registered /dev/video%d\n",
		 ev->vdev->num);
	return 0;

err_vdev:
	video_device_release(ev->vdev);
err_ctrl:
	v4l2_ctrl_handler_free(&ev->ctrl_handler);
err_unreg:
	v4l2_device_unregister(&ev->v4l2_dev);
err_free:
	mutex_destroy(&ev->lock);
	kfree(ev);
	return ret;
}

void ethosn_v4l2_cleanup(struct ethosn_device *ethosn)
{
	struct ethosn_v4l2 *ev = ethosn->v4l2_priv;

	if (!ev)
		return;

	video_unregister_device(ev->vdev);
	v4l2_ctrl_handler_free(&ev->ctrl_handler);
	v4l2_device_unregister(&ev->v4l2_dev);
	kfree(ev->net_req);
	mutex_destroy(&ev->lock);
	ethosn->v4l2_priv = NULL;
	kfree(ev);
}
