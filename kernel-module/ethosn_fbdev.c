// SPDX-License-Identifier: GPL-2.0-only
/*
 * Framebuffer (fbdev) front-end for the Arm Ethos-N NPU. See ethosn_fbdev.h.
 *
 * Two independent nodes (input + output), each with its own vmalloc buffer and
 * its own native ethosn_buffer (copy bridge; no shared region). Structure
 * follows the Apex two-node fbdev, adapted to Ethos-N's fd-based model.
 */

#include "ethosn_fbdev.h"

#include "ethosn_device.h"
#include "ethosn_network.h"

#include <linux/module.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/fb.h>
#include <linux/vmalloc.h>
#include <linux/mm.h>
#include <linux/wait.h>
#include <linux/sched.h>
#include <linux/uaccess.h>
#include <linux/version.h>

/* Default geometry; userspace may change via FBIOPUT_VSCREENINFO. */
#define ETHOSN_FB_DEF_W    512u
#define ETHOSN_FB_DEF_H    512u
#define ETHOSN_FB_MAX_W    8192u
#define ETHOSN_FB_MAX_H    8192u
#define ETHOSN_FB_MAX_BYTES (64u * 1024u * 1024u)

#ifndef FBIO_WAITFORVSYNC
#define FBIO_WAITFORVSYNC _IOW('F', 0x20, __u32)
#endif

/* Input node: push fb contents into this node's ethosn_buffer. */
#define ETHOSN_FBIO_SYNC _IO('E', 0x50)
/* Output node: block until the next inference result is copied in. */
#define ETHOSN_FBIO_WAIT _IO('E', 0x51)

enum ethosn_fb_dir {
	ETHOSN_FB_INPUT = 0,
	ETHOSN_FB_OUTPUT = 1,
};

struct ethosn_fb_node {
	struct ethosn_fbdev *parent;
	enum ethosn_fb_dir dir;
	struct fb_info *info;
	void *mem;
	size_t mem_size;

	/* This node's native ethosn_buffer fd + mapping (copy bridge).
	 * ETHOSN_TODO: create via the native CREATE_BUFFER path and map for
	 * copy. Left as -1 until wired (see ethosn_fb_bridge_todo()).
	 */
	int ethosn_buffer_fd;
};

struct ethosn_fbdev {
	struct ethosn_device *ethosn;
	spinlock_t lock;

	wait_queue_head_t wait;
	u32 result_seq;

	struct ethosn_fb_node node[2];
};

/* =====================================================================
 * ETHOSN_TODO (bridge): create/copy between a node's vmalloc fb and a native
 * ethosn_buffer. fbdev has no standard dma-buf export, so this is the copy
 * path (SMMU and carveout alike). Implement against the native CREATE_BUFFER /
 * SYNC_FOR_CPU|DEVICE paths, then use the resulting ethosn_buffer fd in the
 * inference request (via ethosn_v4l2_schedule_from_req).
 * ===================================================================== */
static int ethosn_fb_bridge_todo(struct ethosn_fb_node *node)
{
	(void)node;
	return -EOPNOTSUPP;
}

/* ---------------------------------------------------------------------
 * Completion hook: copy result into the output fb, wake waiters.
 * ------------------------------------------------------------------- */
void ethosn_fbdev_inference_done(struct ethosn_core *core,
				 struct ethosn_inference *inference,
				 int new_status)
{
	struct ethosn_device *ethosn;
	struct ethosn_fbdev *ef;
	unsigned long flags;

	if (!core || !core->parent)
		return;
	ethosn = core->parent;
	ef = ethosn->fbdev_priv;
	if (!ef)
		return;

	spin_lock_irqsave(&ef->lock, flags);
	/* ETHOSN_TODO: copy result from the output node's ethosn_buffer into
	 * node[ETHOSN_FB_OUTPUT].mem here. For now just bump the sequence so a
	 * waiter is released during bring-up.
	 */
	ef->result_seq++;
	spin_unlock_irqrestore(&ef->lock, flags);

	wake_up_interruptible(&ef->wait);
}
EXPORT_SYMBOL(ethosn_fbdev_inference_done);

/* ---------------------------------------------------------------------
 * fb_ops (shared; behaviour differs by node->dir)
 * ------------------------------------------------------------------- */
static int ethosn_fb_check_var(struct fb_var_screeninfo *var,
			       struct fb_info *info)
{
	u32 w = var->xres, h = var->yres, bpp = var->bits_per_pixel;

	if (bpp != 24 && bpp != 32)
		bpp = 32;
	if (w == 0 || w > ETHOSN_FB_MAX_W)
		w = ETHOSN_FB_DEF_W;
	if (h == 0 || h > ETHOSN_FB_MAX_H)
		h = ETHOSN_FB_DEF_H;
	if ((u64)w * h * (bpp / 8) > ETHOSN_FB_MAX_BYTES)
		return -EINVAL;

	var->xres = w;
	var->yres = h;
	var->xres_virtual = w;
	var->yres_virtual = h;
	var->bits_per_pixel = bpp;
	var->grayscale = 0;
	var->red.offset = 0;
	var->green.offset = 8;
	var->blue.offset = 16;
	var->red.length = var->green.length = var->blue.length = 8;
	if (bpp == 32) {
		var->transp.offset = 24;
		var->transp.length = 8;
	} else {
		var->transp.offset = 0;
		var->transp.length = 0;
	}
	return 0;
}

static int ethosn_fb_set_par(struct fb_info *info)
{
	struct fb_var_screeninfo *var = &info->var;

	info->fix.line_length = var->xres * (var->bits_per_pixel / 8);
	info->fix.visual = FB_VISUAL_TRUECOLOR;
	return 0;
}

static int ethosn_fb_setcolreg(unsigned int regno, unsigned int red,
			       unsigned int green, unsigned int blue,
			       unsigned int transp, struct fb_info *info)
{
	if (regno >= 16)
		return -EINVAL;
	if (info->pseudo_palette) {
		u32 *pal = info->pseudo_palette;

		pal[regno] = (red & 0xff00) >> 8 | (green & 0xff00) |
			     (blue & 0xff00) << 8;
	}
	return 0;
}

static int ethosn_fb_blank(int blank, struct fb_info *info)
{
	return 0; /* no real display */
}

static int ethosn_fb_mmap(struct fb_info *info, struct vm_area_struct *vma)
{
	struct ethosn_fb_node *node = info->par;
	unsigned long start = vma->vm_start;
	unsigned long size = vma->vm_end - vma->vm_start;
	unsigned long offset = vma->vm_pgoff << PAGE_SHIFT;
	char *pos = node->mem;

	if (offset + size > node->mem_size)
		return -EINVAL;
	pos += offset;
	while (size > 0) {
		unsigned long pfn = vmalloc_to_pfn(pos);

		if (remap_pfn_range(vma, start, pfn, PAGE_SIZE, vma->vm_page_prot))
			return -EAGAIN;
		start += PAGE_SIZE;
		pos += PAGE_SIZE;
		size -= min(size, (unsigned long)PAGE_SIZE);
	}
	return 0;
}

static int ethosn_fb_ioctl(struct fb_info *info, unsigned int cmd,
			   unsigned long arg)
{
	struct ethosn_fb_node *node = info->par;
	struct ethosn_fbdev *ef = node->parent;
	u32 cur;

	switch (cmd) {
	case ETHOSN_FBIO_SYNC:
		if (node->dir != ETHOSN_FB_INPUT)
			return -ENOTTY;
		/* ETHOSN_TODO: copy node->mem into this node's ethosn_buffer
		 * (bridge), then the input is ready for scheduling.
		 */
		return ethosn_fb_bridge_todo(node);

	case ETHOSN_FBIO_WAIT:
		if (node->dir != ETHOSN_FB_OUTPUT)
			return -ENOTTY;
		cur = READ_ONCE(ef->result_seq);
		return wait_event_interruptible(ef->wait,
					READ_ONCE(ef->result_seq) != cur);
	default:
		return -ENOTTY;
	}
}

static const struct fb_ops ethosn_fb_ops = {
	.owner = THIS_MODULE,
	.fb_check_var = ethosn_fb_check_var,
	.fb_set_par = ethosn_fb_set_par,
	.fb_setcolreg = ethosn_fb_setcolreg,
	.fb_blank = ethosn_fb_blank,
	.fb_mmap = ethosn_fb_mmap,
	.fb_ioctl = ethosn_fb_ioctl,
	.fb_fillrect = cfb_fillrect,
	.fb_copyarea = cfb_copyarea,
	.fb_imageblit = cfb_imageblit,
};

/* ---------------------------------------------------------------------
 * Per-node registration
 * ------------------------------------------------------------------- */
static int ethosn_fb_register_node(struct ethosn_fbdev *ef,
				   enum ethosn_fb_dir dir)
{
	struct ethosn_device *ethosn = ef->ethosn;
	struct ethosn_fb_node *node = &ef->node[dir];
	struct fb_info *info;
	size_t size;
	int ret;

	info = framebuffer_alloc(0, ethosn->dev);
	if (!info)
		return -ENOMEM;

	node->parent = ef;
	node->dir = dir;
	node->info = info;
	node->ethosn_buffer_fd = -1;
	info->par = node;

	size = PAGE_ALIGN((size_t)ETHOSN_FB_DEF_W * ETHOSN_FB_DEF_H * 4);
	node->mem = vzalloc(size);
	if (!node->mem) {
		ret = -ENOMEM;
		goto err_release;
	}
	node->mem_size = size;

	info->fbops = &ethosn_fb_ops;
#ifdef FBINFO_VIRTFB
	info->flags = FBINFO_VIRTFB;
#endif
#if LINUX_VERSION_CODE >= KERNEL_VERSION(5, 2, 0)
	info->screen_buffer = node->mem;
#else
	info->screen_base = (char __iomem __force *)node->mem;
#endif
	info->screen_size = size;
	info->pseudo_palette = kzalloc(sizeof(u32) * 16, GFP_KERNEL);
	if (!info->pseudo_palette) {
		ret = -ENOMEM;
		goto err_vfree;
	}

	snprintf(info->fix.id, sizeof(info->fix.id), "ethosn-fb-%s",
		 dir == ETHOSN_FB_INPUT ? "in" : "out");
	info->fix.type = FB_TYPE_PACKED_PIXELS;
	info->fix.visual = FB_VISUAL_TRUECOLOR;
	info->fix.accel = FB_ACCEL_NONE;
	info->fix.smem_len = size;

	info->var.xres = ETHOSN_FB_DEF_W;
	info->var.yres = ETHOSN_FB_DEF_H;
	info->var.bits_per_pixel = 32;
	ethosn_fb_check_var(&info->var, info);
	ethosn_fb_set_par(info);

	ret = register_framebuffer(info);
	if (ret < 0) {
		dev_err(ethosn->dev,
			"ethosn-fbdev: register_framebuffer(%s) failed: %d\n",
			info->fix.id, ret);
		goto err_palette;
	}

	/* ETHOSN_TODO: create this node's native ethosn_buffer here (needs the
	 * asset allocator, like the V4L2 LOAD path) so SYNC/completion can copy.
	 */
	dev_info(ethosn->dev, "ethosn-fbdev: registered /dev/fb%d (%s, no scanout)\n",
		 info->node, info->fix.id);
	return 0;

err_palette:
	kfree(info->pseudo_palette);
err_vfree:
	vfree(node->mem);
	node->mem = NULL;
err_release:
	framebuffer_release(info);
	node->info = NULL;
	return ret;
}

static void ethosn_fb_unregister_node(struct ethosn_fb_node *node)
{
	struct fb_info *info = node->info;

	if (!info)
		return;
	if (node->ethosn_buffer_fd >= 0) {
		/* ETHOSN_TODO: release the native ethosn_buffer. */
		node->ethosn_buffer_fd = -1;
	}
	unregister_framebuffer(info);
	kfree(info->pseudo_palette);
	vfree(node->mem);
	node->mem = NULL;
	framebuffer_release(info);
	node->info = NULL;
}

/* ---------------------------------------------------------------------
 * Public init / cleanup
 * ------------------------------------------------------------------- */
int ethosn_fbdev_init(struct ethosn_device *ethosn)
{
	struct ethosn_fbdev *ef;
	int ret;

	ef = kzalloc(sizeof(*ef), GFP_KERNEL);
	if (!ef)
		return -ENOMEM;

	ef->ethosn = ethosn;
	spin_lock_init(&ef->lock);
	init_waitqueue_head(&ef->wait);

	ret = ethosn_fb_register_node(ef, ETHOSN_FB_INPUT);
	if (ret)
		goto err_free;
	ret = ethosn_fb_register_node(ef, ETHOSN_FB_OUTPUT);
	if (ret)
		goto err_unreg_in;

	ethosn->fbdev_priv = ef;
	return 0;

err_unreg_in:
	ethosn_fb_unregister_node(&ef->node[ETHOSN_FB_INPUT]);
err_free:
	kfree(ef);
	return ret;
}

void ethosn_fbdev_cleanup(struct ethosn_device *ethosn)
{
	struct ethosn_fbdev *ef = ethosn->fbdev_priv;

	if (!ef)
		return;
	ethosn_fb_unregister_node(&ef->node[ETHOSN_FB_OUTPUT]);
	ethosn_fb_unregister_node(&ef->node[ETHOSN_FB_INPUT]);
	kfree(ef);
	ethosn->fbdev_priv = NULL;
}
