// SPDX-License-Identifier: GPL-2.0-only
/*
 * ALSA front-end for the Arm Ethos-N NPU. See ethosn_alsa.h.
 *
 * ALSA transports mel-spectrogram tensors (not audio) to/from the NPU:
 *   playback ring -> (per period) schedule inference -> capture ring.
 *
 * Reuses the generic kernel entry points added for the V4L2 front-end
 * (ethosn_v4l2_create_network / ethosn_v4l2_schedule_from_req) and the
 * completion hook. The buffer bridge to ethosn_buffer (dma-buf import on SMMU,
 * copy on carveout) is shared in spirit with the V4L2 side; the remaining
 * open points are marked ETHOSN_TODO and mirror the V4L2 ones.
 */

#include "ethosn_alsa.h"

#include "ethosn_device.h"
#include "ethosn_network.h"

#include <linux/module.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/hrtimer.h>
#include <linux/math64.h>
#include <linux/version.h>

#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/initval.h>

/* Mel tensor transport constraints. "rate"/"channels" are nominal; the bytes
 * are tensor data, sized by the model. We accept a generous range.
 */
#define ETHOSN_ALSA_RATE_MIN     8000
#define ETHOSN_ALSA_RATE_MAX     48000
#define ETHOSN_ALSA_CH_MIN       1
#define ETHOSN_ALSA_CH_MAX       2
#define ETHOSN_ALSA_BUF_BYTES    (1024 * 1024)
#define ETHOSN_ALSA_PERIOD_MIN   256
#define ETHOSN_ALSA_PERIOD_MAX   (256 * 1024)

struct ethosn_alsa_stream {
	struct snd_pcm_substream *substream;
	unsigned int pos;
	unsigned int period_bytes;
	unsigned int buffer_bytes;
	bool running;
};

struct ethosn_alsa {
	struct ethosn_device *ethosn;
	struct snd_card *card;
	struct snd_pcm *pcm;

	spinlock_t lock;

	struct ethosn_alsa_stream playback; /* mel input  */
	struct ethosn_alsa_stream capture;  /* result out */

	/* Paces playback periods (no input-side hardware IRQ). */
	struct hrtimer timer;
	ktime_t period_time;

	/* Loaded network + allocator (see ETHOSN_TODO on wiring). */
	struct ethosn_network *network;
	struct ethosn_dma_allocator *asset_allocator;
};

static const struct snd_pcm_hardware ethosn_alsa_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID,
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_FLOAT_LE,
	.rates = SNDRV_PCM_RATE_8000_48000,
	.rate_min = ETHOSN_ALSA_RATE_MIN,
	.rate_max = ETHOSN_ALSA_RATE_MAX,
	.channels_min = ETHOSN_ALSA_CH_MIN,
	.channels_max = ETHOSN_ALSA_CH_MAX,
	.buffer_bytes_max = ETHOSN_ALSA_BUF_BYTES,
	.period_bytes_min = ETHOSN_ALSA_PERIOD_MIN,
	.period_bytes_max = ETHOSN_ALSA_PERIOD_MAX,
	.periods_min = 2,
	.periods_max = 1024,
};

/* ---------------------------------------------------------------------
 * Per-period inference scheduling (playback side).
 *
 * Each elapsed playback period holds one mel-spectrogram chunk. We would:
 *   1) bridge the ring region -> ethosn_buffer (dma-buf import on SMMU, or
 *      native CREATE_BUFFER + copy on carveout);
 *   2) build an ethosn_inference_req from those buffer fds;
 *   3) call ethosn_v4l2_schedule_from_req(network, &req).
 *
 * Steps 1-2 hit the same open points as the V4L2 path (dma-buf bridge from a
 * kernel ring, and the __user fd-array expectation of read_buffer_fds). They
 * are marked ETHOSN_TODO and this returns without scheduling so nothing
 * misbehaves silently.
 * ------------------------------------------------------------------- */
static int ethosn_alsa_schedule_period(struct ethosn_alsa *ea)
{
	if (!ea->network)
		return -EINVAL;

	/* ETHOSN_TODO:
	 *  - bridge current playback ring period -> ethosn_buffer fd(s)
	 *  - bridge capture ring period -> output ethosn_buffer fd(s)
	 *  - build ethosn_inference_req and call
	 *    ethosn_v4l2_schedule_from_req(ea->network, &req)
	 * Same DMA-bridge and __user-fd considerations as ethosn_v4l2.c.
	 */
	return -EOPNOTSUPP;
}

/* ---------------------------------------------------------------------
 * Completion hook: advance capture on inference completion.
 * ------------------------------------------------------------------- */
void ethosn_alsa_inference_done(struct ethosn_core *core,
				struct ethosn_inference *inference,
				int new_status)
{
	struct ethosn_device *ethosn;
	struct ethosn_alsa *ea;
	struct snd_pcm_substream *ss;
	unsigned long flags;
	bool elapsed = false;

	if (!core || !core->parent)
		return;
	ethosn = core->parent;
	ea = ethosn->alsa_priv;
	if (!ea)
		return;

	spin_lock_irqsave(&ea->lock, flags);
	ss = ea->capture.substream;
	if (ea->capture.running && ss) {
		/* ETHOSN_TODO: copy result tensor from the completed output
		 * ethosn_buffer into the capture ring at ea->capture.pos, then
		 * advance. For now just advance the pointer so the stream does
		 * not stall during bring-up.
		 */
		ea->capture.pos += ea->capture.period_bytes;
		if (ea->capture.buffer_bytes &&
		    ea->capture.pos >= ea->capture.buffer_bytes)
			ea->capture.pos -= ea->capture.buffer_bytes;
		elapsed = true;
	}
	spin_unlock_irqrestore(&ea->lock, flags);

	if (elapsed && ss)
		snd_pcm_period_elapsed(ss);
}
EXPORT_SYMBOL(ethosn_alsa_inference_done);

/* ---------------------------------------------------------------------
 * Playback timer: pace input periods and kick an inference each period.
 * ------------------------------------------------------------------- */
static enum hrtimer_restart ethosn_alsa_timer(struct hrtimer *t)
{
	struct ethosn_alsa *ea = container_of(t, struct ethosn_alsa, timer);
	struct snd_pcm_substream *ss;
	unsigned long flags;
	bool elapsed = false;

	spin_lock_irqsave(&ea->lock, flags);
	ss = ea->playback.substream;
	if (!ea->playback.running || !ss) {
		spin_unlock_irqrestore(&ea->lock, flags);
		return HRTIMER_NORESTART;
	}
	ea->playback.pos += ea->playback.period_bytes;
	if (ea->playback.buffer_bytes &&
	    ea->playback.pos >= ea->playback.buffer_bytes)
		ea->playback.pos -= ea->playback.buffer_bytes;
	elapsed = true;
	hrtimer_forward_now(t, ea->period_time);
	spin_unlock_irqrestore(&ea->lock, flags);

	/* Kick an inference for the mel chunk that just became available. */
	(void)ethosn_alsa_schedule_period(ea);

	if (elapsed && ss)
		snd_pcm_period_elapsed(ss);

	return HRTIMER_RESTART;
}

/* ---------------------------------------------------------------------
 * PCM ops
 * ------------------------------------------------------------------- */
static int ethosn_alsa_open(struct snd_pcm_substream *ss)
{
	ss->runtime->hw = ethosn_alsa_hw;
	return 0;
}

static int ethosn_alsa_close(struct snd_pcm_substream *ss)
{
	return 0;
}

static int ethosn_alsa_hw_params(struct snd_pcm_substream *ss,
				 struct snd_pcm_hw_params *p)
{
	return 0;
}

static int ethosn_alsa_hw_free(struct snd_pcm_substream *ss)
{
	return 0;
}

static int ethosn_alsa_prepare(struct snd_pcm_substream *ss)
{
	struct ethosn_alsa *ea = snd_pcm_substream_chip(ss);
	struct snd_pcm_runtime *rt = ss->runtime;
	struct ethosn_alsa_stream *s;
	unsigned long flags;

	s = (ss->stream == SNDRV_PCM_STREAM_PLAYBACK) ?
		&ea->playback : &ea->capture;

	spin_lock_irqsave(&ea->lock, flags);
	s->pos = 0;
	s->period_bytes = snd_pcm_lib_period_bytes(ss);
	s->buffer_bytes = snd_pcm_lib_buffer_bytes(ss);
	spin_unlock_irqrestore(&ea->lock, flags);

	if (ss->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		u64 ns = div_u64((u64)rt->period_size * NSEC_PER_SEC, rt->rate);

		ea->period_time = ns_to_ktime(ns);
	}
	return 0;
}

static int ethosn_alsa_trigger(struct snd_pcm_substream *ss, int cmd)
{
	struct ethosn_alsa *ea = snd_pcm_substream_chip(ss);
	struct ethosn_alsa_stream *s;
	unsigned long flags;
	bool playback = (ss->stream == SNDRV_PCM_STREAM_PLAYBACK);

	s = playback ? &ea->playback : &ea->capture;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
		spin_lock_irqsave(&ea->lock, flags);
		s->substream = ss;
		s->running = true;
		spin_unlock_irqrestore(&ea->lock, flags);
		if (playback)
			hrtimer_start(&ea->timer, ea->period_time,
				      HRTIMER_MODE_REL);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
		spin_lock_irqsave(&ea->lock, flags);
		s->running = false;
		spin_unlock_irqrestore(&ea->lock, flags);
		if (playback)
			hrtimer_cancel(&ea->timer);
		return 0;
	default:
		return -EINVAL;
	}
}

static snd_pcm_uframes_t ethosn_alsa_pointer(struct snd_pcm_substream *ss)
{
	struct ethosn_alsa *ea = snd_pcm_substream_chip(ss);
	struct ethosn_alsa_stream *s;
	unsigned int pos;
	unsigned long flags;

	s = (ss->stream == SNDRV_PCM_STREAM_PLAYBACK) ?
		&ea->playback : &ea->capture;

	spin_lock_irqsave(&ea->lock, flags);
	pos = s->pos;
	spin_unlock_irqrestore(&ea->lock, flags);
	return bytes_to_frames(ss->runtime, pos);
}

static const struct snd_pcm_ops ethosn_alsa_ops = {
	.open = ethosn_alsa_open,
	.close = ethosn_alsa_close,
	.hw_params = ethosn_alsa_hw_params,
	.hw_free = ethosn_alsa_hw_free,
	.prepare = ethosn_alsa_prepare,
	.trigger = ethosn_alsa_trigger,
	.pointer = ethosn_alsa_pointer,
};

/* ---------------------------------------------------------------------
 * Card creation / teardown
 * ------------------------------------------------------------------- */
int ethosn_alsa_init(struct ethosn_device *ethosn)
{
	struct ethosn_alsa *ea;
	struct snd_card *card;
	struct snd_pcm *pcm;
	int ret;

	ret = snd_card_new(ethosn->dev, SNDRV_DEFAULT_IDX1, "ethosn",
			   THIS_MODULE, sizeof(*ea), &card);
	if (ret < 0)
		return ret;

	ea = card->private_data;
	ea->ethosn = ethosn;
	ea->card = card;
	spin_lock_init(&ea->lock);
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 15, 0)
	hrtimer_setup(&ea->timer, ethosn_alsa_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
#else
	hrtimer_init(&ea->timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	ea->timer.function = ethosn_alsa_timer;
#endif

	strscpy(card->driver, "ethosn", sizeof(card->driver));
	strscpy(card->shortname, "Arm Ethos-N (mel)", sizeof(card->shortname));
	snprintf(card->longname, sizeof(card->longname),
		 "Arm Ethos-N mel-tensor transport (%s)", dev_name(ethosn->dev));

	ret = snd_pcm_new(card, "ethosn-pcm", 0, 1, 1, &pcm);
	if (ret < 0)
		goto err_free;
	pcm->private_data = ea;
	strscpy(pcm->name, "Ethos-N PCM", sizeof(pcm->name));
	ea->pcm = pcm;

	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_PLAYBACK, &ethosn_alsa_ops);
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_CAPTURE, &ethosn_alsa_ops);
	snd_pcm_set_managed_buffer_all(pcm, SNDRV_DMA_TYPE_VMALLOC, NULL,
				       0, ETHOSN_ALSA_BUF_BYTES);

	ret = snd_card_register(card);
	if (ret < 0)
		goto err_free;

	ethosn->alsa_priv = ea;
	dev_info(ethosn->dev, "ethosn-alsa: registered sound card '%s'\n",
		 card->shortname);

	/* ETHOSN_TODO: LOAD_NETWORK-equivalent for ALSA. A network must be
	 * registered (ethosn_v4l2_create_network) and ea->asset_allocator
	 * populated before scheduling can work. Expose an ALSA control or
	 * reuse the V4L2 LOAD path so both front-ends share one network.
	 */
	return 0;

err_free:
	snd_card_free(card);
	return ret;
}

void ethosn_alsa_cleanup(struct ethosn_device *ethosn)
{
	struct ethosn_alsa *ea = ethosn->alsa_priv;

	if (!ea)
		return;
	hrtimer_cancel(&ea->timer);
	snd_card_free(ea->card);
	ethosn->alsa_priv = NULL;
}
