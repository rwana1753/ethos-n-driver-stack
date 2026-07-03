/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ALSA front-end for the Arm Ethos-N NPU kernel module.
 *
 * Purpose: some userspace must feed data through /dev/snd/*. Here ALSA is a
 * transport for MEL-SPECTROGRAM tensors (TTS/STT), NOT an audio-processing
 * layer. A "PCM buffer" carries a mel tensor in, and a result tensor out; the
 * kernel only moves bytes.
 *
 *   - Playback (userspace writes): mel-spectrogram input -> NPU inference.
 *   - Capture  (userspace reads):  result tensor out. For TTS this is audio/
 *     mel; for STT it is logits/tokens that userspace decodes to text
 *     (the kernel does not distinguish — it is opaque tensor bytes).
 *
 * Coexists with the native fd interface and the V4L2 front-end. Reuses the
 * generic kernel entry points (ethosn_v4l2_create_network /
 * ethosn_v4l2_schedule_from_req) and the completion hook.
 *
 * IMPEDANCE NOTE: Ethos-N executes discrete fd-based inferences, while ALSA is
 * a continuous streaming model. This layer schedules one inference per input
 * period, which is heavier than a native single-shot; see the .c for the
 * open ETHOSN_TODO points (fd-array plumbing, per-run association, DMA bridge).
 */

#ifndef _ETHOSN_ALSA_H_
#define _ETHOSN_ALSA_H_

struct ethosn_device;
struct ethosn_core;
struct ethosn_inference;

/* Register an ALSA card for the device. Non-fatal on failure. */
int ethosn_alsa_init(struct ethosn_device *ethosn);

/* Tear down the ALSA card. Safe if init failed or was never called. */
void ethosn_alsa_cleanup(struct ethosn_device *ethosn);

/*
 * Completion hook, called from ethosn_set_inference_done() alongside the
 * V4L2 hook and the native poll wakeup. Advances the capture PCM if a
 * streaming session is mirroring this inference. No-op otherwise.
 */
void ethosn_alsa_inference_done(struct ethosn_core *core,
				struct ethosn_inference *inference,
				int new_status);

#endif /* _ETHOSN_ALSA_H_ */
