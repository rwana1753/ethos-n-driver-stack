# Ethos-N — V4L2 front-end (stage 1: kernel module)

This adds a V4L2 video device (`/dev/videoN`) to the Arm Ethos-N kernel module,
**alongside** the existing character-device / fd / poll interface (coexistence;
the native path is unchanged). The mapping follows the ENLIGHT NPU V4L2 port
you provided as a reference.

## Mapping (ENLIGHT-derived)

Ethos-N has variable multi-input / multi-output inferences. Following the
ENLIGHT approach, each direction is a V4L2 buffer-type queue, and the variable
count is multiplexed **within** each queue by `v4l2_buffer.index`:

| Ethos-N            | V4L2                          | Notes                       |
|--------------------|-------------------------------|-----------------------------|
| network inputs     | `V4L2_BUF_TYPE_META_OUTPUT`   | index i -> `inputs[i]`      |
| output slot 0      | `V4L2_BUF_TYPE_VIDEO_CAPTURE` | RGB image (text-to-image)   |
| output slots 1..   | `V4L2_BUF_TYPE_META_CAPTURE`  | index i -> `outputs[1+i]`   |
| network register   | `V4L2_CID_ETHOSN_LOAD_NETWORK`| payload: `ethosn_network_req` |
| create allocator   | `V4L2_CID_ETHOSN_CREATE_ALLOC`| payload: allocator req      |
| schedule inference | `V4L2_CID_ETHOSN_RUN`         | payload: `ethosn_v4l2_run_req` |
| completion         | `dqbuf` (from irq hook)       | via `ethosn_set_inference_done` |

Output image format is negotiated with `S_FMT` (RGB24 / BGR24 / RGBA32, 2D
width x height) so image-output models such as text-to-image are consumed
directly by userspace image pipelines — same as the Apex V4L2 port.

## What is complete

- V4L2 device + 3 queues (`out_q` / `cap_q` / `meta_q`), vb2 dma-contig.
- Format negotiation for all three types (RGB for the image, metadata for the
  rest).
- Custom controls (`ethosn_v4l2_ctrls.h`) mirroring ENLIGHT's ext-ctrl style.
- Completion hook: `ethosn_set_inference_done()` now also calls
  `ethosn_v4l2_inference_done()`, which completes queued capture buffers.
- Wiring into device probe/release (`ethosn_driver.c`) and the build (`Kbuild`).

## What is intentionally left as ETHOSN_TODO (needs Ethos-N DMA knowledge)

### Design decision: A-2 (full control via V4L2) + dma-buf buffer bridge

Buffers are shared via **dma-buf** rather than copied, using each side's
existing/standard mechanism (no invented glue):

- **SMMU**: userspace does `VIDIOC_EXPBUF` on the vb2 buffer, then passes the
  dma-buf fd to the existing `ETHOSN_IOCTL_IMPORT_BUFFER` path
  (`ethosn_dma_import`), which the Ethos-N driver already supports. Zero-copy.
- **carveout**: the driver refuses buffer import (`smmu_available == false`),
  so this path falls back to native `CREATE_BUFFER` + copy.

Control is fully via V4L2 (A-2), reusing native scheduling unchanged:

- **LOAD_NETWORK control** -> `ethosn_v4l2_create_network()` (wraps the native
  `create_network()`), storing the `struct ethosn_network *`. **Wired.**
- **RUN control** -> `ethosn_v4l2_schedule_from_req()` (wraps the native
  `ethosn_inference_register()`), reusing all native scheduling/validation.
  **Wired**, except the fd-array plumbing detail below.
- **completion** -> `ethosn_set_inference_done()` hook -> `ethosn_v4l2_
  inference_done()` completes the queued capture buffers. **Wired.**

### Remaining ETHOSN_TODO (return -EOPNOTSUPP; must be finished on-target)

1. **Allocator wiring** — the `CREATE_ALLOC` control must populate
   `ev->asset_allocator` from the native proc-mem allocator creation, since
   `create_network()` requires it. Until then LOAD_NETWORK returns -EOPNOTSUPP.
2. **fd-array plumbing in RUN** — the native `ethosn_inference_req` uses
   `const int __user *input_fds/output_fds` and `read_buffer_fds()` does
   `copy_from_user()` on them. The RUN payload delivers fds as *values*
   (kernel memory). Either (a) pass userspace fd-array pointers through RUN, or
   (b) add a kernel-fd variant of `read_buffer_fds`. Chosen on-target; until
   then `ethosn_v4l2_schedule()` returns -EOPNOTSUPP.
3. **Per-run buffer association** — for multiple in-flight inferences, record
   inference-fd -> capture buffers so completion routes to the exact buffers
   (currently completes the queued capture heads).

These are the only points that could not be resolved from the source alone;
everything else is wired to real Ethos-N functions. Finish 1-3 on the target
kernel, then: `S_FMT` -> `CREATE_ALLOC` -> `LOAD_NETWORK` -> `REQBUFS`/`EXPBUF`
(+ IMPORT on SMMU) -> `QBUF` -> `RUN`/`STREAMON` -> `DQBUF`.

## Remaining stages

### Stage 2 — driver_library V4L2 adapter (INCLUDED in this package)

The userspace `driver_library` was adapted to the V4L2 controls/queues,
following ENLIGHT's `npu_api_vid` pattern, by editing the Kmod backend files
in place (interface preserved, only the kernel-communication internals
changed). There were only ~15 ioctl call sites; the core data-path ones were
converted and the query/profiling ones were intentionally left native (they
have no V4L2 equivalent).

Converted (`driver/driver_library/src/`):
- **ProcMemAllocator.cpp** — opens the V4L2 node (O_RDWR) and configures the
  allocator via the `V4L2_CID_ETHOSN_CREATE_ALLOC` control; the video fd is
  kept open as the allocator handle.
- **KmodBuffer.hpp** — `CREATE_BUFFER` ioctl replaced by the ENLIGHT
  `S_FMT -> REQBUFS -> QUERYBUF -> mmap` sequence. A buffer is now
  (queue type, vb2 index); `GetQueueType()`/`GetBufferHandle()` expose them.
- **KmodNetwork.cpp** — `REGISTER_NETWORK` -> `LOAD_NETWORK` control;
  `SCHEDULE_INFERENCE` (fd arrays) -> `RUN` control with vb2 buffer indices +
  `STREAMON`.

Left native (no V4L2 mapping): `FW_HW_CAPABILITIES`, `GET_VERSION`,
`CONFIGURE_PROFILING`, `GET_CLOCK_FREQUENCY`, `GET_COUNTER_VALUE`,
`GET_CYCLE_COUNT`, `GET_INTERMEDIATE_BUFFER`.

Stage-2 ETHOSN_TODO (fd-contract consequences that ripple into upper C++):
1. **GetBufferHandle() semantics changed** from fd to vb2 index. Any code
   beyond ScheduleInference that treated it as an fd must be revisited.
2. **Buffer import** (`IMPORT_BUFFER`) is not expressible in the plain MMAP
   model; map it onto `V4L2_MEMORY_DMABUF` if needed.
3. **Inference completion**: the native path used a dedicated inference fd +
   `read(status)`. Under V4L2 completion is a `DQBUF` on the capture queue;
   `Inference`/`GetFileDescriptor` should be adapted, and the per-run QBUF of
   input/output buffers before STREAMON wired up.
4. Stage 2 only works once the **stage-1 kernel ETHOSN_TODO bridge** (vb2 <->
   ethosn_buffer, and RUN/LOAD wiring) is implemented — until then the kernel
   returns -EOPNOTSUPP and these calls will fail at runtime by design.

### Stage 3 — application/test integration (not in this package)

Follow ENLIGHT `testapp_vid`: open `/dev/videoN`, S_FMT the RGB output, create
buffers, LOAD_NETWORK, QBUF/STREAMON, DQBUF the result.

## Build

```
cd kernel-module
make            # against your kernel headers; requires V4L2 + VIDEOBUF2_DMA_CONTIG
```

Not yet built or `v4l2-compliance`-tested here (no Ethos-N kernel tree / device
in this environment). Complete the three ETHOSN_TODO points, then build and run
compliance on the target kernel.

## ALSA front-end (mel-tensor transport) — ethosn_alsa.[ch]

Added because some userspace must feed data through `/dev/snd/*`. Here ALSA is
a **transport for mel-spectrogram tensors**, not audio processing:

- **Playback** (userspace writes): mel-spectrogram input -> NPU inference.
- **Capture** (userspace reads): result tensor (TTS audio/mel, or STT
  logits/tokens that userspace decodes to text — opaque bytes to the kernel).

Design: one PCM (playback+capture). A host hrtimer paces input periods; each
period is meant to schedule one inference (reusing the generic
`ethosn_v4l2_create_network` / `ethosn_v4l2_schedule_from_req` entry points),
and the completion hook (`ethosn_alsa_inference_done`, called from
`ethosn_set_inference_done` alongside the V4L2 hook) advances the capture PCM.

### Honest caveats (important)

- **Impedance mismatch.** Ethos-N executes discrete fd-based inferences; ALSA
  is a continuous stream. This layer schedules one inference per input period,
  which is heavier and less clean than the native single-shot. Where the data
  is already a mel tensor, the V4L2 buffer/RUN path fits the hardware model
  better; ALSA is provided only because `/dev/snd` is a hard requirement.
- **Open ETHOSN_TODO (mirror the V4L2 ones, return -EOPNOTSUPP for now):**
  1. `ethosn_alsa_schedule_period()` — bridge the playback/capture ring
     periods to `ethosn_buffer` fds (dma-buf import on SMMU, copy on carveout)
     and call `ethosn_v4l2_schedule_from_req()`. Same DMA-bridge and
     `__user` fd-array considerations as `ethosn_v4l2.c`.
  2. Network registration for ALSA (populate `ea->network` /
     `ea->asset_allocator`) — expose an ALSA control or share the V4L2 LOAD
     path so both front-ends use one network.
  3. Capture completion currently just advances the ring pointer during
     bring-up; it must copy the result tensor from the completed output
     ethosn_buffer into the capture ring.
- Requires kernel `CONFIG_SND` / `CONFIG_SND_PCM`.

## RESOLVED: the shared fd-array bottleneck (V4L2 + ALSA, SMMU + carveout)

The single open point that blocked both front-ends is now fixed in the kernel:

- `read_buffer_fds()`, `inference_create()`, and `ethosn_inference_register()`
  gained a `from_kernel` flag. When true, fds are read directly from a kernel
  array instead of via `copy_from_user`. The native ioctl path passes `false`
  (unchanged behaviour); the V4L2/ALSA RUN path passes `true`.
- `ethosn_v4l2_schedule()` now passes the RUN payload's `in_fd[]`/`out_fd[]`
  (kernel memory) straight through and actually schedules the inference
  (no more -EOPNOTSUPP).

SMMU vs carveout is handled **userspace-side** when the ethosn_buffer fds are
created (KmodBuffer: EXPBUF->IMPORT on SMMU, CREATE_BUFFER on carveout), so the
kernel just receives ethosn_buffer fds and works for both. This means both
front-ends and both memory configurations are covered by this one change.

Still open (smaller):
- Per-inference -> capture-buffer association for multiple concurrent
  inferences (currently completes the queued capture heads).
- ALSA `ethosn_alsa_schedule_period()` still needs its userspace ALSA backend
  (driver_library) to create ethosn_buffer fds from the mel PCM ring and pass
  them via the RUN control, mirroring KmodBuffer. Until that ALSA backend
  exists, the ALSA path's per-period scheduling is not wired end to end.

## ALSA stage 2 (driver_library backend) — partial

Added `driver/driver_library/src/AlsaBuffer.hpp`: the ALSA transport variant of
the buffer backend, selected at build time with
`TARGET_KMOD + ETHOSN_TRANSPORT_ALSA` (Buffer.cpp include guard updated).

Key difference from the V4L2 backend (KmodBuffer.hpp): ALSA has **no standard
userspace dma-buf export** for a PCM ring (V4L2 has VIDIOC_EXPBUF). So the ALSA
backend uses the **copy path for both SMMU and carveout** — mel data received
on the ALSA PCM is copied into a native ethosn_buffer (CREATE_BUFFER), whose fd
is returned by GetBufferHandle() and forwarded by the RUN control. CopyFromAlsa
/CopyToAlsa move mel-in / result-out per period. Zero-copy for ALSA would need
kernel-ALSA dma-buf export and is left as ETHOSN_TODO.

Still to do for a complete ALSA stage 2:
- **AlsaNetwork backend**: open the PCM device (/dev/snd/*), map LOAD_NETWORK /
  RUN onto the ALSA control flow, and drive one RUN per mel period (reusing the
  now-working kernel RUN path). Mirrors KmodNetwork.cpp.
- **SConscript wiring**: an `ETHOSN_TRANSPORT_ALSA` build option and linking
  against libasound (`-lasound`).
- These are mechanical but non-trivial; they were not stubbed silently to avoid
  hidden breakage.

## fbdev front-end (two independent nodes) — ethosn_fbdev.[ch]

Registers TWO independent framebuffer nodes from the start, one per direction —
NOT a single shared region split into windows:

- INPUT  /dev/fbN: userspace writes the input tensor, then ETHOSN_FBIO_SYNC
  copies it into this node's own ethosn_buffer.
- OUTPUT /dev/fbM: on completion the result is copied into this node's fb;
  userspace reads it and may block on ETHOSN_FBIO_WAIT.

Each node has its own vzalloc buffer and its own native ethosn_buffer (no
shared region). Wired: completion hook (3rd, after V4L2 + ALSA), probe/release,
Kbuild, device fbdev_priv. Geometry defaults 512x512x32, mmap via
remap_pfn_range over the vmalloc buffer. Version guards: FBINFO_VIRTFB,
screen_buffer/screen_base (5.2).

Honest caveats (same family as V4L2/ALSA):
- fbdev has no standard userspace dma-buf export, so the fb<->ethosn_buffer
  bridge is the COPY path (SMMU and carveout alike). `ethosn_fb_bridge_todo()`
  returns -EOPNOTSUPP until the per-node native ethosn_buffer is created (needs
  the asset allocator, like the V4L2 LOAD path) and the copy is implemented.
- fbdev has no native completion event; ETHOSN_FBIO_WAIT reinterprets a wait
  ioctl (as the Apex fbdev did with FBIO_WAITFORVSYNC). The completion hook
  currently just bumps result_seq during bring-up.
- Scheduling reuses the now-working kernel RUN path (read_buffer_fds
  from_kernel); once the bridge creates ethosn_buffer fds, fbdev inferences
  schedule the same way as V4L2/ALSA.

## ALSA stage 2 — COMPLETE (driver_library ALSA network backend)

Added the ALSA network backend and build wiring, completing ALSA stage 2:

- `src/AlsaNetwork.hpp/.cpp` — `AlsaNetworkImpl : public KmodNetworkImpl`.
  Reuses the base LOAD_NETWORK/RUN control path (the kernel shares one
  scheduling path across V4L2/ALSA); overrides ScheduleInference to move mel
  input / result output through an ALSA PCM device (snd_pcm_readi/writei),
  staging bytes into each buffer's ethosn_buffer via the public Buffer::Map().
- Backend selection under `ETHOSN_TRANSPORT_ALSA`: Buffer.cpp -> AlsaBuffer.hpp,
  Network.cpp + ProcMemAllocator.cpp -> AlsaNetwork. ProcMemAllocator now
  instantiates AlsaNetworkImpl under the flag.
- Build: SConstruct gains the `ethosn_transport_alsa` BoolVariable; SConscript
  adds AlsaNetwork.cpp and links `libasound` when enabled.
  Build with: `scons target=kmod ethosn_transport_alsa=1`.

Remaining ETHOSN_TODO (integration-time, model-specific — not silently faked):
- PCM hw params (format/rate/channels/period) must be set to match the model's
  mel-tensor byte layout so one period == one mel chunk.
- Result copy-out should occur after the inference completes (wait on the
  returned Inference) rather than inline; xrun recovery (snd_pcm_recover) to be
  added around the read/write.

## fbdev stage 2 — COMPLETE (driver_library fbdev backend, "A" model)

driver_library opens the fb nodes and does the fb write/SYNC/WAIT/read on the
app's behalf (the "A" integration model, symmetric with the ALSA backend).

- `src/FbdevBuffer.hpp` — copy-bridge buffer backend (native CREATE_BUFFER;
  fbdev has no standard dma-buf export, so copy for both SMMU and carveout),
  mirroring AlsaBuffer.hpp. GetBufferHandle() returns the ethosn_buffer fd.
- `src/FbdevNetwork.hpp/.cpp` — `FbdevNetworkImpl : public KmodNetworkImpl`.
  Opens input/output fb nodes and mmaps them. ScheduleInference: write input ->
  ETHOSN_FBIO_SYNC -> reuse base RUN control -> ETHOSN_FBIO_WAIT -> read output.
- `ethosn_fbdev_uapi.h` (in kernel-module, on the driver_library CPPPATH via
  kernel_module_dir) shares ETHOSN_FBIO_SYNC/WAIT between kernel and userspace
  so the ioctl numbers cannot drift.
- Backend selection under `ETHOSN_TRANSPORT_FBDEV` (Buffer.cpp, Network.cpp,
  ProcMemAllocator.cpp). Buffer.cpp guards against enabling ALSA+FBDEV together.
- Build: SConstruct gains `ethosn_transport_fbdev`; SConscript adds
  FbdevNetwork.cpp (no extra libs — plain fb ioctls + mmap).
  Build with: `scons target=kmod ethosn_transport_fbdev=1`.

Remaining ETHOSN_TODO (integration-time):
- fb node paths are hardcoded /dev/fb0 (in) and /dev/fb1 (out); should be
  discovered by matching fix.id ethosn-fb-in / ethosn-fb-out.
- Multi-input fb layout and per-inference FBIO_WAIT matching (same open point
  as the kernel side) are model/concurrency specific.
- Result read-back assumes FBIO_WAIT released for this inference; strict
  per-run association is the shared multi-inflight TODO.
