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
