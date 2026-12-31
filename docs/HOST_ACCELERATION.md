# GPU acceleration

SphereSLAM has its own GPU code for three kinds of its CPU work. It is on by default: an app that
depends on the library gets it without writing anything. A host that already runs GPU work (OpenGL
ES compute, Vulkan) can take over the same work with its own kernels.

Precedence, job by job: **a host hook, then the library's GPU, then the CPU.**

| Work | Module | Host hook |
| --- | --- | --- |
| brute-force kNN of `Relocalizer`, `TileMatcher`, `WallFeatureMap.matchDescriptors` / `growFromReloc`, photosphere tile matching | `:reloc` (experimental) | `DescriptorMatching.matcher = BatchDescriptorMatcher { jobs -> … }` |
| `MetricPageRectification.warpQuadToRect` (and so atlas page rectification), `RectifyHomography.warpCurrentToReference`, the oblique/preview virtual views, the turned frame of the tile search | `:sphereslam` | `LumaWarp.warper = LumaWarper { jobs -> … }` |
| SuperPoint softmax, non-max suppression and descriptor sampling | `:models` (experimental) | `SuperPointDecoding.postprocessor = SuperPointPostprocessor { jobs -> … }` |

Not covered by either: artoolkitX's KPM matcher, optical flow, ORB, and the box/area downscales.

## The library's GPU

- OpenGL ES 3.1 compute on one thread (`sphereslam-gpu`) with an EGL context of its own. The app's
  contexts are never made current, changed or destroyed, and the EGL display is never terminated.
  Callers block until the result is back, from any thread, with or without a GL context of their own.
- Softmax and suppression run on the GPU for SuperPoint; sorting and descriptor sampling stay on
  the CPU.
- Small jobs stay on the CPU, where the round trip would cost more: warps under 100,000 samples,
  matches under 50,000 query/train pairs, score maps under 16,384 pixels. Matching also needs
  `k <= 8`.
- Each kernel is first run on a small job and compared with the CPU. A kernel that does not compile
  or disagrees is not used.
- No GLES 3.1, a GL error or a timeout turns the GPU off for the rest of the process. A buffer over
  the device's limit (or 64 MB) sends that batch to the CPU. None of this is reported to the caller.
  `SphereSlamGpu.lastFailure` says why.
- Opt out with `SphereSlamGpu.enabled = false` (`com.hereliesaz.sphereslam.common.gpu`).
- Warps are computed in 32-bit floats; a pixel may differ from the CPU's by a level or two.

## Host hooks

- Nothing installed: the library's GPU or CPU code runs.
- Return one entry per job, in order. A null entry leaves that job to the library; a null list, a
  list of the wrong length or anything thrown does so for all of them. A malformed entry (wrong size,
  index out of range, distances out of order) is done by the library too. `lastFailure` on each hook
  holds what was last thrown. A result that is well formed but wrong is used as it is: verify your
  kernel against the CPU.
- Calls are synchronous, on the library thread that needs the result, and may come from several
  threads at once. To fold them into a GPU round, queue the jobs to your GPU thread and block the
  caller until the round completes. Do not wait there for anything the calling thread must do, and do
  not call back into the library.
- The arrays and Mats in a job belong to the library: read them during the call only.

## Batching

`TileMatcher.evaluate` offers all its candidates at once; the photosphere tile search offers all
candidate tiles, all calibration neighbours of a tile, or all stereo partners of a new tile at once.
Every other call is a batch of one; batches from different threads are the host's to combine.

## What each job means

The KDoc of `DescriptorMatchJob` / `DescriptorMatches`, `LumaWarpJob` / `LumaWarpBorder` and
`SuperPointDecodeJob` defines the results exactly. `SQUARED_L2` is what `Relocalizer` uses for float
descriptors (the ratio test is applied to squared distances); `WallFeatureMap` uses `L2`.
