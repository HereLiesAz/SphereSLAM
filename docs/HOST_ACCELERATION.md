# Host acceleration

A host that already runs GPU work (OpenGL ES compute, Vulkan) can take over three kinds of the
library's CPU work. Each is one optional, process-wide hook that receives a list of jobs, so the host
can run them in one submission, together with its own.

| Hook | Module | Takes over |
| --- | --- | --- |
| `DescriptorMatching.matcher = BatchDescriptorMatcher { jobs -> … }` | `:reloc` (experimental) | brute-force kNN of `Relocalizer`, `TileMatcher`, `WallFeatureMap.matchDescriptors` / `growFromReloc`, photosphere tile matching |
| `LumaWarp.warper = LumaWarper { jobs -> … }` | `:sphereslam` | `MetricPageRectification.warpQuadToRect` (and so atlas page rectification), `RectifyHomography.warpCurrentToReference`, the oblique/preview virtual views, the turned frame of the tile search |
| `SuperPointDecoding.postprocessor = SuperPointPostprocessor { jobs -> … }` | `:models` (experimental) | softmax, non-max suppression and descriptor sampling |

Not covered: artoolkitX's KPM matcher, optical flow, ORB, and the box/area downscales.

## Contract

- Nothing installed: the CPU code runs, as before.
- Return one entry per job, in order. A null entry has that job run on the CPU; a null list, a list
  of the wrong length or anything thrown does so for all of them. A malformed entry (wrong size,
  index out of range, distances out of order) is run on the CPU too. `lastFailure` on each hook holds
  what was last thrown. A result that is well formed but wrong is used as it is: verify your kernel
  against the CPU.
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
