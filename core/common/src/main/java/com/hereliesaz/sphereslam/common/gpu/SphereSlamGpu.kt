package com.hereliesaz.sphereslam.common.gpu

import com.hereliesaz.sphereslam.common.InternalSphereSlamApi

/**
 * SphereSLAM's own GPU acceleration (OpenGL ES 3.1 compute), shared by all its modules. It is on by
 * default and needs nothing from the app: it runs on a thread and EGL context of its own, so the
 * app's contexts are never touched. Wherever it cannot run or does not agree with the CPU, the CPU
 * code runs instead. See `docs/HOST_ACCELERATION.md`.
 */
object SphereSlamGpu {
    /** Set to false to keep the library's own work off the GPU. Host hooks are not affected. */
    @Volatile
    var enabled: Boolean = true

    /** Why the GPU was last not used, or null. */
    @OptIn(InternalSphereSlamApi::class)
    val lastFailure: Throwable?
        get() = GpuCompute.lastFailure
}
