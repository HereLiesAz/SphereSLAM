package com.hereliesaz.sphereslam.warp

/** What a [LumaWarpJob] reads where the source image has no pixel. */
enum class LumaWarpBorder {
    /**
     * Every output pixel is sampled bilinearly; each of the four taps that falls outside the source
     * reads 0, and an output pixel whose homography denominator is 0 is 0. Jobs of this kind always
     * have [LumaWarpJob.supersample] 1.
     */
    ZERO_TAPS,

    /**
     * A sample counts only when its denominator is positive (`> 1e-12`) and its source position lies
     * in `[0, sourceWidth - 1] × [0, sourceHeight - 1]`; every other sample is mid-grey (128).
     */
    GREY_OUTSIDE,
}

/**
 * One perspective warp of an 8-bit luma image.
 *
 * With `n =` [supersample], output pixel `(x, y)` is the mean of the `n × n` bilinear samples at the
 * output positions `(x + (i + 0.5) / n - 0.5, y + (j + 0.5) / n - 0.5)` for `i, j` in `0 until n`,
 * rounded to nearest and clamped to `0..255`. A position `(a, b)` samples the source at
 * `((h0 a + h1 b + h2) / w, (h3 a + h4 b + h5) / w)`, `w = h6 a + h7 b + h8`, where `h` is
 * [sourceFromOutput] and source pixel centres are at whole numbers. [border] says what is read
 * outside the source.
 *
 * The arrays are the library's own, not copies: read them during [LumaWarper.warp] only.
 *
 * @property source luma rows, [sourceRowStride] bytes apart.
 * @property sourceFromOutput row-major 3×3 homography from output pixels to source pixels.
 */
class LumaWarpJob(
    val source: ByteArray,
    val sourceWidth: Int,
    val sourceHeight: Int,
    val sourceRowStride: Int,
    val sourceFromOutput: DoubleArray,
    val outputWidth: Int,
    val outputHeight: Int,
    val border: LumaWarpBorder,
    val supersample: Int,
)

/**
 * A host's own warp implementation (for example on its GPU), installed in [LumaWarp.warper].
 *
 * Called synchronously on whichever library thread needs the warp, possibly from several threads at
 * once; hop to a GPU thread inside [warp] and block until the pixels are back.
 */
fun interface LumaWarper {
    /**
     * Run [jobs] in one go. Return one entry per job, in order: `outputWidth * outputHeight` tightly
     * packed bytes, or null to have the library run that job on the CPU. A null return declines them
     * all, and anything thrown does the same.
     */
    fun warp(jobs: List<LumaWarpJob>): List<ByteArray?>?
}

/** Where the library's perspective warps are handed to the host. With nothing installed they run on the CPU. */
object LumaWarp {
    /** The host's warper, or null (the default) for the built-in CPU code. */
    @Volatile
    var warper: LumaWarper? = null

    /** What the installed warper last threw, or null. */
    @Volatile
    var lastFailure: Throwable? = null
        private set

    /**
     * Offer [jobs] to [warper] as one batch. A null entry means that job was not done (no warper, it
     * declined, it threw, or the output had the wrong size) and the caller must run it itself.
     * Never throws.
     */
    fun warp(jobs: List<LumaWarpJob>): List<ByteArray?> {
        val none = List<ByteArray?>(jobs.size) { null }
        val host = warper ?: return none
        if (jobs.isEmpty()) return none
        return try {
            val out = host.warp(jobs)
            if (out == null || out.size != jobs.size) {
                none
            } else {
                List(jobs.size) { i -> out[i]?.takeIf { it.size == jobs[i].outputWidth * jobs[i].outputHeight } }
            }
        } catch (t: Throwable) {
            lastFailure = t
            none
        }
    }
}
