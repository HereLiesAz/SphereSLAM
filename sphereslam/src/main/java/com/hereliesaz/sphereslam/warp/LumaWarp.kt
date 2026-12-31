package com.hereliesaz.sphereslam.warp

import android.opengl.GLES20
import com.hereliesaz.sphereslam.common.gpu.GpuCompute
import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.math.abs
import kotlin.math.floor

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

/**
 * Where the library's perspective warps are accelerated: by [warper] when the host installs one,
 * else (for warps large enough to be worth it) by the library's own GPU kernel, else on the CPU.
 */
object LumaWarp {
    /** The host's warper, or null (the default) for the library's own GPU or CPU code. */
    @Volatile
    var warper: LumaWarper? = null

    /** What the installed warper last threw, or null. */
    @Volatile
    var lastFailure: Throwable? = null
        private set

    /**
     * Offer [jobs] to [warper] as one batch, then what it did not do to the library's GPU. A null
     * entry means that job was not done (neither could, or the output had the wrong size) and the
     * caller must run it itself. Never throws.
     */
    fun warp(jobs: List<LumaWarpJob>): List<ByteArray?> {
        if (jobs.isEmpty()) return emptyList()
        val host = warper
        var hosted: List<ByteArray?>? = null
        if (host != null) {
            try {
                hosted = host.warp(jobs)?.takeIf { it.size == jobs.size }
            } catch (t: Throwable) {
                lastFailure = t
            }
        }
        val out = MutableList(jobs.size) { i ->
            hosted?.get(i)?.takeIf { it.size == jobs[i].outputWidth * jobs[i].outputHeight }
        }
        val left = jobs.indices.filter { out[it] == null && worthGpu(jobs[it]) }
        if (left.isNotEmpty() && GpuCompute.usable() && verified()) {
            gpu(left.map { jobs[it] })?.forEachIndexed { n, pixels -> out[left[n]] = pixels }
        }
        return out
    }

    /**
     * [job] on the CPU, exactly as [LumaWarpBorder] and [LumaWarpJob] define it: what the GPU kernel
     * is checked against before it is used.
     */
    internal fun referenceWarp(job: LumaWarpJob): ByteArray {
        val h = job.sourceFromOutput
        val width = job.sourceWidth
        val height = job.sourceHeight
        val n = job.supersample
        val grey = job.border == LumaWarpBorder.GREY_OUTSIDE
        fun at(x: Int, y: Int): Double =
            if (x < 0 || y < 0 || x >= width || y >= height) 0.0
            else (job.source[y * job.sourceRowStride + x].toInt() and 0xff).toDouble()
        fun sample(a: Double, b: Double): Double {
            val outside = if (grey) 128.0 else 0.0
            val w = h[6] * a + h[7] * b + h[8]
            if (if (grey) !(w > 1e-12) else w == 0.0) return outside
            val x = (h[0] * a + h[1] * b + h[2]) / w
            val y = (h[3] * a + h[4] * b + h[5]) / w
            val inside = if (grey) x >= 0.0 && y >= 0.0 && x <= width - 1.0 && y <= height - 1.0
            else x > -1.0 && y > -1.0 && x < width && y < height
            if (!inside) return outside
            val x0 = floor(x).toInt()
            val y0 = floor(y).toInt()
            val fx = x - x0
            val fy = y - y0
            val top = at(x0, y0) * (1 - fx) + at(x0 + 1, y0) * fx
            val bottom = at(x0, y0 + 1) * (1 - fx) + at(x0 + 1, y0 + 1) * fx
            return top * (1 - fy) + bottom * fy
        }
        return ByteArray(job.outputWidth * job.outputHeight) { p ->
            val u = p % job.outputWidth
            val v = p / job.outputWidth
            var sum = 0.0
            for (j in 0 until n) for (i in 0 until n) sum += sample(u + (i + 0.5) / n - 0.5, v + (j + 0.5) / n - 0.5)
            floor(sum / (n * n) + 0.5).toInt().coerceIn(0, 255).toByte()
        }
    }

    // ---- The library's GPU kernel ----

    /** Below this many bilinear samples the round trip costs more than the CPU loop. */
    private const val MIN_GPU_SAMPLES = 100_000L

    @Volatile
    private var verdict: Boolean? = null

    private fun worthGpu(job: LumaWarpJob): Boolean {
        val samples = job.outputWidth.toLong() * job.outputHeight * job.supersample * job.supersample
        return samples >= MIN_GPU_SAMPLES && supported(job)
    }

    private fun supported(job: LumaWarpJob): Boolean =
        job.sourceWidth > 0 && job.sourceHeight > 0 && job.sourceRowStride >= job.sourceWidth &&
            job.source.size.toLong() >= (job.sourceHeight - 1L) * job.sourceRowStride + job.sourceWidth &&
            job.outputWidth > 0 && job.outputHeight > 0 && job.supersample in 1..8 &&
            job.sourceFromOutput.size == 9 && job.sourceFromOutput.all { it.isFinite() }

    /** Run the kernel once on a small job of each kind and compare it with [referenceWarp]. */
    private fun verified(): Boolean {
        verdict?.let { return it }
        synchronized(this) {
            verdict?.let { return it }
            val source = ByteArray(32 * 24) { ((it % 32) * 7 + (it / 32) * 5).toByte() }
            val h = doubleArrayOf(0.83, 0.07, -2.3, -0.05, 0.91, 1.7, 0.0007, 0.0004, 1.0)
            val jobs = listOf(
                LumaWarpJob(source, 32, 24, 32, h, 41, 29, LumaWarpBorder.ZERO_TAPS, 1),
                LumaWarpJob(source, 32, 24, 32, h, 41, 29, LumaWarpBorder.GREY_OUTSIDE, 3),
            )
            val done = gpu(jobs)
            val ok = done != null && jobs.indices.all { n ->
                val expected = referenceWarp(jobs[n])
                expected.indices.all { abs((expected[it].toInt() and 0xff) - (done[n][it].toInt() and 0xff)) <= 2 }
            }
            if (!Thread.currentThread().isInterrupted) verdict = ok
            return ok
        }
    }

    private fun gpu(jobs: List<LumaWarpJob>): List<ByteArray>? {
        // Copies, made here: the caller may reuse its arrays once this returns, even after a timeout.
        val sources = jobs.map { job ->
            val packed = ByteBuffer.allocateDirect((job.sourceWidth * job.sourceHeight + 3) / 4 * 4)
                .order(ByteOrder.nativeOrder())
            for (y in 0 until job.sourceHeight) packed.put(job.source, y * job.sourceRowStride, job.sourceWidth)
            packed.clear()
            packed
        }
        val shapes = jobs.map { intArrayOf(it.sourceWidth, it.sourceHeight, it.outputWidth, it.outputHeight, it.supersample) }
        val grey = BooleanArray(jobs.size) { jobs[it].border == LumaWarpBorder.GREY_OUTSIDE }
        // Column-major for GLSL.
        val matrices = jobs.map { job ->
            val h = job.sourceFromOutput
            floatArrayOf(
                h[0].toFloat(), h[3].toFloat(), h[6].toFloat(),
                h[1].toFloat(), h[4].toFloat(), h[7].toFloat(),
                h[2].toFloat(), h[5].toFloat(), h[8].toFloat(),
            )
        }
        return GpuCompute.run { gl ->
            val program = gl.program(SHADER)
            GLES20.glUseProgram(program)
            fun at(name: String) = GLES20.glGetUniformLocation(program, name)
            sources.indices.map { i ->
                val (sw, sh, dw, dh, n) = shapes[i]
                val words = (dw + 3) / 4 * dh
                gl.upload(SOURCE_SLOT, sources[i])
                gl.reserve(OUTPUT_SLOT, words * 4)
                gl.bind(0, SOURCE_SLOT)
                gl.bind(1, OUTPUT_SLOT)
                GLES20.glUniform2i(at("uSrc"), sw, sh)
                GLES20.glUniform2i(at("uDst"), dw, dh)
                GLES20.glUniformMatrix3fv(at("uH"), 1, false, matrices[i], 0)
                GLES20.glUniform1i(at("uGrey"), if (grey[i]) 1 else 0)
                GLES20.glUniform1i(at("uN"), n)
                gl.dispatch(words, 64)
                val raw = gl.download(OUTPUT_SLOT, words * 4)
                val pixels = ByteArray(dw * dh)
                val stride = (dw + 3) / 4 * 4
                for (y in 0 until dh) {
                    // Words are little-endian on every Android ABI, so bytes are in pixel order.
                    raw.position(y * stride)
                    raw.get(pixels, y * dw, dw)
                }
                pixels
            }
        }
    }

    /** Slots 0..9 of the shared context are the warp's, 10..19 matching's, 20..29 SuperPoint's. */
    private const val SOURCE_SLOT = 0
    private const val OUTPUT_SLOT = 1

    /** [referenceWarp] in GLSL; four output pixels per word, so no two invocations share one. */
    private const val SHADER = """#version 310 es
layout(local_size_x = 64) in;
precision highp float;
precision highp int;
layout(std430, binding = 0) readonly buffer Src { uint src[]; };
layout(std430, binding = 1) writeonly buffer Dst { uint dst[]; };
uniform ivec2 uSrc;
uniform ivec2 uDst;
uniform mat3 uH;
uniform int uGrey;
uniform int uN;

float at(ivec2 p) {
    if (p.x < 0 || p.y < 0 || p.x >= uSrc.x || p.y >= uSrc.y) return 0.0;
    uint i = uint(p.y) * uint(uSrc.x) + uint(p.x);
    return float((src[i >> 2u] >> ((i & 3u) * 8u)) & 255u);
}

float sampleAt(vec2 position) {
    vec3 p = uH * vec3(position, 1.0);
    vec2 s;
    if (uGrey == 1) {
        if (!(p.z > 1e-12)) return 128.0;
        s = p.xy / p.z;
        vec2 last = vec2(uSrc - 1);
        if (!(s.x >= -1e-3 && s.y >= -1e-3 && s.x <= last.x + 1e-3 && s.y <= last.y + 1e-3)) return 128.0;
        s = clamp(s, vec2(0.0), last);
    } else {
        if (p.z == 0.0) return 0.0;
        s = p.xy / p.z;
        if (!(s.x > -1.0 && s.y > -1.0 && s.x < float(uSrc.x) && s.y < float(uSrc.y))) return 0.0;
    }
    ivec2 i = ivec2(floor(s));
    vec2 f = s - vec2(i);
    return mix(mix(at(i), at(i + ivec2(1, 0)), f.x), mix(at(i + ivec2(0, 1)), at(i + ivec2(1, 1)), f.x), f.y);
}

void main() {
    uint word = gl_GlobalInvocationID.x;
    uint perRow = uint(uDst.x + 3) / 4u;
    if (word >= perRow * uint(uDst.y)) return;
    int y = int(word / perRow);
    int x0 = int(word % perRow) * 4;
    float n = float(uN);
    uint four = 0u;
    for (int b = 0; b < 4; ++b) {
        if (x0 + b >= uDst.x) break;
        float sum = 0.0;
        for (int j = 0; j < uN; ++j)
            for (int i = 0; i < uN; ++i)
                sum += sampleAt(vec2(float(x0 + b), float(y)) + (vec2(float(i), float(j)) + 0.5) / n - 0.5);
        four |= uint(clamp(floor(sum / (n * n) + 0.5), 0.0, 255.0)) << uint(b * 8);
    }
    dst[word] = four;
}
"""
}
