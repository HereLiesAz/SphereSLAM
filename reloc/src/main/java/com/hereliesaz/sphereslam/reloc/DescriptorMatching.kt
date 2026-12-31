package com.hereliesaz.sphereslam.reloc

import android.opengl.GLES20
import android.opengl.GLES30
import com.hereliesaz.sphereslam.common.gpu.GpuCompute
import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.math.abs
import kotlin.math.sqrt
import org.opencv.core.CvType
import org.opencv.core.Mat

/** The distance a [DescriptorMatchJob] ranks by, as OpenCV's brute-force matchers define it. */
@ExperimentalSphereSlamRelocApi
enum class DescriptorDistance {
    /** Differing bits between `CV_8U` rows (`BRUTEFORCE_HAMMING`). */
    HAMMING,

    /** Euclidean distance between rows (`BRUTEFORCE`). */
    L2,

    /** Euclidean distance squared, no square root (`BRUTEFORCE_SL2`). */
    SQUARED_L2,
}

/**
 * One brute-force kNN: every row of [query] against every row of [train]. Both have the same type
 * and width. The library owns the Mats: read them during [BatchDescriptorMatcher.match] only (their
 * `nativeObjAddr` can be handed to native code), and neither change nor release them.
 */
@ExperimentalSphereSlamRelocApi
class DescriptorMatchJob(
    val query: Mat,
    val train: Mat,
    val distance: DescriptorDistance,
    val k: Int,
)

/**
 * The neighbours of one [DescriptorMatchJob], row-major `query.rows() × k`: the neighbours of query
 * row `q` are at `q * k until (q + 1) * k`, nearest first. The first `min(k, train.rows())` entries
 * of each row hold a train row index and its distance in the job's [DescriptorMatchJob.distance];
 * any entry past that has train index -1.
 */
@ExperimentalSphereSlamRelocApi
class DescriptorMatches(
    val trainIndex: IntArray,
    val distance: FloatArray,
)

/**
 * A host's own matcher (for example on its GPU), installed in [DescriptorMatching.matcher].
 *
 * Called synchronously on whichever library thread needs the matches, possibly from several threads
 * at once; hop to a GPU thread inside [match] and block until the results are back.
 */
@ExperimentalSphereSlamRelocApi
fun interface BatchDescriptorMatcher {
    /**
     * Run [jobs] in one go. Return one entry per job, in order, or null for a job the library should
     * run on the CPU. A null return declines them all, and anything thrown does the same.
     */
    fun match(jobs: List<DescriptorMatchJob>): List<DescriptorMatches?>?
}

/**
 * Where the library's brute-force matching ([Relocalizer], [TileMatcher], [WallFeatureMap] and the
 * photosphere tiles) is accelerated: by [matcher] when the host installs one, else (for jobs large
 * enough to be worth it) by the library's own GPU kernel, else on OpenCV's CPU matcher.
 * artoolkitX's KPM matcher is not part of this.
 */
@ExperimentalSphereSlamRelocApi
object DescriptorMatching {
    /** The host's matcher, or null (the default) for the library's own GPU or OpenCV on the CPU. */
    @Volatile
    var matcher: BatchDescriptorMatcher? = null

    /** What the installed matcher last threw, or null. */
    @Volatile
    var lastFailure: Throwable? = null
        private set

    /**
     * Offer [jobs] to [matcher] as one batch, then what it did not do to the library's GPU. A null
     * entry means that job was not done (neither could, or the result was malformed) and the caller
     * must run it itself. Never throws.
     */
    fun match(jobs: List<DescriptorMatchJob>): List<DescriptorMatches?> {
        val none = List<DescriptorMatches?>(jobs.size) { null }
        if (jobs.isEmpty()) return none
        val host = matcher
        var out = none
        if (host != null) {
            out = try {
                collect(
                    IntArray(jobs.size) { jobs[it].query.rows() },
                    IntArray(jobs.size) { jobs[it].train.rows() },
                    IntArray(jobs.size) { jobs[it].k },
                ) { host.match(jobs) }
            } catch (t: Throwable) {
                lastFailure = t
                none
            }
        }
        if (!GpuCompute.usable()) return out
        return try {
            val merged = out.toMutableList()
            val left = ArrayList<Int>()
            val packed = ArrayList<PackedMatch>()
            for (i in jobs.indices) {
                if (merged[i] != null) continue
                pack(jobs[i])?.let {
                    left += i
                    packed += it
                }
            }
            if (packed.isNotEmpty() && verified()) {
                gpu(packed)?.forEachIndexed { n, m ->
                    val p = packed[n]
                    if (usable(m, p.queries, p.trains, p.k)) merged[left[n]] = m
                }
            }
            merged
        } catch (t: Throwable) {
            // A released or odd Mat: the CPU path reports it as it always did.
            out
        }
    }

    /** Run [call] and keep the results that fit the jobs' shapes. Pure apart from [lastFailure]. */
    internal fun collect(
        queryRows: IntArray,
        trainRows: IntArray,
        k: IntArray,
        call: () -> List<DescriptorMatches?>?,
    ): List<DescriptorMatches?> {
        val none = List<DescriptorMatches?>(queryRows.size) { null }
        return try {
            val out = call()
            if (out == null || out.size != queryRows.size) {
                none
            } else {
                List(queryRows.size) { i -> out[i]?.takeIf { usable(it, queryRows[i], trainRows[i], k[i]) } }
            }
        } catch (t: Throwable) {
            lastFailure = t
            none
        }
    }

    private fun usable(matches: DescriptorMatches, queryRows: Int, trainRows: Int, k: Int): Boolean {
        val size = queryRows.toLong() * k
        if (matches.trainIndex.size.toLong() != size || matches.distance.size.toLong() != size) return false
        val found = minOf(k, trainRows)
        for (q in 0 until queryRows) {
            var previous = 0f
            for (i in 0 until k) {
                val at = q * k + i
                val t = matches.trainIndex[at]
                if (i >= found) {
                    if (t != -1) return false
                    continue
                }
                val d = matches.distance[at]
                if (t < 0 || t >= trainRows || !d.isFinite() || d < previous) return false
                previous = d
            }
        }
        return true
    }

    /**
     * [job's kNN][DescriptorMatches] on the CPU over packed rows of [words] 32-bit words each (the
     * bits of floats, or bytes for [DescriptorDistance.HAMMING], zero padded): what the GPU kernel is
     * checked against before it is used.
     */
    internal fun referenceMatch(
        query: IntArray,
        train: IntArray,
        words: Int,
        k: Int,
        distance: DescriptorDistance,
    ): DescriptorMatches {
        val queries = query.size / words
        val trains = train.size / words
        val index = IntArray(queries * k) { -1 }
        val best = FloatArray(queries * k)
        for (q in 0 until queries) {
            val all = FloatArray(trains) { t ->
                if (distance == DescriptorDistance.HAMMING) {
                    var bits = 0
                    for (w in 0 until words) bits += Integer.bitCount(query[q * words + w] xor train[t * words + w])
                    bits.toFloat()
                } else {
                    var sum = 0f
                    for (w in 0 until words) {
                        val d = Float.fromBits(query[q * words + w]) - Float.fromBits(train[t * words + w])
                        sum += d * d
                    }
                    if (distance == DescriptorDistance.L2) sqrt(sum) else sum
                }
            }
            // Stable: equal distances keep the lower train index first.
            (0 until trains).sortedBy { all[it] }.take(k).forEachIndexed { i, t ->
                index[q * k + i] = t
                best[q * k + i] = all[t]
            }
        }
        return DescriptorMatches(index, best)
    }

    // ---- The library's GPU kernel ----

    /** Below this many query/train pairs the round trip costs more than OpenCV. */
    private const val MIN_GPU_PAIRS = 50_000L

    /** Most neighbours and widest row the kernel takes. */
    private const val MAX_K = 8
    private const val MAX_WORDS = 1024

    /** Word comparisons per dispatch, so that no dispatch runs long enough to be killed. */
    private const val DISPATCH_BUDGET = 1L shl 24

    private const val QUERY_SLOT = 10
    private const val TRAIN_SLOT = 11
    private const val OUTPUT_SLOT = 12

    @Volatile
    private var verdict: Boolean? = null

    /** [job] copied out of its Mats, or null when it is not worth, or not fit, for the GPU. */
    private fun pack(job: DescriptorMatchJob): PackedMatch? {
        val queries = job.query.rows()
        val trains = job.train.rows()
        val cols = job.query.cols()
        if (queries <= 0 || trains <= 0 || cols <= 0 || job.k !in 1..MAX_K) return null
        if (queries.toLong() * trains < MIN_GPU_PAIRS) return null
        val type = job.query.type()
        if (job.train.cols() != cols || job.train.type() != type) return null
        val binary = job.distance == DescriptorDistance.HAMMING
        if (type != (if (binary) CvType.CV_8UC1 else CvType.CV_32FC1)) return null
        val words = if (binary) (cols + 3) / 4 else cols
        if (words > MAX_WORDS) return null
        fun copy(mat: Mat, rows: Int): IntArray {
            val out = IntArray(rows * words)
            if (binary) {
                val bytes = ByteArray(rows * cols)
                mat.get(0, 0, bytes)
                for (r in 0 until rows) {
                    for (c in 0 until cols) {
                        val at = r * words + c / 4
                        out[at] = out[at] or ((bytes[r * cols + c].toInt() and 0xff) shl (c % 4 * 8))
                    }
                }
            } else {
                val floats = FloatArray(rows * cols)
                mat.get(0, 0, floats)
                for (i in floats.indices) out[i] = floats[i].toRawBits()
            }
            return out
        }
        return PackedMatch(copy(job.query, queries), copy(job.train, trains), words, job.k, job.distance)
    }

    /** Run the kernel on small binary and float jobs and compare it with [referenceMatch]. */
    private fun verified(): Boolean {
        verdict?.let { return it }
        synchronized(this) {
            verdict?.let { return it }
            val random = java.util.Random(7)
            fun bits(n: Int) = IntArray(n) { random.nextInt() }
            fun floats(n: Int) = IntArray(n) { random.nextFloat().toRawBits() }
            val jobs = listOf(
                PackedMatch(bits(70 * 8), bits(90 * 8), 8, 2, DescriptorDistance.HAMMING),
                PackedMatch(floats(70 * 16), floats(90 * 16), 16, 2, DescriptorDistance.L2),
                PackedMatch(floats(3 * 16), floats(1 * 16), 16, 2, DescriptorDistance.SQUARED_L2),
            )
            val done = gpu(jobs)
            val ok = done != null && jobs.indices.all { n ->
                val j = jobs[n]
                val expected = referenceMatch(j.query, j.train, j.words, j.k, j.distance)
                expected.trainIndex.contentEquals(done[n].trainIndex) && expected.distance.indices.all {
                    abs(expected.distance[it] - done[n].distance[it]) <= 1e-4f * maxOf(1f, expected.distance[it])
                }
            }
            if (!Thread.currentThread().isInterrupted) verdict = ok
            return ok
        }
    }

    private fun gpu(jobs: List<PackedMatch>): List<DescriptorMatches>? = GpuCompute.run { gl ->
        val program = gl.program(SHADER)
        GLES20.glUseProgram(program)
        fun at(name: String) = GLES20.glGetUniformLocation(program, name)
        fun buffer(values: IntArray): ByteBuffer {
            val out = ByteBuffer.allocateDirect(values.size * 4).order(ByteOrder.nativeOrder())
            out.asIntBuffer().put(values)
            return out
        }
        jobs.map { job ->
            val queries = job.queries
            val k = job.k
            gl.upload(QUERY_SLOT, buffer(job.query))
            gl.upload(TRAIN_SLOT, buffer(job.train))
            gl.reserve(OUTPUT_SLOT, queries * k * 8)
            gl.bind(0, QUERY_SLOT)
            gl.bind(1, TRAIN_SLOT)
            gl.bind(2, OUTPUT_SLOT)
            GLES30.glUniform1ui(at("uQueries"), queries)
            GLES30.glUniform1ui(at("uTrain"), job.trains)
            GLES30.glUniform1ui(at("uWords"), job.words)
            GLES20.glUniform1i(at("uK"), k)
            GLES20.glUniform1i(at("uFloat"), if (job.distance == DescriptorDistance.HAMMING) 0 else 1)
            GLES20.glUniform1i(at("uRoot"), if (job.distance == DescriptorDistance.L2) 1 else 0)
            val chunk = (DISPATCH_BUDGET / (job.trains.toLong() * job.words)).coerceIn(64L, 65_536L).toInt()
            var first = 0
            while (first < queries) {
                val count = minOf(chunk, queries - first)
                GLES30.glUniform1ui(at("uFirst"), first)
                gl.dispatch(count, 64)
                GLES20.glFlush()
                first += count
            }
            val raw = gl.download(OUTPUT_SLOT, queries * k * 8)
            val index = IntArray(queries * k)
            val distance = FloatArray(queries * k)
            for (i in index.indices) {
                distance[i] = raw.getFloat(i * 8)
                index[i] = raw.getInt(i * 8 + 4)
                if (index[i] < 0) distance[i] = 0f
            }
            DescriptorMatches(index, distance)
        }
    }

    /** [referenceMatch] in GLSL: the nearest k of each query, ties to the lower train row. */
    private const val SHADER = """#version 310 es
layout(local_size_x = 64) in;
precision highp float;
precision highp int;
layout(std430, binding = 0) readonly buffer Query { uint query[]; };
layout(std430, binding = 1) readonly buffer Train { uint train[]; };
layout(std430, binding = 2) writeonly buffer Out { uint res[]; };
uniform uint uFirst;
uniform uint uQueries;
uniform uint uTrain;
uniform uint uWords;
uniform int uK;
uniform int uFloat;
uniform int uRoot;

void main() {
    uint q = uFirst + gl_GlobalInvocationID.x;
    if (q >= uQueries) return;
    float bestDist[8];
    uint bestIdx[8];
    for (int k = 0; k < 8; ++k) { bestDist[k] = 3.0e38; bestIdx[k] = 0xffffffffu; }
    uint qa = q * uWords;
    for (uint t = 0u; t < uTrain; ++t) {
        uint ta = t * uWords;
        float dist;
        if (uFloat == 1) {
            float sum = 0.0;
            for (uint w = 0u; w < uWords; ++w) {
                float d = uintBitsToFloat(query[qa + w]) - uintBitsToFloat(train[ta + w]);
                sum += d * d;
            }
            dist = sum;
        } else {
            int bits = 0;
            for (uint w = 0u; w < uWords; ++w) bits += bitCount(query[qa + w] ^ train[ta + w]);
            dist = float(bits);
        }
        if (dist < bestDist[uK - 1]) {
            int k = uK - 2;
            while (k >= 0) {
                if (!(bestDist[k] > dist)) break;
                bestDist[k + 1] = bestDist[k];
                bestIdx[k + 1] = bestIdx[k];
                --k;
            }
            bestDist[k + 1] = dist;
            bestIdx[k + 1] = t;
        }
    }
    for (int k = 0; k < uK; ++k) {
        uint at = (q * uint(uK) + uint(k)) * 2u;
        res[at] = floatBitsToUint(uRoot == 1 ? sqrt(bestDist[k]) : bestDist[k]);
        res[at + 1u] = bestIdx[k];
    }
}
"""
}

/** One job's rows, copied out of its Mats into 32-bit words. */
@ExperimentalSphereSlamRelocApi
private class PackedMatch(
    val query: IntArray,
    val train: IntArray,
    val words: Int,
    val k: Int,
    val distance: DescriptorDistance,
) {
    val queries: Int get() = query.size / words
    val trains: Int get() = train.size / words
}
