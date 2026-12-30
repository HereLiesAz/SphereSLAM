package com.hereliesaz.sphereslam.models

import kotlin.math.exp
import kotlin.math.sqrt

/**
 * One SuperPoint decode: the raw [output] (`[1, 65, Hc, Wc]` detector logits and `[1, D, Hc, Wc]`
 * descriptor field) to keypoints.
 *
 * - Score of pixel `(c * 8 + dx, r * 8 + dy)`: softmax over the 65 logits of cell `(c, r)`, channel
 *   `dy * 8 + dx`.
 * - A keypoint is a pixel at least [border] from every edge of the `8 Wc × 8 Hc` score map, scoring
 *   at least [scoreThreshold], with no strictly higher score within [nmsRadius] on either axis.
 * - Keypoints are ordered by score, highest first (ties: row-major), and cut to [maxKeypoints].
 * - Each descriptor is the field sampled bilinearly at `(x / 8, y / 8)`, clamped to the field, then
 *   L2-normalised (`sqrt(1e-8 + Σv²)`).
 */
@ExperimentalSphereSlamModelsApi
class SuperPointDecodeJob(
    val output: SuperPointOutput,
    val scoreThreshold: Float,
    val maxKeypoints: Int,
    val nmsRadius: Int,
    val border: Int,
)

/**
 * Decoded keypoints.
 *
 * @property points `x0, y0, x1, y1, …`.
 * @property scores one per keypoint.
 * @property descriptors row-major, [descriptorSize] values per keypoint.
 */
@ExperimentalSphereSlamModelsApi
class SuperPointKeypoints(
    val points: FloatArray,
    val scores: FloatArray,
    val descriptors: FloatArray,
    val descriptorSize: Int,
) {
    /** Number of keypoints. */
    val count: Int get() = scores.size
}

/**
 * A host's own SuperPoint post-processing (for example on its GPU), installed in
 * [SuperPointDecoding.postprocessor].
 *
 * Called synchronously on the thread that asked for the decode, possibly from several threads at
 * once; hop to a GPU thread inside [decode] and block until the results are back.
 */
@ExperimentalSphereSlamModelsApi
fun interface SuperPointPostprocessor {
    /**
     * Run [jobs] in one go. Return one entry per job, in order, with points in the score map's pixels,
     * or null for a job the library should decode on the CPU. A null return declines them all, and
     * anything thrown does the same.
     */
    fun decode(jobs: List<SuperPointDecodeJob>): List<SuperPointKeypoints?>?
}

/** Turns raw SuperPoint tensors into keypoints, on the CPU unless the host installs [postprocessor]. */
@ExperimentalSphereSlamModelsApi
object SuperPointDecoding {
    const val DEFAULT_SCORE_THRESHOLD = 0.015f
    const val DEFAULT_MAX_KEYPOINTS = 500
    const val DEFAULT_NMS_RADIUS = 4
    const val DEFAULT_BORDER = 4

    /** The host's post-processing, or null (the default) for the built-in CPU code. */
    @Volatile
    var postprocessor: SuperPointPostprocessor? = null

    /** What the installed post-processor last threw, or null. */
    @Volatile
    var lastFailure: Throwable? = null
        private set

    /**
     * Decode [jobs], offering them to [postprocessor] as one batch first; whatever it does not return
     * well formed is decoded on the CPU. Points are in the score map's pixels. A null entry means the
     * job's tensors do not have SuperPoint's shapes.
     */
    fun decode(jobs: List<SuperPointDecodeJob>): List<SuperPointKeypoints?> {
        if (jobs.isEmpty()) return emptyList()
        val host = postprocessor
        var accelerated: List<SuperPointKeypoints?>? = null
        if (host != null) {
            try {
                accelerated = host.decode(jobs)?.takeIf { it.size == jobs.size }
            } catch (t: Throwable) {
                lastFailure = t
            }
        }
        return List(jobs.size) { i ->
            accelerated?.get(i)?.takeIf { usable(it, jobs[i]) } ?: cpu(jobs[i])
        }
    }

    private fun shapesFit(o: SuperPointOutput): Boolean {
        val s = o.scoresShape
        val d = o.descriptorsShape
        if (s.size != 4 || d.size != 4) return false
        if (s[0] != 1L || s[1] != 65L || s[2] <= 0L || s[3] <= 0L) return false
        if (d[0] != 1L || d[1] <= 0L || d[2] <= 0L || d[3] <= 0L) return false
        return o.scores.size.toLong() == 65L * s[2] * s[3] && o.descriptors.size.toLong() == d[1] * d[2] * d[3]
    }

    private fun usable(k: SuperPointKeypoints, job: SuperPointDecodeJob): Boolean {
        if (!shapesFit(job.output)) return false
        val n = k.count
        val size = job.output.descriptorsShape[1].toInt()
        if (n > maxOf(0, job.maxKeypoints) || k.points.size != 2 * n) return false
        if (k.descriptorSize != size || k.descriptors.size.toLong() != n.toLong() * size) return false
        val width = job.output.scoresShape[3].toInt() * 8
        val height = job.output.scoresShape[2].toInt() * 8
        for (i in 0 until n) {
            val x = k.points[2 * i]
            val y = k.points[2 * i + 1]
            if (!(x >= 0f && x < width && y >= 0f && y < height) || !k.scores[i].isFinite()) return false
        }
        return k.descriptors.all { it.isFinite() }
    }

    private fun cpu(job: SuperPointDecodeJob): SuperPointKeypoints? {
        val o = job.output
        if (!shapesFit(o)) return null
        val cellRows = o.scoresShape[2].toInt()
        val cellCols = o.scoresShape[3].toInt()
        val width = cellCols * 8
        val height = cellRows * 8
        val scores = FloatArray(width * height)
        val cell = FloatArray(65)
        val cells = cellRows * cellCols
        for (r in 0 until cellRows) {
            for (c in 0 until cellCols) {
                var highest = -Float.MAX_VALUE
                for (k in 0 until 65) {
                    cell[k] = o.scores[k * cells + r * cellCols + c]
                    highest = maxOf(highest, cell[k])
                }
                var sum = 0f
                for (k in 0 until 65) {
                    cell[k] = exp(cell[k] - highest)
                    sum += cell[k]
                }
                for (k in 0 until 64) scores[(r * 8 + k / 8) * width + c * 8 + k % 8] = cell[k] / sum
            }
        }
        val radius = maxOf(0, job.nmsRadius)
        val border = maxOf(0, job.border)
        val found = ArrayList<Int>()
        for (y in border until height - border) {
            for (x in border until width - border) {
                val v = scores[y * width + x]
                if (!(v >= job.scoreThreshold)) continue
                var isMax = true
                var ny = maxOf(0, y - radius)
                while (isMax && ny <= minOf(height - 1, y + radius)) {
                    var nx = maxOf(0, x - radius)
                    while (nx <= minOf(width - 1, x + radius)) {
                        if (scores[ny * width + nx] > v) {
                            isMax = false
                            break
                        }
                        nx++
                    }
                    ny++
                }
                if (isMax) found += y * width + x
            }
        }
        // Stable: equal scores stay in row-major order.
        val kept = found.sortedByDescending { scores[it] }.take(maxOf(0, job.maxKeypoints))

        val size = o.descriptorsShape[1].toInt()
        val rows = o.descriptorsShape[2].toInt()
        val cols = o.descriptorsShape[3].toInt()
        val field = o.descriptors
        val points = FloatArray(kept.size * 2)
        val keptScores = FloatArray(kept.size)
        val descriptors = FloatArray(kept.size * size)
        kept.forEachIndexed { i, at ->
            val x = at % width
            val y = at / width
            points[2 * i] = x.toFloat()
            points[2 * i + 1] = y.toFloat()
            keptScores[i] = scores[at]
            val u = (x / 8f).coerceIn(0f, (cols - 1).toFloat())
            val v = (y / 8f).coerceIn(0f, (rows - 1).toFloat())
            val u0 = u.toInt()
            val v0 = v.toInt()
            val u1 = minOf(cols - 1, u0 + 1)
            val v1 = minOf(rows - 1, v0 + 1)
            val fu = u - u0
            val fv = v - v0
            var length = 1e-8f
            for (d in 0 until size) {
                val base = d * rows * cols
                val value = field[base + v0 * cols + u0] * (1 - fu) * (1 - fv) +
                    field[base + v0 * cols + u1] * fu * (1 - fv) +
                    field[base + v1 * cols + u0] * (1 - fu) * fv +
                    field[base + v1 * cols + u1] * fu * fv
                descriptors[i * size + d] = value
                length += value * value
            }
            length = sqrt(length)
            for (d in 0 until size) descriptors[i * size + d] /= length
        }
        return SuperPointKeypoints(points, keptScores, descriptors, size)
    }
}
