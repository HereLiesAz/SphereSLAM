package com.hereliesaz.sphereslam.reloc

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
 * photosphere tiles) is handed to the host. With nothing installed it runs on OpenCV's CPU matcher.
 * artoolkitX's KPM matcher is not part of this.
 */
@ExperimentalSphereSlamRelocApi
object DescriptorMatching {
    /** The host's matcher, or null (the default) for OpenCV on the CPU. */
    @Volatile
    var matcher: BatchDescriptorMatcher? = null

    /** What the installed matcher last threw, or null. */
    @Volatile
    var lastFailure: Throwable? = null
        private set

    /**
     * Offer [jobs] to [matcher] as one batch. A null entry means that job was not done (no matcher,
     * it declined, it threw, or the result was malformed) and the caller must run it itself.
     * Never throws.
     */
    fun match(jobs: List<DescriptorMatchJob>): List<DescriptorMatches?> {
        val none = List<DescriptorMatches?>(jobs.size) { null }
        val host = matcher ?: return none
        if (jobs.isEmpty()) return none
        return try {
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
}
