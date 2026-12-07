package com.hereliesaz.sphereslam

import kotlin.math.acos

/**
 * Ranks a host's [AnticipatedView]s against the camera attitude the phone's sensors report, so a
 * lost target is searched where the compass says the camera is pointed rather than everywhere.
 *
 * Attitude is absolute: it survives a screen-off gap and a tracking loss, where a pose does not.
 * While the target was tracked, each match pairs the camera's earth attitude with its pose from
 * the page, which fixes the page's attitude in the earth frame ([earthFromPage]). Later, any
 * attitude predicts the page-from-camera rotation, and views are searched nearest-first.
 *
 * All rotations are row-major 3×3. Camera frame: x right, y down, z forward (OpenCV); page frame:
 * x right, y up, z out of the wall (KPM's).
 */
internal object AttitudeViewRanking {

    /** earth←page from earth←camera and camera←page: `earthFromCamera · cameraFromPage`. */
    fun earthFromPage(earthFromCamera: FloatArray, cameraFromPage: FloatArray): FloatArray =
        mul(earthFromCamera, cameraFromPage)

    /** The camera←page rotation an attitude implies, given the page's attitude: `earthFromCameraᵀ · earthFromPage`. */
    fun predictedCameraFromPage(earthFromCamera: FloatArray, earthFromPage: FloatArray): FloatArray =
        mul(transpose(earthFromCamera), earthFromPage)

    /** Angle of the rotation taking [a] to [b], radians in [0, π]. */
    fun angle(a: FloatArray, b: FloatArray): Float {
        // trace(aᵀ·b) = Σ a_ij · b_ij
        var trace = 0f
        for (i in 0 until 9) trace += a[i] * b[i]
        return acos(((trace - 1f) / 2f).coerceIn(-1f, 1f))
    }

    /**
     * The ids of the [limit] views whose rotation is nearest [predicted], nearest first, among
     * [rotations] (id → camera←page) and, when non-null, [allowed].
     */
    fun nearest(
        predicted: FloatArray,
        rotations: Map<String, FloatArray>,
        allowed: Set<String>?,
        limit: Int,
    ): List<String> = rotations.entries
        .filter { allowed == null || it.key in allowed }
        .map { it.key to angle(predicted, it.value) }
        .sortedBy { it.second }
        .take(limit)
        .map { it.first }

    /** Whether [m] is a finite 3×3 (length 9). */
    fun valid(m: FloatArray?): Boolean = m != null && m.size == 9 && m.all { it.isFinite() }

    private fun transpose(m: FloatArray) = floatArrayOf(m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8])

    private fun mul(a: FloatArray, b: FloatArray): FloatArray {
        val o = FloatArray(9)
        for (r in 0 until 3) for (c in 0 until 3) {
            var s = 0f
            for (k in 0 until 3) s += a[r * 3 + k] * b[k * 3 + c]
            o[r * 3 + c] = s
        }
        return o
    }
}
