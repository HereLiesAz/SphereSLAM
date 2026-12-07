package com.hereliesaz.sphereslam

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

class AttitudeViewRankingTest {
    private val i3 = floatArrayOf(1f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 1f)
    private val squareOn = floatArrayOf(1f, 0f, 0f, 0f, -1f, 0f, 0f, 0f, -1f)
    private val quarterTurn = floatArrayOf(0f, -1f, 0f, 1f, 0f, 0f, 0f, 0f, 1f)

    @Test
    fun `no attitude change predicts the matched pose`() {
        val page = AttitudeViewRanking.earthFromPage(i3, squareOn)
        assertArrayEquals(squareOn, AttitudeViewRanking.predictedCameraFromPage(i3, page), 1e-6f)
    }

    @Test
    fun `angle is zero for equal rotations and a quarter turn for a quarter turn`() {
        assertEquals(0f, AttitudeViewRanking.angle(i3, i3), 1e-3f)
        assertEquals((PI / 2).toFloat(), AttitudeViewRanking.angle(i3, quarterTurn), 1e-4f)
    }

    @Test
    fun `nearest returns the closest views first, within the allowed set, up to the limit`() {
        val rotations = mapOf("a" to squareOn, "b" to quarterTurn, "c" to i3)
        assertEquals(listOf("b"), AttitudeViewRanking.nearest(quarterTurn, rotations, null, 1))
        assertEquals(listOf("b", "c"), AttitudeViewRanking.nearest(quarterTurn, rotations, null, 2))
        assertEquals(listOf("a"), AttitudeViewRanking.nearest(quarterTurn, rotations, setOf("a"), 5))
        assertTrue(AttitudeViewRanking.nearest(quarterTurn, rotations, emptySet(), 5).isEmpty())
    }

    @Test
    fun `only a finite 3 by 3 is valid`() {
        assertTrue(AttitudeViewRanking.valid(i3))
        assertFalse(AttitudeViewRanking.valid(null))
        assertFalse(AttitudeViewRanking.valid(FloatArray(4)))
        assertFalse(AttitudeViewRanking.valid(FloatArray(9) { Float.NaN }))
    }
}
