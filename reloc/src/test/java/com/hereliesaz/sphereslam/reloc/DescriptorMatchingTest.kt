package com.hereliesaz.sphereslam.reloc

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Test

/** The validation and fallback of [DescriptorMatching]; Mats need OpenCV, so shapes are given directly. */
class DescriptorMatchingTest {

    private fun collect(matches: DescriptorMatches?, trainRows: Int = 5) =
        DescriptorMatching.collect(intArrayOf(2), intArrayOf(trainRows), intArrayOf(2)) { listOf(matches) }.single()

    @Test
    fun `a well formed result is kept`() {
        val good = DescriptorMatches(intArrayOf(0, 1, 4, 2), floatArrayOf(1f, 2f, 3f, 3f))
        assertSame(good, collect(good))
        val short = DescriptorMatches(intArrayOf(0, -1, 0, -1), floatArrayOf(1f, 0f, 2f, 0f))
        assertSame(short, collect(short, trainRows = 1))
    }

    @Test
    fun `a malformed result is left to the CPU`() {
        val d = floatArrayOf(1f, 2f, 3f, 4f)
        assertNull(collect(DescriptorMatches(intArrayOf(0, 1, 2), d)))
        assertNull(collect(DescriptorMatches(intArrayOf(0, 1, 2, 5), d)))
        assertNull(collect(DescriptorMatches(intArrayOf(0, -1, 2, 3), d)))
        assertNull(collect(DescriptorMatches(intArrayOf(0, 1, 2, 3), floatArrayOf(2f, 1f, 3f, 4f))))
        assertNull(collect(DescriptorMatches(intArrayOf(0, 1, 2, 3), floatArrayOf(1f, Float.NaN, 3f, 4f))))
        assertNull(collect(null))
    }

    @Test
    fun `declining, a wrong count or a throw leaves every job to the CPU`() {
        val shapes = intArrayOf(1, 1)
        fun offer(call: () -> List<DescriptorMatches?>?) = DescriptorMatching.collect(shapes, shapes, shapes, call)
        assertEquals(listOf(null, null), offer { null })
        assertEquals(listOf(null, null), offer { emptyList() })
        assertEquals(listOf(null, null), offer { error("gpu lost") })
        assertEquals("gpu lost", DescriptorMatching.lastFailure?.message)
    }

    @Test
    fun `the reference Hamming match ranks by differing bits, ties to the lower row`() {
        val m = DescriptorMatching.referenceMatch(intArrayOf(0), intArrayOf(7, 1, 2), 1, 2, DescriptorDistance.HAMMING)
        assertArrayEquals(intArrayOf(1, 2), m.trainIndex)
        assertArrayEquals(floatArrayOf(1f, 1f), m.distance, 0f)
    }

    @Test
    fun `the reference float match gives L2 or its square, and -1 past the last row`() {
        fun bits(vararg values: Float) = IntArray(values.size) { values[it].toRawBits() }
        fun match(d: DescriptorDistance) = DescriptorMatching.referenceMatch(bits(0f, 0f), bits(3f, 4f), 2, 2, d)
        assertArrayEquals(intArrayOf(0, -1), match(DescriptorDistance.L2).trainIndex)
        assertArrayEquals(floatArrayOf(5f, 0f), match(DescriptorDistance.L2).distance, 0f)
        assertArrayEquals(floatArrayOf(25f, 0f), match(DescriptorDistance.SQUARED_L2).distance, 0f)
    }
}
