package com.hereliesaz.sphereslam.reloc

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
}
