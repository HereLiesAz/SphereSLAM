package com.hereliesaz.sphereslam.warp

import com.hereliesaz.sphereslam.sidecar.MetricPageRectification
import org.junit.After
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

class LumaWarpTest {
    private val source = ByteArray(16 * 12) { (it * 7).toByte() }
    private val corners = floatArrayOf(1f, 1f, 14f, 2f, 13f, 10f, 2f, 9f)

    private fun warp() = MetricPageRectification.warpQuadToRect(source, 16, 12, 16, corners, 8, 6)!!

    @After
    fun uninstall() {
        LumaWarp.warper = null
    }

    @Test
    fun `an installed warper's output is used and sees the job`() {
        var seen: LumaWarpJob? = null
        LumaWarp.warper = LumaWarper { jobs ->
            seen = jobs.single()
            listOf(ByteArray(48) { 9 })
        }
        assertArrayEquals(ByteArray(48) { 9 }, warp())
        val job = seen
        assertNotNull(job)
        assertEquals(LumaWarpBorder.ZERO_TAPS, job!!.border)
        assertEquals(8 to 6, job.outputWidth to job.outputHeight)
        assertEquals(1, job.supersample)
    }

    @Test
    fun `a warper that declines, throws or returns the wrong size leaves the CPU result`() {
        val cpu = warp()
        val failing = listOf(
            LumaWarper { null },
            LumaWarper { listOf<ByteArray?>(null) },
            LumaWarper { listOf(ByteArray(3)) },
            LumaWarper { emptyList() },
            LumaWarper { error("gpu lost") },
        )
        for (warper in failing) {
            LumaWarp.warper = warper
            assertArrayEquals(cpu, warp())
        }
        assertEquals("gpu lost", LumaWarp.lastFailure?.message)
    }

    @Test
    fun `without a warper every job is left to the caller`() {
        val job = LumaWarpJob(source, 16, 12, 16, DoubleArray(9), 4, 4, LumaWarpBorder.GREY_OUTSIDE, 1)
        assertNull(LumaWarp.warp(listOf(job)).single())
    }

    @Test
    fun `the reference the GPU is checked against agrees with the CPU warp`() {
        var seen: LumaWarpJob? = null
        LumaWarp.warper = LumaWarper { jobs ->
            seen = jobs.single()
            null
        }
        val cpu = warp()
        assertArrayEquals(cpu, LumaWarp.referenceWarp(seen!!))
    }

    @Test
    fun `the reference reads grey outside, and averages its samples`() {
        val flat = ByteArray(4 * 4) { 40 }
        val shift = doubleArrayOf(1.0, 0.0, 2.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        val grey = LumaWarpJob(flat, 4, 4, 4, shift, 4, 1, LumaWarpBorder.GREY_OUTSIDE, 1)
        assertArrayEquals(byteArrayOf(40, 40, 128.toByte(), 128.toByte()), LumaWarp.referenceWarp(grey))
        // Two samples per axis at -0.25 and 0.25 around pixel 0: half are left of the source.
        val identity = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0)
        val edge = LumaWarpJob(flat, 4, 4, 4, identity, 1, 1, LumaWarpBorder.GREY_OUTSIDE, 2)
        assertArrayEquals(byteArrayOf(84), LumaWarp.referenceWarp(edge))
    }
}
