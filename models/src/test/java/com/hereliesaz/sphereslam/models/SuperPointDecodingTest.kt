package com.hereliesaz.sphereslam.models

import org.junit.After
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Test

class SuperPointDecodingTest {

    /** 2×2 cells with one strong pixel at (10, 9); the descriptor field is (3, 4) everywhere. */
    private fun job(): SuperPointDecodeJob {
        val scores = FloatArray(65 * 4)
        // Cell (column 1, row 1), channel dy * 8 + dx = 1 * 8 + 2.
        scores[10 * 4 + 3] = 20f
        // Every cell's dustbin, so the other pixels stay below the threshold.
        for (c in 0 until 4) scores[64 * 4 + c] = 10f
        val descriptors = FloatArray(2 * 4) { if (it < 4) 3f else 4f }
        val output = SuperPointOutput(scores, longArrayOf(1, 65, 2, 2), descriptors, longArrayOf(1, 2, 2, 2))
        return SuperPointDecodeJob(output, 0.5f, 10, 4, 4)
    }

    @After
    fun uninstall() {
        SuperPointDecoding.postprocessor = null
    }

    private fun decode() = SuperPointDecoding.decode(listOf(job())).single()!!

    @Test
    fun `the CPU decode finds the peak and normalises its descriptor`() {
        val k = decode()
        assertEquals(1, k.count)
        assertArrayEquals(floatArrayOf(10f, 9f), k.points, 0f)
        assertEquals(2, k.descriptorSize)
        assertArrayEquals(floatArrayOf(0.6f, 0.8f), k.descriptors, 1e-6f)
    }

    @Test
    fun `an installed post-processor's result is used`() {
        val own = SuperPointKeypoints(floatArrayOf(1f, 2f), floatArrayOf(1f), floatArrayOf(1f, 0f), 2)
        SuperPointDecoding.postprocessor = SuperPointPostprocessor { listOf(own) }
        assertSame(own, decode())
    }

    @Test
    fun `a declining, throwing or malformed post-processor leaves the CPU result`() {
        val outside = SuperPointKeypoints(floatArrayOf(99f, 2f), floatArrayOf(1f), floatArrayOf(1f, 0f), 2)
        val failing = listOf(
            SuperPointPostprocessor { null },
            SuperPointPostprocessor { listOf<SuperPointKeypoints?>(null) },
            SuperPointPostprocessor { listOf(outside) },
            SuperPointPostprocessor { emptyList() },
            SuperPointPostprocessor { error("gpu lost") },
        )
        for (processor in failing) {
            SuperPointDecoding.postprocessor = processor
            assertArrayEquals(floatArrayOf(10f, 9f), decode().points, 0f)
        }
        assertEquals("gpu lost", SuperPointDecoding.lastFailure?.message)
    }

    @Test
    fun `tensors of the wrong shape give null`() {
        val output = SuperPointOutput(FloatArray(4), longArrayOf(1, 1, 2, 2), FloatArray(4), longArrayOf(1, 1, 2, 2))
        assertNull(SuperPointDecoding.decode(listOf(SuperPointDecodeJob(output, 0.5f, 10, 4, 4))).single())
    }
}
