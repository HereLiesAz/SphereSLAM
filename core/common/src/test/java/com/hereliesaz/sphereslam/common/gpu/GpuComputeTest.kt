@file:OptIn(com.hereliesaz.sphereslam.common.InternalSphereSlamApi::class)

package com.hereliesaz.sphereslam.common.gpu

import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class GpuComputeTest {
    @Test
    fun `on by default, and unavailable on a plain JVM`() {
        assertTrue(SphereSlamGpu.enabled)
        assertFalse(GpuCompute.usable())
        assertNull(GpuCompute.run<Int> { error("must not run") })
        assertNull(SphereSlamGpu.lastFailure)
    }
}
