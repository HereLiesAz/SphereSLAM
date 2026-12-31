package com.hereliesaz.sphereslam.common.gpu

import com.hereliesaz.sphereslam.common.InternalSphereSlamApi
import java.nio.ByteBuffer

/**
 * What a kernel may do inside [GpuCompute.run]. The library's compute context is current on the
 * calling thread, so uniforms are set with `android.opengl` directly. Buffers are numbered slots,
 * reused between runs.
 */
@InternalSphereSlamApi
interface GpuScope {
    /** The compute program built from [source], compiled once. Throws when it does not compile. */
    fun program(source: String): Int

    /** Fill buffer [slot] with [data]'s remaining bytes. Throws when they exceed the device's limit. */
    fun upload(slot: Int, data: ByteBuffer)

    /** Give buffer [slot] [bytes] bytes of undefined content. Throws as [upload] does. */
    fun reserve(slot: Int, bytes: Int)

    /** Bind buffer [slot] to shader storage binding [binding]. */
    fun bind(binding: Int, slot: Int)

    /** Run the program in use over [invocations] in groups of [localSize], then a storage barrier. */
    fun dispatch(invocations: Int, localSize: Int)

    /** Wait for the GPU and copy the first [bytes] of buffer [slot] out, in native byte order. */
    fun download(slot: Int, bytes: Int): ByteBuffer
}
