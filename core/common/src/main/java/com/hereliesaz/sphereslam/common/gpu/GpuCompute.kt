package com.hereliesaz.sphereslam.common.gpu

import android.opengl.EGL14
import android.opengl.EGLConfig
import android.opengl.EGLContext
import android.opengl.EGLDisplay
import android.opengl.EGLExt
import android.opengl.EGLSurface
import android.opengl.GLES20
import android.opengl.GLES30
import android.opengl.GLES31
import com.hereliesaz.sphereslam.common.InternalSphereSlamApi
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.concurrent.Callable
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit
import java.util.concurrent.TimeoutException

/**
 * The one GPU thread and OpenGL ES 3.1 context behind the library's kernels. The context is made on
 * first use, on that thread only; the default display is initialised but never terminated.
 *
 * A missing GLES 3.1, a GL error or a timeout turns the GPU off for the life of the process. A
 * kernel that throws for any other reason (a shader that does not compile, a buffer over the
 * device's limit) only fails its own run.
 */
@InternalSphereSlamApi
object GpuCompute {
    private const val TIMEOUT_SECONDS = 10L

    /** What last kept the GPU from doing a run, or null. */
    @Volatile
    var lastFailure: Throwable? = null
        private set

    @Volatile
    private var dead = false

    /** Only ART has a real `android.opengl`; a plain JVM's is stubbed. */
    private val onAndroid = System.getProperty("java.vm.name").orEmpty().contains("Dalvik", ignoreCase = true)

    private val executor: ExecutorService by lazy {
        Executors.newSingleThreadExecutor { task -> Thread(task, "sphereslam-gpu").apply { isDaemon = true } }
    }

    /** Touched on the GPU thread only. */
    private var session: GlSession? = null

    /** Whether a [run] is worth preparing for. A true answer is no promise that it will succeed. */
    fun usable(): Boolean = onAndroid && !dead && SphereSlamGpu.enabled

    /**
     * Run [block] on the GPU thread and wait for it. Null when it could not be done; never throws.
     * [block] must only read data the caller will not free while it may still be running: after a
     * timeout the caller returns first.
     */
    fun <T : Any> run(block: (GpuScope) -> T): T? {
        if (!usable()) return null
        return try {
            executor.submit(Callable<T?> { onGpuThread(block) }).get(TIMEOUT_SECONDS, TimeUnit.SECONDS)
        } catch (e: InterruptedException) {
            Thread.currentThread().interrupt()
            null
        } catch (e: TimeoutException) {
            dead = true
            lastFailure = e
            null
        } catch (t: Throwable) {
            lastFailure = t
            null
        }
    }

    private fun <T : Any> onGpuThread(block: (GpuScope) -> T): T? {
        if (dead || !SphereSlamGpu.enabled) return null
        val gl = session ?: try {
            GlSession().also { session = it }
        } catch (t: Throwable) {
            dead = true
            lastFailure = t
            return null
        }
        var result: T? = try {
            block(gl)
        } catch (t: Throwable) {
            lastFailure = t
            null
        }
        if (gl.broken()) {
            dead = true
            session = null
            gl.destroy()
            result = null
        }
        return result
    }
}

/** An EGL context of its own, current on the thread that made it. */
@OptIn(InternalSphereSlamApi::class)
private class GlSession : GpuScope {
    private var display: EGLDisplay? = null
    private var context: EGLContext? = null
    private var surface: EGLSurface? = null
    private val programs = HashMap<String, Int>()
    private val buffers = HashMap<Int, Int>()
    private var maxBufferBytes = 0
    private var maxGroups = 0
    private var stuck = false

    init {
        try {
            create()
        } catch (t: Throwable) {
            destroy()
            throw t
        }
    }

    private fun create() {
        val d = EGL14.eglGetDisplay(EGL14.EGL_DEFAULT_DISPLAY)
        check(d != null && d != EGL14.EGL_NO_DISPLAY) { "no EGL display" }
        val version = IntArray(2)
        check(EGL14.eglInitialize(d, version, 0, version, 1)) { "eglInitialize failed" }
        display = d
        val configs = arrayOfNulls<EGLConfig>(1)
        val count = IntArray(1)
        val wanted = intArrayOf(
            EGL14.EGL_RENDERABLE_TYPE, EGLExt.EGL_OPENGL_ES3_BIT_KHR,
            EGL14.EGL_SURFACE_TYPE, EGL14.EGL_PBUFFER_BIT,
            EGL14.EGL_NONE,
        )
        check(EGL14.eglChooseConfig(d, wanted, 0, configs, 0, 1, count, 0) && count[0] > 0) { "no ES 3 config" }
        val config = configs[0]
        val c = EGL14.eglCreateContext(
            d, config, EGL14.EGL_NO_CONTEXT, intArrayOf(EGL14.EGL_CONTEXT_CLIENT_VERSION, 3, EGL14.EGL_NONE), 0,
        )
        check(c != null && c != EGL14.EGL_NO_CONTEXT) { "eglCreateContext failed" }
        context = c
        val s = EGL14.eglCreatePbufferSurface(
            d, config, intArrayOf(EGL14.EGL_WIDTH, 1, EGL14.EGL_HEIGHT, 1, EGL14.EGL_NONE), 0,
        )
        check(s != null && s != EGL14.EGL_NO_SURFACE) { "no pbuffer surface" }
        surface = s
        check(EGL14.eglMakeCurrent(d, s, s, c)) { "eglMakeCurrent failed" }
        val major = integer(GLES30.GL_MAJOR_VERSION)
        val minor = integer(GLES30.GL_MINOR_VERSION)
        check(major > 3 || (major == 3 && minor >= 1)) { "OpenGL ES $major.$minor has no compute shaders" }
        maxBufferBytes = minOf(integer(GLES31.GL_MAX_SHADER_STORAGE_BLOCK_SIZE), MAX_BYTES)
        val groups = IntArray(1)
        GLES30.glGetIntegeri_v(GLES31.GL_MAX_COMPUTE_WORK_GROUP_COUNT, 0, groups, 0)
        maxGroups = groups[0]
        check(GLES20.glGetError() == GLES20.GL_NO_ERROR) { "GL error while starting" }
    }

    private fun integer(name: Int): Int {
        val out = IntArray(1)
        GLES20.glGetIntegerv(name, out, 0)
        return out[0]
    }

    /** True after a GL error or a wait that did not finish. Drains the error flags. */
    fun broken(): Boolean {
        var error = false
        var tries = 0
        while (GLES20.glGetError() != GLES20.GL_NO_ERROR && tries++ < 16) error = true
        return error || stuck
    }

    /** Destroying the context frees its programs and buffers. The display is left initialised. */
    fun destroy() {
        val d = display ?: return
        context?.let {
            EGL14.eglMakeCurrent(d, EGL14.EGL_NO_SURFACE, EGL14.EGL_NO_SURFACE, EGL14.EGL_NO_CONTEXT)
            EGL14.eglDestroyContext(d, it)
        }
        surface?.let { EGL14.eglDestroySurface(d, it) }
        EGL14.eglReleaseThread()
        display = null
        context = null
        surface = null
    }

    override fun program(source: String): Int {
        programs[source]?.let { return it }
        val shader = GLES20.glCreateShader(GLES31.GL_COMPUTE_SHADER)
        check(shader != 0) { "no compute shader" }
        GLES20.glShaderSource(shader, source)
        GLES20.glCompileShader(shader)
        val status = IntArray(1)
        GLES20.glGetShaderiv(shader, GLES20.GL_COMPILE_STATUS, status, 0)
        if (status[0] != GLES20.GL_TRUE) {
            val log = GLES20.glGetShaderInfoLog(shader)
            GLES20.glDeleteShader(shader)
            error("compute shader did not compile: $log")
        }
        val program = GLES20.glCreateProgram()
        GLES20.glAttachShader(program, shader)
        GLES20.glLinkProgram(program)
        GLES20.glDeleteShader(shader)
        GLES20.glGetProgramiv(program, GLES20.GL_LINK_STATUS, status, 0)
        if (status[0] != GLES20.GL_TRUE) {
            GLES20.glDeleteProgram(program)
            error("compute program did not link")
        }
        programs[source] = program
        return program
    }

    private fun buffer(slot: Int): Int = buffers.getOrPut(slot) {
        val out = IntArray(1)
        GLES20.glGenBuffers(1, out, 0)
        out[0]
    }

    private fun fill(slot: Int, bytes: Int, data: ByteBuffer?) {
        check(bytes in 1..maxBufferBytes) { "a buffer of $bytes bytes is over the limit of $maxBufferBytes" }
        GLES20.glBindBuffer(GLES31.GL_SHADER_STORAGE_BUFFER, buffer(slot))
        GLES20.glBufferData(GLES31.GL_SHADER_STORAGE_BUFFER, bytes, data, GLES20.GL_DYNAMIC_DRAW)
    }

    override fun upload(slot: Int, data: ByteBuffer) = fill(slot, data.remaining(), data)

    override fun reserve(slot: Int, bytes: Int) = fill(slot, bytes, null)

    override fun bind(binding: Int, slot: Int) {
        GLES30.glBindBufferBase(GLES31.GL_SHADER_STORAGE_BUFFER, binding, buffer(slot))
    }

    override fun dispatch(invocations: Int, localSize: Int) {
        val groups = (invocations + localSize - 1) / localSize
        check(groups in 1..maxGroups) { "$groups work groups are over the limit of $maxGroups" }
        GLES31.glDispatchCompute(groups, 1, 1)
        GLES31.glMemoryBarrier(GLES31.GL_SHADER_STORAGE_BARRIER_BIT)
    }

    override fun download(slot: Int, bytes: Int): ByteBuffer {
        GLES31.glMemoryBarrier(GLES31.GL_BUFFER_UPDATE_BARRIER_BIT)
        val sync = GLES30.glFenceSync(GLES30.GL_SYNC_GPU_COMMANDS_COMPLETE, 0)
        val waited = GLES30.glClientWaitSync(sync, GLES30.GL_SYNC_FLUSH_COMMANDS_BIT, WAIT_NANOS)
        GLES30.glDeleteSync(sync)
        if (waited != GLES30.GL_ALREADY_SIGNALED && waited != GLES30.GL_CONDITION_SATISFIED) {
            stuck = true
            error("the GPU did not finish in time")
        }
        GLES20.glBindBuffer(GLES31.GL_SHADER_STORAGE_BUFFER, buffer(slot))
        val mapped = GLES30.glMapBufferRange(
            GLES31.GL_SHADER_STORAGE_BUFFER, 0, bytes, GLES30.GL_MAP_READ_BIT,
        ) as? ByteBuffer ?: error("could not map a result buffer")
        val out = ByteBuffer.allocateDirect(bytes).order(ByteOrder.nativeOrder())
        out.put(mapped)
        out.flip()
        check(GLES30.glUnmapBuffer(GLES31.GL_SHADER_STORAGE_BUFFER)) { "a result buffer was lost" }
        return out
    }

    private companion object {
        const val MAX_BYTES = 64 shl 20
        const val WAIT_NANOS = 2_000_000_000L
    }
}
