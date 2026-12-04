package com.example.gwts.render

import android.app.ActivityManager
import android.content.Context
import android.opengl.GLES30
import android.opengl.GLSurfaceView
import android.os.Build
import android.os.PowerManager
import android.view.Surface
import com.example.gwts.bridge.EngineBridge
import com.example.gwts.bridge.GwtsNativeEngine
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10

/**
 * Thin Android GLSurfaceView.Renderer host delegating 100% of world generation,
 * hydrology, road/rail networks, physics/culling, and OpenGL ES 3.0 TBDR rendering
 * to the native C++20 engine (`libgwts_engine.so`).
 */
class GwtsRenderer(
    private val context: Context,
    private val bridge: EngineBridge
) : GLSurfaceView.Renderer {

    private var nativeHandle: Long = 0L
    private val telemetryFloats = FloatArray(14)
    private val telemetryDoubles = DoubleArray(3)
    private val telemetryInts = IntArray(18)
    private val telemetryStrings = arrayOfNulls<String>(3)

    private var lastAppliedHz = 60f
    private var frameCounter = 0L
    private var cachedThermalHeadroom = 0.5f
    private val powerManager: PowerManager? by lazy {
        context.getSystemService(Context.POWER_SERVICE) as? PowerManager
    }

    private val totalRamMb: Long by lazy {
        val am = context.getSystemService(Context.ACTIVITY_SERVICE) as? ActivityManager
        val memInfo = ActivityManager.MemoryInfo()
        am?.getMemoryInfo(memInfo)
        if (memInfo.totalMem > 0L) memInfo.totalMem / (1024L * 1024L) else 6144L
    }

    @Volatile
    private var renderSurface: Surface? = null

    init {
        val handle = ensureNativeHandle()
        if (handle != 0L) {
            GwtsNativeEngine.nativeBeginAsyncWorldInit(handle, totalRamMb, context.assets)
        }
    }

    private fun applySurfaceFrameRate(surface: Surface?, frameRateHz: Float) {
        if (surface == null) return
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            try {
                if (surface.isValid) {
                    surface.setFrameRate(frameRateHz, Surface.FRAME_RATE_COMPATIBILITY_FIXED_SOURCE)
                }
            } catch (_: Throwable) {
                // Safe fallback in emulators or virtual surfaces
            }
        }
    }

    private fun readThermalHeadroomThrottled(): Float {
        if (frameCounter > 1L && frameCounter % 180L == 0L && Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            try {
                val h = powerManager?.getThermalHeadroom(5) ?: Float.NaN
                if (!h.isNaN() && h >= 0f) {
                    cachedThermalHeadroom = h
                }
            } catch (_: Throwable) {
            }
        }
        return cachedThermalHeadroom
    }

    private fun ensureNativeHandle(): Long {
        if (nativeHandle == 0L && GwtsNativeEngine.isNativeLoaded) {
            nativeHandle = GwtsNativeEngine.nativeCreate()
        }
        return nativeHandle
    }

    fun attachSurface(surface: Surface?) {
        val changed = renderSurface !== surface
        renderSurface = surface
        if (changed && surface != null && frameCounter > 1L) {
            applySurfaceFrameRate(surface, lastAppliedHz)
        }
    }

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        val handle = ensureNativeHandle()
        if (handle == 0L) return

        val rendererStr = GLES30.glGetString(GLES30.GL_RENDERER) ?: "Mali-G57"
        GwtsNativeEngine.nativeOnSurfaceCreated(handle, rendererStr, totalRamMb, context.assets)
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        val handle = ensureNativeHandle()
        if (handle != 0L) {
            GwtsNativeEngine.nativeOnSurfaceChanged(handle, width.coerceAtLeast(1), height.coerceAtLeast(1))
        }
    }

    override fun onDrawFrame(gl: GL10?) {
        val handle = ensureNativeHandle()
        if (handle == 0L) return

        frameCounter++
        bridge.inputRing.drainAll { ev ->
            GwtsNativeEngine.nativePushInput(
                handle,
                ev.type.ordinal,
                ev.arg0,
                ev.arg1,
                ev.arg2,
                ev.intArg
            )
        }

        val thermal = readThermalHeadroomThrottled()
        GwtsNativeEngine.nativeOnDrawFrame(handle, thermal)

        if (frameCounter == 1L || frameCounter % 4L == 0L) {
            GwtsNativeEngine.nativeReadTelemetry(
                handle,
                telemetryFloats,
                telemetryDoubles,
                telemetryInts,
                telemetryStrings
            )
            val snap = GwtsNativeEngine.buildTelemetrySnapshot(
                telemetryFloats,
                telemetryDoubles,
                telemetryInts,
                telemetryStrings
            )
            val desiredHz = snap.effectiveFpsMode.hz.toFloat()
            if (desiredHz != lastAppliedHz) {
                lastAppliedHz = desiredHz
                applySurfaceFrameRate(renderSurface, desiredHz)
            }
            bridge.publishTelemetry(snap)
        }
    }

    fun onHostPause() {
        val handle = nativeHandle
        if (handle != 0L && GwtsNativeEngine.isNativeLoaded) {
            GwtsNativeEngine.nativeOnPause(handle)
        }
    }

    fun onHostResume() {
        val handle = nativeHandle
        if (handle != 0L && GwtsNativeEngine.isNativeLoaded) {
            GwtsNativeEngine.nativeOnResume(handle)
        }
    }

    fun release() {
        val handle = nativeHandle
        nativeHandle = 0L
        if (handle != 0L && GwtsNativeEngine.isNativeLoaded) {
            GwtsNativeEngine.nativeDestroy(handle)
        }
    }
}
