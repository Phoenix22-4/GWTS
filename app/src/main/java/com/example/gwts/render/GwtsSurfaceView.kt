package com.example.gwts.render

import android.annotation.SuppressLint
import android.app.ActivityManager
import android.content.Context
import android.os.Build
import android.os.PowerManager
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import android.view.SurfaceHolder
import android.view.SurfaceView
import com.example.gwts.bridge.EngineBridge
import com.example.gwts.bridge.GwtsNativeEngine
import com.example.gwts.bridge.InputActionType

/**
 * Minimal SurfaceView host passing Surface lifecycle directly to the C++ EGL/GLES3 renderer
 * (`gwts_renderer.cpp`) and forwarding touch/pinch gestures into EngineBridge's lock-free ring.
 */
@SuppressLint("ViewConstructor")
class GwtsSurfaceView(
    context: Context,
    private val bridge: EngineBridge
) : SurfaceView(context), SurfaceHolder.Callback {

    private var nativeRendererHandle: Long = 0L

    fun rendererHandle(): Long = nativeRendererHandle

    private val scaleDetector = ScaleGestureDetector(
        context,
        object : ScaleGestureDetector.SimpleOnScaleGestureListener() {
            override fun onScale(detector: ScaleGestureDetector): Boolean {
                val zoomDelta = (1.0f - detector.scaleFactor) * 48.0
                bridge.inputRing.tryPush(InputActionType.ZOOM_DELTA, arg0 = zoomDelta)
                return true
            }
        }
    )

    init {
        holder.addCallback(this)
        if (GwtsNativeEngine.isNativeLoaded) {
            val am = context.getSystemService(Context.ACTIVITY_SERVICE) as? ActivityManager
            val memInfo = ActivityManager.MemoryInfo()
            am?.getMemoryInfo(memInfo)
            val totalRamMb = if (memInfo.totalMem > 0L) memInfo.totalMem / (1024L * 1024L) else 6144L
            nativeRendererHandle = GwtsNativeEngine.nativeCreateRenderer(bridge, totalRamMb, context.assets)
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
                try {
                    val pm = context.getSystemService(Context.POWER_SERVICE) as? PowerManager
                    val headroom = pm?.getThermalHeadroom(5) ?: 0.5f
                    if (!headroom.isNaN() && headroom >= 0f && nativeRendererHandle != 0L) {
                        GwtsNativeEngine.nativeSetThermalHeadroom(nativeRendererHandle, headroom)
                    }
                } catch (_: Throwable) {
                }
            }
        }
        bridge.inputRing.tryPush(
            InputActionType.SET_DISPLAY_METRICS,
            arg0 = context.resources.displayMetrics.density.toDouble(),
            arg1 = 0.0,
            arg2 = 0.0
        )
    }

    override fun surfaceCreated(holder: SurfaceHolder) {
        if (nativeRendererHandle != 0L && holder.surface.isValid) {
            GwtsNativeEngine.nativeOnNativeSurfaceCreated(nativeRendererHandle, holder.surface)
        }
    }

    override fun surfaceChanged(holder: SurfaceHolder, format: Int, w: Int, h: Int) {
        if (nativeRendererHandle != 0L && holder.surface.isValid) {
            GwtsNativeEngine.nativeOnNativeSurfaceChanged(
                nativeRendererHandle,
                holder.surface,
                w.coerceAtLeast(1),
                h.coerceAtLeast(1)
            )
        }
    }

    override fun surfaceDestroyed(holder: SurfaceHolder) {
        if (nativeRendererHandle != 0L) {
            GwtsNativeEngine.nativeOnNativeSurfaceDestroyed(nativeRendererHandle)
        }
    }

    @SuppressLint("ClickableViewAccessibility")
    override fun onTouchEvent(event: MotionEvent): Boolean {
        if (event.pointerCount >= 2) {
            scaleDetector.onTouchEvent(event)
        }
        val action = event.actionMasked
        val index = event.actionIndex
        val id = event.getPointerId(index)
        val x = event.getX(index).toDouble()
        val y = event.getY(index).toDouble()

        when (action) {
            MotionEvent.ACTION_DOWN, MotionEvent.ACTION_POINTER_DOWN -> {
                bridge.inputRing.tryPush(InputActionType.TOUCH_DOWN, arg0 = x, arg1 = y, intArg = id)
            }
            MotionEvent.ACTION_MOVE -> {
                if (event.pointerCount == 1 || !scaleDetector.isInProgress) {
                    for (i in 0 until event.pointerCount) {
                        bridge.inputRing.tryPush(
                            InputActionType.TOUCH_MOVE,
                            arg0 = event.getX(i).toDouble(),
                            arg1 = event.getY(i).toDouble(),
                            intArg = event.getPointerId(i)
                        )
                    }
                }
            }
            MotionEvent.ACTION_UP, MotionEvent.ACTION_POINTER_UP -> {
                bridge.inputRing.tryPush(InputActionType.TOUCH_UP, arg0 = x, arg1 = y, intArg = id)
            }
            MotionEvent.ACTION_CANCEL -> {
                bridge.inputRing.tryPush(InputActionType.TOUCH_UP, arg0 = x, arg1 = y, intArg = -1)
            }
        }
        return true
    }

    fun onPause() {
        if (nativeRendererHandle != 0L) {
            GwtsNativeEngine.nativeOnRendererPause(nativeRendererHandle)
        }
    }

    fun onResume() {
        if (nativeRendererHandle != 0L) {
            GwtsNativeEngine.nativeOnRendererResume(nativeRendererHandle)
        }
    }

    fun release() {
        val handle = nativeRendererHandle
        nativeRendererHandle = 0L
        if (handle != 0L && GwtsNativeEngine.isNativeLoaded) {
            GwtsNativeEngine.nativeDestroyRenderer(handle)
        }
    }
}
