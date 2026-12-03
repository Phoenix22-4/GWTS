package com.example.gwts.render

import android.annotation.SuppressLint
import android.content.Context
import android.opengl.GLSurfaceView
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import android.view.SurfaceHolder
import com.example.gwts.bridge.EngineBridge
import com.example.gwts.bridge.InputActionType

/**
 * OpenGL ES 3.0 GLSurfaceView forwarding multi-touch orbit & pinch-zoom gestures
 * through the lock-free EngineBridge InputRing and Surface handle for Frame Pacing.
 */
@SuppressLint("ViewConstructor")
class GwtsSurfaceView(
    context: Context,
    private val bridge: EngineBridge
) : GLSurfaceView(context) {

    val gwtsRenderer: GwtsRenderer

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
        setEGLContextClientVersion(3)
        preserveEGLContextOnPause = true
        if (android.os.Build.VERSION.SDK_INT >= android.os.Build.VERSION_CODES.UPSIDE_DOWN_CAKE) {
            setSurfaceLifecycle(SURFACE_LIFECYCLE_FOLLOWS_ATTACHMENT)
        }
        gwtsRenderer = GwtsRenderer(context, bridge)
        setRenderer(gwtsRenderer)
        renderMode = RENDERMODE_CONTINUOUSLY
        bridge.inputRing.tryPush(
            InputActionType.SET_DISPLAY_METRICS,
            arg0 = context.resources.displayMetrics.density.toDouble(),
            arg1 = 0.0,
            arg2 = 0.0
        )
    }

    override fun surfaceCreated(holder: SurfaceHolder) {
        super.surfaceCreated(holder)
        gwtsRenderer.attachSurface(holder.surface)
    }

    override fun surfaceChanged(holder: SurfaceHolder, format: Int, w: Int, h: Int) {
        super.surfaceChanged(holder, format, w, h)
        gwtsRenderer.attachSurface(holder.surface)
    }

    override fun surfaceDestroyed(holder: SurfaceHolder) {
        gwtsRenderer.attachSurface(null)
        super.surfaceDestroyed(holder)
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

    override fun onPause() {
        gwtsRenderer.onHostPause()
        super.onPause()
    }

    override fun onResume() {
        super.onResume()
        gwtsRenderer.onHostResume()
    }

    fun release() {
        queueEvent {
            gwtsRenderer.release()
        }
    }
}
