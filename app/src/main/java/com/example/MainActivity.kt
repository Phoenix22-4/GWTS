package com.example

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Bundle
import android.view.Surface
import android.view.ViewGroup
import androidx.activity.ComponentActivity
import androidx.core.view.ViewCompat
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import androidx.lifecycle.lifecycleScope
import com.example.gwts.bridge.EngineBridge
import com.example.gwts.bridge.InputActionType
import com.example.gwts.career.CareerCloudBridge
import com.example.gwts.render.GwtsSurfaceView
import kotlin.math.atan2

class MainActivity : ComponentActivity(), SensorEventListener {

    private val bridge: EngineBridge by lazy { EngineBridge() }
    private var glSurfaceView: GwtsSurfaceView? = null
    private var cloudBridge: CareerCloudBridge? = null
    private var sensorManager: SensorManager? = null
    private var tiltSensor: Sensor? = null
    private val rotationMatrix = FloatArray(9)
    private val orientationAngles = FloatArray(3)
    private var lastTiltPushNs: Long = 0L

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        WindowCompat.setDecorFitsSystemWindows(window, false)

        sensorManager = getSystemService(Context.SENSOR_SERVICE) as? SensorManager
        tiltSensor = sensorManager?.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR)
            ?: sensorManager?.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)

        val surfaceView = GwtsSurfaceView(this, bridge).apply {
            layoutParams = ViewGroup.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                ViewGroup.LayoutParams.MATCH_PARENT
            )
            contentDescription = "GWTS 3D Viewport"
        }
        glSurfaceView = surfaceView

        cloudBridge = CareerCloudBridge(
            activity = this,
            scope = lifecycleScope,
            rendererHandleProvider = { glSurfaceView?.rendererHandle() ?: 0L }
        ).also { cb ->
            bridge.actionListener = { action -> cb.handleNativeAction(action) }
            cb.initializeAsync()
        }

        val density = resources.displayMetrics.density.toDouble()
        ViewCompat.setOnApplyWindowInsetsListener(surfaceView) { _, insets ->
            val safe = insets.getInsets(
                WindowInsetsCompat.Type.displayCutout() or WindowInsetsCompat.Type.systemBars()
            )
            bridge.inputRing.tryPush(
                InputActionType.SET_DISPLAY_METRICS,
                arg0 = density,
                arg1 = safe.left.toDouble(),
                arg2 = safe.top.toDouble()
            )
            bridge.inputRing.tryPush(
                InputActionType.SET_SAFE_INSETS,
                arg0 = safe.right.toDouble(),
                arg1 = safe.bottom.toDouble()
            )
            insets
        }

        setContentView(surfaceView)
        applyImmersiveSystemBars()
    }

    private fun applyImmersiveSystemBars() {
        WindowInsetsControllerCompat(window, window.decorView).apply {
            systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
            hide(WindowInsetsCompat.Type.systemBars())
        }
    }

    override fun onWindowFocusChanged(hasFocus: Boolean) {
        super.onWindowFocusChanged(hasFocus)
        if (hasFocus) {
            applyImmersiveSystemBars()
        }
    }

    override fun onSensorChanged(event: SensorEvent?) {
        if (event == null) return
        val nowNs = event.timestamp
        if (nowNs - lastTiltPushNs < 16_000_000L) return
        lastTiltPushNs = nowNs

        val rollRad: Double = if (event.sensor.type == Sensor.TYPE_GAME_ROTATION_VECTOR ||
            event.sensor.type == Sensor.TYPE_ROTATION_VECTOR
        ) {
            SensorManager.getRotationMatrixFromVector(rotationMatrix, event.values)
            val rot = display?.rotation ?: Surface.ROTATION_90
            // rotationMatrix[7] is world-Up dotted with portrait +Y axis (screen-left/right axis in landscape)
            // asin(clamp(R[7])) stays smooth and free of Euler gimbal mixing at any phone holding tilt angle
            val uy = kotlin.math.max(-1.0f, kotlin.math.min(1.0f, rotationMatrix[7]))
            val ux = kotlin.math.max(-1.0f, kotlin.math.min(1.0f, rotationMatrix[6]))
            when (rot) {
                Surface.ROTATION_270 -> -kotlin.math.asin(uy.toDouble())
                Surface.ROTATION_0   -> -kotlin.math.asin(ux.toDouble())
                Surface.ROTATION_180 ->  kotlin.math.asin(ux.toDouble())
                else                 ->  kotlin.math.asin(uy.toDouble())
            }
        } else {
            val ax = event.values[0].toDouble()
            val ay = event.values[1].toDouble()
            val az = event.values[2].toDouble()
            atan2(ay, kotlin.math.sqrt(ax * ax + az * az))
        }

        bridge.inputRing.tryPush(InputActionType.TILT_STEER_INPUT, arg0 = rollRad)
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit

    override fun onPause() {
        cloudBridge?.saveOnPause()
        sensorManager?.unregisterListener(this)
        glSurfaceView?.onPause()
        super.onPause()
    }

    override fun onResume() {
        super.onResume()
        tiltSensor?.let { sensor ->
            sensorManager?.registerListener(this, sensor, SensorManager.SENSOR_DELAY_GAME)
        }
        glSurfaceView?.onResume()
    }

    override fun onDestroy() {
        bridge.actionListener = null
        glSurfaceView?.release()
        glSurfaceView = null
        super.onDestroy()
    }
}
