package com.example

import android.os.Bundle
import android.view.ViewGroup
import androidx.activity.ComponentActivity
import androidx.activity.enableEdgeToEdge
import androidx.activity.viewModels
import androidx.core.view.ViewCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import com.example.gwts.bridge.InputActionType
import com.example.gwts.render.GwtsSurfaceView
import com.example.gwts.ui.GwtsViewModel

class MainActivity : ComponentActivity() {

    private val viewModel: GwtsViewModel by viewModels()
    private var glSurfaceView: GwtsSurfaceView? = null

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()

        val surfaceView = GwtsSurfaceView(this, viewModel.bridge).apply {
            layoutParams = ViewGroup.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                ViewGroup.LayoutParams.MATCH_PARENT
            )
            contentDescription = "GWTS 3D Viewport"
        }
        glSurfaceView = surfaceView

        val density = resources.displayMetrics.density.toDouble()
        ViewCompat.setOnApplyWindowInsetsListener(surfaceView) { _, insets ->
            val safe = insets.getInsets(
                WindowInsetsCompat.Type.displayCutout() or WindowInsetsCompat.Type.systemBars()
            )
            viewModel.bridge.inputRing.tryPush(
                InputActionType.SET_DISPLAY_METRICS,
                arg0 = density,
                arg1 = safe.left.toDouble(),
                arg2 = safe.top.toDouble()
            )
            viewModel.bridge.inputRing.tryPush(
                InputActionType.SET_SAFE_INSETS,
                arg0 = safe.right.toDouble(),
                arg1 = safe.bottom.toDouble()
            )
            insets
        }

        setContentView(surfaceView)

        // Defer immersive system-bar hiding until after the first SurfaceSyncGroup traversal and GL swap settle
        // so WindowManager doesn't stall SurfaceView#0 / VRI[MainActivity] startup transactions.
        surfaceView.postDelayed({
            if (!isFinishing && !isDestroyed) {
                WindowInsetsControllerCompat(window, surfaceView).apply {
                    systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
                    hide(WindowInsetsCompat.Type.systemBars())
                }
            }
        }, 400L)
    }

    override fun onPause() {
        glSurfaceView?.onPause()
        super.onPause()
    }

    override fun onResume() {
        super.onResume()
        glSurfaceView?.onResume()
    }

    override fun onDestroy() {
        glSurfaceView?.release()
        glSurfaceView = null
        super.onDestroy()
    }
}
