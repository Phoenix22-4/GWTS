package com.example

import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.activity.viewModels
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.runtime.getValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.viewinterop.AndroidView
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import com.example.gwts.render.GwtsSurfaceView
import com.example.gwts.ui.GwtsHudOverlay
import com.example.gwts.ui.GwtsViewModel
import com.example.ui.theme.GwtsTheme

class MainActivity : ComponentActivity() {

    private val viewModel: GwtsViewModel by viewModels()
    private var glSurfaceView: GwtsSurfaceView? = null

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        setContent {
            GwtsTheme {
                val uiState by viewModel.uiState.collectAsStateWithLifecycle()
                Box(modifier = Modifier.fillMaxSize()) {
                    AndroidView(
                        factory = { ctx ->
                            GwtsSurfaceView(ctx, viewModel.bridge).also {
                                glSurfaceView = it
                            }
                        },
                        modifier = Modifier.fillMaxSize()
                    )

                    GwtsHudOverlay(
                        state = uiState,
                        onMoveInput = viewModel::sendMoveInput,
                        onToggleFastTravel = viewModel::toggleFastTravelSheet,
                        onToggleSettings = viewModel::toggleGameSettings,
                        onToggleProfiler = viewModel::toggleProfilerOverlay,
                        onTogglePause = viewModel::togglePause,
                        onCycleCameraPass = viewModel::cycleCameraPassMode,
                        onCycleTargetFps = viewModel::cycleTargetFpsMode,
                        onTeleportMetro = {
                            viewModel.teleportTo("Metro Central", 0.0, 14.0, 0.0)
                        },
                        onTeleportAlpine = {
                            viewModel.teleportTo("Alpine Tunnel", 4560.0, 420.0, 6200.0)
                        },
                        onTeleportWaterfall = {
                            viewModel.teleportTo("Waterfall", 3980.0, 220.0, 3980.0)
                        },
                        onTeleportViaduct = {
                            viewModel.teleportTo("Viaduct & Rail", 0.0, 48.0, 2120.0)
                        },
                        onTeleportSeaport = {
                            viewModel.teleportTo("Seaport & Abyss", -6050.0, 2.4, -50.0)
                        },
                        onTeleportAirport = {
                            viewModel.teleportTo("Airport", -2400.0, 18.0, -3560.0)
                        }
                    )
                }
            }
        }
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
