package com.example.gwts.ui

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Build
import android.view.Surface
import android.view.ViewGroup
import androidx.activity.compose.BackHandler
import androidx.compose.animation.AnimatedVisibility
import androidx.compose.animation.core.animateFloatAsState
import androidx.compose.animation.core.tween
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.KeyboardArrowDown
import androidx.compose.material.icons.filled.KeyboardArrowUp
import androidx.compose.material.icons.filled.LocalGasStation
import androidx.compose.material.icons.filled.Route
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.remember
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalView
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.core.view.ViewCompat
import androidx.core.view.WindowInsetsCompat
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.compose.LocalLifecycleOwner
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import com.example.R
import com.example.gwts.bridge.InputActionType
import com.example.gwts.career.PanEuropeanCatalog
import com.example.gwts.render.GwtsSurfaceView
import java.util.Locale
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.roundToInt
import kotlin.math.sqrt

@Composable
fun DriveScreen(
    viewModel: CareerViewModel,
    onExitToHub: () -> Unit
) {
    val context = LocalContext.current
    val view = LocalView.current
    val lifecycleOwner = LocalLifecycleOwner.current
    val uiState by viewModel.uiState.collectAsStateWithLifecycle()
    val telemetry by viewModel.telemetry.collectAsStateWithLifecycle()
    val dashboardState by viewModel.dashboardState.collectAsStateWithLifecycle()

    val ready = uiState as? CareerUiState.Ready
    val profile = ready?.profile

    LaunchedEffect(profile?.userId) {
        if (profile != null) {
            viewModel.syncCareerStateToEngine(profile)
        }
    }

    LaunchedEffect(telemetry.exitToHubRequested) {
        if (telemetry.exitToHubRequested) {
            viewModel.exitDriveAndSaveCareer {
                onExitToHub()
            }
        }
    }

    BackHandler {
        viewModel.exitDriveAndSaveCareer {
            onExitToHub()
        }
    }

    DisposableEffect(context, lifecycleOwner) {
        val sensorManager = context.getSystemService(Context.SENSOR_SERVICE) as? SensorManager
        val tiltSensor = sensorManager?.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR)
            ?: sensorManager?.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)

        val rotationMatrix = FloatArray(9)
        val orientationAngles = FloatArray(3)
        var lastPushNs = 0L

        val listener = object : SensorEventListener {
            override fun onSensorChanged(event: SensorEvent?) {
                if (event == null) return
                val now = event.timestamp
                if (now - lastPushNs < 16_000_000L) return
                lastPushNs = now

                val rollRad: Double = if (event.sensor.type == Sensor.TYPE_GAME_ROTATION_VECTOR ||
                    event.sensor.type == Sensor.TYPE_ROTATION_VECTOR
                ) {
                    SensorManager.getRotationMatrixFromVector(rotationMatrix, event.values)
                    SensorManager.getOrientation(rotationMatrix, orientationAngles)
                    val displayRot = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
                        view.display?.rotation ?: Surface.ROTATION_90
                    } else {
                        @Suppress("DEPRECATION")
                        (context as? android.app.Activity)?.windowManager?.defaultDisplay?.rotation
                            ?: Surface.ROTATION_90
                    }
                    if (displayRot == Surface.ROTATION_270) {
                        orientationAngles[1].toDouble()
                    } else {
                        -orientationAngles[1].toDouble()
                    }
                } else {
                    val ax = event.values[0].toDouble()
                    val ay = event.values[1].toDouble()
                    val az = event.values[2].toDouble()
                    atan2(ay, sqrt(ax * ax + az * az))
                }
                viewModel.engineBridge.inputRing.tryPush(InputActionType.TILT_STEER_INPUT, arg0 = rollRad)
            }

            override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit
        }

        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_RESUME -> {
                    tiltSensor?.let { s ->
                        sensorManager?.registerListener(listener, s, SensorManager.SENSOR_DELAY_GAME)
                    }
                }
                Lifecycle.Event.ON_PAUSE -> {
                    sensorManager?.unregisterListener(listener)
                }
                else -> Unit
            }
        }
        lifecycleOwner.lifecycle.addObserver(observer)
        tiltSensor?.let { s ->
            sensorManager?.registerListener(listener, s, SensorManager.SENSOR_DELAY_GAME)
        }

        onDispose {
            lifecycleOwner.lifecycle.removeObserver(observer)
            sensorManager?.unregisterListener(listener)
        }
    }

    val glSurfaceView = remember(context) {
        GwtsSurfaceView(context, viewModel.engineBridge).apply {
            layoutParams = ViewGroup.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                ViewGroup.LayoutParams.MATCH_PARENT
            )
            contentDescription = "GWTS 3D Driving Viewport"
            val density = context.resources.displayMetrics.density.toDouble()
            ViewCompat.setOnApplyWindowInsetsListener(this) { _, insets ->
                val safe = insets.getInsets(
                    WindowInsetsCompat.Type.displayCutout() or WindowInsetsCompat.Type.systemBars()
                )
                viewModel.engineBridge.inputRing.tryPush(
                    InputActionType.SET_DISPLAY_METRICS,
                    arg0 = density,
                    arg1 = safe.left.toDouble(),
                    arg2 = safe.top.toDouble()
                )
                viewModel.engineBridge.inputRing.tryPush(
                    InputActionType.SET_SAFE_INSETS,
                    arg0 = safe.right.toDouble(),
                    arg1 = safe.bottom.toDouble()
                )
                insets
            }
        }
    }

    DisposableEffect(lifecycleOwner, glSurfaceView) {
        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_RESUME -> glSurfaceView.onResume()
                Lifecycle.Event.ON_PAUSE -> glSurfaceView.onPause()
                else -> Unit
            }
        }
        lifecycleOwner.lifecycle.addObserver(observer)
        onDispose {
            lifecycleOwner.lifecycle.removeObserver(observer)
            glSurfaceView.onPause()
            glSurfaceView.release()
        }
    }

    Box(
        modifier = Modifier
            .fillMaxSize()
            .background(ObsidianSlate)
    ) {
        AndroidView(
            factory = { glSurfaceView },
            modifier = Modifier.fillMaxSize()
        )

        // Bottom-Center Modular Vehicle Dashboard Overlay + Optional Active Freight Pill
        Column(
            modifier = Modifier
                .align(Alignment.BottomCenter)
                .safeDrawingPadding()
                .padding(bottom = 8.dp),
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(6.dp)
        ) {
            val activeJob = ready?.activeJob
            if (activeJob != null) {
                val dest = PanEuropeanCatalog.cityById(activeJob.destinationCityId)
                val remainingKm = (hypot(
                    dest.worldX - telemetry.camWorldX,
                    dest.worldZ - telemetry.camWorldZ
                ) / 1000.0).coerceAtLeast(0.0)

                Surface(
                    color = CharcoalPanel.copy(alpha = 0.88f),
                    shape = RoundedCornerShape(10.dp),
                    modifier = Modifier.border(1.dp, SlateBorder, RoundedCornerShape(10.dp))
                ) {
                    Row(
                        modifier = Modifier.padding(horizontal = 12.dp, vertical = 5.dp),
                        verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.spacedBy(8.dp)
                    ) {
                        Icon(
                            imageVector = Icons.Filled.Route,
                            contentDescription = "Active delivery route",
                            tint = AmberGold,
                            modifier = Modifier.size(16.dp)
                        )
                        Text(
                            text = "${activeJob.cargoTitle} -> ${dest.name}",
                            style = MaterialTheme.typography.labelSmall,
                            color = MaterialTheme.colorScheme.onSurface
                        )
                        Text(
                            text = String.format(Locale.US, "%.1f km", remainingKm),
                            style = MaterialTheme.typography.labelSmall,
                            color = SkyBlueAccent
                        )
                    }
                }
            }

            VehicleDashboardOverlay(
                state = dashboardState,
                onToggleExpand = viewModel::toggleDashboardExpanded
            )
        }
    }
}

@Composable
fun VehicleDashboardOverlay(
    state: VehicleDashboardState,
    onToggleExpand: () -> Unit,
    modifier: Modifier = Modifier
) {
    val speedFrac = (state.speedKmh / state.maxSpeedKmh.coerceAtLeast(60)).coerceIn(0f, 1f)
    val rpmFrac = (state.engineRpm / state.redlineRpm.coerceAtLeast(1000f)).coerceIn(0f, 1f)
    val fuelFrac = state.fuelRatio.coerceIn(0f, 1f)

    val speedColor = when {
        state.speedKmh > state.maxSpeedKmh * 0.92f -> AmberGold
        else -> SkyBlueAccent
    }
    val rpmColor = when {
        rpmFrac >= 0.85f -> CrimsonAlert
        rpmFrac >= 0.65f -> AmberGold
        else -> EmeraldDrive
    }
    val fuelColor = when {
        fuelFrac <= 0.15f -> CrimsonAlert
        fuelFrac <= 0.30f -> AmberGold
        else -> EmeraldDrive
    }

    val gearText = when (state.gearSelector) {
        0 -> "P"
        1 -> "R"
        2 -> "N"
        else -> "D${state.currentGear.coerceAtLeast(1)}"
    }

    Surface(
        color = CharcoalPanel.copy(alpha = 0.92f),
        shape = RoundedCornerShape(16.dp),
        modifier = modifier
            .widthIn(min = 250.dp, max = 352.dp)
            .border(1.dp, SlateBorder, RoundedCornerShape(16.dp))
            .testTag("vehicle_dashboard_overlay")
    ) {
        Column(
            modifier = Modifier.padding(horizontal = 12.dp, vertical = 8.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp)
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.SpaceBetween
            ) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                    modifier = Modifier.weight(1f)
                ) {
                    Surface(
                        color = ElevatedSlate,
                        shape = RoundedCornerShape(6.dp),
                        modifier = Modifier
                            .border(1.dp, AmberGold.copy(alpha = 0.7f), RoundedCornerShape(6.dp))
                            .testTag("dashboard_gear_badge")
                    ) {
                        Text(
                            text = gearText,
                            style = MaterialTheme.typography.labelSmall,
                            fontWeight = FontWeight.Bold,
                            color = AmberGold,
                            modifier = Modifier.padding(horizontal = 8.dp, vertical = 3.dp)
                        )
                    }
                    Text(
                        text = state.vehicleTitle,
                        style = MaterialTheme.typography.labelSmall,
                        color = MaterialTheme.colorScheme.onSurface,
                        maxLines = 1,
                        overflow = TextOverflow.Ellipsis
                    )
                    if (state.parkingBrake) {
                        Surface(
                            color = CrimsonAlert.copy(alpha = 0.20f),
                            shape = RoundedCornerShape(5.dp),
                            modifier = Modifier.border(1.dp, CrimsonAlert, RoundedCornerShape(5.dp))
                        ) {
                            Text(
                                text = "BRAKE",
                                style = MaterialTheme.typography.labelSmall,
                                color = CrimsonAlert,
                                modifier = Modifier.padding(horizontal = 5.dp, vertical = 2.dp)
                            )
                        }
                    }
                }

                IconButton(
                    onClick = onToggleExpand,
                    modifier = Modifier
                        .size(48.dp)
                        .testTag("dashboard_toggle_button")
                ) {
                    Icon(
                        imageVector = if (state.isExpanded) {
                            Icons.Filled.KeyboardArrowDown
                        } else {
                            Icons.Filled.KeyboardArrowUp
                        },
                        contentDescription = if (state.isExpanded) {
                            "Collapse vehicle dashboard"
                        } else {
                            "Expand vehicle dashboard"
                        },
                        tint = SkyBlueAccent
                    )
                }
            }

            AnimatedVisibility(visible = state.isExpanded) {
                Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    Row(
                        modifier = Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.SpaceEvenly,
                        verticalAlignment = Alignment.CenterVertically
                    ) {
                        DashboardArcGauge(
                            label = "SPEED",
                            valueText = "${state.speedKmh.roundToInt()}",
                            unitText = stringResource(id = R.string.dashboard_speed_unit),
                            progress = speedFrac,
                            accentColor = speedColor,
                            valueTag = "dashboard_speed_value"
                        )
                        DashboardArcGauge(
                            label = stringResource(id = R.string.dashboard_rpm_label),
                            valueText = "${state.engineRpm.roundToInt()}",
                            unitText = "x1 rpm",
                            progress = rpmFrac,
                            accentColor = rpmColor,
                            valueTag = "dashboard_rpm_value"
                        )
                    }

                    DashboardFuelModule(
                        fuelRatio = fuelFrac,
                        accentColor = fuelColor
                    )
                }
            }
        }
    }
}

@Composable
private fun DashboardArcGauge(
    label: String,
    valueText: String,
    unitText: String,
    progress: Float,
    accentColor: Color,
    valueTag: String,
    modifier: Modifier = Modifier
) {
    val animatedProgress by animateFloatAsState(
        targetValue = progress.coerceIn(0f, 1f),
        animationSpec = tween(durationMillis = 120),
        label = "gaugeSweep"
    )
    val trackColor = ElevatedSlate

    Box(
        modifier = modifier.size(92.dp),
        contentAlignment = Alignment.Center
    ) {
        Canvas(modifier = Modifier.fillMaxSize().padding(4.dp)) {
            val strokePx = 7.dp.toPx()
            drawArc(
                color = trackColor,
                startAngle = 140f,
                sweepAngle = 260f,
                useCenter = false,
                style = Stroke(width = strokePx, cap = StrokeCap.Round)
            )
            drawArc(
                color = accentColor,
                startAngle = 140f,
                sweepAngle = 260f * animatedProgress,
                useCenter = false,
                style = Stroke(width = strokePx, cap = StrokeCap.Round)
            )
        }
        Column(horizontalAlignment = Alignment.CenterHorizontally) {
            Text(
                text = label,
                style = MaterialTheme.typography.labelSmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant
            )
            Text(
                text = valueText,
                style = MaterialTheme.typography.titleLarge,
                fontWeight = FontWeight.Bold,
                color = MaterialTheme.colorScheme.onSurface,
                modifier = Modifier.testTag(valueTag)
            )
            Text(
                text = unitText,
                style = MaterialTheme.typography.labelSmall,
                color = accentColor
            )
        }
    }
}

@Composable
private fun DashboardFuelModule(
    fuelRatio: Float,
    accentColor: Color,
    modifier: Modifier = Modifier
) {
    val animatedFuel by animateFloatAsState(
        targetValue = fuelRatio.coerceIn(0f, 1f),
        animationSpec = tween(durationMillis = 150),
        label = "fuelLevel"
    )
    val fuelPct = (fuelRatio * 100f).roundToInt().coerceIn(0, 100)

    Surface(
        color = ElevatedSlate,
        shape = RoundedCornerShape(10.dp),
        modifier = modifier
            .fillMaxWidth()
            .border(1.dp, SlateBorder, RoundedCornerShape(10.dp))
    ) {
        Column(
            modifier = Modifier.padding(horizontal = 10.dp, vertical = 6.dp),
            verticalArrangement = Arrangement.spacedBy(4.dp)
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically
            ) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(5.dp)
                ) {
                    Icon(
                        imageVector = Icons.Filled.LocalGasStation,
                        contentDescription = "Fuel gauge",
                        tint = accentColor,
                        modifier = Modifier.size(15.dp)
                    )
                    Text(
                        text = stringResource(id = R.string.dashboard_fuel_label),
                        style = MaterialTheme.typography.labelSmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant
                    )
                }
                Text(
                    text = if (fuelPct <= 15) "$fuelPct% LOW" else "$fuelPct%",
                    style = MaterialTheme.typography.labelSmall,
                    fontWeight = FontWeight.Bold,
                    color = accentColor,
                    modifier = Modifier.testTag("dashboard_fuel_value")
                )
            }
            LinearProgressIndicator(
                progress = { animatedFuel },
                color = accentColor,
                trackColor = CharcoalPanel,
                modifier = Modifier
                    .fillMaxWidth()
                    .height(6.dp)
                    .clip(RoundedCornerShape(3.dp))
                    .testTag("dashboard_fuel_bar")
            )
        }
    }
}
