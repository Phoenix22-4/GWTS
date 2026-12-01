package com.example.gwts.ui

import androidx.compose.animation.AnimatedVisibility
import androidx.compose.animation.fadeIn
import androidx.compose.animation.fadeOut
import androidx.compose.animation.slideInVertically
import androidx.compose.animation.slideOutVertically
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.border
import androidx.compose.foundation.gestures.detectDragGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.WindowInsets
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawing
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.layout.windowInsetsPadding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Analytics
import androidx.compose.material.icons.filled.CameraAlt
import androidx.compose.material.icons.filled.Explore
import androidx.compose.material.icons.filled.Map
import androidx.compose.material.icons.filled.MyLocation
import androidx.compose.material.icons.filled.Pause
import androidx.compose.material.icons.filled.PlayArrow
import androidx.compose.material.icons.filled.Speed
import androidx.compose.material.icons.filled.Tune
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.FilledTonalButton
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.IconButtonDefaults
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.minimumInteractiveComponentSize
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.example.R
import com.example.gwts.bridge.TelemetrySnapshot
import java.util.Locale
import kotlin.math.hypot

@OptIn(ExperimentalLayoutApi::class)
@Composable
fun GwtsHudOverlay(
    state: GwtsHudUiState,
    onMoveInput: (strafe: Double, forward: Double) -> Unit,
    onToggleFastTravel: () -> Unit,
    onToggleSettings: () -> Unit,
    onToggleProfiler: () -> Unit,
    onTogglePause: () -> Unit,
    onCycleCameraPass: () -> Unit,
    onCycleTargetFps: () -> Unit,
    onTeleportMetro: () -> Unit,
    onTeleportAlpine: () -> Unit,
    onTeleportWaterfall: () -> Unit,
    onTeleportViaduct: () -> Unit,
    onTeleportSeaport: () -> Unit,
    onTeleportAirport: () -> Unit,
    modifier: Modifier = Modifier
) {
    val t = state.telemetry
    Box(
        modifier = modifier
            .fillMaxSize()
            .windowInsetsPadding(WindowInsets.safeDrawing)
            .padding(horizontal = 16.dp, vertical = 12.dp)
    ) {
        // Top-Left: Clean Game Location, Elevation, Surface & Compass Pill
        LocationCompassPill(
            telemetry = t,
            modifier = Modifier
                .align(Alignment.TopStart)
                .testTag("location_compass_pill")
        )

        // Top-Right: Compact Game Action Bar (Map, Settings, Profiler, Pause)
        Row(
            horizontalArrangement = Arrangement.spacedBy(8.dp),
            verticalAlignment = Alignment.CenterVertically,
            modifier = Modifier.align(Alignment.TopEnd)
        ) {
            HudIconAction(
                icon = Icons.Filled.Map,
                contentDescription = stringResource(R.string.hud_fast_travel),
                active = state.showFastTravelSheet,
                testTag = "toggle_fast_travel_button",
                onClick = onToggleFastTravel
            )
            HudIconAction(
                icon = Icons.Filled.Tune,
                contentDescription = stringResource(R.string.hud_game_settings),
                active = state.showGameSettings,
                testTag = "toggle_settings_button",
                onClick = onToggleSettings
            )
            HudIconAction(
                icon = Icons.Filled.Analytics,
                contentDescription = stringResource(R.string.hud_profiler_toggle),
                active = state.showProfilerOverlay,
                testTag = "toggle_profiler_button",
                onClick = onToggleProfiler
            )
            HudIconAction(
                icon = if (t.isPaused) Icons.Filled.PlayArrow else Icons.Filled.Pause,
                contentDescription = if (t.isPaused) "Resume Simulation" else "Pause Simulation",
                active = t.isPaused,
                testTag = "toggle_pause_button",
                onClick = onTogglePause
            )
        }

        // Collapsible Telemetry Profiler Card (hidden by default so gameplay viewport stays clean)
        AnimatedVisibility(
            visible = state.showProfilerOverlay,
            enter = fadeIn(),
            exit = fadeOut(),
            modifier = Modifier
                .align(Alignment.TopStart)
                .padding(top = 64.dp)
        ) {
            ProfilerTelemetryCard(t)
        }

        // Collapsible Display & Performance Settings Card
        AnimatedVisibility(
            visible = state.showGameSettings,
            enter = fadeIn(),
            exit = fadeOut(),
            modifier = Modifier
                .align(Alignment.TopEnd)
                .padding(top = 56.dp)
        ) {
            Surface(
                color = MaterialTheme.colorScheme.surface.copy(alpha = 0.88f),
                shape = RoundedCornerShape(14.dp),
                modifier = Modifier
                    .widthIn(max = 360.dp)
                    .border(
                        1.dp,
                        MaterialTheme.colorScheme.outline.copy(alpha = 0.45f),
                        RoundedCornerShape(14.dp)
                    )
                    .testTag("game_settings_card")
            ) {
                Row(
                    modifier = Modifier.padding(10.dp),
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                    verticalAlignment = Alignment.CenterVertically
                ) {
                    FilledTonalButton(
                        onClick = onCycleTargetFps,
                        contentPadding = PaddingValues(horizontal = 12.dp, vertical = 8.dp),
                        colors = ButtonDefaults.filledTonalButtonColors(
                            containerColor = if (t.thermalThrottled)
                                MaterialTheme.colorScheme.errorContainer
                            else
                                MaterialTheme.colorScheme.surfaceVariant
                        ),
                        modifier = Modifier
                            .minimumInteractiveComponentSize()
                            .testTag("cycle_target_fps_button")
                    ) {
                        Icon(
                            imageVector = Icons.Filled.Speed,
                            contentDescription = stringResource(R.string.hud_fps_mode),
                            modifier = Modifier.size(16.dp)
                        )
                        Spacer(Modifier.width(6.dp))
                        Text(
                            text = if (t.effectiveFpsMode != t.targetFpsMode)
                                "${t.effectiveFpsMode.hz}Hz (Therm)"
                            else
                                t.targetFpsMode.label,
                            fontSize = 12.sp,
                            fontWeight = FontWeight.SemiBold
                        )
                    }

                    FilledTonalButton(
                        onClick = onCycleCameraPass,
                        contentPadding = PaddingValues(horizontal = 12.dp, vertical = 8.dp),
                        modifier = Modifier
                            .minimumInteractiveComponentSize()
                            .testTag("cycle_camera_pass_button")
                    ) {
                        Icon(
                            imageVector = Icons.Filled.CameraAlt,
                            contentDescription = stringResource(R.string.hud_camera_mode),
                            modifier = Modifier.size(16.dp)
                        )
                        Spacer(Modifier.width(6.dp))
                        Text(
                            text = t.cameraPassMode.label,
                            fontSize = 12.sp,
                            fontWeight = FontWeight.SemiBold
                        )
                    }
                }
            }
        }

        // Bottom-Left: Interactive Virtual Analog Roam Thumbstick
        VirtualRoamThumbstick(
            onMoveInput = onMoveInput,
            modifier = Modifier
                .align(Alignment.BottomStart)
                .padding(bottom = 8.dp)
        )

        // Bottom-Right: Collapsible World Fast Travel Drawer
        AnimatedVisibility(
            visible = state.showFastTravelSheet,
            enter = fadeIn() + slideInVertically { it / 2 },
            exit = fadeOut() + slideOutVertically { it / 2 },
            modifier = Modifier
                .align(Alignment.BottomEnd)
                .padding(start = 160.dp, bottom = 8.dp)
        ) {
            Surface(
                color = MaterialTheme.colorScheme.surface.copy(alpha = 0.88f),
                shape = RoundedCornerShape(16.dp),
                modifier = Modifier
                    .widthIn(max = 540.dp)
                    .border(
                        1.dp,
                        MaterialTheme.colorScheme.primary.copy(alpha = 0.40f),
                        RoundedCornerShape(16.dp)
                    )
                    .testTag("fast_travel_sheet")
            ) {
                FlowRow(
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                    verticalArrangement = Arrangement.spacedBy(6.dp),
                    modifier = Modifier.padding(10.dp)
                ) {
                    TeleportChipButton(
                        label = stringResource(R.string.hud_teleport_metro),
                        selected = state.selectedLocationLabel == "Metro Central",
                        testTag = "teleport_metro_button",
                        onClick = onTeleportMetro
                    )
                    TeleportChipButton(
                        label = stringResource(R.string.hud_teleport_alpine),
                        selected = state.selectedLocationLabel == "Alpine Tunnel",
                        testTag = "teleport_alpine_button",
                        onClick = onTeleportAlpine
                    )
                    TeleportChipButton(
                        label = stringResource(R.string.hud_teleport_waterfall),
                        selected = state.selectedLocationLabel == "Waterfall",
                        testTag = "teleport_waterfall_button",
                        onClick = onTeleportWaterfall
                    )
                    TeleportChipButton(
                        label = stringResource(R.string.hud_teleport_viaduct),
                        selected = state.selectedLocationLabel == "Viaduct & Rail",
                        testTag = "teleport_viaduct_button",
                        onClick = onTeleportViaduct
                    )
                    TeleportChipButton(
                        label = stringResource(R.string.hud_teleport_seaport),
                        selected = state.selectedLocationLabel == "Seaport & Abyss",
                        testTag = "teleport_seaport_button",
                        onClick = onTeleportSeaport
                    )
                    TeleportChipButton(
                        label = stringResource(R.string.hud_teleport_airport),
                        selected = state.selectedLocationLabel == "Airport",
                        testTag = "teleport_airport_button",
                        onClick = onTeleportAirport
                    )
                }
            }
        }
    }
}

@Composable
private fun LocationCompassPill(
    telemetry: TelemetrySnapshot,
    modifier: Modifier = Modifier
) {
    val compassCardinal = remember(telemetry.headingDeg) {
        val h = ((telemetry.headingDeg % 360f) + 360f) % 360f
        when {
            h < 22.5f || h >= 337.5f -> "N"
            h < 67.5f -> "NE"
            h < 112.5f -> "E"
            h < 157.5f -> "SE"
            h < 202.5f -> "S"
            h < 247.5f -> "SW"
            h < 292.5f -> "W"
            else -> "NW"
        }
    }
    Surface(
        color = MaterialTheme.colorScheme.surface.copy(alpha = 0.78f),
        shape = RoundedCornerShape(14.dp),
        modifier = modifier.border(
            1.dp,
            MaterialTheme.colorScheme.primary.copy(alpha = 0.40f),
            RoundedCornerShape(14.dp)
        )
    ) {
        Column(modifier = Modifier.padding(horizontal = 12.dp, vertical = 8.dp)) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Icon(
                    imageVector = Icons.Filled.Explore,
                    contentDescription = "Compass Heading",
                    tint = MaterialTheme.colorScheme.primary,
                    modifier = Modifier.size(18.dp)
                )
                Spacer(Modifier.width(6.dp))
                Text(
                    text = telemetry.regionName,
                    style = MaterialTheme.typography.labelLarge,
                    fontWeight = FontWeight.Bold,
                    color = MaterialTheme.colorScheme.onSurface
                )
                Spacer(Modifier.width(10.dp))
                Text(
                    text = String.format(Locale.US, "%s %03.0f°", compassCardinal, telemetry.headingDeg),
                    fontFamily = FontFamily.Monospace,
                    fontSize = 11.sp,
                    fontWeight = FontWeight.SemiBold,
                    color = MaterialTheme.colorScheme.primary
                )
            }
            Spacer(Modifier.height(2.dp))
            Text(
                text = String.format(
                    Locale.US,
                    "Elev %.0fm  |  %s  |  %.0f km/h",
                    telemetry.groundY,
                    telemetry.surfaceName.replace('_', ' '),
                    telemetry.speedKmh
                ),
                fontFamily = FontFamily.Monospace,
                fontSize = 11.sp,
                color = MaterialTheme.colorScheme.onSurfaceVariant
            )
        }
    }
}

@Composable
private fun HudIconAction(
    icon: androidx.compose.ui.graphics.vector.ImageVector,
    contentDescription: String,
    active: Boolean,
    testTag: String,
    onClick: () -> Unit
) {
    IconButton(
        onClick = onClick,
        colors = IconButtonDefaults.iconButtonColors(
            containerColor = if (active)
                MaterialTheme.colorScheme.primary.copy(alpha = 0.92f)
            else
                MaterialTheme.colorScheme.surface.copy(alpha = 0.80f),
            contentColor = if (active)
                MaterialTheme.colorScheme.onPrimary
            else
                MaterialTheme.colorScheme.onSurface
        ),
        modifier = Modifier
            .minimumInteractiveComponentSize()
            .testTag(testTag)
    ) {
        Icon(imageVector = icon, contentDescription = contentDescription)
    }
}

@Composable
private fun VirtualRoamThumbstick(
    onMoveInput: (strafe: Double, forward: Double) -> Unit,
    modifier: Modifier = Modifier
) {
    val stickDesc = stringResource(R.string.hud_roam_stick)
    var knobOffset by remember { mutableStateOf(Offset.Zero) }
    val ringColor = MaterialTheme.colorScheme.onSurface.copy(alpha = 0.42f)
    val fillColor = MaterialTheme.colorScheme.surface.copy(alpha = 0.48f)
    val knobColor = MaterialTheme.colorScheme.primary.copy(alpha = 0.88f)

    Box(
        contentAlignment = Alignment.Center,
        modifier = modifier
            .size(124.dp)
            .semantics { contentDescription = stickDesc }
            .testTag("virtual_thumbstick")
            .pointerInput(Unit) {
                val maxRadiusPx = size.width * 0.34f
                detectDragGestures(
                    onDragEnd = {
                        knobOffset = Offset.Zero
                        onMoveInput(0.0, 0.0)
                    },
                    onDragCancel = {
                        knobOffset = Offset.Zero
                        onMoveInput(0.0, 0.0)
                    }
                ) { change, dragAmount ->
                    change.consume()
                    val candidate = knobOffset + dragAmount
                    val len = hypot(candidate.x, candidate.y)
                    val clamped = if (len > maxRadiusPx && len > 1e-4f) {
                        Offset(candidate.x * maxRadiusPx / len, candidate.y * maxRadiusPx / len)
                    } else {
                        candidate
                    }
                    knobOffset = clamped
                    val strafe = (clamped.x / maxRadiusPx).toDouble()
                    val forward = (-clamped.y / maxRadiusPx).toDouble()
                    onMoveInput(strafe, forward)
                }
            }
    ) {
        Canvas(modifier = Modifier.fillMaxSize()) {
            val center = Offset(size.width * 0.5f, size.height * 0.5f)
            val outerR = size.minDimension * 0.42f
            drawCircle(color = fillColor, radius = outerR, center = center)
            drawCircle(color = ringColor, radius = outerR, center = center, style = Stroke(width = 3.dp.toPx()))
            drawCircle(color = knobColor, radius = outerR * 0.40f, center = center + knobOffset)
        }
    }
}

@Composable
private fun TeleportChipButton(
    label: String,
    selected: Boolean,
    testTag: String,
    onClick: () -> Unit
) {
    FilledTonalButton(
        onClick = onClick,
        contentPadding = PaddingValues(horizontal = 10.dp, vertical = 6.dp),
        colors = ButtonDefaults.filledTonalButtonColors(
            containerColor = if (selected)
                MaterialTheme.colorScheme.primary
            else
                MaterialTheme.colorScheme.surfaceVariant.copy(alpha = 0.90f),
            contentColor = if (selected)
                MaterialTheme.colorScheme.onPrimary
            else
                MaterialTheme.colorScheme.onSurface
        ),
        modifier = Modifier
            .minimumInteractiveComponentSize()
            .testTag(testTag)
    ) {
        Icon(
            imageVector = Icons.Filled.MyLocation,
            contentDescription = label,
            modifier = Modifier.size(15.dp)
        )
        Spacer(Modifier.width(6.dp))
        Text(text = label, fontSize = 12.sp, fontWeight = FontWeight.Medium)
    }
}

@Composable
private fun ProfilerTelemetryCard(t: TelemetrySnapshot) {
    Surface(
        color = MaterialTheme.colorScheme.surface.copy(alpha = 0.86f),
        shape = RoundedCornerShape(12.dp),
        modifier = Modifier
            .border(
                1.dp,
                MaterialTheme.colorScheme.secondary.copy(alpha = 0.45f),
                RoundedCornerShape(12.dp)
            )
            .testTag("profiler_overlay_card")
    ) {
        Column(
            modifier = Modifier.padding(horizontal = 12.dp, vertical = 10.dp),
            verticalArrangement = Arrangement.spacedBy(3.dp)
        ) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Icon(
                    imageVector = Icons.Filled.Speed,
                    contentDescription = "Frame Rate Telemetry",
                    tint = MaterialTheme.colorScheme.tertiary,
                    modifier = Modifier.size(16.dp)
                )
                Spacer(Modifier.width(6.dp))
                Text(
                    text = String.format(
                        Locale.US,
                        "%.1f FPS | P50 %.2fms | P95 %.2fms | P99 %.2fms",
                        t.fps, t.p50Ms, t.p95Ms, t.p99Ms
                    ),
                    fontFamily = FontFamily.Monospace,
                    fontSize = 11.sp,
                    fontWeight = FontWeight.Bold,
                    color = MaterialTheme.colorScheme.tertiary
                )
            }
            Text(
                text = String.format(
                    Locale.US,
                    "Phys %.2fms | Cull %.2fms | Draw %.2fms | Stream %.2fms",
                    t.physicsMs, t.cullMs, t.renderCpuMs, t.streamMs
                ),
                fontFamily = FontFamily.Monospace,
                fontSize = 10.5.sp,
                color = MaterialTheme.colorScheme.onSurface
            )
            Text(
                text = String.format(
                    Locale.US,
                    "Draws: %d | Tris: %d | PSS: %d MB | Scale: %.0f%%",
                    t.drawCalls, t.activeTriangles, t.pssMb, t.renderScale * 100f
                ),
                fontFamily = FontFamily.Monospace,
                fontSize = 10.5.sp,
                color = MaterialTheme.colorScheme.secondary
            )
            Text(
                text = String.format(
                    Locale.US,
                    "Cells %d/%d | VGeo %d/%d/%d/%d | ConeCull %d | FrustumCull %d",
                    t.activeFullCells, t.activeHlodCells,
                    t.lod0Count, t.lod1Count, t.lod2Count, t.lod3Count,
                    t.coneCulledCount, t.frustumCulledCount
                ),
                fontFamily = FontFamily.Monospace,
                fontSize = 10.5.sp,
                color = MaterialTheme.colorScheme.onSurfaceVariant
            )
            Text(
                text = String.format(
                    Locale.US,
                    "%s | %s | Origin Tile [%d, %d]",
                    t.qualityTierLabel,
                    t.effectiveFpsMode.label,
                    t.originTileX, t.originTileZ
                ),
                fontFamily = FontFamily.Monospace,
                fontSize = 10.5.sp,
                color = MaterialTheme.colorScheme.primary
            )
        }
    }
}
