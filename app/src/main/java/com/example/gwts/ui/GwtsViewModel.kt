package com.example.gwts.ui

import androidx.lifecycle.ViewModel
import androidx.lifecycle.viewModelScope
import com.example.gwts.bridge.CameraPassMode
import com.example.gwts.bridge.EngineBridge
import com.example.gwts.bridge.InputActionType
import com.example.gwts.bridge.TelemetrySnapshot
import com.example.gwts.bridge.TargetFpsMode
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch

data class GwtsHudUiState(
    val telemetry: TelemetrySnapshot = TelemetrySnapshot(),
    val showProfilerOverlay: Boolean = false,
    val showFastTravelSheet: Boolean = false,
    val showGameSettings: Boolean = false,
    val selectedLocationLabel: String = "Metro Central"
)

class GwtsViewModel : ViewModel() {
    val bridge = EngineBridge()

    private val _uiState = MutableStateFlow(GwtsHudUiState())
    val uiState: StateFlow<GwtsHudUiState> = _uiState.asStateFlow()

    init {
        viewModelScope.launch {
            while (isActive) {
                val snap = bridge.readLatestTelemetry()
                _uiState.value = _uiState.value.copy(telemetry = snap)
                delay(66L)
            }
        }
    }

    fun toggleProfilerOverlay() {
        _uiState.value = _uiState.value.copy(
            showProfilerOverlay = !_uiState.value.showProfilerOverlay
        )
    }

    fun toggleFastTravelSheet() {
        _uiState.value = _uiState.value.copy(
            showFastTravelSheet = !_uiState.value.showFastTravelSheet,
            showGameSettings = false
        )
    }

    fun toggleGameSettings() {
        _uiState.value = _uiState.value.copy(
            showGameSettings = !_uiState.value.showGameSettings,
            showFastTravelSheet = false
        )
    }

    fun togglePause() {
        bridge.inputRing.tryPush(InputActionType.TOGGLE_PAUSE)
    }

    fun sendMoveInput(strafe: Double, forward: Double) {
        bridge.inputRing.tryPush(
            InputActionType.MOVE_INPUT,
            arg0 = strafe.coerceIn(-1.0, 1.0),
            arg1 = forward.coerceIn(-1.0, 1.0)
        )
    }

    fun cycleCameraPassMode() {
        val current = _uiState.value.telemetry.cameraPassMode
        val modes = CameraPassMode.entries
        val nextIdx = (current.ordinal + 1) % modes.size
        bridge.inputRing.tryPush(InputActionType.SET_CAMERA_PASS_MODE, intArg = nextIdx)
    }

    fun cycleTargetFpsMode() {
        val current = _uiState.value.telemetry.targetFpsMode
        val modes = TargetFpsMode.entries
        val nextIdx = (current.ordinal + 1) % modes.size
        bridge.inputRing.tryPush(InputActionType.SET_TARGET_FPS_MODE, intArg = nextIdx)
    }

    fun teleportTo(label: String, x: Double, y: Double, z: Double) {
        _uiState.value = _uiState.value.copy(
            selectedLocationLabel = label,
            showFastTravelSheet = false
        )
        bridge.inputRing.tryPush(InputActionType.TELEPORT, arg0 = x, arg1 = y, arg2 = z)
    }
}
