package com.example.gwts.bridge

import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicReference

/**
 * Tasks 01.08 & 01.12 — Lock-Free Input Queue & Double-Buffered Telemetry Snapshot Bridge.
 */
enum class TargetFpsMode(
    val hz: Int,
    val label: String,
    val budgetMs: Float,
    val minScale: Float,
    val maxScale: Float
) {
    FPS_30(30, "30 FPS (Battery)", 33.333f, 0.50f, 0.67f),
    FPS_60(60, "60 FPS (Perf)", 16.667f, 0.75f, 0.90f),
    FPS_120(120, "120 FPS (120Hz)", 8.333f, 0.85f, 1.00f);

    val frameIntervalNanos: Long = 1_000_000_000L / hz.toLong()
}

enum class InputActionType {
    NONE,
    ORBIT_DELTA,
    ZOOM_DELTA,
    MOVE_INPUT,
    TELEPORT,
    TOGGLE_PAUSE,
    SET_CAMERA_PASS_MODE,
    SET_TARGET_FPS_MODE,
    TOUCH_DOWN,
    TOUCH_MOVE,
    TOUCH_UP,
    SET_DISPLAY_METRICS,
    SET_SAFE_INSETS,
    TILT_STEER_INPUT
}

enum class CameraPassMode(val label: String) {
    DUAL_PASS("Dual (Near+Far)"),
    NEAR_ONLY("Near Only (0.12-550m)"),
    FAR_ONLY("Far Only (480m-25km)")
}

class InputEvent {
    var type: InputActionType = InputActionType.NONE
    var arg0: Double = 0.0
    var arg1: Double = 0.0
    var arg2: Double = 0.0
    var intArg: Int = 0
    var timestampNanos: Long = 0L

    fun set(
        type: InputActionType,
        arg0: Double = 0.0,
        arg1: Double = 0.0,
        arg2: Double = 0.0,
        intArg: Int = 0,
        timestampNanos: Long = System.nanoTime()
    ) {
        this.type = type
        this.arg0 = arg0
        this.arg1 = arg1
        this.arg2 = arg2
        this.intArg = intArg
        this.timestampNanos = timestampNanos
    }
}

class LockFreeInputRing(capacityPow2: Int = 256) {
    init {
        require(capacityPow2 > 0 && (capacityPow2 and (capacityPow2 - 1)) == 0) {
            "Capacity must be a power of 2"
        }
    }

    @PublishedApi internal val mask = capacityPow2 - 1
    @PublishedApi internal val slots = Array(capacityPow2) { InputEvent() }
    @PublishedApi internal val head = AtomicInteger(0)
    @PublishedApi internal val tail = AtomicInteger(0)

    fun tryPush(
        type: InputActionType,
        arg0: Double = 0.0,
        arg1: Double = 0.0,
        arg2: Double = 0.0,
        intArg: Int = 0,
        timestampNanos: Long = System.nanoTime()
    ): Boolean {
        val currentTail = tail.get()
        val nextTail = (currentTail + 1) and mask
        if (nextTail == head.get()) {
            return false
        }
        slots[currentTail].set(type, arg0, arg1, arg2, intArg, timestampNanos)
        tail.lazySet(nextTail)
        return true
    }

    inline fun drainAll(crossinline onEvent: (InputEvent) -> Unit): Int {
        var count = 0
        while (true) {
            val currentHead = head.get()
            if (currentHead == tail.get()) break
            onEvent(slots[currentHead])
            head.lazySet((currentHead + 1) and mask)
            count++
        }
        return count
    }

    fun pendingCount(): Int = (tail.get() - head.get()) and mask
}

data class TelemetrySnapshot(
    val fps: Float = 60f,
    val targetFpsMode: TargetFpsMode = TargetFpsMode.FPS_60,
    val effectiveFpsMode: TargetFpsMode = TargetFpsMode.FPS_60,
    val p50Ms: Float = 16.67f,
    val p95Ms: Float = 16.67f,
    val p99Ms: Float = 16.67f,
    val physicsMs: Float = 0f,
    val cullMs: Float = 0f,
    val renderCpuMs: Float = 0f,
    val streamMs: Float = 0f,
    val drawCalls: Int = 0,
    val activeTriangles: Int = 0,
    val pssMb: Int = 0,
    val camWorldX: Double = 0.0,
    val camWorldY: Double = 4.0,
    val camWorldZ: Double = 0.0,
    val originTileX: Int = 0,
    val originTileZ: Int = 0,
    val activeFullCells: Int = 0,
    val activeHlodCells: Int = 0,
    val renderScale: Float = 0.85f,
    val qualityTierLabel: String = "Redmi Note 14 (Mali-G57 60FPS)",
    val thermalThrottled: Boolean = false,
    val cameraPassMode: CameraPassMode = CameraPassMode.DUAL_PASS,
    val raycastProbeDistM: Float = -1f,
    val lod0Count: Int = 0,
    val lod1Count: Int = 0,
    val lod2Count: Int = 0,
    val lod3Count: Int = 0,
    val coneCulledCount: Int = 0,
    val frustumCulledCount: Int = 0,
    val surfaceName: String = "ASPHALT_DRY",
    val groundY: Float = 0f,
    val waterDepthM: Float = 0f,
    val headingDeg: Float = 0f,
    val speedKmh: Float = 0f,
    val regionName: String = "Metro Central",
    val heapAllocsPerFrame: Int = 0,
    val isPaused: Boolean = false
)

class EngineBridge {
    val inputRing = LockFreeInputRing(256)
    private val publishedTelemetry = AtomicReference(TelemetrySnapshot())
    @Volatile var actionListener: ((String) -> Unit)? = null

    fun publishTelemetry(snapshot: TelemetrySnapshot) {
        publishedTelemetry.set(snapshot)
    }

    fun readLatestTelemetry(): TelemetrySnapshot = publishedTelemetry.get()

    fun drainToNative(engineHandle: Long) {
        if (engineHandle == 0L) return
        inputRing.drainAll { ev ->
            GwtsNativeEngine.nativePushInput(
                engineHandle,
                ev.type.ordinal,
                ev.arg0,
                ev.arg1,
                ev.arg2,
                ev.intArg
            )
        }
        val listener = actionListener
        if (listener != null) {
            while (true) {
                val action = GwtsNativeEngine.nativePollCareerAction(engineHandle)
                if (action.isEmpty()) break
                listener.invoke(action)
            }
        }
    }
}
