package com.example.gwts.bridge

import android.content.res.AssetManager

/**
 * JNI bridge to the native C++20 GWTS engine (`libgwts_engine.so` compiled via NDK + CMake).
 * All math, fixed-timestep loop, spatial grid, VirtualGeo v2, continental terrain,
 * hydrology, road/rail networks, bridges/tunnels, GLES 3.0 TBDR rendering, Slate HUD, and frame pacing
 * run in C++.
 */
object GwtsNativeEngine {
    val isNativeLoaded: Boolean = try {
        System.loadLibrary("gwts_engine")
        true
    } catch (_: UnsatisfiedLinkError) {
        false
    }

    @JvmStatic external fun nativeCreate(): Long
    @JvmStatic external fun nativeDestroy(handle: Long)
    @JvmStatic external fun nativeBeginAsyncWorldInit(
        handle: Long,
        totalRamMb: Long,
        assetManager: AssetManager
    )
    @JvmStatic external fun nativeOnSurfaceCreated(
        handle: Long,
        rendererName: String,
        totalRamMb: Long,
        assetManager: AssetManager
    )
    @JvmStatic external fun nativeOnSurfaceChanged(handle: Long, width: Int, height: Int)
    @JvmStatic external fun nativeOnDrawFrame(handle: Long, thermalHeadroom: Float)
    @JvmStatic external fun nativeOnPause(handle: Long)
    @JvmStatic external fun nativeOnResume(handle: Long)
    @JvmStatic external fun nativePushInput(
        handle: Long,
        type: Int,
        arg0: Double,
        arg1: Double,
        arg2: Double,
        intArg: Int
    ): Boolean

    @JvmStatic external fun nativeReadTelemetry(
        handle: Long,
        outFloats: FloatArray,
        outDoubles: DoubleArray,
        outInts: IntArray,
        outStrings: Array<String?>
    )

    @JvmStatic external fun nativeSampleTerrainHeight(handle: Long, x: Double, z: Double): Double

    @JvmStatic external fun nativeCreateRenderer(
        bridge: EngineBridge,
        totalRamMb: Long,
        assetManager: AssetManager
    ): Long
    @JvmStatic external fun nativeDestroyRenderer(rendererHandle: Long)
    @JvmStatic external fun nativeOnNativeSurfaceCreated(rendererHandle: Long, surface: android.view.Surface)
    @JvmStatic external fun nativeOnNativeSurfaceChanged(
        rendererHandle: Long,
        surface: android.view.Surface,
        width: Int,
        height: Int
    )
    @JvmStatic external fun nativeOnNativeSurfaceDestroyed(rendererHandle: Long)
    @JvmStatic external fun nativeOnRendererPause(rendererHandle: Long)
    @JvmStatic external fun nativeOnRendererResume(rendererHandle: Long)
    @JvmStatic external fun nativeSetThermalHeadroom(rendererHandle: Long, headroom: Float)
    @JvmStatic external fun nativeSetSplashRgba(
        rendererHandle: Long,
        rgbaBytes: ByteArray,
        width: Int,
        height: Int
    )
    @JvmStatic external fun nativeSetFontAtlasRgba(
        rendererHandle: Long,
        rgbaBytes: ByteArray,
        width: Int,
        height: Int,
        advances: FloatArray
    )
    @JvmStatic external fun nativeApplyCareerJson(rendererHandle: Long, json: String)
    @JvmStatic external fun nativeSetAuthState(
        rendererHandle: Long,
        signedIn: Boolean,
        uid: String,
        displayName: String,
        hasSave: Boolean
    )
    @JvmStatic external fun nativeRequestCareerSnapshotJson(rendererHandle: Long): String
    @JvmStatic external fun nativePollCareerAction(engineHandle: Long): String

    fun buildTelemetrySnapshot(
        floats: FloatArray,
        doubles: DoubleArray,
        ints: IntArray,
        strings: Array<String?>
    ): TelemetrySnapshot {
        val fpsModes = TargetFpsMode.entries
        val passModes = CameraPassMode.entries
        return TelemetrySnapshot(
            fps = floats[0],
            p50Ms = floats[1],
            p95Ms = floats[2],
            p99Ms = floats[3],
            physicsMs = floats[4],
            cullMs = floats[5],
            renderCpuMs = floats[6],
            streamMs = floats[7],
            renderScale = floats[8],
            raycastProbeDistM = floats[9],
            groundY = floats[10],
            waterDepthM = floats[11],
            headingDeg = floats[12],
            speedKmh = floats[13],
            camWorldX = doubles[0],
            camWorldY = doubles[1],
            camWorldZ = doubles[2],
            targetFpsMode = fpsModes[ints[0].coerceIn(0, fpsModes.lastIndex)],
            effectiveFpsMode = fpsModes[ints[1].coerceIn(0, fpsModes.lastIndex)],
            drawCalls = ints[2],
            activeTriangles = ints[3],
            pssMb = ints[4],
            originTileX = ints[5],
            originTileZ = ints[6],
            activeFullCells = ints[7],
            activeHlodCells = ints[8],
            thermalThrottled = ints[9] != 0,
            cameraPassMode = passModes[ints[10].coerceIn(0, passModes.lastIndex)],
            lod0Count = ints[11],
            lod1Count = ints[12],
            lod2Count = ints[13],
            lod3Count = ints[14],
            coneCulledCount = ints[15],
            frustumCulledCount = ints[16],
            isPaused = ints[17] != 0,
            surfaceName = strings[0] ?: "ASPHALT_DRY",
            regionName = strings[1] ?: "Metro Central",
            qualityTierLabel = strings[2] ?: "Native C++20 Mali-G57 60FPS",
            heapAllocsPerFrame = 0
        )
    }
}
