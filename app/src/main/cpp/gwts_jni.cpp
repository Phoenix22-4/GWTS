#include "gwts_rhi_gles3.hpp"
#include <android/asset_manager.h>
#include <android/asset_manager_jni.h>
#include <jni.h>
#include <string>
#include <vector>

extern "C" {

JNIEXPORT jlong JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeCreate(JNIEnv*, jclass) {
    return reinterpret_cast<jlong>(new gwts::GwtsNativeEngine());
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeDestroy(JNIEnv*, jclass, jlong handle) {
    delete reinterpret_cast<gwts::GwtsNativeEngine*>(handle);
}

static std::vector<uint8_t> readDemAssetBytes(JNIEnv* env, jobject assetManager) {
    std::vector<uint8_t> demBytes;
    if (assetManager != nullptr) {
        AAssetManager* mgr = AAssetManager_fromJava(env, assetManager);
        if (mgr != nullptr) {
            AAsset* asset = AAssetManager_open(mgr, "europe_dem_20km.gwtdem", AASSET_MODE_BUFFER);
            if (asset != nullptr) {
                const off_t len = AAsset_getLength(asset);
                if (len > 0) {
                    demBytes.resize(static_cast<size_t>(len));
                    AAsset_read(asset, demBytes.data(), static_cast<size_t>(len));
                }
                AAsset_close(asset);
            }
        }
    }
    return demBytes;
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeBeginAsyncWorldInit(JNIEnv* env, jclass, jlong handle,
                                                                            jlong totalRamMb, jobject assetManager) {
    auto* engine = reinterpret_cast<gwts::GwtsNativeEngine*>(handle);
    if (!engine) return;
    std::vector<uint8_t> demBytes = readDemAssetBytes(env, assetManager);
    engine->beginAsyncWorldInit(static_cast<int64_t>(totalRamMb), std::move(demBytes));
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeOnSurfaceCreated(JNIEnv* env, jclass, jlong handle,
                                                                      jstring rendererName, jlong totalRamMb,
                                                                      jobject assetManager) {
    auto* engine = reinterpret_cast<gwts::GwtsNativeEngine*>(handle);
    if (!engine) return;
    const char* raw = rendererName ? env->GetStringUTFChars(rendererName, nullptr) : "Mali-G57";
    std::string name(raw ? raw : "Mali-G57");
    if (rendererName && raw) env->ReleaseStringUTFChars(rendererName, raw);

    if (!engine->hasStartedAsyncWorldInit()) {
        std::vector<uint8_t> demBytes = readDemAssetBytes(env, assetManager);
        engine->beginAsyncWorldInit(static_cast<int64_t>(totalRamMb), std::move(demBytes));
    }
    engine->onSurfaceCreated(name, static_cast<int64_t>(totalRamMb), nullptr, 0);
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeOnSurfaceChanged(JNIEnv*, jclass, jlong handle, jint width, jint height) {
    auto* engine = reinterpret_cast<gwts::GwtsNativeEngine*>(handle);
    if (engine) engine->onSurfaceChanged(width, height);
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeOnDrawFrame(JNIEnv*, jclass, jlong handle, jfloat thermalHeadroom) {
    auto* engine = reinterpret_cast<gwts::GwtsNativeEngine*>(handle);
    if (engine) engine->onDrawFrame(thermalHeadroom);
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeOnPause(JNIEnv*, jclass, jlong handle) {
    auto* engine = reinterpret_cast<gwts::GwtsNativeEngine*>(handle);
    if (engine) engine->onHostPause();
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeOnResume(JNIEnv*, jclass, jlong handle) {
    auto* engine = reinterpret_cast<gwts::GwtsNativeEngine*>(handle);
    if (engine) engine->onHostResume();
}

JNIEXPORT jboolean JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativePushInput(JNIEnv*, jclass, jlong handle,
                                                              jint type, jdouble arg0, jdouble arg1, jdouble arg2, jint intArg) {
    auto* engine = reinterpret_cast<gwts::GwtsNativeEngine*>(handle);
    if (!engine) return JNI_FALSE;
    return engine->pushInput(type, arg0, arg1, arg2, intArg) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeReadTelemetry(JNIEnv* env, jclass, jlong handle,
                                                                  jfloatArray outFloats, jdoubleArray outDoubles, jintArray outInts,
                                                                  jobjectArray outStrings) {
    auto* engine = reinterpret_cast<gwts::GwtsNativeEngine*>(handle);
    if (!engine) return;
    const gwts::NativeTelemetrySnapshot t = engine->readTelemetry();

    const float floats[13] = {
        t.fps, t.p50Ms, t.p95Ms, t.p99Ms,
        t.physicsMs, t.cullMs, t.renderCpuMs, t.streamMs,
        t.renderScale, t.raycastProbeDistM, t.groundY, t.waterDepthM,
        t.headingDeg
    };
    const float speedF = t.speedKmh;
    env->SetFloatArrayRegion(outFloats, 0, 13, floats);
    env->SetFloatArrayRegion(outFloats, 13, 1, &speedF);

    const double doubles[3] = { t.camWorldX, t.camWorldY, t.camWorldZ };
    env->SetDoubleArrayRegion(outDoubles, 0, 3, doubles);

    const int32_t ints[17] = {
        t.targetFpsMode, t.effectiveFpsMode, t.drawCalls, t.activeTriangles,
        t.pssMb, t.originTileX, t.originTileZ, t.activeFullCells,
        t.activeHlodCells, t.thermalThrottled ? 1 : 0, t.cameraPassMode,
        t.lod0Count, t.lod1Count, t.lod2Count, t.lod3Count,
        t.coneCulledCount, t.frustumCulledCount
    };
    const int32_t pausedI = t.isPaused ? 1 : 0;
    env->SetIntArrayRegion(outInts, 0, 17, ints);
    env->SetIntArrayRegion(outInts, 17, 1, &pausedI);

    if (outStrings && env->GetArrayLength(outStrings) >= 3) {
        env->SetObjectArrayElement(outStrings, 0, env->NewStringUTF(t.surfaceName));
        env->SetObjectArrayElement(outStrings, 1, env->NewStringUTF(t.regionName));
        env->SetObjectArrayElement(outStrings, 2, env->NewStringUTF(t.qualityTierLabel));
    }
}

JNIEXPORT jdouble JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeSampleTerrainHeight(JNIEnv*, jclass, jlong handle, jdouble x, jdouble z) {
    auto* engine = reinterpret_cast<gwts::GwtsNativeEngine*>(handle);
    return engine ? engine->world().sampleTerrainHeight(x, z) : 0.0;
}

} // extern "C"
