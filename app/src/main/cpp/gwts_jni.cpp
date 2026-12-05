#include "gwts_rhi_gles3.hpp"
#include "gwts_renderer.hpp"
#include <android/asset_manager.h>
#include <android/asset_manager_jni.h>
#include <android/native_window_jni.h>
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

JNIEXPORT jlong JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeCreateRenderer(JNIEnv* env, jclass, jobject bridge,
                                                                   jlong totalRamMb, jobject assetManager) {
    JavaVM* jvm = nullptr;
    env->GetJavaVM(&jvm);

    jobject bridgeGlobal = nullptr;
    jmethodID drainMethod = nullptr;
    if (bridge != nullptr) {
        bridgeGlobal = env->NewGlobalRef(bridge);
        jclass bridgeCls = env->GetObjectClass(bridge);
        if (bridgeCls != nullptr) {
            drainMethod = env->GetMethodID(bridgeCls, "drainToNative", "(J)V");
            env->DeleteLocalRef(bridgeCls);
        }
    }

    std::vector<uint8_t> demBytes = readDemAssetBytes(env, assetManager);
    auto* renderer = new gwts::GwtsEglRenderer(
        jvm, bridgeGlobal, drainMethod, static_cast<int64_t>(totalRamMb), std::move(demBytes));
    return reinterpret_cast<jlong>(renderer);
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeDestroyRenderer(JNIEnv*, jclass, jlong rendererHandle) {
    delete reinterpret_cast<gwts::GwtsEglRenderer*>(rendererHandle);
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeOnNativeSurfaceCreated(JNIEnv* env, jclass,
                                                                             jlong rendererHandle, jobject surface) {
    auto* renderer = reinterpret_cast<gwts::GwtsEglRenderer*>(rendererHandle);
    if (!renderer || !surface) return;
    ANativeWindow* win = ANativeWindow_fromSurface(env, surface);
    if (win) {
        renderer->onNativeSurfaceCreated(win);
        ANativeWindow_release(win); // onNativeSurfaceCreated retains its own ref
    }
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeOnNativeSurfaceChanged(JNIEnv* env, jclass,
                                                                             jlong rendererHandle, jobject surface,
                                                                             jint width, jint height) {
    auto* renderer = reinterpret_cast<gwts::GwtsEglRenderer*>(rendererHandle);
    if (!renderer) return;
    ANativeWindow* win = surface ? ANativeWindow_fromSurface(env, surface) : nullptr;
    renderer->onNativeSurfaceChanged(win, width, height);
    if (win) {
        ANativeWindow_release(win);
    }
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeOnNativeSurfaceDestroyed(JNIEnv*, jclass, jlong rendererHandle) {
    auto* renderer = reinterpret_cast<gwts::GwtsEglRenderer*>(rendererHandle);
    if (renderer) renderer->onNativeSurfaceDestroyed();
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeOnRendererPause(JNIEnv*, jclass, jlong rendererHandle) {
    auto* renderer = reinterpret_cast<gwts::GwtsEglRenderer*>(rendererHandle);
    if (renderer) renderer->onHostPause();
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeOnRendererResume(JNIEnv*, jclass, jlong rendererHandle) {
    auto* renderer = reinterpret_cast<gwts::GwtsEglRenderer*>(rendererHandle);
    if (renderer) renderer->onHostResume();
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeSetThermalHeadroom(JNIEnv*, jclass, jlong rendererHandle, jfloat headroom) {
    auto* renderer = reinterpret_cast<gwts::GwtsEglRenderer*>(rendererHandle);
    if (renderer) renderer->setThermalHeadroom(headroom);
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeSetSplashRgba(JNIEnv* env, jclass,
                                                                   jlong rendererHandle,
                                                                   jbyteArray rgbaBytes,
                                                                   jint width, jint height) {
    auto* renderer = reinterpret_cast<gwts::GwtsEglRenderer*>(rendererHandle);
    if (!renderer || !rgbaBytes || width <= 0 || height <= 0) return;
    const jsize len = env->GetArrayLength(rgbaBytes);
    if (len < width * height * 4) return;
    std::vector<uint8_t> buf(static_cast<size_t>(len));
    env->GetByteArrayRegion(rgbaBytes, 0, len, reinterpret_cast<jbyte*>(buf.data()));
    renderer->engine().stageSplashRgba(std::move(buf), width, height);
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeSetFontAtlasRgba(JNIEnv* env, jclass,
                                                                      jlong rendererHandle,
                                                                      jbyteArray rgbaBytes,
                                                                      jint width, jint height,
                                                                      jfloatArray advances) {
    auto* renderer = reinterpret_cast<gwts::GwtsEglRenderer*>(rendererHandle);
    if (!renderer || !rgbaBytes || !advances || width <= 0 || height <= 0) return;
    const jsize len = env->GetArrayLength(rgbaBytes);
    if (len < width * height * 4) return;
    std::vector<uint8_t> buf(static_cast<size_t>(len));
    env->GetByteArrayRegion(rgbaBytes, 0, len, reinterpret_cast<jbyte*>(buf.data()));

    const jsize advLen = env->GetArrayLength(advances);
    std::vector<float> advBuf(static_cast<size_t>(std::max<jsize>(advLen, 1)), 0.60f);
    if (advLen > 0) {
        env->GetFloatArrayRegion(advances, 0, advLen, advBuf.data());
    }
    renderer->engine().stageFontAtlasRgba(std::move(buf), width, height, advBuf.data(), advLen);
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeApplyCareerJson(JNIEnv* env, jclass,
                                                                     jlong rendererHandle,
                                                                     jstring json) {
    auto* renderer = reinterpret_cast<gwts::GwtsEglRenderer*>(rendererHandle);
    if (!renderer || !json) return;
    const char* raw = env->GetStringUTFChars(json, nullptr);
    if (raw) {
        renderer->engine().stageCareerJson(std::string(raw));
        env->ReleaseStringUTFChars(json, raw);
    }
}

JNIEXPORT void JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeSetAuthState(JNIEnv* env, jclass,
                                                                  jlong rendererHandle,
                                                                  jboolean signedIn,
                                                                  jstring uid,
                                                                  jstring displayName,
                                                                  jboolean hasSave) {
    auto* renderer = reinterpret_cast<gwts::GwtsEglRenderer*>(rendererHandle);
    if (!renderer) return;
    std::string uidStr;
    if (uid) {
        const char* raw = env->GetStringUTFChars(uid, nullptr);
        if (raw) {
            uidStr = raw;
            env->ReleaseStringUTFChars(uid, raw);
        }
    }
    std::string nameStr;
    if (displayName) {
        const char* raw = env->GetStringUTFChars(displayName, nullptr);
        if (raw) {
            nameStr = raw;
            env->ReleaseStringUTFChars(displayName, raw);
        }
    }
    renderer->engine().stageAuthState(signedIn == JNI_TRUE, std::move(uidStr), std::move(nameStr), hasSave == JNI_TRUE);
}

JNIEXPORT jstring JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativeRequestCareerSnapshotJson(JNIEnv* env, jclass, jlong rendererHandle) {
    auto* renderer = reinterpret_cast<gwts::GwtsEglRenderer*>(rendererHandle);
    if (!renderer) return env->NewStringUTF("");
    const std::string json = renderer->engine().snapshotCareerJson();
    return env->NewStringUTF(json.c_str());
}

JNIEXPORT jstring JNICALL
Java_com_example_gwts_bridge_GwtsNativeEngine_nativePollCareerAction(JNIEnv* env, jclass, jlong engineHandle) {
    auto* engine = reinterpret_cast<gwts::GwtsNativeEngine*>(engineHandle);
    if (!engine) return env->NewStringUTF("");
    const std::string action = engine->pollCareerAction();
    return env->NewStringUTF(action.c_str());
}

} // extern "C"
