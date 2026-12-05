#pragma once

#include "gwts_rhi_gles3.hpp"
#include <EGL/egl.h>
#include <android/asset_manager.h>
#include <android/native_window.h>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <jni.h>
#include <mutex>
#include <thread>
#include <vector>

namespace gwts {

/**
 * Pure C++ OpenGL ES 3.0 + EGL threaded renderer replacing any Kotlin GLSurfaceView.Renderer.
 * Manages ANativeWindow, EGLDisplay/Config/Context/Surface, lock-free input draining via JavaVM,
 * surface frame-rate pacing, and continuous simulation + render ticks on a dedicated C++ thread.
 */
class GwtsEglRenderer {
public:
    GwtsEglRenderer(JavaVM* jvm, jobject bridgeGlobalRef, jmethodID drainInputMethod,
                    int64_t totalRamMb, std::vector<uint8_t> demBytes);
    ~GwtsEglRenderer();

    GwtsEglRenderer(const GwtsEglRenderer&) = delete;
    GwtsEglRenderer& operator=(const GwtsEglRenderer&) = delete;

    void onNativeSurfaceCreated(ANativeWindow* window);
    void onNativeSurfaceChanged(ANativeWindow* window, int width, int height);
    void onNativeSurfaceDestroyed();

    void onHostPause();
    void onHostResume();
    void setThermalHeadroom(float headroom);

    GwtsNativeEngine& engine() noexcept { return engine_; }
    jlong engineHandle() const noexcept { return reinterpret_cast<jlong>(&engine_); }

private:
    void renderLoop();
    bool initEglDisplayAndContext();
    bool createEglSurfaceForWindow(ANativeWindow* win);
    void destroyEglSurface();
    void destroyEglContextAndDisplay();
    void applyNativeFrameRate(ANativeWindow* win, float hz);

    JavaVM* jvm_ = nullptr;
    jobject bridgeGlobalRef_ = nullptr;
    jmethodID drainInputMethod_ = nullptr;
    int64_t totalRamMb_ = 6144;

    GwtsNativeEngine engine_;

    std::mutex mutex_;
    std::condition_variable cv_;
    std::condition_variable cvSurfaceDestroyed_;

    ANativeWindow* pendingWindow_ = nullptr;
    ANativeWindow* activeWindow_ = nullptr;
    int32_t pendingWidth_ = 1280;
    int32_t pendingHeight_ = 720;
    bool surfaceSizeDirty_ = false;
    bool surfaceCreatePending_ = false;
    bool surfaceDestroyRequested_ = false;
    bool paused_ = false;
    bool stopRequested_ = false;
    std::atomic<float> thermalHeadroom_{0.5f};

    EGLDisplay eglDisplay_ = EGL_NO_DISPLAY;
    EGLConfig eglConfig_ = nullptr;
    EGLContext eglContext_ = EGL_NO_CONTEXT;
    EGLSurface eglSurface_ = EGL_NO_SURFACE;
    bool glInitialized_ = false;
    float lastAppliedHz_ = 60.0f;

    std::thread renderThread_;
};

} // namespace gwts
