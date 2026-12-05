#include "gwts_renderer.hpp"
#include <GLES3/gl3.h>
#include <android/log.h>
#include <dlfcn.h>
#include <string>

#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, "GWTS_CPP_RENDER", __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "GWTS_CPP_RENDER", __VA_ARGS__)

namespace gwts {

namespace {
using SetFrameRateFn = int32_t (*)(ANativeWindow*, float, int8_t);
} // namespace

GwtsEglRenderer::GwtsEglRenderer(JavaVM* jvm, jobject bridgeGlobalRef, jmethodID drainInputMethod,
                                 int64_t totalRamMb, std::vector<uint8_t> demBytes)
    : jvm_(jvm),
      bridgeGlobalRef_(bridgeGlobalRef),
      drainInputMethod_(drainInputMethod),
      totalRamMb_(totalRamMb) {
    engine_.beginAsyncWorldInit(totalRamMb_, std::move(demBytes));
    renderThread_ = std::thread(&GwtsEglRenderer::renderLoop, this);
}

GwtsEglRenderer::~GwtsEglRenderer() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopRequested_ = true;
        surfaceDestroyRequested_ = true;
        cv_.notify_all();
    }
    if (renderThread_.joinable()) {
        renderThread_.join();
    }
    if (jvm_ && bridgeGlobalRef_) {
        JNIEnv* env = nullptr;
        bool attached = false;
        if (jvm_->GetEnv(reinterpret_cast<void**>(&env), JNI_VERSION_1_6) == JNI_EDETACHED) {
            if (jvm_->AttachCurrentThread(&env, nullptr) == JNI_OK) {
                attached = true;
            }
        }
        if (env) {
            env->DeleteGlobalRef(bridgeGlobalRef_);
            bridgeGlobalRef_ = nullptr;
        }
        if (attached) {
            jvm_->DetachCurrentThread();
        }
    }
}

void GwtsEglRenderer::onNativeSurfaceCreated(ANativeWindow* window) {
    if (!window) return;
    ANativeWindow_acquire(window);
    std::lock_guard<std::mutex> lock(mutex_);
    if (pendingWindow_ && pendingWindow_ != window) {
        ANativeWindow_release(pendingWindow_);
    }
    pendingWindow_ = window;
    pendingWidth_ = std::max(1, ANativeWindow_getWidth(window));
    pendingHeight_ = std::max(1, ANativeWindow_getHeight(window));
    surfaceCreatePending_ = true;
    surfaceSizeDirty_ = true;
    surfaceDestroyRequested_ = false;
    cv_.notify_all();
}

void GwtsEglRenderer::onNativeSurfaceChanged(ANativeWindow* window, int width, int height) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (window && window != activeWindow_ && window != pendingWindow_) {
        ANativeWindow_acquire(window);
        if (pendingWindow_) ANativeWindow_release(pendingWindow_);
        pendingWindow_ = window;
        surfaceCreatePending_ = true;
    }
    pendingWidth_ = std::max(1, width);
    pendingHeight_ = std::max(1, height);
    surfaceSizeDirty_ = true;
    surfaceDestroyRequested_ = false;
    cv_.notify_all();
}

void GwtsEglRenderer::onNativeSurfaceDestroyed() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (pendingWindow_) {
        ANativeWindow_release(pendingWindow_);
        pendingWindow_ = nullptr;
    }
    surfaceCreatePending_ = false;
    if (activeWindow_ != nullptr || eglSurface_ != EGL_NO_SURFACE) {
        surfaceDestroyRequested_ = true;
        cv_.notify_all();
        cvSurfaceDestroyed_.wait(lock, [this]() {
            return !surfaceDestroyRequested_ || stopRequested_;
        });
    }
}

void GwtsEglRenderer::onHostPause() {
    std::lock_guard<std::mutex> lock(mutex_);
    paused_ = true;
    engine_.onHostPause();
    cv_.notify_all();
}

void GwtsEglRenderer::onHostResume() {
    std::lock_guard<std::mutex> lock(mutex_);
    paused_ = false;
    engine_.onHostResume();
    cv_.notify_all();
}

void GwtsEglRenderer::setThermalHeadroom(float headroom) {
    thermalHeadroom_.store(headroom, std::memory_order_relaxed);
}

bool GwtsEglRenderer::initEglDisplayAndContext() {
    if (eglDisplay_ == EGL_NO_DISPLAY) {
        eglDisplay_ = eglGetDisplay(EGL_DEFAULT_DISPLAY);
        if (eglDisplay_ == EGL_NO_DISPLAY) {
            LOGE("eglGetDisplay failed");
            return false;
        }
        EGLint major = 0, minor = 0;
        if (!eglInitialize(eglDisplay_, &major, &minor)) {
            LOGE("eglInitialize failed");
            eglDisplay_ = EGL_NO_DISPLAY;
            return false;
        }
    }

    if (!eglConfig_) {
        const EGLint attribsEs3[] = {
            EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
            EGL_SURFACE_TYPE, EGL_WINDOW_BIT,
            EGL_RED_SIZE, 8,
            EGL_GREEN_SIZE, 8,
            EGL_BLUE_SIZE, 8,
            EGL_ALPHA_SIZE, 8,
            EGL_DEPTH_SIZE, 24,
            EGL_NONE
        };
        EGLint numConfigs = 0;
        eglChooseConfig(eglDisplay_, attribsEs3, &eglConfig_, 1, &numConfigs);
        if (numConfigs <= 0) {
            const EGLint attribsFallback[] = {
                EGL_RENDERABLE_TYPE, EGL_OPENGL_ES2_BIT,
                EGL_SURFACE_TYPE, EGL_WINDOW_BIT,
                EGL_RED_SIZE, 8,
                EGL_GREEN_SIZE, 8,
                EGL_BLUE_SIZE, 8,
                EGL_DEPTH_SIZE, 16,
                EGL_NONE
            };
            eglChooseConfig(eglDisplay_, attribsFallback, &eglConfig_, 1, &numConfigs);
        }
        if (numConfigs <= 0 || !eglConfig_) {
            LOGE("eglChooseConfig failed");
            return false;
        }
    }

    if (eglContext_ == EGL_NO_CONTEXT) {
        const EGLint ctxAttribs[] = {
            EGL_CONTEXT_CLIENT_VERSION, 3,
            EGL_NONE
        };
        eglContext_ = eglCreateContext(eglDisplay_, eglConfig_, EGL_NO_CONTEXT, ctxAttribs);
        if (eglContext_ == EGL_NO_CONTEXT) {
            LOGE("eglCreateContext ES3 failed: 0x%x", eglGetError());
            return false;
        }
    }
    return true;
}

bool GwtsEglRenderer::createEglSurfaceForWindow(ANativeWindow* win) {
    if (!win || !initEglDisplayAndContext()) return false;
    destroyEglSurface();

    EGLint format = 0;
    eglGetConfigAttrib(eglDisplay_, eglConfig_, EGL_NATIVE_VISUAL_ID, &format);
    ANativeWindow_setBuffersGeometry(win, 0, 0, format);

    eglSurface_ = eglCreateWindowSurface(eglDisplay_, eglConfig_, win, nullptr);
    if (eglSurface_ == EGL_NO_SURFACE) {
        LOGE("eglCreateWindowSurface failed: 0x%x", eglGetError());
        return false;
    }
    if (!eglMakeCurrent(eglDisplay_, eglSurface_, eglSurface_, eglContext_)) {
        LOGE("eglMakeCurrent failed: 0x%x", eglGetError());
        destroyEglSurface();
        return false;
    }
    eglSwapInterval(eglDisplay_, 1);
    activeWindow_ = win;

    if (!glInitialized_) {
        const char* rawRenderer = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
        std::string rendererStr = rawRenderer ? rawRenderer : "Mali-G57";
        engine_.onSurfaceCreated(rendererStr, totalRamMb_, nullptr, 0);
        glInitialized_ = true;
    }
    applyNativeFrameRate(activeWindow_, lastAppliedHz_);
    return true;
}

void GwtsEglRenderer::destroyEglSurface() {
    if (eglDisplay_ != EGL_NO_DISPLAY) {
        eglMakeCurrent(eglDisplay_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (eglSurface_ != EGL_NO_SURFACE) {
            eglDestroySurface(eglDisplay_, eglSurface_);
            eglSurface_ = EGL_NO_SURFACE;
        }
    }
    if (activeWindow_) {
        ANativeWindow_release(activeWindow_);
        activeWindow_ = nullptr;
    }
}

void GwtsEglRenderer::destroyEglContextAndDisplay() {
    destroyEglSurface();
    if (eglDisplay_ != EGL_NO_DISPLAY) {
        if (eglContext_ != EGL_NO_CONTEXT) {
            eglDestroyContext(eglDisplay_, eglContext_);
            eglContext_ = EGL_NO_CONTEXT;
        }
        eglTerminate(eglDisplay_);
        eglDisplay_ = EGL_NO_DISPLAY;
    }
    eglConfig_ = nullptr;
    glInitialized_ = false;
}

void GwtsEglRenderer::applyNativeFrameRate(ANativeWindow* win, float hz) {
    if (!win) return;
    static SetFrameRateFn setRateFn = reinterpret_cast<SetFrameRateFn>(
        dlsym(RTLD_DEFAULT, "ANativeWindow_setFrameRate"));
    if (setRateFn) {
        setRateFn(win, hz, 1 /* ANATIVEWINDOW_FRAME_RATE_COMPATIBILITY_FIXED_SOURCE */);
    }
}

void GwtsEglRenderer::renderLoop() {
    JNIEnv* jniEnv = nullptr;
    bool jniAttached = false;
    if (jvm_) {
        if (jvm_->GetEnv(reinterpret_cast<void**>(&jniEnv), JNI_VERSION_1_6) == JNI_EDETACHED) {
            if (jvm_->AttachCurrentThread(&jniEnv, nullptr) == JNI_OK) {
                jniAttached = true;
            }
        }
    }

    uint64_t frameCounter = 0;

    while (true) {
        ANativeWindow* newWindow = nullptr;
        int32_t targetW = 0, targetH = 0;
        bool needSizeUpdate = false;
        bool needDestroySurface = false;

        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [this]() {
                return stopRequested_ ||
                       surfaceDestroyRequested_ ||
                       surfaceCreatePending_ ||
                       (!paused_ && eglSurface_ != EGL_NO_SURFACE);
            });

            if (stopRequested_) {
                if (pendingWindow_) {
                    ANativeWindow_release(pendingWindow_);
                    pendingWindow_ = nullptr;
                }
                surfaceDestroyRequested_ = false;
                cvSurfaceDestroyed_.notify_all();
                break;
            }

            if (surfaceDestroyRequested_) {
                needDestroySurface = true;
            } else if (surfaceCreatePending_ && pendingWindow_) {
                newWindow = pendingWindow_;
                pendingWindow_ = nullptr; // transfer ownership to activeWindow_
                surfaceCreatePending_ = false;
                targetW = pendingWidth_;
                targetH = pendingHeight_;
                needSizeUpdate = true;
            } else if (surfaceSizeDirty_) {
                targetW = pendingWidth_;
                targetH = pendingHeight_;
                surfaceSizeDirty_ = false;
                needSizeUpdate = true;
            }
        }

        if (needDestroySurface) {
            destroyEglSurface();
            std::lock_guard<std::mutex> lock(mutex_);
            surfaceDestroyRequested_ = false;
            cvSurfaceDestroyed_.notify_all();
            continue;
        }

        if (newWindow) {
            if (!createEglSurfaceForWindow(newWindow)) {
                ANativeWindow_release(newWindow);
                std::this_thread::sleep_for(std::chrono::milliseconds(16));
                continue;
            }
        }

        if (eglSurface_ == EGL_NO_SURFACE) {
            continue;
        }

        if (needSizeUpdate && targetW > 0 && targetH > 0) {
            engine_.onSurfaceChanged(targetW, targetH);
        }

        bool isPausedNow = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            isPausedNow = paused_;
        }
        if (isPausedNow) {
            continue;
        }

        // Drain lock-free touch/sensor ring from EngineBridge on GL thread
        if (jniEnv && bridgeGlobalRef_ && drainInputMethod_) {
            jniEnv->CallVoidMethod(bridgeGlobalRef_, drainInputMethod_,
                                   static_cast<jlong>(reinterpret_cast<intptr_t>(&engine_)));
            if (jniEnv->ExceptionCheck()) {
                jniEnv->ExceptionClear();
            }
        }

        engine_.onDrawFrame(thermalHeadroom_.load(std::memory_order_relaxed));

        if (!eglSwapBuffers(eglDisplay_, eglSurface_)) {
            const EGLint err = eglGetError();
            if (err == EGL_BAD_SURFACE || err == EGL_CONTEXT_LOST) {
                LOGE("eglSwapBuffers error 0x%x, resetting surface", err);
                destroyEglSurface();
                if (err == EGL_CONTEXT_LOST) {
                    destroyEglContextAndDisplay();
                }
            }
        }

        frameCounter++;
        if (frameCounter == 1 || (frameCounter % 16 == 0)) {
            const NativeTelemetrySnapshot snap = engine_.readTelemetry();
            const float desiredHz = (snap.effectiveFpsMode == 0) ? 30.0f
                                  : (snap.effectiveFpsMode == 2 ? 120.0f : 60.0f);
            if (desiredHz != lastAppliedHz_) {
                lastAppliedHz_ = desiredHz;
                applyNativeFrameRate(activeWindow_, desiredHz);
            }
        }
    }

    destroyEglContextAndDisplay();
    if (jniAttached && jvm_) {
        jvm_->DetachCurrentThread();
    }
}

} // namespace gwts
