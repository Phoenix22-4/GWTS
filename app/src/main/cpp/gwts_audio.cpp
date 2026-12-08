#include "gwts_audio.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

#ifdef __ANDROID__
#include <SLES/OpenSLES.h>
#include <SLES/OpenSLES_Android.h>
#endif

namespace gwts {

namespace {
constexpr double kTwoPi = 6.28318530717958647692;
}

#ifdef __ANDROID__
struct GwtsAudioEngine::AndroidSlesImpl {
    SLObjectItf engineObj = nullptr;
    SLEngineItf engineItf = nullptr;
    SLObjectItf outputMixObj = nullptr;
    SLObjectItf playerObj = nullptr;
    SLPlayItf playerPlay = nullptr;
    SLAndroidSimpleBufferQueueItf playerBufferQueue = nullptr;
    int16_t buffers[2][GwtsAudioEngine::kBufferFrames * GwtsAudioEngine::kChannels]{};
    int32_t activeBuf = 0;
};

void GwtsAudioEngine::slesBufferCallback(void* bq, void* context) {
    (void)bq;
    auto* self = static_cast<GwtsAudioEngine*>(context);
    if (!self || !self->sles_) return;
    const int32_t idx = self->sles_->activeBuf;
    self->refillAndroidBuffer(idx);
    self->sles_->activeBuf = 1 - idx;
}

void GwtsAudioEngine::refillAndroidBuffer(int32_t bufIdx) {
    if (!sles_ || !sles_->playerBufferQueue) return;
    int16_t* dst = sles_->buffers[bufIdx];
    renderPcmFrames(dst, kBufferFrames);
    (*sles_->playerBufferQueue)->Enqueue(
        sles_->playerBufferQueue, dst,
        static_cast<SLuint32>(kBufferFrames * kChannels * sizeof(int16_t)));
}
#endif

GwtsAudioEngine::~GwtsAudioEngine() {
    shutdown();
}

bool GwtsAudioEngine::init() {
    if (initialized_.load(std::memory_order_acquire)) return true;

#ifdef __ANDROID__
    auto* impl = new AndroidSlesImpl();
    SLresult res = slCreateEngine(&impl->engineObj, 0, nullptr, 0, nullptr, nullptr);
    if (res != SL_RESULT_SUCCESS || !impl->engineObj) {
        delete impl;
        return false;
    }
    res = (*impl->engineObj)->Realize(impl->engineObj, SL_BOOLEAN_FALSE);
    if (res != SL_RESULT_SUCCESS) {
        (*impl->engineObj)->Destroy(impl->engineObj);
        delete impl;
        return false;
    }
    res = (*impl->engineObj)->GetInterface(impl->engineObj, SL_IID_ENGINE, &impl->engineItf);
    if (res != SL_RESULT_SUCCESS || !impl->engineItf) {
        (*impl->engineObj)->Destroy(impl->engineObj);
        delete impl;
        return false;
    }

    res = (*impl->engineItf)->CreateOutputMix(impl->engineItf, &impl->outputMixObj, 0, nullptr, nullptr);
    if (res != SL_RESULT_SUCCESS || !impl->outputMixObj) {
        (*impl->engineObj)->Destroy(impl->engineObj);
        delete impl;
        return false;
    }
    res = (*impl->outputMixObj)->Realize(impl->outputMixObj, SL_BOOLEAN_FALSE);
    if (res != SL_RESULT_SUCCESS) {
        (*impl->outputMixObj)->Destroy(impl->outputMixObj);
        (*impl->engineObj)->Destroy(impl->engineObj);
        delete impl;
        return false;
    }

    SLDataLocator_AndroidSimpleBufferQueue locBufq{SL_DATALOCATOR_ANDROIDSIMPLEBUFFERQUEUE, 2};
    SLDataFormat_PCM formatPcm{
        SL_DATAFORMAT_PCM,
        static_cast<SLuint32>(kChannels),
        SL_SAMPLINGRATE_44_1,
        SL_PCMSAMPLEFORMAT_FIXED_16,
        SL_PCMSAMPLEFORMAT_FIXED_16,
        SL_SPEAKER_FRONT_LEFT | SL_SPEAKER_FRONT_RIGHT,
        SL_BYTEORDER_LITTLEENDIAN
    };
    SLDataSource audioSrc{&locBufq, &formatPcm};

    SLDataLocator_OutputMix locOutmix{SL_DATALOCATOR_OUTPUTMIX, impl->outputMixObj};
    SLDataSink audioSnk{&locOutmix, nullptr};

    const SLInterfaceID ids[1] = {SL_IID_BUFFERQUEUE};
    const SLboolean req[1] = {SL_BOOLEAN_TRUE};
    res = (*impl->engineItf)->CreateAudioPlayer(
        impl->engineItf, &impl->playerObj, &audioSrc, &audioSnk, 1, ids, req);
    if (res != SL_RESULT_SUCCESS || !impl->playerObj) {
        (*impl->outputMixObj)->Destroy(impl->outputMixObj);
        (*impl->engineObj)->Destroy(impl->engineObj);
        delete impl;
        return false;
    }

    res = (*impl->playerObj)->Realize(impl->playerObj, SL_BOOLEAN_FALSE);
    if (res != SL_RESULT_SUCCESS) {
        (*impl->playerObj)->Destroy(impl->playerObj);
        (*impl->outputMixObj)->Destroy(impl->outputMixObj);
        (*impl->engineObj)->Destroy(impl->engineObj);
        delete impl;
        return false;
    }
    (*impl->playerObj)->GetInterface(impl->playerObj, SL_IID_PLAY, &impl->playerPlay);
    (*impl->playerObj)->GetInterface(impl->playerObj, SL_IID_BUFFERQUEUE, &impl->playerBufferQueue);
    if (!impl->playerPlay || !impl->playerBufferQueue) {
        (*impl->playerObj)->Destroy(impl->playerObj);
        (*impl->outputMixObj)->Destroy(impl->outputMixObj);
        (*impl->engineObj)->Destroy(impl->engineObj);
        delete impl;
        return false;
    }

    sles_ = impl;
    (*impl->playerBufferQueue)->RegisterCallback(
        impl->playerBufferQueue,
        reinterpret_cast<slAndroidSimpleBufferQueueCallback>(GwtsAudioEngine::slesBufferCallback),
        this);

    (*impl->playerPlay)->SetPlayState(impl->playerPlay, SL_PLAYSTATE_PLAYING);
    initialized_.store(true, std::memory_order_release);
    refillAndroidBuffer(0);
    refillAndroidBuffer(1);
    impl->activeBuf = 0;
#else
    initialized_.store(true, std::memory_order_release);
#endif
    return true;
}

void GwtsAudioEngine::shutdown() {
    initialized_.store(false, std::memory_order_release);
#ifdef __ANDROID__
    if (sles_) {
        if (sles_->playerPlay) {
            (*sles_->playerPlay)->SetPlayState(sles_->playerPlay, SL_PLAYSTATE_STOPPED);
        }
        if (sles_->playerObj) {
            (*sles_->playerObj)->Destroy(sles_->playerObj);
        }
        if (sles_->outputMixObj) {
            (*sles_->outputMixObj)->Destroy(sles_->outputMixObj);
        }
        if (sles_->engineObj) {
            (*sles_->engineObj)->Destroy(sles_->engineObj);
        }
        delete sles_;
        sles_ = nullptr;
    }
#endif
}

void GwtsAudioEngine::setPaused(bool paused) {
    paused_.store(paused, std::memory_order_release);
#ifdef __ANDROID__
    if (sles_ && sles_->playerPlay) {
        (*sles_->playerPlay)->SetPlayState(
            sles_->playerPlay, paused ? SL_PLAYSTATE_PAUSED : SL_PLAYSTATE_PLAYING);
    }
#endif
}

float GwtsAudioEngine::nextWhiteNoise() {
    rngState_ ^= rngState_ << 13;
    rngState_ ^= rngState_ >> 17;
    rngState_ ^= rngState_ << 5;
    return (static_cast<float>(rngState_ & 0xFFFFu) / 32767.5f) - 1.0f;
}

void GwtsAudioEngine::enqueueTransientLocked(int32_t kind, float durationSec, float gain, float pitchHz, SurfaceType surf) {
    TransientVoice& v = voices_[nextVoiceSlot_];
    nextVoiceSlot_ = (nextVoiceSlot_ + 1) & 7;
    v.kind = kind;
    v.ageSec = 0.0f;
    v.durationSec = durationSec;
    v.gain = gain;
    v.pitchHz = pitchHz;
    v.surface = surf;
}

void GwtsAudioEngine::updateState(const AudioTelemetryState& st) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    const bool brakeReleased = prevBrakeHeld_ && !st.brakeHeld &&
                               (st.vehicleClass == FleetVehicleClass::SEMI_TRUCK ||
                                st.vehicleClass == FleetVehicleClass::CITY_BUS ||
                                st.vehicleClass == FleetVehicleClass::RAIL_TRAIN);
    if (brakeReleased && st.inWorldActive && !st.onFoot) {
        enqueueTransientLocked(1, 0.28f, 0.42f, 2400.0f, st.groundSurface);
    }
    if (st.wipersMoving && !prevWipersMoving_ && st.inWorldActive && !st.onFoot) {
        enqueueTransientLocked(4, 0.14f, 0.14f, 420.0f, st.groundSurface);
    }
    prevBrakeHeld_ = st.brakeHeld;
    prevWipersMoving_ = st.wipersMoving;
    state_ = st;
}

void GwtsAudioEngine::triggerAirBrakeRelease(float intensity01) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    enqueueTransientLocked(1, 0.30f, std::clamp(intensity01, 0.1f, 1.0f) * 0.48f, 2500.0f, state_.groundSurface);
}

void GwtsAudioEngine::triggerGearShiftClunk(float intensity01) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    enqueueTransientLocked(2, 0.11f, std::clamp(intensity01, 0.1f, 1.0f) * 0.32f, 115.0f, state_.groundSurface);
}

void GwtsAudioEngine::triggerFootstep(SurfaceType surface, float intensity01, float pitchJitter) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    float baseHz = 120.0f;
    if (surface == SurfaceType::STEEL_DECK) baseHz = 210.0f;
    else if (surface == SurfaceType::GRAVEL || surface == SurfaceType::DIRT) baseHz = 165.0f;
    else if (surface == SurfaceType::GRASS) baseHz = 88.0f;
    else if (surface == SurfaceType::WATER) baseHz = 280.0f;
    enqueueTransientLocked(3, 0.12f, std::clamp(intensity01, 0.15f, 1.0f) * 0.36f,
                           baseHz * std::clamp(pitchJitter, 0.85f, 1.15f), surface);
}

void GwtsAudioEngine::triggerDoorLatch(bool open) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    enqueueTransientLocked(4, 0.16f, 0.24f, open ? 320.0f : 220.0f, state_.groundSurface);
}

void GwtsAudioEngine::triggerStarterCatch() {
    std::lock_guard<std::mutex> lock(stateMutex_);
    enqueueTransientLocked(5, 0.26f, 0.35f, 95.0f, state_.groundSurface);
}

void GwtsAudioEngine::triggerCrossingBell() {
    std::lock_guard<std::mutex> lock(stateMutex_);
    enqueueTransientLocked(6, 0.55f, 0.34f, 880.0f, state_.groundSurface);
}

void GwtsAudioEngine::triggerRadarShutter() {
    std::lock_guard<std::mutex> lock(stateMutex_);
    enqueueTransientLocked(7, 0.14f, 0.36f, 1650.0f, state_.groundSurface);
}

void GwtsAudioEngine::triggerAiHorn(bool shipFoghorn) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    enqueueTransientLocked(8, shipFoghorn ? 1.15f : 0.38f, shipFoghorn ? 0.32f : 0.28f,
                           shipFoghorn ? 112.0f : 295.0f, state_.groundSurface);
}

void GwtsAudioEngine::renderPcmFrames(int16_t* outStereoInterleaved, int32_t frameCount) {
    if (!outStereoInterleaved || frameCount <= 0) return;
    if (paused_.load(std::memory_order_acquire)) {
        std::memset(outStereoInterleaved, 0, static_cast<size_t>(frameCount * kChannels) * sizeof(int16_t));
        lastPeak01_.store(0.0f, std::memory_order_relaxed);
        return;
    }

    AudioTelemetryState st{};
    TransientVoice activeVoices[8]{};
    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        st = state_;
        for (int i = 0; i < 8; ++i) {
            activeVoices[i] = voices_[i];
            if (voices_[i].kind != 0) {
                voices_[i].ageSec += static_cast<float>(frameCount) / static_cast<float>(kSampleRateHz);
                if (voices_[i].ageSec >= voices_[i].durationSec) {
                    voices_[i].kind = 0;
                }
            }
        }
    }

    if (!st.inWorldActive || st.masterVolume <= 0.001f) {
        std::memset(outStereoInterleaved, 0, static_cast<size_t>(frameCount * kChannels) * sizeof(int16_t));
        lastPeak01_.store(0.0f, std::memory_order_relaxed);
        return;
    }

    constexpr double dt = 1.0 / static_cast<double>(kSampleRateHz);
    const double alphaSlow = dt * 16.0;
    float peakAbs = 0.0f;

    for (int32_t f = 0; f < frameCount; ++f) {
        const double targetRpm = st.engineRunning
            ? std::max(static_cast<double>(st.idleRpm), static_cast<double>(st.engineRpm))
            : (st.engineCranking ? 240.0 : 0.0);
        smoothRpm_ += (targetRpm - smoothRpm_) * alphaSlow;
        smoothThrottle_ += (static_cast<double>(st.throttle01) - smoothThrottle_) * alphaSlow;
        smoothLoad_ += (static_cast<double>(st.uphillLoad01) - smoothLoad_) * alphaSlow;
        smoothSpeed_ += (static_cast<double>(st.speedMps) - smoothSpeed_) * alphaSlow;

        const float wn = nextWhiteNoise();
        lpNoiseState_ += (static_cast<double>(wn) - lpNoiseState_) * 0.065;
        bpNoiseState_ += (static_cast<double>(wn) - lpNoiseState_ - bpNoiseState_) * 0.22;

        double mono = 0.0;
        double stereoSpread = 0.0;

        // 1. Engine / Propulsion Synthesis tailored per vehicle class + throttle + uphill climb strain
        if (!st.onFoot && (st.engineRunning || st.engineCranking || smoothRpm_ > 40.0)) {
            const double rpmFrac = std::clamp(
                (smoothRpm_ - st.idleRpm) / std::max(200.0, static_cast<double>(st.redlineRpm - st.idleRpm)),
                0.0, 1.0);
            const double loadFactor = std::clamp(0.32 + smoothThrottle_ * 0.48 + smoothLoad_ * 0.55, 0.20, 1.25);

            double fireHz = 36.0;
            double subMix = 0.45, h2Mix = 0.35, h3Mix = 0.20, gritMix = 0.14;
            bool dieselKnock = false;
            bool turbineWhine = false;

            switch (st.vehicleClass) {
                case FleetVehicleClass::SEMI_TRUCK:
                    // Big 16.4L Scania V8 firing at 4 events/rev -> 40..146 Hz + heavy sub rumble
                    fireHz = (smoothRpm_ / 60.0) * 4.0;
                    subMix = 0.62; h2Mix = 0.44; h3Mix = 0.28; gritMix = 0.24;
                    dieselKnock = true;
                    break;
                case FleetVehicleClass::CITY_BUS:
                    // Inline-6 11L diesel coach
                    fireHz = (smoothRpm_ / 60.0) * 3.0;
                    subMix = 0.52; h2Mix = 0.38; h3Mix = 0.22; gritMix = 0.18;
                    dieselKnock = true;
                    break;
                case FleetVehicleClass::DELIVERY_VAN:
                case FleetVehicleClass::MINIVAN:
                    // 4-cyl turbo diesel van
                    fireHz = (smoothRpm_ / 60.0) * 2.0;
                    subMix = 0.34; h2Mix = 0.42; h3Mix = 0.24; gritMix = 0.16;
                    dieselKnock = true;
                    break;
                case FleetVehicleClass::EXECUTIVE_SEDAN:
                    // Smooth twin-scroll petrol turbo
                    fireHz = (smoothRpm_ / 60.0) * 2.5;
                    subMix = 0.26; h2Mix = 0.38 + rpmFrac * 0.24; h3Mix = 0.22 + rpmFrac * 0.20; gritMix = 0.08;
                    break;
                case FleetVehicleClass::MOTORCYCLE:
                    // High-revving twin/inline sport tourer
                    fireHz = (smoothRpm_ / 60.0) * 2.0;
                    subMix = 0.22; h2Mix = 0.50; h3Mix = 0.38 + rpmFrac * 0.25; gritMix = 0.15;
                    break;
                case FleetVehicleClass::RAIL_TRAIN:
                    // Heavy prime-mover diesel + traction motor whine
                    fireHz = (smoothRpm_ / 60.0) * 4.0;
                    subMix = 0.68; h2Mix = 0.36; h3Mix = 0.18; gritMix = 0.20;
                    dieselKnock = true;
                    turbineWhine = true;
                    break;
                case FleetVehicleClass::FERRY_SHIP:
                    // Deep marine twin-diesel throb
                    fireHz = (smoothRpm_ / 60.0) * 3.0;
                    subMix = 0.78; h2Mix = 0.32; h3Mix = 0.15; gritMix = 0.14;
                    dieselKnock = true;
                    break;
                case FleetVehicleClass::AIRPLANE:
                    // Twin turboprop / regional jet compressor + blade pass
                    fireHz = 62.0 + rpmFrac * 78.0;
                    subMix = 0.42; h2Mix = 0.38; h3Mix = 0.26; gritMix = 0.18;
                    turbineWhine = true;
                    break;
                default:
                    fireHz = (smoothRpm_ / 60.0) * 3.0;
                    break;
            }

            if (st.engineCranking) {
                fireHz = 12.0 + 3.0 * std::sin(lfoPhase_ * 4.0);
            }

            phasePrimary_ = std::fmod(phasePrimary_ + fireHz * dt, 1.0);
            phaseSub_     = std::fmod(phaseSub_     + (fireHz * 0.5) * dt, 1.0);
            phaseHarm2_   = std::fmod(phaseHarm2_   + (fireHz * 2.0) * dt, 1.0);
            phaseHarm3_   = std::fmod(phaseHarm3_   + (fireHz * 3.0) * dt, 1.0);
            lfoPhase_     = std::fmod(lfoPhase_     + 4.5 * dt, 1.0);

            const double s1 = std::sin(phasePrimary_ * kTwoPi);
            const double sSub = std::sin(phaseSub_ * kTwoPi);
            const double s2 = std::sin(phaseHarm2_ * kTwoPi);
            const double s3 = std::sin(phaseHarm3_ * kTwoPi);

            // Asymmetric combustion pulse shape gives authentic diesel/petrol bark under load
            const double pulse = std::tanh((s1 + sSub * subMix + s2 * h2Mix + s3 * h3Mix) * (1.2 + loadFactor * 1.1));
            double engineSig = pulse * (0.28 + 0.34 * loadFactor);

            if (dieselKnock) {
                const double knockGate = std::max(0.0, s1) * (0.45 + 0.55 * smoothLoad_);
                engineSig += bpNoiseState_ * gritMix * knockGate * (0.65 + 0.35 * (1.0 - rpmFrac));
            } else {
                engineSig += bpNoiseState_ * gritMix * (0.35 + 0.65 * rpmFrac);
            }

            // Turbo / traction / turboprop whine
            if (st.turboBoost01 > 0.05f || turbineWhine) {
                const double tFreq = turbineWhine
                    ? (320.0 + std::min(1.0, smoothSpeed_ / 40.0) * 620.0 + rpmFrac * 240.0)
                    : (1150.0 + rpmFrac * 1450.0 + st.turboBoost01 * 550.0);
                phaseTurbo_ = std::fmod(phaseTurbo_ + tFreq * dt, 1.0);
                const double tGain = turbineWhine
                    ? (0.06 + 0.12 * std::clamp(smoothSpeed_ / 35.0, 0.0, 1.0))
                    : (0.055 * static_cast<double>(st.turboBoost01));
                engineSig += std::sin(phaseTurbo_ * kTwoPi) * tGain;
            }

            // Engine compression brake / retarder growl on overrun
            if (st.jakeBrakeActive || st.retarderActive) {
                const double jakeGain = st.jakeBrakeActive ? 0.18 : 0.12;
                engineSig += std::sin(phaseHarm3_ * kTwoPi) * jakeGain * (0.5 + 0.5 * std::sin(lfoPhase_ * 7.0 * kTwoPi));
            }

            const double engineGain = st.engineCranking ? 0.52 : (0.58 + 0.25 * rpmFrac);
            mono += engineSig * engineGain;
        }

        // 2. Tire Roll, Gravel Crunch, Wet Road Spray & Aerodynamic Wind
        if (!st.onFoot && smoothSpeed_ > 0.6) {
            const double spdNorm = std::clamp(smoothSpeed_ / 32.0, 0.0, 1.2);
            double tireGain = 0.08 * spdNorm;
            if (st.groundSurface == SurfaceType::DIRT || st.groundSurface == SurfaceType::GRAVEL ||
                st.groundSurface == SurfaceType::SOIL || st.groundSurface == SurfaceType::GRASS) {
                // Crunchy gravel rumble
                mono += bpNoiseState_ * (0.20 * spdNorm);
                mono += lpNoiseState_ * (0.14 * spdNorm);
            } else if (st.groundSurface == SurfaceType::ASPHALT_WET || st.rainIntensity > 0.15f) {
                // Wet tire hiss
                mono += (static_cast<double>(wn) - lpNoiseState_) * (0.12 * spdNorm);
                mono += lpNoiseState_ * tireGain;
            } else if (st.vehicleClass != FleetVehicleClass::FERRY_SHIP) {
                mono += lpNoiseState_ * tireGain;
            }
            // Wind rush above 40 km/h
            if (smoothSpeed_ > 11.0) {
                const double windFrac = std::clamp((smoothSpeed_ - 11.0) / 28.0, 0.0, 1.0);
                mono += lpNoiseState_ * (0.13 * windFrac);
            }
        }

        // 3. Rain ambience
        if (st.rainIntensity > 0.05f && !st.submerged) {
            mono += bpNoiseState_ * (0.065 * static_cast<double>(st.rainIntensity));
        }

        // 4. Vehicle Air / Dual-Tone Horn
        if (st.hornHeld && !st.onFoot) {
            double hFreqA = 320.0, hFreqB = 402.0;
            if (st.vehicleClass == FleetVehicleClass::SEMI_TRUCK || st.vehicleClass == FleetVehicleClass::RAIL_TRAIN) {
                hFreqA = 185.0; hFreqB = 233.0; // Deep European truck/loco twin air horn
            } else if (st.vehicleClass == FleetVehicleClass::FERRY_SHIP) {
                hFreqA = 110.0; hFreqB = 146.0; // Deep ship foghorn
            }
            phaseHornA_ = std::fmod(phaseHornA_ + hFreqA * dt, 1.0);
            phaseHornB_ = std::fmod(phaseHornB_ + hFreqB * dt, 1.0);
            const double hSig = std::tanh((std::sin(phaseHornA_ * kTwoPi) + std::sin(phaseHornB_ * kTwoPi)) * 1.6);
            mono += hSig * 0.28;
        }

        // 5. Low Air Pressure Dashboard Warning Chime
        if (st.lowAirWarning && !st.onFoot) {
            phaseBeep_ = std::fmod(phaseBeep_ + 1.8 * dt, 1.0);
            if (phaseBeep_ < 0.22) {
                mono += std::sin(phaseBeep_ * 1450.0 * kTwoPi) * 0.14;
            }
        }

        // 6. Pooled Transients (Air brake release, shift clunk, footsteps, door latch, starter catch)
        for (int i = 0; i < 8; ++i) {
            TransientVoice& v = activeVoices[i];
            if (v.kind == 0) continue;
            const float localT = v.ageSec + static_cast<float>(f * dt);
            if (localT >= v.durationSec) continue;
            const float u = localT / std::max(0.001f, v.durationSec);
            const float env = std::exp(-u * 5.2f) * (1.0f - u);
            if (v.kind == 1) {
                // Air brake release hiss
                mono += static_cast<double>(wn) * static_cast<double>(env * v.gain);
            } else if (v.kind == 2 || v.kind == 4) {
                // Metallic mechanical thud / latch
                const double thud = std::sin(localT * v.pitchHz * kTwoPi);
                mono += thud * static_cast<double>(env * v.gain);
            } else if (v.kind == 3) {
                // Ground-matched footstep impact + surface grit
                const double thump = std::sin(localT * v.pitchHz * kTwoPi * (1.0 - 0.35 * u));
                double grit = bpNoiseState_ * 0.65;
                if (v.surface == SurfaceType::WATER) grit = static_cast<double>(wn) * 1.1;
                else if (v.surface == SurfaceType::STEEL_DECK) grit = std::sin(localT * (v.pitchHz * 2.1f) * kTwoPi) * 0.55;
                mono += (thump * 0.72 + grit * 0.48) * static_cast<double>(env * v.gain);
                stereoSpread += ((f & 1) ? 0.02 : -0.02) * env;
            } else if (v.kind == 5) {
                // Diesel starter catch bark
                mono += std::tanh(std::sin(localT * v.pitchHz * kTwoPi) * 2.2) * static_cast<double>(env * v.gain);
            } else if (v.kind == 6) {
                // Railway crossing warning bell chime (metallic fundamental + overtone)
                const double chime = std::sin(localT * v.pitchHz * kTwoPi) * 0.65 +
                                     std::sin(localT * (v.pitchHz * 1.98) * kTwoPi) * 0.35;
                mono += chime * static_cast<double>(env * v.gain);
            } else if (v.kind == 7) {
                // Speed radar strobe camera shutter snap + alert chirp
                const double click = (u < 0.18f) ? static_cast<double>(wn) : std::sin(localT * v.pitchHz * kTwoPi) * 0.6;
                mono += click * static_cast<double>(env * v.gain);
            } else if (v.kind == 8) {
                // AI vehicle short warning horn / departure ship foghorn
                const double horn = std::tanh(
                    (std::sin(localT * v.pitchHz * kTwoPi) + std::sin(localT * (v.pitchHz * 1.25) * kTwoPi)) * 1.5);
                const float sustainEnv = (u < 0.78f) ? 1.0f : std::max(0.0f, (1.0f - u) / 0.22f);
                mono += horn * static_cast<double>(sustainEnv * v.gain);
            }
        }

        if (st.submerged) {
            mono = lpNoiseState_ * 0.15 + mono * 0.22;
        }

        const double gained = mono * static_cast<double>(st.masterVolume);
        const double l = std::tanh(gained + stereoSpread);
        const double r = std::tanh(gained - stereoSpread);
        const float absSample = static_cast<float>(std::max(std::abs(l), std::abs(r)));
        peakAbs = std::max(peakAbs, absSample);

        outStereoInterleaved[f * 2 + 0] = static_cast<int16_t>(std::clamp(l * 30000.0, -32767.0, 32767.0));
        outStereoInterleaved[f * 2 + 1] = static_cast<int16_t>(std::clamp(r * 30000.0, -32767.0, 32767.0));
    }

    lastPeak01_.store(peakAbs, std::memory_order_relaxed);
}

} // namespace gwts
