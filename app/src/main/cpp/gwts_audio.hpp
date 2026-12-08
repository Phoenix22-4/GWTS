#pragma once

#include "gwts_door_animator.hpp"
#include "gwts_vehicle_registry.hpp"
#include "gwts_world.hpp"
#include <atomic>
#include <cstdint>
#include <mutex>

namespace gwts {

struct AudioTelemetryState {
    FleetVehicleClass vehicleClass = FleetVehicleClass::SEMI_TRUCK;
    SurfaceType groundSurface = SurfaceType::ASPHALT_DRY;
    bool inWorldActive = false;
    bool onFoot = false;
    bool engineRunning = false;
    bool engineCranking = false;
    bool hornHeld = false;
    bool brakeHeld = false;
    bool retarderActive = false;
    bool jakeBrakeActive = false;
    bool lowAirWarning = false;
    bool wipersMoving = false;
    bool submerged = false;
    float engineRpm = 600.0f;
    float idleRpm = 600.0f;
    float redlineRpm = 2200.0f;
    float throttle01 = 0.0f;
    float turboBoost01 = 0.0f;
    float speedMps = 0.0f;
    float uphillLoad01 = 0.0f;
    float rainIntensity = 0.0f;
    float windSpeedMps = 0.0f;
    float masterVolume = 0.85f;
};

class GwtsAudioEngine {
public:
    static constexpr int32_t kSampleRateHz = 44100;
    static constexpr int32_t kBufferFrames = 1024;
    static constexpr int32_t kChannels = 2;

    GwtsAudioEngine() = default;
    ~GwtsAudioEngine();

    GwtsAudioEngine(const GwtsAudioEngine&) = delete;
    GwtsAudioEngine& operator=(const GwtsAudioEngine&) = delete;

    bool init();
    void shutdown();
    void setPaused(bool paused);

    void updateState(const AudioTelemetryState& st);
    void triggerAirBrakeRelease(float intensity01 = 1.0f);
    void triggerGearShiftClunk(float intensity01 = 0.7f);
    void triggerFootstep(SurfaceType surface, float intensity01, float pitchJitter = 1.0f);
    void triggerDoorLatch(bool open);
    void triggerStarterCatch();
    void triggerCrossingBell();
    void triggerRadarShutter();
    void triggerAiHorn(bool shipFoghorn = false);

    // Pure C++ stereo PCM synthesis (called by OpenSL ES buffer callback and unit tests)
    void renderPcmFrames(int16_t* outStereoInterleaved, int32_t frameCount);

    bool isInitialized() const { return initialized_.load(std::memory_order_acquire); }
    bool isPaused() const { return paused_.load(std::memory_order_acquire); }
    float lastPeakAmplitude() const { return lastPeak01_.load(std::memory_order_relaxed); }

private:
    struct TransientVoice {
        int32_t kind = 0; // 1=airBrake, 2=shiftClunk, 3=footstep, 4=doorLatch, 5=starterCatch, 6=bell, 7=radarShutter, 8=aiHorn
        float ageSec = 0.0f;
        float durationSec = 0.0f;
        float gain = 0.0f;
        float pitchHz = 180.0f;
        SurfaceType surface = SurfaceType::ASPHALT_DRY;
    };

    mutable std::mutex stateMutex_;
    AudioTelemetryState state_{};
    TransientVoice voices_[8]{};
    int32_t nextVoiceSlot_ = 0;

    std::atomic<bool> initialized_{false};
    std::atomic<bool> paused_{false};
    std::atomic<float> lastPeak01_{0.0f};

    double phasePrimary_ = 0.0;
    double phaseSub_ = 0.0;
    double phaseHarm2_ = 0.0;
    double phaseHarm3_ = 0.0;
    double phaseTurbo_ = 0.0;
    double phaseHornA_ = 0.0;
    double phaseHornB_ = 0.0;
    double phaseBeep_ = 0.0;
    double smoothRpm_ = 600.0;
    double smoothThrottle_ = 0.0;
    double smoothLoad_ = 0.0;
    double smoothSpeed_ = 0.0;
    double lfoPhase_ = 0.0;
    double lpNoiseState_ = 0.0;
    double bpNoiseState_ = 0.0;
    uint32_t rngState_ = 0x13579BDFu;
    bool prevBrakeHeld_ = false;
    bool prevWipersMoving_ = false;

    void enqueueTransientLocked(int32_t kind, float durationSec, float gain, float pitchHz, SurfaceType surf);
    float nextWhiteNoise();

#ifdef __ANDROID__
    struct AndroidSlesImpl;
    AndroidSlesImpl* sles_ = nullptr;
    void refillAndroidBuffer(int32_t bufIdx);
    static void slesBufferCallback(void* bq, void* context);
#endif
};

} // namespace gwts
