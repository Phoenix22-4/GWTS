#pragma once

#include "gwts_world.hpp"
#include <cstdint>

namespace gwts {

struct FootstepEvent {
    bool triggered = false;
    SurfaceType surface = SurfaceType::ASPHALT_DRY;
    float intensity01 = 0.0f;
    float pitchJitter = 1.0f;
    bool isLadderClank = false;
    bool isPuddleSplash = false;
    int32_t footIndex = 0; // 0 = left, 1 = right
};

class GwtsFootstepTracker {
public:
    static constexpr int32_t kMaxActiveVoices = 4;

    void reset();

    FootstepEvent update(double dtSec,
                         bool grounded,
                         bool isSliding,
                         float horizSpeedMps,
                         float verticalSpeedMps,
                         bool climbingLadder,
                         SurfaceType sampledSurface,
                         float wetness01);

    float stridePhase() const { return stridePhase_; }
    int32_t activeVoiceCount() const { return activeVoices_; }

private:
    float stridePhase_ = 0.0f;
    float voiceCooldowns_[kMaxActiveVoices]{};
    int32_t activeVoices_ = 0;
    uint32_t rng_ = 0x9E3779B9u;
};

} // namespace gwts
