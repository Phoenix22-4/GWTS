#include "gwts_footsteps.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void GwtsFootstepTracker::reset() {
    stridePhase_ = 0.0f;
    activeVoices_ = 0;
    for (float& c : voiceCooldowns_) c = 0.0f;
}

FootstepEvent GwtsFootstepTracker::update(double dtSec,
                                          bool grounded,
                                          bool isSliding,
                                          float horizSpeedMps,
                                          float verticalSpeedMps,
                                          bool climbingLadder,
                                          SurfaceType sampledSurface,
                                          float wetness01) {
    FootstepEvent ev{};
    const float dt = static_cast<float>(std::clamp(dtSec, 0.0, 0.1));

    // Decay pooled transient slots (capped at 4 simultaneous voices)
    activeVoices_ = 0;
    for (float& c : voiceCooldowns_) {
        if (c > 0.0f) {
            c = std::max(0.0f, c - dt);
            if (c > 0.0f) ++activeVoices_;
        }
    }

    const float ladderSpeed = climbingLadder ? std::abs(verticalSpeedMps) : 0.0f;
    const float activeSpeed = climbingLadder ? std::max(horizSpeedMps, ladderSpeed) : horizSpeedMps;

    // Strictly suppress footsteps when idle, airborne, or sliding down a steep slope
    if ((!grounded && !climbingLadder) || isSliding || activeSpeed <= 0.18f) {
        return ev;
    }

    const float cadenceHz = climbingLadder
        ? std::clamp(activeSpeed * 1.45f, 1.0f, 3.0f)
        : std::clamp(0.75f + activeSpeed * 0.36f, 0.8f, 3.2f);
    const float prevPhase = stridePhase_;
    float nextPhase = prevPhase + dt * cadenceHz;

    bool crossed0 = false;
    bool crossedHalf = false;
    if (nextPhase >= 1.0f) {
        nextPhase -= std::floor(nextPhase);
        crossed0 = true;
    } else if (prevPhase < 0.5f && nextPhase >= 0.5f) {
        crossedHalf = true;
    }
    stridePhase_ = nextPhase;

    if (!crossed0 && !crossedHalf) return ev;

    // Pooled voice cap enforcement (max 4 active footsteps)
    int32_t freeSlot = -1;
    for (int32_t i = 0; i < kMaxActiveVoices; ++i) {
        if (voiceCooldowns_[i] <= 0.0f) {
            freeSlot = i;
            break;
        }
    }
    if (freeSlot < 0) return ev;

    voiceCooldowns_[freeSlot] = 0.18f;
    ++activeVoices_;

    // Deterministic +/- 8% pitch variation [0.92 .. 1.08]
    rng_ ^= rng_ << 13;
    rng_ ^= rng_ >> 17;
    rng_ ^= rng_ << 5;
    const float unit = static_cast<float>(rng_ & 0xFFFFu) / 65535.0f;
    const float pitchJitter = 0.92f + unit * 0.16f;

    ev.triggered = true;
    ev.footIndex = crossed0 ? 0 : 1;
    ev.pitchJitter = pitchJitter;
    ev.isLadderClank = climbingLadder;
    ev.surface = climbingLadder ? SurfaceType::STEEL_DECK : sampledSurface;
    ev.isPuddleSplash = (!climbingLadder) &&
                        (wetness01 > 0.35f) &&
                        (sampledSurface == SurfaceType::ASPHALT_WET ||
                         sampledSurface == SurfaceType::GRASS ||
                         sampledSurface == SurfaceType::DIRT ||
                         sampledSurface == SurfaceType::WATER);
    ev.intensity01 = std::clamp(0.32f + (activeSpeed / 5.6f) * 0.58f, 0.30f, 0.95f);
    return ev;
}

} // namespace gwts
