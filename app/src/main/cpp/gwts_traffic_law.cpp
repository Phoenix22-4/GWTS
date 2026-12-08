#include "gwts_traffic_law.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace gwts {

void TrafficLawSystem::initFromWorld(const ContinentalTerrainWorld& world) {
    cameras.clear();
    finesIssuedCount = 0;
    totalFinesEur = 0;
    speedingFines = 0;
    redLightFines = 0;
    headlightFines = 0;
    collisionFines = 0;
    shutterPulseCount = 0;
    activeFlashTimerSec = 0.0f;
    bannerTimerSec = 0.0f;
    activeBannerText[0] = '\0';
    redLightCooldownSec_ = 0.0;
    headlightCooldownSec_ = 0.0;
    collisionCooldownSec_ = 0.0;
    lastRedJuncId_ = -1;

    const auto& segs = world.roadNetwork.segments;
    if (segs.empty()) return;

    // Place roadside speed radar gantries deterministically every ~1600 m along primary highways & city arterials
    double distAccum = 0.0;
    int32_t camId = 1;
    for (size_t i = 0; i < segs.size(); ++i) {
        const auto& s = segs[i];
        if (s.isTunnel || s.tier == RoadTier::RURAL_DIRT) continue;
        distAccum += s.lengthM;
        if (distAccum < 1450.0) continue;
        distAccum = 0.0;

        const auto& spec = roadTierSpec(s.tier);
        const double latOff = static_cast<double>(spec.halfWidthM) + 2.1;
        SpeedRadarCamera cam{};
        cam.cameraId = camId++;
        cam.x = 0.5 * (s.x0 + s.x1) + s.rightX * latOff;
        cam.y = 0.5 * (s.y0 + s.y1);
        cam.z = 0.5 * (s.z0 + s.z1) + s.rightZ * latOff;
        cam.yawRad = static_cast<float>(std::atan2(-s.dirZ, s.dirX));
        cam.speedLimitKmh = spec.speedLimitKmh;
        cameras.push_back(cam);
        if (cameras.size() >= 48) break;
    }
}

int32_t TrafficLawSystem::issueFine(TrafficOffenseKind kind, int32_t amountEur, const char* msg,
                                    int64_t* ioCareerBalanceEur) {
    if (!trafficOffensesEnabled) return 0;
    const int32_t fine = std::clamp(amountEur, 120, 450);
    finesIssuedCount++;
    totalFinesEur += fine;
    if (kind == TrafficOffenseKind::SPEEDING_RADAR) speedingFines++;
    else if (kind == TrafficOffenseKind::RED_LIGHT_RUN) redLightFines++;
    else if (kind == TrafficOffenseKind::NIGHT_NO_HEADLIGHTS) headlightFines++;
    else if (kind == TrafficOffenseKind::AT_FAULT_COLLISION) collisionFines++;

    if (ioCareerBalanceEur) {
        *ioCareerBalanceEur = std::max<int64_t>(0, *ioCareerBalanceEur - fine);
    }
    std::snprintf(activeBannerText, sizeof(activeBannerText), "%s (-EUR %d)", msg, fine);
    bannerTimerSec = 4.2f;
    return fine;
}

int32_t TrafficLawSystem::step(double dtSec,
                               double playerX, double playerY, double playerZ,
                               double playerFwdX, double playerFwdZ,
                               double playerSpeedMps,
                               bool playerInVehicle,
                               bool isPlaneOrShip,
                               bool playerHeadlightsOn,
                               bool nightOrFogRequiresLights,
                               const IntersectionController& intersections,
                               int64_t* ioCareerBalanceEur) {
    const double dt = std::clamp(dtSec, 0.001, 0.25);
    activeFlashTimerSec = std::max(0.0f, activeFlashTimerSec - static_cast<float>(dt));
    bannerTimerSec = std::max(0.0f, bannerTimerSec - static_cast<float>(dt));
    redLightCooldownSec_ = std::max(0.0, redLightCooldownSec_ - dt);
    headlightCooldownSec_ = std::max(0.0, headlightCooldownSec_ - dt);
    collisionCooldownSec_ = std::max(0.0, collisionCooldownSec_ - dt);

    for (auto& cam : cameras) {
        cam.flashTimerSec = std::max(0.0f, cam.flashTimerSec - static_cast<float>(dt));
        cam.cooldownSec = std::max(0.0f, cam.cooldownSec - static_cast<float>(dt));
    }

    if (!trafficOffensesEnabled || !playerInVehicle || isPlaneOrShip) {
        return 0;
    }

    int32_t chargedThisTick = 0;
    const double speedKmh = std::abs(playerSpeedMps) * 3.6;

    // 1. Speed Radar Gantry Detection (+6 km/h tolerance)
    for (auto& cam : cameras) {
        if (cam.cooldownSec > 0.0f) continue;
        if (std::abs(playerY - cam.y) > 6.0) continue;
        const double d = std::hypot(playerX - cam.x, playerZ - cam.z);
        if (d < 22.0 && speedKmh > static_cast<double>(cam.speedLimitKmh) + 6.0) {
            const double overKmh = speedKmh - static_cast<double>(cam.speedLimitKmh);
            const int32_t fine = (overKmh > 30.0) ? 380 : (overKmh > 15.0 ? 240 : 150);
            cam.flashTimerSec = 0.28f;
            cam.cooldownSec = 10.0f;
            activeFlashTimerSec = 0.28f;
            shutterPulseCount++;
            char msg[64];
            std::snprintf(msg, sizeof(msg), "SPEED CAMERA %.0f/%d KMH", speedKmh, cam.speedLimitKmh);
            chargedThisTick += issueFine(TrafficOffenseKind::SPEEDING_RADAR, fine, msg, ioCareerBalanceEur);
            break;
        }
    }

    // 2. Red-Light Line Violation
    if (redLightCooldownSec_ <= 0.0 && speedKmh > 12.0) {
        int32_t jId = -1;
        if (intersections.isPointInRedIntersection(playerX, playerZ, playerFwdX, playerFwdZ, &jId)) {
            if (jId != lastRedJuncId_ || redLightCooldownSec_ <= 0.0) {
                lastRedJuncId_ = jId;
                redLightCooldownSec_ = 8.0;
                activeFlashTimerSec = 0.28f;
                shutterPulseCount++;
                chargedThisTick += issueFine(TrafficOffenseKind::RED_LIGHT_RUN, 320,
                                             "RED LIGHT VIOLATION", ioCareerBalanceEur);
            }
        }
    }

    // 3. Night / Heavy Fog Headlights Off Enforcement
    if (nightOrFogRequiresLights && !playerHeadlightsOn && speedKmh > 18.0 && headlightCooldownSec_ <= 0.0) {
        headlightCooldownSec_ = 18.0;
        chargedThisTick += issueFine(TrafficOffenseKind::NIGHT_NO_HEADLIGHTS, 120,
                                     "HEADLIGHTS OFF AT NIGHT", ioCareerBalanceEur);
    }

    return chargedThisTick;
}

int32_t TrafficLawSystem::evaluateCollisionFault(double playerVelX, double playerVelZ,
                                                 double playerX, double playerZ,
                                                 double aiX, double aiZ,
                                                 double aiVelX, double aiVelZ,
                                                 int64_t* ioCareerBalanceEur) {
    if (!trafficOffensesEnabled || collisionCooldownSec_ > 0.0) return 0;
    const double pSpd = std::hypot(playerVelX, playerVelZ);
    const double aiSpd = std::hypot(aiVelX, aiVelZ);
    if (pSpd < 2.2) {
        // Stationary or creeping player is victim, never fined
        return 0;
    }
    const double toAiX = aiX - playerX;
    const double toAiZ = aiZ - playerZ;
    const double dist = std::max(0.1, std::hypot(toAiX, toAiZ));
    const double pApproach = (playerVelX * toAiX + playerVelZ * toAiZ) / dist;
    if (pApproach > 2.5 && pSpd >= aiSpd * 0.75) {
        collisionCooldownSec_ = 5.5;
        const int32_t fine = (pApproach > 12.0) ? 450 : 280;
        return issueFine(TrafficOffenseKind::AT_FAULT_COLLISION, fine,
                         "TRAFFIC COLLISION OFFENSE", ioCareerBalanceEur);
    }
    return 0;
}

} // namespace gwts
