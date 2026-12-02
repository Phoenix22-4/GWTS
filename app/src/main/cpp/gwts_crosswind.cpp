#include "gwts_crosswind.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

CrosswindSample CrosswindSystem::evaluateAndApply(RigidBody& body,
                                                  double sideProjectedAreaM2,
                                                  double copOffsetAboveCogM,
                                                  double baseWindX,
                                                  double baseWindZ,
                                                  float stormIntensity01,
                                                  const GroundHit& groundHit,
                                                  bool inCityCanyon,
                                                  double simTimeSec,
                                                  bool crosswindsEnabled) {
    CrosswindSample out{};
    if (!crosswindsEnabled || groundHit.inTunnel) {
        out.exposure = 0.0f;
        return out;
    }

    // Terrain/structure wind exposure
    float expFactor = 0.25f;
    if (groundHit.onBridge || groundHit.onRunwayOrQuay) {
        expFactor = 1.0f;
    } else if (body.pos.y > 900.0) {
        expFactor = static_cast<float>(std::clamp(0.55 + (body.pos.y - 900.0) / 1400.0, 0.55, 1.0));
    } else if (inCityCanyon) {
        expFactor = 0.08f; // Sheltered inside concrete urban street corridors
    } else if (stormIntensity01 > 0.2f) {
        expFactor = 0.45f + 0.40f * stormIntensity01;
    }
    out.exposure = expFactor;

    // Analytical multi-octave gust wave
    const double gust = 1.0 + 0.35 * std::sin(simTimeSec * 0.85 + body.pos.x * 0.015) +
                        0.22 * std::cos(simTimeSec * 2.15 + body.pos.z * 0.022);
    const double stormScale = 1.0 + 1.15 * static_cast<double>(std::clamp(stormIntensity01, 0.0f, 1.0f));
    const double windX = baseWindX * gust * stormScale * expFactor;
    const double windZ = baseWindZ * gust * stormScale * expFactor;
    out.windVelocityMps = {windX, 0.0, windZ};

    const Vec3d fwd = body.orientation.rotate({1.0, 0.0, 0.0});
    const Vec3d rgt = body.orientation.rotate({0.0, 0.0, 1.0});
    const Vec3d up  = body.orientation.rotate({0.0, 1.0, 0.0});

    const Vec3d relWind{windX - body.vel.x, 0.0, windZ - body.vel.z};
    const double latWindSpeed = relWind.x * rgt.x + relWind.z * rgt.z;

    const double cdSide = (sideProjectedAreaM2 > 20.0) ? 1.15 : 0.75;
    const double latMag = 0.5 * kAirDensity * cdSide * sideProjectedAreaM2 * latWindSpeed * std::abs(latWindSpeed);

    out.lateralForceWorldN = {rgt.x * latMag, 0.0, rgt.z * latMag};

    // Apply at Center-of-Pressure (+2.2 m above CoG) creating realistic roll sway & counter-steer drift
    const Vec3d copWorld{
        body.pos.x + up.x * copOffsetAboveCogM,
        body.pos.y + up.y * copOffsetAboveCogM,
        body.pos.z + up.z * copOffsetAboveCogM
    };
    body.applyForceAtWorldPoint(out.lateralForceWorldN, copWorld);

    // Record exact roll torque magnitude `|r x F|` for telemetry & test assertions
    const Vec3d rCop{up.x * copOffsetAboveCogM, up.y * copOffsetAboveCogM, up.z * copOffsetAboveCogM};
    out.rollTorqueWorldNm = {
        rCop.y * out.lateralForceWorldN.z - rCop.z * out.lateralForceWorldN.y,
        rCop.z * out.lateralForceWorldN.x - rCop.x * out.lateralForceWorldN.z,
        rCop.x * out.lateralForceWorldN.y - rCop.y * out.lateralForceWorldN.x
    };
    out.rollTorqueMagNm = std::abs(out.rollTorqueWorldNm.x * fwd.x + out.rollTorqueWorldNm.z * fwd.z);

    // Approximate counter-steer correction angle proportional to lateral aerodynamic acceleration
    const double latAccel = latMag / std::max(500.0, body.mass);
    out.recommendedCounterSteerRad = std::clamp(-latAccel * 0.045, -0.25, 0.25);

    return out;
}

} // namespace gwts
