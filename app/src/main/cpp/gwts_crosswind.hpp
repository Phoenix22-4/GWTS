#pragma once

#include "gwts_physics_rb.hpp"
#include "gwts_world.hpp"

namespace gwts {

struct CrosswindSample {
    float exposure = 0.0f;          // 0 inside tunnel/city canyon .. 1 on viaduct/Alpine pass
    Vec3d windVelocityMps{};
    Vec3d lateralForceWorldN{};
    Vec3d rollTorqueWorldNm{};
    double rollTorqueMagNm = 0.0;
    double recommendedCounterSteerRad = 0.0;
};

class CrosswindSystem {
public:
    static constexpr double kAirDensity = 1.225;
    static constexpr double kBoxTrailerSideAreaM2 = 42.0;
    static constexpr double kCoachBusSideAreaM2 = 34.0;
    static constexpr double kSedanSideAreaM2 = 6.0;
    static constexpr double kDefaultCoPHeightM = 2.2;

    static CrosswindSample evaluateAndApply(RigidBody& body,
                                            double sideProjectedAreaM2,
                                            double copOffsetAboveCogM,
                                            double baseWindX,
                                            double baseWindZ,
                                            float stormIntensity01,
                                            const GroundHit& groundHit,
                                            bool inCityCanyon,
                                            double simTimeSec,
                                            bool crosswindsEnabled = true);
};

} // namespace gwts
