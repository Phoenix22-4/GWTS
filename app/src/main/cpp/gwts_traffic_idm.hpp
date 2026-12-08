#pragma once

#include "gwts_intersections.hpp"
#include "gwts_traffic_mass.hpp"
#include <cstdint>
#include <vector>

namespace gwts {

struct PlayerHazardBox {
    bool active = false;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double yawRad = 0.0;
    double velX = 0.0;
    double velZ = 0.0;
    double halfLengthM = 3.2;
    double halfWidthM = 1.25;
};

struct IdmMetrics {
    int32_t emergencyBrakesTriggered = 0;
    int32_t aiHornPulses = 0;
    int32_t ring0RayCasts = 0;
};

class TrafficIdmSolver {
public:
    static constexpr double kMaxRayRangeM = 110.0;
    static constexpr double kStandstillGapM = 4.2; // Guarantees 3.5-5.0 m bumper gap at full stop

    IdmMetrics metrics{};

    void step(double dtSec,
              TrafficMassSoA& traffic,
              const ContinentalTerrainWorld& world,
              const IntersectionController& intersections,
              const PlayerHazardBox& playerHazard,
              float weatherHeadwaySec);

    // Exposes 5-ray forward fan hazard probe for testing & HUD debug inspection
    double castFiveRayFan(int32_t selfIdx,
                          const TrafficMassSoA& traffic,
                          const PlayerHazardBox& playerHazard,
                          double* outLeadVelAlong = nullptr,
                          bool* outIsPlayerHit = nullptr) const;

private:
    std::vector<double> circVehX_;
    std::vector<double> circVehZ_;
    std::vector<int32_t> nearbyScratch_;

    static double evalIdmAccel(double v, double v0, double sGap, double deltaV,
                               double aMax, double bComfort, double headwaySec);
};

} // namespace gwts
