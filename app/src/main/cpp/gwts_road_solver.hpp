#pragma once

#include "gwts_world.hpp"
#include <vector>

namespace gwts {

class RoadIntersectionSolver {
public:
    static constexpr double kMinStreetJunctionSpacingM = 48.0;
    static constexpr double kMinRampTerminalSpacingM = 85.0;
    static constexpr double kGradeSeparationMinM = 6.5;
    static constexpr double kCurbReturnSetbackM = 1.8;

    static void solve(std::vector<RoadPolySegment>& segments,
                      std::vector<RoadJunction>& junctions,
                      std::vector<RampGoreWedge>& outRampGores,
                      RoadSolverStats& outStats);

    // Audits solved surface segments across distinct routes to confirm zero carriageway overlaps.
    static int32_t auditSurfaceOverlaps(const std::vector<RoadPolySegment>& segments,
                                        const std::vector<RoadJunction>& junctions);
};

} // namespace gwts
