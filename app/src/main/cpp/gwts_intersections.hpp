#pragma once

#include "gwts_interactive_props.hpp"
#include "gwts_street_furniture.hpp"
#include "gwts_world.hpp"
#include <cstdint>
#include <vector>

namespace gwts {

enum class IntersectionSignalPhase : int32_t {
    NS_GREEN = 0,
    NS_AMBER = 1,
    ALL_RED_NS_TO_EW = 2,
    EW_GREEN = 3,
    EW_AMBER = 4,
    ALL_RED_EW_TO_NS = 5
};

struct JunctionSignalState {
    int32_t junctionId = 0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double radiusM = 14.0;
    bool isSignalized = false;
    bool isRoundabout = false;
    IntersectionSignalPhase phase = IntersectionSignalPhase::NS_GREEN;
    double phaseElapsedSec = 0.0;
    double greenDurationSec = 24.0;
    double amberDurationSec = 4.0;
    double allRedDurationSec = 2.0; // Mandatory 2.0s box-clearance phase

    bool isAxisGreen(double dirX, double dirZ) const;
    bool isAxisAmber(double dirX, double dirZ) const;
    int32_t nsAspect() const; // 0=Red, 1=Amber, 2=Green
    int32_t ewAspect() const;
};

struct LevelCrossingSignalState {
    int32_t crossingId = 0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double radiusM = 14.0;
    bool trainApproaching = false;
    double etaToTrainSec = 999.0;
    float gateClosed01 = 0.0f; // 0.0=Open, 1.0=Lowered
    bool warningLightsActive = false;
    bool flashAltState = false;
};

enum class IntersectionHoldReason : int32_t {
    NONE = 0,
    RED_LIGHT = 1,
    AMBER_STOP = 2,
    ALL_RED_CLEAR = 3,
    ROUNDABOUT_YIELD = 4,
    RAIL_CROSSING = 5
};

struct IntersectionYieldResult {
    bool mustStop = false;
    double distToStopLineM = 1e9;
    IntersectionHoldReason reason = IntersectionHoldReason::NONE;
    int32_t junctionOrCrossingId = -1;
};

class IntersectionController {
public:
    static constexpr double kCrossingTriggerLeadSec = 14.0;

    std::vector<JunctionSignalState> junctions;
    std::vector<LevelCrossingSignalState> crossings;
    int32_t crossingBellPulseCount = 0;

    void initFromWorld(const ContinentalTerrainWorld& world);

    // trainCrossingEtaSec must have size == crossings.size() (or empty for open)
    void step(double dtSec,
              const std::vector<double>& trainCrossingEtaSec,
              StreetFurnitureSystem* furniture = nullptr,
              InteractivePropsSystem* interactives = nullptr);

    IntersectionYieldResult evaluateVehicleApproach(
        double vehX, double vehY, double vehZ,
        double fwdX, double fwdZ,
        double speedMps,
        const std::vector<double>* circVehX = nullptr,
        const std::vector<double>* circVehZ = nullptr) const;

    bool isPointInRedIntersection(double x, double z, double fwdX, double fwdZ, int32_t* outJuncId = nullptr) const;
    bool hasAnyActiveCrossingBell(double refX, double refZ, double maxRangeM = 180.0) const;

private:
    double flashAccumSec_ = 0.0;
    double bellTimerSec_ = 0.0;
};

} // namespace gwts
