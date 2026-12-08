#include "gwts_intersections.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

bool JunctionSignalState::isAxisGreen(double dirX, double dirZ) const {
    if (!isSignalized) return true;
    const bool isNs = (std::abs(dirZ) >= std::abs(dirX));
    return isNs ? (phase == IntersectionSignalPhase::NS_GREEN)
                : (phase == IntersectionSignalPhase::EW_GREEN);
}

bool JunctionSignalState::isAxisAmber(double dirX, double dirZ) const {
    if (!isSignalized) return false;
    const bool isNs = (std::abs(dirZ) >= std::abs(dirX));
    return isNs ? (phase == IntersectionSignalPhase::NS_AMBER)
                : (phase == IntersectionSignalPhase::EW_AMBER);
}

int32_t JunctionSignalState::nsAspect() const {
    if (phase == IntersectionSignalPhase::NS_GREEN) return 2;
    if (phase == IntersectionSignalPhase::NS_AMBER) return 1;
    return 0;
}

int32_t JunctionSignalState::ewAspect() const {
    if (phase == IntersectionSignalPhase::EW_GREEN) return 2;
    if (phase == IntersectionSignalPhase::EW_AMBER) return 1;
    return 0;
}

void IntersectionController::initFromWorld(const ContinentalTerrainWorld& world) {
    junctions.clear();
    crossings.clear();
    crossingBellPulseCount = 0;

    for (size_t i = 0; i < world.roadNetwork.junctions.size(); ++i) {
        const auto& rj = world.roadNetwork.junctions[i];
        JunctionSignalState js{};
        js.junctionId = rj.id;
        js.x = rj.x;
        js.y = rj.y;
        js.z = rj.z;
        js.radiusM = rj.radiusM;
        js.isSignalized = rj.isSignalized;
        js.isRoundabout = rj.isRoundabout;
        // Deterministic stagger by junction index so corridors form green waves
        const double totalCycle = (js.greenDurationSec + js.amberDurationSec + js.allRedDurationSec) * 2.0;
        double startOffset = std::fmod(static_cast<double>(i) * 7.5, totalCycle);
        js.phase = IntersectionSignalPhase::NS_GREEN;
        if (startOffset < js.greenDurationSec) {
            js.phase = IntersectionSignalPhase::NS_GREEN;
            js.phaseElapsedSec = startOffset;
        } else if ((startOffset -= js.greenDurationSec) < js.amberDurationSec) {
            js.phase = IntersectionSignalPhase::NS_AMBER;
            js.phaseElapsedSec = startOffset;
        } else if ((startOffset -= js.amberDurationSec) < js.allRedDurationSec) {
            js.phase = IntersectionSignalPhase::ALL_RED_NS_TO_EW;
            js.phaseElapsedSec = startOffset;
        } else if ((startOffset -= js.allRedDurationSec) < js.greenDurationSec) {
            js.phase = IntersectionSignalPhase::EW_GREEN;
            js.phaseElapsedSec = startOffset;
        } else if ((startOffset -= js.greenDurationSec) < js.amberDurationSec) {
            js.phase = IntersectionSignalPhase::EW_AMBER;
            js.phaseElapsedSec = startOffset;
        } else {
            startOffset -= js.amberDurationSec;
            js.phase = IntersectionSignalPhase::ALL_RED_EW_TO_NS;
            js.phaseElapsedSec = std::clamp(startOffset, 0.0, js.allRedDurationSec);
        }
        junctions.push_back(js);
    }

    for (size_t i = 0; i < world.railNetwork.levelCrossings.size(); ++i) {
        const auto& lc = world.railNetwork.levelCrossings[i];
        LevelCrossingSignalState cs{};
        cs.crossingId = static_cast<int32_t>(i);
        cs.x = lc.x;
        cs.y = lc.y;
        cs.z = lc.z;
        cs.radiusM = std::max(12.0, lc.radiusM);
        crossings.push_back(cs);
    }
}

void IntersectionController::step(double dtSec,
                                  const std::vector<double>& trainCrossingEtaSec,
                                  StreetFurnitureSystem* furniture,
                                  InteractivePropsSystem* interactives) {
    const double dt = std::clamp(dtSec, 0.0, 0.25);

    // 1. Synchronized 6-phase signal controller with 2.0s ALL_RED clearance window
    for (auto& j : junctions) {
        if (!j.isSignalized) continue;
        j.phaseElapsedSec += dt;
        while (true) {
            double dur = j.greenDurationSec;
            IntersectionSignalPhase next = IntersectionSignalPhase::NS_AMBER;
            switch (j.phase) {
                case IntersectionSignalPhase::NS_GREEN:
                    dur = j.greenDurationSec;
                    next = IntersectionSignalPhase::NS_AMBER;
                    break;
                case IntersectionSignalPhase::NS_AMBER:
                    dur = j.amberDurationSec;
                    next = IntersectionSignalPhase::ALL_RED_NS_TO_EW;
                    break;
                case IntersectionSignalPhase::ALL_RED_NS_TO_EW:
                    dur = j.allRedDurationSec;
                    next = IntersectionSignalPhase::EW_GREEN;
                    break;
                case IntersectionSignalPhase::EW_GREEN:
                    dur = j.greenDurationSec;
                    next = IntersectionSignalPhase::EW_AMBER;
                    break;
                case IntersectionSignalPhase::EW_AMBER:
                    dur = j.amberDurationSec;
                    next = IntersectionSignalPhase::ALL_RED_EW_TO_NS;
                    break;
                case IntersectionSignalPhase::ALL_RED_EW_TO_NS:
                    dur = j.allRedDurationSec;
                    next = IntersectionSignalPhase::NS_GREEN;
                    break;
            }
            if (j.phaseElapsedSec < dur) break;
            j.phaseElapsedSec -= dur;
            j.phase = next;
        }
    }

    // 2. Sync visual traffic light emissives on StreetFurnitureSystem
    if (furniture) {
        for (auto& item : furniture->items) {
            if (item.type != FurnitureType::TRAFFIC_LIGHT_SIGNAL) continue;
            const JunctionSignalState* nearest = nullptr;
            double bestD2 = 64.0 * 64.0;
            for (const auto& j : junctions) {
                if (!j.isSignalized) continue;
                const double d2 = (item.x - j.x) * (item.x - j.x) + (item.z - j.z) * (item.z - j.z);
                if (d2 < bestD2) {
                    bestD2 = d2;
                    nearest = &j;
                }
            }
            if (nearest) {
                const int dir = static_cast<int>(std::round(item.rotationRad / 1.570796f)) % 4;
                item.currentSignalAspect = (dir % 2 == 0) ? nearest->ewAspect() : nearest->nsAspect();
            }
        }
    }

    // 3. Railway level crossings: close boom gates 14s before train arrival
    flashAccumSec_ += dt;
    const bool altFlash = (std::fmod(flashAccumSec_, 0.90) < 0.45);
    bool anyActive = false;

    for (size_t i = 0; i < crossings.size(); ++i) {
        auto& c = crossings[i];
        const double eta = (i < trainCrossingEtaSec.size()) ? trainCrossingEtaSec[i] : 999.0;
        c.etaToTrainSec = eta;
        c.trainApproaching = (eta <= kCrossingTriggerLeadSec);
        c.warningLightsActive = c.trainApproaching || (c.gateClosed01 > 0.05f);
        c.flashAltState = c.warningLightsActive ? altFlash : false;
        if (c.trainApproaching) anyActive = true;

        const float gateRate = 0.42f; // ~2.4s to fully lower/raise boom
        if (c.trainApproaching) {
            c.gateClosed01 = std::min(1.0f, c.gateClosed01 + static_cast<float>(dt) * gateRate);
        } else {
            c.gateClosed01 = std::max(0.0f, c.gateClosed01 - static_cast<float>(dt) * gateRate);
        }
    }

    if (anyActive) {
        bellTimerSec_ += dt;
        if (bellTimerSec_ >= 0.75) {
            bellTimerSec_ -= 0.75;
            crossingBellPulseCount++;
        }
    } else {
        bellTimerSec_ = 0.0;
    }

    // Sync InteractivePropsSystem rail crossing barriers directly with train blocks
    if (interactives && !crossings.empty()) {
        for (auto& p : interactives->props) {
            if (p.type != PropType::RAIL_CROSSING_BARRIER) continue;
            const LevelCrossingSignalState* bestC = nullptr;
            double bestD2 = 30.0 * 30.0;
            for (const auto& c : crossings) {
                const double d2 = (p.x - c.x) * (p.x - c.x) + (p.z - c.z) * (p.z - c.z);
                if (d2 < bestD2) {
                    bestD2 = d2;
                    bestC = &c;
                }
            }
            if (bestC) {
                const bool closed = (bestC->gateClosed01 > 0.10f) || bestC->trainApproaching;
                p.isOpen = !closed;
                p.boomAngleDeg = (1.0f - bestC->gateClosed01) * 86.0f;
            }
        }
    }
}

IntersectionYieldResult IntersectionController::evaluateVehicleApproach(
    double vehX, double vehY, double vehZ,
    double fwdX, double fwdZ,
    double speedMps,
    const std::vector<double>* circVehX,
    const std::vector<double>* circVehZ) const {
    IntersectionYieldResult res{};

    // 1. Check active railway level crossings (highest safety priority)
    for (const auto& c : crossings) {
        if (!c.warningLightsActive) continue;
        if (std::abs(vehY - c.y) > 5.5) continue;
        const double toCx = c.x - vehX;
        const double toCz = c.z - vehZ;
        const double along = toCx * fwdX + toCz * fwdZ;
        const double lat = std::abs(-toCx * fwdZ + toCz * fwdX);
        const double stopBarDist = along - (c.radiusM + 3.5);
        if (along > c.radiusM * 0.4 && along < 78.0 && lat < 16.0 && stopBarDist >= -1.5) {
            const double d = std::max(0.1, stopBarDist);
            if (!res.mustStop || d < res.distToStopLineM) {
                res.mustStop = true;
                res.distToStopLineM = d;
                res.reason = IntersectionHoldReason::RAIL_CROSSING;
                res.junctionOrCrossingId = c.crossingId;
            }
        }
    }

    // 2. Check signalized intersections and circulating roundabouts
    for (const auto& j : junctions) {
        if (!j.isSignalized && !j.isRoundabout) continue;
        if (std::abs(vehY - j.y) > 5.5) continue;
        const double toJx = j.x - vehX;
        const double toJz = j.z - vehZ;
        const double distCenter = std::hypot(toJx, toJz);
        if (distCenter > 85.0) continue;

        const double along = toJx * fwdX + toJz * fwdZ;
        const double lat = std::abs(-toJx * fwdZ + toJz * fwdX);
        const double stopLineAlong = along - (j.radiusM + 4.5);

        // Must be approaching the junction outside its inner core
        if (stopLineAlong < -1.0 || stopLineAlong > 56.0 || lat > j.radiusM + 6.0) continue;

        if (j.isSignalized) {
            const bool green = j.isAxisGreen(fwdX, fwdZ);
            const bool amber = j.isAxisAmber(fwdX, fwdZ);
            // Stop behind white bar on Red, All-Red, or Amber when safely able to brake
            const bool stopOnAmber = amber && (stopLineAlong > std::max(6.0, speedMps * 1.1));
            if (!green && (!amber || stopOnAmber)) {
                const double d = std::max(0.1, stopLineAlong);
                if (!res.mustStop || d < res.distToStopLineM) {
                    res.mustStop = true;
                    res.distToStopLineM = d;
                    res.reason = (j.phase == IntersectionSignalPhase::ALL_RED_NS_TO_EW ||
                                  j.phase == IntersectionSignalPhase::ALL_RED_EW_TO_NS)
                        ? IntersectionHoldReason::ALL_RED_CLEAR
                        : (amber ? IntersectionHoldReason::AMBER_STOP : IntersectionHoldReason::RED_LIGHT);
                    res.junctionOrCrossingId = j.junctionId;
                }
            }
        } else if (j.isRoundabout && circVehX && circVehZ) {
            // Yield only when approaching the roundabout outer ring and circulating traffic is inside ring ahead-left
            if (distCenter > j.radiusM - 1.5 && distCenter < j.radiusM + 26.0) {
                const size_t nCirc = std::min(circVehX->size(), circVehZ->size());
                for (size_t ci = 0; ci < nCirc; ++ci) {
                    const double cx = (*circVehX)[ci];
                    const double cz = (*circVehZ)[ci];
                    const double dc = std::hypot(cx - j.x, cz - j.z);
                    if (dc < j.radiusM + 5.0 && dc > 3.0) {
                        const double dvx = cx - vehX;
                        const double dvz = cz - vehZ;
                        const double dVeh = std::hypot(dvx, dvz);
                        if (dVeh > 1.5 && dVeh < 26.0) {
                            const double d = std::max(0.1, stopLineAlong);
                            if (!res.mustStop || d < res.distToStopLineM) {
                                res.mustStop = true;
                                res.distToStopLineM = d;
                                res.reason = IntersectionHoldReason::ROUNDABOUT_YIELD;
                                res.junctionOrCrossingId = j.junctionId;
                            }
                            break;
                        }
                    }
                }
            }
        }
    }

    return res;
}

bool IntersectionController::isPointInRedIntersection(double x, double z, double fwdX, double fwdZ, int32_t* outJuncId) const {
    for (const auto& j : junctions) {
        if (!j.isSignalized) continue;
        const double d = std::hypot(x - j.x, z - j.z);
        if (d <= j.radiusM + 1.5) {
            const bool isNs = (std::abs(fwdZ) >= std::abs(fwdX));
            const int32_t aspect = isNs ? j.nsAspect() : j.ewAspect();
            if (aspect == 0) {
                if (outJuncId) *outJuncId = j.junctionId;
                return true;
            }
        }
    }
    return false;
}

bool IntersectionController::hasAnyActiveCrossingBell(double refX, double refZ, double maxRangeM) const {
    const double r2 = maxRangeM * maxRangeM;
    for (const auto& c : crossings) {
        if (!c.warningLightsActive) continue;
        const double d2 = (c.x - refX) * (c.x - refX) + (c.z - refZ) * (c.z - refZ);
        if (d2 <= r2) return true;
    }
    return false;
}

} // namespace gwts
