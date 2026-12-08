#include "gwts_air_traffic.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace gwts {

void AirTrafficSystem::initFromWorld() {
    flights.clear();
    runwayOccupiedByFlightId = -1;
    landingsCompleted = 0;
    takeoffsCompleted = 0;
    simultaneousRunwayConflicts = 0;
    goAroundCount = 0;
    atcProximityWarning = false;
    atcWarningText[0] = '\0';

    // 6 Airport Pattern / ILS Regional & Cargo Flights
    for (int i = 0; i < 6; ++i) {
        AiAircraftState f{};
        f.flightId = 800 + i;
        f.isPatternFlight = true;
        f.flightClass = (i % 3 == 2) ? AiFlightClass::CARGO_TURBOPROP : AiFlightClass::AIRLINER_NARROWBODY;

        if (i == 0) {
            // Flight 0 starts on 3-degree ILS final approach for immediate visual excitement
            f.phase = AiFlightPhase::ILS_GLIDESLOPE;
            f.posX = -4650.0;
            f.posZ = HubAirport::kRunwayCenterZ;
            const double distToThresh = HubAirport::kRunwayMinX - f.posX; // ~1150m
            f.posY = HubAirport::kElevationY + distToThresh * std::tan(3.0 * kPi / 180.0);
            f.yawRad = 0.0; // Flying East (+X) along Runway 09
            f.pitchRad = -0.052;
            f.speedMps = 68.0;
            f.gearExtended01 = 1.0f;
            runwayOccupiedByFlightId = f.flightId;
        } else if (i == 1) {
            // Flight 1 starts holding at apron gate
            f.phase = AiFlightPhase::GATE_HOLD;
            f.posX = -2450.0;
            f.posY = HubAirport::kElevationY;
            f.posZ = -3320.0;
            f.yawRad = -kPi * 0.5;
            f.speedMps = 0.0;
            f.gearExtended01 = 1.0f;
            f.gateHoldTimerSec = 7.0;
        } else {
            // Flights 2..5 orbit downwind/base pattern circuit ready for sequential ILS slots
            f.phase = AiFlightPhase::PATTERN_APPROACH;
            const double ang = static_cast<double>(i - 2) * (kPi * 0.5);
            f.posX = -2400.0 + std::cos(ang) * 2800.0;
            f.posZ = HubAirport::kRunwayCenterZ - 1600.0 + std::sin(ang) * 1400.0;
            f.posY = HubAirport::kElevationY + 460.0 + (i % 2) * 120.0;
            f.speedMps = 82.0;
            f.yawRad = std::atan2(-std::cos(ang), -std::sin(ang));
            f.patternPhaseSec = i * 4.5;
        }
        flights.push_back(std::move(f));
    }

    // 6 High-Altitude Continental Cruise Airliners at 3,200 m with fading contrails
    for (int i = 0; i < 6; ++i) {
        AiAircraftState f{};
        f.flightId = 900 + i;
        f.isPatternFlight = false;
        f.flightClass = AiFlightClass::AIRLINER_NARROWBODY;
        f.phase = AiFlightPhase::CRUISE_HIGH;
        f.cruiseHeadingRad = (i * 0.55) - 1.1;
        f.posX = -9000.0 + (i % 3) * 6800.0;
        f.posZ = -8500.0 + (i / 3) * 11500.0;
        f.posY = kCruiseAltM + (i % 3) * 180.0;
        f.yawRad = f.cruiseHeadingRad;
        f.speedMps = 225.0;
        f.gearExtended01 = 0.0f;
        flights.push_back(std::move(f));
    }
}

void AirTrafficSystem::step(double dtSec,
                            double simTimeSec,
                            bool playerIsFlying,
                            double playerX, double playerY, double playerZ) {
    const double dt = std::clamp(dtSec, 0.001, 0.15);
    constexpr double kGlideslopeTan = 0.05240778; // tan(3.0 deg)

    // Release runway lock cleanly if owning aircraft left active runway phase
    if (runwayOccupiedByFlightId >= 0) {
        bool ownerStillOnRunway = false;
        for (const auto& f : flights) {
            if (f.flightId == runwayOccupiedByFlightId) {
                ownerStillOnRunway = (f.phase == AiFlightPhase::ILS_GLIDESLOPE ||
                                      f.phase == AiFlightPhase::FLARE_TOUCHDOWN ||
                                      f.phase == AiFlightPhase::ROLLOUT ||
                                      f.phase == AiFlightPhase::TAKEOFF_ROLL);
                break;
            }
        }
        if (!ownerStillOnRunway) {
            runwayOccupiedByFlightId = -1;
        }
    }

    int32_t activeRunwayUsers = 0;
    for (auto& f : flights) {
        f.beaconStrobePhase = static_cast<float>(std::fmod(simTimeSec * 1.45 + f.flightId * 0.23, 1.0));

        if (!f.isPatternFlight) {
            // High-altitude 3,200 m cruise corridor with continuous fading contrail buffer
            const double fwdX = std::cos(f.yawRad);
            const double fwdZ = -std::sin(f.yawRad);
            f.posX += fwdX * f.speedMps * dt;
            f.posZ += fwdZ * f.speedMps * dt;
            if (f.posX > 22000.0) f.posX -= 44000.0;
            if (f.posX < -22000.0) f.posX += 44000.0;
            if (f.posZ > 22000.0) f.posZ -= 44000.0;
            if (f.posZ < -22000.0) f.posZ += 44000.0;
            f.gearExtended01 = 0.0f;

            f.contrailEmitAccumSec += dt;
            for (auto& pt : f.contrailPts) pt.ageSec += static_cast<float>(dt);
            f.contrailPts.erase(
                std::remove_if(f.contrailPts.begin(), f.contrailPts.end(),
                               [](const ContrailSegmentPoint& p) { return p.ageSec > 9.5f; }),
                f.contrailPts.end());
            if (f.contrailEmitAccumSec >= 0.45) {
                f.contrailEmitAccumSec = 0.0;
                if (static_cast<int32_t>(f.contrailPts.size()) >= AiAircraftState::kMaxContrailPts) {
                    f.contrailPts.erase(f.contrailPts.begin());
                }
                f.contrailPts.push_back({f.posX - fwdX * 14.0, f.posY, f.posZ - fwdZ * 14.0, 0.0f});
            }
            continue;
        }

        // Pattern & Airport ILS flights
        switch (f.phase) {
            case AiFlightPhase::PATTERN_APPROACH: {
                // Orbit downwind circuit toward ILS initial fix (-5600, kRunwayCenterZ)
                const double fixX = -5600.0;
                const double fixZ = HubAirport::kRunwayCenterZ;
                const double fixY = HubAirport::kElevationY + (-fixX + HubAirport::kRunwayMinX) * kGlideslopeTan;
                const double dx = fixX - f.posX;
                const double dz = fixZ - f.posZ;
                const double dHoriz = std::hypot(dx, dz);
                f.yawRad = std::atan2(-dz, dx);
                f.speedMps = 78.0;
                f.posX += (dx / std::max(1.0, dHoriz)) * f.speedMps * dt;
                f.posZ += (dz / std::max(1.0, dHoriz)) * f.speedMps * dt;
                f.posY += std::clamp((fixY - f.posY), -14.0, 14.0) * dt * 0.6;
                f.pitchRad = 0.0;
                f.rollRad = 0.14;
                if (dHoriz < 320.0) {
                    if (runwayOccupiedByFlightId < 0) {
                        runwayOccupiedByFlightId = f.flightId;
                        f.phase = AiFlightPhase::ILS_GLIDESLOPE;
                    } else {
                        f.phase = AiFlightPhase::GO_AROUND;
                        goAroundCount++;
                    }
                }
                break;
            }
            case AiFlightPhase::ILS_GLIDESLOPE: {
                activeRunwayUsers++;
                // Check runway lock conflict guard
                if (runwayOccupiedByFlightId >= 0 && runwayOccupiedByFlightId != f.flightId) {
                    f.phase = AiFlightPhase::GO_AROUND;
                    goAroundCount++;
                    break;
                }
                f.speedMps = 66.0;
                f.yawRad = 0.0; // East (+X) down centerline
                f.posX += f.speedMps * dt;
                f.posZ += (HubAirport::kRunwayCenterZ - f.posZ) * std::min(1.0, dt * 2.5);
                const double distToTouchdown = (HubAirport::kRunwayMinX + 260.0) - f.posX;
                if (distToTouchdown > 0.0) {
                    f.posY = HubAirport::kElevationY + distToTouchdown * kGlideslopeTan;
                    f.pitchRad = -0.052;
                } else {
                    f.posY = HubAirport::kElevationY;
                    f.phase = AiFlightPhase::FLARE_TOUCHDOWN;
                }
                f.rollRad *= 0.85;
                break;
            }
            case AiFlightPhase::FLARE_TOUCHDOWN: {
                activeRunwayUsers++;
                f.speedMps = 60.0;
                f.posX += f.speedMps * dt;
                f.posY = HubAirport::kElevationY;
                f.pitchRad = 0.04;
                f.phase = AiFlightPhase::ROLLOUT;
                landingsCompleted++;
                break;
            }
            case AiFlightPhase::ROLLOUT: {
                activeRunwayUsers++;
                f.speedMps = std::max(14.0, f.speedMps - 7.5 * dt);
                f.posX += f.speedMps * dt;
                f.posY = HubAirport::kElevationY;
                f.pitchRad = 0.0;
                if (f.posX >= -1850.0) {
                    f.phase = AiFlightPhase::TAXI_TO_APRON;
                    if (runwayOccupiedByFlightId == f.flightId) {
                        runwayOccupiedByFlightId = -1;
                    }
                }
                break;
            }
            case AiFlightPhase::TAXI_TO_APRON: {
                const double tx = -2420.0;
                const double tz = -3320.0;
                const double dx = tx - f.posX;
                const double dz = tz - f.posZ;
                const double d = std::hypot(dx, dz);
                f.speedMps = 11.0;
                f.yawRad = std::atan2(-dz, dx);
                f.posX += (dx / std::max(1.0, d)) * f.speedMps * dt;
                f.posZ += (dz / std::max(1.0, d)) * f.speedMps * dt;
                f.posY = HubAirport::kElevationY;
                if (d < 18.0) {
                    f.phase = AiFlightPhase::GATE_HOLD;
                    f.gateHoldTimerSec = 10.0;
                    f.speedMps = 0.0;
                }
                break;
            }
            case AiFlightPhase::GATE_HOLD: {
                f.speedMps = 0.0;
                f.posY = HubAirport::kElevationY;
                f.gateHoldTimerSec -= dt;
                if (f.gateHoldTimerSec <= 0.0) {
                    f.phase = AiFlightPhase::TAXI_TO_RUNWAY;
                }
                break;
            }
            case AiFlightPhase::TAXI_TO_RUNWAY: {
                const double tx = HubAirport::kRunwayMinX + 80.0;
                const double tz = HubAirport::kRunwayCenterZ;
                const double dx = tx - f.posX;
                const double dz = tz - f.posZ;
                const double d = std::hypot(dx, dz);
                if (d > 20.0) {
                    f.speedMps = 12.0;
                    f.yawRad = std::atan2(-dz, dx);
                    f.posX += (dx / d) * f.speedMps * dt;
                    f.posZ += (dz / d) * f.speedMps * dt;
                } else {
                    f.speedMps = 0.0;
                    f.yawRad = 0.0;
                    if (runwayOccupiedByFlightId < 0) {
                        runwayOccupiedByFlightId = f.flightId;
                        f.phase = AiFlightPhase::TAKEOFF_ROLL;
                    }
                }
                f.posY = HubAirport::kElevationY;
                break;
            }
            case AiFlightPhase::TAKEOFF_ROLL: {
                activeRunwayUsers++;
                f.yawRad = 0.0;
                f.speedMps = std::min(76.0, f.speedMps + 9.8 * dt);
                f.posX += f.speedMps * dt;
                f.posY = HubAirport::kElevationY;
                if (f.speedMps >= 72.0 || f.posX >= -1800.0) {
                    f.phase = AiFlightPhase::INITIAL_CLIMB;
                    f.pitchRad = 0.14;
                    takeoffsCompleted++;
                }
                break;
            }
            case AiFlightPhase::INITIAL_CLIMB:
            case AiFlightPhase::GO_AROUND: {
                if (runwayOccupiedByFlightId == f.flightId && f.posX > HubAirport::kRunwayMaxX + 200.0) {
                    runwayOccupiedByFlightId = -1;
                }
                f.speedMps = 88.0;
                f.pitchRad = 0.12;
                const double fwdX = std::cos(f.yawRad);
                const double fwdZ = -std::sin(f.yawRad);
                f.posX += fwdX * f.speedMps * dt;
                f.posZ += fwdZ * f.speedMps * dt;
                f.posY += 11.5 * dt;
                if (f.posY >= HubAirport::kElevationY + 480.0 || f.posX > 1200.0) {
                    f.phase = AiFlightPhase::PATTERN_APPROACH;
                    f.posX = 900.0;
                    f.posZ = HubAirport::kRunwayCenterZ - 2600.0;
                }
                break;
            }
            case AiFlightPhase::CRUISE_HIGH:
                break;
        }

        // Dynamic landing gear extension strictly below 400 m AGL
        const double agl = std::max(0.0, f.posY - HubAirport::kElevationY);
        const float targetGear = (agl < kGearExtendAglM) ? 1.0f : 0.0f;
        f.gearExtended01 += (targetGear - f.gearExtended01) * static_cast<float>(std::min(1.0, dt * 1.4));
    }

    if (activeRunwayUsers > 1) {
        simultaneousRunwayConflicts++;
    }

    // ATC proximity warning if player plane enters occupied ILS approach cone
    atcProximityWarning = false;
    atcWarningText[0] = '\0';
    if (playerIsFlying && runwayOccupiedByFlightId >= 0) {
        const double dRwy = std::hypot(playerX - (-3800.0), playerZ - HubAirport::kRunwayCenterZ);
        if (dRwy < 1900.0 && playerY < HubAirport::kElevationY + 340.0) {
            atcProximityWarning = true;
            std::snprintf(atcWarningText, sizeof(atcWarningText),
                          "ATC WARNING: RUNWAY 09 OCCUPIED BY FLT %d - GO AROUND",
                          runwayOccupiedByFlightId);
        }
    }
}

} // namespace gwts
