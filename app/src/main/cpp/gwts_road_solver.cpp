#include "gwts_road_solver.hpp"
#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace gwts {

namespace {

constexpr double kTwoPi = 6.28318530717958647692;

double wrapAngle0To2Pi(double a) {
    double r = std::fmod(a, kTwoPi);
    if (r < 0.0) r += kTwoPi;
    return r;
}

double angleDiffAbs(double a, double b) {
    double d = std::abs(wrapAngle0To2Pi(a) - wrapAngle0To2Pi(b));
    if (d > 3.14159265358979323846) d = kTwoPi - d;
    return d;
}

void pushUniqueApproachAngle(std::vector<double>& angles, double angleRad) {
    const double wrapped = wrapAngle0To2Pi(angleRad);
    for (double existing : angles) {
        if (angleDiffAbs(existing, wrapped) < 0.26) return;
    }
    angles.push_back(wrapped);
    std::sort(angles.begin(), angles.end());
}

int tierPriority(RoadTier t) {
    switch (t) {
        case RoadTier::MOTORWAY: return 4;
        case RoadTier::ARTERIAL: return 3;
        case RoadTier::ALPINE_PASS: return 2;
        case RoadTier::CITY_STREET: return 1;
        case RoadTier::RURAL_DIRT: return 0;
    }
    return 0;
}

bool isRampRouteName(const std::string& name) {
    return name.rfind("Interchange_", 0) == 0;
}

int computeCorridorGroupId(const std::string& s) {
    if (s.rfind("E50_", 0) == 0) return 1;
    if (s.rfind("M1_", 0) == 0) return 2;
    if (s.rfind("Coastal_", 0) == 0) return 3;
    if (s.rfind("Continental_Orbital", 0) == 0 || s.rfind("Orbital_", 0) == 0) return 4;
    if (s == "Metro_Ring") return 5;
    if (s == "Metro_EW") return 6;
    if (s == "Metro_NS") return 7;
    if (s.rfind("Interchange_", 0) == 0) return 8;
    return 0;
}

bool sameRouteOrGroup(size_t i, size_t j,
                      const std::vector<RoadPolySegment>& segments,
                      const std::vector<int>& groups) {
    if (groups[i] > 0 && groups[i] == groups[j]) return true;
    return segments[i].routeName == segments[j].routeName;
}

bool intersectSegments2D(double ax, double az, double bx, double bz,
                         double cx, double cz, double dx, double dz,
                         double& outTa, double& outTb, double& outIx, double& outIz) {
    const double rX = bx - ax, rZ = bz - az;
    const double sX = dx - cx, sZ = dz - cz;
    const double denom = rX * sZ - rZ * sX;
    if (std::abs(denom) < 1e-6) return false;
    const double qpX = cx - ax, qpZ = cz - az;
    const double t = (qpX * sZ - qpZ * sX) / denom;
    const double u = (qpX * rZ - qpZ * rX) / denom;
    if (t >= -0.02 && t <= 1.02 && u >= -0.02 && u <= 1.02) {
        outTa = std::clamp(t, 0.0, 1.0);
        outTb = std::clamp(u, 0.0, 1.0);
        outIx = ax + rX * outTa;
        outIz = az + rZ * outTa;
        return true;
    }
    return false;
}

double closestPointParam2D(double px, double pz, double ax, double az, double bx, double bz, double& outDistSq) {
    const double abX = bx - ax, abZ = bz - az;
    const double lenSq = abX * abX + abZ * abZ;
    if (lenSq < 1e-8) {
        outDistSq = (px - ax) * (px - ax) + (pz - az) * (pz - az);
        return 0.0;
    }
    const double t = std::clamp(((px - ax) * abX + (pz - az) * abZ) / lenSq, 0.0, 1.0);
    const double qx = ax + abX * t, qz = az + abZ * t;
    outDistSq = (px - qx) * (px - qx) + (pz - qz) * (pz - qz);
    return t;
}

RoadPolySegment makeSegment(int32_t id, const std::string& routeName, RoadTier tier,
                            double x0, double y0, double z0,
                            double x1, double y1, double z1,
                            float bank0, float bank1, bool isBridge, bool isTunnel) {
    const double dx = x1 - x0;
    const double dz = z1 - z0;
    const double len = std::sqrt(dx * dx + dz * dz);
    const double invLen = (len > 1e-6) ? (1.0 / len) : 0.0;
    const double dirX = dx * invLen;
    const double dirZ = dz * invLen;
    return {id, routeName, tier, x0, y0, z0, x1, y1, z1, len, dirX, dirZ, -dirZ, dirX,
            0.5f * (bank0 + bank1), isBridge, isTunnel, bank0, bank1};
}

double computeJunctionTrimRadius(const RoadJunction& j) {
    if (j.kind == RoadJunctionKind::OFF_RAMP_DIVERGE || j.kind == RoadJunctionKind::ON_RAMP_MERGE) {
        return 11.5;
    }
    if (j.isRoundabout) {
        return std::max(18.0, j.radiusM * 0.88);
    }
    const auto& spec = roadTierSpec(j.primaryTier);
    const double minBuf = static_cast<double>(spec.halfWidthM + spec.shoulderM) + RoadIntersectionSolver::kCurbReturnSetbackM;
    return std::max(minBuf, j.radiusM * 0.72);
}

} // namespace

void RoadIntersectionSolver::solve(std::vector<RoadPolySegment>& segments,
                                   std::vector<RoadJunction>& junctions,
                                   std::vector<RampGoreWedge>& outRampGores,
                                   RoadSolverStats& outStats) {
    outRampGores.clear();
    outStats = {};

    // -------------------------------------------------------------------------
    // Step 1: Enforce Minimum Junction Spacing & Merge Duplicate Junctions
    // -------------------------------------------------------------------------
    for (auto& j : junctions) {
        if (j.isRoundabout) {
            j.kind = RoadJunctionKind::ROUNDABOUT;
        } else if (j.kind == RoadJunctionKind::FOUR_WAY && j.approachAnglesRad.size() == 3) {
            j.kind = RoadJunctionKind::T_JUNCTION;
        }
    }

    std::vector<bool> keepJunc(junctions.size(), true);
    for (size_t i = 0; i < junctions.size(); ++i) {
        if (!keepJunc[i]) continue;
        for (size_t k = i + 1; k < junctions.size(); ++k) {
            if (!keepJunc[k]) continue;
            const double dx = junctions[k].x - junctions[i].x;
            const double dz = junctions[k].z - junctions[i].z;
            const double dist = std::sqrt(dx * dx + dz * dz);
            const double dy = std::abs(junctions[k].y - junctions[i].y);
            if (dy >= kGradeSeparationMinM) continue;

            const double reqMinDist = junctions[i].radiusM + junctions[k].radiusM + kMinStreetJunctionSpacingM;
            if (dist < junctions[i].radiusM + junctions[k].radiusM + 12.0) {
                size_t keepIdx = i, dropIdx = k;
                if (tierPriority(junctions[k].primaryTier) > tierPriority(junctions[i].primaryTier) ||
                    (junctions[k].isRoundabout && !junctions[i].isRoundabout)) {
                    keepIdx = k;
                    dropIdx = i;
                }
                for (double ang : junctions[dropIdx].approachAnglesRad) {
                    pushUniqueApproachAngle(junctions[keepIdx].approachAnglesRad, ang);
                }
                junctions[keepIdx].radiusM = std::max(junctions[keepIdx].radiusM, junctions[dropIdx].radiusM);
                keepJunc[dropIdx] = false;
                outStats.mergedJunctionCount++;
                if (dropIdx == i) break;
            } else if (dist < reqMinDist) {
                const double pushNeed = (reqMinDist - dist) + 2.0;
                const double ux = (dist > 1e-4) ? (dx / dist) : 1.0;
                const double uz = (dist > 1e-4) ? (dz / dist) : 0.0;
                if (tierPriority(junctions[k].primaryTier) <= tierPriority(junctions[i].primaryTier) && !junctions[k].isRoundabout) {
                    junctions[k].x += ux * pushNeed;
                    junctions[k].z += uz * pushNeed;
                } else if (!junctions[i].isRoundabout) {
                    junctions[i].x -= ux * pushNeed;
                    junctions[i].z -= uz * pushNeed;
                }
            }
        }
    }
    {
        std::vector<RoadJunction> filtered;
        filtered.reserve(junctions.size());
        for (size_t i = 0; i < junctions.size(); ++i) {
            if (keepJunc[i]) {
                junctions[i].id = static_cast<int32_t>(filtered.size());
                filtered.push_back(std::move(junctions[i]));
            }
        }
        junctions = std::move(filtered);
    }

    // Precompute route corridor group & ramp flags once
    std::vector<int> segGroup(segments.size(), 0);
    std::vector<bool> segIsRamp(segments.size(), false);
    for (size_t i = 0; i < segments.size(); ++i) {
        segGroup[i] = computeCorridorGroupId(segments[i].routeName);
        segIsRamp[i] = isRampRouteName(segments[i].routeName);
    }

    // Build spatial hash grid for segments (250m cells over 64x64 km)
    constexpr double kHashCell = 250.0;
    constexpr double kWorldMin = -32000.0;
    constexpr int kHashDim = 256;
    std::unordered_map<int64_t, std::vector<size_t>> segGrid;
    segGrid.reserve(segments.size() * 2);
    for (size_t i = 0; i < segments.size(); ++i) {
        const auto& s = segments[i];
        const double margin = 16.0;
        const int x0 = std::clamp(static_cast<int>((std::min(s.x0, s.x1) - margin - kWorldMin) / kHashCell), 0, kHashDim - 1);
        const int x1 = std::clamp(static_cast<int>((std::max(s.x0, s.x1) + margin - kWorldMin) / kHashCell), 0, kHashDim - 1);
        const int z0 = std::clamp(static_cast<int>((std::min(s.z0, s.z1) - margin - kWorldMin) / kHashCell), 0, kHashDim - 1);
        const int z1 = std::clamp(static_cast<int>((std::max(s.z0, s.z1) + margin - kWorldMin) / kHashCell), 0, kHashDim - 1);
        for (int cz = z0; cz <= z1; ++cz) {
            for (int cx = x0; cx <= x1; ++cx) {
                segGrid[(static_cast<int64_t>(cz) << 16) | static_cast<int64_t>(cx)].push_back(i);
            }
        }
    }

    // -------------------------------------------------------------------------
    // Step 2: Eliminate Collinear/Duplicate Overlapping Segments via Spatial Hash
    // -------------------------------------------------------------------------
    std::vector<bool> dropSeg(segments.size(), false);
    for (const auto& [cellKey, ids] : segGrid) {
        (void)cellKey;
        for (size_t aPos = 0; aPos < ids.size(); ++aPos) {
            const size_t i = ids[aPos];
            if (dropSeg[i]) continue;
            const auto& a = segments[i];
            if (a.isBridge || a.isTunnel) continue;
            const auto& specA = roadTierSpec(a.tier);
            const double midAx = (a.x0 + a.x1) * 0.5;
            const double midAz = (a.z0 + a.z1) * 0.5;
            const double midAy = (a.y0 + a.y1) * 0.5;

            for (size_t bPos = aPos + 1; bPos < ids.size(); ++bPos) {
                const size_t j = ids[bPos];
                if (dropSeg[j] || sameRouteOrGroup(i, j, segments, segGroup)) continue;
                const auto& b = segments[j];
                if (b.isBridge || b.isTunnel) continue;

                const double dot = std::abs(a.dirX * b.dirX + a.dirZ * b.dirZ);
                if (dot < 0.92) continue;
                const double midBy = (b.y0 + b.y1) * 0.5;
                if (std::abs(midAy - midBy) > 2.5) continue;

                const double midBx = (b.x0 + b.x1) * 0.5;
                const double midBz = (b.z0 + b.z1) * 0.5;
                double d2A = 1e18, d2B = 1e18;
                closestPointParam2D(midAx, midAz, b.x0, b.z0, b.x1, b.z1, d2A);
                closestPointParam2D(midBx, midBz, a.x0, a.z0, a.x1, a.z1, d2B);
                const auto& specB = roadTierSpec(b.tier);
                const double overlapThresh = (specA.halfWidthM + specB.halfWidthM) * 0.80;
                if (std::min(d2A, d2B) <= overlapThresh * overlapThresh) {
                    if (tierPriority(b.tier) > tierPriority(a.tier)) {
                        dropSeg[i] = true;
                        outStats.removedOverlapSegmentsCount++;
                        break;
                    } else {
                        dropSeg[j] = true;
                        outStats.removedOverlapSegmentsCount++;
                    }
                }
            }
        }
    }

    // -------------------------------------------------------------------------
    // Step 3: Solve Highway Off-Ramp / On-Ramp Gore Buffers & Auxiliary Tapers
    // -------------------------------------------------------------------------
    struct RouteEndpointSpan {
        size_t firstSegIdx = 0;
        size_t lastSegIdx = 0;
    };
    std::unordered_map<std::string, RouteEndpointSpan> rampSpans;
    for (size_t i = 0; i < segments.size(); ++i) {
        if (dropSeg[i] || !segIsRamp[i]) continue;
        auto it = rampSpans.find(segments[i].routeName);
        if (it == rampSpans.end()) {
            rampSpans[segments[i].routeName] = {i, i};
        } else {
            it->second.lastSegIdx = i;
        }
    }

    auto processRampEndpoint = [&](size_t rampSegIdx, bool isStartEndpoint) {
        const auto& rSeg = segments[rampSegIdx];
        const double ex = isStartEndpoint ? rSeg.x0 : rSeg.x1;
        const double ey = isStartEndpoint ? rSeg.y0 : rSeg.y1;
        const double ez = isStartEndpoint ? rSeg.z0 : rSeg.z1;

        for (const auto& junc : junctions) {
            const double d2 = (ex - junc.x) * (ex - junc.x) + (ez - junc.z) * (ez - junc.z);
            if (d2 <= (junc.radiusM + 8.0) * (junc.radiusM + 8.0) && std::abs(ey - junc.y) < kGradeSeparationMinM) {
                if (!junc.isRoundabout && (junc.kind == RoadJunctionKind::T_JUNCTION ||
                                           junc.kind == RoadJunctionKind::OFF_RAMP_DIVERGE ||
                                           junc.kind == RoadJunctionKind::ON_RAMP_MERGE)) {
                    break;
                }
                return;
            }
        }

        const int cx = std::clamp(static_cast<int>((ex - kWorldMin) / kHashCell), 0, kHashDim - 1);
        const int cz = std::clamp(static_cast<int>((ez - kWorldMin) / kHashCell), 0, kHashDim - 1);
        const RoadPolySegment* mainSeg = nullptr;
        double bestDistSq = 28.0 * 28.0;
        double bestT = 0.0;

        for (int oz = std::max(0, cz - 1); oz <= std::min(kHashDim - 1, cz + 1); ++oz) {
            for (int ox = std::max(0, cx - 1); ox <= std::min(kHashDim - 1, cx + 1); ++ox) {
                auto it = segGrid.find((static_cast<int64_t>(oz) << 16) | static_cast<int64_t>(ox));
                if (it == segGrid.end()) continue;
                for (size_t k : it->second) {
                    if (dropSeg[k] || segIsRamp[k]) continue;
                    const auto& m = segments[k];
                    if (m.isBridge || m.isTunnel) continue;
                    if (tierPriority(m.tier) < tierPriority(RoadTier::ARTERIAL)) continue;
                    double d2 = 1e18;
                    const double t = closestPointParam2D(ex, ez, m.x0, m.z0, m.x1, m.z1, d2);
                    if (d2 < bestDistSq) {
                        const double mY = m.y0 + (m.y1 - m.y0) * t;
                        if (std::abs(mY - ey) < kGradeSeparationMinM) {
                            bestDistSq = d2;
                            bestT = t;
                            mainSeg = &m;
                        }
                    }
                }
            }
        }
        if (!mainSeg) return;

        const auto& mSpec = roadTierSpec(mainSeg->tier);
        const auto& rSpec = roadTierSpec(rSeg.tier);
        const double gx = mainSeg->x0 + (mainSeg->x1 - mainSeg->x0) * bestT;
        const double gy = mainSeg->y0 + (mainSeg->y1 - mainSeg->y0) * bestT;
        const double gz = mainSeg->z0 + (mainSeg->z1 - mainSeg->z0) * bestT;

        const double outDirX = isStartEndpoint ? rSeg.dirX : -rSeg.dirX;
        const double outDirZ = isStartEndpoint ? rSeg.dirZ : -rSeg.dirZ;
        const double dotSide = outDirX * mainSeg->rightX + outDirZ * mainSeg->rightZ;
        const float sideSign = (dotSide >= 0.0) ? 1.0f : -1.0f;
        const double dotFwd = outDirX * mainSeg->dirX + outDirZ * mainSeg->dirZ;
        const double taperDirSign = (dotFwd >= 0.0) ? 1.0 : -1.0;

        const double mainHalfW = static_cast<double>(mSpec.halfWidthM);
        const double rampHalfW = static_cast<double>(rSpec.halfWidthM);
        const double goreNoseClearanceM = mainHalfW + rampHalfW + 1.8;

        RampGoreWedge gore{};
        gore.apexX = gx; gore.apexY = gy; gore.apexZ = gz;
        gore.mainDirX = mainSeg->dirX * taperDirSign;
        gore.mainDirZ = mainSeg->dirZ * taperDirSign;
        gore.mainRightX = mainSeg->rightX * sideSign;
        gore.mainRightZ = mainSeg->rightZ * sideSign;
        gore.mainHalfWidthM = static_cast<float>(mainHalfW);
        gore.rampHalfWidthM = static_cast<float>(rampHalfW);
        gore.taperLengthM = 58.0f;
        gore.isOffRampDiverge = (taperDirSign > 0.0);
        outRampGores.push_back(gore);
        outStats.offRampCount++;

        bool foundJunc = false;
        for (auto& j : junctions) {
            if ((j.x - gx) * (j.x - gx) + (j.z - gz) * (j.z - gz) < 28.0 * 28.0 &&
                std::abs(j.y - gy) < kGradeSeparationMinM) {
                if (j.kind == RoadJunctionKind::OFF_RAMP_DIVERGE ||
                    j.kind == RoadJunctionKind::ON_RAMP_MERGE) {
                    j.kind = gore.isOffRampDiverge ? RoadJunctionKind::OFF_RAMP_DIVERGE : RoadJunctionKind::ON_RAMP_MERGE;
                    j.y = gy;
                }
                pushUniqueApproachAngle(j.approachAnglesRad, std::atan2(outDirZ, outDirX));
                foundJunc = true;
                break;
            }
        }
        if (!foundJunc) {
            RoadJunction j{};
            j.id = static_cast<int32_t>(junctions.size());
            j.name = rSeg.routeName + "_Gore";
            j.x = gx; j.y = gy; j.z = gz;
            j.radiusM = std::max(14.0, goreNoseClearanceM);
            j.primaryTier = mainSeg->tier;
            j.kind = gore.isOffRampDiverge ? RoadJunctionKind::OFF_RAMP_DIVERGE : RoadJunctionKind::ON_RAMP_MERGE;
            j.isSignalized = false;
            j.isRoundabout = false;
            pushUniqueApproachAngle(j.approachAnglesRad, std::atan2(mainSeg->dirZ, mainSeg->dirX));
            pushUniqueApproachAngle(j.approachAnglesRad, std::atan2(-mainSeg->dirZ, -mainSeg->dirX));
            pushUniqueApproachAngle(j.approachAnglesRad, std::atan2(outDirZ, outDirX));
            junctions.push_back(j);
        }
    };

    for (const auto& [name, span] : rampSpans) {
        (void)name;
        processRampEndpoint(span.firstSegIdx, true);
        if (span.lastSegIdx != span.firstSegIdx) {
            processRampEndpoint(span.lastSegIdx, false);
        }
    }

    // -------------------------------------------------------------------------
    // Step 4: Detect Crossings & T-Junctions Across Distinct Surface Routes
    // -------------------------------------------------------------------------
    for (const auto& [cellKey, ids] : segGrid) {
        (void)cellKey;
        for (size_t aPos = 0; aPos < ids.size(); ++aPos) {
            const size_t i = ids[aPos];
            if (dropSeg[i]) continue;
            const auto& a = segments[i];
            for (size_t bPos = aPos + 1; bPos < ids.size(); ++bPos) {
                const size_t j = ids[bPos];
                if (dropSeg[j] || sameRouteOrGroup(i, j, segments, segGroup)) continue;
                const auto& b = segments[j];

                double ta = 0.0, tb = 0.0, ix = 0.0, iz = 0.0;
                bool hit = intersectSegments2D(a.x0, a.z0, a.x1, a.z1, b.x0, b.z0, b.x1, b.z1, ta, tb, ix, iz);
                if (!hit) {
                    const auto& specA = roadTierSpec(a.tier);
                    const auto& specB = roadTierSpec(b.tier);
                    const double touchR = static_cast<double>(specA.halfWidthM + specB.halfWidthM) + 2.5;
                    const double touchR2 = touchR * touchR;
                    double d2 = 1e18;
                    double tProj = closestPointParam2D(b.x0, b.z0, a.x0, a.z0, a.x1, a.z1, d2);
                    if (d2 <= touchR2) {
                        hit = true; ta = tProj; tb = 0.0;
                        ix = a.x0 + (a.x1 - a.x0) * tProj;
                        iz = a.z0 + (a.z1 - a.z0) * tProj;
                    } else {
                        tProj = closestPointParam2D(b.x1, b.z1, a.x0, a.z0, a.x1, a.z1, d2);
                        if (d2 <= touchR2) {
                            hit = true; ta = tProj; tb = 1.0;
                            ix = a.x0 + (a.x1 - a.x0) * tProj;
                            iz = a.z0 + (a.z1 - a.z0) * tProj;
                        }
                    }
                }
                if (!hit) continue;

                const double ya = a.y0 + (a.y1 - a.y0) * ta;
                const double yb = b.y0 + (b.y1 - b.y0) * tb;
                if (std::abs(ya - yb) >= kGradeSeparationMinM || a.isBridge || b.isBridge || a.isTunnel || b.isTunnel) {
                    if (std::abs(ya - yb) >= kGradeSeparationMinM) {
                        outStats.gradeSeparatedCrossings++;
                    }
                    continue;
                }

                const double jy = (tierPriority(a.tier) >= tierPriority(b.tier)) ? ya : yb;
                RoadJunction* existing = nullptr;
                for (auto& junc : junctions) {
                    const double d2 = (junc.x - ix) * (junc.x - ix) + (junc.z - iz) * (junc.z - iz);
                    if (d2 <= (junc.radiusM + 36.0) * (junc.radiusM + 36.0) && std::abs(junc.y - jy) < kGradeSeparationMinM) {
                        existing = &junc;
                        break;
                    }
                }
                const bool createdNew = (existing == nullptr);
                if (!existing) {
                    const auto& specA = roadTierSpec(a.tier);
                    const auto& specB = roadTierSpec(b.tier);
                    const RoadTier domTier = (tierPriority(a.tier) >= tierPriority(b.tier)) ? a.tier : b.tier;
                    const bool isT = (tb <= 0.08 || tb >= 0.92 || ta <= 0.08 || ta >= 0.92);
                    RoadJunction nj{};
                    nj.id = static_cast<int32_t>(junctions.size());
                    nj.name = isT ? (b.routeName + "_TJunc") : (a.routeName + "_X_" + b.routeName);
                    nj.x = ix;
                    nj.y = jy;
                    nj.z = iz;
                    nj.radiusM = std::max(12.5, static_cast<double>(std::max(specA.halfWidthM + specA.shoulderM, specB.halfWidthM + specB.shoulderM)) + 4.0);
                    nj.primaryTier = domTier;
                    nj.kind = isT ? RoadJunctionKind::T_JUNCTION : RoadJunctionKind::FOUR_WAY;
                    nj.isSignalized = (domTier == RoadTier::ARTERIAL || domTier == RoadTier::CITY_STREET);
                    nj.isRoundabout = false;
                    junctions.push_back(nj);
                    existing = &junctions.back();
                }

                if (ta > 0.05) pushUniqueApproachAngle(existing->approachAnglesRad, std::atan2(-a.dirZ, -a.dirX));
                if (ta < 0.95) pushUniqueApproachAngle(existing->approachAnglesRad, std::atan2(a.dirZ, a.dirX));
                if (tb > 0.05) pushUniqueApproachAngle(existing->approachAnglesRad, std::atan2(-b.dirZ, -b.dirX));
                if (tb < 0.95) pushUniqueApproachAngle(existing->approachAnglesRad, std::atan2(b.dirZ, b.dirX));
                if (createdNew && existing->approachAnglesRad.size() < 3) {
                    // End-to-end 2-way continuation between connecting routes; keep road continuous without creating a junction
                    junctions.pop_back();
                    continue;
                }
                if (existing->kind == RoadJunctionKind::FOUR_WAY && existing->approachAnglesRad.size() == 3) {
                    existing->kind = RoadJunctionKind::T_JUNCTION;
                }
            }
        }
    }

    // -------------------------------------------------------------------------
    // Step 4b: Re-Enforce Minimum Junction Spacing After Synthesizing Ramp & T-Junctions
    // -------------------------------------------------------------------------
    {
        std::vector<bool> keepPost(junctions.size(), true);
        for (size_t i = 0; i < junctions.size(); ++i) {
            if (!keepPost[i]) continue;
            for (size_t k = i + 1; k < junctions.size(); ++k) {
                if (!keepPost[k]) continue;
                const double dx = junctions[k].x - junctions[i].x;
                const double dz = junctions[k].z - junctions[i].z;
                const double dist = std::sqrt(dx * dx + dz * dz);
                if (std::abs(junctions[k].y - junctions[i].y) >= kGradeSeparationMinM) continue;
                const double reqMinDist = junctions[i].radiusM + junctions[k].radiusM + kMinStreetJunctionSpacingM;
                if (dist < reqMinDist) {
                    size_t keepIdx = i, dropIdx = k;
                    if (tierPriority(junctions[k].primaryTier) > tierPriority(junctions[i].primaryTier) ||
                        (junctions[k].isRoundabout && !junctions[i].isRoundabout)) {
                        keepIdx = k;
                        dropIdx = i;
                    }
                    for (double ang : junctions[dropIdx].approachAnglesRad) {
                        pushUniqueApproachAngle(junctions[keepIdx].approachAnglesRad, ang);
                    }
                    junctions[keepIdx].radiusM = std::max(junctions[keepIdx].radiusM, junctions[dropIdx].radiusM);
                    keepPost[dropIdx] = false;
                    outStats.mergedJunctionCount++;
                    if (dropIdx == i) break;
                }
            }
        }
        std::vector<RoadJunction> cleanJuncs;
        cleanJuncs.reserve(junctions.size());
        for (size_t i = 0; i < junctions.size(); ++i) {
            if (keepPost[i]) {
                junctions[i].id = static_cast<int32_t>(cleanJuncs.size());
                cleanJuncs.push_back(std::move(junctions[i]));
            }
        }
        junctions = std::move(cleanJuncs);
    }

    // -------------------------------------------------------------------------
    // Step 5: Fast Spatial Trim & Split Against Solved Junction Buffers (Zero Alloc!)
    // -------------------------------------------------------------------------
    std::vector<double> juncTrimR(junctions.size(), 14.0);
    std::unordered_map<int64_t, std::vector<size_t>> juncGrid;
    for (size_t j = 0; j < junctions.size(); ++j) {
        juncTrimR[j] = computeJunctionTrimRadius(junctions[j]);
        const double r = juncTrimR[j] + 24.0;
        const int x0 = std::clamp(static_cast<int>((junctions[j].x - r - kWorldMin) / kHashCell), 0, kHashDim - 1);
        const int x1 = std::clamp(static_cast<int>((junctions[j].x + r - kWorldMin) / kHashCell), 0, kHashDim - 1);
        const int z0 = std::clamp(static_cast<int>((junctions[j].z - r - kWorldMin) / kHashCell), 0, kHashDim - 1);
        const int z1 = std::clamp(static_cast<int>((junctions[j].z + r - kWorldMin) / kHashCell), 0, kHashDim - 1);
        for (int cz = z0; cz <= z1; ++cz) {
            for (int cx = x0; cx <= x1; ++cx) {
                juncGrid[(static_cast<int64_t>(cz) << 16) | static_cast<int64_t>(cx)].push_back(j);
            }
        }
    }

    std::vector<RoadPolySegment> solvedSegments;
    solvedSegments.reserve(segments.size() + 64);
    std::vector<size_t> candidateJuncs;
    candidateJuncs.reserve(8);
    std::vector<RoadPolySegment> activePieces;
    std::vector<RoadPolySegment> nextPieces;
    activePieces.reserve(4);
    nextPieces.reserve(4);

    for (size_t i = 0; i < segments.size(); ++i) {
        if (dropSeg[i]) continue;
        const auto& seg = segments[i];
        if (seg.isBridge || seg.isTunnel) {
            RoadPolySegment kept = seg;
            kept.id = static_cast<int32_t>(solvedSegments.size());
            solvedSegments.push_back(std::move(kept));
            continue;
        }

        // Gather unique nearby junctions in segment AABB
        candidateJuncs.clear();
        const double segMinX = std::min(seg.x0, seg.x1) - 32.0;
        const double segMaxX = std::max(seg.x0, seg.x1) + 32.0;
        const double segMinZ = std::min(seg.z0, seg.z1) - 32.0;
        const double segMaxZ = std::max(seg.z0, seg.z1) + 32.0;
        const int x0 = std::clamp(static_cast<int>((segMinX - kWorldMin) / kHashCell), 0, kHashDim - 1);
        const int x1 = std::clamp(static_cast<int>((segMaxX - kWorldMin) / kHashCell), 0, kHashDim - 1);
        const int z0 = std::clamp(static_cast<int>((segMinZ - kWorldMin) / kHashCell), 0, kHashDim - 1);
        const int z1 = std::clamp(static_cast<int>((segMaxZ - kWorldMin) / kHashCell), 0, kHashDim - 1);
        for (int cz = z0; cz <= z1; ++cz) {
            for (int cx = x0; cx <= x1; ++cx) {
                auto it = juncGrid.find((static_cast<int64_t>(cz) << 16) | static_cast<int64_t>(cx));
                if (it == juncGrid.end()) continue;
                for (size_t j : it->second) {
                    if (std::find(candidateJuncs.begin(), candidateJuncs.end(), j) == candidateJuncs.end()) {
                        candidateJuncs.push_back(j);
                    }
                }
            }
        }

        if (candidateJuncs.empty()) {
            RoadPolySegment kept = seg;
            kept.id = static_cast<int32_t>(solvedSegments.size());
            solvedSegments.push_back(std::move(kept));
            continue;
        }

        activePieces.clear();
        activePieces.push_back(seg);
        const bool segRampFlag = segIsRamp[i];

        for (size_t jIdx : candidateJuncs) {
            const auto& junc = junctions[jIdx];
            if ((junc.kind == RoadJunctionKind::OFF_RAMP_DIVERGE || junc.kind == RoadJunctionKind::ON_RAMP_MERGE) && !segRampFlag) {
                continue;
            }
            const double trimR = juncTrimR[jIdx];

            nextPieces.clear();
            for (const auto& p : activePieces) {
                const double midY = 0.5 * (p.y0 + p.y1);
                if (std::abs(midY - junc.y) >= kGradeSeparationMinM) {
                    nextPieces.push_back(p);
                    continue;
                }
                const double dx = p.x1 - p.x0;
                const double dz = p.z1 - p.z0;
                const double fx = p.x0 - junc.x;
                const double fz = p.z0 - junc.z;
                const double aCoeff = dx * dx + dz * dz;
                if (aCoeff < 1e-6) continue;

                const double bCoeff = 2.0 * (fx * dx + fz * dz);
                const double cCoeff = fx * fx + fz * fz - trimR * trimR;
                const double disc = bCoeff * bCoeff - 4.0 * aCoeff * cCoeff;
                if (disc <= 0.0) {
                    nextPieces.push_back(p);
                    continue;
                }

                const double sqrtD = std::sqrt(disc);
                const double t0 = (-bCoeff - sqrtD) / (2.0 * aCoeff);
                const double t1 = (-bCoeff + sqrtD) / (2.0 * aCoeff);
                if (t1 <= 0.0 || t0 >= 1.0) {
                    nextPieces.push_back(p);
                    continue;
                }

                const bool startInside = (t0 < 0.0);
                const bool endInside = (t1 > 1.0);
                if (startInside && endInside) {
                    outStats.trimmedSegmentsCount++;
                    continue;
                }

                if (!startInside && t0 > 0.04) {
                    const double tCut = std::clamp(t0, 0.0, 1.0);
                    const double nx = p.x0 + dx * tCut;
                    const double nz = p.z0 + dz * tCut;
                    const double segLen = std::sqrt((nx - p.x0) * (nx - p.x0) + (nz - p.z0) * (nz - p.z0));
                    if (segLen >= 2.0) {
                        const double yInterp = p.y0 + (p.y1 - p.y0) * tCut;
                        const double maxDy = segLen * ((p.tier == RoadTier::ALPINE_PASS) ? 0.082 : 0.076);
                        const double ny = (std::abs(junc.y - p.y0) <= maxDy) ? junc.y : std::clamp(yInterp, p.y0 - maxDy, p.y0 + maxDy);
                        const float bCut = p.bankAngle0 + (p.bankAngle1 - p.bankAngle0) * static_cast<float>(tCut);
                        nextPieces.push_back(makeSegment(0, p.routeName, p.tier, p.x0, p.y0, p.z0, nx, ny, nz,
                                                         p.bankAngle0, bCut * 0.5f, p.isBridge, p.isTunnel));
                        outStats.trimmedSegmentsCount++;
                    }
                }
                if (!endInside && t1 < 0.96) {
                    const double tCut = std::clamp(t1, 0.0, 1.0);
                    const double nx = p.x0 + dx * tCut;
                    const double nz = p.z0 + dz * tCut;
                    const double segLen = std::sqrt((p.x1 - nx) * (p.x1 - nx) + (p.z1 - nz) * (p.z1 - nz));
                    if (segLen >= 2.0) {
                        const double yInterp = p.y0 + (p.y1 - p.y0) * tCut;
                        const double maxDy = segLen * ((p.tier == RoadTier::ALPINE_PASS) ? 0.082 : 0.076);
                        const double ny = (std::abs(junc.y - p.y1) <= maxDy) ? junc.y : std::clamp(yInterp, p.y1 - maxDy, p.y1 + maxDy);
                        const float bCut = p.bankAngle0 + (p.bankAngle1 - p.bankAngle0) * static_cast<float>(tCut);
                        nextPieces.push_back(makeSegment(0, p.routeName, p.tier, nx, ny, nz, p.x1, p.y1, p.z1,
                                                         bCut * 0.5f, p.bankAngle1, p.isBridge, p.isTunnel));
                        outStats.trimmedSegmentsCount++;
                    }
                }
            }
            activePieces.swap(nextPieces);
            if (activePieces.empty()) break;
        }

        for (auto& piece : activePieces) {
            if (piece.lengthM >= 1.0) {
                piece.id = static_cast<int32_t>(solvedSegments.size());
                solvedSegments.push_back(std::move(piece));
            }
        }
    }

    segments = std::move(solvedSegments);

    double minFoundSpacingM = 1e9;
    int32_t spacingViolations = 0;
    for (size_t i = 0; i < junctions.size(); ++i) {
        const auto& j = junctions[i];
        if (j.kind == RoadJunctionKind::T_JUNCTION) outStats.tJunctionCount++;
        else if (j.kind == RoadJunctionKind::FOUR_WAY) outStats.fourWayCount++;
        else if (j.kind == RoadJunctionKind::ROUNDABOUT) outStats.roundaboutCount++;

        for (size_t k = i + 1; k < junctions.size(); ++k) {
            const auto& jk = junctions[k];
            if (std::abs(j.y - jk.y) >= kGradeSeparationMinM) continue;
            const double d = std::sqrt((j.x - jk.x) * (j.x - jk.x) + (j.z - jk.z) * (j.z - jk.z));
            const double edgeGap = d - (j.radiusM + jk.radiusM);
            minFoundSpacingM = std::min(minFoundSpacingM, d);
            if (edgeGap < kMinStreetJunctionSpacingM - 2.0) {
                spacingViolations++;
            }
        }
    }
    outStats.junctionCount = static_cast<int32_t>(junctions.size());
    outStats.rampGoreCount = static_cast<int32_t>(outRampGores.size());
    outStats.enforcedMinSpacingM = (minFoundSpacingM < 1e8) ? minFoundSpacingM : 0.0;
    outStats.spacingViolationCount = spacingViolations;
    outStats.remainingSurfaceOverlapCount = auditSurfaceOverlaps(segments, junctions);
}

int32_t RoadIntersectionSolver::auditSurfaceOverlaps(const std::vector<RoadPolySegment>& segments,
                                                     const std::vector<RoadJunction>& junctions) {
    int32_t overlapCount = 0;

    std::vector<int> groups(segments.size(), 0);
    for (size_t i = 0; i < segments.size(); ++i) {
        groups[i] = computeCorridorGroupId(segments[i].routeName);
    }

    std::vector<double> trimRadii(junctions.size(), 14.0);
    for (size_t j = 0; j < junctions.size(); ++j) {
        trimRadii[j] = computeJunctionTrimRadius(junctions[j]) + 3.0;
    }

    auto insideAnyJunctionApron = [&](double x, double y, double z) -> bool {
        for (size_t j = 0; j < junctions.size(); ++j) {
            if (std::abs(y - junctions[j].y) >= kGradeSeparationMinM) continue;
            const double r = trimRadii[j];
            const double dx = x - junctions[j].x, dz = z - junctions[j].z;
            if (dx * dx + dz * dz <= r * r) return true;
        }
        return false;
    };

    constexpr double kCell = 250.0;
    constexpr double kMin = -32000.0;
    constexpr int kDim = 256;
    std::unordered_map<int64_t, std::vector<size_t>> grid;
    grid.reserve(segments.size() * 2);
    for (size_t i = 0; i < segments.size(); ++i) {
        const auto& s = segments[i];
        if (s.isBridge || s.isTunnel) continue;
        const int x0 = std::clamp(static_cast<int>((std::min(s.x0, s.x1) - 12.0 - kMin) / kCell), 0, kDim - 1);
        const int x1 = std::clamp(static_cast<int>((std::max(s.x0, s.x1) + 12.0 - kMin) / kCell), 0, kDim - 1);
        const int z0 = std::clamp(static_cast<int>((std::min(s.z0, s.z1) - 12.0 - kMin) / kCell), 0, kDim - 1);
        const int z1 = std::clamp(static_cast<int>((std::max(s.z0, s.z1) + 12.0 - kMin) / kCell), 0, kDim - 1);
        for (int cz = z0; cz <= z1; ++cz) {
            for (int cx = x0; cx <= x1; ++cx) {
                grid[(static_cast<int64_t>(cz) << 16) | static_cast<int64_t>(cx)].push_back(i);
            }
        }
    }

    std::vector<uint64_t> seenPairs;
    seenPairs.reserve(128);
    for (const auto& [k, ids] : grid) {
        (void)k;
        for (size_t aPos = 0; aPos < ids.size(); ++aPos) {
            const size_t ia = ids[aPos];
            const auto& a = segments[ia];
            for (size_t bPos = aPos + 1; bPos < ids.size(); ++bPos) {
                const size_t ib = ids[bPos];
                if (sameRouteOrGroup(ia, ib, segments, groups)) continue;
                const uint64_t pKey = (ia < ib)
                    ? ((static_cast<uint64_t>(ia) << 32) | static_cast<uint64_t>(ib))
                    : ((static_cast<uint64_t>(ib) << 32) | static_cast<uint64_t>(ia));
                if (std::find(seenPairs.begin(), seenPairs.end(), pKey) != seenPairs.end()) continue;
                const auto& b = segments[ib];
                double ta = 0.0, tb = 0.0, ix = 0.0, iz = 0.0;
                if (!intersectSegments2D(a.x0, a.z0, a.x1, a.z1, b.x0, b.z0, b.x1, b.z1, ta, tb, ix, iz)) continue;
                const double ya = a.y0 + (a.y1 - a.y0) * ta;
                const double yb = b.y0 + (b.y1 - b.y0) * tb;
                if (std::abs(ya - yb) >= kGradeSeparationMinM) continue;
                if (insideAnyJunctionApron(ix, 0.5 * (ya + yb), iz)) continue;
                seenPairs.push_back(pKey);
                overlapCount++;
            }
        }
    }
    return overlapCount;
}

} // namespace gwts
