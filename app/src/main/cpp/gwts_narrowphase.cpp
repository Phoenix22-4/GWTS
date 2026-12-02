#include "gwts_narrowphase.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

namespace {

inline double dot(const Vec3d& a, const Vec3d& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3d cross(const Vec3d& a, const Vec3d& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

inline Vec3d sub(const Vec3d& a, const Vec3d& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3d add(const Vec3d& a, const Vec3d& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3d mul(const Vec3d& a, double s) { return {a.x * s, a.y * s, a.z * s}; }

inline Vec3d normalizeSafe(const Vec3d& v, const Vec3d& fallback = {0.0, 1.0, 0.0}) {
    const double l2 = dot(v, v);
    if (l2 < 1e-14) return fallback;
    const double inv = 1.0 / std::sqrt(l2);
    return {v.x * inv, v.y * inv, v.z * inv};
}

Vec3d supportConvex(const ConvexHullData& hull, const Vec3d& pos, const Quatd& ori, const Vec3d& worldDir) {
    const Vec3d localDir = ori.unrotate(worldDir);
    int bestIdx = 0;
    double bestDot = -1e18;
    for (int i = 0; i < hull.vertexCount; ++i) {
        const double d = dot(hull.vertices[i], localDir);
        if (d > bestDot) {
            bestDot = d;
            bestIdx = i;
        }
    }
    return add(pos, ori.rotate(hull.vertices[bestIdx]));
}

struct MinkowskiPt {
    Vec3d v{};
    Vec3d supA{};
    Vec3d supB{};
};

MinkowskiPt supportMinkowski(const ConvexHullData& hullA, const Vec3d& posA, const Quatd& oriA,
                             const ConvexHullData& hullB, const Vec3d& posB, const Quatd& oriB,
                             const Vec3d& dir) {
    const Vec3d sa = supportConvex(hullA, posA, oriA, dir);
    const Vec3d sb = supportConvex(hullB, posB, oriB, mul(dir, -1.0));
    return {sub(sa, sb), sa, sb};
}

bool updateSimplexGjk(std::array<MinkowskiPt, 4>& s, int& count, Vec3d& dir) {
    if (count == 2) {
        const Vec3d a = s[1].v, b = s[0].v;
        const Vec3d ab = sub(b, a), ao = mul(a, -1.0);
        if (dot(ab, ao) > 0.0) {
            dir = cross(cross(ab, ao), ab);
            if (dot(dir, dir) < 1e-12) dir = {0.0, 1.0, 0.0};
        } else {
            s[0] = s[1]; count = 1;
            dir = ao;
        }
        return false;
    }
    if (count == 3) {
        const Vec3d a = s[2].v, b = s[1].v, c = s[0].v;
        const Vec3d ab = sub(b, a), ac = sub(c, a), ao = mul(a, -1.0);
        const Vec3d abc = cross(ab, ac);
        if (dot(cross(abc, ac), ao) > 0.0) {
            if (dot(ac, ao) > 0.0) {
                s[1] = s[2]; count = 2;
                dir = cross(cross(ac, ao), ac);
            } else {
                s[0] = s[1]; s[1] = s[2]; count = 2;
                return updateSimplexGjk(s, count, dir);
            }
        } else if (dot(cross(ab, abc), ao) > 0.0) {
            s[0] = s[1]; s[1] = s[2]; count = 2;
            return updateSimplexGjk(s, count, dir);
        } else if (dot(abc, ao) > 0.0) {
            dir = abc;
        } else {
            std::swap(s[0], s[1]);
            dir = mul(abc, -1.0);
        }
        return false;
    }
    if (count == 4) {
        const Vec3d a = s[3].v, b = s[2].v, c = s[1].v, d = s[0].v;
        const Vec3d ab = sub(b, a), ac = sub(c, a), ad = sub(d, a), ao = mul(a, -1.0);
        const Vec3d abc = cross(ab, ac), acd = cross(ac, ad), adb = cross(ad, ab);
        if (dot(abc, ao) > 0.0) {
            s[0] = s[1]; s[1] = s[2]; s[2] = s[3]; count = 3;
            return updateSimplexGjk(s, count, dir);
        }
        if (dot(acd, ao) > 0.0) {
            s[2] = s[3]; count = 3;
            return updateSimplexGjk(s, count, dir);
        }
        if (dot(adb, ao) > 0.0) {
            s[1] = s[0]; s[0] = s[2]; s[2] = s[3]; count = 3;
            return updateSimplexGjk(s, count, dir);
        }
        return true;
    }
    return false;
}

} // namespace

void ConvexHullData::initTaperedVehicleHull(const Vec3d& h, double hoodSlopeFactor) {
    vertexCount = 8;
    const double hoodH = h.y * (1.0 - std::clamp(hoodSlopeFactor, 0.0, 0.6));
    const double frontW = h.x * 0.90;
    vertices[0] = {-h.x,   -h.y,   -h.z};
    vertices[1] = { h.x,   -h.y,   -h.z};
    vertices[2] = { h.x,    h.y,   -h.z};
    vertices[3] = {-h.x,    h.y,   -h.z};
    vertices[4] = {-frontW,-h.y,    h.z};
    vertices[5] = { frontW,-h.y,    h.z};
    vertices[6] = { frontW, hoodH,  h.z};
    vertices[7] = {-frontW, hoodH,  h.z};
}

bool NarrowphaseSolver::testBoxBoxSAT(const RigidBody& a, const Vec3d& ea,
                                      const RigidBody& b, const Vec3d& eb,
                                      NarrowphaseManifold& outManifold) {
    outManifold.pointCount = 0;

    double ra[9], rb[9];
    a.orientation.toRotationMatrix3(ra);
    b.orientation.toRotationMatrix3(rb);
    const Vec3d axisA[3] = {
        {ra[0], ra[3], ra[6]},
        {ra[1], ra[4], ra[7]},
        {ra[2], ra[5], ra[8]}
    };
    const Vec3d axisB[3] = {
        {rb[0], rb[3], rb[6]},
        {rb[1], rb[4], rb[7]},
        {rb[2], rb[5], rb[8]}
    };
    const double halfA[3] = {ea.x, ea.y, ea.z};
    const double halfB[3] = {eb.x, eb.y, eb.z};

    const Vec3d d = sub(b.pos, a.pos);
    double minPen = 1e18;
    Vec3d bestAxis{0.0, 1.0, 0.0};

    auto checkAxis = [&](const Vec3d& axRaw) -> bool {
        const double l2 = dot(axRaw, axRaw);
        if (l2 < 1e-10) return true;
        const Vec3d ax = mul(axRaw, 1.0 / std::sqrt(l2));
        const double projA =
            halfA[0] * std::abs(dot(ax, axisA[0])) +
            halfA[1] * std::abs(dot(ax, axisA[1])) +
            halfA[2] * std::abs(dot(ax, axisA[2]));
        const double projB =
            halfB[0] * std::abs(dot(ax, axisB[0])) +
            halfB[1] * std::abs(dot(ax, axisB[1])) +
            halfB[2] * std::abs(dot(ax, axisB[2]));
        const double dist = std::abs(dot(d, ax));
        const double pen = (projA + projB) - dist;
        if (pen < 0.0) return false;
        if (pen < minPen) {
            minPen = pen;
            bestAxis = (dot(d, ax) >= 0.0) ? ax : mul(ax, -1.0);
        }
        return true;
    };

    for (int i = 0; i < 3; ++i) if (!checkAxis(axisA[i])) return false;
    for (int i = 0; i < 3; ++i) if (!checkAxis(axisB[i])) return false;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (!checkAxis(cross(axisA[i], axisB[j]))) return false;
        }
    }

    outManifold.normalAtoB = bestAxis;

    // Clip incident box face against reference box face for a rock-solid 4-point manifold
    // independent of box size ratio (e.g. 1m box on 40m static floor).
    int bestAxisA = 0, bestAxisB = 0;
    double maxDotA = -1.0, maxDotB = -1.0;
    for (int k = 0; k < 3; ++k) {
        const double da = std::abs(dot(axisA[k], bestAxis));
        const double db = std::abs(dot(axisB[k], bestAxis));
        if (da > maxDotA) { maxDotA = da; bestAxisA = k; }
        if (db > maxDotB) { maxDotB = db; bestAxisB = k; }
    }

    const int aT1 = (bestAxisA + 1) % 3, aT2 = (bestAxisA + 2) % 3;
    const int bT1 = (bestAxisB + 1) % 3, bT2 = (bestAxisB + 2) % 3;
    const double areaA = halfA[aT1] * halfA[aT2];
    const double areaB = halfB[bT1] * halfB[bT2];

    // Prefer better-aligned face as reference; break ties by choosing the larger footprint as reference
    // so the smaller box's face becomes the clipped incident polygon.
    bool useAAsRef = (maxDotA > maxDotB + 0.02);
    if (std::abs(maxDotA - maxDotB) <= 0.02) {
        useAAsRef = (areaA >= areaB);
    }

    const Vec3d refPos = useAAsRef ? a.pos : b.pos;
    const Vec3d incPos = useAAsRef ? b.pos : a.pos;
    const Vec3d* refAxes = useAAsRef ? axisA : axisB;
    const Vec3d* incAxes = useAAsRef ? axisB : axisA;
    const double* refHalf = useAAsRef ? halfA : halfB;
    const double* incHalf = useAAsRef ? halfB : halfA;
    const int refFaceIdx = useAAsRef ? bestAxisA : bestAxisB;

    // Outward normal of the reference face pointing toward the incident box
    const Vec3d refDirTowardInc = useAAsRef ? bestAxis : mul(bestAxis, -1.0);
    const double refSign = (dot(refAxes[refFaceIdx], refDirTowardInc) >= 0.0) ? 1.0 : -1.0;
    const Vec3d refNormal = mul(refAxes[refFaceIdx], refSign);
    const Vec3d refCenter = add(refPos, mul(refNormal, refHalf[refFaceIdx]));

    // Pick incident face most anti-parallel to refNormal
    int incFaceIdx = 0;
    double minIncDot = 1e18;
    double incSign = 1.0;
    for (int k = 0; k < 3; ++k) {
        const double fd = dot(incAxes[k], refNormal);
        if (fd < minIncDot) { minIncDot = fd; incFaceIdx = k; incSign = 1.0; }
        if (-fd < minIncDot) { minIncDot = -fd; incFaceIdx = k; incSign = -1.0; }
    }
    const int iT1 = (incFaceIdx + 1) % 3;
    const int iT2 = (incFaceIdx + 2) % 3;
    const Vec3d incCenter = add(incPos, mul(incAxes[incFaceIdx], incSign * incHalf[incFaceIdx]));

    std::array<Vec3d, 8> poly{};
    int polyCount = 4;
    poly[0] = add(incCenter, add(mul(incAxes[iT1], -incHalf[iT1]), mul(incAxes[iT2], -incHalf[iT2])));
    poly[1] = add(incCenter, add(mul(incAxes[iT1],  incHalf[iT1]), mul(incAxes[iT2], -incHalf[iT2])));
    poly[2] = add(incCenter, add(mul(incAxes[iT1],  incHalf[iT1]), mul(incAxes[iT2],  incHalf[iT2])));
    poly[3] = add(incCenter, add(mul(incAxes[iT1], -incHalf[iT1]), mul(incAxes[iT2],  incHalf[iT2])));

    // Sutherland-Hodgman clip against the 4 tangent side planes of reference face
    const int rT1 = (refFaceIdx + 1) % 3;
    const int rT2 = (refFaceIdx + 2) % 3;
    const Vec3d planeNormals[4] = {
        refAxes[rT1], mul(refAxes[rT1], -1.0),
        refAxes[rT2], mul(refAxes[rT2], -1.0)
    };
    const double planeOffsets[4] = {
        refHalf[rT1] + 0.005, refHalf[rT1] + 0.005,
        refHalf[rT2] + 0.005, refHalf[rT2] + 0.005
    };

    for (int pl = 0; pl < 4 && polyCount > 0; ++pl) {
        std::array<Vec3d, 8> outPoly{};
        int outCount = 0;
        const Vec3d n = planeNormals[pl];
        const double maxD = planeOffsets[pl];
        for (int i = 0; i < polyCount; ++i) {
            const Vec3d& cur = poly[i];
            const Vec3d& prev = poly[(i + polyCount - 1) % polyCount];
            const double dCur = dot(sub(cur, refCenter), n) - maxD;
            const double dPrev = dot(sub(prev, refCenter), n) - maxD;
            const bool curIn = (dCur <= 0.0);
            const bool prevIn = (dPrev <= 0.0);
            if (curIn != prevIn && std::abs(dCur - dPrev) > 1e-12 && outCount < 8) {
                const double t = std::clamp(dPrev / (dPrev - dCur), 0.0, 1.0);
                outPoly[outCount++] = add(prev, mul(sub(cur, prev), t));
            }
            if (curIn && outCount < 8) {
                outPoly[outCount++] = cur;
            }
        }
        poly = outPoly;
        polyCount = outCount;
    }

    // Filter clipped vertices penetrating (or nearly touching) reference plane, cap to 4 well-spaced points
    std::array<std::pair<Vec3d, double>, 8> candidates{};
    int candCount = 0;
    for (int i = 0; i < polyCount; ++i) {
        const double depth = dot(sub(refCenter, poly[i]), refNormal);
        if (depth >= -0.025) {
            candidates[candCount++] = {poly[i], std::max(0.0, depth)};
        }
    }

    if (candCount > 4) {
        // Uniformly pick 4 spread corners around the clipped convex polygon
        for (int k = 0; k < 4; ++k) {
            const int idx = (k * candCount) / 4;
            NarrowphaseContact& pt = outManifold.points[outManifold.pointCount++];
            pt.worldPoint = candidates[idx].first;
            pt.normalAtoB = bestAxis;
            pt.penetration = std::max(minPen, candidates[idx].second);
            pt.hit = true;
        }
    } else {
        for (int k = 0; k < candCount; ++k) {
            NarrowphaseContact& pt = outManifold.points[outManifold.pointCount++];
            pt.worldPoint = candidates[k].first;
            pt.normalAtoB = bestAxis;
            pt.penetration = std::max(minPen, candidates[k].second);
            pt.hit = true;
        }
    }

    if (outManifold.pointCount == 0) {
        // Fallback for edge-edge contacts: clamp each box center into the opposing box bounds
        const Vec3d relBInA = a.orientation.unrotate(sub(b.pos, a.pos));
        const Vec3d clampedA{
            std::clamp(relBInA.x, -ea.x, ea.x),
            std::clamp(relBInA.y, -ea.y, ea.y),
            std::clamp(relBInA.z, -ea.z, ea.z)
        };
        const Vec3d relAInB = b.orientation.unrotate(sub(a.pos, b.pos));
        const Vec3d clampedB{
            std::clamp(relAInB.x, -eb.x, eb.x),
            std::clamp(relAInB.y, -eb.y, eb.y),
            std::clamp(relAInB.z, -eb.z, eb.z)
        };
        const Vec3d pA = add(a.pos, a.orientation.rotate(clampedA));
        const Vec3d pB = add(b.pos, b.orientation.rotate(clampedB));
        NarrowphaseContact& pt = outManifold.points[outManifold.pointCount++];
        pt.worldPoint = mul(add(pA, pB), 0.5);
        pt.normalAtoB = bestAxis;
        pt.penetration = minPen;
        pt.hit = true;
    }
    return true;
}

bool NarrowphaseSolver::testSphereBox(const Vec3d& sphereCenter, double radius,
                                      const RigidBody& boxBody, const Vec3d& boxExtents,
                                      NarrowphaseContact& outContact) {
    outContact.hit = false;
    const Vec3d rel = boxBody.orientation.unrotate(sub(sphereCenter, boxBody.pos));
    const Vec3d clamped{
        std::clamp(rel.x, -boxExtents.x, boxExtents.x),
        std::clamp(rel.y, -boxExtents.y, boxExtents.y),
        std::clamp(rel.z, -boxExtents.z, boxExtents.z)
    };
    const Vec3d diff = sub(rel, clamped);
    const double d2 = dot(diff, diff);
    if (d2 > radius * radius) return false;

    const double dist = std::sqrt(d2);
    Vec3d localN{0.0, 1.0, 0.0};
    double pen = radius - dist;
    if (dist > 1e-7) {
        localN = mul(diff, 1.0 / dist);
    } else {
        // Sphere center inside box -> pick shallowest face exit
        const double px = boxExtents.x - std::abs(rel.x);
        const double py = boxExtents.y - std::abs(rel.y);
        const double pz = boxExtents.z - std::abs(rel.z);
        if (px < py && px < pz) { localN = {rel.x >= 0.0 ? 1.0 : -1.0, 0.0, 0.0}; pen = radius + px; }
        else if (py < pz)       { localN = {0.0, rel.y >= 0.0 ? 1.0 : -1.0, 0.0}; pen = radius + py; }
        else                    { localN = {0.0, 0.0, rel.z >= 0.0 ? 1.0 : -1.0}; pen = radius + pz; }
    }
    outContact.hit = true;
    outContact.penetration = pen;
    // Normal points from box -> sphere
    outContact.normalAtoB = boxBody.orientation.rotate(localN);
    outContact.worldPoint = add(boxBody.pos, boxBody.orientation.rotate(clamped));
    return true;
}

bool NarrowphaseSolver::testCapsuleBox(const Vec3d& capPos, const Quatd& capOri, double capRadius, double capHalfHeight,
                                       const RigidBody& boxBody, const Vec3d& boxExtents,
                                       NarrowphaseContact& outContact) {
    outContact.hit = false;
    const Vec3d up = capOri.rotate({0.0, 1.0, 0.0});
    const Vec3d p0 = sub(capPos, mul(up, capHalfHeight));
    const Vec3d p1 = add(capPos, mul(up, capHalfHeight));

    double bestPen = -1.0;
    NarrowphaseContact bestC{};
    for (int s = 0; s <= 4; ++s) {
        const double t = static_cast<double>(s) / 4.0;
        const Vec3d p{p0.x + (p1.x - p0.x) * t, p0.y + (p1.y - p0.y) * t, p0.z + (p1.z - p0.z) * t};
        NarrowphaseContact c{};
        if (testSphereBox(p, capRadius, boxBody, boxExtents, c) && c.penetration > bestPen) {
            bestPen = c.penetration;
            bestC = c;
        }
    }
    if (bestPen > 0.0) {
        outContact = bestC;
        return true;
    }
    return false;
}

bool NarrowphaseSolver::testGjkEpaConvex(const ConvexHullData& hullA, const Vec3d& posA, const Quatd& oriA,
                                         const ConvexHullData& hullB, const Vec3d& posB, const Quatd& oriB,
                                         NarrowphaseContact& outContact) {
    outContact.hit = false;
    if (hullA.vertexCount <= 0 || hullB.vertexCount <= 0) return false;

    std::array<MinkowskiPt, 4> simplex{};
    Vec3d dir = sub(posB, posA);
    if (dot(dir, dir) < 1e-8) dir = {1.0, 0.0, 0.0};

    simplex[0] = supportMinkowski(hullA, posA, oriA, hullB, posB, oriB, dir);
    int count = 1;
    dir = mul(simplex[0].v, -1.0);

    bool intersecting = false;
    for (int iter = 0; iter < 24; ++iter) {
        if (dot(dir, dir) < 1e-12) { intersecting = true; break; }
        const MinkowskiPt pt = supportMinkowski(hullA, posA, oriA, hullB, posB, oriB, dir);
        if (dot(pt.v, dir) < 0.0) return false;
        simplex[count++] = pt;
        if (updateSimplexGjk(simplex, count, dir)) {
            intersecting = true;
            break;
        }
    }
    if (!intersecting || count < 4) return false;

    // Zero-allocation fixed-capacity EPA expansion (max 64 vertices, 64 faces)
    constexpr int kMaxVerts = 48;
    constexpr int kMaxFaces = 64;
    std::array<MinkowskiPt, kMaxVerts> verts{};
    int vertCount = 4;
    for (int i = 0; i < 4; ++i) verts[i] = simplex[i];

    struct EpaFace { int i0, i1, i2; Vec3d normal; double dist; bool alive; };
    std::array<EpaFace, kMaxFaces> faces{};
    int faceCount = 4;
    auto initFace = [&](int idx, int a, int b, int c) {
        Vec3d n = normalizeSafe(cross(sub(verts[b].v, verts[a].v), sub(verts[c].v, verts[a].v)));
        double d = dot(n, verts[a].v);
        if (d < 0.0) { std::swap(b, c); n = mul(n, -1.0); d = -d; }
        faces[idx] = {a, b, c, n, d, true};
    };
    initFace(0, 0, 1, 2);
    initFace(1, 0, 2, 3);
    initFace(2, 0, 3, 1);
    initFace(3, 1, 3, 2);

    Vec3d bestNormal = faces[0].normal;
    double bestDist = faces[0].dist;
    Vec3d bestPoint = mul(add(verts[0].supA, verts[0].supB), 0.5);

    for (int step = 0; step < 18 && vertCount < kMaxVerts; ++step) {
        int minFace = -1;
        double minD = 1e18;
        for (int f = 0; f < faceCount; ++f) {
            if (faces[f].alive && faces[f].dist < minD) {
                minD = faces[f].dist;
                minFace = f;
            }
        }
        if (minFace < 0) break;
        const auto& mf = faces[minFace];
        bestNormal = mf.normal;
        bestDist = mf.dist;
        bestPoint = mul(add(verts[mf.i0].supA, verts[mf.i0].supB), 0.5);

        const MinkowskiPt sup = supportMinkowski(hullA, posA, oriA, hullB, posB, oriB, mf.normal);
        const double sDist = dot(mf.normal, sup.v);
        if (sDist - mf.dist < 1e-4) break;

        // Collect boundary edges of faces visible from `sup`
        std::array<std::pair<int, int>, 64> edges{};
        int edgeCount = 0;
        auto toggleEdge = [&](int a, int b) {
            for (int e = 0; e < edgeCount; ++e) {
                if (edges[e].first == b && edges[e].second == a) {
                    edges[e] = edges[--edgeCount];
                    return;
                }
            }
            if (edgeCount < 64) edges[edgeCount++] = {a, b};
        };

        for (int f = 0; f < faceCount; ++f) {
            if (!faces[f].alive) continue;
            if (dot(faces[f].normal, sub(sup.v, verts[faces[f].i0].v)) > 0.0) {
                toggleEdge(faces[f].i0, faces[f].i1);
                toggleEdge(faces[f].i1, faces[f].i2);
                toggleEdge(faces[f].i2, faces[f].i0);
                faces[f].alive = false;
            }
        }
        const int newIdx = vertCount++;
        verts[newIdx] = sup;
        for (int e = 0; e < edgeCount && faceCount < kMaxFaces; ++e) {
            // Compact into dead slot if available
            int slot = faceCount;
            for (int f = 0; f < faceCount; ++f) {
                if (!faces[f].alive) { slot = f; break; }
            }
            if (slot == faceCount) faceCount++;
            initFace(slot, edges[e].first, edges[e].second, newIdx);
        }
    }

    outContact.hit = true;
    outContact.normalAtoB = bestNormal;
    outContact.penetration = std::max(0.0, bestDist);
    outContact.worldPoint = bestPoint;
    return true;
}

bool NarrowphaseSolver::sweptSpeculativeBoxBox(const RigidBody& movingA, const Vec3d& extentsA,
                                               const RigidBody& targetB, const Vec3d& extentsB,
                                               double dtSec, double marginM,
                                               NarrowphaseManifold& outManifold) {
    // 1. Direct overlap at current state
    if (testBoxBoxSAT(movingA, extentsA, targetB, extentsB, outManifold)) {
        return true;
    }

    // 2. Swept speculative test over sub-steps up to vRel * dt + marginM
    const Vec3d relVel = sub(movingA.vel, targetB.vel);
    const double relSpeed = std::sqrt(dot(relVel, relVel));
    const double sweepDist = relSpeed * dtSec;
    if (sweepDist + marginM <= 1e-4) return false;

    const int subSteps = std::clamp(static_cast<int>(std::ceil(sweepDist / std::max(0.15, std::min(extentsA.x, extentsA.z) * 0.5))), 1, 16);
    RigidBody probeA = movingA;
    for (int s = 1; s <= subSteps; ++s) {
        const double frac = static_cast<double>(s) / static_cast<double>(subSteps);
        probeA.pos = add(movingA.pos, mul(relVel, dtSec * frac));
        const Vec3d inflatedA{extentsA.x + marginM, extentsA.y + marginM, extentsA.z + marginM};
        if (testBoxBoxSAT(probeA, inflatedA, targetB, extentsB, outManifold)) {
            for (int i = 0; i < outManifold.pointCount; ++i) {
                outManifold.points[i].isSpeculative = true;
            }
            return true;
        }
    }
    return false;
}

} // namespace gwts
