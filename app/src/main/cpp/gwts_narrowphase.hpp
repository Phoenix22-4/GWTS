#pragma once

#include "gwts_physics_rb.hpp"
#include <array>
#include <cstdint>

namespace gwts {

enum class ColliderKind : int32_t {
    BOX = 0,
    SPHERE = 1,
    CAPSULE = 2,
    CONVEX_HULL = 3
};

struct ConvexHullData {
    static constexpr int kMaxVertices = 16;
    std::array<Vec3d, kMaxVertices> vertices{};
    int32_t vertexCount = 0;

    void initTaperedVehicleHull(const Vec3d& halfExtents, double hoodSlopeFactor = 0.25);
};

struct ColliderShape {
    ColliderKind kind = ColliderKind::BOX;
    Vec3d localOffset{};
    Vec3d halfExtents{1.0, 0.8, 2.0};
    double radius = 0.5;
    double halfHeight = 0.6; // Capsule Y half-segment
    ConvexHullData hull{};
};

struct NarrowphaseContact {
    Vec3d worldPoint{};
    Vec3d normalAtoB{};
    double penetration = 0.0;
    bool hit = false;
    bool isSpeculative = false;
};

struct NarrowphaseManifold {
    static constexpr int kMaxPoints = 4;
    std::array<NarrowphaseContact, kMaxPoints> points{};
    int32_t pointCount = 0;
    Vec3d normalAtoB{};
};

class NarrowphaseSolver {
public:
    static bool testBoxBoxSAT(const RigidBody& a, const Vec3d& extentsA,
                              const RigidBody& b, const Vec3d& extentsB,
                              NarrowphaseManifold& outManifold);

    static bool testSphereBox(const Vec3d& sphereCenter, double radius,
                              const RigidBody& boxBody, const Vec3d& boxExtents,
                              NarrowphaseContact& outContact);

    static bool testCapsuleBox(const Vec3d& capPos, const Quatd& capOri, double capRadius, double capHalfHeight,
                               const RigidBody& boxBody, const Vec3d& boxExtents,
                               NarrowphaseContact& outContact);

    static bool testGjkEpaConvex(const ConvexHullData& hullA, const Vec3d& posA, const Quatd& oriA,
                                 const ConvexHullData& hullB, const Vec3d& posB, const Quatd& oriB,
                                 NarrowphaseContact& outContact);

    // Swept speculative CCD test along relative motion vRel * dtSec so 200 km/h collisions never tunnel.
    static bool sweptSpeculativeBoxBox(const RigidBody& movingA, const Vec3d& extentsA,
                                       const RigidBody& targetB, const Vec3d& extentsB,
                                       double dtSec, double marginM,
                                       NarrowphaseManifold& outManifold);
};

} // namespace gwts
