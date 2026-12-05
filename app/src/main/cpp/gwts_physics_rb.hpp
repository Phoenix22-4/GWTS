#pragma once

#include "gwts_math.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace gwts {

enum class PhysicsMaterialId : int32_t {
    STEEL = 0,
    RUBBER = 1,
    CONCRETE = 2,
    WOOD = 3,
    HUMAN = 4
};

struct PhysicsMaterialProps {
    float friction;
    float restitution;
};

const PhysicsMaterialProps& getPhysicsMaterialProps(PhysicsMaterialId mat);

struct Quatd {
    double x = 0.0, y = 0.0, z = 0.0, w = 1.0;

    static Quatd identity() { return {0.0, 0.0, 0.0, 1.0}; }
    static Quatd fromAxisAngle(const Vec3d& axis, double angleRad);
    static Quatd fromYawPitchRoll(double yawRad, double pitchRad, double rollRad);

    Quatd normalized() const;
    Vec3d rotate(const Vec3d& v) const;
    Vec3d unrotate(const Vec3d& v) const;
    void toRotationMatrix3(double out3x3[9]) const;

    inline Quatd operator*(const Quatd& b) const {
        return {
            w * b.x + x * b.w + y * b.z - z * b.y,
            w * b.y - x * b.z + y * b.w + z * b.x,
            w * b.z + x * b.y - y * b.x + z * b.w,
            w * b.w - x * b.x - y * b.y - z * b.z
        };
    }
};

struct RigidBody {
    int32_t id = 0;
    Vec3d pos{};
    Quatd orientation = Quatd::identity();
    Vec3d vel{};
    Vec3d angVel{};
    Vec3d forceAccum{};
    Vec3d torqueAccum{};
    Vec3d pseudoVel{};
    Vec3d pseudoAngVel{};

    double mass = 1600.0;
    double invMass = 1.0 / 1600.0;
    Vec3d invInertiaLocal{1.0 / 2500.0, 1.0 / 4500.0, 1.0 / 1200.0};
    Vec3d halfExtents{1.2, 0.9, 2.4};

    PhysicsMaterialId material = PhysicsMaterialId::STEEL;
    bool isStatic = false;
    bool allowSleep = true;
    bool sleeping = false;
    double sleepTimerSec = 0.0;

    void configureBoxMass(double massKg, const Vec3d& extentsHalf);
    void makeStaticBox(const Vec3d& position, const Vec3d& extentsHalf, PhysicsMaterialId mat = PhysicsMaterialId::CONCRETE);
    void applyForce(const Vec3d& force);
    void applyForceAtWorldPoint(const Vec3d& force, const Vec3d& worldPoint);
    void applyTorque(const Vec3d& torque);
    void applyImpulseAtRelPos(const Vec3d& impulse, const Vec3d& relPos);
    void computeWorldInvInertia(double out3x3[9]) const;
    void wake();
};

struct ContactConstraint {
    int32_t bodyA = -1;
    int32_t bodyB = -1;
    Vec3d worldPosA{};
    Vec3d worldPosB{};
    Vec3d normal{}; // Points from A to B
    double penetration = 0.0;
    double normalImpulse = 0.0;
    double tangentImpulse1 = 0.0;
    double tangentImpulse2 = 0.0;
    double restitution = 0.1;
    double friction = 0.6;
    Vec3d rA{};
    Vec3d rB{};
    Vec3d tangent1{};
    Vec3d tangent2{};
    double normalMass = 0.0;
    double tangentMass1 = 0.0;
    double tangentMass2 = 0.0;
    double biasVel = 0.0;
};

struct CachedContactImpulse {
    int32_t bodyA = -1;
    int32_t bodyB = -1;
    Vec3d localPosA{};
    double normalImpulse = 0.0;
    double tangentImpulse1 = 0.0;
    double tangentImpulse2 = 0.0;
};

class RigidBodyWorld {
public:
    static constexpr int kSolverIterations = 8;
    static constexpr double kGravityMps2 = 9.81;

    std::vector<RigidBody> bodies;
    std::vector<ContactConstraint> contacts;
    std::vector<CachedContactImpulse> cachedImpulses;
    double gravityMps2 = kGravityMps2;

    void clear();
    int32_t addBody(const RigidBody& rb);
    void clearContacts();
    void addContact(int32_t bodyA, int32_t bodyB,
                    const Vec3d& worldPoint, const Vec3d& normalAtoB,
                    double penetration);

    // Runs Symplectic Euler integration, 8-iteration sequential impulse solver with warm-starting, split impulse, and sleeping islands.
    void step(double dtSec);
    double totalKineticEnergy() const;
};

} // namespace gwts
