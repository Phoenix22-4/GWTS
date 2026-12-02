#include "gwts_physics_rb.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

namespace {

inline double dot3(const Vec3d& a, const Vec3d& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3d cross3(const Vec3d& a, const Vec3d& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

inline Vec3d mul3x3(const double m[9], const Vec3d& v) {
    return {
        m[0] * v.x + m[1] * v.y + m[2] * v.z,
        m[3] * v.x + m[4] * v.y + m[5] * v.z,
        m[6] * v.x + m[7] * v.y + m[8] * v.z
    };
}

void buildOrthonormalBasis(const Vec3d& n, Vec3d& t1, Vec3d& t2) {
    if (std::abs(n.x) >= 0.57735) {
        t1 = {n.y, -n.x, 0.0};
    } else {
        t1 = {0.0, n.z, -n.y};
    }
    const double len = std::sqrt(dot3(t1, t1));
    if (len > 1e-8) {
        t1.x /= len; t1.y /= len; t1.z /= len;
    } else {
        t1 = {1.0, 0.0, 0.0};
    }
    t2 = cross3(n, t1);
}

} // namespace

const PhysicsMaterialProps& getPhysicsMaterialProps(PhysicsMaterialId mat) {
    static constexpr std::array<PhysicsMaterialProps, 5> kTable{{
        {0.52f, 0.14f}, // STEEL
        {0.92f, 0.35f}, // RUBBER
        {0.75f, 0.06f}, // CONCRETE
        {0.58f, 0.22f}, // WOOD
        {0.68f, 0.05f}  // HUMAN
    }};
    return kTable[std::clamp(static_cast<int>(mat), 0, 4)];
}

Quatd Quatd::fromAxisAngle(const Vec3d& axis, double angleRad) {
    const double half = angleRad * 0.5;
    const double s = std::sin(half);
    const double len = std::sqrt(dot3(axis, axis));
    if (len < 1e-10) return identity();
    return {(axis.x / len) * s, (axis.y / len) * s, (axis.z / len) * s, std::cos(half)};
}

Quatd Quatd::fromYawPitchRoll(double yawRad, double pitchRad, double rollRad) {
    // Y-up world (+X forward, +Y up, +Z right): yaw around +Y, pitch around +Z, roll around +X
    auto mulQ = [](const Quatd& a, const Quatd& b) -> Quatd {
        return {
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
        };
    };
    const Quatd qY{0.0, std::sin(yawRad * 0.5), 0.0, std::cos(yawRad * 0.5)};
    const Quatd qP{0.0, 0.0, std::sin(pitchRad * 0.5), std::cos(pitchRad * 0.5)};
    const Quatd qR{std::sin(rollRad * 0.5), 0.0, 0.0, std::cos(rollRad * 0.5)};
    return mulQ(mulQ(qY, qP), qR).normalized();
}

Quatd Quatd::normalized() const {
    const double len = std::sqrt(x * x + y * y + z * z + w * w);
    if (len < 1e-12) return identity();
    const double inv = 1.0 / len;
    return {x * inv, y * inv, z * inv, w * inv};
}

Vec3d Quatd::rotate(const Vec3d& v) const {
    const Vec3d qv{x, y, z};
    const Vec3d uv = cross3(qv, v);
    const Vec3d uuv = cross3(qv, uv);
    return {
        v.x + 2.0 * (w * uv.x + uuv.x),
        v.y + 2.0 * (w * uv.y + uuv.y),
        v.z + 2.0 * (w * uv.z + uuv.z)
    };
}

Vec3d Quatd::unrotate(const Vec3d& v) const {
    return Quatd{-x, -y, -z, w}.rotate(v);
}

void Quatd::toRotationMatrix3(double m[9]) const {
    const double xx = x * x, yy = y * y, zz = z * z;
    const double xy = x * y, xz = x * z, yz = y * z;
    const double wx = w * x, wy = w * y, wz = w * z;
    m[0] = 1.0 - 2.0 * (yy + zz); m[1] = 2.0 * (xy - wz);       m[2] = 2.0 * (xz + wy);
    m[3] = 2.0 * (xy + wz);       m[4] = 1.0 - 2.0 * (xx + zz); m[5] = 2.0 * (yz - wx);
    m[6] = 2.0 * (xz - wy);       m[7] = 2.0 * (yz + wx);       m[8] = 1.0 - 2.0 * (xx + yy);
}

void RigidBody::configureBoxMass(double massKg, const Vec3d& extentsHalf) {
    isStatic = false;
    mass = std::max(1.0, massKg);
    invMass = 1.0 / mass;
    halfExtents = extentsHalf;
    const double sx = extentsHalf.x * 2.0;
    const double sy = extentsHalf.y * 2.0;
    const double sz = extentsHalf.z * 2.0;
    const double ix = (1.0 / 12.0) * mass * (sy * sy + sz * sz);
    const double iy = (1.0 / 12.0) * mass * (sx * sx + sz * sz);
    const double iz = (1.0 / 12.0) * mass * (sx * sx + sy * sy);
    invInertiaLocal = {1.0 / std::max(1.0, ix), 1.0 / std::max(1.0, iy), 1.0 / std::max(1.0, iz)};
}

void RigidBody::makeStaticBox(const Vec3d& position, const Vec3d& extentsHalf, PhysicsMaterialId mat) {
    isStatic = true;
    sleeping = true;
    pos = position;
    halfExtents = extentsHalf;
    mass = 0.0;
    invMass = 0.0;
    invInertiaLocal = {0.0, 0.0, 0.0};
    vel = {};
    angVel = {};
    material = mat;
}

void RigidBody::applyForce(const Vec3d& force) {
    if (isStatic) return;
    forceAccum.x += force.x;
    forceAccum.y += force.y;
    forceAccum.z += force.z;
    if (dot3(force, force) > 1e-4) wake();
}

void RigidBody::applyForceAtWorldPoint(const Vec3d& force, const Vec3d& worldPoint) {
    if (isStatic) return;
    applyForce(force);
    const Vec3d r{worldPoint.x - pos.x, worldPoint.y - pos.y, worldPoint.z - pos.z};
    const Vec3d t = cross3(r, force);
    torqueAccum.x += t.x;
    torqueAccum.y += t.y;
    torqueAccum.z += t.z;
}

void RigidBody::applyTorque(const Vec3d& torque) {
    if (isStatic) return;
    torqueAccum.x += torque.x;
    torqueAccum.y += torque.y;
    torqueAccum.z += torque.z;
    if (dot3(torque, torque) > 1e-4) wake();
}

void RigidBody::applyImpulseAtRelPos(const Vec3d& impulse, const Vec3d& relPos) {
    if (isStatic) return;
    vel.x += impulse.x * invMass;
    vel.y += impulse.y * invMass;
    vel.z += impulse.z * invMass;
    double invI[9];
    computeWorldInvInertia(invI);
    const Vec3d dL = cross3(relPos, impulse);
    const Vec3d dw = mul3x3(invI, dL);
    angVel.x += dw.x;
    angVel.y += dw.y;
    angVel.z += dw.z;
}

void RigidBody::computeWorldInvInertia(double out3x3[9]) const {
    if (isStatic) {
        std::fill(out3x3, out3x3 + 9, 0.0);
        return;
    }
    double r[9];
    orientation.toRotationMatrix3(r);
    // R * diag(invInertiaLocal) * R^T
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            out3x3[row * 3 + col] =
                r[row * 3 + 0] * invInertiaLocal.x * r[col * 3 + 0] +
                r[row * 3 + 1] * invInertiaLocal.y * r[col * 3 + 1] +
                r[row * 3 + 2] * invInertiaLocal.z * r[col * 3 + 2];
        }
    }
}

void RigidBody::wake() {
    if (isStatic) return;
    sleeping = false;
    sleepTimerSec = 0.0;
}

void RigidBodyWorld::clear() {
    bodies.clear();
    contacts.clear();
    cachedImpulses.clear();
}

int32_t RigidBodyWorld::addBody(const RigidBody& rb) {
    RigidBody copy = rb;
    copy.id = static_cast<int32_t>(bodies.size());
    bodies.push_back(copy);
    return copy.id;
}

void RigidBodyWorld::clearContacts() {
    contacts.clear();
}

void RigidBodyWorld::addContact(int32_t bodyA, int32_t bodyB,
                                const Vec3d& worldPoint, const Vec3d& normalAtoB,
                                double penetration) {
    if (bodyA < 0 || bodyB < 0 ||
        bodyA >= static_cast<int32_t>(bodies.size()) ||
        bodyB >= static_cast<int32_t>(bodies.size())) return;

    const auto& rbA = bodies[bodyA];
    const auto& rbB = bodies[bodyB];
    if (rbA.isStatic && rbB.isStatic) return;
    if ((rbA.sleeping || rbA.isStatic) && (rbB.sleeping || rbB.isStatic)) return;

    const auto& matA = getPhysicsMaterialProps(rbA.material);
    const auto& matB = getPhysicsMaterialProps(rbB.material);

    ContactConstraint c{};
    c.bodyA = bodyA;
    c.bodyB = bodyB;
    c.worldPosA = worldPoint;
    c.worldPosB = worldPoint;
    const double nLen = std::sqrt(dot3(normalAtoB, normalAtoB));
    c.normal = (nLen > 1e-9) ? Vec3d{normalAtoB.x / nLen, normalAtoB.y / nLen, normalAtoB.z / nLen} : Vec3d{0.0, 1.0, 0.0};
    c.penetration = std::max(0.0, penetration);
    c.friction = std::sqrt(static_cast<double>(matA.friction) * static_cast<double>(matB.friction));
    c.restitution = std::max(static_cast<double>(matA.restitution), static_cast<double>(matB.restitution));
    contacts.push_back(c);
}

void RigidBodyWorld::step(double dtSec) {
    if (dtSec <= 0.0) return;
    const double invDt = 1.0 / dtSec;

    // Wake bodies before gravity only on genuine relative motion (> ~0.28 m/s) or non-sleeping force application
    for (const auto& c : contacts) {
        auto& a = bodies[c.bodyA];
        auto& b = bodies[c.bodyB];
        const double relVx = b.vel.x - a.vel.x;
        const double relVy = b.vel.y - a.vel.y;
        const double relVz = b.vel.z - a.vel.z;
        const double relSpeedSq = relVx * relVx + relVy * relVy + relVz * relVz;
        if (relSpeedSq > 0.08) {
            a.wake();
            b.wake();
        }
    }

    // 1. Symplectic Euler velocity integration (v += F/m * dt, w += I^-1 * tau * dt)
    for (auto& b : bodies) {
        b.pseudoVel = {};
        b.pseudoAngVel = {};
        if (b.isStatic || b.sleeping) {
            b.forceAccum = {};
            b.torqueAccum = {};
            continue;
        }
        b.vel.x += (b.forceAccum.x * b.invMass) * dtSec;
        b.vel.y += (b.forceAccum.y * b.invMass - gravityMps2) * dtSec;
        b.vel.z += (b.forceAccum.z * b.invMass) * dtSec;

        double invI[9];
        b.computeWorldInvInertia(invI);
        // Gyroscopic stability clamped term + torque
        const Vec3d dw = mul3x3(invI, b.torqueAccum);
        b.angVel.x = std::clamp((b.angVel.x + dw.x * dtSec) * 0.996, -25.0, 25.0);
        b.angVel.y = std::clamp((b.angVel.y + dw.y * dtSec) * 0.996, -25.0, 25.0);
        b.angVel.z = std::clamp((b.angVel.z + dw.z * dtSec) * 0.996, -25.0, 25.0);

        b.forceAccum = {};
        b.torqueAccum = {};
    }

    // 2. Precompute constraint Jacobians & effective masses
    std::vector<std::array<double, 9>> invInertias(bodies.size());
    for (size_t i = 0; i < bodies.size(); ++i) {
        bodies[i].computeWorldInvInertia(invInertias[i].data());
    }

    constexpr double kSlop = 0.005;
    constexpr double kErp = 0.25;
    for (auto& c : contacts) {
        const auto& a = bodies[c.bodyA];
        const auto& b = bodies[c.bodyB];
        c.rA = {c.worldPosA.x - a.pos.x, c.worldPosA.y - a.pos.y, c.worldPosA.z - a.pos.z};
        c.rB = {c.worldPosB.x - b.pos.x, c.worldPosB.y - b.pos.y, c.worldPosB.z - b.pos.z};
        buildOrthonormalBasis(c.normal, c.tangent1, c.tangent2);

        const bool fixedA = a.isStatic || a.sleeping;
        const bool fixedB = b.isStatic || b.sleeping;
        const double invMA = fixedA ? 0.0 : a.invMass;
        const double invMB = fixedB ? 0.0 : b.invMass;

        auto effectiveMassAlong = [&](const Vec3d& dir) -> double {
            double eff = invMA + invMB;
            if (!fixedA) {
                const Vec3d rn = cross3(c.rA, dir);
                const Vec3d irn = mul3x3(invInertias[c.bodyA].data(), rn);
                eff += dot3(rn, irn);
            }
            if (!fixedB) {
                const Vec3d rn = cross3(c.rB, dir);
                const Vec3d irn = mul3x3(invInertias[c.bodyB].data(), rn);
                eff += dot3(rn, irn);
            }
            return (eff > 1e-12) ? (1.0 / eff) : 0.0;
        };

        c.normalMass = effectiveMassAlong(c.normal);
        c.tangentMass1 = effectiveMassAlong(c.tangent1);
        c.tangentMass2 = effectiveMassAlong(c.tangent2);

        const Vec3d vA{a.vel.x + cross3(a.angVel, c.rA).x, a.vel.y + cross3(a.angVel, c.rA).y, a.vel.z + cross3(a.angVel, c.rA).z};
        const Vec3d vB{b.vel.x + cross3(b.angVel, c.rB).x, b.vel.y + cross3(b.angVel, c.rB).y, b.vel.z + cross3(b.angVel, c.rB).z};
        const Vec3d vRel{vB.x - vA.x, vB.y - vA.y, vB.z - vA.z};
        const double vn = dot3(vRel, c.normal);
        c.biasVel = (vn < -1.2) ? (-c.restitution * vn) : 0.0;
        c.normalImpulse = 0.0;
        c.tangentImpulse1 = 0.0;
        c.tangentImpulse2 = 0.0;

        // Warm-start from matching previous-frame contact impulse in bodyA's local space
        const Vec3d localA = a.orientation.unrotate(c.rA);
        for (const auto& prev : cachedImpulses) {
            if (prev.bodyA == c.bodyA && prev.bodyB == c.bodyB) {
                const double dx = localA.x - prev.localPosA.x;
                const double dy = localA.y - prev.localPosA.y;
                const double dz = localA.z - prev.localPosA.z;
                if (dx * dx + dy * dy + dz * dz < 0.04) {
                    c.normalImpulse = prev.normalImpulse * 0.90;
                    c.tangentImpulse1 = prev.tangentImpulse1 * 0.80;
                    c.tangentImpulse2 = prev.tangentImpulse2 * 0.80;
                    break;
                }
            }
        }
    }

    // Apply all warm-started impulses simultaneously BEFORE iterative Gauss-Seidel passes
    for (const auto& c : contacts) {
        if (c.normalImpulse <= 0.0 && c.tangentImpulse1 == 0.0 && c.tangentImpulse2 == 0.0) continue;
        auto& a = bodies[c.bodyA];
        auto& b = bodies[c.bodyB];
        const bool fixedA = a.isStatic || a.sleeping;
        const bool fixedB = b.isStatic || b.sleeping;
        const double invMA = fixedA ? 0.0 : a.invMass;
        const double invMB = fixedB ? 0.0 : b.invMass;
        const Vec3d P{
            c.normal.x * c.normalImpulse + c.tangent1.x * c.tangentImpulse1 + c.tangent2.x * c.tangentImpulse2,
            c.normal.y * c.normalImpulse + c.tangent1.y * c.tangentImpulse1 + c.tangent2.y * c.tangentImpulse2,
            c.normal.z * c.normalImpulse + c.tangent1.z * c.tangentImpulse1 + c.tangent2.z * c.tangentImpulse2
        };
        if (!fixedA) {
            a.vel.x -= P.x * invMA; a.vel.y -= P.y * invMA; a.vel.z -= P.z * invMA;
            const Vec3d dw = mul3x3(invInertias[c.bodyA].data(), cross3(c.rA, P));
            a.angVel.x -= dw.x; a.angVel.y -= dw.y; a.angVel.z -= dw.z;
        }
        if (!fixedB) {
            b.vel.x += P.x * invMB; b.vel.y += P.y * invMB; b.vel.z += P.z * invMB;
            const Vec3d dw = mul3x3(invInertias[c.bodyB].data(), cross3(c.rB, P));
            b.angVel.x += dw.x; b.angVel.y += dw.y; b.angVel.z += dw.z;
        }
    }

    // 3. 8-Iteration Symmetric Gauss-Seidel Sequential Impulse Solver + Split-Impulse Stabilization
    const int nContacts = static_cast<int>(contacts.size());
    for (int iter = 0; iter < kSolverIterations; ++iter) {
        const bool forward = (iter % 2 == 0);
        for (int stepIdx = 0; stepIdx < nContacts; ++stepIdx) {
            const int ci = forward ? stepIdx : (nContacts - 1 - stepIdx);
            auto& c = contacts[ci];
            auto& a = bodies[c.bodyA];
            auto& b = bodies[c.bodyB];
            const bool fixedA = a.isStatic || a.sleeping;
            const bool fixedB = b.isStatic || b.sleeping;
            const double invMA = fixedA ? 0.0 : a.invMass;
            const double invMB = fixedB ? 0.0 : b.invMass;

            // Normal velocity impulse
            {
                const Vec3d wa = cross3(a.angVel, c.rA);
                const Vec3d wb = cross3(b.angVel, c.rB);
                const Vec3d vRel{(b.vel.x + wb.x) - (a.vel.x + wa.x),
                                 (b.vel.y + wb.y) - (a.vel.y + wa.y),
                                 (b.vel.z + wb.z) - (a.vel.z + wa.z)};
                const double vn = dot3(vRel, c.normal);
                double dJ = c.normalMass * (-vn + c.biasVel);
                const double oldJ = c.normalImpulse;
                c.normalImpulse = std::max(0.0, oldJ + dJ);
                dJ = c.normalImpulse - oldJ;

                const Vec3d P{c.normal.x * dJ, c.normal.y * dJ, c.normal.z * dJ};
                if (!fixedA) {
                    a.vel.x -= P.x * invMA; a.vel.y -= P.y * invMA; a.vel.z -= P.z * invMA;
                    const Vec3d dw = mul3x3(invInertias[c.bodyA].data(), cross3(c.rA, P));
                    a.angVel.x -= dw.x; a.angVel.y -= dw.y; a.angVel.z -= dw.z;
                }
                if (!fixedB) {
                    b.vel.x += P.x * invMB; b.vel.y += P.y * invMB; b.vel.z += P.z * invMB;
                    const Vec3d dw = mul3x3(invInertias[c.bodyB].data(), cross3(c.rB, P));
                    b.angVel.x += dw.x; b.angVel.y += dw.y; b.angVel.z += dw.z;
                }
            }

            // Coulomb Friction impulses along tangent1 & tangent2
            {
                const Vec3d wa = cross3(a.angVel, c.rA);
                const Vec3d wb = cross3(b.angVel, c.rB);
                const Vec3d vRel{(b.vel.x + wb.x) - (a.vel.x + wa.x),
                                 (b.vel.y + wb.y) - (a.vel.y + wa.y),
                                 (b.vel.z + wb.z) - (a.vel.z + wa.z)};
                const double maxF = c.friction * c.normalImpulse;

                auto solveTangent = [&](const Vec3d& tDir, double tMass, double& accum) {
                    const double vt = dot3(vRel, tDir);
                    double dJt = -vt * tMass;
                    const double oldJt = accum;
                    accum = std::clamp(oldJt + dJt, -maxF, maxF);
                    dJt = accum - oldJt;
                    const Vec3d P{tDir.x * dJt, tDir.y * dJt, tDir.z * dJt};
                    if (!fixedA) {
                        a.vel.x -= P.x * invMA; a.vel.y -= P.y * invMA; a.vel.z -= P.z * invMA;
                        const Vec3d dw = mul3x3(invInertias[c.bodyA].data(), cross3(c.rA, P));
                        a.angVel.x -= dw.x; a.angVel.y -= dw.y; a.angVel.z -= dw.z;
                    }
                    if (!fixedB) {
                        b.vel.x += P.x * invMB; b.vel.y += P.y * invMB; b.vel.z += P.z * invMB;
                        const Vec3d dw = mul3x3(invInertias[c.bodyB].data(), cross3(c.rB, P));
                        b.angVel.x += dw.x; b.angVel.y += dw.y; b.angVel.z += dw.z;
                    }
                };
                solveTangent(c.tangent1, c.tangentMass1, c.tangentImpulse1);
                solveTangent(c.tangent2, c.tangentMass2, c.tangentImpulse2);
            }

            // Split-impulse positional stabilization (zero artificial bounce energy added to vel!)
            if (c.penetration > kSlop) {
                const Vec3d wa = cross3(a.pseudoAngVel, c.rA);
                const Vec3d wb = cross3(b.pseudoAngVel, c.rB);
                const Vec3d pRel{(b.pseudoVel.x + wb.x) - (a.pseudoVel.x + wa.x),
                                 (b.pseudoVel.y + wb.y) - (a.pseudoVel.y + wa.y),
                                 (b.pseudoVel.z + wb.z) - (a.pseudoVel.z + wa.z)};
                const double targetSep = (kErp * (c.penetration - kSlop)) * invDt;
                const double pvn = dot3(pRel, c.normal);
                const double dJp = std::max(0.0, c.normalMass * (targetSep - pvn));
                const Vec3d P{c.normal.x * dJp, c.normal.y * dJp, c.normal.z * dJp};
                if (!fixedA) {
                    a.pseudoVel.x -= P.x * invMA; a.pseudoVel.y -= P.y * invMA; a.pseudoVel.z -= P.z * invMA;
                    const Vec3d dw = mul3x3(invInertias[c.bodyA].data(), cross3(c.rA, P));
                    a.pseudoAngVel.x -= dw.x; a.pseudoAngVel.y -= dw.y; a.pseudoAngVel.z -= dw.z;
                }
                if (!fixedB) {
                    b.pseudoVel.x += P.x * invMB; b.pseudoVel.y += P.y * invMB; b.pseudoVel.z += P.z * invMB;
                    const Vec3d dw = mul3x3(invInertias[c.bodyB].data(), cross3(c.rB, P));
                    b.pseudoAngVel.x += dw.x; b.pseudoAngVel.y += dw.y; b.pseudoAngVel.z += dw.z;
                }
            }
        }
    }

    // Persist active contact impulses for next step warm-starting
    if (!contacts.empty()) {
        cachedImpulses.clear();
        cachedImpulses.reserve(contacts.size());
        for (const auto& c : contacts) {
            cachedImpulses.push_back({
                c.bodyA,
                c.bodyB,
                bodies[c.bodyA].orientation.unrotate(c.rA),
                c.normalImpulse,
                c.tangentImpulse1,
                c.tangentImpulse2
            });
        }
    }

    // 4. Integrate positions + quaternion orientations + sleep island check
    for (auto& b : bodies) {
        if (b.isStatic || b.sleeping) continue;

        b.pos.x += (b.vel.x + b.pseudoVel.x) * dtSec;
        b.pos.y += (b.vel.y + b.pseudoVel.y) * dtSec;
        b.pos.z += (b.vel.z + b.pseudoVel.z) * dtSec;

        const Vec3d totW{
            b.angVel.x + b.pseudoAngVel.x,
            b.angVel.y + b.pseudoAngVel.y,
            b.angVel.z + b.pseudoAngVel.z
        };
        const double wMag = std::sqrt(dot3(totW, totW));
        if (wMag > 1e-8) {
            const Quatd dq = Quatd::fromAxisAngle(totW, wMag * dtSec);
            // q' = dq * q
            Quatd res{
                dq.w * b.orientation.x + dq.x * b.orientation.w + dq.y * b.orientation.z - dq.z * b.orientation.y,
                dq.w * b.orientation.y - dq.x * b.orientation.z + dq.y * b.orientation.w + dq.z * b.orientation.x,
                dq.w * b.orientation.z + dq.x * b.orientation.y - dq.y * b.orientation.x + dq.z * b.orientation.w,
                dq.w * b.orientation.w - dq.x * b.orientation.x - dq.y * b.orientation.y - dq.z * b.orientation.z
            };
            b.orientation = res.normalized();
        }

        const double vMagSq = dot3(b.vel, b.vel);
        const double wMagSq = dot3(b.angVel, b.angVel);
        if (b.allowSleep && vMagSq < 0.045 * 0.045 && wMagSq < 0.045 * 0.045) {
            b.sleepTimerSec += dtSec;
            if (b.sleepTimerSec >= 0.8) {
                b.sleeping = true;
                b.vel = {};
                b.angVel = {};
            }
        } else {
            b.sleepTimerSec = 0.0;
        }
    }
}

double RigidBodyWorld::totalKineticEnergy() const {
    double ke = 0.0;
    for (const auto& b : bodies) {
        if (b.isStatic || b.sleeping) continue;
        ke += 0.5 * b.mass * dot3(b.vel, b.vel);
    }
    return ke;
}

} // namespace gwts
