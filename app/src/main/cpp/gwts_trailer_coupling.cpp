#include "gwts_trailer_coupling.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

namespace {
double wrapAngle(double a) {
    a = std::fmod(a + kPi, 2.0 * kPi);
    if (a < 0.0) a += 2.0 * kPi;
    return a - kPi;
}

double extractBodyYawRad(const Quatd& q) {
    const Vec3d fwd = q.rotate({1.0, 0.0, 0.0});
    return std::atan2(-fwd.z, fwd.x);
}

void applyAngularImpulse(RigidBody& b, const Vec3d& angImp) {
    if (b.isStatic) return;
    double invI[9];
    b.computeWorldInvInertia(invI);
    b.angVel.x += invI[0] * angImp.x + invI[1] * angImp.y + invI[2] * angImp.z;
    b.angVel.y += invI[3] * angImp.x + invI[4] * angImp.y + invI[5] * angImp.z;
    b.angVel.z += invI[6] * angImp.x + invI[7] * angImp.y + invI[8] * angImp.z;
}
} // namespace

TrailerSpec TrailerCouplingSystem::defaultSpec(TrailerKind kind, double cargoMassKg) {
    TrailerSpec s;
    s.kind = kind;
    s.lengthM = 13.6;
    s.emptyMassKg = (kind == TrailerKind::REEFER) ? 7400.0 :
                    (kind == TrailerKind::TANKER) ? 6900.0 :
                    (kind == TrailerKind::FLATBED) ? 5800.0 : 6600.0;
    s.cargoMassKg = std::clamp(cargoMassKg, 0.0, 28000.0);
    s.kingpinLocalX = 5.2;
    s.kingpinLocalY = -0.25;
    s.tractorSaddleLocalX = -2.1;
    s.tractorSaddleLocalY = 0.10;
    s.landingLegY = -1.15;
    return s;
}

bool TrailerCouplingSystem::tryCouple(const RigidBody& tractor,
                                      const RigidBody& trailer,
                                      const TrailerSpec& spec,
                                      FifthWheelState& state,
                                      double maxCaptureDistM) {
    if (state.coupled) return true;
    const Vec3d saddleWorld{
        tractor.pos.x + tractor.orientation.rotate({spec.tractorSaddleLocalX, spec.tractorSaddleLocalY, 0.0}).x,
        tractor.pos.y + tractor.orientation.rotate({spec.tractorSaddleLocalX, spec.tractorSaddleLocalY, 0.0}).y,
        tractor.pos.z + tractor.orientation.rotate({spec.tractorSaddleLocalX, spec.tractorSaddleLocalY, 0.0}).z
    };
    const Vec3d kingpinWorld{
        trailer.pos.x + trailer.orientation.rotate({spec.kingpinLocalX, spec.kingpinLocalY, 0.0}).x,
        trailer.pos.y + trailer.orientation.rotate({spec.kingpinLocalX, spec.kingpinLocalY, 0.0}).y,
        trailer.pos.z + trailer.orientation.rotate({spec.kingpinLocalX, spec.kingpinLocalY, 0.0}).z
    };
    const double dx = saddleWorld.x - kingpinWorld.x;
    const double dy = saddleWorld.y - kingpinWorld.y;
    const double dz = saddleWorld.z - kingpinWorld.z;
    const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dist <= maxCaptureDistM) {
        state.coupled = true;
        state.landingLegsDown = false;
        state.airLinesConnected = true;
        state.airHissTriggered = false;
        state.uncoupleBlockedBySpeed = false;
        return true;
    }
    return false;
}

bool TrailerCouplingSystem::requestUncouple(const RigidBody& tractor, FifthWheelState& state) {
    if (!state.coupled) return true;
    const double speed = std::sqrt(tractor.vel.x * tractor.vel.x +
                                   tractor.vel.y * tractor.vel.y +
                                   tractor.vel.z * tractor.vel.z);
    if (speed >= kUncoupleMaxSpeedMps) {
        state.uncoupleBlockedBySpeed = true;
        return false;
    }
    state.coupled = false;
    state.landingLegsDown = true;
    state.airLinesConnected = false;
    state.airHissTriggered = true;
    state.uncoupleBlockedBySpeed = false;
    return true;
}

void TrailerCouplingSystem::solveStep(RigidBody& tractor,
                                      RigidBody& trailer,
                                      const TrailerSpec& spec,
                                      FifthWheelState& state,
                                      VehicleSuspensionSystem& trailerSuspension,
                                      bool brakingWhileTurning,
                                      double dtSec) {
    if (dtSec <= 1e-6) return;

    // Equalize tri-axle bogie vertical loads
    double sumNormalN = 0.0;
    int contactWheels = 0;
    for (const auto& ws : trailerSuspension.states) {
        if (ws.inContact) {
            sumNormalN += ws.normalForceN;
            contactWheels++;
        }
    }
    if (contactWheels > 0) {
        const double avgN = sumNormalN / static_cast<double>(contactWheels);
        state.triAxleEqualizerLoadN = avgN;
        for (auto& ws : trailerSuspension.states) {
            if (ws.inContact) {
                ws.normalForceN = ws.normalForceN * 0.4 + avgN * 0.6;
            }
        }
    }

    if (!state.coupled) {
        state.landingLegsDown = true;
        state.airLinesConnected = false;
        // Landing legs stabilize front of parked uncoupled trailer on flat level pitch
        const Vec3d up = trailer.orientation.rotate({0.0, 1.0, 0.0});
        const double pitchErr = -trailer.orientation.rotate({1.0, 0.0, 0.0}).y;
        const Vec3d fwd = trailer.orientation.rotate({1.0, 0.0, 0.0});
        const Vec3d rightAxis = trailer.orientation.rotate({0.0, 0.0, 1.0});
        trailer.applyTorque({
            rightAxis.x * (pitchErr * 120000.0) - trailer.angVel.x * 18000.0,
            -trailer.angVel.y * 8000.0,
            rightAxis.z * (pitchErr * 120000.0) - trailer.angVel.z * 18000.0
        });
        (void)up; (void)fwd;
        return;
    }

    state.landingLegsDown = false;
    state.airLinesConnected = true;

    const Vec3d rA = tractor.orientation.rotate({spec.tractorSaddleLocalX, spec.tractorSaddleLocalY, 0.0});
    const Vec3d rB = trailer.orientation.rotate({spec.kingpinLocalX, spec.kingpinLocalY, 0.0});
    const Vec3d pA{tractor.pos.x + rA.x, tractor.pos.y + rA.y, tractor.pos.z + rA.z};
    const Vec3d pB{trailer.pos.x + rB.x, trailer.pos.y + rB.y, trailer.pos.z + rB.z};

    const Vec3d err{pB.x - pA.x, pB.y - pA.y, pB.z - pA.z};

    // Relative velocity at kingpin
    const Vec3d vA{
        tractor.vel.x + (tractor.angVel.y * rA.z - tractor.angVel.z * rA.y),
        tractor.vel.y + (tractor.angVel.z * rA.x - tractor.angVel.x * rA.z),
        tractor.vel.z + (tractor.angVel.x * rA.y - tractor.angVel.y * rA.x)
    };
    const Vec3d vB{
        trailer.vel.x + (trailer.angVel.y * rB.z - trailer.angVel.z * rB.y),
        trailer.vel.y + (trailer.angVel.z * rB.x - trailer.angVel.x * rB.z),
        trailer.vel.z + (trailer.angVel.x * rB.y - trailer.angVel.y * rB.x)
    };

    double invIA[9], invIB[9];
    tractor.computeWorldInvInertia(invIA);
    trailer.computeWorldInvInertia(invIB);

    auto mulMat3 = [](const double m[9], const Vec3d& v) -> Vec3d {
        return {
            m[0] * v.x + m[1] * v.y + m[2] * v.z,
            m[3] * v.x + m[4] * v.y + m[5] * v.z,
            m[6] * v.x + m[7] * v.y + m[8] * v.z
        };
    };
    auto crossV = [](const Vec3d& a, const Vec3d& b) -> Vec3d {
        return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
    };

    // Build exact 3x3 effective inverse-mass matrix K: deltaVrel(j) = K * j
    double K[3][3]{};
    const Vec3d basis[3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    for (int col = 0; col < 3; ++col) {
        const Vec3d& e = basis[col];
        const Vec3d dAngA = mulMat3(invIA, crossV(rA, e));
        const Vec3d dAngB = mulMat3(invIB, crossV(rB, e));
        const Vec3d colVec{
            (tractor.invMass + trailer.invMass) * e.x + crossV(dAngA, rA).x + crossV(dAngB, rB).x,
            (tractor.invMass + trailer.invMass) * e.y + crossV(dAngA, rA).y + crossV(dAngB, rB).y,
            (tractor.invMass + trailer.invMass) * e.z + crossV(dAngA, rA).z + crossV(dAngB, rB).z
        };
        K[0][col] = colVec.x;
        K[1][col] = colVec.y;
        K[2][col] = colVec.z;
    }

    const double baumgarte = 0.35 / dtSec;
    const Vec3d rhs{
        -((vB.x - vA.x) + err.x * baumgarte),
        -((vB.y - vA.y) + err.y * baumgarte),
        -((vB.z - vA.z) + err.z * baumgarte)
    };

    // Solve 3x3 linear system K * imp = rhs via cofactors
    const double c00 = K[1][1] * K[2][2] - K[1][2] * K[2][1];
    const double c01 = K[1][2] * K[2][0] - K[1][0] * K[2][2];
    const double c02 = K[1][0] * K[2][1] - K[1][1] * K[2][0];
    const double det = K[0][0] * c00 + K[0][1] * c01 + K[0][2] * c02;

    Vec3d imp{};
    if (std::abs(det) > 1e-16) {
        const double invDet = 1.0 / det;
        const double c10 = K[0][2] * K[2][1] - K[0][1] * K[2][2];
        const double c11 = K[0][0] * K[2][2] - K[0][2] * K[2][0];
        const double c12 = K[0][1] * K[2][0] - K[0][0] * K[2][1];
        const double c20 = K[0][1] * K[1][2] - K[0][2] * K[1][1];
        const double c21 = K[0][2] * K[1][0] - K[0][0] * K[1][2];
        const double c22 = K[0][0] * K[1][1] - K[0][1] * K[1][0];
        imp.x = (c00 * rhs.x + c10 * rhs.y + c20 * rhs.z) * invDet;
        imp.y = (c01 * rhs.x + c11 * rhs.y + c21 * rhs.z) * invDet;
        imp.z = (c02 * rhs.x + c12 * rhs.y + c22 * rhs.z) * invDet;
    }
    state.lastConstraintImpulseN = std::sqrt(imp.x * imp.x + imp.y * imp.y + imp.z * imp.z) / dtSec;

    const Vec3d rA_x_imp = crossV(rA, imp);
    const Vec3d rB_x_imp = crossV(rB, imp);

    tractor.vel.x -= imp.x * tractor.invMass;
    tractor.vel.y -= imp.y * tractor.invMass;
    tractor.vel.z -= imp.z * tractor.invMass;
    trailer.vel.x += imp.x * trailer.invMass;
    trailer.vel.y += imp.y * trailer.invMass;
    trailer.vel.z += imp.z * trailer.invMass;

    // Fifth-wheel saddle sits on a wide circular rubbing plate (~0.9m diameter) that supports roll;
    // damp vertical-offset roll/pitch kick unless full tire suspension is countering it.
    const double rollPitchScale = (contactWheels > 0) ? 1.0 : 0.15;
    applyAngularImpulse(tractor, {
        -rA_x_imp.x * rollPitchScale,
        -rA_x_imp.y,
        -rA_x_imp.z * rollPitchScale
    });
    applyAngularImpulse(trailer, {
         rB_x_imp.x * rollPitchScale,
         rB_x_imp.y,
         rB_x_imp.z * rollPitchScale
    });

    // Positional projection for tight fifth-wheel lock at high speed
    const double invMassSum = std::max(1e-7, tractor.invMass + trailer.invMass);
    const double posWeightA = tractor.invMass / invMassSum;
    const double posWeightB = trailer.invMass / invMassSum;
    tractor.pos.x += err.x * posWeightA * 0.96;
    tractor.pos.y += err.y * posWeightA * 0.96;
    tractor.pos.z += err.z * posWeightA * 0.96;
    trailer.pos.x -= err.x * posWeightB * 0.96;
    trailer.pos.y -= err.y * posWeightB * 0.96;
    trailer.pos.z -= err.z * posWeightB * 0.96;

    // Cone-twist relative angle monitoring & restoring limit (yaw +-85 deg, pitch +-14 deg, roll +-8 deg)
    const double yawA = extractBodyYawRad(tractor.orientation);
    const double yawB = extractBodyYawRad(trailer.orientation);
    state.relYawRad = wrapAngle(yawB - yawA);

    const Vec3d fwdA = tractor.orientation.rotate({1.0, 0.0, 0.0});
    const Vec3d fwdB = trailer.orientation.rotate({1.0, 0.0, 0.0});
    const Vec3d rightA = tractor.orientation.rotate({0.0, 0.0, 1.0});
    const Vec3d rightB = trailer.orientation.rotate({0.0, 0.0, 1.0});
    state.relPitchRad = std::asin(std::clamp(fwdB.y - fwdA.y, -0.99, 0.99));
    state.relRollRad  = std::asin(std::clamp(rightB.y - rightA.y, -0.99, 0.99));

    const double absRelYaw = std::abs(state.relYawRad);
    state.jackknifeWarning = (absRelYaw > 52.0 * (kPi / 180.0)) ||
                             (brakingWhileTurning && absRelYaw > 32.0 * (kPi / 180.0));

    if (absRelYaw > kMaxYawRad) {
        const double excess = (state.relYawRad > 0.0) ? (state.relYawRad - kMaxYawRad) : (state.relYawRad + kMaxYawRad);
        const double corrOmega = -excess * 14.0 - (trailer.angVel.y - tractor.angVel.y) * 0.65;
        trailer.angVel.y += corrOmega * 0.7;
        tractor.angVel.y -= corrOmega * 0.3;
    }

    // Tri-axle rear bogie directional tracking & yaw rate damping when standalone
    if (contactWheels == 0) {
        // Project trailer velocity along trailer's forward axis at rear bogie (-4.2m) to prevent mid-air lateral skate
        const double rearLocalX = -4.2;
        const Vec3d rRear{fwdB.x * rearLocalX, fwdB.y * rearLocalX, fwdB.z * rearLocalX};
        const Vec3d vRear{
            trailer.vel.x + (trailer.angVel.y * rRear.z - trailer.angVel.z * rRear.y),
            0.0,
            trailer.vel.z + (trailer.angVel.x * rRear.y - trailer.angVel.y * rRear.x)
        };
        const double latSpeed = vRear.x * rightB.x + vRear.z * rightB.z;
        const double yawCorr = (latSpeed / 9.4) * 0.35;
        trailer.angVel.y -= yawCorr;
        trailer.vel.x -= rightB.x * latSpeed * 0.25;
        trailer.vel.z -= rightB.z * latSpeed * 0.25;
    }

    // Torsional pitch (+-14 deg) & roll (+-8 deg) plate limits + plate damping
    if (std::abs(state.relPitchRad) > kMaxPitchRad) {
        const double corr = (state.relPitchRad > 0.0) ? (state.relPitchRad - kMaxPitchRad) : (state.relPitchRad + kMaxPitchRad);
        trailer.angVel.x += rightB.x * corr * 10.0;
        trailer.angVel.z += rightB.z * corr * 10.0;
    }
    if (std::abs(state.relRollRad) > kMaxRollRad) {
        const double corr = (state.relRollRad > 0.0) ? (state.relRollRad - kMaxRollRad) : (state.relRollRad + kMaxRollRad);
        trailer.angVel.x -= fwdB.x * corr * 12.0;
        trailer.angVel.z -= fwdB.z * corr * 12.0;
    }
    if (contactWheels == 0) {
        trailer.angVel.x *= 0.85;
        trailer.angVel.z *= 0.85;
        tractor.angVel.x *= 0.85;
        tractor.angVel.z *= 0.85;
    }
}

} // namespace gwts
