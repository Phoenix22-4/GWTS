#include "gwts_flight_dynamics.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

AircraftSpec FlightDynamicsSystem::getSpec(AircraftClass klass) {
    AircraftSpec s;
    s.klass = klass;
    if (klass == AircraftClass::ATR72_TURBOPROP) {
        s.massKg = 19500.0;
        s.wingAreaM2 = 61.0;
        s.maxThrustN = 84000.0;
        s.reverseThrustN = 32000.0;
        s.rotateSpeedMps = 69.4; // ~135 knots
        s.stallAoARad = 0.30;
        s.gearRestOffsetY = 2.15;
        s.gearStiffness = 340000.0;
        s.gearDamper = 32000.0;
    } else {
        s.massKg = 1150.0;
        s.wingAreaM2 = 16.2;
        s.maxThrustN = 3200.0;
        s.reverseThrustN = 900.0;
        s.rotateSpeedMps = 31.0; // ~60 knots
        s.stallAoARad = 0.28;
        s.gearRestOffsetY = 1.15;
        s.gearStiffness = 48000.0;
        s.gearDamper = 4500.0;
    }
    return s;
}

void FlightDynamicsSystem::update(RigidBody& body,
                                  const AircraftSpec& spec,
                                  const AircraftControlInput& input,
                                  AircraftState& state,
                                  const ContinentalTerrainWorld& world,
                                  double dtSec) {
    if (dtSec <= 1e-6) return;
    body.wake();

    // Local body basis (+X forward, +Y up, +Z right)
    const Vec3d fwd = body.orientation.rotate({1.0, 0.0, 0.0});
    const Vec3d up  = body.orientation.rotate({0.0, 1.0, 0.0});
    const Vec3d rgt = body.orientation.rotate({0.0, 0.0, 1.0});

    state.yawRad = std::atan2(-fwd.z, fwd.x);
    state.pitchRad = std::asin(std::clamp(fwd.y, -0.999, 0.999));
    state.rollRad = std::asin(std::clamp(-rgt.y, -0.999, 0.999));

    const Vec3d vLocal = body.orientation.unrotate(body.vel);
    const double speed = std::sqrt(body.vel.x * body.vel.x + body.vel.y * body.vel.y + body.vel.z * body.vel.z);
    state.airspeedMps = std::max(0.0, vLocal.x);
    state.airspeedKnots = speed * 1.943844;

    // Air density altitude decay (ISA scale height ~8500 m)
    const double rho = kAirDensitySeaLevel * std::exp(-std::max(0.0, body.pos.y) / 8500.0);

    // Angle of attack (positive when nose pitches above velocity vector)
    const double fwdHoriz = std::max(1.0, std::abs(vLocal.x));
    double aoa = (speed > 2.0) ? std::atan2(-vLocal.y, fwdHoriz) : 0.0;
    aoa = std::clamp(aoa, -0.45, 0.55);
    state.aoaRad = aoa;

    // Wing lift coefficient CL(alpha, flaps) - NACA 43018 cambered turboprop airfoil
    const double flaps = std::clamp(input.flaps01, 0.0, 1.0);
    const double cl0 = 0.38 + flaps * 0.56;
    double cl = cl0 + 5.1 * aoa;
    if (std::abs(aoa) > spec.stallAoARad) {
        const double over = (std::abs(aoa) - spec.stallAoARad) / 0.22;
        cl *= std::max(0.25, 1.0 - over * 0.65);
    }
    cl = std::clamp(cl, -1.2, 2.05);

    const double aspectRatio = 10.5;
    const double cd0 = 0.022 + flaps * 0.032 + (state.gearDown ? 0.018 : 0.0);
    const double cd = cd0 + (cl * cl) / (kPi * aspectRatio * 0.82);

    const double qDyn = 0.5 * rho * speed * speed;
    state.liftN = qDyn * spec.wingAreaM2 * cl;
    state.dragN = qDyn * spec.wingAreaM2 * cd;

    // Lift perpendicular to flow along body up; parasitic+induced drag opposing velocity
    const Vec3d liftForce{up.x * state.liftN, up.y * state.liftN, up.z * state.liftN};
    Vec3d dragForce{};
    if (speed > 0.2) {
        dragForce = {
            -(body.vel.x / speed) * state.dragN,
            -(body.vel.y / speed) * state.dragN,
            -(body.vel.z / speed) * state.dragN
        };
    }

    // Engine thrust / reverse thrust
    double thrustN = std::clamp(input.throttle01, 0.0, 1.0) * spec.maxThrustN;
    if (input.reverseThrust && state.weightOnWheels) {
        thrustN = -std::clamp(input.throttle01, 0.2, 1.0) * spec.reverseThrustN;
    }
    const Vec3d thrustForce{fwd.x * thrustN, fwd.y * thrustN, fwd.z * thrustN};

    body.applyForce({
        liftForce.x + dragForce.x + thrustForce.x,
        liftForce.y + dragForce.y + thrustForce.y,
        liftForce.z + dragForce.z + thrustForce.z
    });

    // Aerodynamic control moments (Elevator=pitch around Z_local, Aileron=roll around X_local, Rudder=yaw around Y_local)
    const double controlAuthority = std::clamp(speed / (spec.rotateSpeedMps * 0.60), 0.15, 1.5);
    const Vec3d localAngVel = body.orientation.unrotate(body.angVel);
    const double pitchTorque = (input.elevator * 4.2 - aoa * 0.35 - localAngVel.z * 2.6) * spec.massKg * 5.2 * controlAuthority;
    const double rollTorque  = (input.aileron * 2.2 - localAngVel.x * 2.8) * spec.massKg * 2.4 * controlAuthority;
    const double yawTorque   = (-input.rudder * 1.8 - vLocal.z * 0.06 - localAngVel.y * 2.4) * spec.massKg * 2.0 * controlAuthority;

    const Vec3d worldTorque{
        rgt.x * pitchTorque + fwd.x * rollTorque + up.x * yawTorque,
        rgt.y * pitchTorque + fwd.y * rollTorque + up.y * yawTorque,
        rgt.z * pitchTorque + fwd.z * rollTorque + up.z * yawTorque
    };
    body.applyTorque(worldTorque);

    // Tricycle landing gear contact (Nose + Left/Right Main wheels placed just aft of CoM for realistic Vr rotation)
    struct GearPoint { double lx, lz; };
    const GearPoint gearPts[3] = {
        { 7.2,  0.0},
        {-0.85, -2.4},
        {-0.85,  2.4}
    };

    bool anyTouch = false;
    double minAgl = 1e9;
    for (int i = 0; i < 3; ++i) {
        const Vec3d gpWorld{
            body.pos.x + body.orientation.rotate({gearPts[i].lx, -spec.gearRestOffsetY, gearPts[i].lz}).x,
            body.pos.y + body.orientation.rotate({gearPts[i].lx, -spec.gearRestOffsetY, gearPts[i].lz}).y,
            body.pos.z + body.orientation.rotate({gearPts[i].lx, -spec.gearRestOffsetY, gearPts[i].lz}).z
        };
        GroundHit gh;
        double gY = world.sampleTerrainHeight(gpWorld.x, gpWorld.z);
        if (world.sampleGroundSurface(gpWorld.x, gpWorld.z, body.pos.y + 4.0, GroundLayerMask::ALL_SOLID, gh)) {
            gY = gh.hitY;
        }
        const double agl = gpWorld.y - gY;
        minAgl = std::min(minAgl, agl);

        if (state.gearDown && agl <= 0.15) {
            anyTouch = true;
            const double comp = std::clamp(0.15 - agl, 0.0, 0.55);
            const double vertVel = body.vel.y;
            const double fGear = std::max(0.0, comp * spec.gearStiffness - vertVel * spec.gearDamper);
            body.applyForceAtWorldPoint({0.0, fGear, 0.0}, gpWorld);
            if (agl < -0.02) {
                body.pos.y += (-0.02 - agl) * 0.5;
                if (body.vel.y < 0.0) body.vel.y *= 0.2;
            }
            // Nose wheel ground steering + main gear wheel brake (Brake never reverses!)
            if (i == 0 && std::abs(input.rudder) > 0.02) {
                body.applyTorque({0.0, -input.rudder * spec.massKg * 1.4, 0.0});
            }
            // Lateral tire friction on runway
            const double vLat = body.vel.x * rgt.x + body.vel.z * rgt.z;
            body.applyForce({-rgt.x * vLat * spec.massKg * 1.8, 0.0, -rgt.z * vLat * spec.massKg * 1.8});

            if (i > 0 && input.wheelBrake01 > 0.01) {
                const double fwdSpd = body.vel.x * fwd.x + body.vel.z * fwd.z;
                if (std::abs(fwdSpd) > 0.05) {
                    const double brkF = std::min(std::abs(fwdSpd) * spec.massKg * 0.5 / dtSec,
                                                 input.wheelBrake01 * spec.massKg * 6.5);
                    const double sgn = (fwdSpd > 0.0) ? -1.0 : 1.0;
                    body.applyForce({fwd.x * sgn * brkF, 0.0, fwd.z * sgn * brkF});
                } else {
                    body.vel.x = 0.0;
                    body.vel.z = 0.0;
                }
            }
        }
    }

    state.altitudeAglM = std::max(0.0, minAgl);
    state.weightOnWheels = anyTouch;
    state.airborne = !anyTouch && (state.altitudeAglM > 0.4);

    // Squat-switch safety interlock: blocks gear retraction while Weight-on-Wheels
    if (input.requestGearRetract) {
        if (state.weightOnWheels) {
            state.squatSwitchBlockedRetract = true;
            state.gearDown = true;
        } else {
            state.squatSwitchBlockedRetract = false;
            state.gearDown = false;
        }
    } else if (state.weightOnWheels) {
        state.squatSwitchBlockedRetract = false;
    }
}

} // namespace gwts
