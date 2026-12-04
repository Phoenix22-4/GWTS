#pragma once

#include "gwts_door_animator.hpp"
#include "gwts_train_dynamics.hpp"
#include <cstdint>

namespace gwts {

enum class TrainReverser : int32_t {
    REVERSE = -1,
    NEUTRAL = 0,
    FORWARD = 1
};

enum class TrainAirBrakeNotch : int32_t {
    RELEASE = 0,
    LAP = 1,
    SERVICE = 2,
    EMERGENCY = 3
};

class FreightTrainController {
public:
    TrainDynamicsSystem consist;

    TrainReverser reverser = TrainReverser::FORWARD;
    int32_t masterNotch = 0; // N0 .. N8
    double dynamicBrakeSlider01 = 0.0;
    double indieLocoBrake01 = 0.0;
    TrainAirBrakeNotch autoAirBrake = TrainAirBrakeNotch::RELEASE;

    bool pantographRaised = true;
    bool sanderActive = false;
    bool hornLowActive = false;
    bool hornHighActive = false;
    int32_t headlightDimmer = 1; // 0=Off, 1=Dim, 2=Bright
    bool turnoutBranchSelected = false;

    bool etcsPenaltyActive = false;
    bool redSignalAhead = false;
    double redSignalArcM = 1e9;

    void configureOnWorld(const RailNetwork& rail, int carCount = 8, double startArcM = 180.0);
    void setReverser(TrainReverser rev);
    void notchUp();
    void notchDown();
    void togglePantograph() { pantographRaised = !pantographRaised; }
    void toggleSander() { sanderActive = !sanderActive; }
    void toggleTurnoutSwitch(const RailNetwork& rail);
    void setRedSignalAhead(bool active, double signalArcM);
    void resetEtcsPenalty();

    void stepTrain(const RailNetwork& rail,
                   double accelInput01,
                   double brakeInput01,
                   double camX,
                   double camZ,
                   double dtSec);
};

} // namespace gwts
