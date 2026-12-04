#include "gwts_class_train.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void FreightTrainController::configureOnWorld(const RailNetwork& rail, int carCount, double startArcM) {
    consist.configureFreightConsist(rail, carCount, startArcM);
    reverser = TrainReverser::FORWARD;
    masterNotch = 0;
    dynamicBrakeSlider01 = 0.0;
    indieLocoBrake01 = 0.0;
    autoAirBrake = TrainAirBrakeNotch::RELEASE;
    pantographRaised = true;
    etcsPenaltyActive = false;
}

void FreightTrainController::setReverser(TrainReverser rev) {
    if (std::abs(consist.speedMps) < 0.25) {
        reverser = rev;
    }
}

void FreightTrainController::notchUp() {
    if (!etcsPenaltyActive && pantographRaised && reverser != TrainReverser::NEUTRAL) {
        masterNotch = std::min(8, masterNotch + 1);
    }
}

void FreightTrainController::notchDown() {
    masterNotch = std::max(0, masterNotch - 1);
}

void FreightTrainController::toggleTurnoutSwitch(const RailNetwork& rail) {
    turnoutBranchSelected = !turnoutBranchSelected;
    consist.chain.buildMainlineChain(rail, turnoutBranchSelected);
}

void FreightTrainController::setRedSignalAhead(bool active, double signalArcM) {
    redSignalAhead = active;
    redSignalArcM = signalArcM;
}

void FreightTrainController::resetEtcsPenalty() {
    if (std::abs(consist.speedMps) < 0.15) {
        etcsPenaltyActive = false;
        autoAirBrake = TrainAirBrakeNotch::RELEASE;
    }
}

void FreightTrainController::stepTrain(const RailNetwork& rail,
                                       double accelInput01,
                                       double brakeInput01,
                                       double camX,
                                       double camZ,
                                       double dtSec) {
    // Allow unified HUD Accelerator / Brake pedals to also modulate notch & braking intuitively
    if (!etcsPenaltyActive && accelInput01 > 0.12) {
        const int targetNotch = std::clamp(static_cast<int>(std::round(accelInput01 * 8.0)), 1, 8);
        if (targetNotch > masterNotch) masterNotch = targetNotch;
    }
    if (brakeInput01 > 0.12) {
        masterNotch = 0;
        dynamicBrakeSlider01 = std::max(dynamicBrakeSlider01, brakeInput01);
        autoAirBrake = (brakeInput01 > 0.75) ? TrainAirBrakeNotch::SERVICE : TrainAirBrakeNotch::LAP;
    }

    // ETCS automatic red-signal enforcement
    if (redSignalAhead && consist.headArcSM >= redSignalArcM && consist.speedMps > 0.2) {
        etcsPenaltyActive = true;
    }
    if (etcsPenaltyActive) {
        masterNotch = 0;
        autoAirBrake = TrainAirBrakeNotch::EMERGENCY;
        dynamicBrakeSlider01 = 1.0;
    }

    // Effective locomotive traction requires pantograph up + reverser engaged
    int effNotch = (pantographRaised && reverser != TrainReverser::NEUTRAL && !etcsPenaltyActive)
        ? masterNotch : 0;

    // Slight sand adhesion boost simulated on notch traction when sander active
    if (sanderActive && effNotch > 0 && effNotch < 8) {
        effNotch = std::min(8, effNotch + 1);
    }
    consist.throttleNotch = effNotch;
    consist.dynamicBrake01 = std::clamp(dynamicBrakeSlider01, 0.0, 1.0);

    double pneuCmd = indieLocoBrake01 * 0.35;
    switch (autoAirBrake) {
        case TrainAirBrakeNotch::RELEASE:   pneuCmd = std::max(pneuCmd, 0.0); break;
        case TrainAirBrakeNotch::LAP:       pneuCmd = std::max(pneuCmd, 0.25); break;
        case TrainAirBrakeNotch::SERVICE:   pneuCmd = std::max(pneuCmd, 0.72); break;
        case TrainAirBrakeNotch::EMERGENCY: pneuCmd = 1.0; break;
    }
    consist.pneumaticBrakeCmd01 = std::clamp(pneuCmd, 0.0, 1.0);

    const double prevArc = consist.headArcSM;
    consist.step(rail, camX, camZ, dtSec);
    if (reverser == TrainReverser::REVERSE && consist.speedMps > 0.0) {
        const double dArc = consist.headArcSM - prevArc;
        consist.headArcSM = std::max(40.0, prevArc - dArc);
    }
}

} // namespace gwts
