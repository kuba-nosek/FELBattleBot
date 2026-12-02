#include "IdleMode.h"

void IdleMode::init(RobotCore& robot) {
    (void)robot;
    // TODO: Set idle status indication (e.g., via IndicatorLED)
}

void IdleMode::execute(RobotCore& robot, const ReceiverInput&) {
    (void)robot;
    // TODO: Stop all motors and actuators safely
}

void IdleMode::fillTelemetryData(const RobotCore& robot, TelemetryData& data) const {
    const DriveModeType currentMode = robot.state.currentMode;
    data.mode = static_cast<uint8_t>(currentMode);
}