#include "Core/ModeHandler.h"

ModeHandler::ModeHandler() : _currentMode(&_idleMode), _initialized(false) {}

bool ModeHandler::update(RobotCore& robot) {
    const DriveModeType requestedMode = robot.state.requestedMode;
    const DriveModeType currentMode = robot.state.currentMode;

    IRobotMode* targetMode = &_idleMode;
    const DriveModeType resolvedMode = resolveMode(requestedMode, targetMode);

    if(_initialized && resolvedMode == currentMode) {
        return false;
    }

    _initialized = true;
    _currentMode = targetMode;
    robot.state.currentMode = resolvedMode;

    // Trigger initialization routine of the active mode
    _currentMode->init(robot);
    return true;
}

DriveModeType ModeHandler::resolveMode(DriveModeType requestedMode, IRobotMode*& targetMode) {
    switch(requestedMode) {
        // Add cases for robot-specific modes here
        default:
            targetMode = &_idleMode;
            return DriveModeType::Idle;
    }
}

IRobotMode* ModeHandler::getCurrentMode() const {
    return _currentMode;
}