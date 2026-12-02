#pragma once

#include "IRobot.h"
#include "Modes/IdleMode.h"

class ModeHandler {
  public:
    ModeHandler();

    bool update(RobotCore& robot);
    IRobotMode* getCurrentMode() const;

  private:
    IRobotMode* _currentMode;
    bool _initialized;
    IdleMode _idleMode;
    // Add instances of robot-specific modes here

    DriveModeType resolveMode(DriveModeType requestedMode, IRobotMode*& targetMode);
};