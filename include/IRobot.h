#pragma once

#include "DriveModeType.h"
#include "ITelemetryLink.h"
#include "ReceiverInput.h"
#include "ThreadSafe.h"

#include <stdint.h>

struct RobotState {
    ThreadSafe<uint32_t> currentMs{0};
    ThreadSafe<bool> isConnected{false};
    ThreadSafe<DriveModeType> requestedMode{DriveModeType::Idle};
    ThreadSafe<DriveModeType> currentMode{DriveModeType::Idle};

    // Add robot-specific thread-safe state fields here
};

struct RobotHardware {
    ITelemetryLink* telemetryLink = nullptr;

    // Add pointers to robot-specific hardware drivers here (e.g., IMotor*, IReceiver*, IndicatorLED*)
};

struct RobotCore {
    RobotState state;
    RobotHardware hw;
};

class IRobotMode {
  public:
    virtual ~IRobotMode() = default;

    virtual void init(RobotCore& robot) = 0;

    virtual void execute(RobotCore& robot, const ReceiverInput& input) = 0;

    virtual void fillTelemetryData(const RobotCore& robot, TelemetryData& data) const = 0;
};