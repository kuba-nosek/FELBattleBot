#include <Arduino.h>
#include <WiFi.h>

#include "Core/ModeHandler.h"
#include "Core/TelemetryManager.h"
#include "IRobot.h"
#include "Core/OTA.h"
#include "ReceiverInput.h"
#include "config.h"

using namespace RobotConfig;

// --- Global framework instances ---
RobotCore robot;
ModeHandler modeHandler;
TelemetryManager telemetryManager;

TaskHandle_t mainTaskHandle = nullptr;

void mainThread(void* pvParameters);
void onFailsafe();
void onOTAStatus(OTAStatus status);
void onOTATick();
bool shouldExitOtaMode();

void setup() {
    Serial.begin(115200);
    delay(200);

    WiFi.mode(WIFI_OFF);

    // 1. Initialize robot-specific hardware and verify health
    bool hardwareOk = true;
    // TODO: hardwareOk &= ...

    if(!hardwareOk) {
        // TODO: Signal hardware error (e.g., via IndicatorLED)
        while(true) {
            delay(10);
        }
    }

    // 2. Bind initialized drivers to robot.hw
    // TODO: robot.hw.<driver> = &<instance>;

    // 3. Start main control loop on Core 0 (compatible with both dual-core ESP32-S3 and single-core ESP32-C3)
    xTaskCreatePinnedToCore(mainThread, "ControlLoop", 8192, nullptr, 3, &mainTaskHandle, 0);
}

// ====================================================================
// TASK IMPLEMENTATIONS
// ====================================================================
void mainThread(void* pvParameters) {
    (void)pvParameters;

    const TickType_t rawPeriod = pdMS_TO_TICKS(1000 / TASK_CONTROL_HZ);
    const TickType_t taskPeriod = rawPeriod > 0 ? rawPeriod : 1;
    TickType_t lastWakeTime = xTaskGetTickCount();

    // Ensures IdleMode::init() runs once at startup
    modeHandler.update(robot);
    bool wasConnected = false;

    while(true) {
        robot.state.currentMs = millis();

        // TODO: Poll receiver (if single-threaded), update robot.state.isConnected, and populate ReceiverInput
        const bool rxConnected = robot.state.isConnected;
        const ReceiverInput input{};

        if(rxConnected) {
            // TODO: Decode requestedMode from input and assign to robot.state.requestedMode
            // TODO: Optionally trigger OTA mode while disarmed:
            // if(robot.state.currentMode == DriveModeType::Idle && otaRequested) {
            //     enterOtaMode({onOTAStatus, shouldExitOtaMode, onOTATick});
            // }
        } else {
            robot.state.requestedMode = DriveModeType::Idle;
        }

        const bool modeChanged = modeHandler.update(robot);
        IRobotMode* currentMode = modeHandler.getCurrentMode();
        currentMode->execute(robot, input);

        if(!rxConnected) {
            // TODO: Set failsafe indication (e.g., via IndicatorLED)
        } else if(!wasConnected && !modeChanged) {
            // Re-apply active mode indication after returning from failsafe without a mode switch
            currentMode->init(robot);
        }
        wasConnected = rxConnected;

        if(telemetryManager.shouldSendTelemetry(robot, modeChanged)) {
            telemetryManager.sendTelemetry(robot, *currentMode);
        }

        vTaskDelayUntil(&lastWakeTime, taskPeriod);
    }
}

// ====================================================================
// ARDUINO IDE LOOP DELETE
// ====================================================================
void loop() {
    vTaskDelete(NULL);
}

// ====================================================================
// SUPPORT FUNCTIONS
// ====================================================================
void onFailsafe() {
    robot.state.requestedMode = DriveModeType::Idle;
    // TODO: Immediately stop critical actuators or set failsafe LED indication
}

void onOTAStatus(OTAStatus status) {
    switch(status) {
        case OTAStatus::Starting:
            robot.state.requestedMode = DriveModeType::Idle;
            break;
        case OTAStatus::Waiting:
        case OTAStatus::Connected:
        case OTAStatus::Updating:
        case OTAStatus::Error:
        case OTAStatus::Finished:
            // TODO: Map OTA status transitions to your status LED / feedback
            break;
    }
}

void onOTATick() {
    // TODO: In single-threaded setups, poll receiver and update status LED here
}

bool shouldExitOtaMode() {
    // TODO: Return true when OTA exit condition is met (e.g., switch released or RC disconnected)
    return false;
}