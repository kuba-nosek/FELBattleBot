# ESP32 Combat Robot Firmware Template

Modular, FreeRTOS-based firmware template for building combat robots (pushers, spinners, lifters, walkers, etc.) on **ESP32-S3** and **ESP32-C3** microcontrollers.

The repository provides a clean, ready-to-compile core—state machine, thread-safe state management, single-threaded deterministic control loop, Wi-Fi Over-The-Air (OTA) updates, and auto-generated EdgeTX CRSF telemetry—paired with a catalog of reusable hardware libraries in `lib/`.

**Author:** Jakub Nosek (CTU FEE Prague)

## Table of Contents
- [Quick Start: Creating a New Robot](#quick-start-creating-a-new-robot)
- [Repository Structure](#repository-structure)
- [Build, Flash & OTA Updates](#build-flash--ota-updates)
- [Core Architecture & Thread Safety](#core-architecture--thread-safety)
- [Included Libraries (`lib/`)](#included-libraries-lib)
- [EdgeTX Telemetry](#edgetx-telemetry)
- [Safety & Failsafes](#safety--failsafes)

---

## Quick Start: Creating a New Robot

1. Create a new repository from this GitHub template (**Use this template**).
2. **Configure hardware & timing (`include/config.h`):**
   - Define robot-specific GPIO pins, calibration constants, and `TASK_CONTROL_HZ` (`1..1000` Hz).
   - Set unique `OTA_AP_SSID`, `OTA_AP_PASSWORD`, and `OTA_HOSTNAME`.
   - Enable telemetry (`TELEMETRY_ENABLED = true`) and declare packet fields in `TELEMETRY_FIELD_MAP`.
3. **Define control inputs & modes:**
   - Add normalized transmitter inputs to `include/ReceiverInput.h`.
   - Add robot-specific modes to `include/DriveModeType.h` (keep `Invalid` and `Idle`).
   - Add thread-safe state fields to `RobotState` and driver pointers to `RobotHardware` in `include/IRobot.h`.
4. **Implement drive modes (`src/Modes/`):**
   - Update `IdleMode` to safely stop all motors/actuators and set the idle status indication.
   - Create additional modes inheriting from `IRobotMode` and register them in `src/Core/ModeHandler.h` and `src/Core/ModeHandler.cpp`.
5. **Wire hardware in `src/main.cpp`:**
   - Instantiate only the drivers needed from `lib/` (or add new ones), initialize them in `setup()`, and bind them to `robot.hw`.
   - Poll your receiver (or spawn dedicated FreeRTOS tasks for high-rate peripherals), map inputs to `robot.state.requestedMode`, and complete the `onFailsafe`, `onOTAStatus`, `onOTATick`, and `shouldExitOtaMode` hooks.

---

## Repository Structure

```text
.
├── edgetx/                     # EdgeTX Lua template, setup guide, and generated telemetry screens
├── include/
│   ├── config.h                # Pinout, OTA credentials, control loop rate, TELEMETRY_FIELD_MAP
│   ├── DriveModeType.h         # Active drive mode enum (Invalid, Idle, + custom modes)
│   ├── IRobot.h                # RobotState, RobotHardware, RobotCore, IRobotMode interface
│   ├── ReceiverInput.h         # Robot-specific normalized RC input struct
│   ├── ThreadSafe.h            # Spinlock-protected ThreadSafe<T> wrapper
│   └── I*.h                    # Hardware interfaces (IMotor, IEscFeedback, IAccel, IReceiver, ITelemetryLink)
├── lib/                        # Reusable, opt-in hardware drivers
│   ├── Accel/                  # H3LIS331DL high-g SPI accelerometer driver
│   ├── IndicatorLED/           # Status LED patterns, animations, and microsecond flash scheduler
│   ├── Motor/                  # AM32 Bidirectional DShot600 & EDT motor driver (RMT)
│   └── Radio/                  # CRSF receiver parser and CRSF telemetry transmitter
├── scripts/                    # PlatformIO pre-build EdgeTX Lua generator
├── src/
│   ├── Core/
│   │   ├── ModeHandler.h/.cpp  # Mode transition manager (defaults to Idle)
│   │   ├── OTA.h/.cpp          # Wi-Fi SoftAP ArduinoOTA handler
│   │   └── TelemetryManager.h/.cpp # Scheduled & mode-change telemetry dispatcher
│   ├── Modes/
│   │   └── IdleMode.h/.cpp     # Safe default mode template
│   ├── Utils/
│   │   └── TelemetryUtils.h    # Placeholder for shared telemetry helper functions
│   └── main.cpp                # Startup self-test, single ControlLoop task, failsafe & OTA hooks
└── platformio.ini              # PlatformIO environments (ESP32-S3 / ESP32-C3, USB & OTA)
```

---

## Build, Flash & OTA Updates

### Prerequisites
- [PlatformIO](https://platformio.org/) (CLI or VS Code extension)
- Python 3 (executed automatically during build by `scripts/platformio_generate_telemetry.py`)

The project builds on `pioarduino/platform-espressif32` (`51.03.07`) using the Arduino framework. Every build regenerates the EdgeTX Lua telemetry scripts in `edgetx/SCRIPTS/TELEMETRY/` from `TELEMETRY_FIELD_MAP` in `include/config.h`.

### PlatformIO Environments

| Environment | Target | Upload Method | Description |
| :--- | :--- | :--- | :--- |
| **`esp32-s3-wroom`** *(default)* | ESP32-S3 (`16 MB` Flash, `8 MB` PSRAM) | USB CDC | Primary dual-core build and USB upload |
| **`esp32-s3-wroom-ota`** | ESP32-S3 (`16 MB` Flash, `8 MB` PSRAM) | `espota` (`192.168.4.1`) | Wireless OTA upload to ESP32-S3 SoftAP |
| **`esp32-c3-supermini`** | ESP32-C3 (single-core) | USB CDC | Compact single-core build and USB upload |
| **`esp32-c3-supermini-ota`** | ESP32-C3 (single-core) | `espota` (`192.168.4.1`) | Wireless OTA upload to ESP32-C3 SoftAP |

### USB Build, Flash & Monitor

```bash
# Build default environment (esp32-s3-wroom)
pio run

# Build and upload over USB
pio run -t upload

# Open serial monitor (115200 baud)
pio device monitor
```

### Wi-Fi OTA Updates
Wi-Fi is kept disabled (`WIFI_OFF`) during normal operation. Calling `enterOtaMode({onOTAStatus, shouldExitOtaMode, onOTATick})` starts an isolated Wi-Fi Access Point (`8.5 dBm` TX power, sleep disabled) and launches `ArduinoOTA`:

- **Default SSID:** `ROBOT-OTA`
- **Default Password:** `heslo_pro_ota`
- **Default Hostname:** `battlebot-ota`
- **IP Address:** `192.168.4.1`

Once connected to the robot's AP, upload firmware with:

```bash
# For ESP32-S3
pio run -e esp32-s3-wroom-ota -t upload

# For ESP32-C3
pio run -e esp32-c3-supermini-ota -t upload
```

In single-threaded setups, use `onOTATick` to keep polling your receiver and updating status LEDs while `enterOtaMode()` runs. Exit checks (`shouldExitOtaMode`) are suppressed while a flash write is actively in progress (`isUpdating`), and trigger `ESP.restart()` once OTA is idle.

---

## Core Architecture & Thread Safety

### `RobotCore` & Interface Abstraction
Shared runtime state and hardware access are separated inside `RobotCore` (`include/IRobot.h`):
- **`RobotState`:** Stores shared runtime fields (`currentMs`, `isConnected`, `requestedMode`, `currentMode`, plus robot-specific telemetry/sensor state).
- **`RobotHardware`:** Stores pointers to hardware abstractions (`ITelemetryLink`, `IMotor`, `IReceiver`, etc.).
- **`IRobotMode` & `ModeHandler`:** `ModeHandler::update(robot)` resolves `requestedMode` (falling back safely to `Idle` for unrecognized values), guarantees `IdleMode::init()` runs once at startup, and invokes `init()` on every transition. `execute(robot, input)` runs every control tick.

### `ThreadSafe<T>` Wrapper
Shared variables in `RobotState` use `ThreadSafe<T>` (`include/ThreadSafe.h`), wrapping each field in a dedicated FreeRTOS `portMUX_TYPE` spinlock with overloaded assignment and conversion operators for atomic cross-core access without manual mutex boilerplate.

### Execution Model (`src/main.cpp`)
By default, the template runs a single FreeRTOS task pinned to **Core 0** (compatible with both dual-core ESP32-S3 and single-core ESP32-C3):
- **`ControlLoop` (Core 0, priority 3, stack 8192 B):** Timed deterministically via `vTaskDelayUntil` at `TASK_CONTROL_HZ` (default `200 Hz`, with a minimum 1-tick guard). The Arduino `loop()` task deletes itself immediately.
- Robots with high-rate sensors, independent LED refresh, or continuous UART polling can spawn additional FreeRTOS tasks in `setup()` and share data safely through `RobotState`.

---

## Included Libraries (`lib/`)

Libraries in `lib/` are standalone drivers and are only linked when included and instantiated by your robot:

- **`Motor` (`AM32Motor`):** Bidirectional DShot600 driver using ESP32 RMT TX/RX in open-drain mode. Handles ESC arming, 3D mode activation, a `150 ms` zero-hold **Direction Change Guard** before reversing, and Extended DShot Telemetry (EDT) decoding for eRPM, battery voltage, MCU temperature, and current.
  - *Hardware note:* Each `AM32Motor` instance uses 1 TX + 1 RX RMT channel (ESP32-S3 supports up to 4 BDShot motors natively; ESP32-C3 supports up to 2).
- **`Radio` (`CRSFReceiver`, `CRSFTelemetryLink`):** ExpressLRS / CRSF parser and telemetry uplink over a shared `HardwareSerial` port with CRC8 validation, coherent channel snapshots (`988–2012 µs`), and an immediate link-loss callback (`onDisconnect`).
- **`IndicatorLED`:** Priority-based status LED controller supporting one-shot animations (`Bootup`, `ModeChanged`, `ErrorAlert`, `TelemetrySent`), persistent indications (`Idle`, `Forward`, `Spin`, `Failsafe`, `HardwareError`, `LowBattery`, `OTA_Waiting`, `OTA_Connected`, `OTA_Updating`), and spinlock-protected microsecond flash scheduling.
- **`Accel` (`H3LIS331DL`):** High-g SPI accelerometer driver with configurable per-axis calibration offsets.

---

## EdgeTX Telemetry

Telemetry fields and wire types are defined in one place via `TELEMETRY_FIELD_MAP` in `include/config.h` (supported types: `int8_t`, `uint8_t`, `int16_t`, `uint16_t`, `int32_t`, `uint32_t`, `float`; max 32 fields and 64-byte CRSF frame).

- Packets are sent by `TelemetryManager` every `TELEMETRY_INTERVAL_MS` and immediately on mode changes using CRSF frame type `0x80` (private subtype `0xF3`).
- `scripts/generate_telemetry_lua.py` combines `TELEMETRY_FIELD_MAP` with `edgetx/BBOT.template.lua` to produce three ready-to-copy EdgeTX screens:
  - `BBGRPH.lua`: Auto-scaled graph for any numeric telemetry field (excluding `mode`).
  - `BBVALS.lua`: Active mode, packet counters, and customizable dashboard rows.
  - `BBRAW.lua`: Paginated raw table of all configured fields.

See [`edgetx/README.md`](edgetx/README.md) for SD card installation, custom sensor publishing, and packet layout details.

---

## Safety & Failsafes

- **Startup Self-Test:** `setup()` aggregates initialization results into `hardwareOk`; any failure halts execution in an infinite error loop before `ControlLoop` starts.
- **Link-Loss Failsafe:** When `rxConnected` is `false` (or `onFailsafe()` fires), `robot.state.requestedMode` is forced to `DriveModeType::Idle`. Reconnecting without a mode change re-invokes `currentMode->init(robot)` to restore normal mode state/indications.
- **Safe OTA Guard:** OTA should only be triggered from `Idle` mode. Active flash writes block exit restarts so a transient RC dropout cannot interrupt flashing.