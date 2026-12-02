# ESP32-S3 Melty Brain Combat Robot Firmware (150g Antweight)

Modular, real-time FreeRTOS firmware for a 150 g Antweight differential-drive **Melty Brain** combat robot built around a custom **ESP32-S3-WROOM-1** PCB. The firmware integrates Bidirectional DShot600 motor control with Extended DShot Telemetry (EDT), dual high-g SPI accelerometers, ExpressLRS/CRSF radio control with custom EdgeTX telemetry, a hardware-timed WS2812B POV LED strip, and Wi-Fi Over-The-Air (OTA) updates.

**Author:** Jakub Nosek (CTU FEE Prague)

## Table of Contents
- [Hardware Architecture](#hardware-architecture)
- [Repository Structure](#repository-structure)
- [Build, Flash & OTA Updates](#build-flash--ota-updates)
- [System Architecture & Thread Safety](#system-architecture--thread-safety)
- [FreeRTOS Threading & Timing](#freertos-threading--timing)
- [Custom Libraries (`lib/`)](#custom-libraries-lib)
- [Controls & Drive Modes](#controls--drive-modes)
- [EdgeTX Telemetry](#edgetx-telemetry)
- [Visual Feedback (Status LED & POV Strip)](#visual-feedback-status-led--pov-strip)
- [Safety & Failsafes](#safety--failsafes)

---

## Hardware Architecture

The firmware targets a custom combat robot PCB featuring the following peripherals (pin assignments defined in `include/config.h`):

| Subsystem | Hardware | Interface / Pins | Notes |
| :--- | :--- | :--- | :--- |
| **MCU** | ESP32-S3-WROOM-1 | Dual-core 240 MHz, 16 MB Flash, 8 MB PSRAM | Native USB CDC, RMT TX/RX, SPI, Wi-Fi (OTA only) |
| **Accelerometers** | 2× H3LIS331DLTR | SPI (`SCK=12`, `MISO=13`, `MOSI=11`, `CS1=9`, `CS2=10`) + `INT1` (`5`, `7`) | ±200 g range, 1000 Hz ODR, BDU enabled |
| **ESCs / Motors** | 2× AM32 ESC (7 pole pairs) | Bidirectional DShot600 via RMT (`L=41`, `R=42`) | 4.7 kΩ pull-ups on PCB; reserved TLM pins (`15`, `16`) |
| **Radio** | ExpressLRS / CRSF Receiver | UART1 (`RX=1`, `TX=2`) | Shared UART for RC channels and telemetry uplink |
| **Visual UI** | Status LED + 10-LED WS2812B strip | `LED=14`, `LED_STRIP=17` (RMT) | Heading flash, status codes, spinning POV graphics |
| **Power & Protection** | TLV75533PDBV (3.3 V LDO) | 5 V input from ESC BEC | Schottky, Zener, and PTC fuse protection; optional battery ADC divider on `GPIO4` |

---

## Repository Structure

```text
.
├── assets/led-strip/       # Source PNG graphics for the POV LED strip
├── edgetx/                 # EdgeTX Lua template, setup guide, and generated telemetry scripts
├── include/                # Hardware interfaces (IMotor, IAccel, ...), ThreadSafe<T>, config.h
├── lib/
│   ├── Accel/              # H3LIS331DL SPI driver
│   ├── IndicatorLED/       # Status LED indications, animations, and timed heading flash
│   ├── Motor/              # AM32 Bidirectional DShot600 & EDT driver (RMT)
│   ├── POVDisplay/         # WS2812B RMT driver, sector math, and generated image tables
│   └── Radio/              # CRSF receiver parser and CRSF telemetry transmitter
├── scripts/                # PlatformIO pre-build generators for EdgeTX Lua & POV images
├── src/
│   ├── Core/               # ModeHandler state machine and TelemetryManager
│   ├── Modes/              # IdleMode, ForwardMode, SpinMode implementations
│   ├── Utils/              # SignalProcessing, Kinematics, TelemetryUtils
│   ├── OTA.cpp / OTA.h     # Wi-Fi SoftAP ArduinoOTA routine
│   └── main.cpp            # Hardware initialization, ISRs, and FreeRTOS tasks
└── platformio.ini          # PlatformIO project and build environments
```

---

## Build, Flash & OTA Updates

### Prerequisites
- [PlatformIO](https://platformio.org/) (CLI or VS Code extension)
- Python 3 (used by the PlatformIO pre-build scripts in `scripts/`)

The project builds on the `pioarduino/platform-espressif32` (`51.03.07`) Arduino platform. Every build automatically executes two pre-build scripts:
1. `scripts/platformio_generate_telemetry.py` — regenerates EdgeTX telemetry Lua scripts in `edgetx/SCRIPTS/TELEMETRY/` from `TELEMETRY_FIELD_MAP`.
2. `scripts/platformio_generate_led_strip_images.py` — regenerates compile-time POV RGB lookup tables in `lib/POVDisplay/GeneratedLEDStripImages.*` from `assets/led-strip/`.

### PlatformIO Environments

| Environment | Target | Upload Method | Description |
| :--- | :--- | :--- | :--- |
| **`esp32-s3-wroom`** *(default)* | ESP32-S3 (`16 MB` Flash, `8 MB` PSRAM) | USB CDC | Primary combat robot build and USB upload |
| **`esp32-s3-wroom-ota`** | ESP32-S3 (`16 MB` Flash, `8 MB` PSRAM) | `espota` (`192.168.4.1`) | Wireless OTA upload to the ESP32-S3 SoftAP |
| **`esp32-c3-supermini`** | ESP32-C3 (single-core) | USB CDC | Alternative compact ESP32-C3 target |
| **`esp32-c3-supermini-ota`** | ESP32-C3 (single-core) | `espota` (`192.168.4.1`) | Wireless OTA upload to the ESP32-C3 SoftAP |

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
Wi-Fi remains disabled (`WIFI_OFF`) during normal operation to avoid radio interference and current spikes. The OTA routine (`src/OTA.h`, `src/OTA.cpp`) uses `enterOtaMode(OTACallbacks)` to report `OTAStatus` transitions (`Starting`, `Waiting`, `Connected`, `Updating`, `Finished`, `Error`) to the LEDs and exit cleanly on demand.

To flash firmware wirelessly:
1. Disarm the robot into **Idle** mode (`leftSwitch` OFF).
2. Engage the **Left Shoulder Switch** (`CH12`). The robot starts an isolated Wi-Fi SoftAP (`8.5 dBm` TX power, sleep disabled) and launches `ArduinoOTA`:
   - **SSID:** `MELTY-OTA`
   - **Password:** `heslo_pro_ota`
   - **Hostname:** `meltybrain-ota`
   - **IP Address:** `192.168.4.1`
3. Connect your computer to the `MELTY-OTA` network. The status LED transitions from `OTA_Waiting` to `OTA_Connected`.
4. Upload the firmware using the dedicated OTA environment:
   ```bash
   pio run -e esp32-s3-wroom-ota -t upload
   ```
5. Release the **Left Shoulder Switch** (or turn off the transmitter) to exit OTA mode. The `shouldExit` callback triggers `ESP.restart()` and the robot boots back into normal operation.

---

## System Architecture & Thread Safety

The firmware uses a state-driven, interface-abstracted architecture built around `RobotCore`, separating shared state from hardware access:

- **`RobotState`:** Stores thread-safe runtime data (timestamps, RC connection state, drive mode, dual accelerometer readings, ESC eRPM and voltage).
- **`RobotHardware`:** Holds abstract interface pointers (`IMotor`, `IEscFeedback`, `IAccel`, `IReceiver`, `ITelemetryLink`, `IndicatorLED`, `POVDisplay`) defined in `include/`.
- **State Machine (`src/Core/ModeHandler`):** Maps switch states to `DriveModeType` (`Idle`, `Forward`, `Spin`), manages mode transitions, calls `init()` on mode entry, and delegates cyclic execution to the active `IRobotMode::execute(RobotCore&, const ReceiverInput&)`.
- **Utilities (`src/Utils/`):** Encapsulates RC normalization (`SignalProcessing`), rotational math (`Kinematics`), and CRSF packet packing (`TelemetryUtils`).

### `ThreadSafe<T>` Wrapper
All shared fields inside `RobotState` are wrapped in `ThreadSafe<T>` (`include/ThreadSafe.h`):
- Protects each variable with a dedicated FreeRTOS hardware spinlock (`portMUX_TYPE`).
- Overloads assignment and conversion operators for transparent read/write access in application code.
- Guarantees atomic transactions for multi-byte structures such as `AccelData`, preventing data tearing across CPU cores without RTOS context-switch overhead.

---

## FreeRTOS Threading & Timing

The workload is distributed across four FreeRTOS tasks pinned to the two ESP32-S3 cores:

| Task | Core | Priority | Stack | Execution Model / Rate | Responsibility |
| :--- | :---: | :---: | :---: | :--- | :--- |
| **`Accel_Task`** | 1 | 4 (Highest) | 4096 B | Dual `RISING` ISR + 800 µs rate limiter (~1000 Hz) + 5 ms timeout | Reads both H3LIS331DL sensors over SPI, updates `RobotState`, and wakes `ControlLoop`. |
| **`ControlLoop`** | 0 | 3 | 8192 B | Event-driven via task notification (~1000 Hz) | Reads receiver snapshot and ESC feedback, runs `ModeHandler` and active drive mode, checks failsafe/OTA, dispatches telemetry. |
| **`CRSF_RX`** | 0 | 2 | 4096 B | Periodic (`TASK_RECEIVER_HZ = 500 Hz`) | Polls UART1 and decodes incoming CRSF frames. |
| **`LED_Control`** | 1 | 2 | 2048 B | Periodic (`TASK_LED_HZ = 1000 Hz`) | Updates status LED patterns/flashes and WS2812B POV display frames. |

### Dual-Accelerometer Redundancy & Rate Limiting
Both H3LIS331DL accelerometers generate independent 1000 Hz Data-Ready interrupts (`accel1_isr`, `accel2_isr`). Because each sensor uses an independent internal oscillator, triggering reads on every edge would run the control loop at ~2000 Hz with half-stale data. `Accel_Task` accepts notifications from **either** sensor while enforcing an `800 µs` minimum interval between SPI reads:
- Under normal operation, both sensors are read together at ~1000 Hz.
- If one accelerometer or interrupt line fails during combat, the remaining sensor continues driving the loop at 1000 Hz.
- If both interrupts fail, the `5 ms` notification timeout ensures the control loop never deadlocks.

---

## Custom Libraries (`lib/`)

- **`Accel` (`H3LIS331DL`):** Configures the high-g accelerometers for ±200 g full scale, 1000 Hz ODR, Block Data Update (BDU), and Data-Ready output on `INT1`. Performs single-transaction 6-byte SPI reads, applies per-axis calibration offsets from `include/config.h`, and outputs acceleration in m/s².
- **`Motor` (`AM32Motor`):** Implements Bidirectional DShot600 over the ESP32-S3 RMT TX/RX peripherals in open-drain mode. Automatically handles arming and 3D mode activation, enforces a `150 ms` zero-hold **Direction Change Guard** before reversing rotation, and decodes GCR/CRC-validated Extended DShot Telemetry (EDT) for eRPM, battery voltage, MCU temperature, and current.
- **`Radio` (`CRSFReceiver`, `CRSFTelemetryLink`):** Parses CRSF frames over a shared `HardwareSerial` port with CRC8 validation, provides coherent thread-safe channel snapshots (`988–2012 µs`), triggers an immediate failsafe callback on link loss, and transmits custom telemetry frames back to the transmitter.
- **`IndicatorLED`:** Drives the discrete status LED with priority-based one-shot animations, persistent mode/error indications, and spinlock-protected microsecond flash scheduling for heading indication in Spin mode.
- **`POVDisplay`:** Drives the 10-pixel WS2812B strip via RMT (`LEDStripMath` + `GeneratedLEDStripImages`), supporting both static boot/failsafe animations and angle-integrated spinning graphics.

---

## Controls & Drive Modes

### Receiver Input Mapping
Channel assignments are defined once via `RECEIVER_INPUT_MAP` in `include/config.h` and normalized by `SignalProcessing`:
- **Sticks:** Normalized to `-1000..1000` with a `±20 µs` center deadband (`1500 µs` center, `988–2012 µs` range).
- **Potentiometers:** Normalized to `-1000..1000` without deadband.
- **Two-state switches:** Boolean (`>= 1500 µs` is `true`).
- **Three-state switches:** `-1` (`<= 1300 µs`), `0`, or `1` (`>= 1700 µs`).
- **Six-state switch:** Discrete index `0..5` mapped across equally spaced midpoints.

| Channel | Config Field | Input Type | Function |
| :---: | :--- | :--- | :--- |
| **CH1** | `rightStickHorizontal` | Stick | Forward: steering / Spin: variable heading offset rate |
| **CH2** | `rightStickVertical` | Stick | Forward: throttle / Spin: translation amplitude |
| **CH3** | `leftStickVertical` | Stick | Spin: rotational throttle (spin power) |
| **CH4** | `leftStickHorizontal` | Stick | Mapped auxiliary stick input |
| **CH5** | `leftSwitch` | 2-pos Switch | Master Arm (`OFF` = Idle, `ON` = Armed) |
| **CH6** | `left3StateSwitch` | 3-pos Switch | Forward: power expo curve (`1 / 3 / 5`) |
| **CH7** | `right3StateSwitch` | 3-pos Switch | Forward: steering expo curve |
| **CH8** | `rightSwitch` | 2-pos Switch | Armed mode select (`ON` = Forward, `OFF` = Spin) |
| **CH9** | `leftPot` | Potentiometer | Forward: power expo amount / Spin: IMU radius tuning |
| **CH10** | `rightPot` | Potentiometer | Forward: steering expo amount / Spin: LED heading offset (`-π..+π`) |
| **CH11** | `sixStateSwitch` | 6-pos Switch | Spin: POV display image (`0` = Off, `1` = test pattern, `2..5` = images 1–4) |
| **CH12** | `leftShoulderSwitch` | 2-pos Switch | Hold in `Idle` mode to enter Wi-Fi OTA |

### Drive Modes
- **Idle Mode (`leftSwitch = OFF`):** Motors are stopped. Toggling `leftShoulderSwitch` enters Wi-Fi OTA mode.
- **Forward Mode (`leftSwitch = ON`, `rightSwitch = ON`):** Standard differential drive with locally scaled potentiometer expo (`0..1000`) and turn limits (`FORWARD_MAX_MOVING_TURN_PERCENT = 40`, `FORWARD_MAX_STANDING_TURN_POWER = 50`).
- **Spin Mode (`leftSwitch = ON`, `rightSwitch = OFF`):** Melty Brain rotational translation using exclusively the dual accelerometers for angular velocity and heading estimation.
  - `leftStickVertical` controls spin power; `leftPot` adjusts the effective IMU radius.
  - `rightStickVertical` controls translation amplitude.
  - `rightStickHorizontal` continuously rotates the variable translation heading offset at up to 1 revolution per second; the offset persists when the stick is released.
  - `rightPot` applies a constant heading offset (`-π..+π`) exclusively to the directional LED flash to align the visual indicator with the translation vector.

---

## EdgeTX Telemetry

Telemetry fields and wire types are declared centrally via `TELEMETRY_FIELD_MAP` in `include/config.h`. Data is transmitted inside CRSF frame type `0x80` using private payload subtype `0xF3` (do not enable simultaneously with ArduPilot/Yaapu passthrough telemetry).

- **Update rate:** Every `500 ms` (`TELEMETRY_INTERVAL_MS`), plus immediate transmission on drive mode transitions.
- **Current payload fields:** `mode` (`uint8_t`), `rpm` (`float`), `accel1X/Y/Z` (`float`, m/s²), `accel2X/Y/Z` (`float`, m/s²), `escLeftRpm` (`int32_t`), `escLeftVolts` (`float`), `escRightRpm` (`int32_t`), `escRightVolts` (`float`).
- **Generated Lua screens:** `scripts/generate_telemetry_lua.py` produces `BBGRPH.lua` (RPM & acceleration graphs), `BBVALS.lua` (formatted dashboard), and `BBRAW.lua` (paginated raw table) for 128×64 EdgeTX radios.

Installation and RadioMaster Boxer setup instructions are documented in [`edgetx/README.md`](edgetx/README.md).

---

## Visual Feedback (Status LED & POV Strip)

### Status LED — One-Shot Animations (High Priority)
| Animation | Duration | Pattern |
| :--- | :--- | :--- |
| **`Bootup`** | 2000 ms | 4 Hz flash (125 ms ON / 125 ms OFF) |
| **`ModeChanged`** | 500 ms | 10 Hz fast flash (50 ms ON / 50 ms OFF) |
| **`ErrorAlert`** | 3000 ms | 5 Hz flash (100 ms ON / 100 ms OFF) |
| **`TelemetrySent`** | 100 ms | Single 50 ms pulse |

### Status LED — Persistent Indications
| State | Pattern | Meaning |
| :--- | :--- | :--- |
| **`Idle`** | Heartbeat (2× 100 ms blinks / 2 s) | Disarmed, ready |
| **`Forward`** | Solid ON | Armed in Forward drive mode |
| **`Spin`** | Dynamic heading flash | Flashes at target heading angle |
| **`Failsafe`** | 2 Hz blink (250 ms ON / 250 ms OFF) | RC link lost |
| **`HardwareError`** | ~16 Hz strobe (30 ms ON / 30 ms OFF) | Fatal hardware initialization failure |
| **`LowBattery`** | 2× 100 ms blinks / 1 s | Low battery warning |
| **`OTA_Waiting`** | 3× 100 ms blinks / 2 s | OTA AP active, waiting for Wi-Fi client |
| **`OTA_Connected`** | 3× 100 ms blinks + 800 ms pulse / 2 s | Client connected to `MELTY-OTA` |
| **`OTA_Updating`** | 10 Hz strobe (50 ms ON / 50 ms OFF) | Firmware flash write in progress |

### POV LED Strip (WS2812B via RMT)
- **Geometry:** 10 LEDs (`LED_STRIP_LED_COUNT = 10`) mounted along one radius with pixel `0` at the outer edge, brightness `32`, disabled via `USE_LED_STRIP = false`.
- **Angular rendering:** 96 sectors (`LED_STRIP_SECTOR_COUNT = 96`) with radial sector divisors `{1, 1, 1, 1, 2, 2, 4, 4, 8, 16}` so inner pixels reuse pre-blended colors over wider arcs.
- **Optimization:** Refresh rate is capped at `1200 Hz`. After the initial full clear, only the shortest outer-first prefix containing changed pixels is transmitted, and unchanged frames are skipped.
- **Custom graphics:** Place PNG images in `assets/led-strip/` (currently `heart.png`, `rotorama.png`, `skull.png`, `star.png`). They are compiled automatically during build via `scripts/generate_led_strip_images.py` and assigned alphabetically to six-position switch slots 3–6 (with a built-in test pattern on slot 2). Use `scripts/preview_led_strip_image.py` to preview output offline; see [`assets/led-strip/README.md`](assets/led-strip/README.md) for guidelines.

---

## Safety & Failsafes

- **Startup Self-Test:** `setup()` verifies initialization of both ESC drivers and both H3LIS331DL accelerometers. Any failure locks the robot in an infinite `HardwareError` LED state before tasks or motor outputs start.
- **CRSF Link Failsafe:** On radio signal loss, `CRSFReceiver` invokes `onFailsafe()`, immediately forcing `requestedMode` to `DriveModeType::Idle`, stopping both motors, and displaying failsafe patterns on both LEDs.
- **Motor Direction Change Guard:** `AM32Motor` enforces a `150 ms` stop hold before permitting reversal between forward and reverse DShot commands.
- **Dual-Sensor & Timeout Resilience:** Loss of one accelerometer interrupt preserves 1000 Hz operation; loss of both falls back to the `5 ms` RTOS wait timeout so control and failsafe logic never deadlock.
- **Safe OTA Entry & Exit:** OTA mode can only be entered while disarmed (`Idle`). Releasing the OTA switch or losing RC connection triggers an automatic `ESP.restart()`.