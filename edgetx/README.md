# BattleBot EdgeTX Telemetry

This directory contains the EdgeTX decoder and display template for the
firmware's private CRSF telemetry packet. It targets EdgeTX 2.8+ and ExpressLRS
3.5+.

## Generate and install

`include/config.h` is the single source of truth for packet fields:

```cpp
#define TELEMETRY_FIELD_MAP(X) \
    X(mode, uint8_t)           \
    X(battVolts, float)