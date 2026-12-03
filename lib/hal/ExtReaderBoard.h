#pragma once

// Folium hardware on the Waveshare ESP32-S3-ePaper-3.97: rocker removed, five
// keys on an MCP23017, APDS-9960 and PN532 on the shared I2C bus.
// Pin map and rationale: folium/docs/01-hardware.md. Enabled by
// -DFREEINK_BOARD_EXT_READER=1 on top of the waveshare_epaper_397 target.

#include <cstdint>

#ifndef FREEINK_BOARD_EXT_READER
#define FREEINK_BOARD_EXT_READER 0
#endif

#if FREEINK_BOARD_EXT_READER

namespace ExtReaderBoard {

constexpr int8_t INT_SHARED = 5;  // MCP23017 + APDS-9960, open-drain, active-low, RTC GPIO
constexpr uint32_t I2C_HZ = 100000;  // speed the PN532 was proven at
constexpr uint8_t CHARGE_CURRENT_300MA = 0x09;  // AXP2101 reg 0x62

// Adjusts the active board profile and makes the shared bus safe. Must run
// before the PMIC is touched and before InputManager::begin().
void begin();

// InputManager button bits (1 << HalGPIO::BTN_*) for the five expander keys.
uint8_t readKeys();

// True while a key event is waiting on the shared INT line.
bool interruptPending();

// Reads the keys directly, which also releases the latched INT. INT reports
// changes, so a key still held at sleep entry would wake the device on release.
bool anyKeyHeld();

// Onboard SHTC3. Blocks about 15 ms. False on a bus or checksum error.
bool readClimate(float& celsius, float& humidityPercent);

// APDS-9960 ambient light (4x gain, 100 ms). Off by default.
bool setLightSensor(bool enabled);
// False until a measurement is ready, or on a bus error.
bool readLux(float& lux);

}  // namespace ExtReaderBoard

#endif
