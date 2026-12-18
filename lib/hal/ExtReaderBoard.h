#pragma once

// Folium hardware on the Waveshare ESP32-S3-ePaper-3.97: rocker removed, five
// keys on an MCP23017, APDS-9960 and PN532 on the shared I2C bus. Optionally the
// magnetic snub (TMAG5273, ExtReaderSnub.h), whose keys join the expander's.
// Pin map and rationale: folium/docs/01-hardware.md. Enabled by
// -DFREEINK_BOARD_EXT_READER=1 on top of the waveshare_epaper_397 target.

#include <cstdint>

#ifndef FREEINK_BOARD_EXT_READER
#define FREEINK_BOARD_EXT_READER 0
#endif

// Folium 1.2 (env folium12): no MCP23017, PN532 or frontlight. The snub is the
// navigation; GPIO5 carries only the APDS-9960 INT. Only PWR and BOOT wake it.
// The old rocker pads are wired one of two ways, one build for each:
//   folium12        GPIO4 TMAG5273 INT, GPIO5 APDS-9960 INT, GPIO6 Back
//   folium12_back4  GPIO4 Back, GPIO5 TMAG5273 INT, GPIO6 APDS-9960 INT
//                   (FOLIUM_V12_BACK4=1, the board wired 2026-12-15)
#ifndef FOLIUM_V12
#define FOLIUM_V12 0
#endif
#ifndef FOLIUM_V12_BACK4
#define FOLIUM_V12_BACK4 0
#endif

#if FREEINK_BOARD_EXT_READER

#include "ExtReaderGesture.h"

namespace ExtReaderBoard {

#if FOLIUM_V12 && FOLIUM_V12_BACK4
constexpr int8_t INT_SHARED = 6;  // APDS-9960 only (old rocker "Down" pad, pull-up R31)
// Back button: old rocker "Up" pad, board pull-up R5, a push button to GND.
constexpr int8_t BACK_PIN = 4;
#else
constexpr int8_t INT_SHARED = 5;  // MCP23017 + APDS-9960, open-drain, active-low, RTC GPIO
// Back button: old rocker "Down" pad, board pull-up R31, a push button to GND.
// It works next to BOOT, which stays Back too. RTC GPIO, so it wakes the reader.
constexpr int8_t BACK_PIN = 6;
#endif
// Folium 1.2 wake keys: BOOT (low when pressed) and the PWR-key sense line, the
// drain of a BSS138 that goes high while PWR is held (folium/docs/01-hardware.md §6).
constexpr int8_t BOOT_PIN = 0;
constexpr int8_t PWR_SENSE_PIN = 1;
constexpr uint32_t I2C_HZ = 100000;  // speed the PN532 was proven at
constexpr uint8_t CHARGE_CURRENT_300MA = 0x09;  // AXP2101 reg 0x62

// Adjusts the active board profile and makes the shared bus safe. Must run
// before the PMIC is touched and before InputManager::begin().
void begin();

// InputManager button bits (1 << HalGPIO::BTN_*) for the five expander keys,
// the snub and the Back button (BACK_PIN).
uint8_t readKeys();

// True while a key event is waiting on the shared INT line, or the snub needs polling.
bool interruptPending();

#if FOLIUM_V12
// BOOT: a short press is Back (on release); held BOOT_HOLD_MS it is a hold instead,
// reported once here. Folium 1.2 turns gestures on or off with it.
constexpr uint32_t BOOT_HOLD_MS = 1000;
bool takeBootHold();
#endif

// Reads the keys directly, which also releases the latched INT. INT reports
// changes, so a key still held at sleep entry would wake the device on release.
bool anyKeyHeld();

// Onboard SHTC3. Blocks about 15 ms. False on a bus or checksum error.
bool readClimate(float& celsius, float& humidityPercent);

// APDS-9960 ambient light (4x gain, 100 ms). Off by default.
bool setLightSensor(bool enabled);
// False until a measurement is ready, or on a bus error.
bool readLux(float& lux);

// Call on every main loop pass. Runs the APDS-9960 only for what is enabled.
void updateProximity(bool pocketSleep, bool pageSwipes);
// The sensor has been covered and dark for 3 s.
bool inPocket();
// One swipe relative to the board, consumed on read.
ExtReaderGesture::Swipe takeSwipe();
// True once after a swipe, for the inactivity timer.
bool hadSwipe();
// Switches the APDS-9960 off. True if the device is in a pocket, where a key may
// stay pressed and sleep must not wait for its release.
bool prepareForSleep();
// Last step before deep sleep: returns the ext1 wake mask (all wake on low).
// Folium 1.x: keys on GPIO5, Back on GPIO6, the snub on GPIO4 (armed here).
// Folium 1.2: BOOT only, plus an ext0 wake on the PWR sense line, armed here;
// the snub sensor is put to sleep.
uint64_t armWake();

}  // namespace ExtReaderBoard

#endif
