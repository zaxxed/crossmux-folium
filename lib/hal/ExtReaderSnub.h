#pragma once

// Magnetic snub: a TMAG5273 Hall sensor under a tilting knob with a disc magnet
// gives Right / Left / Up / Down (tilt) and Select (press). Design and bench
// results: folium/docs/05-magnetic-snub.md. Part of the Folium board layer
// (ExtReaderBoard), which ORs these keys into the expander keys.
//
// Tmag5273.h and SnubNav.h are copies of folium/firmware/hwtest/lib/board/src:
// change them there (the host test, tools/test_snub.cpp, covers SnubNav) and
// copy them over.
//
// Calibration comes from NVS (namespace "snub", key "cfg"), where the hwtest
// `snub` app's 'c' command stores it. Without it the snub stays off.

#include <cstdint>

namespace ExtReaderSnub {

// TMAG5273 INT, open-drain, active-low. Old rocker "Up" pad, the PN532 IRQ wire
// (no PN532 in the snub build), board pull-up R5. RTC GPIO, so it wakes from
// deep sleep.
constexpr int8_t INT_PIN = 4;

// Probes the sensor, loads the calibration and sets the rest field. Wire must
// be up. False if there is no sensor or no calibration (snub off).
bool begin();

// Keys held now, in expander bit order (bit 0..4 = Right, Select, Left, Up,
// Down). Polls the sensor while the knob is in use; otherwise only checks INT.
uint8_t readKeys();

// The knob needs polling: INT fired, or it moved within the last second.
bool active();

// A key is held now. Polls the sensor, for the sleep path.
bool held();

// Arms wake-up-and-sleep for deep sleep. Returns the wake pin bit to add, or 0
// when there is no snub or the knob is still deflected (then a 20 s timer wake
// checks again, see retryWake()).
uint64_t armForSleep();

// After the 20 s timer wake that armForSleep() set: true if the reader should go
// straight back to sleep (it was woken only to re-check the knob).
bool retryWake();

}  // namespace ExtReaderSnub
