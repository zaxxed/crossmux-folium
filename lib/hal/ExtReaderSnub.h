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
// Calibration lives in NVS (namespace "snub", key "cfg"). Settings > Controls >
// Calibrate Snub writes it (calibrationStart() below), as does the hwtest `snub`
// app's 'c' command. Without it the snub stays off.

#include <cstdint>

#ifndef FOLIUM_V12
#define FOLIUM_V12 0
#endif
#ifndef FOLIUM_V12_BACK4
#define FOLIUM_V12_BACK4 0
#endif

namespace ExtReaderSnub {

// TMAG5273 INT, open-drain, active-low. RTC GPIO, so it wakes from deep sleep.
#if FOLIUM_V12 && FOLIUM_V12_BACK4
// Folium 1.2, env folium12_back4: old rocker "Fn" pad, board pull-up R67.
constexpr int8_t INT_PIN = 5;
#else
// Old rocker "Up" pad, the PN532 IRQ wire (no PN532 in the snub build), board
// pull-up R5.
constexpr int8_t INT_PIN = 4;
#endif

// Probes the sensor, loads the calibration and sets the rest field. Wire must
// be up. False if there is no sensor or no calibration (snub off).
bool begin();

// The sensor answered at boot (calibrated or not).
bool present();

// The Settings toggle. Off: no keys, no wake, the sensor sleeps (5 nA).
void setEnabled(bool enabled);

// Dial (Settings > Controls > Snub Dial): circling the tilted knob scrolls, one
// Down press per step clockwise and one Up press anticlockwise (swapped when
// inverted). mode: 0 off, 1 normal, 2 inverted. speed, the turn for one step:
// 0 fast (180 degrees), 1 medium (270), 2 slow (360).
void setDial(uint8_t mode, uint8_t speed);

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

// Folium 1.2: the snub doesn't wake the reader. Keeps the rest field for the
// next wake and puts the sensor to sleep (5 nA).
void parkForSleep();

// The sensor is there but the snub is off because it has no calibration, or the
// rest field moved since it was calibrated. Folium 1.2 then opens the
// calibration at boot, before anything else: the snub is its only navigation.
bool needsCalibration();

// After the 20 s timer wake that armForSleep() set: true if the reader should go
// straight back to sleep (it was woken only to re-check the knob).
bool retryWake();

// Guided calibration, the same steps as the hwtest app: rest (hands off), the
// right edge pressed fully, the top edge, then the middle. Each move is caught when it starts, its
// peak taken over 1.5 s, and the step ends once the knob is let go. The snub's
// keys are off while it runs. Call calibrationPoll() on every loop pass.
enum class CalStep : uint8_t { Idle, Rest, Right, Up, Press, Done, Failed };
enum class CalError : uint8_t { None, NoSensor, NoMagnet, Timeout, LittleTilt, LittlePress, NotSquare, PressLeans, EdgeLikeCentre, Save };
void calibrationStart();
void calibrationCancel();
void calibrationPoll();
CalStep calibrationStep();
// Within Right / Up / Press: 0 waiting for the move, 1 holding (peak being
// taken), 2 waiting for the release.
uint8_t calibrationPhase();
CalError calibrationError();

}  // namespace ExtReaderSnub
