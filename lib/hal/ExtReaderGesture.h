#pragma once

// Pure logic for the APDS-9960: swipe direction and pocket detection. No
// hardware access, so it can be tested on the host.

#include <stdint.h>

namespace ExtReaderGesture {

enum class Swipe : uint8_t { None, Up, Right, Down, Left };

// Compares how unevenly opposite photodiodes are lit when the hand arrives and
// when it leaves. Feed every FIFO dataset, then call finish() once the engine
// has left gesture mode.
class Decoder {
 public:
  void add(const uint8_t up, const uint8_t down, const uint8_t left, const uint8_t right) {
    if (up < MIN_COUNT || down < MIN_COUNT || left < MIN_COUNT || right < MIN_COUNT) return;
    const int16_t vertical = ratio(up, down);
    const int16_t horizontal = ratio(left, right);
    if (samples_ < HEAD) {
      firstVertical_ += vertical;
      firstHorizontal_ += horizontal;
    }
    lastVertical_[samples_ % HEAD] = vertical;
    lastHorizontal_[samples_ % HEAD] = horizontal;
    if (samples_ < UINT16_MAX) ++samples_;
  }

  Swipe finish() {
    Swipe result = Swipe::None;
    if (samples_ >= MIN_SAMPLES) {
      int vertical = -firstVertical_;
      int horizontal = -firstHorizontal_;
      for (int i = 0; i < HEAD; ++i) {
        vertical += lastVertical_[i];
        horizontal += lastHorizontal_[i];
      }
      vertical_ = vertical / HEAD;
      horizontal_ = horizontal / HEAD;
      const int absV = vertical_ < 0 ? -vertical_ : vertical_;
      const int absH = horizontal_ < 0 ? -horizontal_ : horizontal_;
      // Same signs as the Adafruit driver used in the hardware test.
      if (absH >= THRESHOLD && absH > absV) {
        result = horizontal_ > 0 ? Swipe::Right : Swipe::Left;
      } else if (absV >= THRESHOLD && absV > absH) {
        result = vertical_ > 0 ? Swipe::Down : Swipe::Up;
      }
    }
    lastSamples_ = samples_;
    reset();
    return result;
  }

  void reset() {
    samples_ = 0;
    firstVertical_ = 0;
    firstHorizontal_ = 0;
  }

  bool empty() const { return samples_ == 0; }

  // Values behind the last finish(), for the log.
  int vertical() const { return vertical_; }
  int horizontal() const { return horizontal_; }
  int lastSamples() const { return lastSamples_; }

 private:
  static constexpr uint8_t MIN_COUNT = 10;
  static constexpr int HEAD = 2;  // datasets averaged at each end
  static constexpr int MIN_SAMPLES = 4;
  static constexpr int THRESHOLD = 30;  // percent

  static int16_t ratio(const int a, const int b) { return static_cast<int16_t>((a - b) * 100 / (a + b)); }

  uint16_t samples_ = 0;
  int firstVertical_ = 0;
  int firstHorizontal_ = 0;
  int16_t lastVertical_[HEAD] = {};
  int16_t lastHorizontal_[HEAD] = {};
  int vertical_ = 0;
  int horizontal_ = 0;
  int lastSamples_ = 0;
};

// Turns a swipe relative to the board into one relative to the page.
// quarterTurns = clockwise rotation of the device from portrait.
inline Swipe rotate(const Swipe swipe, const uint8_t quarterTurns) {
  if (swipe == Swipe::None) return swipe;
  return static_cast<Swipe>((static_cast<uint8_t>(swipe) - 1 + quarterTurns) % 4 + 1);
}

// Something close to the sensor AND dark. The clear channel is used rather than
// lux because the lux formula clamps to 0 under infrared-rich light.
constexpr uint8_t COVERED_PROXIMITY = 180;
constexpr uint8_t UNCOVERED_PROXIMITY = 50;
constexpr uint16_t DARK_CLEAR = 12;  // counts at 4x gain, 100 ms; about 3 lux
constexpr uint32_t POCKET_HOLD_MS = 3000;

inline bool looksPocketed(const uint8_t proximity, const uint16_t clear) {
  return proximity >= COVERED_PROXIMITY && clear <= DARK_CLEAR;
}

class PocketTimer {
 public:
  // True once the sensor has looked pocketed without a break for POCKET_HOLD_MS.
  bool update(const bool pocketed, const uint32_t nowMs) {
    if (!pocketed) {
      active_ = false;
      return false;
    }
    if (!active_) {
      active_ = true;
      sinceMs_ = nowMs;
    }
    return nowMs - sinceMs_ >= POCKET_HOLD_MS;
  }
  void reset() { active_ = false; }

 private:
  bool active_ = false;
  uint32_t sinceMs_ = 0;
};

}  // namespace ExtReaderGesture
