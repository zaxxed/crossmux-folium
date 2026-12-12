#pragma once

#include <ExtReaderBoard.h>

#if FREEINK_BOARD_EXT_READER

#include <ExtReaderSnub.h>

#include "activities/Activity.h"

// Settings > Controls > Calibrate Snub. Walks through the four steps of
// ExtReaderSnub's calibration (hands off, right edge, top edge, middle) and
// saves the result. The knob's keys are off while it runs, so Back (BOOT)
// cancels; once calibrated, a press of the knob finishes and doubles as a test.
class SnubCalibrationActivity final : public Activity {
 public:
  explicit SnubCalibrationActivity(GfxRenderer& renderer, MappedInputManager& mappedInput)
      : Activity("SnubCalibration", renderer, mappedInput) {}

  void onEnter() override;
  void onExit() override;
  void loop() override;
  void render(RenderLock&&) override;
  bool preventAutoSleep() override { return running(); }

 private:
  struct Shown {
    ExtReaderSnub::CalStep step = ExtReaderSnub::CalStep::Idle;
    uint8_t phase = 0;
    ExtReaderSnub::CalError error = ExtReaderSnub::CalError::None;
  };

  Shown shown_;

  bool running() const;
  void start();
  void refresh();
};

#endif
