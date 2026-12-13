#pragma once

#include <ExtReaderBoard.h>

#if FREEINK_BOARD_EXT_READER

#include <ExtReaderSnub.h>

#include <functional>

#include "activities/Activity.h"

// Settings > Controls > Calibrate Snub. Walks through the four steps of
// ExtReaderSnub's calibration (hands off, right edge, top edge, middle) and
// saves the result. The knob's keys are off while it runs, so Back (BOOT)
// cancels; once calibrated, a press of the knob finishes and doubles as a test.
//
// First run (Folium 1.2, onDone set): opened at boot when the snub needs a
// calibration. The snub is the only navigation then, so it can't be left: Back
// starts it again, and onDone runs once it is calibrated.
class SnubCalibrationActivity final : public Activity {
 public:
  explicit SnubCalibrationActivity(GfxRenderer& renderer, MappedInputManager& mappedInput,
                                   std::function<void()> onDone = nullptr)
      : Activity("SnubCalibration", renderer, mappedInput), onDone_(std::move(onDone)) {}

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
  std::function<void()> onDone_;

  bool running() const;
  void start();
  void refresh();
};

#endif
