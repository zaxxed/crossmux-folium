#pragma once

#include <ExtReaderBoard.h>

#if FREEINK_BOARD_EXT_READER

#include "activities/Activity.h"

// Temperature and humidity (SHTC3) and ambient light (APDS-9960) on one screen.
class RoomSensorActivity final : public Activity {
 public:
  explicit RoomSensorActivity(GfxRenderer& renderer, MappedInputManager& mappedInput)
      : Activity("RoomSensor", renderer, mappedInput) {}

  void onEnter() override;
  void loop() override;
  void render(RenderLock&&) override;
  void onExit() override;

 private:
  // Preformatted on the main task, "--" until a reading arrives.
  struct Values {
    char temperature[8] = "--";
    char humidity[8] = "--";
    char light[8] = "--";
  };

  Values shown_;
  unsigned long lastReadMs_ = 0;
  bool firstReadDone_ = false;
  uint8_t rendersSinceClean_ = 0;

  void measure(bool forceRedraw);
};

#endif
