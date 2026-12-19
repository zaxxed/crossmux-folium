#pragma once

#include <ExtReaderBoard.h>

#if FREEINK_BOARD_EXT_READER

#include "activities/Activity.h"

namespace dashboard {

// Draws the dashboard from what the phone last sent (/.folium/dashboard.json) into the
// framebuffer. Shared by the app and the sleep screen; the caller refreshes the panel.
void drawCurrent(const GfxRenderer& renderer);

}  // namespace dashboard

// The dashboard as an app: the same screen as in sleep. It only displays.
class DashboardActivity final : public Activity {
 public:
  explicit DashboardActivity(GfxRenderer& renderer, MappedInputManager& mappedInput)
      : Activity("Dashboard", renderer, mappedInput) {}

  void onEnter() override;
  void loop() override;
  void render(RenderLock&&) override;
};

#endif
