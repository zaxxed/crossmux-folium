#pragma once

#include <ctime>

#include "DashboardModel.h"

class GfxRenderer;

namespace dashboard {

struct Context {
  time_t now = 0;  // 0: the clock is not set
  bool use12Hour = false;
  int batteryPercent = 0;
};

// Clears the framebuffer and draws the whole 480 x 800 dashboard. The caller refreshes the panel.
void draw(const GfxRenderer& renderer, const Snapshot& snapshot, const Context& context);

}  // namespace dashboard
