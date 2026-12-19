#include "DashboardActivity.h"

#if FREEINK_BOARD_EXT_READER

#include <HalClock.h>
#include <HalPowerManager.h>
#include <HalStorage.h>

#include "CrossPointSettings.h"
#include "DashboardView.h"

namespace dashboard {

namespace {
constexpr char SNAPSHOT_PATH[] = "/.folium/dashboard.json";
constexpr size_t SNAPSHOT_MAX_BYTES = 64 * 1024;
}  // namespace

void drawCurrent(const GfxRenderer& renderer) {
  Snapshot snapshot;
  std::string json;
  if (!Storage.exists(SNAPSHOT_PATH)) {
    LOG_DBG("DASH", "No snapshot yet");
  } else if (!Storage.readFileToString("DASH", SNAPSHOT_PATH, SNAPSHOT_MAX_BYTES, json) ||
             !parseSnapshot(json.data(), json.size(), snapshot)) {
    LOG_ERR("DASH", "Snapshot unreadable (%u bytes)", static_cast<unsigned>(json.size()));
  }
  const Context context{halClock.hasValidTime() ? halClock.nowUtc() : 0, SETTINGS.clockFormat == 1,
                        powerManager.getBatteryPercentage()};
  draw(renderer, snapshot, context);
}

}  // namespace dashboard

void DashboardActivity::onEnter() {
  Activity::onEnter();
  requestUpdate();
}

void DashboardActivity::loop() {
  if (mappedInput.wasReleased(MappedInputManager::Button::Back)) {
    activityManager.goToApps();
  } else if (mappedInput.wasReleased(MappedInputManager::Button::Confirm)) {
    requestUpdate();
  }
}

void DashboardActivity::render(RenderLock&&) {
  dashboard::drawCurrent(renderer);
  renderer.displayBuffer(HalDisplay::HALF_REFRESH);
}

#endif
