#include "RoomSensorActivity.h"

#if FREEINK_BOARD_EXT_READER

#include <Arduino.h>
#include <I18n.h>
#include <Logging.h>

#include <cmath>
#include <cstdio>
#include <cstring>

#include "components/UITheme.h"
#include "fontIds.h"

namespace {

constexpr unsigned long READ_INTERVAL_MS = 10000;
constexpr unsigned long FIRST_READ_MS = 250;  // one light integration plus margin
constexpr uint8_t RENDERS_PER_CLEAN = 15;

// Segments: 0 top, 1 top right, 2 bottom right, 3 bottom, 4 bottom left, 5 top left, 6 middle
constexpr uint8_t DIGITS[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};

int glyphWidth(const char c, const int height) { return c == '.' ? height / 8 : height / 2; }

void drawGlyph(const GfxRenderer& renderer, const char c, const int x, const int y, const int height) {
  const int width = glyphWidth(c, height);
  const int t = height / 8;
  if (c == '.') {
    renderer.fillRect(x, y + height - t, t, t);
    return;
  }
  const uint8_t segments = c >= '0' && c <= '9' ? DIGITS[c - '0'] : 0x40;  // anything else is a dash
  const int half = height / 2;
  if (segments & 0x01) renderer.fillRect(x, y, width, t);
  if (segments & 0x02) renderer.fillRect(x + width - t, y, t, half);
  if (segments & 0x04) renderer.fillRect(x + width - t, y + half, t, height - half);
  if (segments & 0x08) renderer.fillRect(x, y + height - t, width, t);
  if (segments & 0x10) renderer.fillRect(x, y + half, t, height - half);
  if (segments & 0x20) renderer.fillRect(x, y, t, half);
  if (segments & 0x40) renderer.fillRect(x, y + half - t / 2, width, t);
}

void drawValue(const GfxRenderer& renderer, const Rect& row, const char* label, const char* value, const char* unit) {
  const int labelHeight = renderer.getLineHeight(UI_12_FONT_ID);
  renderer.drawText(UI_12_FONT_ID, row.x, row.y, label, true, EpdFontFamily::BOLD);

  const int height = (row.height - labelHeight) * 3 / 5;
  const int top = row.y + labelHeight + (row.height - labelHeight - height) / 2;
  const int gap = height / 8;
  int x = row.x;
  for (const char* c = value; *c != '\0'; ++c) {
    drawGlyph(renderer, *c, x, top, height);
    x += glyphWidth(*c, height) + gap;
  }
  renderer.drawText(NOTOSANS_18_FONT_ID, x + gap, top + height - renderer.getFontAscenderSize(NOTOSANS_18_FONT_ID),
                    unit);
}

}  // namespace

void RoomSensorActivity::onEnter() {
  Activity::onEnter();
  if (!ExtReaderBoard::setLightSensor(true)) LOG_ERR("ROOM", "APDS-9960 not answering");
  lastReadMs_ = millis();
  requestUpdate();
}

void RoomSensorActivity::onExit() {
  ExtReaderBoard::setLightSensor(false);
  Activity::onExit();
}

void RoomSensorActivity::measure(const bool forceRedraw) {
  lastReadMs_ = millis();
  firstReadDone_ = true;
  Values next;
  float celsius = 0;
  float humidity = 0;
  float lux = 0;
  if (ExtReaderBoard::readClimate(celsius, humidity)) {
    snprintf(next.temperature, sizeof(next.temperature), "%.1f", celsius);
    snprintf(next.humidity, sizeof(next.humidity), "%d", static_cast<int>(lroundf(humidity)));
  } else {
    LOG_ERR("ROOM", "SHTC3 read failed");
  }
  if (ExtReaderBoard::readLux(lux)) {
    // Two significant digits, so flicker does not redraw the panel every time.
    int value = static_cast<int>(lroundf(lux));
    int step = 1;
    while (value / step >= 100) step *= 10;
    value = (value + step / 2) / step * step;
    snprintf(next.light, sizeof(next.light), "%d", value);
  } else {
    LOG_ERR("ROOM", "APDS-9960 read failed");
  }
  LOG_DBG("ROOM", "%s C, %s %%RH, %s lx", next.temperature, next.humidity, next.light);

  const bool changed = strcmp(next.temperature, shown_.temperature) != 0 ||
                       strcmp(next.humidity, shown_.humidity) != 0 || strcmp(next.light, shown_.light) != 0;
  if (!changed && !forceRedraw) return;
  {
    RenderLock lock;
    shown_ = next;
  }
  requestUpdate();
}

void RoomSensorActivity::loop() {
  if (mappedInput.wasReleased(MappedInputManager::Button::Back)) {
    activityManager.goToApps();
    return;
  }
  if (mappedInput.wasReleased(MappedInputManager::Button::Confirm)) {
    measure(true);
    return;
  }
  if (millis() - lastReadMs_ >= (firstReadDone_ ? READ_INTERVAL_MS : FIRST_READ_MS)) measure(false);
}

void RoomSensorActivity::render(RenderLock&&) {
  const auto& metrics = UITheme::getInstance().getMetrics();
  const int pageWidth = renderer.getScreenWidth();
  const int pageHeight = renderer.getScreenHeight();

  renderer.clearScreen();
  GUI.drawHeader(renderer, Rect{0, metrics.topPadding, pageWidth, metrics.headerHeight}, tr(STR_ROOM_SENSOR_TITLE));

  const int top = metrics.topPadding + metrics.headerHeight + metrics.verticalSpacing;
  const int bottom = pageHeight - metrics.buttonHintsHeight - metrics.verticalSpacing;
  const int rowHeight = (bottom - top) / 3;
  const int left = metrics.contentSidePadding;
  const int width = pageWidth - 2 * left;
  const auto row = [&](const int index) {
    return Rect{left, top + index * rowHeight, width, rowHeight - metrics.verticalSpacing};
  };
  drawValue(renderer, row(0), tr(STR_ROOM_TEMPERATURE), shown_.temperature, "\xC2\xB0"
                                                                            "C");
  drawValue(renderer, row(1), tr(STR_ROOM_HUMIDITY), shown_.humidity, "%");
  drawValue(renderer, row(2), tr(STR_ROOM_LIGHT), shown_.light, "lx");

  const auto labels = mappedInput.mapLabels(tr(STR_BACK), tr(STR_ROOM_REFRESH), "", "");
  GUI.drawButtonHints(renderer, labels.btn1, labels.btn2, labels.btn3, labels.btn4);
  if (++rendersSinceClean_ >= RENDERS_PER_CLEAN) {
    rendersSinceClean_ = 0;
    renderer.displayBuffer(HalDisplay::RefreshMode::HALF_REFRESH);
  } else {
    renderer.displayBuffer();
  }
}

#endif
