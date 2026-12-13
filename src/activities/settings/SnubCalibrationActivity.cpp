#include "SnubCalibrationActivity.h"

#if FREEINK_BOARD_EXT_READER

#include <GfxRenderer.h>
#include <I18n.h>

#include <cstdio>

#include "MappedInputManager.h"
#include "components/SubpageLayout.h"
#include "components/UITheme.h"
#include "fontIds.h"

using ExtReaderSnub::CalError;
using ExtReaderSnub::CalStep;

namespace {

const char* errorText(const CalError error) {
  switch (error) {
    case CalError::NoSensor:
      return tr(STR_SNUB_ERR_NO_SENSOR);
    case CalError::NoMagnet:
      return tr(STR_SNUB_ERR_NO_MAGNET);
    case CalError::Timeout:
      return tr(STR_SNUB_ERR_TIMEOUT);
    case CalError::LittleTilt:
      return tr(STR_SNUB_ERR_TILT);
    case CalError::LittlePress:
      return tr(STR_SNUB_ERR_PRESS);
    case CalError::NotSquare:
      return tr(STR_SNUB_ERR_SQUARE);
    case CalError::PressLeans:
      return tr(STR_SNUB_ERR_LEANS);
    case CalError::EdgeLikeCentre:
      return tr(STR_SNUB_ERR_EDGE);
    case CalError::Save:
      return tr(STR_SNUB_ERR_SAVE);
    case CalError::None:
    default:
      return "";
  }
}

// Step number for the "n / 4" line, 0 when not in a step.
int stepNumber(const CalStep step) {
  switch (step) {
    case CalStep::Rest:
      return 1;
    case CalStep::Right:
      return 2;
    case CalStep::Up:
      return 3;
    case CalStep::Press:
      return 4;
    default:
      return 0;
  }
}

}  // namespace

bool SnubCalibrationActivity::running() const { return stepNumber(ExtReaderSnub::calibrationStep()) != 0; }

void SnubCalibrationActivity::onEnter() {
  Activity::onEnter();
  start();
}

void SnubCalibrationActivity::onExit() {
  ExtReaderSnub::calibrationCancel();
  Activity::onExit();
}

void SnubCalibrationActivity::start() {
  ExtReaderSnub::calibrationStart();
  refresh();
  requestUpdate();
}

// Copies the calibration state for the render task; redraws only on a change.
void SnubCalibrationActivity::refresh() {
  Shown next;
  next.step = ExtReaderSnub::calibrationStep();
  next.phase = ExtReaderSnub::calibrationPhase();
  next.error = ExtReaderSnub::calibrationError();
  if (next.step == shown_.step && next.phase == shown_.phase && next.error == shown_.error) return;
  {
    RenderLock lock(*this);
    shown_ = next;
  }
  requestUpdate();
}

void SnubCalibrationActivity::loop() {
  ExtReaderSnub::calibrationPoll();
  refresh();

  const CalStep step = ExtReaderSnub::calibrationStep();
  if (mappedInput.wasReleased(MappedInputManager::Button::Back)) {
    ExtReaderSnub::calibrationCancel();
    if (onDone_ && step != CalStep::Done) {
      start();  // first run: nothing to go back to
    } else if (onDone_) {
      onDone_();
    } else {
      finish();
    }
    return;
  }
  if (mappedInput.wasReleased(MappedInputManager::Button::Confirm)) {
    if (step == CalStep::Done) {
      if (onDone_) {
        onDone_();
      } else {
        finish();
      }
    } else if (step == CalStep::Failed && shown_.error != CalError::NoSensor) {
      start();
    }
  }
}

void SnubCalibrationActivity::render(RenderLock&&) {
  const auto& metrics = UITheme::getInstance().getMetrics();
  const Rect safeArea = UITheme::getInstance().getScreenSafeArea(renderer, true, false);

  renderer.clearScreen();
  GUI.drawHeader(renderer, Rect{safeArea.x, safeArea.y + metrics.topPadding, safeArea.width, metrics.headerHeight},
                 tr(STR_SNUB_CALIBRATE));
  const Rect content = SubpageLayout::contentRect(safeArea, metrics);
  const Rect textBounds = SubpageLayout::insetHorizontal(content, metrics.contentSidePadding);
  const int titleHeight = renderer.getLineHeight(UI_12_FONT_ID);
  const int lineHeight = renderer.getLineHeight(UI_10_FONT_ID);
  const int gap = SubpageLayout::sectionGap(metrics);

  const char* title = "";
  const char* detail = "";
  switch (shown_.step) {
    case CalStep::Rest:
      title = tr(STR_SNUB_HANDS_OFF);
      detail = tr(STR_SNUB_MEASURING);
      break;
    case CalStep::Right:
    case CalStep::Up:
    case CalStep::Press:
      title = shown_.step == CalStep::Right ? tr(STR_SNUB_TILT_RIGHT)
              : shown_.step == CalStep::Up  ? tr(STR_SNUB_TILT_UP)
                                            : tr(STR_SNUB_PRESS);
      detail = shown_.phase == 0 ? tr(STR_SNUB_HOLD) : shown_.phase == 1 ? tr(STR_SNUB_HOLDING) : tr(STR_SNUB_LET_GO);
      break;
    case CalStep::Done:
      title = tr(STR_SNUB_DONE);
      detail = tr(STR_SNUB_DONE_HINT);
      break;
    case CalStep::Failed:
      title = tr(STR_SNUB_FAILED);
      detail = errorText(shown_.error);
      break;
    case CalStep::Idle:
    default:
      break;
  }

  // "n / 4", the title, then the detail (wrapped, up to 3 lines).
  const int step = stepNumber(shown_.step);
  const int blockHeight = lineHeight + gap + titleHeight + gap + 3 * lineHeight;
  int y = SubpageLayout::centeredTop(content, blockHeight);
  if (step != 0) {
    char counter[8];
    snprintf(counter, sizeof(counter), "%d / 4", step);
    UITheme::drawCenteredText(renderer, textBounds, UI_10_FONT_ID, y, counter);
  }
  y += lineHeight + gap;
  UITheme::drawCenteredText(renderer, textBounds, UI_12_FONT_ID, y, title, true, EpdFontFamily::BOLD);
  y += titleHeight + gap;
  UITheme::drawCenteredWrappedText(renderer, Rect{textBounds.x, y, textBounds.width, 3 * lineHeight}, UI_10_FONT_ID,
                                   detail, 3, true, EpdFontFamily::REGULAR, UITheme::TextVerticalAlignment::TOP);

  const char* back = onDone_ ? (shown_.step == CalStep::Done ? "" : tr(STR_RETRY))
                     : step != 0 ? tr(STR_CANCEL)
                                 : tr(STR_BACK);
  const char* confirm = shown_.step == CalStep::Done                                               ? tr(STR_DONE)
                        : shown_.step == CalStep::Failed && shown_.error != CalError::NoSensor ? tr(STR_RETRY)
                                                                                                : "";
  const auto labels = mappedInput.mapLabels(back, confirm, "", "");
  GUI.drawButtonHints(renderer, labels.btn1, labels.btn2, labels.btn3, labels.btn4);
  renderer.displayBuffer();
}

#endif
