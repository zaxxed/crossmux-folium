#include "ExtReaderSnub.h"

#include "ExtReaderBoard.h"

#if FREEINK_BOARD_EXT_READER

#include <Arduino.h>
#include <BoardConfig.h>
#include <Logging.h>
#include <Preferences.h>
#include <Wire.h>
#include <esp_sleep.h>

#include <cstring>

#include "SnubNav.h"
#include "Tmag5273.h"

namespace ExtReaderSnub {
namespace {

constexpr unsigned long IDLE_MS = 1000;      // still this long: back to wake-up-and-sleep
constexpr uint16_t AWAKE_INTERVAL_MS = 10;   // W&S conversion interval while the reader is on
constexpr uint16_t SLEEP_INTERVAL_MS = 50;   // and in deep sleep (about 5 uA)
constexpr uint64_t RETRY_US = 20ULL * 1000000ULL;
constexpr float REST_SAVE_MT = 1.0f;         // store a new boot rest field only if it moved this much

// Kept across deep sleep: after a wake by the knob it is still deflected, so the
// rest field cannot be captured then.
RTC_DATA_ATTR snub::Vec3 rtcRest;
RTC_DATA_ATTR bool rtcRestValid = false;
RTC_DATA_ATTR bool rtcRetry = false;  // the 20 s timer was armed for a deflected knob

Tmag5273 tmag;
snub::Navigator nav;
bool found = false;    // the sensor answered at boot
bool enabled = true;   // Settings toggle
bool ready = false;    // found and calibrated
bool calibrating = false;
bool armed = false;  // wake-up-and-sleep, waiting for INT
unsigned long lastMotionMs = 0;

// Dial steps go out as short Up/Down presses, one at a time, each long enough
// for InputManager's debounce and with a gap so it sees every release.
constexpr unsigned long DIAL_PRESS_MS = 50;
constexpr unsigned long DIAL_GAP_MS = 40;
constexpr int DIAL_QUEUE = 4;  // steps owed at most: a fast spin doesn't run on
uint8_t dialMode = 0;
uint8_t dialSpeed = 0;
int dialOwed = 0;  // + = Down
uint8_t dialKey = 0;
unsigned long dialUntil = 0;

uint8_t dialPress(const unsigned long now) {
  if (dialKey != 0) {
    if (static_cast<long>(now - dialUntil) < 0) return dialKey;
    dialKey = 0;
    dialUntil = now + DIAL_GAP_MS;
  }
  if (dialOwed == 0 || static_cast<long>(now - dialUntil) < 0) return 0;
  dialKey = dialOwed > 0 ? snub::DOWN : snub::UP;
  dialOwed += dialOwed > 0 ? -1 : 1;
  dialUntil = now + DIAL_PRESS_MS;
  return dialKey;
}

void dialClear() {
  dialOwed = 0;
  dialKey = 0;
}

// I2C dropouts: a loose contact moved by the knob left the ESP32 driver failing
// every call until the bus was reset (bench, 2026-12-12).
uint8_t failStreak = 0;
unsigned long lastRecoverMs = 0;
uint32_t dropouts = 0;

bool recoverBus() {
  const int sda = BoardConfig::ACTIVE.sensors.i2cSda;
  const int scl = BoardConfig::ACTIVE.sensors.i2cScl;
  const auto low = [](const int pin) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  };
  const auto release = [](const int pin) { pinMode(pin, INPUT_PULLUP); };
  Wire.end();
  release(sda);
  release(scl);
  delayMicroseconds(10);
  for (int i = 0; i < 9 && digitalRead(sda) == LOW; ++i) {
    low(scl);
    delayMicroseconds(5);
    release(scl);
    delayMicroseconds(5);
  }
  // STOP: SDA rises while SCL is high
  low(scl);
  low(sda);
  delayMicroseconds(5);
  release(scl);
  delayMicroseconds(5);
  release(sda);
  delayMicroseconds(10);
  const bool free = digitalRead(sda) == HIGH && digitalRead(scl) == HIGH;
  Wire.begin(sda, scl, ExtReaderBoard::I2C_HZ);
  Wire.setTimeOut(50);
  return free;
}

void readFailed() {
  if (failStreak < 255) ++failStreak;
  if (failStreak < 3 || millis() - lastRecoverMs < 500) return;
  lastRecoverMs = millis();
  ++dropouts;
  const bool free = recoverBus();
  const bool ok = tmag.begin();
  armed = false;
  LOG_ERR("SNUB", "I2C dropout #%lu: bus %s, sensor %s", static_cast<unsigned long>(dropouts),
          free ? "freed" : "still held low", ok ? "set up again" : "not answering");
}

bool sample(snub::Vec3& out) {
  Tmag5273::Field f;
  // A new set is ready about every millisecond, so one wait covers a read
  // that landed mid-conversion.
  if (!tmag.read(f)) {
    delay(2);
    if (!tmag.read(f)) {
      readFailed();
      return false;
    }
  }
  if (failStreak) {
    LOG_INF("SNUB", "I2C back after %u failed samples", failStreak);
    failStreak = 0;
  }
  out = {f.x, f.y, f.z};
  return true;
}

bool average(snub::Vec3& out, const int n) {
  snub::Vec3 sum;
  int got = 0;
  for (int i = 0; i < n; ++i) {
    snub::Vec3 s;
    if (sample(s)) {
      sum.x += s.x;
      sum.y += s.y;
      sum.z += s.z;
      ++got;
    }
    delay(5);
  }
  if (got < n / 2) return false;
  out = {sum.x / got, sum.y / got, sum.z / got};
  return true;
}

// Wake thresholds. The chip compares |X|, |Y| and |Z| with thresholds symmetric
// about zero, not about the rest field, so with an off-centre magnet a tilt
// toward zero (Left or Down on the bench) never crosses the X/Y one. Every tilt
// and every press brings the magnet closer on average and raises |Z| (bench:
// +3 to +9 mT when a key fires, +11 to +13 at full tilt), so Z catches all
// five. zShare is the Z margin as a share of pressOn, so it scales with the
// magnet. The Z threshold has 2 mT steps (266 mT range, 7 bits).
// The flush diaphragm (hardware/snub/flush_rig.sculta) may lower |Z| on an edge
// press instead, but its tilts are large (~27 mT at the stop, model), so a tilt
// toward zero still crosses the X/Y threshold while the offset stays under
// about (27 - dirOn) / 2 = 7 mT.
bool arm(const float zShare, const uint16_t intervalMs) {
  const auto& r = nav.rest();
  const auto& c = nav.config();
  const float xy = fmaxf(fabsf(r.x), fabsf(r.y)) + c.dirOn;
  const float z = fabsf(r.z) + fmaxf(2.5f, zShare * c.pressOn);
  armed = tmag.arm(xy, z, intervalMs);
  return armed;
}

bool loadConfig() {
  snub::Config c;
  Preferences prefs;
  if (!prefs.begin("snub", true)) return false;
  const bool ok = prefs.getBytesLength("cfg") == sizeof(c) && prefs.getBytes("cfg", &c, sizeof(c)) == sizeof(c);
  prefs.end();
  if (ok) nav.setConfig(c);
  return ok;
}

// Rest field at a cold boot. A thumb on the knob would make it wrong, so a
// reading far from the stored one leaves the snub off until it is calibrated.
void captureRest() {
  snub::Vec3 stored;
  bool haveStored = false;
  Preferences prefs;
  if (prefs.begin("snub", true)) {
    haveStored = prefs.getBytesLength("rest") == sizeof(stored) &&
                 prefs.getBytes("rest", &stored, sizeof(stored)) == sizeof(stored);
    prefs.end();
  }
  snub::Vec3 now;
  if (!average(now, 8)) {
    if (haveStored) nav.setRest(stored);
    return;
  }
  if (haveStored) {
    const auto& c = nav.config();
    const float dx = now.x - stored.x, dy = now.y - stored.y, dz = now.z - stored.z;
    if (sqrtf(dx * dx + dy * dy) > c.dirOn || fabsf(dz) > c.pressOn) {
      // A thumb on the knob, or a new knob or housing. Either way the stored
      // rest would read as a held key and scroll for ever, so the snub stays
      // off this boot: the other keys still reach Calibrate Snub.
      LOG_ERR("SNUB", "Rest field moved: %.1f %.1f %.1f mT, stored %.1f %.1f %.1f. Knob touched at boot or new housing:"
                      " Settings > Controls > Calibrate Snub",
              now.x, now.y, now.z, stored.x, stored.y, stored.z);
      return;
    }
    if (fabsf(dx) < REST_SAVE_MT && fabsf(dy) < REST_SAVE_MT && fabsf(dz) < REST_SAVE_MT) {
      nav.setRest(now);
      return;
    }
  }
  nav.setRest(now);
  if (prefs.begin("snub", false)) {
    prefs.putBytes("rest", &now, sizeof(now));
    prefs.end();
  }
}

}  // namespace

bool begin() {
  pinMode(INT_PIN, INPUT_PULLUP);
  if (!tmag.begin()) {
    LOG_INF("SNUB", "No TMAG5273 at 0x35: magnetic snub off");
    return false;
  }
  found = true;
  if (!loadConfig()) {
    LOG_ERR("SNUB", "TMAG5273 found but not calibrated: Settings > Controls > Calibrate Snub. Snub off");
    tmag.sleep();
    return false;
  }
  const auto cause = esp_sleep_get_wakeup_cause();
  if ((cause == ESP_SLEEP_WAKEUP_EXT1 || cause == ESP_SLEEP_WAKEUP_EXT0 || cause == ESP_SLEEP_WAKEUP_TIMER) &&
      rtcRestValid) {
    nav.setRest(rtcRest);  // the knob may still be deflected now
  } else {
    captureRest();
  }
  if (!nav.haveRest()) {
    LOG_ERR("SNUB", "No rest field: snub off");
    tmag.sleep();
    return false;
  }
  rtcRest = nav.rest();
  rtcRestValid = true;
  ready = true;
  armed = false;
  lastMotionMs = millis();
  const auto& r = nav.rest();
  const auto& c = nav.config();
  LOG_INF("SNUB", "Snub ready: rest %.1f %.1f %.1f mT, dirOn %.1f, pressOn %.1f", r.x, r.y, r.z, c.dirOn, c.pressOn);
  return true;
}

uint8_t readKeys() {
  if (!ready || !enabled || calibrating) return 0;
  const unsigned long now = millis();
  if (armed) {
    if (digitalRead(INT_PIN) == HIGH) return 0;
    // INT fired. Any access ends W&S and clears the latched INT; the first
    // continuous set is ready within a millisecond, read on the next pass.
    if (!tmag.active()) {
      readFailed();
      return 0;
    }
    armed = false;
    lastMotionMs = now;
    return 0;
  }
  snub::Vec3 s;
  if (!sample(s)) return nav.key() | dialPress(now);
  const uint8_t key = nav.update(s);
  const auto& c = nav.config();
  if (key != snub::NONE || nav.lateral() >= 0.5f * c.dirOff || fabsf(nav.press()) >= 0.5f * c.pressOff) {
    lastMotionMs = now;
  }
  if (const int steps = nav.takeSteps()) {
    // Owed steps in the other direction are dropped: turning back means stop.
    const int want = dialMode == 2 ? -steps : steps;
    if ((want > 0) != (dialOwed > 0)) dialOwed = 0;
    dialOwed += want;
    if (dialOwed > DIAL_QUEUE) dialOwed = DIAL_QUEUE;
    if (dialOwed < -DIAL_QUEUE) dialOwed = -DIAL_QUEUE;
    LOG_INF("SNUB", "Dial %+d at %.0f deg, lateral %.2f mT", steps, nav.angle(), nav.lateral());
  }
  snub::Navigator::Turn turn;
  if (nav.takeTurn(turn)) {
    LOG_INF("SNUB", "Dial turn: %.0f deg, %+d steps, lateral %.2f to %.2f mT while circling", turn.degrees, turn.steps,
            turn.rMin, turn.rMax);
  }
  const uint8_t dial = dialPress(now);
  if (dial != 0 || dialOwed != 0) lastMotionMs = now;
  if (key == snub::NONE && dial == 0 && dialOwed == 0 && now - lastMotionMs > IDLE_MS && !nav.fault()) {
    rtcRest = nav.rest();  // after drift tracking
    arm(0.22f, AWAKE_INTERVAL_MS);
  }
  return key | dial;
}

// Calibration samples every 10 ms too, so it keeps the main loop from idling.
bool active() { return calibrating || (ready && enabled && (!armed || digitalRead(INT_PIN) == LOW)); }

bool present() { return found; }

void setEnabled(const bool on) {
  if (on == enabled) return;
  enabled = on;
  if (!ready || calibrating) return;
  armed = false;
  if (on) {
    tmag.active();
    lastMotionMs = millis();
  } else {
    tmag.sleep();
  }
  LOG_INF("SNUB", "Snub %s", on ? "on" : "off");
}

bool held() {
  if (!ready || !enabled) return false;
  readKeys();
  return nav.key() != snub::NONE || dialKey != 0;
}

void setDial(const uint8_t mode, const uint8_t speed) {
  if (mode == dialMode && speed == dialSpeed) return;
  dialMode = mode;
  dialSpeed = speed;
  const int step = speed == 2 ? 360 : speed == 1 ? 270 : 180;
  nav.setDialStep(static_cast<float>(step));
  nav.setDial(mode != 0);
  dialClear();
  LOG_INF("SNUB", "Dial %s, %d deg a step", mode == 0 ? "off" : mode == 1 ? "on" : "on, inverted", step);
}

uint64_t armForSleep() {
  rtcRetry = false;
  if (found && (!ready || !enabled)) tmag.sleep();
  if (!ready || !enabled) return 0;
  rtcRest = nav.rest();
  rtcRestValid = true;
  // Firmer than while awake (40 % of pressOn on Z): a full tilt or a press
  // wakes the reader, a brush of the knob does not.
  if (!arm(0.4f, SLEEP_INTERVAL_MS)) {
    LOG_ERR("SNUB", "Could not arm the snub for sleep");
    return 0;
  }
  delay(2 * SLEEP_INTERVAL_MS);
  if (digitalRead(INT_PIN) == HIGH) return 1ULL << INT_PIN;
  // Still deflected (a pocket, a thumb): INT would wake the reader at once.
  // Leave it out and look again in 20 s.
  tmag.sleep();
  armed = false;
  rtcRetry = true;
  esp_sleep_enable_timer_wakeup(RETRY_US);
  LOG_INF("SNUB", "Knob deflected at sleep: retry in 20 s");
  return 0;
}

void parkForSleep() {
  rtcRetry = false;
  if (ready) {
    rtcRest = nav.rest();
    rtcRestValid = true;
  }
  if (found) tmag.sleep();
  armed = false;
}

bool needsCalibration() { return found && !ready; }

bool retryWake() { return rtcRetry && esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER; }

// --- Calibration ---------------------------------------------------------------

namespace {

constexpr unsigned long CAL_SETTLE_MS = 1000;   // after the screen asks for hands off
constexpr int CAL_REST_SAMPLES = 50;            // 10 ms apart
constexpr float CAL_REST_SPREAD_MT = 2.0f;      // more than this and a hand is still on it
constexpr unsigned long CAL_STEP_TIMEOUT_MS = 20000;
constexpr unsigned long CAL_PEAK_MS = 1500;
constexpr unsigned long CAL_RELEASE_MS = 5000;

CalStep calStep = CalStep::Idle;
CalError calError = CalError::None;
unsigned long calStepMs = 0;
unsigned long calSampleMs = 0;
uint8_t calPhase = 0;  // moves: 0 waiting, 1 peak, 2 release
unsigned long calPhaseMs = 0;
int calCount = 0;
snub::Vec3 calSum, calMin, calMax, calRest, calRight, calUp, calPress, calPeak;

// Back to normal use with whatever calibration is in place.
void calStop() {
  calibrating = false;
  armed = false;
  if (ready && enabled) {
    tmag.active();
    lastMotionMs = millis();
  } else {
    tmag.sleep();
  }
}

void calFail(const CalError error) {
  calStop();
  calStep = CalStep::Failed;
  calError = error;
  LOG_ERR("SNUB", "Calibration failed (%d)", static_cast<int>(error));
}

void calNext(const CalStep step) {
  calStep = step;
  calStepMs = millis();
  calPhase = 0;
  calCount = 0;
  calSum = {};
}

float calScore(const bool press, const snub::Vec3& s) {
  if (press) return fabsf(s.z - calRest.z);
  const float dx = s.x - calRest.x, dy = s.y - calRest.y;
  return sqrtf(dx * dx + dy * dy);
}

CalError reasonFor(const char* why) {
  if (!why) return CalError::LittleTilt;
  if (strncmp(why, "too little sideways", 19) == 0) return CalError::LittleTilt;
  if (strncmp(why, "too little press", 16) == 0) return CalError::LittlePress;
  if (strncmp(why, "Right and Up", 12) == 0) return CalError::NotSquare;
  if (strncmp(why, "the press leans", 15) == 0) return CalError::PressLeans;
  if (strncmp(why, "edge and centre", 15) == 0) return CalError::EdgeLikeCentre;
  return CalError::LittleTilt;
}

void calFinish() {
  snub::Config c = nav.config();
  const char* why = nullptr;
  if (!snub::calibrate(calRest, calRight, calUp, calPress, c, &why)) {
    LOG_ERR("SNUB", "Calibration rejected: %s", why ? why : "?");
    calFail(reasonFor(why));
    return;
  }
  Preferences prefs;
  bool saved = prefs.begin("snub", false);
  if (saved) {
    saved = prefs.putBytes("cfg", &c, sizeof(c)) == sizeof(c) && prefs.putBytes("rest", &calRest, sizeof(calRest)) == sizeof(calRest);
    prefs.end();
  }
  if (!saved) {
    calFail(CalError::Save);
    return;
  }
  nav.setConfig(c);
  nav.setRest(calRest);
  rtcRest = calRest;
  rtcRestValid = true;
  ready = true;
  calibrating = false;
  calStep = CalStep::Done;
  calError = CalError::None;
  armed = false;
  lastMotionMs = millis();
  if (!enabled) tmag.sleep();
  LOG_INF("SNUB", "Calibrated: rest %.1f %.1f %.1f, right %.1f %.1f, up %.1f %.1f, press %.1f mT; dirOn %.2f pressOn %.2f",
          calRest.x, calRest.y, calRest.z, calRight.x - calRest.x, calRight.y - calRest.y, calUp.x - calRest.x,
          calUp.y - calRest.y, calPress.z - calRest.z, c.dirOn, c.pressOn);
}

// One move: wait for it to start, take the peak over 1.5 s, wait for the release.
void calMove(const bool press, const snub::Vec3& s, snub::Vec3& out, const CalStep next) {
  const unsigned long now = millis();
  const float score = calScore(press, s);
  switch (calPhase) {
    case 0:
      if (now - calStepMs > CAL_STEP_TIMEOUT_MS) return calFail(CalError::Timeout);
      if (score > (press ? 5.0f : 2.0f)) {
        calPeak = s;
        calPhase = 1;
        calPhaseMs = now;
      }
      return;
    case 1:
      if (score > calScore(press, calPeak)) calPeak = s;
      if (now - calPhaseMs >= CAL_PEAK_MS) {
        out = calPeak;
        LOG_INF("SNUB", "Calibration step %d: %.1f %.1f %.1f mT change", static_cast<int>(calStep), out.x - calRest.x,
                out.y - calRest.y, out.z - calRest.z);
        calPhase = 2;
        calPhaseMs = now;
      }
      return;
    default:
      if ((calScore(false, s) < 1.2f && fabsf(s.z - calRest.z) < 3.0f) || now - calPhaseMs > CAL_RELEASE_MS) {
        if (next == CalStep::Done) {
          calFinish();
        } else {
          calNext(next);
        }
      }
      return;
  }
}

}  // namespace

void calibrationStart() {
  calError = CalError::None;
  if (!found) {
    calStep = CalStep::Failed;
    calError = CalError::NoSensor;
    return;
  }
  calibrating = true;
  armed = false;
  if (!tmag.active()) readFailed();
  calNext(CalStep::Rest);
  calMin = {1e9f, 1e9f, 1e9f};
  calMax = {-1e9f, -1e9f, -1e9f};
  LOG_INF("SNUB", "Calibration started");
}

void calibrationCancel() {
  if (calibrating) {
    calStop();
    LOG_INF("SNUB", "Calibration cancelled");
  }
  calStep = CalStep::Idle;
  calError = CalError::None;
}

void calibrationPoll() {
  if (!calibrating) return;
  const unsigned long now = millis();
  if (now - calSampleMs < 10) return;
  calSampleMs = now;
  snub::Vec3 s;
  if (!sample(s)) {
    if (now - calStepMs > CAL_STEP_TIMEOUT_MS) calFail(CalError::NoSensor);
    return;
  }
  switch (calStep) {
    case CalStep::Rest: {
      if (now - calStepMs < CAL_SETTLE_MS) return;
      calSum.x += s.x;
      calSum.y += s.y;
      calSum.z += s.z;
      calMin = {fminf(calMin.x, s.x), fminf(calMin.y, s.y), fminf(calMin.z, s.z)};
      calMax = {fmaxf(calMax.x, s.x), fmaxf(calMax.y, s.y), fmaxf(calMax.z, s.z)};
      if (++calCount < CAL_REST_SAMPLES) return;
      const bool still = calMax.x - calMin.x < CAL_REST_SPREAD_MT && calMax.y - calMin.y < CAL_REST_SPREAD_MT &&
                         calMax.z - calMin.z < CAL_REST_SPREAD_MT;
      const snub::Vec3 mean = {calSum.x / calCount, calSum.y / calCount, calSum.z / calCount};
      calCount = 0;
      calSum = {};
      calMin = {1e9f, 1e9f, 1e9f};
      calMax = {-1e9f, -1e9f, -1e9f};
      if (!still) {
        if (now - calStepMs > CAL_STEP_TIMEOUT_MS) calFail(CalError::Timeout);
        return;  // a hand on the knob: measure again
      }
      if (sqrtf(mean.x * mean.x + mean.y * mean.y + mean.z * mean.z) < nav.config().minField) {
        return calFail(CalError::NoMagnet);
      }
      calRest = mean;
      calNext(CalStep::Right);
      return;
    }
    case CalStep::Right:
      return calMove(false, s, calRight, CalStep::Up);
    case CalStep::Up:
      return calMove(false, s, calUp, CalStep::Press);
    case CalStep::Press:
      return calMove(true, s, calPress, CalStep::Done);
    default:
      return;
  }
}

CalStep calibrationStep() { return calStep; }

uint8_t calibrationPhase() { return calPhase; }

CalError calibrationError() { return calError; }

}  // namespace ExtReaderSnub

#endif
