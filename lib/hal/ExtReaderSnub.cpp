#include "ExtReaderSnub.h"

#include "ExtReaderBoard.h"

#if FREEINK_BOARD_EXT_READER

#include <Arduino.h>
#include <BoardConfig.h>
#include <Logging.h>
#include <Preferences.h>
#include <Wire.h>
#include <esp_sleep.h>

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
bool ready = false;
bool armed = false;  // wake-up-and-sleep, waiting for INT
unsigned long lastMotionMs = 0;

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
// reading far from the stored one keeps the stored one.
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
      LOG_INF("SNUB", "Knob touched at boot? Field %.1f %.1f %.1f mT, using the stored rest", now.x, now.y, now.z);
      nav.setRest(stored);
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
  if (!loadConfig()) {
    LOG_ERR("SNUB", "TMAG5273 found but not calibrated: run the hwtest snub app ('c'). Snub off");
    tmag.sleep();
    return false;
  }
  const auto cause = esp_sleep_get_wakeup_cause();
  if ((cause == ESP_SLEEP_WAKEUP_EXT1 || cause == ESP_SLEEP_WAKEUP_TIMER) && rtcRestValid) {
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
  if (!ready) return 0;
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
  if (!sample(s)) return nav.key();
  const uint8_t key = nav.update(s);
  const auto& c = nav.config();
  if (key != snub::NONE || nav.lateral() >= 0.5f * c.dirOff || fabsf(nav.press()) >= 0.5f * c.pressOff) {
    lastMotionMs = now;
  }
  if (key == snub::NONE && now - lastMotionMs > IDLE_MS && !nav.fault()) {
    rtcRest = nav.rest();  // after drift tracking
    arm(0.22f, AWAKE_INTERVAL_MS);
  }
  return key;
}

bool active() { return ready && (!armed || digitalRead(INT_PIN) == LOW); }

bool held() {
  if (!ready) return false;
  readKeys();
  return nav.key() != snub::NONE;
}

uint64_t armForSleep() {
  rtcRetry = false;
  if (!ready) return 0;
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

bool retryWake() { return rtcRetry && esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER; }

}  // namespace ExtReaderSnub

#endif
