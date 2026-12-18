#include "ExtReaderBoard.h"

#if FREEINK_BOARD_EXT_READER

#include <BoardConfig.h>
#include <Logging.h>
#include <PowerManager.h>
#include <Wire.h>
#include <driver/rtc_io.h>
#include <esp_sleep.h>

#include "ExtReaderSnub.h"
#include "HalGPIO.h"

#if !FREEINK_DEVICE_WAVESHARE_EPAPER_397
#error "FREEINK_BOARD_EXT_READER requires the waveshare_epaper_397 target"
#endif

namespace ExtReaderBoard {
namespace {

using ExtReaderGesture::Swipe;

constexpr uint8_t MCP = 0x20;
constexpr uint8_t PN532 = 0x24;
constexpr uint8_t APDS = 0x39;
constexpr uint8_t SHTC3 = 0x70;

// MCP23017 registers, IOCON.BANK = 0
enum Mcp : uint8_t {
  IODIRA = 0x00,
  IODIRB = 0x01,
  IPOLA = 0x02,
  GPINTENA = 0x04,
  GPINTENB = 0x05,
  INTCONA = 0x08,
  IOCON = 0x0A,
  GPPUA = 0x0C,
  GPPUB = 0x0D,
  INTFA = 0x0E,
  INTCAPA = 0x10,
  GPIOA = 0x12,
};

// GPA0..4 = Right, Select, Left, Up, Down, active-low
constexpr uint8_t KEY_MASK = 0x1F;
constexpr uint8_t KEY_BITS[5] = {1u << HalGPIO::BTN_RIGHT, 1u << HalGPIO::BTN_CONFIRM, 1u << HalGPIO::BTN_LEFT,
                                 1u << HalGPIO::BTN_UP, 1u << HalGPIO::BTN_DOWN};

bool mcpReady = false;
uint8_t level = 0;    // keys down at the last expander read
uint8_t latched = 0;  // taps already released again when INT was serviced
uint8_t latchedPolls = 0;
unsigned long latchedMs = 0;

// Wake diagnostics, captured before the expander is reconfigured.
uint8_t wakeFlags = 0;
uint8_t wakeCapture = 0xFF;
bool wakeLogged = false;

bool writeReg(const uint8_t addr, const uint8_t reg, const uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readReg(const uint8_t addr, const uint8_t reg, uint8_t& value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, static_cast<uint8_t>(1)) != 1) return false;
  value = Wire.read();
  return true;
}

void drain(const uint8_t count) {
  Wire.requestFrom(PN532, count);
  while (Wire.available()) Wire.read();
}

// The PN532 keeps running across an ESP reset. A probe + ACK frame while it held
// an unread tag response locked SCL low until a full power-off, so read first,
// then abort, then power it down until an NFC app needs it.
void quietNfc() {
  // In power-down the first read only wakes it, so try twice.
  if (Wire.requestFrom(PN532, static_cast<uint8_t>(32)) == 0) {
    delay(5);
    if (Wire.requestFrom(PN532, static_cast<uint8_t>(32)) == 0) return;
  }
  while (Wire.available()) Wire.read();
  static constexpr uint8_t ABORT[] = {0x00, 0x00, 0xFF, 0x00, 0xFF, 0x00};
  Wire.beginTransmission(PN532);
  Wire.write(ABORT, sizeof(ABORT));
  Wire.endTransmission();
  delay(5);
  // PowerDown (0x16), wake on I2C (0x80): LEN 3, LCS FD, DCS = -(D4+16+80)
  static constexpr uint8_t POWER_DOWN[] = {0x00, 0x00, 0xFF, 0x03, 0xFD, 0xD4, 0x16, 0x80, 0x96, 0x00};
  Wire.beginTransmission(PN532);
  Wire.write(POWER_DOWN, sizeof(POWER_DOWN));
  Wire.endTransmission();
  delay(3);
  drain(7);  // ACK
  delay(3);
  drain(10);  // response; the chip sleeps once this is read
}

bool shtc3Command(const uint16_t command) {
  Wire.beginTransmission(SHTC3);
  Wire.write(static_cast<uint8_t>(command >> 8));
  Wire.write(static_cast<uint8_t>(command & 0xFF));
  return Wire.endTransmission() == 0;
}

uint8_t sensirionCrc(const uint8_t* data) {
  uint8_t crc = 0xFF;
  for (int i = 0; i < 2; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x31) : crc << 1;
  }
  return crc;
}

uint8_t toButtons(const uint8_t pins) {
  uint8_t state = 0;
  for (uint8_t i = 0; i < 5; ++i) {
    if (pins & (1u << i)) state |= KEY_BITS[i];
  }
  return state;
}

// --- APDS-9960 ---------------------------------------------------------------
// Swipes turns the light channel off: its 100 ms conversion would leave gaps in
// the proximity checks that start a gesture. The gesture engine in turn never
// exits while something covers the sensor, so a long "gesture" switches to
// Pocket until the sensor is clear again.
enum class ApdsMode : uint8_t { Off, Light, Pocket, Swipes };

RTC_DATA_ATTR bool pocketGuard = false;  // check for a pocket before a key wake boots
// Folium 1.2: a wake key was held at sleep (squeezed in a pocket), so it was left
// out of the wake sources and a timer looks again in 20 s.
RTC_DATA_ATTR bool keyRetry = false;
constexpr uint64_t KEY_RETRY_US = 20ULL * 1000 * 1000;

bool apdsPresent = false;
ApdsMode apdsMode = ApdsMode::Off;
bool lightWanted = false;
bool pocketWanted = false;
bool swipesWanted = false;
bool covered = false;
unsigned long modeRetryMs = 0;
unsigned long proximityPollMs = 0;

bool lightValid = false;
unsigned long lightMs = 0;
uint16_t clear = 0;
uint16_t red = 0;
uint16_t green = 0;
uint16_t blue = 0;

ExtReaderGesture::PocketTimer pocketTimer;
bool pocketReady = false;
bool lastPocketed = false;

ExtReaderGesture::Decoder decoder;
Swipe pendingSwipe = Swipe::None;
bool swipeActivity = false;
unsigned long swipeMs = 0;
unsigned long gestureStartMs = 0;

ApdsMode wantedApdsMode() {
  if (lightWanted) return pocketWanted ? ApdsMode::Pocket : ApdsMode::Light;
  if (swipesWanted && !covered) return ApdsMode::Swipes;
  return pocketWanted || covered ? ApdsMode::Pocket : ApdsMode::Off;
}

bool stopApds() {
  apdsMode = ApdsMode::Off;
  return writeReg(APDS, 0x80, 0x00);
}

bool startApds(const ApdsMode mode) {
  // ATIME 100 ms; PPULSE 8 x 8 us; CONTROL 25 mA proximity LED, 4x light gain
  if (!writeReg(APDS, 0x80, 0x00) || !writeReg(APDS, 0x81, 0xDC) || !writeReg(APDS, 0x8E, 0x47) ||
      !writeReg(APDS, 0x8F, 0x81)) {
    return false;
  }
  uint8_t enable = 0x03;                           // power, light
  if (mode == ApdsMode::Pocket) enable = 0x07;     // + proximity
  if (mode == ApdsMode::Swipes) {
    // Enter at 50 counts, exit below 30; 4x gain, 100 mA, 2.8 ms between
    // datasets; 10 pulses of 32 us; all diodes; FIFO cleared, no interrupt.
    if (!writeReg(APDS, 0xA0, 50) || !writeReg(APDS, 0xA1, 30) || !writeReg(APDS, 0xA2, 0x01) ||
        !writeReg(APDS, 0xA3, 0x41) || !writeReg(APDS, 0xA6, 0xC9) || !writeReg(APDS, 0xAA, 0x00) ||
        !writeReg(APDS, 0xAB, 0x04)) {
      return false;
    }
    enable = 0x45;  // power, proximity, gesture
  } else if (!writeReg(APDS, 0xAB, 0x00)) {  // leave gesture mode
    return false;
  }
  return writeReg(APDS, 0x80, enable);
}

bool applyApdsMode() {
  const ApdsMode mode = wantedApdsMode();
  if (mode == apdsMode) return true;
  lightValid = false;
  pocketTimer.reset();
  pocketReady = false;
  lastPocketed = false;
  decoder.reset();
  gestureStartMs = 0;
  if (mode == ApdsMode::Off) return stopApds();
  if (!startApds(mode)) {
    stopApds();
    LOG_ERR("EXT", "APDS-9960 mode %d failed", static_cast<int>(mode));
    return false;
  }
  apdsMode = mode;
  return true;
}

bool readBurst(const uint8_t reg, uint8_t* data, const uint8_t count) {
  Wire.beginTransmission(APDS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(APDS, count) != count) return false;
  for (uint8_t i = 0; i < count; ++i) data[i] = Wire.read();
  return true;
}

// Reading the data clears AVALID, so every user shares this one copy.
void sampleLight() {
  uint8_t status = 0;
  uint8_t d[8] = {};
  if (!readReg(APDS, 0x93, status) || !(status & 0x01) || !readBurst(0x94, d, sizeof(d))) return;
  const auto channel = [&](const int i) { return static_cast<uint16_t>(d[i] | (d[i + 1] << 8)); };
  clear = channel(0);
  red = channel(2);
  green = channel(4);
  blue = channel(6);
  lightValid = true;
  lightMs = millis();
}

void pollSwipe(const unsigned long now) {
  uint8_t gconf4 = 0;
  uint8_t pending = 0;
  // Mode first: data that arrives after this read is picked up next time.
  if (!readReg(APDS, 0xAB, gconf4) || !readReg(APDS, 0xAE, pending)) return;
  const bool engaged = (gconf4 & 0x01) != 0;
  if (pending > 32) pending = 32;
  uint8_t data[32];
  while (pending > 0) {
    const uint8_t sets = pending > 8 ? 8 : pending;
    if (!readBurst(0xFC, data, static_cast<uint8_t>(sets * 4))) return;
    for (uint8_t i = 0; i < sets; ++i) {
      decoder.add(data[i * 4], data[i * 4 + 1], data[i * 4 + 2], data[i * 4 + 3]);
    }
    pending -= sets;
  }
  if (engaged) {
    if (gestureStartMs == 0) gestureStartMs = now | 1;
    if (now - gestureStartMs > 1000) {
      LOG_DBG("EXT", "Sensor covered, swipes paused");
      decoder.reset();
      gestureStartMs = 0;
      covered = true;
    }
    return;
  }
  gestureStartMs = 0;
  if (decoder.empty()) return;
  const Swipe swipe = decoder.finish();
  LOG_DBG("EXT", "Swipe %d: vertical %d, horizontal %d, %d samples", static_cast<int>(swipe), decoder.vertical(),
          decoder.horizontal(), decoder.lastSamples());
  if (swipe != Swipe::None) {
    pendingSwipe = swipe;
    swipeMs = now;
    swipeActivity = true;
  }
}

bool backPressed() { return digitalRead(BACK_PIN) == LOW; }

#if FOLIUM_V12
bool bootPressed() { return digitalRead(BOOT_PIN) == LOW; }
bool pwrPressed() { return digitalRead(PWR_SENSE_PIN) == HIGH; }

bool bootDown = false;
bool bootHeld = false;  // this press became a hold: no Back on release
bool bootHoldPending = false;
uint32_t bootDownMs = 0;
uint32_t bootTapUntil = 0;
constexpr uint32_t BOOT_TAP_MS = 60;  // long enough for InputManager's debounce

// Back bit while a short BOOT press is being reported, after its release.
uint8_t bootKey() {
  const bool pressed = bootPressed();
  const uint32_t now = millis();
  if (pressed && !bootDown) {
    bootDown = true;
    bootHeld = false;
    bootDownMs = now;
  } else if (pressed && !bootHeld && now - bootDownMs >= BOOT_HOLD_MS) {
    bootHeld = true;
    bootHoldPending = true;
  } else if (!pressed && bootDown) {
    bootDown = false;
    if (!bootHeld) bootTapUntil = now + BOOT_TAP_MS;
  }
  return static_cast<int32_t>(bootTapUntil - now) > 0 ? static_cast<uint8_t>(1u << HalGPIO::BTN_BACK) : 0;
}

// Only the side keys wake Folium 1.2: BOOT on ext1 (low), PWR on ext0 (its sense
// line goes high). Nothing on the face or the APDS-9960 does, so a pocket can't
// wake it. A key held at sleep (squeezed in a pocket) would wake it at once, so it
// is left out and a timer looks again in 20 s.
uint64_t armWakeSources() {
  ExtReaderSnub::parkForSleep();
  keyRetry = false;
  const bool bootHeld = bootPressed();
  const bool pwrHeld = pwrPressed();
  if (!pwrHeld) {
    // The BSS138 drives the line both ways, so no pull in the RTC domain.
    rtc_gpio_pullup_dis(static_cast<gpio_num_t>(PWR_SENSE_PIN));
    rtc_gpio_pulldown_dis(static_cast<gpio_num_t>(PWR_SENSE_PIN));
    esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
    esp_sleep_enable_ext0_wakeup(static_cast<gpio_num_t>(PWR_SENSE_PIN), 1);
  }
  if (bootHeld || pwrHeld) {
    keyRetry = true;
    esp_sleep_enable_timer_wakeup(KEY_RETRY_US);
    LOG_INF("EXT", "Wake key held at sleep (BOOT %d, PWR %d): retry in 20 s", bootHeld, pwrHeld);
  }
  return bootHeld ? 0 : 1ULL << BOOT_PIN;
}

// Woken only by the timer above: sleep again unless a key is still held, in
// which case the next attempt leaves it out again.
bool retryWake() { return keyRetry && esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER; }
#else
// Keys (GPIO5), the Back button (GPIO6) and, when fitted, the snub (GPIO4).
// Arms the snub's wake-up-and-sleep mode, or a 20 s re-check if the knob is
// deflected. A Back button held down (in a pocket) stays out of the ANY_LOW
// mask, or it would wake the reader at once.
uint64_t armWakeSources() {
  const uint64_t back = backPressed() ? 0 : 1ULL << BACK_PIN;
  return (1ULL << INT_SHARED) | back | ExtReaderSnub::armForSleep();
}

bool retryWake() { return ExtReaderSnub::retryWake(); }
#endif

[[noreturn]] void sleepAgain() {
  freeink::PowerManager::armWakeOnPins(armWakeSources(), true);
  freeink::PowerManager::deepSleep();
}

// A key squeezed in a pocket wakes the ESP. Check the sensor before anything
// is powered up and go straight back to sleep if it still looks pocketed.
void sleepAgainIfPocketed() {
  if (!pocketGuard) return;
  const auto cause = esp_sleep_get_wakeup_cause();
  if (cause != ESP_SLEEP_WAKEUP_EXT1 && cause != ESP_SLEEP_WAKEUP_EXT0 && cause != ESP_SLEEP_WAKEUP_TIMER) return;
  if (!startApds(ApdsMode::Pocket)) return;
  delay(250);
  uint8_t proximity = 0;
  const bool read = readReg(APDS, 0x9C, proximity);
  sampleLight();
  stopApds();
  if (!read || !lightValid || !ExtReaderGesture::looksPocketed(proximity, clear)) return;
#if FOLIUM_V12
  // No expander; a key still squeezed is left out of the wake sources.
  sleepAgain();
#endif
  // INT reports changes, so reading the keys releases it even with one held.
  // Without the expander (snub-only build) there is nothing to read.
  for (int i = 0; i < 10; ++i) {
    uint8_t gpio = 0;
    readReg(MCP, GPIOA, gpio);
    delay(5);
    if (digitalRead(INT_SHARED) == HIGH) sleepAgain();
  }
}

bool setupMcp() {
  return writeReg(MCP, IOCON, 0x44) &&  // MIRROR + open-drain INT
         writeReg(MCP, GPINTENA, 0) && writeReg(MCP, GPINTENB, 0) && writeReg(MCP, IODIRA, 0xFF) &&
         writeReg(MCP, IODIRB, 0xFF) && writeReg(MCP, IPOLA, 0) && writeReg(MCP, GPPUA, 0xFF) &&
         writeReg(MCP, GPPUB, 0xFF) && writeReg(MCP, INTCONA, 0) && writeReg(MCP, GPINTENA, KEY_MASK);
}

}  // namespace

#if FOLIUM_V12
bool takeBootHold() {
  const bool hold = bootHoldPending;
  bootHoldPending = false;
  return hold;
}
#endif

void begin() {
  // Rocker pins now carry PN532 IRQ or snub INT (4), the shared INT (5) and a
  // Back button (6); in env folium12_back4, Back (4), snub INT (5) and APDS INT
  // (6). BOOT stays Back as well.
  auto& board = BoardConfig::ACTIVE;
  board.inputStyle = BoardConfig::InputStyle::DigitalButtons;
  board.input.confirm = BoardConfig::PIN_UNASSIGNED;
  board.input.left = BoardConfig::PIN_UNASSIGNED;
  board.input.right = BoardConfig::PIN_UNASSIGNED;
  board.sensors.i2cHz = I2C_HZ;

  // First Wire.begin() wins; later callers keep this speed.
  Wire.begin(board.sensors.i2cSda, board.sensors.i2cScl, I2C_HZ);
  Wire.setTimeOut(50);
  pinMode(INT_SHARED, INPUT_PULLUP);
  pinMode(BACK_PIN, INPUT_PULLUP);
#if FOLIUM_V12
  // BOOT is read here (Back on a short press, a hold toggles gestures), not by
  // InputManager. A press that woke the reader is ignored until it is released.
  board.input.back = BoardConfig::PIN_UNASSIGNED;
  pinMode(BOOT_PIN, INPUT_PULLUP);
  bootDown = bootHeld = bootPressed();
  pinMode(PWR_SENSE_PIN, INPUT);  // driven by the board's BSS138
  if (rtc_gpio_is_valid_gpio(static_cast<gpio_num_t>(PWR_SENSE_PIN))) {
    rtc_gpio_deinit(static_cast<gpio_num_t>(PWR_SENSE_PIN));  // ext0 left it in the RTC domain
  }
#else
  quietNfc();
#endif
  readReg(MCP, INTFA, wakeFlags);
  readReg(MCP, INTCAPA, wakeCapture);
  // APDS-9960 off, interrupts cleared: it shares INT with the keys.
  apdsPresent = stopApds();
  Wire.beginTransmission(APDS);
  Wire.write(0xE7);
  Wire.endTransmission();
  ExtReaderSnub::begin();
  // Woken only to look again at a knob or key that was held at sleep: sleep again.
  if (retryWake()) sleepAgain();
  sleepAgainIfPocketed();
#if FOLIUM_V12
  LOG_INF("EXT", "Folium 1.2: snub %s (INT GPIO%d), APDS-9960 %s (INT GPIO%d), Back on GPIO%d and BOOT (hold: gestures); "
          "wake on PWR and BOOT only",
          ExtReaderSnub::present() ? "found" : "missing", ExtReaderSnub::INT_PIN, apdsPresent ? "found" : "missing",
          INT_SHARED, BACK_PIN);
  return;
#endif

  for (int i = 0; i < 3 && !mcpReady; ++i) {
    mcpReady = setupMcp();
    if (!mcpReady) delay(20);
  }
  if (!mcpReady) {
    LOG_ERR("EXT", "MCP23017 not answering: only the snub (if fitted), BOOT and PWR work");
    return;
  }
  uint8_t gpio = 0xFF;
  if (readReg(MCP, GPIOA, gpio)) level = static_cast<uint8_t>(~gpio) & KEY_MASK;
  LOG_INF("EXT", "MCP23017 keys ready, INT=%d", digitalRead(INT_SHARED));
}

bool interruptPending() {
#if FOLIUM_V12
  if (bootDown || bootPressed() || static_cast<int32_t>(bootTapUntil - millis()) > 0) return true;
#endif
  return (mcpReady && digitalRead(INT_SHARED) == LOW) || backPressed() || ExtReaderSnub::active();
}

bool anyKeyHeld() {
  if (backPressed() || ExtReaderSnub::held()) return true;
#if FOLIUM_V12
  if (bootPressed() || pwrPressed()) return true;
#endif
  uint8_t gpio = 0xFF;
  return mcpReady && readReg(MCP, GPIOA, gpio) && (~gpio & KEY_MASK) != 0;
}

uint8_t readKeys() {
  // The USB host needs a moment to reopen the port after a wake.
  if (!wakeLogged && millis() > 3000) {
    wakeLogged = true;
    LOG_INF("EXT",
            "Wake cause %d, ext1 0x%llx (GPIO%d keys/APDS 0x%x, GPIO%d snub 0x%x, GPIO%d Back 0x%x), key flags 0x%02X "
            "captured 0x%02X",
            static_cast<int>(esp_sleep_get_wakeup_cause()),
            static_cast<unsigned long long>(esp_sleep_get_ext1_wakeup_status()), INT_SHARED, 1u << INT_SHARED,
            ExtReaderSnub::INT_PIN, 1u << ExtReaderSnub::INT_PIN, BACK_PIN, 1u << BACK_PIN, wakeFlags, wakeCapture);
  }
  uint8_t back = backPressed() ? static_cast<uint8_t>(1u << HalGPIO::BTN_BACK) : 0;
#if FOLIUM_V12
  back |= bootKey();
#endif
  // Same bit order as the expander keys.
  const uint8_t snubKeys = ExtReaderSnub::readKeys();
  if (!mcpReady) return toButtons(snubKeys) | back;
  // The bus stays quiet while nothing is pressed.
  if (level != 0 || interruptPending()) {
    uint8_t flags = 0;
    uint8_t captured = 0xFF;
    uint8_t gpio = 0xFF;
    if (readReg(MCP, INTFA, flags) && (flags == 0 || readReg(MCP, INTCAPA, captured)) && readReg(MCP, GPIOA, gpio)) {
      level = static_cast<uint8_t>(~gpio) & KEY_MASK;
      const uint8_t tapped = flags & static_cast<uint8_t>(~captured) & KEY_MASK & static_cast<uint8_t>(~level);
      if (tapped) {
        latched |= tapped;
        latchedPolls = 0;
        latchedMs = millis();
      }
    }
  }
  const uint8_t state = level | latched | snubKeys;
  // Hold a fast tap long enough for InputManager's debounce to accept it.
  if (latched && ++latchedPolls >= 3 && millis() - latchedMs >= 15) latched = 0;
  return toButtons(state) | back;
}

bool readClimate(float& celsius, float& humidityPercent) {
  if (!shtc3Command(0x3517)) return false;  // wake
  delay(1);
  uint8_t d[6] = {};
  bool ok = shtc3Command(0x7866);  // temperature first, no clock stretching
  if (ok) {
    delay(14);
    ok = Wire.requestFrom(SHTC3, static_cast<uint8_t>(sizeof(d))) == sizeof(d);
    for (auto& byte : d) {
      if (ok) byte = Wire.read();
    }
  }
  shtc3Command(0xB098);  // sleep
  if (!ok || sensirionCrc(d) != d[2] || sensirionCrc(d + 3) != d[5]) return false;
  celsius = -45.0f + 175.0f * static_cast<float>((d[0] << 8) | d[1]) / 65536.0f;
  humidityPercent = 100.0f * static_cast<float>((d[3] << 8) | d[4]) / 65536.0f;
  return true;
}

bool setLightSensor(const bool enabled) {
  lightWanted = enabled;
  return applyApdsMode();
}

bool readLux(float& lux) {
  sampleLight();
  if (!lightValid || millis() - lightMs > 1000) return false;
  lux = -0.32466f * red + 1.57837f * green - 0.73191f * blue;
  if (lux < 0) lux = 0;  // slightly negative in the dark
  return true;
}

void updateProximity(const bool pocketSleep, const bool pageSwipes) {
  if (!apdsPresent) return;
  pocketWanted = pocketSleep;
  swipesWanted = pageSwipes;
  if (!pageSwipes) {
    covered = false;
    pendingSwipe = Swipe::None;
  }
  const unsigned long now = millis();
  if (apdsMode != wantedApdsMode()) {
    // After a bus error, retry once a second instead of on every loop.
    if (modeRetryMs != 0 && now - modeRetryMs < 1000) return;
    modeRetryMs = applyApdsMode() ? 0 : (now | 1);
    return;
  }
  if (apdsMode == ApdsMode::Swipes) {
    if (now - proximityPollMs < 30) return;
    proximityPollMs = now;
    pollSwipe(now);
    return;
  }
  if (!pocketWanted && !covered) return;
  if (now - proximityPollMs < 250) return;
  proximityPollMs = now;

  uint8_t proximity = 0;
  if (!readReg(APDS, 0x9C, proximity)) {
    pocketTimer.reset();
    return;
  }
  sampleLight();
  // Not `now`: sampleLight() may have just set lightMs to a later time.
  const bool lightFresh = lightValid && millis() - lightMs < 1000;
  const bool pocketed = pocketWanted && lightFresh && ExtReaderGesture::looksPocketed(proximity, clear);
  if (proximity >= ExtReaderGesture::UNCOVERED_PROXIMITY && !pocketed) {
    LOG_DBG("EXT", "Near but not pocketed: proximity %u, clear %u, fresh %d", proximity, clear, lightFresh);
  }
  if (pocketed != lastPocketed) {
    lastPocketed = pocketed;
    LOG_INF("EXT", "Pocket %s: proximity %u, clear %u", pocketed ? "candidate" : "left", proximity, clear);
  }
  pocketReady = pocketTimer.update(pocketed, now);
  if (covered && proximity < ExtReaderGesture::UNCOVERED_PROXIMITY) covered = false;  // next call resumes swipes
}

bool inPocket() { return pocketReady; }

ExtReaderGesture::Swipe takeSwipe() {
  // An old swipe nobody consumed (a menu was open) must not turn a page later.
  const Swipe swipe = millis() - swipeMs < 1000 ? pendingSwipe : Swipe::None;
  pendingSwipe = Swipe::None;
  return swipe;
}

bool hadSwipe() {
  const bool had = swipeActivity;
  swipeActivity = false;
  return had;
}

bool prepareForSleep() {
  pocketGuard = apdsPresent && pocketWanted;
  stopApds();
  return pocketReady;
}

uint64_t armWake() { return armWakeSources(); }

}  // namespace ExtReaderBoard

#endif
