#include "ExtReaderBoard.h"

#if FREEINK_BOARD_EXT_READER

#include <BoardConfig.h>
#include <Logging.h>
#include <Wire.h>
#include <esp_sleep.h>

#include "HalGPIO.h"

#if !FREEINK_DEVICE_WAVESHARE_EPAPER_397
#error "FREEINK_BOARD_EXT_READER requires the waveshare_epaper_397 target"
#endif

namespace ExtReaderBoard {
namespace {

constexpr uint8_t MCP = 0x20;
constexpr uint8_t PN532 = 0x24;
constexpr uint8_t APDS = 0x39;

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

uint8_t toButtons(const uint8_t pins) {
  uint8_t state = 0;
  for (uint8_t i = 0; i < 5; ++i) {
    if (pins & (1u << i)) state |= KEY_BITS[i];
  }
  return state;
}

bool setupMcp() {
  return writeReg(MCP, IOCON, 0x44) &&  // MIRROR + open-drain INT
         writeReg(MCP, GPINTENA, 0) && writeReg(MCP, GPINTENB, 0) && writeReg(MCP, IODIRA, 0xFF) &&
         writeReg(MCP, IODIRB, 0xFF) && writeReg(MCP, IPOLA, 0) && writeReg(MCP, GPPUA, 0xFF) &&
         writeReg(MCP, GPPUB, 0xFF) && writeReg(MCP, INTCONA, 0) && writeReg(MCP, GPINTENA, KEY_MASK);
}

}  // namespace

void begin() {
  // Rocker pins now carry PN532 IRQ (4) and the shared INT (5). BOOT stays Back.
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

  quietNfc();
  readReg(MCP, INTFA, wakeFlags);
  readReg(MCP, INTCAPA, wakeCapture);
  // APDS-9960 off, interrupts cleared: it shares INT with the keys.
  writeReg(APDS, 0x80, 0x00);
  Wire.beginTransmission(APDS);
  Wire.write(0xE7);
  Wire.endTransmission();

  for (int i = 0; i < 3 && !mcpReady; ++i) {
    mcpReady = setupMcp();
    if (!mcpReady) delay(20);
  }
  if (!mcpReady) {
    LOG_ERR("EXT", "MCP23017 not answering: only BOOT and PWR work");
    return;
  }
  uint8_t gpio = 0xFF;
  if (readReg(MCP, GPIOA, gpio)) level = static_cast<uint8_t>(~gpio) & KEY_MASK;
  LOG_INF("EXT", "MCP23017 keys ready, INT=%d", digitalRead(INT_SHARED));
}

bool interruptPending() { return mcpReady && digitalRead(INT_SHARED) == LOW; }

bool anyKeyHeld() {
  uint8_t gpio = 0xFF;
  return mcpReady && readReg(MCP, GPIOA, gpio) && (~gpio & KEY_MASK) != 0;
}

uint8_t readKeys() {
  if (!mcpReady) return 0;
  // The USB host needs a moment to reopen the port after a wake.
  if (!wakeLogged && millis() > 3000) {
    wakeLogged = true;
    LOG_INF("EXT", "Wake cause %d, ext1 0x%llx, key flags 0x%02X captured 0x%02X",
            static_cast<int>(esp_sleep_get_wakeup_cause()),
            static_cast<unsigned long long>(esp_sleep_get_ext1_wakeup_status()), wakeFlags, wakeCapture);
  }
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
  const uint8_t state = level | latched;
  // Hold a fast tap long enough for InputManager's debounce to accept it.
  if (latched && ++latchedPolls >= 3 && millis() - latchedMs >= 15) latched = 0;
  return toButtons(state);
}

}  // namespace ExtReaderBoard

#endif
