#pragma once
// Small TMAG5273 3D Hall sensor driver for the magnetic snub (docs/05-magnetic-snub.md).
// Register map: TI SLYS045C, section 8. Header-only and Arduino Wire only, so it
// moves into the reader firmware unchanged.
//
// Two modes matter here:
//   * active(): continuous conversion of X, Y, Z. Poll read() every 10 ms.
//   * arm():    wake-up-and-sleep (W&S). The chip converts every `sleepMs`
//               and pulls INT low (latched) when |X|, |Y| or |Z| passes its
//               threshold, then drops to standby. About 5 uA at 50 ms.
// Any I2C access to the chip takes it out of W&S, so call arm() again after
// talking to it.
#include <Wire.h>
#include <math.h>

class Tmag5273 {
 public:
  static constexpr uint8_t DEFAULT_ADDR = 0x35;  // TMAG5273A1/A2 factory address

  struct Field {
    float x = 0, y = 0, z = 0;  // mT
  };

  enum class Variant : uint8_t { Unknown = 0, A1 = 1, A2 = 2 };

  explicit Tmag5273(uint8_t addr = DEFAULT_ADDR, TwoWire& wire = Wire) : addr_(addr), wire_(wire) {}

  // Identifies the chip (manufacturer "TI", version) and sets the ranges.
  // X/Y use the low range, Z the high range: the magnet sits right above the
  // chip, so Z carries the large standing field (about 80 mT at rest).
  bool begin() {
    wake();
    uint8_t lsb = 0, msb = 0, id = 0;
    if (!read8(MANUFACTURER_ID_LSB, lsb) || !read8(MANUFACTURER_ID_MSB, msb) || !read8(DEVICE_ID, id)) return false;
    if (lsb != 0x49 || msb != 0x54) return false;
    variant_ = static_cast<Variant>(id & 0x03);
    if (variant_ != Variant::A1 && variant_ != Variant::A2) return false;
    const float low = variant_ == Variant::A2 ? 133.0f : 40.0f;
    xyRange_ = low;       // X_Y_RANGE = 0
    zRange_ = low * 2;    // Z_RANGE = 1
    write8(CONV_STATUS, 0x10);  // clear POR
    return write8(DEVICE_CONFIG_1, deviceConfig1()) && write8(SENSOR_CONFIG_2, 0x01) &&
           write8(INT_CONFIG_1, 0x00) && active();
  }

  Variant variant() const { return variant_; }
  float xyRangeMilliTesla() const { return xyRange_; }
  float zRangeMilliTesla() const { return zRange_; }

  // Continuous X, Y, Z conversion, no interrupt. 4x averaging: about 1 ms a
  // set, 2.3 mA while running.
  bool active() {
    wake();
    return write8(INT_CONFIG_1, 0x00) && write8(SENSOR_CONFIG_1, 0x70) && write8(DEVICE_CONFIG_2, 0x02);
  }

  // Wake-up-and-sleep with a threshold interrupt on INT (latched, active-low).
  // Thresholds are absolute field magnitudes in mT, symmetric about zero
  // (THR_HYST = 1): |X| > xyMilliTesla or |Y| > xyMilliTesla or |Z| > zMilliTesla.
  // A threshold of 0 disables that axis.
  bool arm(float xyMilliTesla, float zMilliTesla, uint16_t sleepMs = 50) {
    wake();
    const uint8_t xy = thresholdCode(xyMilliTesla, xyRange_);
    const uint8_t z = thresholdCode(zMilliTesla, zRange_);
    return write8(DEVICE_CONFIG_2, 0x00) &&  // standby while reconfiguring
           write8(X_THR_CONFIG, xy) && write8(Y_THR_CONFIG, xy) && write8(Z_THR_CONFIG, z) &&
           write8(SENSOR_CONFIG_1, static_cast<uint8_t>(0x70 | sleepCode(sleepMs))) &&
           write8(SENSOR_CONFIG_2, 0x01) &&  // MAG_THR_DIR above, ranges as in begin()
           write8(INT_CONFIG_1, 0x44) &&      // THRSLD_INT, latched, INT_MODE 1 (INT pin)
           write8(DEVICE_CONFIG_2, 0x23);     // THR_HYST 1, low power, W&S
  }

  // Lowest power (5 nA), no conversions, no interrupt. Wakes on the next I2C access.
  bool sleep() {
    wake();
    return write8(INT_CONFIG_1, 0x00) && write8(DEVICE_CONFIG_2, 0x01);
  }

  // Latest X, Y, Z. False on a bus error or when no new set is ready.
  bool read(Field& out) {
    uint8_t d[7];
    if (!readBurst(X_MSB_RESULT, d, sizeof(d))) return false;
    if (!(d[6] & 0x01)) return false;  // CONV_STATUS.RESULT_STATUS
    out.x = toMilliTesla(d[0], d[1], xyRange_);
    out.y = toMilliTesla(d[2], d[3], xyRange_);
    out.z = toMilliTesla(d[4], d[5], zRange_);
    return true;
  }

  // CONV_STATUS: bit 4 POR, bit 1 diagnostic fail, bit 0 result ready.
  bool status(uint8_t& convStatus) { return read8(CONV_STATUS, convStatus); }

  // Die temperature in degC. Only valid after enableTemperature(true).
  bool enableTemperature(bool on) { return write8(T_CONFIG, on ? 0x01 : 0x00); }
  bool readTemperature(float& celsius) {
    uint8_t d[2];
    if (!readBurst(T_MSB_RESULT, d, 2)) return false;
    const int16_t raw = static_cast<int16_t>((d[0] << 8) | d[1]);
    celsius = 25.0f + (raw - 17508) / 58.0f;  // TSENS_T0, TADC_T0, TADC_RES (datasheet 5.6)
    return true;
  }

  bool present() {
    wake();
    wire_.beginTransmission(addr_);
    return wire_.endTransmission() == 0;
  }

  // Registers, public for the test app's dump command.
  enum Reg : uint8_t {
    DEVICE_CONFIG_1 = 0x00,
    DEVICE_CONFIG_2 = 0x01,
    SENSOR_CONFIG_1 = 0x02,
    SENSOR_CONFIG_2 = 0x03,
    X_THR_CONFIG = 0x04,
    Y_THR_CONFIG = 0x05,
    Z_THR_CONFIG = 0x06,
    T_CONFIG = 0x07,
    INT_CONFIG_1 = 0x08,
    DEVICE_ID = 0x0D,
    MANUFACTURER_ID_LSB = 0x0E,
    MANUFACTURER_ID_MSB = 0x0F,
    T_MSB_RESULT = 0x10,
    X_MSB_RESULT = 0x12,
    CONV_STATUS = 0x18,
    DEVICE_STATUS = 0x1C,
  };

  bool read8(uint8_t reg, uint8_t& value) { return readBurst(reg, &value, 1); }
  bool write8(uint8_t reg, uint8_t value) {
    wire_.beginTransmission(addr_);
    wire_.write(reg);
    wire_.write(value);
    return wire_.endTransmission() == 0;
  }

 private:
  // DEVICE_CONFIG_1: NdFeB temperature compensation (0.12 %/degC), 4x averaging,
  // standard 3-byte reads.
  static constexpr uint8_t deviceConfig1() { return (1u << 5) | (2u << 2); }

  // In sleep or W&S the first address byte only wakes the chip (it may not
  // ACK). tstart_sleep is 50 us.
  void wake() {
    wire_.beginTransmission(addr_);
    wire_.endTransmission();
    delayMicroseconds(80);
  }

  bool readBurst(uint8_t reg, uint8_t* data, uint8_t count) {
    wire_.beginTransmission(addr_);
    wire_.write(reg);
    if (wire_.endTransmission(false) != 0) return false;
    if (wire_.requestFrom(addr_, count) != count) return false;
    for (uint8_t i = 0; i < count; ++i) data[i] = wire_.read();
    return true;
  }

  // B = raw / 32768 * range (datasheet equation 10)
  static float toMilliTesla(uint8_t msb, uint8_t lsb, float range) {
    return static_cast<int16_t>((msb << 8) | lsb) * range / 32768.0f;
  }

  // THR_HYST = 1 uses the 7 low bits: threshold = range / 128 * code.
  static uint8_t thresholdCode(float milliTesla, float range) {
    if (milliTesla <= 0) return 0;
    const long code = lroundf(milliTesla * 128.0f / range);
    return static_cast<uint8_t>(code < 1 ? 1 : (code > 127 ? 127 : code));
  }

  static uint8_t sleepCode(uint16_t ms) {
    static constexpr uint16_t steps[] = {1, 5, 10, 15, 20, 30, 50, 100, 500, 1000, 2000, 5000, 20000};
    uint8_t code = 0;
    for (uint8_t i = 0; i < sizeof(steps) / sizeof(steps[0]); ++i)
      if (steps[i] <= ms) code = i;
    return code;
  }

  uint8_t addr_;
  TwoWire& wire_;
  Variant variant_ = Variant::Unknown;
  float xyRange_ = 133.0f;
  float zRange_ = 266.0f;
};
