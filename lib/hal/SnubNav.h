#pragma once
// Magnetic snub: turns TMAG5273 field readings into the five navigation keys.
// Pure logic, no hardware access, so it runs on the host (tools/test_snub.cpp)
// and moves into the reader firmware unchanged. Design: docs/05-magnetic-snub.md.
//
// The knob carries a small disc magnet (6 x 1.5 mm in the cap design, 5 x 1.5 mm
// in the flush diaphragm) a few mm above the sensor. Tilting it, or pressing an
// edge, swings the magnet sideways (X/Y field); pressing the middle brings the
// magnet closer (Z field grows). Everything is measured relative to the rest field
// captured with the knob untouched, so magnet strength, gap and small
// mounting offsets cancel out.
//
// Output is a key level mask, exactly like the five tactile keys on the
// MCP23017 (bit order GPA0..GPA4), so the reader's existing debounce,
// long-press and repeat handling applies unchanged.

#include <math.h>
#include <stdint.h>

namespace snub {

// Same bit order as the MCP23017 keys (BoardPins.h, xio::BTN_*).
enum Key : uint8_t { NONE = 0, RIGHT = 1u << 0, SELECT = 1u << 1, LEFT = 1u << 2, UP = 1u << 3, DOWN = 1u << 4 };

inline const char* keyName(uint8_t key) {
  switch (key) {
    case RIGHT: return "Right";
    case SELECT: return "Select";
    case LEFT: return "Left";
    case UP: return "Up";
    case DOWN: return "Down";
    default: return "-";
  }
}

struct Vec3 {
  float x = 0, y = 0, z = 0;
};

struct Config {
  // Direction: lateral field change in mT. On above dirOn, off below dirOff.
  // Defaults suit the 12 mm enclosure geometry of docs/05-magnetic-snub.md
  // (gap 2.2, pivot 2.8: full tilt about 8.8 mT); calibrate() replaces them
  // with 45 % / 25 % of the measured travel.
  float dirOn = 4.0f;
  float dirOff = 2.5f;
  // Select: Z field change toward the sensor, in mT. Full travel (1 mm) is
  // about +74 mT, so 15 mT is roughly 0.25 mm: a resting thumb stays below it.
  float pressOn = 15.0f;
  float pressOff = 8.0f;
  // A direction needs its axis to be `dominance` times the other one (1.6 is
  // about +/-32 degrees around each axis). Diagonals produce nothing.
  float dominance = 1.6f;
  // Samples a new key must persist before it is reported (10 ms each).
  uint8_t settle = 2;
  // Rows that turn the sensor-plane field change into device Right and Up
  // (the inverse of the calibrated Right/Up directions, unit vectors when they
  // are square), and the sign of the Z change when the knob is pressed.
  // Learned by calibrate().
  float rightX = 1.0f, rightY = 0.0f;
  float upX = 0.0f, upY = 1.0f;
  float pressSign = 1.0f;
  // Below this total field the magnet is missing or far off: report nothing.
  float minField = 15.0f;
  // Rest tracking while centred and idle (per sample). 0.002 at 100 Hz is a
  // 5 s time constant: follows temperature, ignores a deliberate push.
  float drift = 0.002f;
  // Sideways field a straight press adds, per mT of press, in device terms.
  // A press that leans a little would otherwise read as a direction once the
  // leak passes dirOn. Learned by calibrate(), removed in update().
  float leakRight = 0.0f, leakUp = 0.0f;
};

// Result of a guided calibration: full-travel samples for rest, Right, Up and
// a press. Returns false if the geometry makes no sense (too little travel,
// Right and Up not roughly perpendicular).
inline bool calibrate(const Vec3& rest, const Vec3& right, const Vec3& up, const Vec3& press, Config& c,
                      const char** why = nullptr) {
  const float rx = right.x - rest.x, ry = right.y - rest.y;
  const float ux = up.x - rest.x, uy = up.y - rest.y;
  const float pz = press.z - rest.z;
  const float rn = sqrtf(rx * rx + ry * ry), un = sqrtf(ux * ux + uy * uy);
  if (rn < 2.5f || un < 2.5f) {
    if (why) *why = "too little sideways travel (< 2.5 mT): magnet too far from the sensor or knob too stiff";
    return false;
  }
  if (fabsf(pz) < 6.0f) {
    if (why) *why = "too little press travel (< 6 mT)";
    return false;
  }
  const float cosAngle = (rx * ux + ry * uy) / (rn * un);
  if (fabsf(cosAngle) > 0.5f) {
    if (why) *why = "Right and Up are not roughly perpendicular: knob off-centre over the sensor?";
    return false;
  }
  // Right and Up are rarely exactly 90 degrees apart (magnet off-centre, hand
  // not quite square). Plain projections onto two skewed axes leak one into
  // the other, and tilts then read as diagonals. Use the inverse basis instead:
  // a full Right tilt maps to (rn, 0) and a full Up tilt to (0, un).
  const float ax = rx / rn, ay = ry / rn, bx = ux / un, by = uy / un;
  const float det = ax * by - bx * ay;
  c.rightX = by / det;
  c.rightY = -bx / det;
  c.upX = -ay / det;
  c.upY = ax / det;
  c.pressSign = pz > 0 ? 1.0f : -1.0f;
  // Sideways part of the press, per mT of press
  const float px = press.x - rest.x, py = press.y - rest.y, pn = fabsf(pz);
  c.leakRight = (px * c.rightX + py * c.rightY) / pn;
  c.leakUp = (px * c.upX + py * c.upY) / pn;
  // Usable travel: what is left of each full tilt once its own press part is removed
  const float pr = (right.z - rest.z) * c.pressSign, pu = (up.z - rest.z) * c.pressSign;
  // An edge press also moves the magnet up or down. Directions are checked
  // before Select, so that is harmless while it stays well below a centre
  // press; close to it, a firm edge press that sinks before it tilts reads as
  // Select. Seen on a flush diaphragm that hinges at its far edge (model: about
  // a third of the centre press).
  const float edgeZ = fabsf(pr) > fabsf(pu) ? fabsf(pr) : fabsf(pu);
  if (edgeZ > 0.6f * fabsf(pz)) {
    if (why) *why = "edge and centre presses move the knob alike: press the middle straight down, or stiffen the rim";
    return false;
  }
  const float rt = rn - c.leakRight * (pr > 0 ? pr : 0);
  const float ut = un - c.leakUp * (pu > 0 ? pu : 0);
  const float lateral = rt < ut ? rt : ut;
  if (lateral < 2.0f) {
    if (why) *why = "the press leans too far sideways: Right/Up and Select can't be told apart";
    return false;
  }
  c.dirOn = 0.45f * lateral;
  c.dirOff = 0.25f * lateral;
  c.pressOn = 0.45f * fabsf(pz);
  c.pressOff = 0.25f * fabsf(pz);
  if (why) *why = "ok";
  return true;
}

class Navigator {
 public:
  explicit Navigator(const Config& c = Config()) : c_(c) {}

  void setConfig(const Config& c) { c_ = c; }
  const Config& config() const { return c_; }

  // Field with the knob untouched. Call after averaging a few samples.
  void setRest(const Vec3& rest) {
    rest_ = rest;
    haveRest_ = true;
    key_ = NONE;
    candidate_ = NONE;
    count_ = 0;
    needCentre_ = false;
  }
  const Vec3& rest() const { return rest_; }
  bool haveRest() const { return haveRest_; }

  // Feed one sample (mT). Returns the held key mask (one key at most).
  uint8_t update(const Vec3& b) {
    if (!haveRest_) return NONE;
    const float dx = b.x - rest_.x, dy = b.y - rest_.y;
    u_ = dx * c_.rightX + dy * c_.rightY;  // + = Right
    v_ = dx * c_.upX + dy * c_.upY;        // + = Up
    p_ = (b.z - rest_.z) * c_.pressSign;   // + = pressed
    if (p_ > 0) {                          // remove the press's own sideways part
      u_ -= c_.leakRight * p_;
      v_ -= c_.leakUp * p_;
    }
    r_ = sqrtf(u_ * u_ + v_ * v_);
    fault_ = sqrtf(b.x * b.x + b.y * b.y + b.z * b.z) < c_.minField;
    if (fault_) {
      key_ = NONE;
      count_ = 0;
      return key_;
    }

    const bool centred = r_ < c_.dirOff && p_ < c_.pressOff;
    if (centred) needCentre_ = false;

    // Release: a held key lets go only when its own signal falls back below
    // the off level. Sweeping Right -> Up without passing the centre does not
    // produce Up: the knob has to return to the centre first.
    if (key_ != NONE) {
      const bool held = key_ == SELECT ? p_ >= c_.pressOff : r_ >= c_.dirOff;
      if (held) return key_;
      key_ = NONE;
      needCentre_ = !centred;
    }

    if (centred && c_.drift > 0) {
      rest_.x += c_.drift * dx;
      rest_.y += c_.drift * dy;
      rest_.z += c_.drift * (b.z - rest_.z);
    }

    const uint8_t want = needCentre_ ? NONE : classify();
    if (want == NONE || want != candidate_) {
      candidate_ = want;
      count_ = want == NONE ? 0 : 1;
    } else if (count_ < 255) {
      ++count_;
    }
    if (candidate_ != NONE && count_ >= c_.settle) {
      key_ = candidate_;
      candidate_ = NONE;
      count_ = 0;
    }
    return key_;
  }

  uint8_t key() const { return key_; }
  bool fault() const { return fault_; }
  // Last sample in device terms, for logging and tuning.
  float right() const { return u_; }
  float up() const { return v_; }
  float press() const { return p_; }
  float lateral() const { return r_; }

 private:
  uint8_t classify() const {
    if (r_ >= c_.dirOn) {
      const float au = fabsf(u_), av = fabsf(v_);
      if (au >= c_.dominance * av) return u_ > 0 ? RIGHT : LEFT;
      if (av >= c_.dominance * au) return v_ > 0 ? UP : DOWN;
      return NONE;  // diagonal
    }
    if (p_ >= c_.pressOn) return SELECT;
    return NONE;
  }

  Config c_;
  Vec3 rest_;
  bool haveRest_ = false;
  uint8_t key_ = NONE;
  uint8_t candidate_ = NONE;
  uint8_t count_ = 0;
  bool needCentre_ = false;
  bool fault_ = false;
  float u_ = 0, v_ = 0, p_ = 0, r_ = 0;
};

}  // namespace snub
