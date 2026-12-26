#include "touch143.h"

#include "driver/i2c_master.h"

#include "display143.h"

namespace touch143 {
namespace {

// The CST820's I2C address on this board.
constexpr int kTouchAddr = 0x15;

// The panel is 466 x 466 and the controller reports 12-bit coordinates.
constexpr int kPanelMax = 465;

// The CST820's identity registers, and the value this part reports.
constexpr uint8_t kRegChipId = 0xA7;
constexpr uint8_t kChipId = 0xB7;

// The register that keeps the controller awake.
//
// The CST8xx family can drop into a low-power scan after a while
// without a finger, and a sleeping controller stops answering the
// bus -- every read comes back NAK and the touch dies until the panel
// is reset. A non-zero value here keeps it scanning.
constexpr uint8_t kRegDisAutoSleep = 0xFE;

// The event codes, from the bits 7:6 of register 0x03.
//
// 0 press down, 1 lift up, 2 contact. These three are the whole
// vocabulary of the recogniser: the controller's own gesture codes are
// not documented reliably for this part, so the gestures are worked
// out from this stream instead.
constexpr uint8_t kEventPressDown = 0x00;
constexpr uint8_t kEventLiftUp = 0x01;
constexpr uint8_t kEventContact = 0x02;

// How often the controller is polled.
//
// The touch controller shares its I2C bus with the ES8311 codec and
// the ES7210 microphone ADC, so polling it as fast as the main loop
// turns would put the board's own audio traffic in the way. A finger
// on the glass stays put for far longer than 40 ms, so 25 Hz is
// plenty and it leaves the bus alone.
constexpr uint32_t kPollIntervalMs = 40;

// How long a failed read is reported. The failure log is only useful
// while something is actually wrong -- once a second it fills the
// console and hides everything else.
constexpr uint32_t kFailLogIntervalMs = 5000;

// The recogniser's thresholds.
//
// These are the numbers the behaviour hangs on, so they live in one
// block with the reason for each one.
//
// kTapMaxMs      A finger that comes up within this long of going down
//                is a TAP. A finger held longer is a long press, and
//                the parent uses the long press to toggle the mute --
//                so a long press must NOT also be reported as a tap,
//                or the pet would answer twice for one hold.
// kTapMaxMovePx  A tap may wander this far from where it went down and
//                no further. A finger that travels more than this is
//                a drag, not a tap.
// kSwipeMinPx    A finger that travels this far is a SWIPE. It is
//                larger than the tap tolerance on purpose: a tap
//                jitters by a pixel or two, a swipe is a deliberate
//                drag across the glass.
// kDoubleTapMs   The window in which the second press-down of a
//                double-tap has to arrive. It is measured from the
//                FIRST tap's press-down, not from its lift-up, so the
//                window is about the whole gesture and not about the
//                pause after it.
// kDoubleTapMaxPx How close the second press-down has to be to the
//                first one for the pair to be one double-tap.
constexpr uint32_t kTapMaxMs = 250;
constexpr int32_t kTapMaxMovePx = 24;
constexpr int32_t kSwipeMinPx = 40;
constexpr uint32_t kDoubleTapMs = 400;
constexpr int32_t kDoubleTapMaxPx = 60;

// The squared thresholds, so the distance tests never need a sqrt.
constexpr int32_t kTapMaxMovePx2 = kTapMaxMovePx * kTapMaxMovePx;
constexpr int32_t kSwipeMinPx2 = kSwipeMinPx * kSwipeMinPx;
constexpr int32_t kDoubleTapMaxPx2 = kDoubleTapMaxPx * kDoubleTapMaxPx;

i2c_master_bus_handle_t s_bus = nullptr;
i2c_master_dev_handle_t s_dev = nullptr;
bool s_added = false;       // the device is on the bus
bool s_answering = false;   // the controller answers on it
uint32_t s_lastPollMs = 0;
uint32_t s_lastFailLogMs = 0;
uint8_t s_lastId = 0;       // the chip ID the controller last reported

// One line per touch, not one per poll.
bool s_touchLogged = false;

// The recogniser's state.
//
// Everything the recogniser knows lives here, in one place, so the
// self-test can put it back to a known state between its cases.

// A finger is on the glass.
bool s_touchActive = false;

// Where it went down, and when.
int16_t s_downX = 0;
int16_t s_downY = 0;
uint32_t s_downMs = 0;

// The biggest excursion from that point, and how far it was.
int32_t s_peakDx = 0;
int32_t s_peakDy = 0;
int32_t s_peakDist2 = 0;

// This touch is the second half of a double-tap.
bool s_secondOfDouble = false;

// A tap that has already been reported, waiting to see whether a
// second press-down turns it into a double-tap. The clock is the FIRST
// tap's press-down, not its lift-up.
bool s_hasPendingTap = false;
uint32_t s_pendingDownMs = 0;
int16_t s_pendingX = 0;
int16_t s_pendingY = 0;

// The gesture the most recent sequence produced.
Gesture s_gesture = Gesture::None;

// Read one register block.
//
// The CST820 does NOT answer a long burst reliably: its register
// pointer resets between the gesture register and the coordinate
// registers, so the gesture and the coordinates have to be fetched
// with two separate reads. Waveshare's own factory code for this
// board does exactly that -- read 0x02 for two bytes, then read 0x03
// for four.
bool readReg(uint8_t reg, uint8_t* out, size_t len) {
  if (!s_dev) {
    return false;
  }
  if (i2c_master_transmit_receive(s_dev, &reg, 1, out, len,
                                   pdMS_TO_TICKS(50)) != ESP_OK) {
    return false;
  }
  return true;
}

// Write one register.
bool writeReg(uint8_t reg, uint8_t value) {
  if (!s_dev) {
    return false;
  }
  const uint8_t payload[2] = {reg, value};
  return i2c_master_transmit(s_dev, payload, sizeof(payload),
                             pdMS_TO_TICKS(50)) == ESP_OK;
}

// Forget everything the recogniser knows.
//
// Only the self-test needs this: it runs a dozen synthetic sequences
// one after another, and the state one case leaves behind must not
// change the verdict of the next one.
void resetRecogniser() {
  s_touchActive = false;
  s_downX = 0;
  s_downY = 0;
  s_downMs = 0;
  s_peakDx = 0;
  s_peakDy = 0;
  s_peakDist2 = 0;
  s_secondOfDouble = false;
  s_hasPendingTap = false;
  s_pendingDownMs = 0;
  s_pendingX = 0;
  s_pendingY = 0;
  s_gesture = Gesture::None;
}

// Start a touch: anchor it in space and in time.
//
// The press-down is the anchor of everything that follows: a tap is
// measured against how long the finger stayed and how far it
// wandered, and a swipe is measured from here to where it came up.
void startTouch(int16_t x, int16_t y, uint32_t nowMs) {
  // Is this the second press-down of a double-tap? It has to arrive
  // within the window of the FIRST tap's press-down AND close enough
  // to it, or it is just another tap.
  const int32_t dx = (int32_t)x - (int32_t)s_pendingX;
  const int32_t dy = (int32_t)y - (int32_t)s_pendingY;
  const bool second = s_hasPendingTap &&
                      (nowMs - s_pendingDownMs) <= kDoubleTapMs &&
                      (dx * dx + dy * dy) <= kDoubleTapMaxPx2;
  // The pending tap is either consumed by this press-down or stale.
  // Either way it is gone -- a tap that is followed by nothing stays a
  // tap, and a tap followed by a far-away press-down is two taps.
  s_hasPendingTap = false;

  s_touchActive = true;
  s_downX = x;
  s_downY = y;
  s_downMs = nowMs;
  s_peakDx = 0;
  s_peakDy = 0;
  s_peakDist2 = 0;
  s_secondOfDouble = second;
}

// Remember how far the finger has got from where it went down.
//
// The PEAK is kept, not the current distance, because a finger that
// swipes out and comes back to where it started still swiped.
void updateMove(int16_t x, int16_t y) {
  const int32_t dx = (int32_t)x - (int32_t)s_downX;
  const int32_t dy = (int32_t)y - (int32_t)s_downY;
  const int32_t dist2 = dx * dx + dy * dy;
  if (dist2 > s_peakDist2) {
    s_peakDist2 = dist2;
    s_peakDx = dx;
    s_peakDy = dy;
  }
}

// The finger came up. Decide what the whole touch was.
//
// The order of the tests is the order of how sure we are: a swipe is
// the most obvious thing that happened, then a tap, and only then the
// things that are neither.
Gesture finishTouch(int16_t x, int16_t y, uint32_t nowMs) {
  const int32_t dx = (int32_t)x - (int32_t)s_downX;
  const int32_t dy = (int32_t)y - (int32_t)s_downY;

  // The swipe direction comes from the TOTAL movement, from where the
  // finger went down to where it came up -- that is the direction the
  // user actually swiped in. If the finger went out and came back to
  // the start, fall back to the biggest excursion it made.
  int32_t dirX = dx;
  int32_t dirY = dy;
  if (dirX == 0 && dirY == 0) {
    dirX = s_peakDx;
    dirY = s_peakDy;
  }
  const int32_t absX = dirX < 0 ? -dirX : dirX;
  const int32_t absY = dirY < 0 ? -dirY : dirY;

  if (s_peakDist2 >= kSwipeMinPx2) {
    // A SWIPE. It is reported here, at the lift-up, so the caller sees
    // the whole gesture rather than a direction that could still
    // change. A swipe suppresses the tap.
    s_hasPendingTap = false;
    if (absX > absY) {
      return dirX < 0 ? Gesture::SwipeLeft : Gesture::SwipeRight;
    }
    if (absY > 0) {
      return dirY < 0 ? Gesture::SwipeUp : Gesture::SwipeDown;
    }
    return Gesture::None;
  }

  if ((nowMs - s_downMs) > kTapMaxMs) {
    // Too slow to be a tap: a long press. The parent uses that to
    // toggle the mute, so it must not also be a tap.
    s_hasPendingTap = false;
    return Gesture::None;
  }

  if (s_peakDist2 >= kTapMaxMovePx2) {
    // Far too much to be a tap, far too little to be a swipe: a sloppy
    // drag. Nothing is reported, because a caller that gets a Tap
    // here would answer a drag as if it had been a tap.
    return Gesture::None;
  }

  if (s_secondOfDouble) {
    // The second tap of a double-tap. It is reported instead of a Tap,
    // never as well as one -- the caller has to be able to tell a
    // double-tap from a tap by the gesture alone.
    s_hasPendingTap = false;
    return Gesture::DoubleTap;
  }

  // An ordinary tap. Remember it: a second press-down inside the
  // double-tap window, close enough to this one, turns the pair into a
  // double-tap.
  s_hasPendingTap = true;
  s_pendingDownMs = s_downMs;
  s_pendingX = s_downX;
  s_pendingY = s_downY;
  return Gesture::Tap;
}

// One synthetic event for the self-test.
struct Step {
  Event ev;
  int16_t x;
  int16_t y;
  uint32_t ms;
};

// One self-test case: the events to feed and the gesture the LAST one
// has to produce.
struct Case {
  const char* name;
  const Step* steps;
  size_t stepCount;
  Gesture expect;
};

// Run one case from a clean recogniser and report it.
//
// The clock is fed in by hand, so the timings are exact and the test
// does not depend on how fast the board's main loop turns.
bool runCase(const Case& c) {
  resetRecogniser();
  Gesture got = Gesture::None;
  for (size_t i = 0; i < c.stepCount; ++i) {
    got = feed(c.steps[i].ev, c.steps[i].x, c.steps[i].y, c.steps[i].ms);
  }
  const bool passed = (got == c.expect);
  Serial.printf("touch143: selftest %s %s\n", c.name,
                passed ? "PASS" : "FAIL");
  return passed;
}

}  // namespace

bool begin() {
  if (s_answering) {
    return true;
  }
  if (s_added) {
    // The device is already on the bus but did not answer. Try again
    // on the same handle rather than adding it twice.
    if (!readReg(kRegChipId, &s_lastId, 1)) {
      return false;
    }
    s_answering = true;
    return s_lastId == kChipId;
  }

  // The touch controller shares the main I2C bus with the audio chips,
  // so display143::begin() must have been called first.
  s_bus = display143::mainBus();
  if (!s_bus) {
    Serial.printf("touch143: no main I2C bus\n");
    return false;
  }

  i2c_device_config_t dev = {};
  dev.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  dev.device_address = kTouchAddr;
  dev.scl_speed_hz = 400000;
  if (i2c_master_bus_add_device(s_bus, &dev, &s_dev) != ESP_OK) {
    Serial.printf("touch143: CST820 not found on I2C (addr 0x%02X)\n", kTouchAddr);
    s_dev = nullptr;
    return false;
  }
  s_added = true;

  // The CST820 has a reset line (GPIO 16). Waveshare's factory firmware
  // uses the high / low / high power-up timing, so we do the same -- and
  // the ORDER MATTERS: the line has to be left HIGH at the end.
  //
  // The reset line is active low. The old sequence here drove it
  // LOW -> HIGH -> LOW and finished with it LOW, which held the
  // controller in reset for the whole run: every read came back as a
  // bus error and the board never saw a touch. Ending on HIGH is the
  // one thing that makes the chip answer.
  pinMode(display143::PIN_TOUCH_RST, OUTPUT);
  digitalWrite(display143::PIN_TOUCH_RST, HIGH);
  delay(200);
  digitalWrite(display143::PIN_TOUCH_RST, LOW);
  delay(200);
  digitalWrite(display143::PIN_TOUCH_RST, HIGH);
  delay(200);

  // The interrupt line tells the board a finger is on the glass.
  // It is an input on the controller's side.
  pinMode(display143::PIN_TOUCH_INT, INPUT_PULLUP);

  // Ask the chip who it is. A controller that answers this register is
  // a controller that is out of reset and driving the bus.
  //
  // The identity register is 0xA7, NOT 0x01 -- 0x01 holds the last
  // gesture and reads back zero on an idle screen, which looks
  // exactly like a dead chip.
  uint8_t id = 0;
  if (!readReg(kRegChipId, &id, 1)) {
    Serial.printf("touch143: the controller did not answer -- still in reset?\n");
    return false;
  }
  s_answering = true;
  s_lastId = id;
  Serial.printf("touch143: CST820 chip id=0x%02X (expect 0x%02X)\n",
                id, (unsigned)kChipId);
  if (id != kChipId) {
    Serial.printf("touch143: unexpected chip id 0x%02X\n", id);
  }

  // Keep the controller scanning. Without this it can fall asleep
  // after a while with nobody touching the glass and stop answering
  // the bus altogether.
  if (!writeReg(kRegDisAutoSleep, 0x01)) {
    Serial.printf("touch143: could not set the auto-sleep register\n");
  }

  // One dump of the touch registers, so the values can be read off
  // the console when something looks wrong.
  uint8_t probe[6] = {0};
  if (readReg(0x01, probe, sizeof(probe))) {
    Serial.printf("touch143: regs 01..06 = %02X %02X %02X %02X %02X %02X\n",
                  probe[0], probe[1], probe[2], probe[3], probe[4], probe[5]);
  }

  Serial.printf("touch143: CST820 up on I2C 0x%02X\n", kTouchAddr);
  return true;
}

bool read(int16_t& x, int16_t& y, Event& ev) {
  ev = Event::None;
  // A new read invalidates the last gesture, so a caller that asks
  // twice cannot act on the same gesture twice.
  s_gesture = Gesture::None;

  if (!s_dev) {
    return false;
  }

  // Rate-limit the poll: the controller shares its bus with the
  // audio chips, and a finger on the glass changes nothing 40 times
  // a second.
  const uint32_t now = millis();
  if (now - s_lastPollMs < kPollIntervalMs) {
    return false;
  }
  s_lastPollMs = now;

  // Register 0x02 holds the number of fingers on the glass; the byte
  // that follows is register 0x03, whose top two bits carry the event
  // and whose low nibble is the top of the X coordinate.
  uint8_t gesture[2] = {0};
  if (!readReg(0x02, gesture, sizeof(gesture))) {
    if (now - s_lastFailLogMs >= kFailLogIntervalMs) {
      s_lastFailLogMs = now;
      Serial.printf("touch143: I2C read failed\n");
    }
    return false;
  }

  const uint8_t fingers = gesture[0] & 0x0f;
  const uint8_t code = gesture[1] >> 6;

  // Work out the event BEFORE the coordinates, because the lift-up is
  // the one event that happens when NO finger is on the glass and it
  // still has to be reported: the caller needs the end of a swipe.
  //
  // The controller keeps the LAST event in the register, so a lift-up
  // can sit there for as long as nobody touches the glass. It is only
  // a real lift-up when a finger is on the glass, or when the
  // recogniser is holding a touch that has to end -- otherwise the
  // board would see an endless stream of lift-ups.
  Event detected = Event::None;
  if (code == kEventLiftUp) {
    if (fingers == 1 || s_touchActive) {
      detected = Event::LiftUp;
    }
  } else if (code == kEventPressDown) {
    if (fingers == 1) {
      detected = Event::PressDown;
    }
  } else if (code == kEventContact) {
    if (fingers == 1) {
      detected = Event::Contact;
    }
  }

  if (detected == Event::None) {
    // Nothing is happening. The touch log is re-armed here, so the
    // next touch prints one line again.
    s_touchLogged = false;
    return false;
  }

  // Registers 0x03..0x06 hold the coordinates: X high, X low, Y high,
  // Y low, each 12 bits.
  //
  // They are read on a lift-up too: the controller still holds the
  // last position there, and the lift-up position is the end of the
  // swipe -- the direction is decided from it.
  uint8_t pos[4] = {0};
  if (!readReg(0x03, pos, sizeof(pos))) {
    if (now - s_lastFailLogMs >= kFailLogIntervalMs) {
      s_lastFailLogMs = now;
      Serial.printf("touch143: I2C coordinate read failed\n");
    }
    return false;
  }

  int16_t rawX = static_cast<int16_t>(((pos[0] & 0x0f) << 8) | pos[1]);
  int16_t rawY = static_cast<int16_t>(((pos[2] & 0x0f) << 8) | pos[3]);
  if (rawX > kPanelMax) rawX = kPanelMax;
  if (rawY > kPanelMax) rawY = kPanelMax;
  // Both axes are inverted on this panel.
  x = static_cast<int16_t>(kPanelMax - rawX);
  y = static_cast<int16_t>(kPanelMax - rawY);

  // One line per touch, not one per poll: the console has to stay
  // readable.
  if (!s_touchLogged && detected != Event::LiftUp) {
    s_touchLogged = true;
    Serial.printf("touch143: TOUCH at %d,%d (raw %d,%d)\n", x, y, rawX, rawY);
  }

  // Feed the event into the recogniser. It decides what the sequence
  // so far means, and gesture() hands that out.
  s_gesture = feed(detected, x, y, now);
  ev = detected;
  return true;
}

bool read(int16_t& x, int16_t& y) {
  Event ev = Event::None;
  const bool ok = read(x, y, ev);
  // The old two-argument form means "a finger is on the glass", and it
  // keeps that meaning. The lift-up is reported through the
  // three-argument form only: a caller that watches for the rising
  // edge of this flag would read a lift-up as a NEW touch, and the
  // touch would look like it started twice.
  return ok && (ev == Event::PressDown || ev == Event::Contact);
}

Gesture gesture() {
  return s_gesture;
}

Gesture feed(Event ev, int16_t x, int16_t y, uint32_t nowMs) {
  switch (ev) {
    case Event::PressDown:
      startTouch(x, y, nowMs);
      s_gesture = Gesture::None;
      break;

    case Event::Contact:
      if (!s_touchActive) {
        // The press-down was missed -- the finger was already down when
        // the controller was polled. This contact is the start of the
        // touch, or there would be no anchor and no gesture at all.
        startTouch(x, y, nowMs);
      } else {
        updateMove(x, y);
      }
      s_gesture = Gesture::None;
      break;

    case Event::LiftUp:
      if (!s_touchActive) {
        // A lift-up with no touch behind it. The controller keeps the
        // LAST event in its register, so a stale one can turn up at
        // any time; there is nothing here to end.
        s_gesture = Gesture::None;
        break;
      }
      updateMove(x, y);
      s_touchActive = false;
      s_gesture = finishTouch(x, y, nowMs);
      break;

    case Event::None:
    default:
      s_gesture = Gesture::None;
      break;
  }
  return s_gesture;
}

bool gestureSelfTest() {
  // The gesture codes of this controller are not documented reliably,
  // which is the whole reason the gestures are worked out from the
  // event stream. So the LOGIC is proved here, on the board, with
  // synthetic sequences: no finger has to touch the glass for the
  // recogniser to be checked end to end.
  //
  // The clock is fed in by hand, so every timing below is exact.

  // A plain tap: down, up, barely moved, quickly.
  static const Step kTap[] = {
      {Event::PressDown, 100, 100, 0},
      {Event::LiftUp, 100, 100, 120},
  };

  // A tap with the finger wobbling on the way, the way a real one does.
  static const Step kTapJitter[] = {
      {Event::PressDown, 100, 100, 0},
      {Event::Contact, 110, 104, 60},
      {Event::LiftUp, 105, 102, 140},
  };

  // A long press: the parent uses it for the mute toggle, so it must
  // NOT come out as a tap.
  static const Step kLongPress[] = {
      {Event::PressDown, 100, 100, 0},
      {Event::LiftUp, 100, 100, 900},
  };

  static const Step kSwipeRight[] = {
      {Event::PressDown, 100, 100, 0},
      {Event::Contact, 140, 100, 80},
      {Event::LiftUp, 200, 100, 160},
  };

  static const Step kSwipeLeft[] = {
      {Event::PressDown, 300, 100, 0},
      {Event::Contact, 200, 100, 80},
      {Event::LiftUp, 120, 100, 160},
  };

  static const Step kSwipeUp[] = {
      {Event::PressDown, 100, 300, 0},
      {Event::Contact, 100, 200, 80},
      {Event::LiftUp, 100, 120, 160},
  };

  static const Step kSwipeDown[] = {
      {Event::PressDown, 100, 100, 0},
      {Event::Contact, 100, 200, 80},
      {Event::LiftUp, 100, 280, 160},
  };

  // A diagonal swipe: the dominant axis decides the direction.
  static const Step kSwipeDiagonal[] = {
      {Event::PressDown, 200, 200, 0},
      {Event::Contact, 260, 210, 80},
      {Event::LiftUp, 300, 230, 160},
  };

  // A double-tap: two taps, the second press-down inside the window
  // and close to the first.
  static const Step kDoubleTap[] = {
      {Event::PressDown, 150, 150, 0},
      {Event::LiftUp, 150, 150, 100},
      {Event::PressDown, 155, 152, 250},
      {Event::LiftUp, 155, 152, 330},
  };

  // A double-tap and then a third tap: the third one is a plain tap,
  // because the double-tap must not leave the recogniser waiting for
  // a partner.
  static const Step kTapAfterDouble[] = {
      {Event::PressDown, 150, 150, 0},
      {Event::LiftUp, 150, 150, 100},
      {Event::PressDown, 155, 152, 250},
      {Event::LiftUp, 155, 152, 330},
      {Event::PressDown, 200, 200, 600},
      {Event::LiftUp, 200, 200, 680},
  };

  // Two taps, but the second one comes too late: two taps, not one
  // double-tap.
  static const Step kTwoSlowTaps[] = {
      {Event::PressDown, 100, 100, 0},
      {Event::LiftUp, 100, 100, 100},
      {Event::PressDown, 100, 100, 700},
      {Event::LiftUp, 100, 100, 800},
  };

  // Two taps in time, but too far apart: two taps, not one
  // double-tap.
  static const Step kTwoFarTaps[] = {
      {Event::PressDown, 100, 100, 0},
      {Event::LiftUp, 100, 100, 100},
      {Event::PressDown, 300, 300, 200},
      {Event::LiftUp, 300, 300, 280},
  };

  // A swipe is not a tap, however quick it was.
  static const Step kSwipeNotTap[] = {
      {Event::PressDown, 100, 100, 0},
      {Event::Contact, 100, 140, 60},
      {Event::LiftUp, 100, 160, 120},
  };

  // A finger that wandered further than a tap allows but not far
  // enough to be a swipe: nothing at all is reported.
  static const Step kSloppyDrag[] = {
      {Event::PressDown, 100, 100, 0},
      {Event::Contact, 130, 100, 60},
      {Event::LiftUp, 130, 100, 120},
  };

  const Case cases[] = {
      {"tap", kTap, sizeof(kTap) / sizeof(kTap[0]), Gesture::Tap},
      {"tap-with-jitter", kTapJitter,
       sizeof(kTapJitter) / sizeof(kTapJitter[0]), Gesture::Tap},
      {"long-press-is-not-a-tap", kLongPress,
       sizeof(kLongPress) / sizeof(kLongPress[0]), Gesture::None},
      {"swipe-right", kSwipeRight, sizeof(kSwipeRight) / sizeof(kSwipeRight[0]),
       Gesture::SwipeRight},
      {"swipe-left", kSwipeLeft, sizeof(kSwipeLeft) / sizeof(kSwipeLeft[0]),
       Gesture::SwipeLeft},
      {"swipe-up", kSwipeUp, sizeof(kSwipeUp) / sizeof(kSwipeUp[0]),
       Gesture::SwipeUp},
      {"swipe-down", kSwipeDown, sizeof(kSwipeDown) / sizeof(kSwipeDown[0]),
       Gesture::SwipeDown},
      {"diagonal-swipe-follows-dominant-axis", kSwipeDiagonal,
       sizeof(kSwipeDiagonal) / sizeof(kSwipeDiagonal[0]), Gesture::SwipeRight},
      {"double-tap", kDoubleTap, sizeof(kDoubleTap) / sizeof(kDoubleTap[0]),
       Gesture::DoubleTap},
      {"tap-after-double-tap", kTapAfterDouble,
       sizeof(kTapAfterDouble) / sizeof(kTapAfterDouble[0]), Gesture::Tap},
      {"two-slow-taps-are-two-taps", kTwoSlowTaps,
       sizeof(kTwoSlowTaps) / sizeof(kTwoSlowTaps[0]), Gesture::Tap},
      {"two-far-taps-are-two-taps", kTwoFarTaps,
       sizeof(kTwoFarTaps) / sizeof(kTwoFarTaps[0]), Gesture::Tap},
      {"swipe-suppresses-tap", kSwipeNotTap,
       sizeof(kSwipeNotTap) / sizeof(kSwipeNotTap[0]), Gesture::SwipeDown},
      {"sloppy-drag-is-not-a-tap", kSloppyDrag,
       sizeof(kSloppyDrag) / sizeof(kSloppyDrag[0]), Gesture::None},
  };

  const size_t caseCount = sizeof(cases) / sizeof(cases[0]);
  size_t passed = 0;
  for (size_t i = 0; i < caseCount; ++i) {
    if (runCase(cases[i])) {
      passed++;
    }
  }

  // Leave the recogniser clean, so a finger that lands straight after
  // the self-test is not treated as the second half of one of the
  // synthetic taps.
  resetRecogniser();

  Serial.printf("touch143: selftest %u/%u %s\n", (unsigned)passed,
                (unsigned)caseCount, passed == caseCount ? "PASS" : "FAIL");
  return passed == caseCount;
}

}  // namespace touch143
