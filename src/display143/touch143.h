#pragma once

#include <Arduino.h>

// Capacitive touch reader for the Waveshare ESP32-S3-Touch-AMOLED-1.43C.
//
// The touch controller is a Hynitron CST820 on the SHARED main I2C bus
// (SDA 47 / SCL 48, port 0) at address 0x15 -- the same bus the ES8311
// codec and the ES7210 microphone ADC use.
//
// The CST820's registers, as the CST8xx family documents them:
//
//   0x01  gesture (last one: 0 none, 1 up, 2 down, 5 click, ...)
//   0x02  the number of fingers on the glass
//   0x03  the event, in bits 7:6 | the top of X, in bits 3:0
//   0x04  the low byte of X
//   0x05  the top of Y, in bits 3:0
//   0x06  the low byte of Y
//   0xA7  the chip ID (0xB7 on the CST820)
//
// The event codes in bits 7:6 of register 0x03 are 0 press down,
// 1 lift up, 2 contact. A finger is on the glass when the finger
// count is one AND the event is press down or contact.
//
// THE GESTURES ARE DERIVED FROM THE EVENT STREAM, NOT READ OUT.
//
// Register 0x01 holds the controller's own gesture code and it is the
// obvious thing to read -- and it is useless here. It keeps the LAST
// gesture, so on an idle screen it reads back zero, which is
// indistinguishable from a dead chip, and the codes themselves are not
// documented reliably for this part. So the tap, the double-tap and
// the swipes are worked out from the press-down / contact / lift-up
// stream and the coordinates that already come with it. That means no
// new register reads, no new I2C traffic, and the 25 Hz poll rate
// stays where it was.
//
// The gesture and the coordinates are read with TWO separate register
// reads, not one burst: the controller's register pointer resets
// between them, so a single long read does not return what it should.
//
// The reset line (GPIO 16) is ACTIVE LOW and must be left HIGH when
// the sequence finishes -- that is what takes the controller out of
// reset and makes it answer on the bus at all.
//
// Both axes are INVERTED on this panel: the raw controller coordinates
// run the other way from the picture. The reader flips them here so a
// tap lands where the finger is.
//
// Native panel geometry is 466 x 466, so both axes are 0..465.
//
// The thresholds the recogniser works to live in the .cpp -- they are
// the driver's business, not the caller's.

namespace touch143 {

// The event the controller reported.
enum class Event : uint8_t { None, PressDown, Contact, LiftUp };

// What the touch sequence means.
enum class Gesture : uint8_t { None, Tap, DoubleTap, SwipeLeft, SwipeRight, SwipeUp, SwipeDown };

// Bring the controller up. Returns false if it does not answer on the
// bus -- in which case read() will never report a touch.
bool begin();

// True while a finger is on the glass. Coordinates are panel pixels:
// x in [0,465], y in [0,465]. Polled at 25 Hz: the controller shares
// its bus with the audio chips.
//
// This is the OLD two-argument form and it keeps its old meaning: a
// finger is on the glass. The lift-up is reported through the
// three-argument form only, because a caller that watches for the
// rising edge of this flag would read a lift-up as a NEW touch.
bool read(int16_t& x, int16_t& y);

// Read the controller. Returns true when a finger is on the glass OR
// when the event is LiftUp (a lift-up must be reported so the caller
// can see the end of a swipe). `ev` is set to the event that was seen.
//
// Only ONE read in any 40 ms window actually talks to the bus; the
// rest are refused, so calling this and the two-argument form in the
// same pass of the loop means the second one always comes back false.
bool read(int16_t& x, int16_t& y, Event& ev);

// The gesture recognised from the most recent sequence, if any.
// Valid until the next read().
Gesture gesture();

// Feed a synthetic event into the recogniser, for the self-test.
// Same meaning as a real event: PressDown starts a touch, Contact
// moves it, LiftUp ends it. Returns the gesture the sequence produced.
Gesture feed(Event ev, int16_t x, int16_t y, uint32_t nowMs);

// Prove the recogniser on synthetic sequences. Returns true on PASS.
// Must print a short PASS/FAIL line for each case.
bool gestureSelfTest();

}  // namespace touch143
