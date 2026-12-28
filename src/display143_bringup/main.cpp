// Stack-chan's classic face, rendered on the Waveshare
// ESP32-S3-Touch-AMOLED-1.43C.
//
// PORT NOTES
// ----------
// The face geometry below is lifted from the Stack-chan firmware's
// `FaceController::drawClassicFaceTarget` (src/FaceController.cpp in
// the Stack-chan firmware tree). That renderer is already resolution
// independent: it scales a "base" face into whatever the target is and
// centres it.
//
// Two changes were made for this board:
//
//  1. A NEW LAYOUT BRANCH. The upstream firmware already carries one
//     layout branch per display (STACKCHAN_SMALL_DISPLAY for the 128x128
//     AtomS3R, STACKCHAN_ROUND_DISPLAY for the 320x320 StopWatch). This
//     adds the fourth: the 1.43" panel is 466x466 and ROUND, so the face
//     is centred on the circle and the eye shapes are pulled closer
//     together than on the 3.49" board. See the geometry block below.
//
//  2. THE TARGET. Upstream draws into an M5GFX canvas and pushes to the
//     CoreS3 panel. Here it draws into a standalone LovyanGFX sprite and
//     the buffer is pushed to the CO5300 over QSPI.
//
// The scaling/centring logic, the expression branches (happy / troubled /
// blink / neutral) and the speech-driven mouth are the upstream ones.

#include <Arduino.h>
#include <M5GFX.h>
#include <WiFi.h>

#include <cstdarg>
#include <cstring>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <fcntl.h>
#include <freertos/FreeRTOS.h>
#include <unistd.h>
#include <Preferences.h>

#include "../display143/display143.h"
#include "../display143/touch143.h"
#include "../display143/audio143.h"
#include "../display143/speech143.h"
#include "../display143/ota143.h"
#include "../FirmwareVersion.h"

namespace {

// Forward declarations for animation functions
void playfulBounceAnimation();
void wakeUpAnimation();

// Arduino defines min()/max() as MACROS, so the template forms
// (max<int32_t>(a, b)) cannot be used. These are the local equivalents.
inline int32_t imax(int32_t a, int32_t b) { return a > b ? a : b; }
inline int32_t imin(int32_t a, int32_t b) { return a < b ? a : b; }

M5Canvas canvas;

// The face geometry for this panel's native 466x466 ROUND screen.
//
// The upstream renderer lays a 320x240 landscape face out in the middle
// of the target and scales it down. On a 172x640 portrait panel that
// left the face as a small band with dead space, so the 3.49" board
// re-proportioned it for a tall screen.
//
// This panel is the other extreme: 466x466, and ROUND. The screen is
// square, so the landscape base would fit fine -- but the panel's
// corners are cut away, so a face laid out for a rectangle ends up
// hugging the top edge with its chin in the middle of the glass.
//
// So the face is laid out for the CIRCLE:
//
//   - The base is the full 466x466 square, so the face uses the whole
//     panel instead of being scaled into a letterboxed band.
//   - The face is CENTRED on the circle: the eyes sit on the circle's
//     horizontal midline, and the mouth is on the vertical centre line
//     below them, so the whole face reads as one centred shape.
//   - The eye shapes are CLOSER TOGETHER than the 3.49" layout. The
//     portrait board was narrow and tall, so it could spread the eyes
//     across the width; on a round panel a wide-set pair drifts toward
//     the curve and reads as two separate dots. Pulling them in makes
//     the face read as one character.
//
// The eye radius is scaled up from the portrait layout (24 of 172) to
// 32 of 466 so the features stay chunky enough to read on a 1.43"
// AMOLED, but the spacing between them is much narrower than the
// portrait layout's 80 of 172:
//
//   portrait (3.49")   separation  80 of 172 = 47% of the width
//   round    (1.43C)  separation 120 of 466 = 26% of the width
//
// The eyes sit 160 down and the mouth 288. The face block then runs
// from 124 (top of the eyes) to 338 (bottom of the mouth), whose middle
// is 231 -- the circle's centre is 233, so the face is centred on the
// panel rather than sagging into the lower half.
constexpr float kBaseWidth = 466.0f;
constexpr float kBaseHeight = 466.0f;
constexpr float kRightEyeX = 173.0f;
constexpr float kRightEyeY = 160.0f;
constexpr float kLeftEyeX = 293.0f;
constexpr float kLeftEyeY = 160.0f;
constexpr float kEyeRadius = 36.0f;
constexpr float kEyeLineHeight = 12.0f;
constexpr float kExpressionHalfWidth = 26.0f;
constexpr float kHappyEdgeOffsetY = 15.0f;
constexpr float kHappyPeakOffsetY = 13.0f;
constexpr float kTroubledOuterOffsetX = 25.0f;
constexpr float kTroubledPointOffsetX = 18.0f;
constexpr float kTroubledHalfHeight = 25.0f;
constexpr float kExpressionThickness = 9.0f;
constexpr float kMouthCenterX = 233.0f;
constexpr float kMouthCenterY = 288.0f;
constexpr float kMinMouthWidth = 60.0f;
constexpr float kMaxMouthWidth = 160.0f;
constexpr float kMinMouthHeight = 14.0f;

// The mouth was too small and too short: on a round panel it read as a
// thin dash rather than a mouth. These scale it -- 50% longer across,
// twice as thick -- and the speech animation follows them, so opening
// the mouth now reads as clearly as the resting shape.
constexpr float kMouthWidthScale = 1.5f;
constexpr float kMouthHeightScale = 2.0f;

// The mouth's TOP edge must stay clear of the eyes.
//
// The eyes are radius 24 (spec->radiusA in kMoodSpecs), centred at
// y = 160, so their bottoms are at 184. The mouth's top edge stops at
// 196: a 12 px gap. That caps how far the mouth can open, so the
// tallest open mouth is 2 * (288 - 196) = 184 tall.
//
// Do not use kEyeRadius here -- that is 36, the fallback path's radius,
// and the mood path never draws with it. The board's boot-time
// lit-pixel count is what settles it: ~4.4k pixels means radius 24.
constexpr float kMouthTopY = 196.0f;

// THE BLUSH.
//
// A circle radius 9 at x=133 and x=333, y=165 -- clear of the eyes
// (which begin at x=149 and x=269) by 7 px, and clear of the mouth
// below (which starts at y=196). Both are inside the round bezel.
constexpr float kCheekRadius = 9.0f;
constexpr float kCheekX = 133.0f;
constexpr float kCheekY = 165.0f;

// The blush needs its OWN colour. The love and blushing faces are
// magenta all over, so magenta cheeks would vanish into the face
// instead of reading as a blush. This pale pink is lighter than the
// face it sits on, whatever that face's colour is.
constexpr uint16_t kBlushColour = 0xFF9E;
constexpr float kMouthMaxHeight = 2.0f * (kMouthCenterY - kMouthTopY);

// The moods from the three reference sheets: two circles and one
// rectangle. The geometry carries the emotion.
//
// The eyes keep the DEFAULT face's size and position. The reference
// sheets draw each face tiny inside its own panel, and copying those
// proportions would shrink the pet's eyes to nothing -- the pet has to
// keep the face it already has, and the rectangle (the mouth) is what
// changes between moods.
// How an eye is drawn.
enum class EyeKind : uint8_t { Circle, Dash, Hidden };

// The shape of one mood.
struct FaceSpec {
  EyeKind eyeA;         // the eye at the panel's left
  EyeKind eyeB;         // the eye at the panel's right
  int radiusA;
  int radiusB;
  int mouthWidth;
  int mouthHeight;
  int mouthTilt;        // degrees; positive drops the right end
  bool hollowMouth;     // an outline rather than a solid shape
  int browWidth;        // a heavy bar over the eyes; 0 for none
  int browHeight;
  int browTilt;
};

// THE MOOD TABLE -- ONE LIST, THREE TABLES.
//
// The expression enum, the name table and the shape table are all
// generated from the list below, so a mood can never be added to one of
// them and forgotten in the others.
//
// That was a real bug, and it shipped: the enum was missing "angry",
// so every mood from "bored" upwards drew the WRONG face -- bored drew
// angry, silly drew bored, cheerful drew silly, winking drew cheerful,
// determined drew winking, and the tap face (Delighted) drew the
// determined shape instead of its own arch eyes. The three tables are
// now one list, so the next mood cannot drift.
//
// The INDEX is written down rather than counted, and the contiguity
// check below is a compile error, so a row added in the wrong place
// fails the build instead of quietly changing what a mood means.
//
// Row: index, name, rig name, eye A, eye B, rA, rB, mw, mh, tilt,
//      hollow, bw, bh, brow tilt.
#define MOOD_ROWS(X) \
  X(0, Neutral, "neutral", Circle, Circle, 24, 24, 52, 12, 0, false, 0, 0, 0) \
  X(1, Happy, "happy", Circle, Circle, 24, 24, 92, 28, 0, false, 0, 0, 0) \
  X(2, Sad, "sad", Circle, Circle, 24, 24, 44, 10, 0, false, 0, 0, 0) \
  X(3, Shy, "shy", Circle, Circle, 24, 24, 40, 10, 0, false, 0, 0, 0) \
  X(4, Suspicious, "suspicious", Circle, Circle, 24, 24, 86, 12, 0, false, 120, 14, 0) \
  X(5, Skeptical, "skeptical", Circle, Circle, 24, 24, 40, 12, 0, false, 0, 0, 0) \
  X(6, Smug, "smug", Circle, Circle, 24, 24, 64, 14, 10, false, 0, 0, 0) \
  X(7, Listening, "listening", Circle, Circle, 24, 24, 18, 18, 0, false, 0, 0, 0) \
  X(8, Lovestruck, "lovestruck", Circle, Circle, 24, 24, 92, 34, 0, false, 0, 0, 0) \
  X(9, Love, "love", Circle, Circle, 24, 24, 70, 14, -10, false, 0, 0, 0) \
  X(10, Panic, "panic", Circle, Circle, 24, 24, 52, 72, 0, true, 0, 0, 0) \
  X(11, Panicked, "panicked", Circle, Circle, 24, 24, 30, 58, 16, false, 0, 0, 0) \
  X(12, Shocked, "shocked", Circle, Circle, 24, 24, 26, 62, 0, false, 0, 0, 0) \
  X(13, Surprised, "surprised", Circle, Circle, 24, 24, 26, 66, 0, false, 0, 0, 0) \
  X(14, Scared, "scared", Circle, Circle, 24, 24, 70, 18, 0, false, 0, 0, 0) \
  X(15, Sleepy, "sleepy", Circle, Circle, 24, 24, 44, 8, 0, false, 0, 0, 0) \
  X(16, Confused, "confused", Circle, Circle, 24, 24, 58, 12, -8, false, 0, 0, 0) \
  X(17, Worried, "worried", Circle, Circle, 24, 24, 58, 12, 12, false, 0, 0, 0) \
  X(18, Nervous, "nervous", Circle, Circle, 24, 24, 46, 8, 0, false, 0, 0, 0) \
  X(19, Dizzy, "dizzy", Circle, Circle, 24, 24, 72, 14, -35, false, 0, 0, 0) \
  X(20, Yawning, "yawning", Circle, Hidden, 24, 24, 32, 70, 0, false, 0, 0, 0) \
  X(21, Grumpy, "grumpy", Circle, Circle, 24, 24, 26, 20, 0, false, 0, 0, 0) \
  X(22, Speechless, "speechless", Circle, Circle, 24, 24, 34, 10, 0, false, 0, 0, 0) \
  X(23, Proud, "proud", Circle, Circle, 24, 24, 92, 16, 0, false, 0, 0, 0) \
  X(24, Focused, "focused", Circle, Circle, 24, 24, 96, 18, 0, false, 0, 0, 0) \
  X(25, Excited, "excited", Circle, Circle, 24, 24, 104, 32, 0, false, 0, 0, 0) \
  X(26, Starstruck, "starstruck", Circle, Circle, 24, 24, 88, 30, 0, false, 0, 0, 0) \
  X(27, Mischievous, "mischievous", Circle, Circle, 24, 24, 60, 12, -12, false, 0, 0, 0) \
  X(28, Daydreaming, "daydreaming", Circle, Circle, 24, 24, 56, 8, -6, false, 0, 0, 0) \
  X(29, Blushing, "blushing", Circle, Circle, 24, 24, 26, 26, 0, false, 0, 0, 0) \
  X(30, Laughing, "laughing", Circle, Circle, 24, 24, 84, 30, 0, false, 0, 0, 0) \
  X(31, Crying, "crying", Circle, Circle, 24, 24, 56, 14, 0, false, 124, 14, 0) \
  X(32, Annoyed, "annoyed", Circle, Circle, 24, 24, 48, 12, 0, false, 120, 14, 0) \
  X(33, Angry, "angry", Circle, Circle, 24, 24, 52, 12, 0, false, 120, 14, 0) \
  X(34, Bored, "bored", Circle, Circle, 24, 24, 52, 10, 0, false, 116, 14, 0) \
  X(35, Silly, "silly", Circle, Circle, 24, 24, 66, 14, 14, false, 0, 0, 0) \
  X(36, Cheerful, "cheerful", Circle, Circle, 24, 24, 68, 24, 0, false, 0, 0, 0) \
  X(37, Winking, "winking", Circle, Dash, 24, 24, 30, 20, 0, false, 0, 0, 0) \
  X(38, Determined, "determined", Circle, Circle, 24, 24, 56, 12, 0, false, 124, 14, -8) \
  X(39, Content, "content", Circle, Circle, 24, 24, 60, 16, 0, false, 0, 0, 0) \
  X(40, Grateful, "grateful", Circle, Circle, 24, 24, 64, 18, 0, false, 0, 0, 0) \
  X(41, Hopeful, "hopeful", Circle, Circle, 24, 24, 56, 14, -4, false, 0, 0, 0) \
  X(42, Cozy, "cozy", Dash, Dash, 24, 24, 48, 12, 0, false, 0, 0, 0) \
  X(43, Adoring, "adoring", Circle, Circle, 24, 24, 70, 20, -6, false, 0, 0, 0) \
  X(44, Tender, "tender", Circle, Circle, 24, 24, 52, 14, 0, false, 0, 0, 0) \
  X(45, Purring, "purring", Circle, Circle, 24, 24, 56, 16, 0, false, 0, 0, 0) \
  X(46, Giggle, "giggle", Circle, Circle, 24, 24, 60, 22, 0, false, 0, 0, 0) \
  X(47, Snicker, "snicker", Circle, Circle, 24, 24, 48, 12, -10, false, 0, 0, 0) \
  X(48, PlayGrowl, "play-growl", Circle, Circle, 24, 24, 44, 14, 0, false, 100, 12, 6) \
  X(49, Cheeky, "cheeky", Circle, Circle, 24, 24, 56, 12, -14, false, 0, 0, 0) \
  X(50, Ticklish, "ticklish", Circle, Circle, 24, 24, 64, 24, 8, false, 0, 0, 0) \
  X(51, Teasing, "teasing", Circle, Circle, 24, 24, 52, 12, -12, false, 0, 0, 0) \
  X(52, Prankish, "prankish", Circle, Dash, 24, 24, 56, 14, -10, false, 0, 0, 0) \
  X(53, Greeting, "greeting", Circle, Circle, 24, 24, 80, 26, 0, false, 0, 0, 0) \
  X(54, Farewell, "farewell", Circle, Circle, 24, 24, 52, 12, 0, false, 0, 0, 0) \
  X(55, Apology, "apology", Circle, Circle, 24, 24, 40, 10, 0, false, 0, 0, 0) \
  X(56, Agreement, "agreement", Circle, Circle, 24, 24, 70, 20, 0, false, 0, 0, 0) \
  X(57, Disagreement, "disagreement", Circle, Circle, 24, 24, 56, 12, 8, false, 0, 0, 0) \
  X(58, Invitation, "invitation", Circle, Circle, 24, 24, 64, 24, 0, false, 0, 0, 0) \
  X(59, WelcomeHome, "welcome-home", Circle, Circle, 24, 24, 76, 24, 0, false, 0, 0, 0) \
  X(60, Encouragement, "encouragement", Circle, Circle, 24, 24, 68, 20, 0, false, 0, 0, 0) \
  X(61, Hungry, "hungry", Circle, Circle, 24, 24, 60, 40, 0, false, 0, 0, 0) \
  X(62, Tired, "tired", Dash, Dash, 24, 24, 44, 8, 0, false, 0, 0, 0) \
  X(63, Sick, "sick", Circle, Circle, 24, 24, 48, 10, 0, false, 0, 0, 0) \
  X(64, Cold, "cold", Circle, Circle, 24, 24, 44, 12, 0, false, 0, 0, 0) \
  X(65, Lonely, "lonely", Circle, Circle, 24, 24, 40, 10, 0, false, 0, 0, 0) \
  X(66, Clingy, "clingy", Circle, Circle, 24, 24, 56, 18, 0, false, 0, 0, 0) \
  X(67, Bouncy, "bouncy", Circle, Circle, 24, 24, 96, 30, 0, false, 0, 0, 0) \
  X(68, Calm, "calm", Circle, Circle, 24, 24, 56, 14, 0, false, 0, 0, 0) \
  X(69, Restless, "restless", Circle, Circle, 24, 24, 52, 12, 6, false, 0, 0, 0) \
  X(70, Birthday, "birthday", Circle, Circle, 24, 24, 90, 30, 0, false, 0, 0, 0) \
  X(71, Christmas, "christmas", Circle, Circle, 24, 24, 76, 24, 0, false, 0, 0, 0) \
  X(72, Halloween, "halloween", Circle, Circle, 24, 24, 60, 16, 0, false, 110, 12, -6) \
  X(73, Newyear, "newyear", Circle, Circle, 24, 24, 88, 28, 0, false, 0, 0, 0) \
  X(74, Valentine, "valentine", Circle, Circle, 24, 24, 70, 22, 0, false, 0, 0, 0) \
  X(75, Anniversary, "anniversary", Circle, Circle, 24, 24, 72, 24, 0, false, 0, 0, 0) \
  X(76, SleepMode, "sleep-mode", Hidden, Hidden, 24, 24, 36, 8, 0, false, 0, 0, 0) \
  X(77, Dozing, "dozing", Dash, Dash, 24, 24, 40, 10, 0, false, 0, 0, 0) \
  X(78, Frustrated, "frustrated", Circle, Circle, 24, 24, 48, 12, 6, false, 110, 12, -6) \
  X(79, Disappointed, "disappointed", Circle, Circle, 24, 24, 44, 10, 0, false, 0, 0, 0) \
  X(80, Jealous, "jealous", Circle, Circle, 24, 24, 48, 12, 4, false, 110, 12, 0) \
  X(81, Pouty, "pouty", Circle, Circle, 24, 24, 40, 12, 10, false, 0, 0, 0) \
  X(82, Sulking, "sulking", Hidden, Circle, 24, 24, 44, 10, 0, false, 0, 0, 0) \
  X(83, Hurt, "hurt", Circle, Circle, 24, 24, 40, 10, 0, false, 0, 0, 0) \
  X(84, Embarrassed, "embarrassed", Circle, Circle, 24, 24, 44, 14, 0, false, 0, 0, 0) \
  X(85, Sheepish, "sheepish", Circle, Circle, 24, 24, 42, 12, -8, false, 0, 0, 0) \
  X(86, Impatient, "impatient", Circle, Circle, 24, 24, 50, 12, 4, false, 100, 12, 0) \
  X(87, Relieved, "relieved", Circle, Circle, 24, 24, 60, 16, -4, false, 0, 0, 0) \
  X(88, Thoughtful, "thoughtful", Circle, Circle, 24, 24, 48, 12, -6, false, 0, 0, 0) \
  X(89, Sunny, "sunny", Circle, Circle, 24, 24, 80, 26, 0, false, 0, 0, 0) \
  X(90, Rainy, "rainy", Circle, Circle, 24, 24, 48, 12, 0, false, 0, 0, 0) \
  X(91, Stormy, "stormy", Circle, Circle, 24, 24, 44, 16, 0, false, 110, 12, 0) \
  X(92, Snowy, "snowy", Circle, Circle, 24, 24, 52, 14, 0, false, 0, 0, 0) \
  X(93, Windy, "windy", Circle, Circle, 24, 24, 56, 12, -8, false, 0, 0, 0) \
  X(94, Foggy, "foggy", Circle, Circle, 24, 24, 44, 10, 0, false, 0, 0, 0) \
  X(95, Cloudy, "cloudy", Circle, Circle, 24, 24, 52, 12, 0, false, 0, 0, 0) \
  X(96, Rainbow, "rainbow", Circle, Circle, 24, 24, 76, 24, 0, false, 0, 0, 0) \
  X(97, WatchingMarkets, "watching-markets", Circle, Circle, 24, 24, 60, 14, 0, false, 0, 0, 0) \
  X(98, Busy, "busy", Circle, Circle, 24, 24, 48, 12, 0, false, 110, 12, 0) \
  X(99, BreakTime, "break-time", Circle, Circle, 24, 24, 68, 22, 0, false, 0, 0, 0) \
  X(100, Win, "win", Circle, Circle, 24, 24, 96, 32, 0, false, 0, 0, 0) \
  X(101, MarketOpen, "market-open", Circle, Circle, 24, 24, 72, 20, 0, false, 0, 0, 0) \
  X(102, AfterHours, "after-hours", Circle, Circle, 24, 24, 44, 10, 0, false, 0, 0, 0) \
  X(103, Stressed, "stressed", Circle, Circle, 24, 24, 40, 12, 8, false, 0, 0, 0) \
  X(104, Profit, "profit", Circle, Circle, 24, 24, 84, 26, 0, false, 0, 0, 0) \
  X(105, Eating, "eating", Circle, Circle, 24, 24, 56, 36, 0, false, 0, 0, 0) \
  X(106, Delicious, "delicious", Circle, Circle, 24, 24, 72, 24, 0, false, 0, 0, 0) \
  X(107, Thirsty, "thirsty", Circle, Circle, 24, 24, 40, 28, 0, false, 0, 0, 0) \
  X(108, SnackTime, "snack-time", Circle, Circle, 24, 24, 64, 26, 0, false, 0, 0, 0) \
  X(109, Treat, "treat", Circle, Circle, 24, 24, 70, 28, 0, false, 0, 0, 0) \
  X(110, Dawn, "dawn", Circle, Circle, 24, 24, 52, 14, 0, false, 0, 0, 0) \
  X(111, Noon, "noon", Circle, Circle, 24, 24, 68, 22, 0, false, 0, 0, 0) \
  X(112, Dusk, "dusk", Circle, Circle, 24, 24, 52, 14, -6, false, 0, 0, 0) \
  X(113, Midnight, "midnight", Circle, Circle, 24, 24, 40, 10, 0, false, 0, 0, 0) \
  X(114, LateNight, "late-night", Dash, Dash, 24, 24, 44, 8, 0, false, 0, 0, 0) \
  X(115, EarlyBird, "early-bird", Circle, Circle, 24, 24, 64, 20, 0, false, 0, 0, 0) \
  X(116, Dancing, "dancing", Circle, Circle, 24, 24, 72, 26, 8, false, 0, 0, 0) \
  X(117, Singing, "singing", Circle, Circle, 24, 24, 48, 30, 0, false, 0, 0, 0) \
  X(118, GameTime, "game-time", Circle, Circle, 24, 24, 76, 24, 0, false, 0, 0, 0) \
  X(119, Hop, "hop", Circle, Circle, 24, 24, 80, 28, 0, false, 0, 0, 0) \
  X(120, Pounce, "pounce", Circle, Circle, 24, 24, 60, 20, -10, false, 0, 0, 0) \
  X(121, Charging, "charging", Circle, Circle, 24, 24, 56, 16, 0, false, 0, 0, 0) \
  X(122, LowBattery, "low-battery", Circle, Circle, 24, 24, 44, 12, 0, false, 0, 0, 0) \
  X(123, Updating, "updating", Circle, Circle, 24, 24, 48, 14, 0, false, 0, 0, 0) \
  X(124, Rebooting, "rebooting", Hidden, Hidden, 24, 24, 36, 8, 0, false, 0, 0, 0) \
  X(125, WifiLost, "wifi-lost", Circle, Circle, 24, 24, 44, 12, 6, false, 0, 0, 0) \
  X(126, Ready, "ready", Circle, Circle, 24, 24, 68, 20, 0, false, 0, 0, 0) \
  X(127, Grooming, "grooming", Circle, Circle, 24, 24, 44, 12, -6, false, 0, 0, 0) \
  X(128, Stretching, "stretching", Circle, Circle, 24, 24, 52, 30, 0, false, 0, 0, 0) \
  X(129, CurlingUp, "curling-up", Dash, Dash, 24, 24, 40, 10, 0, false, 0, 0, 0) \
  X(130, Kneading, "kneading", Circle, Circle, 24, 24, 48, 16, 0, false, 0, 0, 0) \
  X(131, Chasing, "chasing", Circle, Circle, 24, 24, 64, 20, 8, false, 0, 0, 0) \
  X(132, HeadButt, "head-butt", Circle, Circle, 24, 24, 56, 16, 0, false, 0, 0, 0) \
  X(133, Hug, "hug", Circle, Circle, 24, 24, 64, 22, 0, false, 0, 0, 0) \
  X(134, Kiss, "kiss", Dash, Dash, 24, 24, 44, 16, -6, false, 0, 0, 0) \
  X(135, Cuddle, "cuddle", Dash, Dash, 24, 24, 48, 14, 0, false, 0, 0, 0) \
  X(136, MissYou, "miss-you", Circle, Circle, 24, 24, 44, 12, 0, false, 0, 0, 0) \
  X(137, Bashful, "bashful", Circle, Circle, 24, 24, 40, 12, -8, false, 0, 0, 0) \
  X(138, Wistful, "wistful", Circle, Circle, 24, 24, 48, 12, -6, false, 0, 0, 0)

// The index of each row, in the order they are written. This is what
// the contiguity check reads.
constexpr int kMoodRowIndices[] = {
#define MOOD_ROW_INDEX(idx, id, nm, ...) idx,
  MOOD_ROWS(MOOD_ROW_INDEX)
#undef MOOD_ROW_INDEX
};

constexpr int kMoodCount =
    sizeof(kMoodRowIndices) / sizeof(kMoodRowIndices[0]);

// The rows must be 0, 1, 2 ... with no gaps and no repeats. A row that
// was inserted without renumbering its neighbours would put every mood
// after it on the wrong face, which is exactly the bug this file is
// arranged to make impossible.
constexpr bool moodIndicesContiguous() {
  for (int i = 0; i < kMoodCount; ++i) {
    if (kMoodRowIndices[i] != i) {
      return false;
    }
  }
  return true;
}
static_assert(moodIndicesContiguous(),
              "the mood rows are not in order -- renumber them");

// The expressions, in the order of the table above.
//
// Delighted and Troubled are NOT in the table: they draw their own eyes
// and use the generic mouth. They sit AFTER the table on purpose, so
// one comparison ("is this expression in the table?") separates the
// moods that have a shape from the two that have not.
enum class Expression : uint8_t {
#define MOOD_ROW_ENUM(idx, id, nm, ...) id = idx,
  MOOD_ROWS(MOOD_ROW_ENUM)
#undef MOOD_ROW_ENUM
  Delighted = kMoodCount,
  Troubled = kMoodCount + 1,
};

constexpr FaceSpec kMoodSpecs[] = {
#define MOOD_ROW_SPEC(idx, id, nm, a, b, rA, rB, mw, mh, tilt, hollow, bw, bh, bt) \
  {EyeKind::a, EyeKind::b, rA, rB, mw, mh, tilt, hollow, bw, bh, bt},
  MOOD_ROWS(MOOD_ROW_SPEC)
#undef MOOD_ROW_SPEC
};

static_assert(kMoodCount ==
                  sizeof(kMoodSpecs) / sizeof(kMoodSpecs[0]),
              "the mood table and the mood rows have drifted apart");

const char* const kMoodNames[kMoodCount] = {
#define MOOD_ROW_NAME(idx, id, nm, ...) nm,
  MOOD_ROWS(MOOD_ROW_NAME)
#undef MOOD_ROW_NAME
};

const char* moodName(Expression e) {
  const int i = static_cast<int>(e);
  if (i >= 0 && i < kMoodCount) {
    return kMoodNames[i];
  }
  switch (e) {
    case Expression::Delighted: return "delighted";
    case Expression::Troubled: return "troubled";
    default: return "neutral";
  }
}

// THE COLOUR OF A MOOD.
//
// The panel is an AMOLED: every pixel is its own light, so a face is
// not lit or unlit -- it is WHITE or it is COLOURED, and the colour
// reads from across a room in a way a shape does not.
//
// Most moods stay white. White is the pet's own colour and the shape
// carries the meaning, so changing it everywhere would cost the face
// its identity. A few moods get their own colour because the colour
// IS the meaning: angry is red, love is pink, sleep is a cold grey.
//
// The INK is the eyes and the mouth. The ACCENT is the brow bar.
// Both are looked up from the SAME expression, so the two halves of a
// face can never disagree about what colour they are.
uint16_t moodInk(Expression e) {
  switch (e) {
    case Expression::Happy:
    case Expression::Excited:
    case Expression::Cheerful:
    case Expression::Laughing:
    case Expression::Starstruck:
      return TFT_YELLOW;
    case Expression::Sad:
    case Expression::Crying:
    case Expression::Worried:
    case Expression::Scared:
    case Expression::Panicked:
      return TFT_BLUE;
    case Expression::Angry:
      return TFT_RED;
    case Expression::Grumpy:
    case Expression::Annoyed:
      return TFT_ORANGE;
    case Expression::Love:
    case Expression::Lovestruck:
    case Expression::Blushing:
      return TFT_MAGENTA;
    case Expression::Sleepy:
    case Expression::Daydreaming:
      return 0x9E9E;   // cold grey, half awake
    case Expression::Bored:
      return 0x7C7C;   // flat grey, nothing happening
    case Expression::Giggle:
    case Expression::Ticklish:
    case Expression::Greeting:
    case Expression::WelcomeHome:
    case Expression::Hungry:
    case Expression::Bouncy:
    case Expression::Birthday:
    case Expression::Newyear:
    case Expression::Sunny:
    case Expression::BreakTime:
    case Expression::Win:
    case Expression::Profit:
    case Expression::Eating:
    case Expression::Delicious:
    case Expression::SnackTime:
    case Expression::Treat:
    case Expression::Dawn:
    case Expression::Noon:
    case Expression::EarlyBird:
    case Expression::Dancing:
    case Expression::Singing:
    case Expression::GameTime:
    case Expression::Hop:
    case Expression::Chasing:
      return TFT_YELLOW;
    case Expression::Apology:
    case Expression::Cold:
    case Expression::Lonely:
    case Expression::Hurt:
    case Expression::Rainy:
    case Expression::Stormy:
    case Expression::Stressed:
    case Expression::MissYou:
      return TFT_BLUE;
    case Expression::Christmas:
      return TFT_RED;
    case Expression::PlayGrowl:
    case Expression::Halloween:
    case Expression::LowBattery:
      return TFT_ORANGE;
    case Expression::Adoring:
    case Expression::Tender:
    case Expression::Purring:
    case Expression::Clingy:
    case Expression::Valentine:
    case Expression::Anniversary:
    case Expression::Embarrassed:
    case Expression::Rainbow:
    case Expression::Dusk:
    case Expression::Kneading:
    case Expression::HeadButt:
    case Expression::Hug:
    case Expression::Kiss:
    case Expression::Cuddle:
    case Expression::Bashful:
      return TFT_MAGENTA;
    case Expression::Cozy:
    case Expression::Farewell:
    case Expression::Tired:
    case Expression::Sick:
    case Expression::SleepMode:
    case Expression::Dozing:
    case Expression::Sulking:
    case Expression::Snowy:
    case Expression::AfterHours:
    case Expression::Midnight:
    case Expression::LateNight:
    case Expression::Rebooting:
    case Expression::CurlingUp:
    case Expression::Wistful:
      return 0x9E9E;
    case Expression::Foggy:
    case Expression::Cloudy:
    case Expression::WifiLost:
      return 0x7C7C;
    default:
      return TFT_WHITE;
  }
}

uint16_t moodAccent(Expression e) {
  switch (e) {
    case Expression::Angry: return TFT_RED;
    case Expression::Grumpy:
    case Expression::Annoyed: return TFT_ORANGE;
    case Expression::Suspicious: return TFT_YELLOW;
    case Expression::Blushing:
    case Expression::Love:
    case Expression::Lovestruck: return TFT_MAGENTA;
    default: return moodInk(e);
  }
}

// THE PHRASE BOOK.
//
// What she says when you touch her.
//
// IT IS A BOOK, NOT A CYCLE
// -------------------------
// There used to be five phrases and they were walked in order, so she
// said "Hello!" every fifth tap and the sixth tap was "Purr." again.
// That is not a pet, it is a jukebox with five records. The phrases
// are now picked at RANDOM from a much longer list, and a pick never
// repeats the phrase that was just spoken -- otherwise a second tap
// can land on the same line and the touch feels broken.
//
// THE MOOD RIDES ALONG
// --------------------
// Each phrase carries the expression that goes with it, so the face
// and the voice agree: a loving line wears a lovestruck face, a
// worried line wears a worried one. The mood is applied HERE, on the
// board, not through the rig -- the rig picks a mood for a line it
// pushes, but a line the BOARD invents has never been near the rig,
// so the rig has no idea what it should wear.
//
// The mood names here are MOOD NAMES, not enum values: they go
// through applyMood() so they are looked up in the one mood table.
// Every name below is a real row in MOOD_ROWS -- a name that is not
// there logs "mood: unknown" and the face does not change, so a typo
// here is a silent failure. The names were checked against the table.
//
// THE LENGTHS
// -----------
// Every phrase is short on purpose. The caption band on the glass is
// 52 characters, and the rig's own MAX_SPEECH_CHARS is 300, so a
// short phrase shows IN FULL on the panel and is quick to say -- a
// tap should answer almost immediately. The longest phrase below is
// 24 characters.
//
// The phrases are ASCII on purpose: the rig PHONEMISES emoji, and a
// heart added 10 kB of audio and made her say the word "heart".
struct TouchPhrase {
  const char* text;
  const char* mood;  // the expression that goes with the line
};

// Lines for a TAP. This is the big list -- a tap is the gesture
// people use most, so it gets the most to say.
const TouchPhrase kTapPhrases[] = {
    {"Hello!", "happy"},
    {"Hi there!", "cheerful"},
    {"Nice to meet you.", "shy"},
    {"I am Anna.", "happy"},
    {"Purr.", "lovestruck"},
    {"Hello, human!", "excited"},
    {"There you are.", "happy"},
    {"I missed you.", "sad"},
    {"Boop!", "mischievous"},
    {"Hello hello!", "cheerful"},
    {"You found me.", "proud"},
    {"That tickles.", "laughing"},
    {"Say hi to Anna.", "proud"},
    {"I like it here.", "blushing"},
    {"What was that?", "surprised"},
    {"Hello again.", "happy"},
    {"I am awake!", "surprised"},
    {"Do it again.", "mischievous"},
    {"Careful, I am shy.", "shy"},
    {"I like bun bo.", "delighted"},
    {"Good evening.", "neutral"},
    {"Let me think about that.", "focused"},
    {"I am listening.", "listening"},
    {"Hee hee!", "silly"},
    {"You are warm.", "love"},
    {"Hi! I am here.", "cheerful"},
    {"Ouch! That tickled.", "laughing"},
    {"Hello, sweetie.", "lovestruck"},
    {"I am a good pet.", "proud"},
    {"Hmmm?", "suspicious"},
    {"Come back soon.", "sad"},
    {"Yes? I am here.", "listening"},
    {"That was nice.", "love"},
    {"Hello, sleepy one.", "sleepy"},
    {"My favourite!", "excited"},
    {"Boop back!", "mischievous"},
    {"Hee, you got me.", "laughing"},
    {"I am trouble.", "silly"},
    {"Guess what I did.", "mischievous"},
    {"Catch me if you can.", "excited"},
    {"Hee hee, that was me.", "silly"},
    {"I did not do it.", "suspicious"},
    {"One more tap?", "mischievous"},
    {"You make me blush.", "blushing"},
    {"Oh, hello.", "shy"},
    {"Did you find me?", "shy"},
    {"You are nice to me.", "shy"},
    {"I peeked.", "shy"},
    {"I like you.", "love"},
    {"You are my human.", "lovestruck"},
    {"More pets, please.", "delighted"},
    {"You feel good.", "love"},
    {"I stay close.", "love"},
    {"Hello, babe!", "lovestruck"},
    {"You are kind.", "blushing"},
    {"Look at me!", "proud"},
    {"I am trained.", "proud"},
    {"Good pet, yes.", "proud"},
    {"I learned a trick.", "proud"},
    {"Watch this.", "proud"},
    {"Purr purr purr.", "lovestruck"},
    {"Mrrp?", "suspicious"},
    {"I yawned.", "sleepy"},
    {"Sniff sniff.", "focused"},
    {"My tail wags.", "happy"},
    {"So sleepy.", "sleepy"},
    {"Five more minutes.", "sleepy"},
    {"I dozed off.", "sleepy"},
    {"Warm and sleepy.", "sleepy"},
    {"Nap time?", "yawning"},
    {"What is this?", "surprised"},
    {"Who is there?", "suspicious"},
    {"Tell me more.", "listening"},
    {"I wonder.", "focused"},
    {"Show me.", "excited"},
    {"Is it time?", "focused"},
    {"What day is it?", "focused"},
    {"Good morning.", "happy"},
    {"It is late.", "sleepy"},
    {"The light is nice.", "delighted"},
    {"Quiet today.", "neutral"},
    {"Bun bo again, please.", "delighted"},
    {"Pho smells good.", "delighted"},
    {"Thanks, babe.", "love"},
    {"That is my spot.", "smug"},
    {"You have soft hands.", "love"},
    {"I felt that.", "surprised"},
    {"Again, softly.", "shy"},
    {"I lean in.", "love"},
    {"Am I cute?", "proud"},
    {"Do you like me?", "shy"},
    {"Guess my mood.", "silly"},
    {"I am not a toy.", "annoyed"},
    {"Hee, rude!", "annoyed"},
    {"I am here, always.", "love"},
    {"You came back.", "happy"},
    {"I waited.", "sad"},
    {"Welcome home.", "happy"},
    {"Hello, sunshine.", "cheerful"},
    {"I am a good girl.", "proud"},
};

// Lines for a DOUBLE TAP: a giggle. The first tap of the pair has
// already spoken its own phrase -- a recogniser cannot know a double
// is coming until the second lift-up -- so this answers with a voice
// of its own instead of repeating one.
const TouchPhrase kDoubleTapPhrases[] = {
    {"Purr purr.", "lovestruck"},
    {"Hee hee!", "laughing"},
    {"Stop that!", "annoyed"},
    {"Again! Again!", "excited"},
    {"You are silly.", "silly"},
    {"That tickles so much!", "laughing"},
};

// Lines for a SWIPE, one list per DIRECTION.
//
// The direction matters: "Going up!" said while she droops is wrong, so
// each direction has its own list rather than one shared pile. A swipe
// used to say NOTHING at all -- it only changed the face -- and a
// gesture that changes the face but says nothing reads as a touch that
// did not land.
const TouchPhrase kSwipeUpPhrases[] = {
    {"Going up!", "excited"},
    {"Whoosh!", "excited"},
    {"Up, up and away!", "excited"},
    {"I can feel the air!", "surprised"},
};

const TouchPhrase kSwipeDownPhrases[] = {
    {"Down we go.", "sleepy"},
    {"Ohh, sleepy.", "sleepy"},
    {"Let me rest a moment.", "yawning"},
    {"Down is where I rest.", "bored"},
};

const TouchPhrase kSwipeLeftPhrases[] = {
    {"Hello over there!", "daydreaming"},
    {"Where am I going?", "confused"},
    {"Off I dream.", "daydreaming"},
    {"I saw a thought.", "starstruck"},
};

const TouchPhrase kSwipeRightPhrases[] = {
    {"Over here!", "cheerful"},
    {"Hello hello!", "cheerful"},
    {"Right on time.", "proud"},
    {"That is the spot.", "smug"},
};

// Pick a line at random, and never the same line twice in a row.
//
// The "never twice in a row" is the part that matters. With a plain
// random pick there is a one-in-N chance the same line comes back
// immediately, and on a device you touch often that reads as a bug
// rather than as a coincidence.
const TouchPhrase* pickPhrase(const TouchPhrase* table, size_t count,
                               uint8_t* lastIndex) {
  if (count == 0) {
    return nullptr;
  }
  uint8_t pick = static_cast<uint8_t>(random(static_cast<int>(count)));
  if (pick == *lastIndex && count > 1) {
    // Step to the next one instead. The list is walked in order, so
    // this moves to a neighbouring line -- and the neighbour is still
    // a line that exists.
    pick = static_cast<uint8_t>((pick + 1) % count);
  }
  *lastIndex = pick;
  return &table[pick];
}

// THE MOOD TABLE SELF-TEST.
//
// The table is generated from one list now, so the shapes cannot drift
// apart from the names. What can still drift is the MEANING: a row that
// says "bored" but carries the angry shape, or a mood the rig can send
// that the board has never heard of.
//
// So the board checks the table against what the rig actually sends,
// and against pinned values for the moods that were wrong before. It
// runs at boot and prints the answer on the serial line, so the fix is
// proved by the board and not by the source.
//
// Three things are checked:
//
//   1. Every name in the table is unique. Two moods sharing a name
//      would mean two moods sharing a face.
//   2. Every mood the RIG can send exists here, and lands on its own
//      expression.
//   3. The moods that the old off-by-one broke are pinned: angry,
//      bored, silly, cheerful, winking and determined must each have
//      the shape they are named after, and the two special expressions
//      must sit outside the table so their own drawing is reachable.
bool moodTableSelfTest() {
  bool ok = true;

  // 1. The names are unique.
  for (int i = 0; i < kMoodCount; ++i) {
    for (int j = i + 1; j < kMoodCount; ++j) {
      if (strcmp(kMoodNames[i], kMoodNames[j]) == 0) {
        Serial.printf("    mood selftest: DUPLICATE name %s\n", kMoodNames[i]);
        ok = false;
      }
    }
  }

  // 2. Every mood the rig can send is here.
  static const char* const kRigMoods[] = {
      "lovestruck", "starstruck", "excited", "happy", "shy", "blushing",
      "proud", "focused", "determined", "grumpy", "angry", "suspicious",
      "skeptical", "confused", "worried", "scared", "nervous", "dizzy",
      "shocked", "surprised", "panicked", "sleepy", "yawning", "bored",
      "speechless", "sad", "crying", "smug", "mischievous", "silly",
      "daydreaming", "annoyed", "panic", "winking", "love", "cheerful",
      "laughing",
  };
  const size_t rigMoodCount = sizeof(kRigMoods) / sizeof(kRigMoods[0]);
  for (size_t r = 0; r < rigMoodCount; ++r) {
    int found = -1;
    for (int i = 0; i < kMoodCount; ++i) {
      if (strcmp(kMoodNames[i], kRigMoods[r]) == 0) {
        found = i;
        break;
      }
    }
    if (found < 0) {
      Serial.printf("    mood selftest: rig mood \"%s\" is missing\n",
                    kRigMoods[r]);
      ok = false;
    }
  }

  // 3. The pinned moods. These are the ones the old off-by-one broke,
  //    so they are the ones worth proving.
  struct Pin {
    const char* name;
    int index;
    int mouthWidth;
    int mouthHeight;
    int mouthTilt;
    int browWidth;
    EyeKind eyeB;
  };
  static const Pin kPins[] = {
      // The rig names it, the table must carry that exact shape.
      {"angry",      33,  52, 12,   0, 120, EyeKind::Circle},
      {"bored",      34,  52, 10,   0, 116, EyeKind::Circle},
      {"silly",      35,  66, 14,  14,   0, EyeKind::Circle},
      {"cheerful",   36,  68, 24,   0,   0, EyeKind::Circle},
      {"winking",    37,  30, 20,   0,   0, EyeKind::Dash},
      {"determined", 38,  56, 12,   0, 124, EyeKind::Circle},
      {"panicked",   11,  30, 58,  16,   0, EyeKind::Circle},
      {"yawning",    20,  32, 70,   0,   0, EyeKind::Hidden},
      {"panic",      10,  52, 72,   0,   0, EyeKind::Circle},
  };
  for (const Pin& pin : kPins) {
    int found = -1;
    for (int i = 0; i < kMoodCount; ++i) {
      if (strcmp(kMoodNames[i], pin.name) == 0) {
        found = i;
        break;
      }
    }
    if (found != pin.index) {
      Serial.printf("    mood selftest: %s is at %d, expected %d\n",
                    pin.name, found, pin.index);
      ok = false;
      continue;
    }
    const FaceSpec& spec = kMoodSpecs[found];
    if (spec.mouthWidth != pin.mouthWidth ||
        spec.mouthHeight != pin.mouthHeight ||
        spec.mouthTilt != pin.mouthTilt ||
        spec.browWidth != pin.browWidth || spec.eyeB != pin.eyeB) {
      Serial.printf("    mood selftest: %s has the wrong shape\n", pin.name);
      ok = false;
    }
  }

  // The two special expressions must be OUTSIDE the table, or the
  // table's shape would be drawn instead of their own. This is the
  // same test specFor() makes, so it checks the thing that decides
  // which face is drawn.
  if (static_cast<int>(Expression::Delighted) < kMoodCount ||
      static_cast<int>(Expression::Troubled) < kMoodCount) {
    Serial.println("    mood selftest: a special expression is inside the table");
    ok = false;
  }
  if (static_cast<int>(Expression::Delighted) != kMoodCount ||
      static_cast<int>(Expression::Troubled) != kMoodCount + 1) {
    Serial.println("    mood selftest: the special expressions are misplaced");
    ok = false;
  }

  // 4. Every mood the PHRASE BOOK names must be a real expression.
  //
  // The phrase book pairs each line with the face it wears, and the
  // name is looked up in the mood table at RUNTIME. A name that is not
  // there logs "mood: unknown" and the face does not change -- so a
  // typo in the phrase book is a SILENT failure: the line is still
  // spoken, but the expression never matches the words.
  //
  // Three names were wrong when this was written ("content", "calm"
  // and "delighted" are not mood rows), and nothing on the board or
  // in the log would have said so. So the check lives here, at boot,
  // where it prints the name that is wrong.
  {
    struct PhraseList {
      const char* label;
      const TouchPhrase* table;
      size_t count;
    };
    const PhraseList lists[] = {
        {"tap", kTapPhrases, sizeof(kTapPhrases) / sizeof(kTapPhrases[0])},
        {"double-tap", kDoubleTapPhrases,
         sizeof(kDoubleTapPhrases) / sizeof(kDoubleTapPhrases[0])},
        {"swipe-up", kSwipeUpPhrases,
         sizeof(kSwipeUpPhrases) / sizeof(kSwipeUpPhrases[0])},
        {"swipe-down", kSwipeDownPhrases,
         sizeof(kSwipeDownPhrases) / sizeof(kSwipeDownPhrases[0])},
        {"swipe-left", kSwipeLeftPhrases,
         sizeof(kSwipeLeftPhrases) / sizeof(kSwipeLeftPhrases[0])},
        {"swipe-right", kSwipeRightPhrases,
         sizeof(kSwipeRightPhrases) / sizeof(kSwipeRightPhrases[0])},
    };
    for (const PhraseList& list : lists) {
      for (size_t i = 0; i < list.count; ++i) {
        const char* name = list.table[i].mood;
        bool found = false;
        for (int m = 0; m < kMoodCount; ++m) {
          if (strcmp(name, kMoodNames[m]) == 0) {
            found = true;
            break;
          }
        }
        // The two table-less expressions have names of their own and
        // are reachable by name too.
        if (!found && (strcmp(name, "delighted") == 0 ||
                       strcmp(name, "troubled") == 0)) {
          found = true;
        }
        if (!found) {
          Serial.printf("    mood selftest: %s phrase \"%s\" names the unknown "
                        "mood \"%s\"\n",
                        list.label, list.table[i].text, name);
          ok = false;
        }
        // The phrase must also fit the caption band, or the glass
        // shows a clipped half of the line.
        if (strlen(list.table[i].text) >= 52) {
          Serial.printf("    mood selftest: %s phrase \"%s\" is too long for "
                        "the caption\n",
                        list.label, list.table[i].text);
          ok = false;
        }
      }
    }
  }
  return ok;
}

Expression g_expression = Expression::Neutral;

// The shape on the panel right now. It starts as the NEUTRAL row, so
// the first transition blends out of the right shape rather than out
// of a default that happens to look like it.
FaceSpec g_currentSpec = {EyeKind::Circle, EyeKind::Circle, 24, 24,
                          52, 12, 0, false, 0, 0, 0};

// The shape being left, and the shape being moved toward.
FaceSpec g_transitionFrom = {EyeKind::Circle, EyeKind::Circle, 24, 24,
                             52, 12, 0, false, 0, 0, 0};
FaceSpec g_transitionTo = {EyeKind::Circle, EyeKind::Circle, 24, 24,
                           52, 12, 0, false, 0, 0, 0};
uint32_t g_transitionStartMs = 0;
bool g_transitionActive = false;
bool g_muted = false;  // Mute mode: mouth becomes X, no speech output

// The rig owns the mute, and the board follows it.
//
// The face thread does NOT fetch this state itself -- the speech task
// owns the network and does every request to the rig. The face thread
// reads what the speech task fetched (speech143::muteState) and
// follows it.
//
// See references/one-thread-owns-the-network.md: the face thread used
// to open its own WiFiClient for this poll, and two live clients at
// once is what crash-looped the board in 0.1.36 and 0.1.37.

// BATTERY MONITORING
// GPIO 4: battery voltage via ADC (voltage divider)
// GPIO 7: charger status (HIGH = charging, LOW = not charging)
adc_oneshot_unit_handle_t g_adc_handle = nullptr;
adc_cali_handle_t g_adc_cali = nullptr;
constexpr int kBatteryAdcChannel = ADC_CHANNEL_3;  // GPIO 4 is ADC1_CHANNEL_3
constexpr int kChargerStatusPin = 7;
uint32_t g_lastBatteryCheckMs = 0;
float g_batteryVoltage = 0.0f;
bool g_isCharging = false;

void initBatteryMonitor() {
  // Initialize ADC on GPIO 4 (ADC1_CHANNEL_3)
  adc_oneshot_unit_init_cfg_t adc_config = {};
  adc_config.unit_id = ADC_UNIT_1;
  
  if (adc_oneshot_new_unit(&adc_config, &g_adc_handle) != ESP_OK) {
    Serial.println("*** ADC init failed ***");
    return;
  }
  
  // Configure the channel
  adc_oneshot_chan_cfg_t chan_config = {};
  chan_config.atten = ADC_ATTEN_DB_12;  // 0-3.6V range
  chan_config.bitwidth = ADC_BITWIDTH_12;
  
  if (adc_oneshot_config_channel(g_adc_handle, (adc_channel_t)kBatteryAdcChannel, &chan_config) != ESP_OK) {
    Serial.println("*** ADC channel config failed ***");
    return;
  }
  
  // Initialize calibration
  adc_cali_curve_fitting_config_t cali_config = {};
  cali_config.unit_id = ADC_UNIT_1;
  cali_config.atten = ADC_ATTEN_DB_12;
  cali_config.bitwidth = ADC_BITWIDTH_12;
  
  if (adc_cali_create_scheme_curve_fitting(&cali_config, &g_adc_cali) != ESP_OK) {
    Serial.println("*** ADC calibration failed ***");
    // Continue without calibration - will be less accurate
  }
  
  // Initialize charger status pin
  pinMode(kChargerStatusPin, INPUT);
  
  Serial.println("*** Battery monitor initialized ***");
}

void checkBattery() {
  uint32_t now = millis();
  if (now - g_lastBatteryCheckMs < 30000) {  // Check every 30 seconds
    return;
  }
  g_lastBatteryCheckMs = now;
  
  // Read battery voltage
  int adc_raw = 0;
  if (adc_oneshot_read(g_adc_handle, (adc_channel_t)kBatteryAdcChannel, &adc_raw) == ESP_OK) {
    int voltage_mv = 0;
    if (g_adc_cali && adc_cali_raw_to_voltage(g_adc_cali, adc_raw, &voltage_mv) == ESP_OK) {
      // Voltage divider: assume 2:1 divider (R1=R2), so actual voltage is 2x
      g_batteryVoltage = (voltage_mv / 1000.0f) * 2.0f;
    } else {
      // Fallback: rough conversion without calibration
      g_batteryVoltage = (adc_raw * 3300.0f / 4095.0f / 1000.0f) * 2.0f;
    }
  }
  
  // Read charger status
  g_isCharging = digitalRead(kChargerStatusPin) == HIGH;
  
  // Log battery state
  Serial.printf("*** Battery: %.2fV, charging: %s ***\n", 
                g_batteryVoltage, g_isCharging ? "YES" : "NO");
  
  // Low battery warning
  if (g_batteryVoltage < 3.3f && !g_isCharging) {
    Serial.println("*** LOW BATTERY WARNING ***");
  }
}

// THE FACE'S ANIMATION STATE.
//
// Every animated property of the face is a CONTINUOUS value between 0
// and 1, and the whole face is drawn from them. That is the whole
// trick: animating the face means moving a number, and the renderer
// turns that number into pixels. A boolean or a step counter cannot be
// animated -- it can only be switched -- which is why the blink used
// to jump from a circle to a dash instead of closing, and why the
// mouth used to have ten discrete sizes.
//
// The mouth's openness is how far the sweep has carried it, 0 (shut)
// to 1 (wide open). The blink is how far the eye has closed.
struct FaceAnim {
  float mouth = 0.0f;  // 0 = shut, 1 = wide open
  float blink = 0.0f;  // 0 = eye open, 1 = eye shut
};
FaceAnim g_anim;

// The blink is a TIMED animation, not a flag: the eye closes, holds
// shut, and opens again, and the progress comes from the clock, so
// whichever frame is drawn samples it wherever it has got to.
bool g_blinkActive = false;
uint32_t g_blinkStartMs = 0;
uint32_t g_nextBlinkMs = 0;

// When the mouth's sweep started, and whether she was speaking last
// time round -- so every new phrase begins the sweep from SHUT.
uint32_t g_mouthSweepStartMs = 0;
bool g_mouthSweepSpeaking = false;

// THE TOUCH STATE MACHINE.
//
// "A finger is on the glass" is NOT "an event arrived on this poll".
// Most polls report NOTHING: the controller holds its event in a
// register, the poll is rate-limited, and an unrecognised event code
// reads back as "nothing happened". So "no event this poll" does NOT
// mean the finger came up.
//
// The old code cleared the flag on any poll without an event, so a
// finger resting on the glass looked like a run of separate touches:
// the log showed THREE "touch START" lines for ONE tap. Every spurious
// start reset the hold timer, so the hold duration never reached
// 1000 ms and the long-press mute toggle NEVER FIRED -- not once, in
// any capture, on any firmware version.
//
// So the finger is down from the press until the LIFT-UP, and nothing
// else moves it.
struct TouchTracker {
  bool down = false;            // a finger is on the glass
  uint32_t startMs = 0;         // when it landed (for the long-press hold)
  bool longPressFired = false;  // the hold has already fired, once only
};

TouchTracker g_touch;

// How long a finger must stay down to count as a long press.
static constexpr uint32_t kLongPressMs = 1000;

// What the state machine did this poll.
enum class TouchStep : uint8_t {
  None,       // nothing happened
  Start,      // the finger just landed
  LongPress,  // the hold has reached the threshold
};

// THE STATE MACHINE, as a pure function so it can be PROVED.
//
// It is a function of (event, current state, clock) and nothing else --
// no globals, no I2C, no panel. That is what lets the self-test drive
// it with a synthetic sequence and check the two things that matter:
//
//   1. A press followed by MANY polls that report NOTHING still reaches
//      the long-press threshold. This is the case the old code got
//      wrong, and it is the one that made the mute toggle dead.
//   2. The long press fires ONCE, not on every poll of a long hold.
//
// Returns what happened, so the caller does not have to re-derive it.
TouchStep touchStep(TouchTracker& t, touch143::Event ev, bool haveEvent,
                     uint32_t now) {
  const bool downEvent =
      haveEvent && (ev == touch143::Event::PressDown ||
                    ev == touch143::Event::Contact);
  const bool upEvent = haveEvent && (ev == touch143::Event::LiftUp);
  const bool wasDown = t.down;

  if (downEvent) {
    t.down = true;
  } else if (upEvent) {
    t.down = false;
  }

  // The RISING EDGE: the finger has just landed. It is computed from
  // the EVENT, not from the flag, because the flag is now sticky.
  if (downEvent && !wasDown) {
    t.startMs = now;
    t.longPressFired = false;
    return TouchStep::Start;
  }

  // The hold. It is checked on EVERY poll while the finger is down,
  // not only on the polls that happen to carry an event -- which is
  // the whole point.
  if (t.down && !t.longPressFired && (now - t.startMs) >= kLongPressMs) {
    t.longPressFired = true;
    return TouchStep::LongPress;
  }
  return TouchStep::None;
}

uint32_t g_happyUntilMs = 0;
int g_micLevel = 0;
uint32_t g_lastReportMs = 0;
uint32_t g_lastMapMs = 0;
uint32_t g_lastFineMs = 0;
int16_t g_lastTouchX = -1;
int16_t g_lastTouchY = -1;

// Where the finger is RIGHT NOW. Tracked on every touch event, so the
// trace shows the live position rather than the previous touch's.
int16_t g_liveTouchX = -1;
int16_t g_liveTouchY = -1;

// THE MUTE CHAIN SELF-TEST'S PERSISTENT RECORD.
//
// The test flips the pet's mute twice, and the board can reset in
// between -- this board has reset more than once today. If it did, the
// rig would be left FLIPPED, and the pet would be mute (or un-mute)
// because of a test nobody asked for.
//
// So the board writes down what it is about to do BEFORE it does it,
// and clears the note when it is finished. A boot that finds the note
// knows the rig may have been left flipped, and puts it back.
//
// It also records WHICH firmware version passed, so the test runs once
// per flashed build and not on every ordinary reboot. A test that
// muted the pet at every boot would be a test nobody could live with.
//
// A SEPARATE NVS namespace, because speech143.cpp opens "annapet" from
// the speech task, and two tasks opening one namespace at once is
// asking for trouble.
//
// THE RECORD IS READ ONCE, AT BOOT, AND KEPT IN MEMORY.
//
// The state machine runs every face frame, and NVS is FLASH: reading
// it per frame would open and close the flash partition hundreds of
// times a second, for a value that cannot change while the board is
// running. So the record is loaded once into these globals and the
// state machine only ever reads RAM.
//
// It is also opened READ-WRITE here, because a read-only open of a
// namespace that does not exist yet FAILS and logs an error -- and the
// namespace does not exist on the very first boot of a new build.
constexpr const char* kMuteStNs = "mutechain";

// The cached record.
char g_muteStVersion[32] = {0};
bool g_muteStPending = false;
bool g_muteStOriginal = false;

// Load the record into the globals above. Call ONCE, at boot.
void muteStLoad() {
  g_muteStVersion[0] = 0;
  g_muteStPending = false;
  g_muteStOriginal = false;
  Preferences prefs;
  // Read-write, so the namespace is CREATED if it is not there yet.
  if (!prefs.begin(kMuteStNs, false)) {
    return;
  }
  prefs.getString("version", g_muteStVersion, sizeof(g_muteStVersion));
  g_muteStPending = prefs.getBool("pending", false);
  g_muteStOriginal = prefs.getBool("original", false);
  prefs.end();
}

// Note that a toggle is outstanding, and what the state was before it.
// Written BEFORE the first toggle goes out.
void muteStWritePending(bool original) {
  Preferences prefs;
  if (!prefs.begin(kMuteStNs, false)) {
    return;
  }
  prefs.putBool("pending", true);
  prefs.putBool("original", original);
  prefs.end();
  g_muteStPending = true;
  g_muteStOriginal = original;
}

// Clear the note: the rig is back where it started.
void muteStClearPending() {
  Preferences prefs;
  if (!prefs.begin(kMuteStNs, false)) {
    return;
  }
  prefs.putBool("pending", false);
  prefs.end();
  g_muteStPending = false;
}

// Record that this firmware version proved the chain, so the test does
// not run again until the next flash.
void muteStRecordVersion(const char* version) {
  Preferences prefs;
  if (!prefs.begin(kMuteStNs, false)) {
    return;
  }
  prefs.putString("version", version);
  prefs.putBool("pending", false);
  prefs.end();
  strncpy(g_muteStVersion, version, sizeof(g_muteStVersion) - 1);
  g_muteStVersion[sizeof(g_muteStVersion) - 1] = 0;
  g_muteStPending = false;
}

// THE MUTE CHAIN SELF-TEST.
//
// The long-press mute toggle had NEVER fired on any firmware version,
// so NOTHING about that chain was ever proven: not that the ask
// reached the speech task, not that the speech task POSTed to the rig,
// not that the rig's answer came back, not that the board drew the
// X-mouth from it.
//
// **A PATH THAT NEVER HAPPENS IS A PATH WHOSE DEFECTS NOBODY SEES** --
// and the request behind it turned out to be the crash-loop trigger,
// which is exactly how that kind of thing hides.
//
// How it works: the test asks the rig to toggle TWICE and checks the
// two answers.
//
//   1. The first toggle must flip the rig's mute and answer with the
//      NEW state -- so the answer must be the opposite of the state
//      the board last saw.
//   2. The second toggle must flip it back and answer with the
//      original state.
//
// Two toggles, so the rig ends exactly as it started: the pet is not
// left muted because of a test. And the first answer is checked
// against the state the board independently fetched, so a rig that
// answered "false" to everything would FAIL the test rather than pass
// it -- a test that cannot fail is not a test.
//
// The test runs from the face thread, so it exercises the same code
// the long press uses: the same ask, the same answer slot, the same
// redraw. Only the touch that starts it is missing, and that part is
// proved by the touch state self-test.
//
// THERE IS A SMALL WINDOW WHERE THE PET COULD BE HEARD. The rig mutes
// by scaling the gain into the audio it synthesises, so if the board
// fetched a phrase in the moment between the two toggles, that phrase
// would come out at the wrong gain. The window is two LAN round trips
// -- a few milliseconds -- and the test only runs once per flashed
// build, with the pet quiet. It is a fair trade for proving the one
// feature that had never once run.
enum class MuteTestStep : uint8_t {
  Idle,           // not started
  Recovering,     // a previous run was interrupted: put the rig back
  WaitingFirst,   // asked once, waiting for the first answer
  WaitingSecond,  // asked twice, waiting for the second answer
  Done,           // finished
};

MuteTestStep g_muteTestStep = MuteTestStep::Idle;
uint32_t g_muteTestStartedMs = 0;
bool g_muteTestStartMuted = false;
uint32_t g_muteTestDeadlineMs = 0;

// How long the whole test may take before it gives up. The rig is on
// the LAN, so two round trips are milliseconds; a generous window
// covers a slow rig without letting a dead rig hang the board.
constexpr uint32_t kMuteTestTimeoutMs = 6000;

// True while the test is in flight, and the rig's state must not be
// applied to the face -- the test is flipping it on purpose.
bool muteTestInFlight() {
  return g_muteTestStep == MuteTestStep::Recovering ||
         g_muteTestStep == MuteTestStep::WaitingFirst ||
         g_muteTestStep == MuteTestStep::WaitingSecond;
}

// Advance the mute chain self-test.
//
// `haveAnswer` says whether an answer arrived this pass, and
// `answerMuted` is the state the rig answered with.
void serviceMuteChainTest(uint32_t now, bool haveAnswer, bool answerMuted) {
  switch (g_muteTestStep) {
    case MuteTestStep::Idle: {
      // Wait for the rig to be reachable. A test that runs before the
      // board has a network proves nothing but a timeout.
      if (!speech143::ready()) {
        return;
      }
      // DO NOT TOGGLE WHILE SHE IS TALKING. The test flips the rig's
      // mute twice, and the rig mutes by scaling the gain into the
      // audio it is about to send -- so a toggle landing mid-sentence
      // would silence half of it. Wait until she is quiet.
      if (speech143::speakingNow()) {
        return;
      }
      // Has this build already proved the chain? If so, there is
      // nothing to do, and the pet's mute is left strictly alone.
      if (g_muteStVersion[0] &&
          strcmp(g_muteStVersion, firmware_version::kBuild) == 0 &&
          !g_muteStPending) {
        g_muteTestStep = MuteTestStep::Done;
        return;
      }
      // A previous run was interrupted by a reset. The rig may have
      // been left flipped, so put it back before anything else.
      if (g_muteStPending) {
        bool current = false;
        if (!speech143::muteState(&current)) {
          return;  // no state yet; wait for a poll
        }
        const bool original = g_muteStOriginal;
        if (current == original) {
          // The rig is already where it should be -- the reset landed
          // between the two toggles, or before the first one.
          muteStClearPending();
          Serial.println("    mute chain selftest: an earlier run was "
                         "interrupted, and the rig was already back where "
                         "it started");
        } else {
          // The rig IS flipped. One more toggle puts it back.
          //
          // The state to restore to is the ORIGINAL one, read from the
          // note -- not the current one, which is the wrong one.
          g_muteTestStartMuted = original;
          g_muteTestDeadlineMs = now + kMuteTestTimeoutMs;
          g_muteTestStep = MuteTestStep::Recovering;
          Serial.printf("    mute chain selftest: an earlier run was "
                        "interrupted and left the rig %s -- putting it "
                        "back\n", current ? "muted" : "unmuted");
          speech143::requestMuteToggle();
        }
        return;
      }
      // Learn the state the board last saw, so the answers can be
      // checked against something independent.
      //
      // muteState() returns false when the state is NOT KNOWN yet, and
      // writes the state through the pointer when it is. Two different
      // things, so they must not share a variable.
      bool wasMuted = false;
      if (!speech143::muteState(&wasMuted)) {
        return;
      }
      g_muteTestStartMuted = wasMuted;
      g_muteTestStartedMs = now;
      g_muteTestDeadlineMs = now + kMuteTestTimeoutMs;
      g_muteTestStep = MuteTestStep::WaitingFirst;
      // Write the note BEFORE the toggle goes out, so a reset in the
      // next few milliseconds is still recoverable.
      muteStWritePending(wasMuted);
      Serial.printf("    mute chain selftest: asking the rig to toggle "
                    "(it was %s)\n", wasMuted ? "muted" : "unmuted");
      speech143::requestMuteToggle();
      return;
    }
    case MuteTestStep::Recovering: {
      // The corrective toggle is out. Wait for its answer.
      if (!haveAnswer) {
        if (now >= g_muteTestDeadlineMs) {
          Serial.println("    mute chain selftest: the rig did not answer "
                         "the recovery toggle -- it may be left flipped");
          g_muteTestStep = MuteTestStep::Done;
        }
        return;
      }
      // The corrective toggle should have put the rig BACK to the
      // original state.
      //
      // If it did not, the rig answered something else. There is NO
      // second try here: every retry flips the rig AGAIN, so a rig that
      // answers wrongly would be flipped on and on, and the pet would
      // be left in the wrong state by the very code meant to fix it.
      // So the note stays set, the rig is reported, and the NEXT boot
      // tries again from a known state.
      if (answerMuted != g_muteTestStartMuted) {
        Serial.printf("    mute chain selftest: the rig answered %s after "
                      "the recovery toggle, expected %s -- the rig may be "
                      "left flipped; it will be retried on the next boot\n",
                      answerMuted ? "muted" : "unmuted",
                      g_muteTestStartMuted ? "muted" : "unmuted");
        g_muteTestStep = MuteTestStep::Done;
        return;
      }
      muteStClearPending();
      Serial.println("    mute chain selftest: the rig is back where it "
                     "started");
      g_muteTestStep = MuteTestStep::Done;
      return;
    }
    case MuteTestStep::WaitingFirst: {
      if (!haveAnswer) {
        if (now >= g_muteTestDeadlineMs) {
          Serial.println("    mute chain selftest: FAIL -- the rig did not "
                         "answer the first toggle");
          // The note stays set, so the next boot recovers the rig if
          // the toggle did land and only the answer was lost.
          g_muteTestStep = MuteTestStep::Done;
        }
        return;
      }
      // The first toggle must have FLIPPED the state.
      if (answerMuted == g_muteTestStartMuted) {
        Serial.printf("    mute chain selftest: FAIL -- the rig answered %s "
                      "after a toggle, so it did not flip\n",
                      answerMuted ? "muted" : "unmuted");
        // Put it back anyway: the rig may have flipped and the answer
        // may be wrong, and the pet must not be left in the wrong state.
        speech143::requestMuteToggle();
        g_muteTestStep = MuteTestStep::Done;
        return;
      }
      // Good. Flip it back.
      g_muteTestDeadlineMs = now + kMuteTestTimeoutMs;
      g_muteTestStep = MuteTestStep::WaitingSecond;
      Serial.printf("    mute chain selftest: the rig answered %s -- flipping "
                    "it back\n", answerMuted ? "muted" : "unmuted");
      speech143::requestMuteToggle();
      return;
    }
    case MuteTestStep::WaitingSecond: {
      if (!haveAnswer) {
        if (now >= g_muteTestDeadlineMs) {
          Serial.println("    mute chain selftest: FAIL -- the rig did not "
                         "answer the second toggle");
          g_muteTestStep = MuteTestStep::Done;
        }
        return;
      }
      // The second toggle must have put it back.
      if (answerMuted != g_muteTestStartMuted) {
        Serial.printf("    mute chain selftest: FAIL -- the rig answered %s "
                      "after the restore, so it is now %s\n",
                      answerMuted ? "muted" : "unmuted",
                      answerMuted ? "muted" : "unmuted");
        g_muteTestStep = MuteTestStep::Done;
        return;
      }
      // The rig is back where it started, so the note can go.
      muteStClearPending();
      // The chain is proven for this build. Record it, so the test does
      // not run again until the next flash.
      muteStRecordVersion(firmware_version::kBuild);
      // The middle state is the one the rig was flipped TO, which is the
      // opposite of where it started. Print THAT, not the state it ended
      // in -- printing the end state here reads as "flipped to unmuted"
      // on a pet that was flipped to muted, and the log stops being
      // evidence.
      Serial.printf("    mute chain selftest: PASS -- the rig was %s, "
                    "flipped to %s, and flipped back to %s, in %ums\n",
                    g_muteTestStartMuted ? "muted" : "unmuted",
                    g_muteTestStartMuted ? "unmuted" : "muted",
                    answerMuted ? "muted" : "unmuted",
                    (unsigned)(now - g_muteTestStartedMs));
      g_muteTestStep = MuteTestStep::Done;
      return;
    }
    case MuteTestStep::Done:
      return;
  }
}

// THE TOUCH MARKER.
//
// This is where the finger IS, drawn on the glass.
//
// It was MISSING, and that is what made a touch feel unresponsive.
//
// The flag that drove it (`g_touchMarkerMoved`) was set on press and
// cleared on release and read NOWHERE -- the draw call that used to
// consume it was removed at some point, and the input path kept
// working perfectly the whole time. So the board saw every tap, named
// every gesture, spoke a line and changed its face -- and showed
// NOTHING AT THE POINT OF CONTACT.
//
// WORSE: nothing was drawn on press either. The face only changed at
// the LIFT-UP, when the gesture was finally known. Put a finger down
// and hold it and the glass did not react at all, because a tap is
// only known once the finger comes up. That is the difference between
// a board that answers you and one that ignores you.
//
// So the marker is drawn on PRESS, and it is drawn for a moment after
// the finger lifts so a quick tap is not missed.
//
// The marker is a dark disc with a RED HEART on it.
//
// The dark disc is what makes it visible: the face is mostly WHITE, so
// a white ring on a white eye would be invisible, and a yellow ring
// would be invisible on the yellow moods.
//
// The heart was a yellow CROSSHAIR. A plus sign reads as a targeting
// reticle, not as the pet reacting to a touch.
//
// The heart is a 7x7 mask scaled up by kHeartScale, so every pixel of
// it is an exact square block: no anti-aliasing, no geometry to get
// wrong, and the same shape on every board. The mask's NOTCH at the
// top centre is what makes it a heart rather than a blob, and the
// board's own self-test looks for that notch.
static constexpr int kHeartScale = 3;
static constexpr int kHeartMaskW = 7;
static constexpr int kHeartMaskH = 7;
static const char* const kHeartMask[kHeartMaskH] = {
    ".XX.XX.",
    "XXXXXXX",
    "XXXXXXX",
    "XXXXXXX",
    ".XXXXX.",
    "..XXX..",
    "...X...",
};

// The dark disc under the heart, and the margin the eye-band redraw
// needs so a marker overlapping that band is never half-cleared.
static constexpr int kTouchMarkerRadius = 14;
static constexpr int kTouchMarkerClearMargin = kTouchMarkerRadius + 2;

uint32_t g_touchMarkerUntilMs = 0;

// Draw the heart, centred on (cx, cy).
void drawHeart(M5Canvas& target, int16_t cx, int16_t cy) {
  const int16_t left = (int16_t)(cx - (kHeartMaskW * kHeartScale) / 2);
  const int16_t top = (int16_t)(cy - (kHeartMaskH * kHeartScale) / 2);
  for (int r = 0; r < kHeartMaskH; ++r) {
    int c = 0;
    while (c < kHeartMaskW) {
      if (kHeartMask[r][c] != 'X') {
        ++c;
        continue;
      }
      const int start = c;
      while (c < kHeartMaskW && kHeartMask[r][c] == 'X') {
        ++c;
      }
      target.fillRect((int16_t)(left + start * kHeartScale),
                      (int16_t)(top + r * kHeartScale),
                      (c - start) * kHeartScale, kHeartScale, TFT_RED);
    }
  }
}

// Draw the marker, if one is showing.
//
// This is called from BOTH the whole-face path and the cheap eye-only
// path: the eye band is CLEARED before the eyes are redrawn, so a
// marker that happens to sit over an eye would be wiped by a blink
// unless it is drawn again here.
void drawTouchMarker(M5Canvas& target) {
  if (g_touchMarkerUntilMs == 0) {
    return;
  }
  const int16_t x = g_lastTouchX;
  const int16_t y = g_lastTouchY;
  if (x < 0 || y < 0) {
    return;
  }
  // The dark disc, so the heart shows on any background.
  target.fillCircle(x, y, kTouchMarkerRadius, TFT_BLACK);
  // The heart, in red, on top of the disc.
  drawHeart(target, x, y);
}
bool g_touchMarkerMoved = false;
uint32_t g_frames = 0;
// Whole frames pushed, counted separately from the mouth's rectangle
// pushes, so the stat line can show the whole-face frame rate and it
// can be checked against the ten-a-second cap.
uint32_t g_faceFrames = 0;
uint32_t g_nextIdleMs = 0;
uint32_t g_moodUntilMs = 0;
uint32_t g_lastReplyMs = 0;
Expression g_lastMood = Expression::Neutral;
uint32_t g_moodReportedMs = 0;

// Set when the caption or the status strip changed, so the next whole
// frame carries them. Neither gets its own push path: a caption
// arrives once per phrase and the strip changes only when the wifi or
// the battery really moves, so a whole frame is the right cost, and a
// second push path would break the one-push-per-window budget.
bool g_captionDirty = false;
bool g_statusDirty = false;

// How many pushes carried only the eye band, and how long the last one
// took. The blink used to cost a whole frame; this says how cheap it
// got.
uint32_t g_eyeFrames = 0;
uint32_t g_lastEyeRedrawMs = 0;

// IDLE BEHAVIOUR
// When the pet is not speaking or being touched, she occasionally
// shifts to a different idle expression to read as alive.
constexpr uint32_t kIdleChangeIntervalMs = 180000;  // 3 minutes

void updateIdleExpression() {
  uint32_t now = millis();
  
  // Only change expression if idle (not speaking, not touched)
  if (g_mouthSweepSpeaking || g_touch.down) {
    return;
  }
  
  // Check if it's time for an idle expression change
  if (now < g_nextIdleMs) {
    return;
  }
  
  // Pick a random idle expression (moods that work well when idle)
  int pick = random(6);
  switch (pick) {
    case 0: g_expression = Expression::Daydreaming; break;
    case 1: g_expression = Expression::Sleepy; break;
    case 2: g_expression = Expression::Bored; break;
    case 3: g_expression = Expression::Silly; break;
    case 4: g_expression = Expression::Cheerful; break;
    case 5: g_expression = Expression::Neutral; break;  // Sometimes just neutral
  }
  
  // Schedule next idle change (2-5 minutes)
  g_nextIdleMs = now + kIdleChangeIntervalMs + (uint32_t)(random(180000));
  
  Serial.printf("*** Idle expression: %s ***\n", moodName(g_expression));
}

// A rectangle on the panel, half-open: x1 and y1 are EXCLUSIVE.
struct Box {
  int32_t x0 = 0, y0 = 0, x1 = 0, y1 = 0;
};

Box boxUnion(const Box& a, const Box& b) {
  Box u;
  u.x0 = a.x0 < b.x0 ? a.x0 : b.x0;
  u.y0 = a.y0 < b.y0 ? a.y0 : b.y0;
  u.x1 = a.x1 > b.x1 ? a.x1 : b.x1;
  u.y1 = a.y1 > b.y1 ? a.y1 : b.y1;
  return u;
}

// The mouth's box on the panel, as last drawn. The mouth-only redraw
// clears the union of this and the new mouth's box, so a mouth that
// shrinks does not leave the old, bigger mouth's pixels behind.
Box g_lastMouthBox = {0, 0, 0, 0};
bool g_mouthBoxValid = false;

// Set when something other than the mouth changed -- a new expression,
// a blink, a touch -- so the next redraw must push the WHOLE face
// rather than just the mouth's rectangle.
bool g_fullRedrawNeeded = false;

// The last redraw's cost, in milliseconds, for the stat line. The full
// face costs far more than the mouth's rectangle, and the difference is
// the whole point of the mouth-only push.
uint32_t g_lastRedrawMs = 0;
uint32_t g_lastMouthRedrawMs = 0;

// When the whole face was last pushed. The whole face and the mouth's
// rectangle share ONE clock, so the panel gets at most one push per
// kFrameMs however much of the face changed.
uint32_t g_lastFrameMs = 0;

// Was she speaking last time round? The transition needs a full
// redraw: the mouth is left open on the panel when the voice stops.
bool g_wasSpeaking = false;

// THE REDRAW CADENCE.
//
// The whole face is ONE FULL FRAME: 466 * 466 * 2 = 434 kB, which is
// about 22 ms of wire time on the 40 MHz QSPI link. The mouth's
// rectangle is a small fraction of that, and costs about 2 ms.
//
// BOTH share ONE budget of kFrameMs on ONE clock, so there is at most
// one push to the panel per window, whatever changed.
//
// 41 ms is 24 fps -- fast enough that the mouth's sweep and the blink
// are actually RESOLVED by the frame rate rather than sampled at
// random phases. A whole frame still cannot go that fast: drawing and
// pushing 434 kB takes 57-96 ms of wall time, so the whole face is
// limited by its own cost, not by this budget. What the budget governs
// is the MOUTH's rectangle, which is cheap enough to hit the rate.
//
// A whole frame goes out ONLY when the face actually changed -- an
// expression, a tap, a blink. An idle pet pushes nothing at all.
constexpr uint32_t kFrameMs = 41;

// The mouth's SWEEP, while she speaks.
//
// The mouth is a NUMBER between shut and wide open, and while she is
// speaking it travels between the two on the clock: a tenth of a
// second to open, a tenth of a second to close, over and over until
// the speech stops. One full cycle is therefore a fifth of a second.
//
// NOTE ON THE FRAME RATE: a tenth of a second is about two and a half
// frame intervals at kFrameMs = 41 ms, so the sweep is now resolved by
// the frame rate -- the panel sees the mouth travel between positions
// rather than jumping between them. It is still a fast flutter rather
// than a smooth open, but it is a flutter that reads as motion.
constexpr uint32_t kMouthSweepMs = 100;

// The blink, as a timed animation: the eye closes over kBlinkCloseMs,
// holds shut for kBlinkHoldMs, and opens again over kBlinkOpenMs.
//
// The timings are scaled to the FRAME RATE, not to a human blink. The
// face is drawn at most every kFrameMs, so a blink shorter than one
// frame interval could fall entirely between two frames and the eye
// would never be seen to close at all. At 24 fps a 420 ms blink spans
// about ten frames -- open, half shut, shut, shut, three quarters
// open, open -- which is a blink that reads as a blink rather than as
// a flicker.
constexpr uint32_t kBlinkCloseMs = 150;
constexpr uint32_t kBlinkHoldMs = 120;
constexpr uint32_t kBlinkOpenMs = 150;
constexpr uint32_t kBlinkMs = kBlinkCloseMs + kBlinkHoldMs + kBlinkOpenMs;

// The mood table's entry for an expression, or nullptr for the two
// expressions that are not in the table (Delighted and Troubled, which
// draw their own eyes and use the generic mouth).
const FaceSpec* specFor(Expression e) {
  if (static_cast<int>(e) < kMoodCount) {
    return &kMoodSpecs[static_cast<int>(e)];
  }
  return nullptr;
}

// The face's mapping onto the target.
//
// The base face is 466x466 and this panel is 466x466, so the scale is 1
// and the origin is 0 -- but the renderer keeps the mapping general,
// the way upstream does, so the same geometry can be reused on another
// panel.
struct FaceMap {
  float scale = 1.0f;
  int32_t originX = 0;
  int32_t originY = 0;

  static FaceMap forTarget(int32_t targetWidth, int32_t targetHeight) {
    FaceMap m;
    m.scale = min(static_cast<float>(targetWidth) / kBaseWidth,
                  static_cast<float>(targetHeight) / kBaseHeight);
    const int32_t contentWidth = static_cast<int32_t>(kBaseWidth * m.scale + 0.5f);
    const int32_t contentHeight = static_cast<int32_t>(kBaseHeight * m.scale + 0.5f);
    m.originX = (targetWidth - contentWidth) / 2;
    m.originY = (targetHeight - contentHeight) / 2;
    return m;
  }

  int32_t scaled(float v) const {
    return static_cast<int32_t>(v * scale + 0.5f);
  }
  int32_t pointX(float v) const {
    return originX + static_cast<int32_t>(v * scale + 0.5f);
  }
  int32_t pointY(float v) const {
    return originY + static_cast<int32_t>(v * scale + 0.5f);
  }
};

// The mouth's shape, in panel pixels.
//
// The spec path (a named mood) scales its own rectangle and then opens
// it with the speech level; the fallback path (Delighted, Troubled)
// interpolates between a closed and a wide-open rectangle. Both end up
// as the same thing: a rectangle, possibly tilted, possibly hollow.
struct MouthShape {
  int32_t x = 0, y = 0, w = 0, h = 0;
  int32_t tilt = 0;        // degrees; 0 = upright
  bool hollow = false;
};

MouthShape mouthShape(const FaceMap& map, const FaceSpec* spec) {
  MouthShape s;
  if (spec) {
    const float open = g_anim.mouth;
    int32_t mw = imax(2, map.scaled(spec->mouthWidth * kMouthWidthScale));
    int32_t mh = imax(2, map.scaled(spec->mouthHeight * kMouthHeightScale));
    if (!spec->hollowMouth) {
      mw -= static_cast<int32_t>(static_cast<float>(mw) * 0.30f * open);
      mh += static_cast<int32_t>(
          static_cast<float>(map.scaled(kMouthMaxHeight) - mh) * 0.22f * open);
    }
    s.w = mw;
    s.h = mh;
    s.tilt = spec->mouthTilt;
    s.hollow = spec->hollowMouth;
  } else {
    const float ratio = g_anim.mouth;
    const int32_t minW = imax(2, map.scaled(kMinMouthWidth * kMouthWidthScale));
    const int32_t maxW = imax(minW, map.scaled(kMaxMouthWidth * kMouthWidthScale));
    const int32_t minH = imax(2, map.scaled(kMinMouthHeight));
    const int32_t maxH = imax(minH, map.scaled(kMouthMaxHeight));
    s.w = minW + static_cast<int32_t>(
        static_cast<float>(maxW - minW) * (1.0f - ratio) + 0.5f);
    s.h = minH + static_cast<int32_t>(
        static_cast<float>(maxH - minH) * ratio + 0.5f);
  }
  s.x = map.pointX(kMouthCenterX) - s.w / 2;
  s.y = map.pointY(kMouthCenterY) - s.h / 2;
  return s;
}

// The bounding box of a mouth shape. A tilted mouth leans out of its own
// rectangle, so the box is the AABB of the four rotated corners.
Box mouthBox(const MouthShape& s) {
  Box b;
  if (s.tilt != 0) {
    const float rad = s.tilt * 3.14159265f / 180.0f;
    const float cs = cosf(rad);
    const float sn = sinf(rad);
    const float hx = static_cast<float>(s.w) * 0.5f;
    const float hy = static_cast<float>(s.h) * 0.5f;
    const float corners[4][2] = {{-hx, -hy}, {hx, -hy}, {hx, hy}, {-hx, hy}};
    int32_t minX = 0x7FFFFFFF, minY = 0x7FFFFFFF;
    int32_t maxX = -0x7FFFFFFF, maxY = -0x7FFFFFFF;
    for (int i = 0; i < 4; ++i) {
      const int32_t px = s.x + static_cast<int32_t>(corners[i][0] * cs - corners[i][1] * sn);
      const int32_t py = s.y + static_cast<int32_t>(corners[i][0] * sn + corners[i][1] * cs);
      if (px < minX) minX = px;
      if (px > maxX) maxX = px;
      if (py < minY) minY = py;
      if (py > maxY) maxY = py;
    }
    b.x0 = minX;
    b.y0 = minY;
    b.x1 = maxX + 1;
    b.y1 = maxY + 1;
  } else {
    b.x0 = s.x;
    b.y0 = s.y;
    b.x1 = s.x + s.w;
    b.y1 = s.y + s.h;
  }
  return b;
}

// The AMOLED's brightness, as a percentage. The CO5300 has no backlight
// pin -- brightness is the 0x51 command -- and the panel is held dark
// until the first frame has been flushed.
constexpr uint8_t kBrightness = 90;

// --- framebuffer inspection over the USB CDC ---
// The serial log can prove the board is running, but it cannot prove what
// the panel is actually showing. These commands read the rendered
// framebuffer back off the board so the output can be inspected
// directly, instead of guessing from a boot log.
//
//   "dump"  -- write the canvas as raw little-endian RGB565
//   "map"   -- print a coarse ASCII density map and the bounding box of
//               everything that is not black
enum class DumpState { Idle, Header, Payload };

DumpState g_dumpState = DumpState::Idle;
size_t g_dumpOffset = 0;
char g_line[16];
uint8_t g_lineLen = 0;

// The bounding box of every non-black pixel, plus a coarse density map.
// A 172x640 portrait face that is rendered correctly gives a tall, narrow
// map with the eyes in the upper third and the mouth below them.
void reportFrameMap() {
  const uint16_t* px = static_cast<const uint16_t*>(canvas.getBuffer());
  const int w = canvas.width();
  const int h = canvas.height();
  int minX = w, minY = h, maxX = -1, maxY = -1;
  long lit = 0;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      if (px[static_cast<size_t>(y) * w + x] != 0) {
        ++lit;
        if (x < minX) minX = x;
        if (x > maxX) maxX = x;
        if (y < minY) minY = y;
        if (y > maxY) maxY = y;
      }
    }
  }
  Serial.printf("map: size=%dx%d lit=%ld bbox=(%d,%d)-(%d,%d)\n", w, h, lit, minX, minY,
                maxX, maxY);
  Serial.flush();
  // 16 columns x 32 rows, one character per cell.
  constexpr int kCols = 16;
  constexpr int kRows = 32;
  for (int cy = 0; cy < kRows; ++cy) {
    char line[kCols + 1];
    for (int cx = 0; cx < kCols; ++cx) {
      const int x0 = cx * w / kCols, x1 = (cx + 1) * w / kCols;
      const int y0 = cy * h / kRows, y1 = (cy + 1) * h / kRows;
      int count = 0;
      for (int y = y0; y < y1; ++y) {
        for (int x = x0; x < x1; ++x) {
          if (px[static_cast<size_t>(y) * w + x] != 0) {
            ++count;
          }
        }
      }
      const int total = (x1 - x0) * (y1 - y0);
      const int pct = total ? count * 100 / total : 0;
      line[cx] = pct == 0 ? '.' : pct < 10 ? '-' : pct < 35 ? '+' : pct < 70 ? '#' : '@';
    }
    line[kCols] = 0;
    Serial.printf("|%s|\n", line);
  }
}

// Connected-component analysis of the framebuffer. The face is three
// big blobs (two eyes and a mouth). Anything else that is lit is a
// stray pixel, and its bounding box says where it came from.
//
// The flood fill's stack holds the traversal FRONTIER, not the component:
// a lit region can push far more entries than it has pixels. Measured on
// a 466x466 canvas, a fully-lit frame needs about 108,000 slots, so the
// old 16,384 allocation could be overrun. The pushes are bounded now.
constexpr int kStackCap = 16384;
void reportBlobs() {
  const int w = canvas.width();
  const int h = canvas.height();
  const uint16_t* px = static_cast<const uint16_t*>(canvas.getBuffer());
  const size_t n = static_cast<size_t>(w) * h;
  uint8_t* seen = static_cast<uint8_t*>(heap_caps_malloc(n, MALLOC_CAP_SPIRAM));
  if (!seen) {
    Serial.println("blobs: no memory for the map");
    return;
  }
  memset(seen, 0, n);
  int32_t* stack = static_cast<int32_t*>(heap_caps_malloc(kStackCap * sizeof(int32_t), MALLOC_CAP_SPIRAM));
  if (!stack) {
    heap_caps_free(seen);
    Serial.println("blobs: no memory for the stack");
    return;
  }
  int large = 0, small = 0;
  long strayPixels = 0;
  for (size_t i = 0; i < n; ++i) {
    if (seen[i] || px[i] == 0) {
      continue;
    }
    int sp = 0;
    // The stack holds the traversal FRONTIER, and a lit region can push
    // far more entries than it has pixels: a fully-lit canvas needs about
    // 108,000 slots, and the allocation is 16,384. An unbounded push
    // wrote PAST the end of the PSRAM block and corrupted whatever
    // followed it. Every push is now bounded, and an overflow ends the
    // fill instead of scribbling on the heap.
    bool overflowed = false;
    auto push = [&](int32_t v) {
      if (sp >= kStackCap) {
        overflowed = true;
        return;
      }
      stack[sp++] = v;
    };
    push(static_cast<int32_t>(i));
    seen[i] = 1;
    int count = 0, minX = w, minY = h, maxX = -1, maxY = -1;
    uint16_t colour = px[i];
    while (sp > 0) {
      const int32_t idx = stack[--sp];
      const int x = idx % w;
      const int y = idx / w;
      ++count;
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
      if (x > 0 && !seen[idx - 1] && px[idx - 1] != 0) { seen[idx - 1] = 1; push(idx - 1); }
      if (x < w - 1 && !seen[idx + 1] && px[idx + 1] != 0) { seen[idx + 1] = 1; push(idx + 1); }
      if (y > 0 && !seen[idx - w] && px[idx - w] != 0) { seen[idx - w] = 1; push(idx - w); }
      if (y < h - 1 && !seen[idx + w] && px[idx + w] != 0) { seen[idx + w] = 1; push(idx + w); }
    }
    if (overflowed) {
      Serial.printf("blobs: component at (%d,%d) EXCEEDED the %d-entry stack -- "
                    "the fill was cut short\n", minX, minY, (int)kStackCap);
    }
    if (count >= 100) {
      ++large;
      Serial.printf("blob: n=%d bbox=(%d,%d)-(%d,%d) colour=0x%04X\n", count, minX, minY,
                    maxX, maxY, colour);
    } else {
      ++small;
      strayPixels += count;
      Serial.printf("stray: n=%d bbox=(%d,%d)-(%d,%d) colour=0x%04X\n", count, minX,
                    minY, maxX, maxY, colour);
    }
  }
  Serial.printf("blobs: %d large, %d small, %ld stray pixels "
                "(a solid eye of radius 24 is about 1810 pixels)\n",
                large, small, strayPixels);
  heap_caps_free(stack);
  heap_caps_free(seen);
}

// A FINE map: 4x8 pixel cells, so a stray pixel lights up its own
// character instead of disappearing into a coarse cell.
void reportFineMap() {
  const uint16_t* px = static_cast<const uint16_t*>(canvas.getBuffer());
  const int w = canvas.width();
  const int h = canvas.height();
  constexpr int kCols = 43;  // 4 px per cell
  constexpr int kRows = 80;  // 8 px per cell
  Serial.printf("finemap: %dx%d, 4x8 px cells\n", kCols, kRows);
  for (int cy = 0; cy < kRows; ++cy) {
    char line[kCols + 1];
    for (int cx = 0; cx < kCols; ++cx) {
      const int x0 = cx * w / kCols, x1 = (cx + 1) * w / kCols;
      const int y0 = cy * h / kRows, y1 = (cy + 1) * h / kRows;
      int count = 0;
      for (int y = y0; y < y1; ++y) {
        for (int x = x0; x < x1; ++x) {
          if (px[static_cast<size_t>(y) * w + x] != 0) {
            ++count;
          }
        }
      }
      const int total = (x1 - x0) * (y1 - y0);
      const int pct = total ? count * 100 / total : 0;
      line[cx] = pct == 0 ? '.' : pct < 3 ? ':' : pct < 10 ? '-' : pct < 35 ? '+' : pct < 70 ? '#' : '@';
    }
    line[kCols] = 0;
    Serial.printf("|%s|\n", line);
  }
}

void serviceSerial() {
  // Read the console device DIRECTLY rather than through
  // Serial.available().
  //
  // On this board Serial is HWCDC (the USB-Serial-JTAG), but the ESP-IDF
  // console driver installs that peripheral FIRST and takes the RX
  // callback with it. HWCDC::available() then returns -1, because its
  // rx_queue was never created: the app's output works, and the app's
  // input silently never arrives.
  //
  // usb_serial_jtag_read_bytes() talks to the driver the console
  // installed, so the bytes the host sends are still readable. A zero
  // timeout makes it non-blocking, so the face loop never stalls.
  //
  // DO NOT use usb_serial_jtag_read_bytes() here -- the ESP-IDF console
  // does not install that driver's RX path, and calling it faults with
  // LoadProhibited at address 0x4 (resolved with addr2line:
  // usb_serial_jtag.c:252), which reset the board in a loop.
  //
  // AND DO NOT USE fd 0 (STDIN_FILENO) EITHER. **fd 0 IS THE PRIMARY
  // CONSOLE, AND ON THIS BOARD THE PRIMARY CONSOLE IS UART0** --
  // `CONFIG_ESP_CONSOLE_UART_DEFAULT=y`, with the USB-Serial-JTAG as
  // the SECONDARY console (`CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG=y`).
  // Nothing is plugged into UART0. The host's bytes go into the USB
  // peripheral and sit there unread, so read(0) returned nothing, ever.
  //
  // THAT is why no command was ever echoed. The bytes DID arrive; the
  // board was reading the wrong device. The console registers the
  // secondary console as the VFS node "/dev/secondary" -- the same
  // USB-Serial-JTAG, as a file -- so open THAT and read from it.
  //
  // Both are read, because which one carries the bytes depends on the
  // console configuration, and reading both costs one extra syscall.
  uint8_t rx[64];
  int received = 0;

  // The secondary console: the USB-Serial-JTAG, as a VFS node. Opened
  // once and kept -- opening it per poll would be silly, and the VFS
  // keeps any buffered bytes across calls.
  static int s_secondaryFd = -1;
  if (s_secondaryFd < 0) {
    s_secondaryFd = open("/dev/secondary", O_RDONLY | O_NONBLOCK);
    if (s_secondaryFd >= 0) {
      Serial.printf("serial: console input on /dev/secondary (fd %d)\n",
                    s_secondaryFd);
    } else {
      // Say so ONCE. A board that cannot be commanded at all is worth
      // knowing about, and a line per poll would bury the speech log.
      static bool s_toldNoSecondary = false;
      if (!s_toldNoSecondary) {
        s_toldNoSecondary = true;
        Serial.printf("serial: no /dev/secondary (errno %d) -- commands "
                      "will not arrive\n", errno);
      }
    }
  }
  if (s_secondaryFd >= 0) {
    const int n = read(s_secondaryFd, rx, sizeof(rx));
    if (n > 0) {
      received = n;
    }
  }

  // The primary console (fd 0). Kept as a fallback.
  if (received <= 0) {
    const int n = read(STDIN_FILENO, rx, sizeof(rx));
    if (n > 0) {
      received = n;
    }
  }
  if (received < 0) {
    received = 0;
  }

  for (int rxi = 0; rxi < received; ++rxi) {
    const char c = (char)rx[rxi];
    if (c == '\n' || c == '\r') {
      g_line[g_lineLen] = 0;
      // Echo every command line, so it is visible in the boot log whether
      // or not the command is recognised.
      Serial.printf("cmd: '%s'\n", g_line);
      Serial.flush();
      if (strcmp(g_line, "dump") == 0) {
        g_dumpState = DumpState::Header;
        g_dumpOffset = 0;
      } else if (strcmp(g_line, "map") == 0) {
        reportFrameMap();
      } else if (strcmp(g_line, "bounce") == 0) {
        playfulBounceAnimation();
      } else if (strcmp(g_line, "mute") == 0) {
        // THE LONG-PRESS PATH, WITHOUT A FINGER.
        //
        // This is the SAME call the long press makes, in the same
        // place, so it exercises the whole chain: the face thread asks
        // the speech task, the speech task POSTs /mute-toggle, the rig
        // answers, and the answer comes back here.
        //
        // It exists because the long press had never fired on any
        // firmware version, so NOTHING about that chain was ever
        // proven -- and a path that never happens is a path whose
        // defects nobody sees. This command makes it happen on demand.
        speech143::requestMuteToggle();
        Serial.printf("cmd: mute requested -- asking the rig to toggle\\n");
      } else if (g_lineLen > 0) {
        Serial.printf("cmd? (use dump|map|bounce|mute)\\n");
      }
      g_lineLen = 0;
    } else if (g_lineLen < sizeof(g_line) - 1) {
      g_line[g_lineLen++] = c;
    }
  }
}

// Draw the mouth for an expression.
//
// BOTH the full-face renderer and the mouth-only redraw call this, so
// the mouth is pixel-identical whichever way it reaches the panel. If
// the two paths disagreed, a mouth-only push would leave a seam
// between the two shapes.
void drawMouthShape(M5Canvas& target, const FaceMap& map, const FaceSpec* spec) {
  // The SAME ink the full-face renderer uses. The mouth is pushed on
  // its own rectangle while she speaks, so if this path used a
  // different colour the panel would show a white mouth on a coloured
  // face.
  const uint16_t primary = moodInk(g_expression);
  
  // MUTE MODE: draw an X instead of the mouth rectangle
  if (g_muted) {
    const MouthShape s = mouthShape(map, spec);
    const int32_t thickness = imax(3, map.scaled(6));
    // Draw two diagonal lines forming an X
    target.drawLine(s.x, s.y, s.x + s.w, s.y + s.h, primary);
    target.drawLine(s.x + s.w, s.y, s.x, s.y + s.h, primary);
    // Thicken the lines
    for (int32_t offset = 1; offset < thickness; ++offset) {
      target.drawLine(s.x + offset, s.y, s.x + s.w + offset, s.y + s.h, primary);
      target.drawLine(s.x - offset, s.y, s.x + s.w - offset, s.y + s.h, primary);
      target.drawLine(s.x + s.w + offset, s.y, s.x, s.y + s.h, primary);
      target.drawLine(s.x + s.w - offset, s.y, s.x, s.y + s.h + offset, primary);
    }
    g_lastMouthBox = mouthBox(s);
    g_mouthBoxValid = true;
    return;
  }
  
  const MouthShape s = mouthShape(map, spec);
  if (s.hollow) {
    // A scream is an outline, not a filled shape.
    const int32_t t = imax(2, map.scaled(5));
    target.fillRect(s.x, s.y, s.w, t, primary);
    target.fillRect(s.x, s.y + s.h - t, s.w, t, primary);
    target.fillRect(s.x, s.y, t, s.h, primary);
    target.fillRect(s.x + s.w - t, s.y, t, s.h, primary);
  } else if (s.tilt != 0) {
    // A tilted bar: a filled quad, so it can lean.
    const float rad = s.tilt * 3.14159265f / 180.0f;
    const float cs = cosf(rad);
    const float sn = sinf(rad);
    const float hx = static_cast<float>(s.w) * 0.5f;
    const float hy = static_cast<float>(s.h) * 0.5f;
    const float corners[4][2] = {{-hx, -hy}, {hx, -hy}, {hx, hy}, {-hx, hy}};
    int32_t px[4];
    int32_t py[4];
    for (int i = 0; i < 4; ++i) {
      px[i] = s.x + static_cast<int32_t>(corners[i][0] * cs - corners[i][1] * sn);
      py[i] = s.y + static_cast<int32_t>(corners[i][0] * sn + corners[i][1] * cs);
    }
    target.fillTriangle(px[0], py[0], px[1], py[1], px[2], py[2], primary);
    target.fillTriangle(px[0], py[0], px[2], py[2], px[3], py[3], primary);
  } else {
    target.fillRect(s.x, s.y, s.w, s.h, primary);
  }
  // Remember where the mouth is, so the mouth-only redraw can clear it
  // (and the region it used to occupy) before drawing the next one.
  g_lastMouthBox = mouthBox(s);
  g_mouthBoxValid = true;
}

// Upstream's renderer, with the target type swapped for the canvas.
void drawClassicFace(M5Canvas& target) {
  const FaceMap map = FaceMap::forTarget(target.width(), target.height());

  const auto scaled = [&map](float value) -> int32_t {
    return map.scaled(value);
  };
  const auto pointX = [&map](float value) -> int32_t {
    return map.pointX(value);
  };
  const auto pointY = [&map](float value) -> int32_t {
    return map.pointY(value);
  };

  target.fillScreen(TFT_BLACK);
  // The ink and the accent come from the CURRENT expression, so the
  // whole face is one colour and the brow can differ from the eyes.
  const uint16_t primary = moodInk(g_expression);
  const uint16_t accent = moodAccent(g_expression);

  const auto drawThickLine = [&](float x0, float y0, float x1, float y1, float thickness) {
    const int32_t halfThickness = imax(0, scaled(thickness) / 2);
    const int32_t startX = pointX(x0);
    const int32_t startY = pointY(y0);
    const int32_t endX = pointX(x1);
    const int32_t endY = pointY(y1);
    for (int32_t offset = -halfThickness; offset <= halfThickness; ++offset) {
      target.drawLine(startX, startY + offset, endX, endY + offset, primary);
    }
  };

  const int32_t eyeRadius = imax(2, scaled(kEyeRadius));
  const int32_t eyeLineHeight = imax(2, scaled(kEyeLineHeight));
  const int32_t rightEyeX = pointX(kRightEyeX);
  const int32_t rightEyeY = pointY(kRightEyeY);
  const int32_t leftEyeX = pointX(kLeftEyeX);
  const int32_t leftEyeY = pointY(kLeftEyeY);

  // The eight moods: two circles and one rectangle.
  //
  // This is the BLENDED shape, not the table's row: during a mood
  // transition it is part-way between the old shape and the new one.
  const FaceSpec* spec = g_transitionActive ? &g_currentSpec
                                            : specFor(g_expression);

  if (spec) {
    // The eyes. A dash is a closed eye, a hidden eye is not there at
    // all -- the yawning face has one eye and a tall mouth.
    const int32_t rA = imax(1, scaled(spec->radiusA));
    const int32_t rB = imax(1, scaled(spec->radiusB));
    const auto drawEye = [&](int32_t x, int32_t y, int32_t r, EyeKind kind) {
      switch (kind) {
        case EyeKind::Circle: {
          // The eye SQUASHES as the blink runs: the ellipse's height
          // falls from the full radius to the closed-eye dash and
          // comes back, so the eye closes instead of being swapped
          // for a different shape. That is what makes the whole face
          // animatable -- the blink is a number BETWEEN two states
          // and not a switch between them.
          const float shutRy = static_cast<float>(eyeLineHeight) / 2.0f;
          const float ry = shutRy + (static_cast<float>(r) - shutRy) *
                                       (1.0f - g_anim.blink);
          target.fillEllipse(x, y, r, imax(1, static_cast<int32_t>(ry + 0.5f)),
                             primary);
          break;
        }
        case EyeKind::Dash:
          target.fillRect(x - r, y - eyeLineHeight / 2, r * 2, eyeLineHeight, primary);
          break;
        case EyeKind::Hidden:
        default:
          break;
      }
    };
    drawEye(rightEyeX, rightEyeY, rA, spec->eyeA);
    drawEye(leftEyeX, leftEyeY, rB, spec->eyeB);

    // THE BLUSH.
    //
    // A blushing face has pink cheeks. Without them the mood is a
    // shape and a colour and nothing else -- the face says "blushing"
    // only in the sense that its mouth is small and round.
    //
    // The cheeks sit OUTSIDE the eye band (the eyes begin at x=149),
    // so they are never wiped by the cheap eye-only blink push, and
    // they are clear of the mouth below (which starts at y=196).
    if (g_expression == Expression::Blushing ||
        g_expression == Expression::Love ||
        g_expression == Expression::Lovestruck ||
        g_expression == Expression::Grateful ||
        g_expression == Expression::Cozy ||
        g_expression == Expression::Adoring ||
        g_expression == Expression::Tender ||
        g_expression == Expression::Purring ||
        g_expression == Expression::WelcomeHome ||
        g_expression == Expression::Clingy ||
        g_expression == Expression::Valentine ||
        g_expression == Expression::Anniversary ||
        g_expression == Expression::Embarrassed ||
        g_expression == Expression::Sheepish ||
        g_expression == Expression::Rainbow ||
        g_expression == Expression::Delicious ||
        g_expression == Expression::Treat ||
        g_expression == Expression::Kneading ||
        g_expression == Expression::HeadButt ||
        g_expression == Expression::Hug ||
        g_expression == Expression::Kiss ||
        g_expression == Expression::Cuddle ||
        g_expression == Expression::Bashful) {
      const int32_t cheekR = imax(1, scaled(kCheekRadius));
      target.fillCircle(pointX(kCheekX), pointY(kCheekY), cheekR, kBlushColour);
      // The RIGHT cheek is the LEFT cheek mirrored about the face's
      // centre line, which is the MOUTH's centre: 2*233 - 133 = 333.
      //
      // The old expression was `kCheekX * 2.0f - kMouthCenterX`, which
      // mirrors about ZERO and lands the second cheek at x=33 -- on the
      // LEFT of the face, next to the other cheek, at the panel's left
      // rim. Both blush dots then sit at eye height on the same side,
      // which reads as a small extra pair of eyes beside the real ones.
      //
      // The panel's own blob report proves it: the magenta face reported
      // pink blobs at x 24..42 and x 124..142, and never at x 324..342.
      target.fillCircle(pointX(kMouthCenterX * 2.0f - kCheekX),
                        pointY(kCheekY), cheekR, kBlushColour);
    }

    // The mouth: the mood gives its shape, and the speech opens it.
    drawMouthShape(target, map, spec);

    // The brow: a heavy bar over the eyes. The angry, bored and crying
    // faces are a bar with the eyes peeking under it.
    if (spec->browWidth > 0) {
      const int32_t bw = imax(2, scaled(spec->browWidth));
      const int32_t bh = imax(2, scaled(spec->browHeight));
      const int32_t bx = pointX(kMouthCenterX) - bw / 2;
      const int32_t by = pointY(kRightEyeY) - scaled(kEyeRadius) - bh - scaled(12);
      if (spec->browTilt != 0) {
        const float rad = spec->browTilt * 3.14159265f / 180.0f;
        const float cs = cosf(rad);
        const float sn = sinf(rad);
        const float hx = static_cast<float>(bw) * 0.5f;
        const float hy = static_cast<float>(bh) * 0.5f;
        const float corners[4][2] = {{-hx, -hy}, {hx, -hy}, {hx, hy}, {-hx, hy}};
        int32_t px[4];
        int32_t py[4];
        const int32_t ccx = bx + bw / 2;
        const int32_t ccy = by + bh / 2;
        for (int i = 0; i < 4; ++i) {
          px[i] = ccx + static_cast<int32_t>(corners[i][0] * cs - corners[i][1] * sn);
          py[i] = ccy + static_cast<int32_t>(corners[i][0] * sn + corners[i][1] * cs);
        }
        target.fillTriangle(px[0], py[0], px[1], py[1], px[2], py[2], accent);
        target.fillTriangle(px[0], py[0], px[2], py[2], px[3], py[3], accent);
      } else {
        target.fillRect(bx, by, bw, bh, accent);
      }
    }
  } else if (g_expression == Expression::Delighted) {
    drawThickLine(kRightEyeX - kExpressionHalfWidth, kRightEyeY + kHappyEdgeOffsetY,
                  kRightEyeX, kRightEyeY - kHappyPeakOffsetY, kExpressionThickness);
    drawThickLine(kRightEyeX, kRightEyeY - kHappyPeakOffsetY,
                  kRightEyeX + kExpressionHalfWidth, kRightEyeY + kHappyEdgeOffsetY,
                  kExpressionThickness);
    drawThickLine(kLeftEyeX - kExpressionHalfWidth, kLeftEyeY + kHappyEdgeOffsetY,
                  kLeftEyeX, kLeftEyeY - kHappyPeakOffsetY, kExpressionThickness);
    drawThickLine(kLeftEyeX, kLeftEyeY - kHappyPeakOffsetY,
                  kLeftEyeX + kExpressionHalfWidth, kLeftEyeY + kHappyEdgeOffsetY,
                  kExpressionThickness);
  } else if (g_expression == Expression::Troubled) {
    drawThickLine(kRightEyeX - kTroubledOuterOffsetX, kRightEyeY - kTroubledHalfHeight,
                  kRightEyeX + kTroubledPointOffsetX, kRightEyeY, kExpressionThickness);
    drawThickLine(kRightEyeX + kTroubledPointOffsetX, kRightEyeY,
                  kRightEyeX - kTroubledOuterOffsetX, kRightEyeY + kTroubledHalfHeight,
                  kExpressionThickness);
    drawThickLine(kLeftEyeX + kTroubledOuterOffsetX, kLeftEyeY - kTroubledHalfHeight,
                  kLeftEyeX - kTroubledPointOffsetX, kLeftEyeY, kExpressionThickness);
    drawThickLine(kLeftEyeX - kTroubledPointOffsetX, kLeftEyeY,
                  kLeftEyeX + kTroubledOuterOffsetX, kLeftEyeY + kTroubledHalfHeight,
                  kExpressionThickness);
  } else {
    // The generic eyes squash exactly like the mood path's.
    const float shutRy = static_cast<float>(eyeLineHeight) / 2.0f;
    const float ry = shutRy + (static_cast<float>(eyeRadius) - shutRy) *
                                 (1.0f - g_anim.blink);
    const int32_t ery = imax(1, static_cast<int32_t>(ry + 0.5f));
    target.fillEllipse(rightEyeX, rightEyeY, eyeRadius, ery, primary);
    target.fillEllipse(leftEyeX, leftEyeY, eyeRadius, ery, primary);
  }

  if (spec) {
    // The mood drew its own mouth.
    return;
  }

  // The generic mouth: the one the two non-table expressions use. It
  // widens and deepens as the speech level rises.
  drawMouthShape(target, map, nullptr);
}

// The height of the lit pixels in a column band of the canvas.
//
// This is how the blink is PROVED on the board. The eye is drawn as an
// ellipse whose height follows the blink value, so sweeping that value
// from 0 (open) to 1 (shut) and measuring the lit band must show the
// eye getting shorter -- and it must get shorter in STEPS, not all at
// once, because the blink is a number between two states.
int measureLitHeight(int32_t x0, int32_t x1, int32_t y0, int32_t y1) {
  const uint16_t* px = static_cast<const uint16_t*>(canvas.getBuffer());
  const int w = canvas.width();
  int litTop = -1;
  int litBottom = -1;
  for (int y = y0; y < y1; ++y) {
    bool anyLit = false;
    for (int x = x0; x < x1; ++x) {
      if (px[static_cast<size_t>(y) * w + x] != 0) {
        anyLit = true;
        break;
      }
    }
    if (anyLit) {
      if (litTop < 0) {
        litTop = y;
      }
      litBottom = y;
    }
  }
  return (litTop < 0) ? 0 : (litBottom - litTop + 1);
}

// Prove the TOUCH MARKER on the board.
//
// The marker was missing for a long time and NOTHING in the log said
// so: the flag that drove it was set and cleared and read nowhere, so
// the board saw every tap and showed no marker at all. A self-test
// that measures the marker on the canvas is the only thing that can
// catch it going missing again.
//
// It draws the marker at a known place and counts the lit pixels
// there. The crosshair is YELLOW, so the test counts the yellow ones
// specifically -- a dark disc on a dark background would otherwise
// look like "nothing was drawn" even when it was.
//
// This draws into the canvas only. Nothing is pushed to the panel, and
// the canvas is redrawn by the boot face draw afterwards.
bool touchMarkerSelfTest() {
  const int16_t savedX = g_lastTouchX;
  const int16_t savedY = g_lastTouchY;
  const uint32_t savedUntil = g_touchMarkerUntilMs;

  // Put the marker somewhere unambiguous: on the LEFT EYE, so the
  // test also proves the marker lands where it is told to.
  const FaceMap map = FaceMap::forTarget(canvas.width(), canvas.height());
  const int16_t mx = static_cast<int16_t>(map.pointX(kRightEyeX));
  const int16_t my = static_cast<int16_t>(map.pointY(kRightEyeY));

  // A clean face first, so the eye's own pixels are not counted.
  drawClassicFace(canvas);

  const uint16_t* px = static_cast<const uint16_t*>(canvas.getBuffer());
  const int w = canvas.width();

  g_lastTouchX = mx;
  g_lastTouchY = my;
  g_touchMarkerUntilMs = millis() + 1000;
  drawTouchMarker(canvas);

  // THE MARKER'S OWN COLOUR, READ BACK FROM THE CANVAS.
  //
  // Do NOT compare against TFT_YELLOW. The canvas stores 16-bit colour
  // BIG-ENDIAN, so a yellow drawn with TFT_YELLOW (0xFFE0) is found in
  // memory as 0xE0FF -- the board's own blob reports say
  // "colour=0xE0FF" for the yellow face. Comparing against the
  // constant never matches, and the test reports FAIL for a marker
  // that is drawn perfectly.
  //
  // So the colour is READ from a pixel that is certainly the marker:
  // the centre of the heart, which is drawn LAST and is therefore on
  // top of the disc. Whatever colour is there IS the marker's.
  const uint16_t markerColour = px[static_cast<size_t>(my) * w + mx];

  // The shape is proved too, not just "some pixels appeared".
  //
  // A heart is distinguished from a blob by its NOTCH: the top centre
  // is EMPTY, with a lobe either side of it. So the test reads three
  // specific pixels: the notch must be the dark disc showing through,
  // and the lobe next to it must be the marker's colour.
  //
  //   notch  (mx, my-9)   -- the gap at the top centre of the heart
  //   lobe   (mx-6, my-9)  -- the left lobe, one gap to the side
  //
  // Both come from the 7x7 mask scaled up by kHeartScale: mask row 0
  // is ".XX.XX.", so column 3 is empty and columns 1-2 are filled.
  const uint16_t notchColour = px[static_cast<size_t>(my - 9) * w + mx];
  const uint16_t lobeColour = px[static_cast<size_t>(my - 9) * w + mx - 6];

  int markerPixels = 0;
  int blackAfter = 0;
  for (int y = my - 14; y <= my + 14; ++y) {
    for (int x = mx - 14; x <= mx + 14; ++x) {
      const uint16_t c = px[static_cast<size_t>(y) * w + x];
      if (c == markerColour) {
        ++markerPixels;
      } else if (c == 0) {
        ++blackAfter;
      }
    }
  }

  g_lastTouchX = savedX;
  g_lastTouchY = savedY;
  g_touchMarkerUntilMs = savedUntil;

  // The heart's RED, in the canvas's own byte order. The canvas stores
  // 16-bit colour big-endian, so TFT_RED (0xF800) is found in memory
  // as 0x00F8 -- the same swap that makes the yellow read as 0xE0FF.
  const uint16_t expectedRed =
      (uint16_t)(((TFT_RED >> 8) & 0xFF) | ((TFT_RED & 0xFF) << 8));

  Serial.printf("    marker selftest: at %d,%d  marker colour 0x%04X, "
                "%d marker px, %d black px\n",
                mx, my, markerColour, markerPixels, blackAfter);

  // The heart's mask has 34 set cells, each a 3x3 block, so 306 pixels
  // of the marker's colour.
  if (markerPixels < 250) {
    Serial.println("    marker selftest: the heart was not drawn");
    return false;
  }
  // A FILLED 21x21 square would be 441 pixels, and a heart with no
  // notch would be 315. So an upper bound rejects both: only the
  // notched heart lands in this band.
  if (markerPixels > 320) {
    Serial.println("    marker selftest: the marker is a blob, not a heart");
    return false;
  }
  // The notch: the top centre of the heart must be the dark disc
  // showing through. Without this the marker could be any shape.
  if (notchColour != 0) {
    Serial.println("    marker selftest: the heart has no notch at the top");
    return false;
  }
  // And the lobe beside it must be the marker.
  if (lobeColour != markerColour) {
    Serial.println("    marker selftest: the heart has no lobe beside the notch");
    return false;
  }
  // And it must be RED. A marker drawn in the old yellow would pass
  // every shape check above and still be the wrong thing.
  if (markerColour != expectedRed) {
    Serial.printf("    marker selftest: the marker is 0x%04X, expected red "
                  "0x%04X\n", markerColour, expectedRed);
    return false;
  }
  // And the dark disc must be there too, or the heart would be
  // invisible against the white face.
  if (blackAfter <= 0) {
    Serial.println("    marker selftest: the dark disc was not drawn");
    return false;
  }
  return true;
}

// Prove the touch STATE MACHINE on the board.
//
// The long-press mute toggle had NEVER fired on any firmware version:
// the hold timer was reset by a ghost touch, so the hold never reached
// 1000 ms. Nothing in any log said so -- the long press simply never
// happened, and a feature that never happens looks like a feature that
// does not exist.
//
// So the state machine is checked here, on the board, with synthetic
// events. It is a pure function of (event, state, clock), so this can
// drive it exactly.
//
// The cases that matter:
//
//   1. A press followed by MANY polls that report NOTHING still reaches
//      the long-press threshold. THIS IS THE BUG: the old code cleared
//      the touching flag on every poll without an event, so the hold
//      timer was reset and the threshold was never reached.
//   2. The long press fires ONCE, not on every poll of a long hold.
//   3. A tap -- press then a quick lift -- never reaches the threshold.
//   4. After a lift-up, the next press is a fresh rising edge.
bool touchStateSelfTest() {
  bool ok = true;

  // CASE 1: press, then 40 polls that report NOTHING, then the
  // threshold is reached.
  {
    TouchTracker t;
    uint32_t now = 1000;
    TouchStep s = touchStep(t, touch143::Event::PressDown, true, now);
    if (s != TouchStep::Start) {
      Serial.println("    touch state selftest: the press was not a rising edge");
      ok = false;
    }
    // 40 polls, each reporting nothing -- the controller holds its
    // event in a register, so most polls are exactly this.
    bool fired = false;
    for (int i = 0; i < 40; ++i) {
      now += 40;  // 40 ms per poll
      const TouchStep s2 = touchStep(t, touch143::Event::None, false, now);
      if (s2 == TouchStep::LongPress) {
        fired = true;
        break;
      }
    }
    if (!fired) {
      Serial.println("    touch state selftest: a hold through silent polls "
                     "never reached the long press");
      ok = false;
    }
  }

  // CASE 2: it fires ONCE, not on every poll of a long hold.
  {
    TouchTracker t;
    uint32_t now = 1000;
    touchStep(t, touch143::Event::PressDown, true, now);
    int fires = 0;
    for (int i = 0; i < 60; ++i) {
      now += 40;
      if (touchStep(t, touch143::Event::None, false, now) == TouchStep::LongPress) {
        ++fires;
      }
    }
    if (fires != 1) {
      Serial.printf("    touch state selftest: the long press fired %d times, "
                    "not once\n", fires);
      ok = false;
    }
  }

  // CASE 3: a quick TAP never reaches the threshold.
  {
    TouchTracker t;
    uint32_t now = 1000;
    touchStep(t, touch143::Event::PressDown, true, now);
    now += 120;  // a 120 ms tap
    const TouchStep s = touchStep(t, touch143::Event::LiftUp, true, now);
    if (s == TouchStep::LongPress) {
      Serial.println("    touch state selftest: a 120 ms tap counted as a long press");
      ok = false;
    }
    if (t.down) {
      Serial.println("    touch state selftest: the finger was still down after the lift");
      ok = false;
    }
  }

  // CASE 4: after a lift-up, the next press is a FRESH rising edge.
  {
    TouchTracker t;
    uint32_t now = 1000;
    touchStep(t, touch143::Event::PressDown, true, now);
    now += 120;
    touchStep(t, touch143::Event::LiftUp, true, now);
    now += 500;
    const TouchStep s = touchStep(t, touch143::Event::PressDown, true, now);
    if (s != TouchStep::Start) {
      Serial.println("    touch state selftest: the second press was not a rising edge");
      ok = false;
    }
    // And the hold timer must have restarted, so a second press is not
    // already a long press.
    now += 40;
    if (touchStep(t, touch143::Event::None, false, now) == TouchStep::LongPress) {
      Serial.println("    touch state selftest: the second press was already a long press");
      ok = false;
    }
  }

  Serial.printf("    touch state selftest: %s\n", ok ? "PASS" : "FAIL");
  return ok;
}

// Prove the blink on the board: sweep the blink value and measure how
// tall the eye is at each step.
//
// The eye must get SHORTER as the blink closes, and it must be
// monotonic -- every step lower than the one before it -- because the
// whole point of the continuous value is that the eye closes by
// degrees rather than being swapped for a different shape.
//
// This draws into the canvas only. Nothing is pushed to the panel, and
// the canvas is redrawn by the boot face draw afterwards.
bool blinkSelfTest() {
  const FaceMap map = FaceMap::forTarget(canvas.width(), canvas.height());
  // The left eye, in the canvas' own pixels.
  const int32_t cx = map.pointX(kLeftEyeX);
  const int32_t cy = map.pointY(kLeftEyeY);
  const int32_t band = imax(6, map.scaled(kEyeRadius) + 4);
  const int32_t x0 = cx - band;
  const int32_t x1 = cx + band;
  const int32_t y0 = cy - band;
  const int32_t y1 = cy + band;

  const float savedBlink = g_anim.blink;
  const float savedMouth = g_anim.mouth;
  g_anim.mouth = 0.0f;

  int heights[5] = {0, 0, 0, 0, 0};
  const float steps[5] = {0.0f, 0.25f, 0.5f, 0.75f, 1.0f};
  for (int i = 0; i < 5; ++i) {
    g_anim.blink = steps[i];
    drawClassicFace(canvas);
    heights[i] = measureLitHeight(x0, x1, y0, y1);
  }

  g_anim.blink = savedBlink;
  g_anim.mouth = savedMouth;

  bool ok = true;
  for (int i = 0; i < 5; ++i) {
    Serial.printf("    blink %d%%: eye %d px tall\n",
                  static_cast<int>(steps[i] * 100.0f), heights[i]);
    if (heights[i] <= 0) {
      ok = false;                       // the eye vanished entirely
    }
  }
  // The eye must shrink as the blink closes, in steps.
  for (int i = 1; i < 5; ++i) {
    if (heights[i] >= heights[i - 1]) {
      ok = false;
    }
  }
  // And it must not shrink to nothing: a shut eye is a dash, not a
  // gap.
  if (heights[4] <= 0) {
    ok = false;
  }
  return ok;
}

// A text-art preview of the rendered framebuffer, printed once at boot.
//
// The CO5300 is wired QSPI-only (no MISO), so the panel cannot be read
// back to check what it is showing. This prints what was actually handed
// to the panel, which separates "the renderer drew nothing" from "the
// panel did not light up".
void printFramePreview() {
  static const char kRamp[] = " .:-=+*#%@";
  const int kCols = 47;   // 466 / 10
  const int kRows = 23;   // 466 / 20
  const int kCellW = 10;
  const int kCellH = 20;

  const uint16_t* px = static_cast<const uint16_t*>(canvas.getBuffer());
  if (!px) {
    Serial.println("preview: no canvas buffer");
    return;
  }
  const int w = canvas.width();
  const int h = canvas.height();

  size_t lit = 0;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      if (px[static_cast<size_t>(y) * w + x] != 0) {
        ++lit;
      }
    }
  }
  Serial.printf("preview: %zu lit pixels of %d (%.1f%%)\n", lit, w * h,
                100.0 * lit / (w * h));
  Serial.println("preview: +--------------------------------------------------+");
  for (int cy = 0; cy < kRows; ++cy) {
    char line[kCols + 1];
    for (int cx = 0; cx < kCols; ++cx) {
      int on = 0;
      int total = 0;
      for (int y = cy * kCellH; y < (cy + 1) * kCellH && y < h; ++y) {
        for (int x = cx * kCellW; x < (cx + 1) * kCellW && x < w; ++x) {
          ++total;
          if (px[static_cast<size_t>(y) * w + x] != 0) {
            ++on;
          }
        }
      }
      const int idx = total ? (on * (sizeof(kRamp) - 2)) / total : 0;
      line[cx] = kRamp[idx];
    }
    line[kCols] = 0;
    Serial.printf("preview: |%s|\n", line);
  }
  Serial.println("preview: +--------------------------------------------------+");
}

// THE VERSION BADGE.
//
// A small line of text at the TOP of the panel, showing which image
// this board is actually running. It exists because the over-the-air
// update is only real if you can SEE the board change: before the
// badge, a pull was proved in a log file, and now it can be read off
// the glass.
//
// The font is the GLCD default M5GFX already links -- no new
// dependency, no new asset, no flash cost beyond the glyphs.
//
// THE TOP BAND
// ------------
// The badge and the status strip both moved to the top of the panel.
// They used to sit under the face, at y=440 and y=404, in the band
// below the caption. The board's own state belongs ABOVE the face,
// where it is read before anything else.
//
// The circle is NARROWEST at the top, so the rows are chosen against
// the CIRCLE's width at each row, not the panel's: the glass is 169 px
// across at y=16 and 228 px across at y=30. The badge is 36 px wide
// and the status strip is 98 px at its worst ("NO RIG"), so both fit
// with room to spare.
//
// The tallest thing the face ever draws is the DETERMINED brow at
// y=89, so there is 47 px of clearance between the status strip's
// bottom (y=42) and the top of the face.
constexpr int32_t kBadgeTop = 16;

void drawVersionBadge() {
  const char* v = firmware_version::kBuild;
  // "0.1.23-amoled143" -> "0.1.23" for the badge: the suffix is for
  // the log, the number is for the eye.
  char shortVer[16] = {0};
  size_t n = 0;
  for (const char* p = v; *p && n < sizeof(shortVer) - 1; ++p) {
    if (*p == '-') {
      break;
    }
    shortVer[n++] = *p;
  }
  shortVer[n] = 0;

  const int32_t w = canvas.width();
  // M5Canvas takes ONE packed colour, not three channels.
  canvas.setTextColor(0x181818);
  const int32_t tw = canvas.textWidth(shortVer);
  // Sit it at the TOP of the panel, above the status strip, so it never
  // covers an eye or the mouth.
  const int32_t ty = kBadgeTop;
  canvas.drawString(shortVer, (w - tw) / 2, ty);
}

// THE CAPTION AND THE STATUS STRIP.
//
// Two lines of text under the face: WHAT SHE IS SAYING, and what the
// board's own state is.
//
// WHY THE TEXT WAS THROWN AWAY BEFORE
// -----------------------------------
// The rig sends the line and the board plays the audio; the text was
// parsed out of the reply and then discarded. So the panel showed a
// face with no idea what had been said -- and nothing at all on the
// glass while she was muted.
//
// WHERE THEY GO
// -------------
// The face block runs from y=89 (the top of the TALLEST brow, the
// Determined one) to y=363 (the bottom of the WIDEST mouth, measured
// from the real mood table).
//
// THE BADGE AND THE STRIP ARE AT THE TOP. They used to be under the
// face -- the badge at y=440 and the strip at y=404, in the band below
// the caption. The board's own state belongs above the face, where it
// is read before anything else. The badge is at y=12 and the strip at
// y=28, leaving 50 px of clearance above the tallest brow.
//
// The caption stays where it was, at y=368. The mouth's bottom is
// capped at 363 by the mouth's own height limit, so the caption at 368
// cannot collide with it -- which matters, because the mouth is pushed
// as its own rectangle and a caption drawn inside that rectangle gets
// wiped.
//
// THE ROUND PANEL
// ----------------
// The panel is 466x466 and ROUND, so the framebuffer's corners are
// dead space. A line of text that ran the full width would have its
// ends in the dead zone -- drawn correctly, but looking broken. So
// every line is clipped to the CIRCLE's width at the row it sits on.
//
// The TOP is the narrowest part of the circle, so the top band is
// sized against the circle's width at ITS row: 169 px across at y=16
// and 228 px at y=30, against a badge of 36 px and a strip of 98 px
// at its worst.
//
// THE FONT
// --------
// The GLCD font is 6x8, which is too small to read on a 1.43" panel.
// M5GFX can SCALE a font it already has, so the caption is the same
// glyphs at twice the size: 12x16, readable, and costing no new asset
// and no new dependency -- the glyphs are already in the image because
// the version badge uses them.
//
// NO NEW PUSH PATH
// ----------------
// Both of these ride the WHOLE frame that the face already pushes.
// The caption changes once per phrase and the status strip changes
// only when the wifi or the battery really moves, so neither is worth
// a second push path -- and adding one would mean two pushes in one
// frame window, which breaks the board's one-push-per-window budget.
constexpr int32_t kCaptionTop = 368;
constexpr int32_t kCaptionLineH = 16;
// The status strip is at the TOP of the panel now, under the version
// badge. It used to be at y=404, in the band under the caption.
//
// The strip's own height is 12, so it occupies y=30..42. The tallest
// brow on the board reaches y=89, so nothing here can touch the face.
constexpr int32_t kStatusTop = 30;
constexpr int32_t kStatusH = 12;

// The half-width of the ROUND panel at a given row.
//
// The panel is a 466x466 circle, so a row's usable width shrinks as it
// approaches the top or the bottom. Text is clipped to this, or its
// ends fall off the glass.
//
// An INTEGER square root, so no float and no library.
int32_t isqrt32(int32_t v) {
  if (v <= 0) {
    return 0;
  }
  int32_t x = v;
  int32_t y = (x + 1) / 2;
  while (y < x) {
    x = y;
    y = (x + v / x) / 2;
  }
  return x;
}

int32_t roundHalfWidth(int32_t y) {
  const int32_t r = 233;
  const int32_t dy = y - r;
  return isqrt32(r * r - dy * dy);
}

// The caption, as it will be drawn.
//
// The rig's line can hold anything the chat said, so the caption is
// filtered to what the panel's FONT can actually draw: the GLCD font
// covers 0x20..0x7E, and an emoji or a CJK glyph would otherwise be
// drawn as a stray mark. A byte the font cannot draw becomes a space.
void sanitiseForPanel(char* text) {
  for (char* p = text; *p; ++p) {
    const unsigned char c = static_cast<unsigned char>(*p);
    if (c < 0x20 || c > 0x7E) {
      *p = ' ';
    }
  }
}

// Draw the caption into the canvas: up to two lines of the phrase she
// is speaking.
//
// It is drawn on the FULL frame, not pushed on its own, so it needs no
// separate push path. The price is that a new caption costs a whole
// frame -- and a new caption arrives once per phrase, so that is a
// good trade.
void drawCaptionIntoCanvas() {
  char caption[128];
  uint32_t gen = 0;
  speech143::copyCaption(caption, sizeof(caption), &gen);
  const int32_t w = canvas.width();

  // Clear the band the caption lives in, so a SHORTER caption does not
  // leave the tail of the previous one behind.
  canvas.fillRect(0, kCaptionTop, w, kCaptionLineH * 2, TFT_BLACK);
  if (caption[0] == 0) {
    return;
  }
  sanitiseForPanel(caption);

  canvas.setTextSize(2);
  canvas.setTextColor(0xFFFF);

  const char* p = caption;
  for (int32_t line = 0; line < 2 && *p; ++line) {
    const int32_t y = kCaptionTop + line * kCaptionLineH;
    // The circle is narrowest at the BOTTOM of a line of text, so the
    // clip is taken at the row below the baseline.
    const int32_t maxWidth = 2 * roundHalfWidth(y + kCaptionLineH) - 8;
    if (maxWidth <= 0) {
      break;
    }

    // Take characters while they fit, then back off to a word
    // boundary: a caption that ends mid-word reads as a bug.
    char lineBuf[128];
    int32_t n = 0;
    int32_t lastSpace = -1;
    while (p[n] && n < (int32_t)sizeof(lineBuf) - 1) {
      lineBuf[n] = p[n];
      lineBuf[n + 1] = 0;
      if (canvas.textWidth(lineBuf) > maxWidth) {
        break;
      }
      if (p[n] == ' ') {
        lastSpace = n;
      }
      ++n;
    }
    if (n == 0) {
      break;
    }
    if (p[n] != 0 && lastSpace > 0) {
      n = lastSpace;
    }
    lineBuf[n] = 0;

    const int32_t tw = canvas.textWidth(lineBuf);
    canvas.drawString(lineBuf, (w - tw) / 2, y);

    p += n;
    while (*p == ' ') {
      ++p;
    }
  }
  canvas.setTextSize(1);
}

// THE STATUS STRIP.
//
// The wifi signal, the battery, and whether the pet is muted.
//
// WHY IT IS TEXT AND NOT A BLOCK OF ICONS
// ---------------------------------------
// Every icon is a drawing routine and a chunk of flash. The numbers
// here are already in hand -- WiFi.RSSI(), the battery voltage the ADC
// reads, and the mute state the rig owns -- and a strip says the same
// thing in a fraction of the space.
//
// WHY THE WIFI IS DRAWN AS BARS
// ------------------------------
// A number changes constantly, and every change would mean a new
// strip and a new frame. Four bars change only when the signal really
// moves, so the strip is stable and the panel is not being rewritten
// for nothing. The battery is rounded to a tenth of a volt for the
// same reason.
struct StatusStrip {
  int32_t bars = 0;        // how many of the four bars are lit
  int32_t tenths = 0;      // battery voltage in tenths of a volt
  bool muted = false;
  bool charging = false;
  bool rigDown = false;    // the rig cannot be reached
};

StatusStrip currentStatus() {
  StatusStrip st;
  const int rssi = WiFi.RSSI();
  if (rssi >= -55) st.bars = 4;
  else if (rssi >= -65) st.bars = 3;
  else if (rssi >= -75) st.bars = 2;
  else if (rssi >= -85) st.bars = 1;
  st.tenths = static_cast<int32_t>(g_batteryVoltage * 10.0f + 0.5f);
  st.muted = g_muted;
  st.charging = g_isCharging;
  st.rigDown = !speech143::rigReachable();
  return st;
}

bool sameStatus(const StatusStrip& a, const StatusStrip& b) {
  return a.bars == b.bars && a.tenths == b.tenths && a.muted == b.muted &&
         a.charging == b.charging && a.rigDown == b.rigDown;
}

// Draw the strip into the canvas.
//
// The bars are drawn as RECTANGLES rather than as a character: the
// GLCD font has no block glyph, and a rectangle is the same amount of
// code.
//
// WHEN THE RIG IS DOWN
// --------------------
// The strip says "NO RIG" in red.
//
// This is the difference between a pet that is quiet and a pet that is
// BROKEN. The rig can be unreachable while the WiFi is fine -- the
// service can be down, or the Windows relay in front of it can have
// died -- and until now the glass showed a perfectly healthy face and
// a silent speaker, with nothing to say why.
//
// The wifi bars stay as they are: the board's own WiFi really is fine
// in that case, and saying so is what makes the "NO RIG" mark
// meaningful rather than alarming.
void drawStatusStripIntoCanvas() {
  const StatusStrip st = currentStatus();
  const int32_t w = canvas.width();
  canvas.fillRect(0, kStatusTop, w, kStatusH, TFT_BLACK);

  char text[32];
  if (st.rigDown) {
    // The rig cannot be reached. Say WHERE the board is looking, so
    // a stale address is visibly different from a dead service.
    snprintf(text, sizeof(text), "NO RIG");
  } else {
    snprintf(text, sizeof(text), "%d.%dV%s", st.tenths / 10, st.tenths % 10,
             st.muted ? " MUTE" : "");
  }
  canvas.setTextSize(1);
  // Red ONLY when something is genuinely wrong: the rig is down, or the
  // battery is low (the glyph's own threshold, <3.3V). Green otherwise —
  // healthy discharge included, which used to read as dim grey and look
  // broken next to a green glyph. Mute is carried by the word MUTE on
  // the strip and the X-mouth on the face, not by colour, so red stops
  // meaning three different things at once.
  canvas.setTextColor(st.rigDown || (st.tenths > 0 && st.tenths < 33)
                          ? 0xF800
                          : 0x07E0);
  const int32_t tw = canvas.textWidth(text);

  // The bars, on the left of the text.
  const int32_t barW = 3;
  const int32_t barGap = 2;
  const int32_t barsW = 4 * barW + 3 * barGap;
  const int32_t maxWidth = 2 * roundHalfWidth(kStatusTop + 8) - 8;

  // THE BATTERY GLYPH.
  //
  // A cell is a rectangle with a nub on the right, and the fill shows
  // the charge. The volts are already in the text; this is the part
  // the eye reads first -- a shape that is full, or a shape that is
  // nearly empty.
  //
  // Green when the battery is healthy, red when it is low and not
  // charging. The GLCD font has no battery glyph, so it is drawn as
  // rectangles.
  const int32_t cellW = 13;
  const int32_t cellH = 7;
  const int32_t nubW = 2;
  const int32_t glyphW = cellW + nubW;
  const int32_t gap = 5;

  // The width of the WHOLE strip: bars, glyph and text together. It
  // has to be counted before anything is placed, or the strip stops
  // being centred and the text can run off the side of the circle.
  const int32_t fullW = barsW + 6 + glyphW + gap + tw;
  int32_t showBars = barsW;
  if (fullW > maxWidth) {
    // Too wide for the circle: the text and the battery are what
    // matter, the signal bars are the first thing to go.
    showBars = 0;
  }
  const int32_t stripW = (showBars > 0 ? barsW + 6 : 0) + glyphW + gap + tw;
  int32_t x = (w - stripW) / 2;

  const int32_t baseY = kStatusTop + 9;
  for (int32_t i = 0; i < 4 && showBars > 0; ++i) {
    const int32_t barH = 3 + i * 2;
    canvas.fillRect(x, baseY - barH, barW, barH,
                    (i < st.bars) ? 0x07E0 : 0x202020);
    x += barW + barGap;
  }
  if (showBars > 0) {
    x += 6;
  }

  {
    // 3.3V is the low threshold the battery monitor already uses.
    const int32_t fill = (st.tenths <= 0) ? 0
                         : ((st.tenths * (cellW - 2)) / 45);
    const uint16_t cellColour = (st.tenths > 0 && st.tenths < 33) ? 0xF800
                                                                    : 0x07E0;
    const int32_t cellX = x;
    const int32_t cellY = kStatusTop + 2;
    // The outline, as four thin rectangles.
    canvas.fillRect(cellX, cellY, cellW, 1, cellColour);
    canvas.fillRect(cellX, cellY + cellH - 1, cellW, 1, cellColour);
    canvas.fillRect(cellX, cellY, 1, cellH, cellColour);
    canvas.fillRect(cellX + cellW - 1, cellY, 1, cellH, cellColour);
    // The nub.
    canvas.fillRect(cellX + cellW, cellY + 2, nubW, cellH - 4, cellColour);
    // The fill.
    if (fill > 0) {
      canvas.fillRect(cellX + 1, cellY + 1, fill, cellH - 2, cellColour);
    }
    x += glyphW + gap;
  }

  canvas.drawString(text, x, kStatusTop + 2);
}

void redraw() {
  ++g_frames;
  ++g_faceFrames;
  const uint32_t t0 = millis();
  drawClassicFace(canvas);
  drawCaptionIntoCanvas();
  drawStatusStripIntoCanvas();
  drawVersionBadge();
  // The marker goes on LAST, over everything, so a finger over the
  // caption or the status strip is still visible.
  drawTouchMarker(canvas);
  display143::flush(canvas.getBuffer(), canvas.width(), canvas.height());
  g_lastRedrawMs = millis() - t0;
  // The CO5300 is an AMOLED with no backlight pin: the panel is its own
  // light, and its brightness is a command. It is held at 0 until the
  // first frame is actually on the wire, so the pet does not light up
  // with a half-drawn face.
  if (g_frames == 1) {
    display143::setBrightness(kBrightness);
  }
  g_fullRedrawNeeded = false;
  // The caption and the status strip were drawn by this frame, so they
  // are on the panel now -- their flags go with them.
  //
  // These MUST be cleared here. A flag that is set but never cleared
  // would ask for a whole frame on EVERY frame window, which is the
  // exact cost the mouth's rectangle exists to avoid.
  g_captionDirty = false;
  g_statusDirty = false;
}

// Redraw ONLY the mouth, and push only the mouth's rectangle.
//
// WHY THIS EXISTS
// ---------------
// A full frame is 466 * 466 * 2 = 434 kB, and at 40 MHz over QSPI that
// is roughly 22 ms of wire time. The face loop therefore could not
// redraw faster than about 16 fps, and while she was talking it was
// slower still -- the measured frame count fell by half during a
// phrase. A mouth that updates 16 times a second does not read as
// speech; it reads as a slow pulse.
//
// The mouth's rectangle is a small part of the panel: the widest it
// gets is about 240 x 184 px, which is ~88 kB, and the typical one is
// far smaller. So while she speaks, the mouth's rectangle goes out
// instead of the whole face -- the same 24 fps, a fraction of the bytes.
//
// WHEN IT IS USED
// ---------------
// Only when the REST of the face has not changed. A whole frame
// carries the mouth with it, so when the whole face goes out there
// is nothing for the mouth's rectangle to add.
//
// HOW IT STAYS CORRECT
// -------------------
// The canvas holds the WHOLE face, so the mouth's rectangle in it is
// already the current mouth -- the rest of the canvas is simply not
// pushed. But the mouth MOVES and CHANGES SIZE, so the old mouth's
// pixels have to be cleared before the new one is drawn. The region
// cleared and pushed is the union of the old mouth's box and the new
// one's, which is exactly the area that can hold a stale pixel.
//
// The mouth must also not run into the eyes: the eyes' bottoms are at
// y = 184 and the mouth's top edge is capped at kMouthTopY = 196, so
// the two never overlap.
// THE EYE BAND.
//
// The region the two eyes occupy, and the reason a blink can be cheap.
//
// A whole frame is 466 * 466 * 2 = 434 kB, and pushing it takes about
// 60-80 ms of QSPI wire time -- nearly TWICE the board's 41 ms frame
// budget. So every blink used to cost a dozen whole frames, and the
// face visibly stalled while the eyes closed.
//
// The eyes are radius 24 at y=160, so they occupy y 136..184, and the
// two of them span x 149..317: a band of 168x48 px = 16 kB, against
// the frame's 434 kB. A blink is 27x cheaper this way.
//
// WHY THE BAND IS SAFE
// --------------------
// The mouth's top edge is capped at kMouthTopY = 196 and the eye
// band's bottom is 184, so the band never touches the mouth.
//
// The BROWS sit above the eyes -- a brow is drawn at
// eye_y - kEyeRadius - brow_height - 12, which puts its lowest edge
// at y=98 -- so the band contains nothing but the two eyes.
//
// That matters because each push path CLEARS its own rectangle in the
// canvas before drawing into it: if the band held a brow, clearing it
// would wipe the brow and leave a hole.
//
// WHY IT IS NOT USED FOR EVERY MOOD
// --------------------------------
// The band only works where the eye SQUASHES. `EyeKind::Dash` (the
// winking face) and `EyeKind::Hidden` (the yawning face) do not, and
// the two table-less expressions draw their own eyes as thick lines.
// Those take the whole frame.
Box eyeBand(const FaceMap& map, const FaceSpec* spec) {
  Box b;
  if (!spec) {
    return b;
  }
  const int32_t rA = imax(1, map.scaled(spec->radiusA));
  const int32_t rB = imax(1, map.scaled(spec->radiusB));
  const int32_t rightEyeX = map.pointX(kRightEyeX);
  const int32_t rightEyeY = map.pointY(kRightEyeY);
  const int32_t leftEyeX = map.pointX(kLeftEyeX);
  const int32_t leftEyeY = map.pointY(kLeftEyeY);
  b.x0 = imin(rightEyeX - rA, leftEyeX - rB);
  b.y0 = imin(rightEyeY - rA, leftEyeY - rB);
  b.x1 = imax(rightEyeX + rA, leftEyeX + rB);
  b.y1 = imax(rightEyeY + rA, leftEyeY + rB);
  return b;
}

// Whether the cheap eye push is valid for this expression.
//
// It is valid when the expression has a spec AND at least one of its
// eyes is a circle -- a circle eye is the only kind that changes
// shape during a blink.
bool eyeBandUsable(const FaceSpec* spec) {
  if (!spec) {
    return false;
  }
  return spec->eyeA == EyeKind::Circle || spec->eyeB == EyeKind::Circle;
}

// THE CHEAP BLINK.
//
// Redraw ONLY the eye band, and push only that rectangle.
//
// WHAT IT REPLACES
// ----------------
// A blink used to push the WHOLE face, because the blink changes the
// eyes and the eye code lived inside the whole-face renderer. But a
// blink only ever changes the two eye shapes -- nothing else on the
// panel moves during one -- so the other 418 kB were being pushed for
// nothing, at a cost that broke the frame budget every time.
//
// HOW IT STAYS CORRECT
// --------------------
// The canvas holds the WHOLE face, so the band's pixels in it are
// already the current eyes -- the rest of the canvas is simply not
// pushed.
//
// The band is CLEARED in the canvas before the new eyes are drawn into
// it, because the canvas is the source of truth for what the panel
// shows: the eye squashes as the blink runs, so the old eye's pixels
// are still there and have to go.
//
// The brow is above the band and the mouth is below it, so clearing
// the band touches neither. That is the whole reason the band is a
// safe region.
//
// WHEN IT IS USED
// ---------------
// Only when the expression has a circle eye to squash. For the winking
// and yawning faces and for the two expressions that draw their own
// eyes, the whole frame goes out as before.
void redrawEyes() {
  const FaceMap map = FaceMap::forTarget(canvas.width(), canvas.height());
  const FaceSpec* spec = g_transitionActive ? &g_currentSpec
                                            : specFor(g_expression);
  if (!eyeBandUsable(spec)) {
    return;
  }

  Box band = eyeBand(map, spec);
  // A pixel of margin, so a shape that moved by one pixel does not
  // leave a seam at the edge.
  band.x0 = imax(0, band.x0 - 2);
  band.y0 = imax(0, band.y0 - 2);
  band.x1 = imin(canvas.width(), band.x1 + 2);
  band.y1 = imin(canvas.height(), band.y1 + 2);
  if (band.x1 <= band.x0 || band.y1 <= band.y0) {
    return;
  }

  const uint32_t t0 = millis();
  // Clear the band in the CANVAS first: the canvas is the source of
  // truth for what the panel shows, and the band has to be black
  // before the new eyes are drawn into it.
  canvas.fillRect(band.x0, band.y0, band.x1 - band.x0, band.y1 - band.y0,
                  TFT_BLACK);

  // The same eye shapes the whole-face renderer draws, at the current
  // blink value.
  const uint16_t primary = moodInk(g_expression);
  const int32_t eyeLineHeight = imax(2, map.scaled(kEyeLineHeight));
  const int32_t rA = imax(1, map.scaled(spec->radiusA));
  const int32_t rB = imax(1, map.scaled(spec->radiusB));
  const auto drawEye = [&](int32_t x, int32_t y, int32_t r, EyeKind kind) {
    switch (kind) {
      case EyeKind::Circle: {
        const float shutRy = static_cast<float>(eyeLineHeight) / 2.0f;
        const float ry = shutRy + (static_cast<float>(r) - shutRy) *
                                     (1.0f - g_anim.blink);
        canvas.fillEllipse(x, y, r, imax(1, static_cast<int32_t>(ry + 0.5f)),
                           primary);
        break;
      }
      case EyeKind::Dash:
        canvas.fillRect(x - r, y - eyeLineHeight / 2, r * 2, eyeLineHeight,
                        primary);
        break;
      case EyeKind::Hidden:
      default:
        break;
    }
  };
  drawEye(map.pointX(kRightEyeX), map.pointY(kRightEyeY), rA, spec->eyeA);
  drawEye(map.pointX(kLeftEyeX), map.pointY(kLeftEyeY), rB, spec->eyeB);

  // The marker has to be redrawn here too. The eye band is CLEARED
  // before the eyes are drawn, so a marker sitting over an eye would
  // be wiped by a blink and only come back on the next whole frame.
  if (g_touchMarkerUntilMs != 0) {
    const int16_t mx = g_lastTouchX;
    const int16_t my = g_lastTouchY;
    if (mx >= band.x0 - kTouchMarkerClearMargin &&
        mx <= band.x1 + kTouchMarkerClearMargin &&
        my >= band.y0 - kTouchMarkerClearMargin &&
        my <= band.y1 + kTouchMarkerClearMargin) {
      drawTouchMarker(canvas);
    }
  }

  display143::flushRect(canvas.getBuffer(), canvas.width(), canvas.height(),
                        band.x0, band.y0, band.x1, band.y1);
  g_lastEyeRedrawMs = millis() - t0;
  ++g_frames;
  ++g_eyeFrames;
}

// THE MOOD TRANSITION.
//
// A mood change used to be a HARD CUT: the expression was replaced and
// the next frame drew the new face. One frame had one face and the
// next had another, which reads as a switch -- the face blinked from
// one expression to the next rather than moving into it.
//
// This interpolates instead. When the expression changes, the shape
// being left is remembered, and the renderer draws a shape part-way
// between the two for about a fifth of a second.
//
// WHY THIS IS ONLY SAFE NOW
// -------------------------
// It needs to know what the OLD mood's shape was, and it needs that
// shape to be the right one. Before the mood table was a single
// generated list, the enum and the shape table disagreed, so "the old
// shape" could have been a different mood entirely -- and a
// transition would have slid the face through a face it never held.
// The table is one list now, so the old shape is trustworthy.
//
// WHAT IS INTERPOLATED
// --------------------
// The eye radii, the mouth's width and height and tilt, and the
// brow's width, height and tilt -- every number in the shape. The
// eye KIND is not a number, so it switches at the halfway point: the
// eyes change kind once, in the middle of the transition, rather than
// morphing into something they cannot become.
//
// WHAT IS NOT
// -----------
// The two table-less expressions (Delighted and Troubled) draw their
// own eyes and have no shape row, so a transition into or out of one
// is an instant change. Everything else blends.
constexpr uint32_t kMoodTransitionMs = 200;

// The shape to draw RIGHT NOW is `g_currentSpec`, declared with the
// expression state above. It is the table's row when no transition is
// running, and a blend of the two rows while one is.

// Remember the shape being left, so the next frames can blend into the
// new one.
//
// Called whenever the expression changes.
void beginMoodTransition() {
  const FaceSpec* to = specFor(g_expression);
  if (!to) {
    // One of the two expressions with no shape row: there is nothing
    // to blend from or toward, so the change is instant.
    g_transitionActive = false;
    return;
  }
  g_transitionFrom = g_currentSpec;
  g_transitionTo = *to;
  g_transitionStartMs = millis();
  g_transitionActive = true;
}

// Recompute the shape to draw, from the transition's progress.
//
// The shape is drawn from the TABLE's row for the current expression
// once the transition is over, so the two cannot drift: the blend
// always ends exactly on the row the mood table says.
void updateMoodTransition() {
  const FaceSpec* to = specFor(g_expression);
  if (!to) {
    return;
  }
  if (!g_transitionActive) {
    g_currentSpec = *to;
    return;
  }

  const uint32_t elapsed = millis() - g_transitionStartMs;
  if (elapsed >= kMoodTransitionMs) {
    g_transitionActive = false;
    g_currentSpec = *to;
    // The last blended frame was drawn a hair short of the final
    // shape, so the panel is asked for one more frame carrying the
    // EXACT row from the mood table. Without this the glass keeps a
    // blend -- a shape that is in no mood's row.
    g_fullRedrawNeeded = true;
    return;
  }

  const float t = static_cast<float>(elapsed) / static_cast<float>(kMoodTransitionMs);
  const auto mix = [t](int from, int to) {
    return static_cast<int>(from + (to - from) * t + 0.5f);
  };
  g_currentSpec.radiusA = mix(g_transitionFrom.radiusA, g_transitionTo.radiusA);
  g_currentSpec.radiusB = mix(g_transitionFrom.radiusB, g_transitionTo.radiusB);
  g_currentSpec.mouthWidth = mix(g_transitionFrom.mouthWidth, g_transitionTo.mouthWidth);
  g_currentSpec.mouthHeight = mix(g_transitionFrom.mouthHeight, g_transitionTo.mouthHeight);
  g_currentSpec.mouthTilt = mix(g_transitionFrom.mouthTilt, g_transitionTo.mouthTilt);
  g_currentSpec.browWidth = mix(g_transitionFrom.browWidth, g_transitionTo.browWidth);
  g_currentSpec.browHeight = mix(g_transitionFrom.browHeight, g_transitionTo.browHeight);
  g_currentSpec.browTilt = mix(g_transitionFrom.browTilt, g_transitionTo.browTilt);
  // The eye kind is not a number: it switches at the halfway point.
  if (t >= 0.5f) {
    g_currentSpec.eyeA = g_transitionTo.eyeA;
    g_currentSpec.eyeB = g_transitionTo.eyeB;
  } else {
    g_currentSpec.eyeA = g_transitionFrom.eyeA;
    g_currentSpec.eyeB = g_transitionFrom.eyeB;
  }
  // The hollow mouth is a flag, not a number: it switches at the end.
  g_currentSpec.hollowMouth = (t >= 1.0f) ? g_transitionTo.hollowMouth
                                           : g_transitionFrom.hollowMouth;
}

void redrawMouth() {
  const FaceMap map = FaceMap::forTarget(canvas.width(), canvas.height());
  const FaceSpec* spec = g_transitionActive ? &g_currentSpec
                                            : specFor(g_expression);

  // The region to clear: the old mouth's box plus the new one's.
  const MouthShape shape = mouthShape(map, spec);
  const Box newBox = mouthBox(shape);
  Box region = newBox;
  if (g_mouthBoxValid) {
    region = boxUnion(g_lastMouthBox, newBox);
  }
  // A pixel of margin, so a shape that moved by one pixel does not
  // leave a seam at the edge.
  region.x0 = imax(0, region.x0 - 1);
  region.y0 = imax(0, region.y0 - 1);
  region.x1 = imin(canvas.width(), region.x1 + 1);
  region.y1 = imin(canvas.height(), region.y1 + 1);
  if (region.x1 <= region.x0 || region.y1 <= region.y0) {
    return;
  }

  const uint32_t t0 = millis();
  // Clear the region in the CANVAS first: the canvas is the source of
  // truth for what the panel shows, and the region has to be black
  // before the new mouth is drawn into it.
  canvas.fillRect(region.x0, region.y0,
                  region.x1 - region.x0, region.y1 - region.y0, TFT_BLACK);
  drawMouthShape(canvas, map, spec);
  display143::flushRect(canvas.getBuffer(), canvas.width(), canvas.height(),
                        region.x0, region.y0, region.x1, region.y1);
  g_lastMouthRedrawMs = millis() - t0;
  ++g_frames;
}

// ANIMATIONS
// Playful bounce: rapid micro-shifts between expressions, like giggling.
// Runs for ~5 seconds before flash or restart.
void playfulBounceAnimation() {
  Serial.println("*** Playful bounce animation ***");
  
  // Rapid cycling: Silly -> Cheerful -> Silly -> Cheerful...
  // 10 shifts over 5 seconds = 500ms each
  Expression sequence[] = {
    Expression::Silly, Expression::Cheerful,
    Expression::Silly, Expression::Cheerful,
    Expression::Silly, Expression::Cheerful,
    Expression::Silly, Expression::Cheerful,
    Expression::Silly, Expression::Cheerful
  };
  
  for (int i = 0; i < 10; i++) {
    g_expression = sequence[i];
    redraw();
    delay(500);
  }
  
  // End on cheerful
  g_expression = Expression::Cheerful;
  redraw();
  Serial.println("*** Bounce complete ***");
}

// Wake up animation: start sleepy, gradually shift to cheerful.
// Runs on boot/restart for ~5 seconds.
void wakeUpAnimation() {
  Serial.println("*** Wake up animation ***");
  
  // Start sleepy
  g_expression = Expression::Sleepy;
  redraw();
  delay(1000);
  
  // Gradually brighten: Sleepy -> Daydreaming -> Cheerful
  g_expression = Expression::Daydreaming;
  redraw();
  delay(1500);
  
  g_expression = Expression::Cheerful;
  redraw();
  delay(1500);
  
  // End happy
  g_expression = Expression::Happy;
  redraw();
  Serial.println("*** Wake up complete ***");
}

}  // namespace

  // The local hour, or -1 while the clock is still waiting for NTP.
// Singapore is UTC+8 and never changes.
constexpr int kUtcOffsetHours = 8;

// Whether the pet answers when it hears a voice. Off for now: the pet
// is a talking board that says what the rig gives it.
constexpr bool kListenForVoice = false;
int localHour() {
  const time_t t = time(nullptr);
  if (t < 1700000000) {
    return -1;   // the clock has not been set yet
  }
  // UTC plus the local offset. The ESP-IDF's libc ignores the TZ
  // environment variable, and Singapore has no daylight saving, so a
  // fixed offset is exact here.
  struct tm tmv;
  gmtime_r(&t, &tmv);
  return (tmv.tm_hour + kUtcOffsetHours) % 24;
}

// Quiet hours: the pet keeps quiet between midnight and seven in the
// morning, so it does not talk over your sleep.
bool isQuietTime() {
  const int hour = localHour();
  return hour >= 0 && hour < 7;
}

// The rig can name the mood a line should be spoken with.
void applyMood(const char* name) {
  if (!name || !name[0]) {
    return;
  }
  Expression e = Expression::Neutral;
  bool known = false;
  for (int i = 0; i < kMoodCount; ++i) {
    if (strcasecmp(name, moodName((Expression)i)) == 0) {
      e = (Expression)i;
      known = true;
      break;
    }
  }
  if (!known) {
    // The two table-less expressions have names of their own, so a
    // line can ask for the arch-eyed DELIGHTED face by name. They sit
    // past kMoodCount, so the loop above never finds them.
    if (strcasecmp(name, "delighted") == 0) {
      e = Expression::Delighted;
      known = true;
    } else if (strcasecmp(name, "troubled") == 0) {
      e = Expression::Troubled;
      known = true;
    }
  }
  if (!known) {
    // Say so. A mood the rig sends that the board does not know is a
    // mismatch between the two halves, and it should be visible.
    Serial.printf("mood: unknown \"%s\"\n", name);
    return;
  }
  // The timer is refreshed EVERY time, not only when the mood CHANGES.
  //
  // It used to be set only on a change, so tapping the same mood twice
  // in a row left the OLD expiry in place: the face would drop back to
  // neutral while the second phrase was still being spoken. A touch
  // that lands on the same expression as the one before it has to hold
  // it for the full window, or the pet looks like it forgot what it
  // was saying.
  g_expression = e;
  g_moodUntilMs = millis() + 3000;
  // The two table-less expressions are not held by g_moodUntilMs --
  // the expiry block below only touches moods inside the table -- so
  // they are given their own timer.
  if (static_cast<int>(e) >= kMoodCount) {
    g_happyUntilMs = millis() + 1600;
  }
}

// A name for the gesture, for the log line that proves what the board
// thought a touch sequence meant.
const char* gestureName(touch143::Gesture g) {
  switch (g) {
    case touch143::Gesture::Tap: return "tap";
    case touch143::Gesture::DoubleTap: return "double-tap";
    case touch143::Gesture::SwipeLeft: return "swipe-left";
    case touch143::Gesture::SwipeRight: return "swipe-right";
    case touch143::Gesture::SwipeUp: return "swipe-up";
    case touch143::Gesture::SwipeDown: return "swipe-down";
    default: return "none";
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  // The command channel must never block the face loop, so fd 0 goes
  // non-blocking: a read with nothing waiting returns EAGAIN instead of
  // parking the task.
  fcntl(STDIN_FILENO, F_SETFL, O_NONBLOCK);

  // Route the ESP-IDF log to the USB CDC. By default ESP_LOG* goes to
  // UART0, which this board does not expose, so an assert message (the
  // one line that says WHICH check failed) is invisible. This has to be
  // the first thing in setup(), before anything logs.
  esp_log_set_vprintf([](const char* fmt, va_list args) -> int {
    char buf[256];
    const int n = vsnprintf(buf, sizeof(buf), fmt, args);
    // Serial.write() takes a lock, so it must not be called from an ISR
    // (the I2S driver logs from its own interrupt).
    if (n > 0 && !xPortInIsrContext()) {
      Serial.write(reinterpret_cast<const uint8_t*>(buf), n);
    }
    return n;
  });
  delay(200);

  speech143::setMoodCallback(applyMood);

  // The mute chain self-test's record, loaded ONCE. NVS is flash, and
  // the test's state machine runs every face frame -- reading the
  // record per frame would open and close the flash partition hundreds
  // of times a second for a value that cannot change while the board
  // is running.
  muteStLoad();

  if (!display143::begin()) {
    Serial.println("FATAL: panel bring-up failed");
    return;
  }

  canvas.setPsram(true);
  canvas.setColorDepth(16);
  if (canvas.createSprite(display143::WIDTH, display143::HEIGHT) == nullptr) {
    Serial.println("FATAL: canvas allocation failed");
    return;
  }

  // Touch and audio come up after the panel: the ES7210 microphone ADC
  // and the ES8311 codec both hang off the main I2C bus that the panel
  // bring-up created.
  const bool touchOk = touch143::begin();
  // Prove the gesture recogniser on synthetic sequences at boot. This
  // is the board-side proof that the tap/double-tap/swipe logic is in
  // the image, and it needs no finger on the glass -- the recogniser
  // is pure logic over the event stream, so it can be checked without
  // the hardware path. Runs only when the controller answers.
  const bool gesturesOk = touchOk && touch143::gestureSelfTest();
  const bool audioOk = audio143::begin();

  // The pet's voice: the audio is synthesised by a service on the LAN
  // and played back through the codec. It connects on its own task, so
  // the face appears straight away.
  speech143::begin();

  // Over-the-air updates. The task asks the rig for a new image on a
  // slow timer and writes it into the app1 slot. It also confirms the
  // running image when it is a fresh OTA build, so the bootloader's
  // rollback never fires on an update that works.
  ota143::begin();

  // Initialize battery monitoring
  initBatteryMonitor();

  g_nextBlinkMs = millis() + 2000;
  Serial.printf("OK: Stack-chan classic face on %dx%d\n", display143::WIDTH,
                display143::HEIGHT);
  Serial.printf("    firmware: %s\n", firmware_version::kBuild);
  Serial.printf("    panel CO5300, touch %s, gestures %s, audio %s, mic %s\n",
                touchOk ? "up" : "FAILED",
                gesturesOk ? "PASS" : "FAIL",
                audioOk ? "up" : "FAILED",
                audio143::micReady() ? "up" : "FAILED");
  redraw();
  printFramePreview();

  // Prove the mouth-only push sends the same pixels as the full-frame
  // push for the same window. The panel cannot be read back (QSPI, no
  // MISO), so this byte-level comparison is the only proof that the
  // partial push is correct.
  Serial.printf("    rect packing selftest: %s\n",
                display143::selfTestRectPacking(
                    static_cast<const uint16_t*>(canvas.getBuffer()),
                    canvas.width(), canvas.height())
                    ? "PASS" : "FAIL");

  // The mood table, proved: every mood the rig can send is here, and
  // the moods the old off-by-one broke carry the shape they are named
  // after.
  Serial.printf("    mood table selftest: %s\n",
                moodTableSelfTest() ? "PASS" : "FAIL");

  // The blink, proved: the eye must get shorter as the blink closes,
  // in steps rather than all at once.
  Serial.printf("    blink selftest: %s\n", blinkSelfTest() ? "PASS" : "FAIL");
  // The touch marker, proved: it was missing for a long time and
  // nothing in the log said so.
  Serial.printf("    marker selftest: %s\n",
                touchMarkerSelfTest() ? "PASS" : "FAIL");
  // The touch STATE MACHINE, proved: the long-press mute toggle had
  // never fired on any firmware, and a feature that never happens
  // looks like a feature that does not exist.
  Serial.printf("    touch state selftest: %s\n",
                touchStateSelfTest() ? "PASS" : "FAIL");

  // The voice's upsampling, proved: the 24 kHz mono from the rig is
  // expanded to 48 kHz stereo for the codec, and a wrong expansion
  // sounds like a chipmunk with nothing in the log to say so.
  Serial.printf("    upsample selftest: %s\n",
                speech143::upsampleSelfTest() ? "PASS" : "FAIL");
  // The mute chain self-test is NOT here: it needs the rig, and the
  // rig is not reachable at boot. It runs from the face loop, once,
  // when the network is up and she is quiet -- see
  // serviceMuteChainTest().
  // The self-test drew a half-shut eye into the canvas, so the real
  // face is drawn again afterwards to put it back.
  redraw();

  // How much PSRAM is left. The speech task takes 6 MB of it for the
  // PCM of one phrase, and the canvas sprite has taken 434 KB, so this
  // is the number that says whether a phrase will still fit.
  Serial.printf("    psram free=%u / %u\n",
                (unsigned)ESP.getFreePsram(), (unsigned)ESP.getPsramSize());

  // No boot tone. The startup chime and the 1 kHz speaker self-test were
  // removed -- the beeps on every reboot were irritating. The greeting
  // below is the only sound at boot. The self-test routine still exists
  // (audio143::requestSpeakerTest / speakerTestResult) for deliberate
  // diagnostics; it simply does not run on startup anymore.

  // Wake up animation: sleepy -> daydreaming -> cheerful -> happy
  wakeUpAnimation();

  // And then it says hello.
  // Not between midnight and seven in the morning: she still wakes up
  // and shows her face, she just does not wake you up too.
  // Also not when muted.
  if (!isQuietTime() && !g_muted) {
    speech143::say("Hi! I am Anna.");
  }
  g_nextIdleMs = millis() + 40000;
}


void loop() {
  const uint32_t now = millis();

  serviceSerial();
  
  // Check battery state periodically
  checkBattery();
  
  // Update idle expression periodically
  updateIdleExpression();

  // Follow the rig's mute state, so the X-mouth on the glass always
  // matches whether the pet is actually silent. A mute set on the rig
  // used to leave the mouth moving on a silent pet.
  //
  // The face thread READS the state that the speech task fetched; it
  // does not ask the rig itself. It used to call pollMuteState() here,
  // which opened a SECOND WiFiClient while the speech task had one
  // open -- two live clients at once is what crash-looped the board
  // in 0.1.36 and 0.1.37.
  //
  // While the mute chain self-test is in flight the state is NOT
  // applied: the test flips the rig's mute twice and puts it back, and
  // a poll landing between the two flips would otherwise show the
  // X-mouth for two seconds for no reason.
  bool rigMuted = g_muted;
  if (!muteTestInFlight() && speech143::muteState(&rigMuted) &&
      rigMuted != g_muted) {
    g_muted = rigMuted;
    speech143::setMuted(g_muted);
    Serial.printf("mute: rig says %s\n", g_muted ? "ON" : "OFF");
    g_fullRedrawNeeded = true;
    redraw();
  }

  // The ANSWER to a long press -- or to the mute chain self-test.
  //
  // The long press cannot ask the rig from here either -- it asks the
  // speech task, and the answer comes back a moment later. The beep
  // and the redraw happen HERE, when the answer lands.
  bool toggleMuted = false;
  const bool haveToggleAnswer = speech143::takeMuteToggleAnswer(&toggleMuted);
  if (haveToggleAnswer && muteTestInFlight()) {
    // The self-test owns this answer.
    serviceMuteChainTest(now, true, toggleMuted);
  } else {
    if (haveToggleAnswer) {
      g_muted = toggleMuted;
      speech143::setMuted(g_muted);
      Serial.printf("*** LONG PRESS -> mute: %s ***\n", g_muted ? "ON" : "OFF");
      audio143::beep(g_muted ? 440 : 880, 100);  // Lower tone for mute, higher for unmute
      g_fullRedrawNeeded = true;
      redraw();
    }
    // Advance the self-test even when no answer has arrived: it has
    // its own timeout, and a rig that never answers must not leave it
    // stuck forever.
    serviceMuteChainTest(now, false, false);
  }

  // The dump owns the serial link while it runs, and the face must not
  // redraw underneath it or the payload would be torn.
  if (g_dumpState != DumpState::Idle) {
    const size_t total = static_cast<size_t>(display143::WIDTH) * display143::HEIGHT * 2;
    if (g_dumpState == DumpState::Header) {
      Serial.printf("DUMPSTART %d %d %u\n", display143::WIDTH, display143::HEIGHT,
                    (unsigned)total);
      g_dumpState = DumpState::Payload;
    } else {
      const size_t remain = total - g_dumpOffset;
      const size_t n = remain > 4096 ? 4096 : remain;
      Serial.write(static_cast<const uint8_t*>(canvas.getBuffer()) + g_dumpOffset, n);
      g_dumpOffset += n;
      if (g_dumpOffset >= total) {
        g_dumpState = DumpState::Idle;
        Serial.print("\nDUMPEND\n");
      }
    }
    delay(1);
    return;
  }

  // THE BLINK.
  //
  // A timed animation rather than a flag: the eye closes, holds shut
  // and opens again, and the progress is computed from the clock. The
  // frame that gets drawn samples it wherever it has got to, so the
  // eye is always somewhere on the way -- it never jumps.
  if (!g_blinkActive && now >= g_nextBlinkMs) {
    g_blinkActive = true;
    g_blinkStartMs = now;
    g_nextBlinkMs = now + 2400 + (uint32_t)(random(3200));
  }
  float blink = 0.0f;
  bool blinkEnded = false;
  if (g_blinkActive) {
    const uint32_t elapsed = now - g_blinkStartMs;
    if (elapsed >= kBlinkMs) {
      g_blinkActive = false;
      blinkEnded = true;
    } else if (elapsed < kBlinkCloseMs) {
      blink = static_cast<float>(elapsed) / static_cast<float>(kBlinkCloseMs);
    } else if (elapsed < kBlinkCloseMs + kBlinkHoldMs) {
      blink = 1.0f;
    } else {
      blink = 1.0f - static_cast<float>(elapsed - kBlinkCloseMs - kBlinkHoldMs) /
                         static_cast<float>(kBlinkOpenMs);
    }
  }
  if (blink != g_anim.blink) {
    g_anim.blink = blink;
    if (blinkEnded) {
      // The eye has to be drawn OPEN again, so the next frame must be
      // a whole one. While the blink is still running, the eye moving
      // is handled by g_blinkActive below instead -- that must NOT
      // block the mouth's fast path, or the talking animation would
      // stall for the length of every blink.
      g_fullRedrawNeeded = true;
    }
  }

  // Touch: the recogniser decides what the sequence MEANT.
  // A TAP makes the face happy for a moment, with a chirp.
  // A DOUBLE-TAP is a giggle. A SWIPE changes the mood.
  // A LONG PRESS (1+ second) toggles mute mode, and the recogniser
  // deliberately reports no gesture for it, so a hold never answers
  // twice.
  int16_t tx = 0;
  int16_t ty = 0;
  touch143::Event tev = touch143::Event::None;
  const bool touchEvent = touch143::read(tx, ty, tev);
  const TouchStep tstep = touchStep(g_touch, tev, touchEvent, now);
  const bool touching = g_touch.down;

  // The touch trace is RATE LIMITED, and it is limited hard.
  //
  // It used to print on every pass of the loop while a finger was on
  // the glass, and the long-press check printed on every pass too.
  // At 115200 baud a line costs about 3 ms, and the loop turns every
  // 5 ms, so those prints were eating most of the frame budget --
  // and pushing out the messages that actually mattered. The board's
  // own serial log is not a reliable witness for anything; the rig's
  // log is. This keeps it readable.
  //
  // IT PRINTS THE FINGER THAT IS DOWN NOW. It used to print
  // g_lastTouchX/g_lastTouchY, which are updated by the "touch START"
  // branch BELOW -- so the trace always showed the PREVIOUS touch's
  // position, and the first touch of a session printed "-1,-1". A log
  // that reports the wrong place is worse than no log: it makes a
  // working touch look broken.
  //
  // So the live position is tracked here, on every event, and the
  // trace reads that.
  static uint32_t lastTouchLogMs = 0;
  if (touchEvent) {
    g_liveTouchX = tx;
    g_liveTouchY = ty;
  }
  if (touching && (now - lastTouchLogMs) >= 1000) {
    lastTouchLogMs = now;
    Serial.printf("touch active: at %d,%d held %ums\n",
                  g_liveTouchX, g_liveTouchY, now - g_touch.startMs);
  }

  if (tstep == TouchStep::Start) {
    g_lastTouchX = tx;
    g_lastTouchY = ty;
    g_touchMarkerMoved = true;
    // SHOW THE MARKER ON PRESS, not on release.
    //
    // A tap is only known once the finger comes up, so waiting for the
    // lift-up meant the glass showed NOTHING at all while the finger
    // was down -- which is exactly the "it is not responding" feeling.
    // The marker goes down the instant the finger lands, and the face
    // still changes at the lift-up when the gesture is known.
    g_touchMarkerUntilMs = now + 1200;
    g_fullRedrawNeeded = true;
    Serial.printf("touch START at %d,%d\n", tx, ty);
  }
  // The long press (1 second hold) toggles the mute.
  //
  // The state machine decides WHEN it fires -- it checks the hold on
  // every poll while the finger is down, not only on the polls that
  // carry an event, which is exactly the case the old code got wrong
  // and the reason the toggle never fired.
  if (tstep == TouchStep::LongPress) {
    const uint32_t holdDuration = now - g_touch.startMs;
    // The rig owns the mute, so the long press asks the rig to flip
    // it rather than toggling a private board-only flag. The rig
    // answers with the new state, and that is what the face shows.
    //
    // The ASK goes to the SPEECH TASK, because that is the task that
    // owns the network. It used to be a direct call from here, which
    // opened a second WiFiClient while the speech task had one open --
    // two live clients at once is what crash-looped the board in
    // 0.1.36 and 0.1.37. The long press never fired, so the bug was
    // dormant; fixing the long press would have woken it up.
    //
    // The answer comes back through takeMuteToggleAnswer() a moment
    // later, and that is where the beep and the redraw happen.
    speech143::requestMuteToggle();
    Serial.printf("*** LONG PRESS after %ums -> asking the rig to toggle the mute ***\n",
                  holdDuration);
  }
  // Sample the tearing-effect line. The panel drives it on every vertical
  // blank, so a rising edge count proves the panel is scanning.
  display143::pollTe();

  // Telemetry: the mic level and the last touch.
  //
  // Every 5 seconds, not every second. At 1 s this line plus the face
  // redraws overran the USB CDC buffer and pushed out the messages that
  // actually mattered -- "speech: said" lines were being lost, so the
  // log could not prove a phrase had been spoken in full.
  if (now >= g_lastReportMs + 5000) {
    g_lastReportMs = now;
    Serial.printf(
    "stat: hour=%d mic=%d rx=%u peak=%d mouth=%d voice=%d speaking=%d touch=%d last=%d,%d "
    "expr=%d frames=%lu fframes=%lu eframes=%lu flush=%lu ferr=%lu te=%lu "
    "fms=%lu mms=%lu ems=%lu\n",
                  localHour(), g_micLevel, (unsigned)audio143::rxBytes(), audio143::rxPeak(),
                  (int)(g_anim.mouth * 9.0f + 0.5f), (int)audio143::speechLevel(),
                  audio143::speaking() ? 1 : 0,
                  touching ? 1 : 0, g_lastTouchX, g_lastTouchY, (int)g_expression,
                  (unsigned long)g_frames, (unsigned long)g_faceFrames,
                  (unsigned long)g_eyeFrames,
                  (unsigned long)display143::flushCount(),
                  (unsigned long)display143::flushErrors(),
                  (unsigned long)display143::teEdges(),
                  (unsigned long)g_lastRedrawMs, (unsigned long)g_lastMouthRedrawMs,
                  (unsigned long)g_lastEyeRedrawMs);
    static uint32_t lastSpoken = 0;
    if (speech143::spoken() != lastSpoken) {
      lastSpoken = speech143::spoken();
      Serial.printf("stat: spoken=%lu failed=%lu\n", (unsigned long)lastSpoken,
                    (unsigned long)speech143::failures());
    }
    // Dump what is actually in the framebuffer -- ONCE, at boot. The
    // serial command channel does not work on this board (the ESP-IDF
    // console owns the USB peripheral), so the board reports on itself.
    // Repeating it every few seconds buried the speech log under a
    // hundred lines of dots and swallowed the "speech: said" lines.
    if (g_lastMapMs == 0) {
      g_lastMapMs = now;
      reportFrameMap();
      reportBlobs();
      reportFineMap();
    }
  }
  // Once the new mood has been drawn, report what the panel actually
  // shows. That is the only proof the shape came out right.
  if (g_moodReportedMs != 0 && now >= g_moodReportedMs + 600) {
    g_moodReportedMs = 0;
    reportBlobs();
  }

  if (touching) {
    if (g_touchMarkerMoved) {
      g_touchMarkerMoved = false;
      redraw();
    }
    // Keep the marker alive for as long as the finger is DOWN.
    //
    // Without this the marker timed out 1200 ms after the press and
    // vanished while the finger was still on the glass -- which is the
    // same "it is not responding" feeling, just later: the board
    // acknowledged the touch and then went quiet.
    if (g_touchMarkerUntilMs != 0) {
      g_touchMarkerUntilMs = now + 1200;
    }
  }

  // THE MARKER EXPIRES.
  //
  // The marker is drawn for a moment after the finger lifts, so a quick
  // tap is not missed -- but it cannot stay on the glass forever, or it
  // would sit there as a permanent crosshair.
  //
  // The expiry needs a WHOLE frame to clear it: the marker is drawn by
  // the whole-face path, so nothing removes it until one goes out. That
  // is why this asks for a full redraw rather than clearing a
  // rectangle.
  if (g_touchMarkerUntilMs != 0 && now >= g_touchMarkerUntilMs) {
    g_touchMarkerUntilMs = 0;
    g_fullRedrawNeeded = true;
  }

  // React to what the sequence meant, at the lift-up. A tap, a
  // double-tap and a swipe are only known once the finger comes up --
  // that is the whole point of the recogniser. The gesture is valid
  // until the next read(), and the read above was the only one this
  // pass, so this is still the gesture of this very lift-up.
  if (touchEvent && tev == touch143::Event::LiftUp) {
    switch (touch143::gesture()) {
      case touch143::Gesture::Tap: {
        Serial.printf("gesture: tap at %d,%d\n", tx, ty);
        if (!g_muted) {
          audio143::beep(1046, 70);
          // Say something, so a tap gets a voice and not just a face.
          // The phrase is picked at RANDOM from the book, and it never
          // repeats the line that was just spoken.
          static uint8_t lastTap = 0xFF;
          const TouchPhrase* ph = pickPhrase(
              kTapPhrases, sizeof(kTapPhrases) / sizeof(kTapPhrases[0]),
              &lastTap);
          if (ph) {
            // The face wears the mood that goes with the line, so the
            // voice and the expression agree.
            applyMood(ph->mood);
            speech143::say(ph->text);
            Serial.printf("  tap phrase: \"%s\" (%s)\n", ph->text, ph->mood);
          }
        }
        redraw();
        break;
      }
      case touch143::Gesture::DoubleTap: {
        // A giggle: two chirps and a silly face. The first tap of the
        // pair already spoke its phrase -- a recogniser cannot know a
        // double is coming until the second lift-up -- so this answers
        // with a voice of its own instead of repeating one.
        Serial.printf("gesture: double-tap at %d,%d\n", tx, ty);
        if (!g_muted) {
          audio143::beep(1046, 60);
          audio143::beep(1318, 60);
          static uint8_t lastDouble = 0xFF;
          const TouchPhrase* ph = pickPhrase(
              kDoubleTapPhrases,
              sizeof(kDoubleTapPhrases) / sizeof(kDoubleTapPhrases[0]),
              &lastDouble);
          if (ph) {
            applyMood(ph->mood);
            speech143::say(ph->text);
            Serial.printf("  double-tap phrase: \"%s\" (%s)\n", ph->text,
                          ph->mood);
          }
        }
        redraw();
        break;
      }
      case touch143::Gesture::SwipeUp:
      case touch143::Gesture::SwipeDown:
      case touch143::Gesture::SwipeLeft:
      case touch143::Gesture::SwipeRight: {
        // Swipes change the mood, and now they say something too: a
        // swipe that only changed the face felt like a touch that did
        // not land. Up lifts her, down droops her, left sends her off
        // into a daydream, right perks her up.
        //
        // The phrase comes from the list for THAT DIRECTION, and the
        // face wears the mood that goes with the line -- so a swipe up
        // never says "Down we go." while wearing a droopy face.
        const TouchPhrase* table = nullptr;
        size_t count = 0;
        switch (touch143::gesture()) {
          case touch143::Gesture::SwipeUp:
            table = kSwipeUpPhrases;
            count = sizeof(kSwipeUpPhrases) / sizeof(kSwipeUpPhrases[0]);
            break;
          case touch143::Gesture::SwipeDown:
            table = kSwipeDownPhrases;
            count = sizeof(kSwipeDownPhrases) / sizeof(kSwipeDownPhrases[0]);
            break;
          case touch143::Gesture::SwipeLeft:
            table = kSwipeLeftPhrases;
            count = sizeof(kSwipeLeftPhrases) / sizeof(kSwipeLeftPhrases[0]);
            break;
          case touch143::Gesture::SwipeRight:
            table = kSwipeRightPhrases;
            count = sizeof(kSwipeRightPhrases) / sizeof(kSwipeRightPhrases[0]);
            break;
          default:
            break;
        }
        Serial.printf("gesture: %s\n", gestureName(touch143::gesture()));
        if (!g_muted && table) {
          static uint8_t lastSwipe[4] = {0xFF, 0xFF, 0xFF, 0xFF};
          // One "last phrase" per direction, so two swipes in the same
          // direction do not repeat the line.
          int slot = 0;
          switch (touch143::gesture()) {
            case touch143::Gesture::SwipeDown: slot = 1; break;
            case touch143::Gesture::SwipeLeft: slot = 2; break;
            case touch143::Gesture::SwipeRight: slot = 3; break;
            default: slot = 0; break;
          }
          const TouchPhrase* ph = pickPhrase(table, count, &lastSwipe[slot]);
          if (ph) {
            applyMood(ph->mood);
            speech143::say(ph->text);
            Serial.printf("  swipe phrase: \"%s\" (%s)\n", ph->text, ph->mood);
          }
        }
        redraw();
        break;
      }
      case touch143::Gesture::None:
      default:
        // A long press, or a sloppy drag: no gesture, no reaction.
        break;
    }
  }
  // THE TABLE-LESS FACES EXPIRE ON THEIR OWN TIMER.
  //
  // Delighted and Troubled are the two expressions with no row in the
  // mood table, so the mood expiry below skips them (it only touches
  // moods inside the table). applyMood gives them their own timer,
  // g_happyUntilMs, and this is where that timer is honoured.
  //
  // Troubled was missing from this check until 0.1.57: applyMood set
  // its timer, but nothing ever read it, so a troubled face stayed on
  // the glass until the idle drift happened to re-fire minutes later.
  // Delighted always expired here; now both do, on the same 1.6 s.
  //
  // The timer is only READ when the expression actually IS one of the
  // two, so it cannot be confused with a table mood. The check is on
  // the expression, not on the timer being non-zero.
  if ((g_expression == Expression::Delighted ||
       g_expression == Expression::Troubled) &&
      now >= g_happyUntilMs) {
    g_expression = Expression::Neutral;
    redraw();
  }


// THE PET TALKS.
  //
  // Three triggers: a greeting at boot, a line when you touch it, and
  // the occasional idle remark so it does not look switched off. It also
  // answers when it hears something -- the microphone is already live,
  // so a loud enough sound makes it say something back.
  {
    static const char* kIdle[] = {
        "I am listening.",
        "Did you say something?",
        "Hello there.",
        "I like it here.",
        "Let me think about that.",
        "Beep boop.",
        "Is it dinner time?",
        "I am a very good pet.",
    };
    constexpr int kIdleCount = sizeof(kIdle) / sizeof(kIdle[0]);
    static uint8_t idleIndex = 0;

    // THE PET DOES NOT LISTEN.
    //
    // The microphone no longer triggers a reply. It sits on the same
    // I2S link as the speaker, so the pet's own voice and the digital
    // crosstalk kept the level high enough to answer itself. Now the
    // pet is a talking board: it says what the rig pushes to it, and it
    // waits to be told.
    //
    // To let it hear again, set kListenForVoice to true.
    if (kListenForVoice && g_micLevel > 45 &&
        now >= g_lastReplyMs + 300000 && !isQuietTime() && !g_muted) {
      g_lastReplyMs = now;
      speech143::say(kIdle[idleIndex % kIdleCount]);
      idleIndex++;
      g_expression = Expression::Listening;
      g_happyUntilMs = now + 1600;
      redraw();
    }

    // And now and then, just because: once an hour, and never between
    // midnight and seven in the morning. Also silent when muted.
    if (now >= g_nextIdleMs) {
      g_nextIdleMs = now + 3600000UL;
      if (!isQuietTime() && !g_muted) {
        speech143::say(kIdle[idleIndex % kIdleCount]);
        idleIndex++;
      }
    }
  }

  // The mood follows the conversation. The rig sends it with the line
  // the pet is about to say, so "something loving" arrives with a
  // lovestruck face. There is no random cycling: the pet wears the
  // expression of the thing it is talking about.
  // The mood wears off. The pet wears the expression of what it is
  // talking about, and then settles back to its neutral face.
  //
  // THE HOLD MUST OUTLAST THE PHRASE.
  //
  // The hold is 3000 ms and a phrase takes about that long to say: the
  // capture showed the tap's "laughing" face appear at 58.99 and the
  // face drop back to neutral at 61.93 -- 2.94 s later -- while the
  // line was STILL being spoken. The pet's face went blank in the
  // middle of its own sentence, which reads as the pet not
  // listening, not as a pet finishing a thought.
  //
  // So the hold is extended while she is speaking, and the expiry
  // only fires when she has gone quiet. A touch therefore keeps its
  // expression for as long as the words take, and drops it a moment
  // after she stops talking.
  if (speech143::speakingNow()) {
    // Keep the face on the mood for as long as the voice is going.
    g_moodUntilMs = now + 3000;
  } else if (g_moodUntilMs != 0 && now >= g_moodUntilMs &&
             static_cast<int>(g_expression) < kMoodCount) {
    g_moodUntilMs = 0;
    g_expression = Expression::Neutral;
  }

  if (g_expression != g_lastMood) {
    // The face MOVES into the new mood rather than switching to it.
    //
    // The transition blends from the shape that was on the panel into
    // the new mood's shape over kMoodTransitionMs, so the renderer
    // draws a part-way shape for that time.
    beginMoodTransition();
    g_lastMood = g_expression;
    // The expression changed, so more than the mouth changed: the eyes
    // and the brows are different too. The next frame must push the
    // WHOLE face, not just the mouth's rectangle.
    g_fullRedrawNeeded = true;
    g_moodReportedMs = millis();
    if (static_cast<int>(g_expression) < kMoodCount) {
      const FaceSpec& s = kMoodSpecs[static_cast<int>(g_expression)];
      // Print the size the panel ACTUALLY gets, not the raw table
      // values: the mouth is scaled before it is drawn, so printing the
      // table would contradict what is on the glass.
      Serial.printf("mood: %s (eyes r%d/r%d, mouth %dx%d tilt%d%s%s)\n",
                    moodName(g_expression), s.radiusA, s.radiusB,
                    static_cast<int>(s.mouthWidth * kMouthWidthScale),
                    static_cast<int>(s.mouthHeight * kMouthHeightScale),
                    s.mouthTilt,
                    s.hollowMouth ? " hollow" : "",
                    s.browWidth > 0 ? " +brow" : "");
    } else {
      Serial.printf("mood: %s\n", moodName(g_expression));
    }
  }

  // The microphone decides the mouth's shape while she speaks: the mic
  // hears her own voice off the speaker, so tone and loudness changes
  // open and shut the mouth exactly as the voice does. A quiet moment
  // in a phrase lets it rest; in silence the mouth is closed and waits.
  const int mic = audio143::micLevel();
  g_micLevel = (g_micLevel + mic * 3) / 4;   // lean on the live mic: each
                                             // syllable's rise and fall must
                                             // reach the mouth, not be averaged
  // The trace is RATE LIMITED. It used to print on every change of the
  // mouth's level, which is most iterations of this loop while she
  // talks -- and at 115200 baud that print costs about 3 ms, so the
  // trace itself was slowing the animation down. Fifty milliseconds is
  // still twenty lines a second: dozens of lines per phrase, which is
  // what shows the mouth rising and falling.
  //
  // The printed level is always the CURRENT one: the "last printed"
  // level is only updated when a line actually goes out, so a level
  // that changes twice inside the window does not leave the trace
  // showing a value the mouth is no longer at.
  static int lastMouthTrace = 255;
  static uint32_t lastMouthTraceMs = 0;
  const int mouthLevel = static_cast<int>(g_anim.mouth * 9.0f + 0.5f);
  if (mouthLevel != lastMouthTrace && now >= lastMouthTraceMs + 50) {
    lastMouthTrace = mouthLevel;
    lastMouthTraceMs = now;
    // The level is the mouth's openness, 0 to 9. The word index is
    // which word of the phrase the mouth is on -- it moving is the
    // proof that the mouth follows the words.
    Serial.printf("mouth: %d (word=%d mic=%d speaking=%d)\n", mouthLevel,
                  audio143::activeWord(), (int)g_micLevel,
                  audio143::speaking() ? 1 : 0);
  }

  // THE MOUTH FOLLOWS THE WORDS.
  //
  // The rig measures where every word starts and how long it lasts,
  // and sends that table with the audio. The board's audio task knows
  // how far through the phrase the speaker is -- the playhead law --
  // so the mouth can open and shut once per word.
  //
  // It used to be a clock sweep instead: shut to wide open and back
  // again, a tenth of a second each way, over and over, whatever she
  // was saying. That is a pulse, not speech. It moves at the same
  // rate whether she says "I am Anna" or a long sentence, and it is
  // never in step with the words.
  //
  // The word track is better because TTS runs words together with no
  // silence between them: a loudness envelope can never close the
  // mouth inside a phrase, but a word track can.
  //
  // The sweep stays as the FALLBACK, for a phrase that arrived with
  // no word table -- then the mouth still moves rather than sitting
  // shut while she talks.
  if (audio143::speaking()) {
    if (audio143::wordCount() > 0) {
      // The word track drives it: 0 (shut) to 255 (wide open).
      g_anim.mouth = audio143::mouthOpenness() / 255.0f;
    } else {
      // No word table with this phrase: fall back to the sweep.
      if (!g_mouthSweepSpeaking) {
        g_mouthSweepSpeaking = true;
        g_mouthSweepStartMs = now;
      }
      const uint32_t elapsed = now - g_mouthSweepStartMs;
      const uint32_t half = elapsed % (2 * kMouthSweepMs);
      if (half < kMouthSweepMs) {
        // Opening: shut (0) to wide open (1).
        g_anim.mouth = static_cast<float>(half) / static_cast<float>(kMouthSweepMs);
      } else {
        // Closing: wide open (1) back to shut (0).
        g_anim.mouth = 1.0f - static_cast<float>(half - kMouthSweepMs) /
                                static_cast<float>(kMouthSweepMs);
      }
    }
  } else {
    // No speech: the mouth is shut.
    g_mouthSweepSpeaking = false;
    g_anim.mouth = 0.0f;
  }

  // Brightness follows ACTIVITY, for the battery: full while anything
  // is happening -- a queued message downloading or playing
  // (audio143::busy() spans the whole phrase, download AND playback,
  // so the pre-buffer wait counts as activity too), or a finger on
  // the glass -- and a quarter of the light after three minutes of
  // nothing at all. setBrightness is a single QSPI command and only
  // fires on the transitions, never per frame.
  constexpr uint32_t kIdleDimMs = 3UL * 60UL * 1000UL;
  static uint32_t lastActivityMs = 0;  // 0 = boot; millis() starts at 0
  static uint8_t brightnessPercent = 100;
  if (audio143::busy() || g_touch.down) lastActivityMs = now;
  if (brightnessPercent != 100 && now - lastActivityMs < kIdleDimMs) {
    brightnessPercent = 100;
    display143::setBrightness(100);
    Serial.println("brightness: back to 100% (activity)");
  } else if (brightnessPercent == 100 && now - lastActivityMs >= kIdleDimMs) {
    brightnessPercent = 25;
    display143::setBrightness(25);
    Serial.println("brightness: dimmed to 25% (3 min inactive)");
  }
  // THE FRAME.
  //
  // There are two ways to reach the panel, and they cost very
  // different amounts.
  //
  // THE WHOLE FACE is ONE full frame: 466 * 466 * 2 = 434 kB, about
  // 22 ms of wire time on the 40 MHz QSPI link. That is the expensive
  // one.
  //
  // It is pushed ONLY when the face actually changed. Before, the
  // loop redrew the whole face every 60 ms whether anything had moved
  // or not: sixteen full frames a second, 434 kB each, for a face
  // that was sitting perfectly still. Now a pet with nothing to say
  // pushes NOTHING at all.
  //
  // THE MOUTH'S RECTANGLE alone is a fraction of the traffic, so
  // while she speaks it is pushed on its own and the talking
  // animation still reads as speech rather than as a slow pulse.
  //
  // Both are on ONE budget of kFrameMs -- 41 ms, which is 24 fps --
  // and ONE clock, so the panel gets at most one push in that window
  // whatever changed.
  //
  // Anything that changes the rest of the face -- a new expression, a
  // blink, a tap -- needs the whole frame, and sets
  // g_fullRedrawNeeded.
  const bool speaking = audio143::speaking();
  if (speaking != g_wasSpeaking) {
    // The conversation just started or just stopped. Going quiet leaves
    // the mouth open on the panel, so the next frame must be a full
    // one.
    g_wasSpeaking = speaking;
    g_fullRedrawNeeded = true;
  }
  // ONE push to the panel every kFrameMs -- 24 fps -- whatever changed.
  //
  // Which push it is depends on what changed:
  //
  //   * A blink in progress, a new expression, a tap: the WHOLE face
  //     goes out as one full frame. The eye is not in the mouth's
  //     rectangle, so the eye moving needs the whole frame.
  //
  //   * Otherwise, while she speaks: only the MOUTH'S RECTANGLE goes
  //     out. It is a fraction of the traffic and it carries the
  //     talking animation.
  //
  // One clock, not two. With a clock each, a blink and a speaking
  // window would each fire on their own schedule and the panel would
  // be taking pushes at more than the budget allows -- the cap would
  // have been a fiction. Sharing one budget makes it real: at most one
  // push every 41 ms.
  //
  // A whole frame carries the mouth with it, so when the whole face
  // goes out the mouth is not pushed again on top of it: the mouth's
  // rectangle is skipped for that window. That is also why a partial
  // push is never made while a whole frame is genuinely pending -- it
  // would put the new mouth on the panel beside the OLD eyes.
  // The caption and the status strip ride the next whole frame, so
  // each one only asks for a frame when it has actually changed.
  {
    static uint32_t seenCaptionGen = 0;
    static StatusStrip seenStatus;
    static bool haveStatus = false;

    uint32_t gen = 0;
    char probe[128];
    speech143::copyCaption(probe, sizeof(probe), &gen);
    if (gen != seenCaptionGen) {
      seenCaptionGen = gen;
      g_captionDirty = true;
      sanitiseForPanel(probe);
      Serial.printf("caption: \"%s\"\n", probe);
    }

    const StatusStrip st = currentStatus();
    if (!haveStatus || !sameStatus(st, seenStatus)) {
      seenStatus = st;
      haveStatus = true;
      g_statusDirty = true;
    }
  }

  // Keep the blended shape current.
  //
  // This runs every pass, not only on a frame window, so the blend
  // advances even when the panel is not being pushed -- and the frame
  // that ends the transition is the one that draws the final shape.
  updateMoodTransition();

  if (now >= g_lastFrameMs + kFrameMs) {
    // A running transition needs a frame of its own: the shape is
    // changing, so the panel has to be told.
    if (g_transitionActive) {
      g_fullRedrawNeeded = true;
    }
    if (g_fullRedrawNeeded || g_captionDirty || g_statusDirty) {
      g_lastFrameMs = now;
      redraw();
    } else if (g_blinkActive) {
      // A blink moves the eyes and NOTHING else, so only the eye band
      // goes out: 16 kB instead of the frame's 434 kB.
      //
      // The whole frame is still used when the expression has no circle
      // eye to squash -- the winking and yawning faces, and the two
      // expressions that draw their own eyes. redrawEyes() declines in
      // that case, and the full frame goes out instead.
      const FaceSpec* liveSpec = g_transitionActive ? &g_currentSpec
                                                   : specFor(g_expression);
      if (eyeBandUsable(liveSpec)) {
        g_lastFrameMs = now;
        redrawEyes();
      } else {
        g_lastFrameMs = now;
        redraw();
      }
    } else if (speaking) {
      g_lastFrameMs = now;
      redrawMouth();
    }
  }

  delay(5);
}