// Speech output for the pet.
//
// The board has no speech engine on it: the audio is synthesised by a
// TTS service on the LAN and the board just plays what comes back. See
// tools/tts_service.py on the rig.
//
// The WiFi credentials and the service address come from
// speech_config.h, which is generated locally and never committed. With
// no such header the firmware still builds and runs, just quietly.
#pragma once

#include <cstddef>

#include <stdint.h>

namespace speech143 {

// Connect to WiFi and start the speech task. Safe to call once.
void begin();

// True when the board has an IP address and can reach the service.
bool ready();

// Queue a phrase to be spoken. Returns immediately; the speech task
// fetches the audio and plays it. False if the queue is full.
bool say(const char* text);

// How many phrases have been spoken, and how many fetches failed.
uint32_t spoken();
uint32_t failures();

// The phrase the pet is speaking, for the caption on the glass.
//
// Copies it into the caller's buffer and returns false when there is
// none. `genOut` receives a counter that changes whenever the caption
// changes, so the caller can redraw only when it is new.
bool copyCaption(char* out, size_t outLen, uint32_t* genOut);

// Whether a phrase is IN FLIGHT -- fetched, or being played.
//
// This is NOT the same as "the caption is showing": the caption is
// cleared the moment the audio ends, but there is a gap between
// accepting a line and the audio starting, and the face must hold its
// expression across that gap too.
//
// The face uses this to keep the expression for as long as the pet is
// talking. Without it, the mood hold expired on its own 3-second
// timer while the phrase was still being spoken, and the face went
// blank in the middle of its own sentence.
bool speakingNow();

// Whether the rig is REACHABLE.
//
// This is not the same as `ready()`, which only says the board has an
// IP address. The rig can be unreachable while the WiFi is perfectly
// fine -- the service can be down, or the Windows relay in front of
// it can have died -- and in that case the pet is silent with nothing
// on the glass to say why.
//
// A single failed poll proves nothing (a packet can be lost), so the
// rig counts CONSECUTIVE failures and is only reported as unreachable
// after several in a row. One good poll clears the count.
bool rigReachable();

// Prove the 24 kHz mono -> 48 kHz stereo expansion.
//
// The upsample is arithmetic that no log line can report: a wrong
// expansion sounds like a chipmunk and the board still says it spoke
// the whole phrase. This checks the maths against known inputs, so
// the board can say so at boot.
bool upsampleSelfTest();

// WHERE THE BOARD THINKS THE RIG IS.
//
// The rig's address is a DHCP lease and leases move, so the board asks
// the router for the rig's NAME and keeps the answer. This returns
// the address it is using and where that answer came from -- "dns"
// (resolved by name just now), "nvs" (the address that worked last
// time) or "default" (the address compiled into the firmware).
//
// The board's own log prints this; it is here so the glass can show
// it too, because "the pet is quiet" and "the pet is looking in the
// wrong place" are different faults.
const char* rigHost();
const char* rigHostSource();

// The rig can name the mood a line should be spoken with -- the pet
// wears the expression of the thing it is talking about. The callback
// is given the mood name, or an empty string when there is none.
using MoodCallback = void (*)(const char* mood);
void setMoodCallback(MoodCallback cb);

// Mute mode: when muted, no speech is played (rig or local).
void setMuted(bool muted);
bool isMuted();

// THE MUTE, AND WHO FETCHES IT.
//
// The rig owns the mute. The SPEECH TASK owns the network.
//
// The face thread used to do these requests ITSELF: pollMuteState()
// every two seconds, and requestMuteToggle() on a long press. Both
// opened a SECOND WiFiClient while the speech task had one open for
// its /next poll. **Two live clients at once exhausted the heap and
// crash-looped the board** -- that is exactly the market-panel bug,
// and it cost two firmware versions and a USB flash to undo.
//
// The long press had NEVER fired, so that one was dormant code -- and
// fixing the long press woke it up. The two-second poll was live all
// along: small, and it has held up, but it is the same rule.
//
// So the speech task now does EVERY request to the rig, and the face
// thread only asks for the answer.
//
// The state and the toggle answer are published through SEPARATE
// channels: the periodic poll can land either side of a toggle, and
// the face thread must be able to tell "the rig was muted by someone
// else" from "my long press did it" -- the second one beeps.

// Ask the rig to flip its mute. Returns immediately; the answer comes
// back through takeMuteToggleAnswer().
void requestMuteToggle();

// Take the answer to the last toggle request.
//
// Returns true when a NEW answer has arrived, and `outMuted` receives
// the rig's new state. Returns false when there is no answer yet.
bool takeMuteToggleAnswer(bool* outMuted);

// The rig's live mute state, as last fetched by the speech task.
//
// Returns false when the state is NOT KNOWN -- the rig has not
// answered -- so the caller keeps the state it already has rather
// than guessing that the pet is unmuted.
bool muteState(bool* outMuted);

}  // namespace speech143