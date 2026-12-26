#pragma once

#include <Arduino.h>

// Audio for the Waveshare ESP32-S3-Touch-AMOLED-1.43C.
//
// WHAT IS ON THE BOARD
// -------------------
//   ES8311  -- the audio codec. DAC to the speaker (through an amplifier
//              enabled by GPIO 46, active HIGH), and it also supplies
//              the 12.288 MHz MCLK everything else runs on.
//   ES7210  -- a separate four-channel microphone ADC. The microphones
//              do NOT go through the ES8311 on this board; the ES7210
//              drives the I2S data-in line.
//
// I2S wiring (from Waveshare's own board configuration for
// "ESP32-S3-Touch-AMOLED-1.43C"):
//   MCLK 38, BCLK 39, WS 40, DOUT 41 (speaker), DIN 42 (mic)
//
// The data lines are the ones that bite. Waveshare's own board config
// (src/codec_board/board_cfg.h, the table their driver parses at
// runtime) says "din: 42, dout: 41", and cfg_parse.c feeds "dout"
// straight into the ESP-IDF i2s_gpio_cfg.dout -- the pin the ESP32
// transmits on. So DOUT 41 goes to the ES8311 (the DAC, to the
// amplifier) and DIN 42 comes from the ES7210 (the microphone ADC).
//
// Both chips hang off the MAIN I2C bus (SDA 47 / SCL 48), shared with the
// CST820 touch controller:
//   ES8311  0x18
//   ES7210  0x40
//
// Everything is 48 kHz / 16 bit, MCLK = 256 fs = 12.288 MHz, which is what
// Phosphor v2.0.3 uses on this exact board for its radio.

namespace audio143 {

// The most words a phrase can carry on the wire (the rig's limit).
constexpr size_t kMaxWords = 64;

// One word of the phrase being spoken.
//
// The rig sends these with the audio: edge-tts knows exactly where each
// word starts and how long it lasts, and the board is the only party
// that knows how far through the phrase it is. So the board can open
// and close the mouth ONCE PER WORD instead of wobbling with the
// loudness.
struct WordTiming {
  uint16_t startMs;   // when the word starts, in the phrase's timeline
  uint16_t durMs;     // how long it lasts
  uint8_t level;      // how loud it is, 0..255
};

// Bring up the I2S port, the ES8311 and the ES7210, and enable the
// speaker amplifier. Returns false if the codec did not answer.
bool begin();

// True when the microphone came up (the ES7210 answered on I2C).
bool micReady();

// Current microphone level, 0..100, as a smoothed RMS of the last
// capture block. 0 means silence.
int micLevel();

// Play a sine tone. Used for the boot chime and for the "pet" beep.
bool beep(uint16_t hz, uint16_t ms);

// Codec output volume, 0..100.
void setVolume(uint8_t pct);

// Diagnostics: bytes the last microphone read returned (0xFFFFFFFF on a
// timeout) and the largest absolute sample in it.
uint32_t rxBytes();
int rxPeak();

// STREAMING PLAYBACK
//
// The phrase arrives over the network while the pet is already talking.
// The speech task writes the bytes into the play buffer AS THEY LAND
// and the audio task plays them out as they come, so the first sound
// arrives after the first packet instead of after the whole phrase.
//
// beginPcmStream() opens the phrase:
//   totalBytes        the size of the whole phrase, which the
//                     Content-Length header gives us before a single
//                     byte of the body has arrived. It is what the
//                     playhead law needs to know where the phrase ends.
//   words, wordCount  the word track, as the rig measured it. It
//                     travels in the headers too, so it is ready
//                     before the first sample.
//
// pushPcm() adds bytes and returns how many were taken. A short count
// means the ring is full and the caller must keep the remainder.
//
// endPcmStream() says the last byte of the phrase has arrived.
//
// abortPcmStream() throws the phrase away: stop the speaker, empty the
// ring, and put the mouth back to rest.
//
// busy() is true while a phrase is open -- downloading or playing.
//
// underruns() counts the times the speaker ran dry in the middle of a
// phrase. Zero means the network kept up with the audio and the phrase
// played without a gap.
bool beginPcmStream(size_t totalBytes, const WordTiming* words = nullptr,
                    size_t wordCount = 0);
size_t pushPcm(const uint8_t* data, size_t bytes);
void endPcmStream();
void abortPcmStream();
bool busy();
uint32_t underruns();

// The timings of the phrase that is playing, for the log:
//   openedMs()  the stream was opened
//   firstMs()   the first sound went out
//   pushedMs()  the last byte arrived
//   doneMs()    the last sound went out
// All four are milliseconds since the stream was opened.
uint32_t openedMs();
uint32_t firstMs();
uint32_t pushedMs();
uint32_t doneMs();

// True while a phrase is going out of the speaker.
bool speaking();

// How far through the current phrase the speaker is, in milliseconds.
//
// This is a BYTE-EXACT playhead, not an estimate: the I2S driver's
// TX-done event reports every DMA buffer that has finished going out,
// so the count of sent bytes is the count of samples that have actually
// been played. There is no DMA lag to guess at.
uint32_t playheadMs();

// How many words the phrase being spoken has, and the timing of one.
size_t wordCount();
bool wordAt(size_t index, WordTiming* out);

// The mouth openness for the current moment, 0..255.
//
// It comes from the WORD TRACK, not from the loudness of the audio:
// the mouth rises over the first third of the word, holds, and falls
// over the last third, so it opens and shuts once per word. Amplitude
// alone cannot do this -- TTS runs words together with no silence
// between them, so a loudness envelope never closes the mouth inside a
// phrase.
uint8_t mouthOpenness();

// Which word the mouth is animating right now, or -1 when it is shut.
// For the log: the word index moving as the phrase plays is the proof
// that the mouth follows the words and not the clock.
int activeWord();

// How loud the audio being played is right now, 0..100, taken from the
// peak of the chunk on its way out. The face uses it to move the mouth
// with the words. Zero when the pet is silent.
int speechLevel();

// Play a tone and listen to the microphone while it plays, so the
// speaker can be proved to work without a human ear. The result is the
// peak sample the microphone saw; call speakerTestResult() after.
void requestSpeakerTest();
int speakerTestResult();

// True once the self-test has run to completion. The peak may legitimately
// be 0, so use this to know the test is done rather than the peak.
bool speakerTestDone();

}  // namespace audio143