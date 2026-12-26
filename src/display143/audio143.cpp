#include "audio143.h"

#include "display143.h"

#include "driver/i2s_std.h"
#include "driver/i2s_tdm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <math.h>

// WHY THE LEGACY I2S DRIVER
// -------------------------
// The new driver/i2s_std.h API asserts and then hangs on this board's
// full-duplex pair: the ESP32-S3 has a single I2S block, and initialising
// the two channels the way the new API wants leaves the transmit side
// without a clock, so i2s_channel_write() never returns. The legacy
// driver (driver/deprecated/driver/i2s.h, still shipped) is the path
// Phosphor v2.0.3 uses to play radio on this exact board, so it is the
// path that is known to drive the ES8311 correctly.
//
// WHY A SEPARATE TASK
// -------------------
// Audio must never be able to take the face down. Everything I2S happens
// on its own task; the face only ever reads a published level. If the
// codec wedges, the pet keeps blinking.
//
// WHAT IS ON THE BOARD
// -------------------
//   ES8311  -- codec. DAC to the speaker (amplifier enabled by the
//              TCA9554 expander, EXIO7) and the source of the 12.288 MHz
//              MCLK everything else runs on.
//   ES7210  -- a separate microphone ADC, on I2C 0x40 (found by probing;
//              Waveshare's default of 0x80 is wrong for this board).
//              The microphones do NOT go through the ES8311.
//
// I2S wiring (Waveshare's own board config for THIS board,
// "S3_AMOLED_1_43C"):
//   MCLK 38, BCLK 39, WS 40, DOUT 41 (speaker), DIN 42 (mic)
// Both chips are on the main I2C bus (SDA 47 / SCL 48).
// Everything is 48 kHz / 16 bit with MCLK = 256 fs = 12.288 MHz.

namespace audio143 {
namespace {

constexpr int kSampleRate = 48000;

// One DMA descriptor: 320 frames of 32-bit TDM = 1280 bytes. The
// TX-done event fires once per descriptor, so this is the granularity
// of the playhead (about 6.7 ms at 48 kHz).
constexpr uint32_t kDmaBufBytes = 1280;
constexpr int kEs8311Addr = 0x18;
constexpr int kEs7210Addr = 0x40;  // confirmed by probing on the real board

// ES7210 registers (from the vendor driver).
constexpr uint8_t kReg00 = 0x00;  // reset
constexpr uint8_t kReg01 = 0x01;  // clock off
constexpr uint8_t kReg02 = 0x02;  // adc clock division
constexpr uint8_t kReg03 = 0x03;  // master clock source
constexpr uint8_t kReg07 = 0x07;  // OSR
constexpr uint8_t kReg08 = 0x08;  // mode config
constexpr uint8_t kReg09 = 0x09;  // time control 0
constexpr uint8_t kReg0A = 0x0A;  // time control 1
constexpr uint8_t kReg06 = 0x06;  // power down
constexpr uint8_t kReg11 = 0x11;  // SDP interface 1 (sample format)
constexpr uint8_t kReg12 = 0x12;  // SDP interface 2 (pins / TDM)
constexpr uint8_t kReg20 = 0x20;  // ADC34 HPF2
constexpr uint8_t kReg21 = 0x21;  // ADC34 HPF1
constexpr uint8_t kReg22 = 0x22;  // ADC12 HPF1
constexpr uint8_t kReg23 = 0x23;  // ADC12 HPF2
constexpr uint8_t kReg40 = 0x40;  // analog power
constexpr uint8_t kReg41 = 0x41;  // MIC12 bias
constexpr uint8_t kReg42 = 0x42;  // MIC34 bias
constexpr uint8_t kReg43 = 0x43;  // MIC1 gain
constexpr uint8_t kReg44 = 0x44;  // MIC2 gain
constexpr uint8_t kReg45 = 0x45;  // MIC3 gain
constexpr uint8_t kReg46 = 0x46;  // MIC4 gain
constexpr uint8_t kReg4B = 0x4B;  // MIC12 power
constexpr uint8_t kReg4C = 0x4C;  // MIC34 power
constexpr uint8_t kGainCode = 4;  // the vendor driver's code for 30 dB

// A self-test that proves the speaker works: play a loud tone and
// listen to the microphone at the same time. If the peak jumps well
// above the noise floor, sound is coming out.
volatile bool s_testRequested = false;
volatile bool s_testDone = false;
volatile int s_testPeak = 0;

// THE PCM RING
// -------------
// The phrase arrives over the network WHILE the pet is already
// talking: the speech task drops the bytes in as they land and the
// audio task takes them out and hands them to the speaker.
//
// It is a ring, not one flat buffer, and that is the whole point of
// the change. The board used to download the ENTIRE phrase before it
// spoke a word, and at the rate the board can pull bytes off the
// network that was up to seventeen seconds of silence for every
// reply. Now the pet starts talking after the first block has
// arrived and keeps up with the download from there on.
//
// The ring is 1 MB, about 5.3 seconds of 48 kHz stereo audio. That is
// the cushion between the network and the speaker: the download runs at
// whatever speed the WiFi gives it and the speaker takes the audio out
// at exactly 192000 bytes a second, so the ring has to absorb the
// difference and the pauses in between.
constexpr size_t kPcmRingBytes = 1024 * 1024;

// How long a word's chomp has to be before the panel can show it.
//
// The face is redrawn at 24 fps -- one frame every 41 ms -- so
// anything shorter than about two frames is missed. TTS words run
// from 40 ms ("a", "is") to half a second, and a 40 ms word would
// simply never be seen. So the mouth's closing movement is stretched
// until the whole chomp is at least this long.
constexpr uint32_t kMinOpenMs = 90;

uint8_t* s_pcmRing = nullptr;             // the ring itself
SemaphoreHandle_t s_pcmLock = nullptr;   // one lock for both ends of it
size_t s_pcmRead = 0;      // next byte out of the ring
size_t s_pcmWrite = 0;     // next byte into the ring
size_t s_pcmFill = 0;      // bytes waiting to be played
size_t s_pcmPushed = 0;    // bytes pushed for the current phrase
volatile size_t s_phraseTotal = 0;  // the whole phrase's size, if known
volatile bool s_pcmBusy = false;   // a phrase is open
volatile bool s_pcmEnded = false;  // its last byte has arrived
volatile bool s_pcmPlaying = false;  // audio is actually coming out
volatile uint32_t s_pcmOpenedMs = 0;  // when the stream was opened
volatile uint32_t s_pcmFirstMs = 0;   // when the first sound went out
volatile uint32_t s_pcmPushedMs = 0;  // when the last byte arrived
volatile uint32_t s_pcmDoneMs = 0;    // when the last sound went out
volatile uint32_t s_pcmUnderruns = 0;  // times the speaker ran dry

i2c_master_dev_handle_t s_es8311 = nullptr;
i2c_master_dev_handle_t s_es7210 = nullptr;
volatile int s_level = 0;
volatile int s_speechLevel = 0;   // how loud the playback is right now
volatile int s_speechPeakMax = 0;  // the loudest sample so far this phrase
volatile bool s_micReady = false;
volatile uint8_t s_volume = 70;  // Normal/default volume for the pet
i2s_chan_handle_t s_tx = nullptr;
i2s_chan_handle_t s_rx = nullptr;
volatile uint32_t s_rxBytes = 0;   // bytes the last i2s_read actually returned
volatile int s_peak = 0;           // largest absolute sample in that read

// THE PLAYHEAD
// -------------
// The board owns the playhead: it is the only party that knows how far
// through the phrase it is. The law it obeys is documented at the
// phrase-anchor state below -- completions, drops and the cumulative
// bytes written are what make it exact.
volatile uint32_t s_sentBytes = 0;     // bytes the DMA has finished sending
volatile uint32_t s_completions = 0;   // TX-done events since begin()
volatile uint32_t s_drops = 0;         // TX queue overflows since begin()
uint32_t s_queuedBytes = 0;
volatile uint64_t s_wroteBytes = 0;    // bytes handed to the DMA (task context)

// The DMA buffer circle: one lap of it is the distance between the
// bytes the writer hands over and the bytes the speaker plays. Kept for
// the boot log only -- the playhead law below does not need it.
uint32_t s_ringBytes = 0;

// THE PLAYHEAD LAW (validated offline against the ESP-IDF driver source)
// ----------------------------------------------------------------------
// The driver's TX queue holds desc_num - 1 descriptors. On overflow it
// discards the OLDEST buffer that had not been filled yet and raises
// on_send_q_ovf; the writer then takes the oldest FREED buffer. A
// descriptor-sized fill becomes audible at completion index
// (fill + drops_before_it + 9): eight descriptors of DMA pipeline plus
// the one being filled right now.
//
// So the board tracks three counters -- completions (on_sent), drops
// (on_send_q_ovf) and the cumulative bytes written -- and anchors each
// phrase at the drop count when its first byte goes out.
uint32_t s_phraseBytes = 0;
uint64_t s_phraseP = 0;      // cumulative bytes at the phrase's first byte
uint32_t s_phraseD0 = 0;     // descriptor index of that byte: P / kDmaBufBytes
uint32_t s_phraseA = 0;      // completion at which descriptor D0 is audible
uint32_t s_phraseD1 = 0;     // descriptor index of the phrase's last byte
bool s_phraseActive = false;
WordTiming s_words[kMaxWords];   // audio143::kMaxWords, from the header
size_t s_wordCount = 0;

// The I2S TX-done event: one descriptor has finished going out.
//
// CONFIG_I2S_ISR_IRAM_SAFE is on for this build, so the callback has to
// live in IRAM and it must not touch anything outside internal RAM.
bool IRAM_ATTR onTxSent(i2s_chan_handle_t handle, i2s_event_data_t* evt, void* ctx) {
  (void)handle;
  (void)ctx;
  s_sentBytes += evt->size;   // evt->size is the FIXED descriptor size
  s_completions++;
  return false;
}

// The TX queue overflowed: the driver threw away the oldest buffer that
// had not been filled yet. No audio of the phrase is lost -- the writer
// simply moves on to the next freed buffer -- but the playhead law
// counts every drop, so it has to be recorded.
bool IRAM_ATTR onSendQovf(i2s_chan_handle_t handle, i2s_event_data_t* evt, void* ctx) {
  (void)handle;
  (void)evt;
  (void)ctx;
  s_drops++;
  return false;
}

// Tone requests from the face thread. A QUEUE, not a lone slot: the
// double-tap gesture calls beep(1046,60) then beep(1318,60) back to back,
// and with a single slot the second overwrote the first before the audio
// task read it -- so the two-note rise collapsed to one note. The queue
// plays them in order.
struct ToneReq { uint16_t hz; uint16_t ms; };
QueueHandle_t s_toneQueue = nullptr;

bool writeReg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t value) {
  const uint8_t payload[2] = {reg, value};
  return i2c_master_transmit(dev, payload, sizeof(payload), pdMS_TO_TICKS(50)) == ESP_OK;
}

uint8_t readReg(i2c_master_dev_handle_t dev, uint8_t reg) {
  uint8_t value = 0;
  i2c_master_transmit_receive(dev, &reg, 1, &value, 1, pdMS_TO_TICKS(50));
  return value;
}

// The ES8311 register sequence, as Phosphor v2.0.3 runs it on this board:
// 12.288 MHz MCLK, 48 kHz, 16 bit, LRCK 256, BCLK div 4, OSR 0x10.
// The ES8311 bring-up, following Waveshare's own driver
// (esp_codec_dev/device/es8311/es8311.c) rather than a hand-written
// sequence. The differences that matter: the vendor also writes 0x14
// (the analog PGA / DMIC select), 0x45 (GP control) and 0x17, and it
// reads back 0x31 to clear the DAC MUTE bits -- skipping that one
// leaves the DAC muted and the pet is completely silent.
bool es8311Begin() {
  bool ok = true;

  // Register 0x44 = 0x08 enhances the ES8311's I2C noise immunity; the
  // vendor's driver writes it when the codec is opened.
  ok &= writeReg(s_es8311, 0x44, 0x08);

  // (0x0E, the system power-up, and 0x0A, the ADC's serial port, are
  // set below in Waveshare's own start() sequence.)

  // ---- Waveshare's es8311_open() ----
  // I2C noise immunity (twice -- the first write is unreliable), the
  // clock manager's reset values, then the chip reset itself.
  ok &= writeReg(s_es8311, 0x44, 0x08);
  ok &= writeReg(s_es8311, 0x44, 0x08);
  ok &= writeReg(s_es8311, 0x01, 0x30);
  ok &= writeReg(s_es8311, 0x01, 0x00);
  ok &= writeReg(s_es8311, 0x00, 0x00);  // reset
  ok &= writeReg(s_es8311, 0x00, 0x1F);
  ok &= writeReg(s_es8311, 0x45, 0x00);
  ok &= writeReg(s_es8311, 0x0D, 0xFC);
  ok &= writeReg(s_es8311, 0x02, 0x00);
  delay(20);

  // ---- Waveshare's es8311_config_sample(): the 12.288 MHz MCLK, 48 kHz
  //      row of their coefficient table ----
  ok &= writeReg(s_es8311, 0x02, readReg(s_es8311, 0x02) & 0x07);  // pre_div = 1
  ok &= writeReg(s_es8311, 0x05, 0x00);   // adc_div = 1, dac_div = 1
  ok &= writeReg(s_es8311, 0x03, 0x10);   // adc_osr
  ok &= writeReg(s_es8311, 0x04, 0x10);   // dac_osr
  ok &= writeReg(s_es8311, 0x07, readReg(s_es8311, 0x07) & 0xC0);
  ok &= writeReg(s_es8311, 0x08, 0xFF);   // the LRCK divider: 256
  ok &= writeReg(s_es8311, 0x06, (readReg(s_es8311, 0x06) & 0xE0) | 3);  // bclk_div = 4

  // ---- Waveshare's es8311_start() ----
  // Register 0x01 is the clock manager and it MUST be 0x3F here: that is
  // what tells the codec to run from the MCLK pin. Left at zero -- as a
  // reset leaves it -- the codec has no clock and the speaker is silent
  // no matter how the rest of the registers look.
  ok &= writeReg(s_es8311, 0x00, 0x80);   // reset, slave mode
  ok &= writeReg(s_es8311, 0x01, 0x3F);   // <- use the external MCLK
  ok &= writeReg(s_es8311, 0x09, 0x0C);   // the DAC's serial port: I2S, 16 bit
  ok &= writeReg(s_es8311, 0x0A, 0x4C);   // the ADC's serial port
  ok &= writeReg(s_es8311, 0x17, 0xBF);   // the microphone's volume
  ok &= writeReg(s_es8311, 0x0E, 0x02);   // the system power-up
  ok &= writeReg(s_es8311, 0x12, 0x00);
  ok &= writeReg(s_es8311, 0x14, 0x1A);
  ok &= writeReg(s_es8311, 0x0D, 0x01);   // power up
  ok &= writeReg(s_es8311, 0x15, 0x40);
  ok &= writeReg(s_es8311, 0x37, 0x08);   // the DAC's ramp rate
  ok &= writeReg(s_es8311, 0x45, 0x00);

  // --- DAC mute / volume (0x31: bits 5 and 6 are the mute) ---
  // Volume 0 = REAL silence: assert the DAC mute bits AND write 0 to the
  // volume register. The -1 scaling below is guarded so volume 0 cannot
  // underflow to 255 (uint8 wrap), which would be LOUDER, not silent.
  {
    uint8_t reg31 = readReg(s_es8311, 0x31);
    ok &= writeReg(s_es8311, 0x31,
                   (s_volume == 0) ? (uint8_t)(reg31 | 0x60)
                                   : (uint8_t)(reg31 & 0x9F));
    uint8_t dacVol = (s_volume == 0) ? 0
                                     : (uint8_t)(s_volume * 256 / 100 - 1);
    ok &= writeReg(s_es8311, 0x32, dacVol);
  }

  // The clock manager (0x01) is the one that matters: 0x3F means "run
  // from the MCLK pin". Print it, plus the ports, so a regression shows
  // up in the log instead of as a silent speaker.
  Serial.printf("audio143: es8311 reg01=%02X reg02=%02X reg06=%02X reg08=%02X "
                "reg09=%02X reg0A=%02X reg0E=%02X reg0D=%02X reg37=%02X",
                readReg(s_es8311, 0x01), readReg(s_es8311, 0x02),
                readReg(s_es8311, 0x06), readReg(s_es8311, 0x08),
                readReg(s_es8311, 0x09), readReg(s_es8311, 0x0A),
                readReg(s_es8311, 0x0E), readReg(s_es8311, 0x0D),
                readReg(s_es8311, 0x37));

  Serial.printf("audio143: es8311 reg06=%02X reg07=%02X reg08=%02X reg09=%02X "
                "reg0D=%02X reg12=%02X reg14=%02X reg31=%02X reg32=%02X reg45=%02X\n",
                readReg(s_es8311, 0x06), readReg(s_es8311, 0x07),
                readReg(s_es8311, 0x08), readReg(s_es8311, 0x09),
                readReg(s_es8311, 0x0D), readReg(s_es8311, 0x12),
                readReg(s_es8311, 0x14), readReg(s_es8311, 0x31),
                readReg(s_es8311, 0x32), readReg(s_es8311, 0x45));
  return ok;
}

// The ES7210 microphone ADC, following the vendor driver's open()
// sequence. Microphones 1 and 3 are selected, which is what Waveshare's
// board configuration uses for this board in non-TDM mode.
bool es7210Begin() {
  bool ok = true;
  ok &= writeReg(s_es7210, kReg00, 0xFF);  // reset
  ok &= writeReg(s_es7210, kReg00, 0x41);
  ok &= writeReg(s_es7210, kReg01, 0x3F);  // clocks off
  ok &= writeReg(s_es7210, kReg09, 0x30);  // chip state cycle
  ok &= writeReg(s_es7210, kReg0A, 0x30);  // power-on state cycle
  ok &= writeReg(s_es7210, kReg23, 0x2A);  // HPF, quick setup
  ok &= writeReg(s_es7210, kReg22, 0x0A);
  ok &= writeReg(s_es7210, kReg20, 0x0A);
  ok &= writeReg(s_es7210, kReg21, 0x2A);
  // Slave mode: the ESP32 is the I2S master, so the ES7210 takes the
  // clock from the pad.
  ok &= writeReg(s_es7210, kReg08, readReg(s_es7210, kReg08) & ~0x01);
  ok &= writeReg(s_es7210, kReg03, readReg(s_es7210, kReg03) & 0x7F);
  ok &= writeReg(s_es7210, kReg40, 0x43);  // analog power, 3.3 V
  ok &= writeReg(s_es7210, kReg41, 0x70);  // MIC12 bias 2.87 V
  ok &= writeReg(s_es7210, kReg42, 0x70);  // MIC34 bias 2.87 V
  ok &= writeReg(s_es7210, kReg07, 0x20);  // OSR
  ok &= writeReg(s_es7210, kReg02, 0xC1);  // adc_div 1, dll, doubler
  // ALL FOUR microphones are enabled, and the chip is put in TDM mode.
  //
  // Waveshare's configuration for THIS board (08_Audio_Test) asks for
  // in_mode = CODEC_I2S_MODE_TDM, and the vendor driver then selects
  // MIC1|MIC3 plus MIC2|MIC4 and switches the chip to TDM. Selecting only
  // MIC1 and MIC3 leaves whichever pair this board actually populates
  // unpowered, and the ADC then outputs digital silence -- the I2S
  // stream still arrives, but every sample is 0.
  //
  // TDM frames are wider than the legacy driver's 32-bit stereo frame,
  // so the samples land misaligned; that does not matter for a level
  // meter, and it does mean all four channels get sampled.
  ok &= writeReg(s_es7210, kReg4B, 0xFF);
  ok &= writeReg(s_es7210, kReg4C, 0xFF);
  ok &= writeReg(s_es7210, kReg43, readReg(s_es7210, kReg43) & ~0x10);
  ok &= writeReg(s_es7210, kReg44, readReg(s_es7210, kReg44) & ~0x10);
  ok &= writeReg(s_es7210, kReg45, readReg(s_es7210, kReg45) & ~0x10);
  ok &= writeReg(s_es7210, kReg46, readReg(s_es7210, kReg46) & ~0x10);
  ok &= writeReg(s_es7210, kReg01, readReg(s_es7210, kReg01) & ~0x0B);
  ok &= writeReg(s_es7210, kReg01, readReg(s_es7210, kReg01) & ~0x15);
  ok &= writeReg(s_es7210, kReg4B, 0x00);
  ok &= writeReg(s_es7210, kReg4C, 0x00);
  ok &= writeReg(s_es7210, kReg43, (readReg(s_es7210, kReg43) & ~0x1F) | 0x10 | kGainCode);
  ok &= writeReg(s_es7210, kReg44, (readReg(s_es7210, kReg44) & ~0x1F) | 0x10 | kGainCode);
  ok &= writeReg(s_es7210, kReg45, (readReg(s_es7210, kReg45) & ~0x1F) | 0x10 | kGainCode);
  ok &= writeReg(s_es7210, kReg46, (readReg(s_es7210, kReg46) & ~0x1F) | 0x10 | kGainCode);
  // I2S (not LJ, not DSP), TDM.
  ok &= writeReg(s_es7210, kReg11, readReg(s_es7210, kReg11) & 0xFC);
  ok &= writeReg(s_es7210, kReg12, 0x02);
  return ok;
}

// The vendor driver's es7210_start() -- the ENABLE step, which is a
// separate call from open(). Skipping it leaves the chip in power-down
// and the ADC output is digital silence: the I2S stream arrives with a
// peak of 1 LSB instead of audio.
//
// It does four things open() does not:
//   REG06 = 0x00        power UP (open() never touches it)
//   REG47..4A = 0x08    the per-microphone power registers
//   mic_select()        re-applied after the power registers
//   REG00 = 0x71, 0x41  the closing soft reset
bool es7210Start() {
  bool ok = true;
  const uint8_t clockReg = readReg(s_es7210, kReg01);
  ok &= writeReg(s_es7210, kReg01, clockReg);
  ok &= writeReg(s_es7210, kReg06, 0x00);  // POWER UP
  ok &= writeReg(s_es7210, kReg40, 0x43);
  ok &= writeReg(s_es7210, 0x47, 0x08);  // MIC1 power
  ok &= writeReg(s_es7210, 0x48, 0x08);  // MIC2 power
  ok &= writeReg(s_es7210, 0x49, 0x08);  // MIC3 power
  ok &= writeReg(s_es7210, 0x4A, 0x08);  // MIC4 power
  // Re-apply the microphone selection (all four, as the vendor does for
  // this board).
  ok &= writeReg(s_es7210, kReg4B, 0x00);
  ok &= writeReg(s_es7210, kReg4C, 0x00);
  ok &= writeReg(s_es7210, kReg01, readReg(s_es7210, kReg01) & ~0x0B);
  ok &= writeReg(s_es7210, kReg01, readReg(s_es7210, kReg01) & ~0x15);
  ok &= writeReg(s_es7210, kReg43, (readReg(s_es7210, kReg43) & ~0x1F) | 0x10 | kGainCode);
  ok &= writeReg(s_es7210, kReg44, (readReg(s_es7210, kReg44) & ~0x1F) | 0x10 | kGainCode);
  ok &= writeReg(s_es7210, kReg45, (readReg(s_es7210, kReg45) & ~0x1F) | 0x10 | kGainCode);
  ok &= writeReg(s_es7210, kReg46, (readReg(s_es7210, kReg46) & ~0x1F) | 0x10 | kGainCode);
  ok &= writeReg(s_es7210, kReg40, 0x43);
  ok &= writeReg(s_es7210, kReg00, 0x71);
  ok &= writeReg(s_es7210, kReg00, 0x41);
  return ok;
}

// The audio task: plays queued tones and samples the microphone.
// The I2S driver cannot DMA out of PSRAM, so anything played has to be
// staged through internal RAM first. The tone test plays from PSRAM on
// purpose: that is the path the speech takes, and it is the path that
// was silent.
constexpr size_t kStageBytes = 16384;

uint8_t* stageForPlayback() {
  static uint8_t* stage = nullptr;
  if (!stage) {
    stage = static_cast<uint8_t*>(heap_caps_malloc(kStageBytes, MALLOC_CAP_DMA));
  }
  return stage;
}

// Write ONE staging chunk of 16-bit PCM to the codec, and report its
// peak so the face can move the mouth with the words.
//
// One chunk at a time (16 kB, about 85 ms) is deliberate: the audio
// task comes back round between chunks, which is what lets the mouth
// follow the speech instead of freezing for the length of a phrase.
// The caller loops until the whole buffer has gone out -- writing only
// the first chunk is what made the pet say everything as a click.
size_t writeStaged(size_t chunk, int* peakOut = nullptr) {
  uint8_t* stage = stageForPlayback();
  if (!stage || chunk == 0) {
    return 0;
  }
  int peak = 0;
  const int16_t* s = reinterpret_cast<const int16_t*>(stage);
  const size_t samples = chunk / sizeof(int16_t);
  for (size_t i = 0; i < samples; ++i) {
    const int v = s[i] < 0 ? -s[i] : s[i];
    if (v > peak) {
      peak = v;
    }
  }
  if (peakOut) {
    *peakOut = peak;
  }
  // Hand the DMA one descriptor at a time. A big write would be copied
  // into many descriptors at once, and the TX-done event -- which is
  // what the playhead is built from -- would then arrive in bursts.
  size_t done = 0;
  while (done < chunk) {
    const size_t piece = (chunk - done < kDmaBufBytes) ? (chunk - done) : kDmaBufBytes;
    size_t put = 0;
    if (i2s_channel_write(s_tx, stage + done, piece, &put, pdMS_TO_TICKS(500)) != ESP_OK) {
      break;
    }
    if (put == 0) {
      break;
    }
    done += put;
    s_queuedBytes += put;
    s_wroteBytes += put;   // cumulative: the playhead law counts descriptors
  }
  return done;
}

// Copy a chunk of PCM into the staging buffer and write it out.
size_t writePcm(const uint8_t* data, size_t bytes, int* peakOut = nullptr) {
  uint8_t* stage = stageForPlayback();
  if (!stage) {
    return 0;
  }
  const size_t chunk = bytes > kStageBytes ? kStageBytes : bytes;
  memcpy(stage, data, chunk);
  return writeStaged(chunk, peakOut);
}

// THE RING, from both ends.
//
// The speech task pushes what has arrived off the network; the audio
// task takes what is ready to play. Both ends take the same lock, so a
// block is never half-written when the speaker reaches it.
//
// The consumer PEEKS and then COMMITS, rather than taking in one go.
// The DMA does not always accept a whole chunk -- it can refuse part of
// one -- and a chunk that was taken but not played would be a chunk of
// the phrase lost for good. Peeking leaves the bytes in the ring until
// the speaker has really taken them.
size_t ringPeek(uint8_t* dst, size_t want) {
  size_t n = 0;
  if (xSemaphoreTake(s_pcmLock, pdMS_TO_TICKS(100)) == pdTRUE) {
    n = want < s_pcmFill ? want : s_pcmFill;
    if (n) {
      const size_t first = kPcmRingBytes - s_pcmRead;
      const size_t a = n < first ? n : first;
      memcpy(dst, s_pcmRing + s_pcmRead, a);
      if (n > a) {
        memcpy(dst + a, s_pcmRing, n - a);
      }
    }
    xSemaphoreGive(s_pcmLock);
  }
  return n;
}

// The speaker has really taken `n` bytes: they can go.
void ringCommit(size_t n) {
  if (!n) {
    return;
  }
  if (xSemaphoreTake(s_pcmLock, pdMS_TO_TICKS(100)) == pdTRUE) {
    s_pcmRead = (s_pcmRead + n) % kPcmRingBytes;
    s_pcmFill -= n;
    xSemaphoreGive(s_pcmLock);
  }
}

bool ringEmpty() {
  bool empty = true;
  if (xSemaphoreTake(s_pcmLock, pdMS_TO_TICKS(100)) == pdTRUE) {
    empty = (s_pcmFill == 0);
    xSemaphoreGive(s_pcmLock);
  }
  return empty;
}

void audioTask(void*) {
  int16_t samples[256];
  for (;;) {
    // The speaker self-test: a 1 kHz tone for a second and a half,
    // with the microphone reading the room while it plays. The tone is
    // built in PSRAM and staged exactly like the speech is, so this
    // proves the whole playback path and not just the codec.
    if (s_testRequested) {
      s_testRequested = false;
      int peak = 0;
      const int blocks = 75;  // 20 ms each -> 1.5 s
      uint8_t* tone = static_cast<uint8_t*>(
          heap_caps_malloc(960 * 2 * sizeof(int16_t), MALLOC_CAP_SPIRAM));
      if (tone) {
        for (int i = 0; i < 960; ++i) {
          const int16_t v = (int16_t)(sin((float)i * 2.0f * 3.14159265f * 1000.0f /
                                           kSampleRate) * 12000.0f);
          int16_t* p = reinterpret_cast<int16_t*>(tone) + i * 2;
          p[0] = v;
          p[1] = v;
        }
        for (int b = 0; b < blocks; ++b) {
          writePcm(tone, 960 * 2 * sizeof(int16_t));
          size_t got = 0;
          if (i2s_channel_read(s_rx, samples, sizeof(samples), &got, pdMS_TO_TICKS(50)) ==
              ESP_OK) {
            const int count = (int)(got / sizeof(int16_t));
            for (int i = 0; i < count; ++i) {
              const int16_t raw = samples[i];
              const int a = raw < 0 ? -raw : raw;
              if (a > peak) {
                peak = a;
              }
            }
          }
        }
        heap_caps_free(tone);
      }
      s_testPeak = peak;
      s_testDone = true;
      Serial.printf("audio143: speaker test peak=%d (psram -> internal -> i2s)\n",
                    peak);
      // (0x44 stays as the vendor leaves it: I2C noise immunity.)
    }

    // Speak first: the pet's voice takes the link while it plays.
    //
    // The bytes come out of the RING, which the speech task fills as
    // they arrive off the network. So the pet starts talking after the
    // first block has landed instead of after the whole phrase has been
    // downloaded -- which, for a long reply, was most of twenty seconds
    // of silence.
    if (s_pcmBusy) {
      // PRE-BUFFER GATE.
      //
      // The phrase used to start going out the moment its first bytes
      // landed. On a link slower than playback that starved the speaker
      // -- tens of thousands of underruns, an audible distortion. Now the
      // phrase does not start until enough has landed: if the WHOLE
      // phrase fits in the ring, wait for all of it and playback then
      // never runs dry; if it is too big to fit, wait for a cushion
      // instead so the start is still clean.
      if (!s_phraseActive) {
        const size_t cap = kPcmRingBytes;
        size_t target;
        if (s_phraseBytes > 0 && s_phraseBytes + kStageBytes <= cap) {
          target = s_phraseBytes;   // whole phrase fits: buffer it all
        } else {
          target = cap / 2;         // too big to hold: buffer a cushion
        }
        if (s_pcmFill < target && !s_pcmEnded) {
          // Still filling. Wait this pass -- the phrase has not started,
          // so this is NOT an underrun.
        } else {
          // Enough has landed: anchor the playhead law here and begin.
          const uint64_t P = s_wroteBytes;
          s_phraseP = P;
          s_phraseD0 = (uint32_t)(P / kDmaBufBytes);
          s_phraseA = s_phraseD0 + s_drops + 9;
          // The last descriptor of the phrase: the one its final byte
          // falls in. The phrase's whole length came from the header, so
          // this is known exactly.
          s_phraseD1 = s_phraseBytes
                           ? (uint32_t)((s_phraseP + s_phraseBytes - 1) / kDmaBufBytes)
                           : s_phraseD0;
          s_phraseActive = true;
        }
      }
      if (s_phraseActive) {
        // Take up to one staging chunk's worth of what has arrived.
        uint8_t* stage = stageForPlayback();
        const size_t chunk = ringPeek(stage, kStageBytes);
        if (chunk > 0) {
          int peak = 0;
          const size_t n = writeStaged(chunk, &peak);
          ringCommit(n);
          s_pcmPlaying = true;
          if (!s_pcmFirstMs) {
            s_pcmFirstMs = millis();
          }
          // Scale against the loudest sample of this phrase, so the mouth
          // opens fully on the loudest syllable whatever the absolute
          // level of the recording happens to be. A fixed scale left the
          // mouth barely moving on a quiet voice.
          if (peak > s_speechPeakMax) {
            s_speechPeakMax = peak;
          }
          const int reference = s_speechPeakMax > 2000 ? s_speechPeakMax : 2000;
          s_speechLevel = (peak * 100) / reference;
        } else if (s_pcmEnded && ringEmpty()) {
          // The last byte has gone out and the ring is empty: the phrase
          // is over.
          s_pcmBusy = false;
          s_pcmPlaying = false;
          s_pcmDoneMs = millis();
          s_speechLevel = 0;   // silent again: the mouth goes back to rest
          s_speechPeakMax = 0;
          s_phraseActive = false;
        } else if (!s_pcmEnded) {
          // The speaker has run dry and the phrase is not finished: the
          // network is slower than the audio. Count it -- a run dry is an
          // audible gap in the middle of a word.
          s_pcmUnderruns++;
        }
      }
    }

    // Drain the legacy driver's event queue; a full queue stalls it.

    // --- play queued tones, in order ---
    // A queue, not a single slot: the double-tap fires two tones back to
    // back and a lone slot let the second overwrite the first.
    ToneReq req;
    while (xQueueReceive(s_toneQueue, &req, 0) == pdTRUE) {
      // uint32_t, not uint16_t: 48000 Hz x ms overflows 16 bits past 65535,
      // so a tone longer than 1365 ms asked for more samples than the
      // counter could hold and played a truncated fragment instead.
      const uint32_t total = ((uint32_t)kSampleRate * req.ms) / 1000;
      const uint32_t phaseStep = ((uint32_t)req.hz << 16) / kSampleRate;
      uint32_t phase = 0;
      uint32_t done = 0;
      while (done < total) {
        const uint32_t n = (total - done) < 128 ? (total - done) : 128;
        int16_t frame[128 * 2];
        for (uint32_t i = 0; i < n; ++i) {
          // phase is a 0..65535 accumulator: one full 2*pi cycle is 65536
          // counts, because phaseStep = hz*65536/fs advances it by exactly
          // one cycle every fs/hz samples. The old (phase>>15)*pi/32768
          // rendered the tone at hz/32768 -- a near-DC drift the
          // AC-coupled DAC swallowed, so every beep() was SILENT.
          const int16_t v = (int16_t)(sin((float)phase * (2.0f * 3.14159265f) / 65536.0f) * 12000.0f);
          frame[i * 2] = v;
          frame[i * 2 + 1] = v;
          phase = (phase + phaseStep) & 0xFFFFu;
        }
        size_t written = 0;
        if (i2s_channel_write(s_tx, frame, n * 2 * sizeof(int16_t), &written, pdMS_TO_TICKS(200)) == ESP_OK) {
          done += n;
          s_wroteBytes += written;   // tones occupy descriptors too
        } else {
          break;  // the codec is not accepting data; give up on this tone
        }
      }
    }

    // --- sample the microphone ---
    // Sampled while the pet speaks too: the mic hears her own voice
    // off the speaker, and that live level is what moves the mouth --
    // loud syllables open it, quiet ones let it rest. Hearing herself
    // never makes the pet answer: the voice trigger stays off
    // (kListenForVoice), because crosstalk used to answer it to itself.
    if (s_micReady) {
      size_t bytesRead = 0;
      const esp_err_t err = i2s_channel_read(s_rx, samples, sizeof(samples), &bytesRead, pdMS_TO_TICKS(30));
      s_rxBytes = (err == ESP_OK) ? (uint32_t)bytesRead : 0xFFFFFFFFu;
      if (err == ESP_OK && bytesRead > 0) {
        const int count = (int)(bytesRead / sizeof(int16_t));
        double sum = 0;
        int peak = 0;
        for (int i = 0; i < count; ++i) {
          const int16_t raw = samples[i];
          const double v = raw;
          sum += v * v;
          const int a = (raw < 0 ? -raw : raw);
          if (a > peak) {
            peak = a;
          }
        }
        s_peak = peak;
        const double rms = sqrt(sum / count);
        // Measured at the mic: her voice runs rms 450 (quiet moments)
        // to 12000 (loud syllables). Dividing by 120 spreads that whole
        // range over 0-100 -- the old rms*0.35 pinned everything above
        // rms 286 at the cap, which froze the mouth wide open.
        int level = (int)(rms / 120);
        if (level > 100) {
          level = 100;
        }
        s_level = level > s_level
            ? (s_level + level * 3) / 4    // attack: open with the syllable
            : (s_level + level * 2) / 3;   // release: fall briskly so the quiet
                                           // dips between syllables survive
      }
    } else {
      delay(20);
    }
  }
}

}  // namespace

bool begin() {
  i2c_master_bus_handle_t bus = display143::mainBus();
  if (!bus) {
    Serial.printf("audio143: no main I2C bus\n");
    return false;
  }

  i2c_device_config_t cfg = {};
  cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  cfg.scl_speed_hz = 300000;

  cfg.device_address = kEs8311Addr;
  if (i2c_master_bus_add_device(bus, &cfg, &s_es8311) != ESP_OK) {
    Serial.printf("audio143: ES8311 not found on I2C\n");
    return false;
  }
  cfg.device_address = kEs7210Addr;
  if (i2c_master_bus_add_device(bus, &cfg, &s_es7210) != ESP_OK) {
    Serial.printf("audio143: ES7210 (microphone) not found on I2C\n");
    s_es7210 = nullptr;
  }

  // READ THE REGISTERS BEFORE WE RESET THE CHIP. The ES8311 keeps its
  // registers across an ESP32 reset, so right after Waveshare's own
  // firmware has run, these are the PROVEN values -- the MCLK divider
  // included, which is the one thing a hand-written sequence always gets
  // wrong.
  {
    const uint8_t regs[] = {0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09,
                             0x0A, 0x0D, 0x0E, 0x12, 0x14, 0x31, 0x32, 0x44};
    Serial.printf("audio143: es8311 BEFORE reset:");
    for (uint8_t r : regs) {
      Serial.printf(" %02X=%02X", r, readReg(s_es8311, r));
    }
    Serial.println();
  }

  if (!es8311Begin()) {
    Serial.printf("audio143: ES8311 init failed\n");
    return false;
  }

  // I2S: the legacy driver, full duplex, 48 kHz / 16 bit, APLL for a
  // clean 256 fs MCLK.
  // ---- the I2S link, the way Waveshare sets it up ----
  // Their factory firmware logs "TDM Mode 1 bits:16/16 channel:2 mask:3":
  // the new I2S API in TDM mode, two slots of 16 bits (a 32-bit frame),
  // and an MCLK of 256 times the sample rate -- 12.288 MHz at 48 kHz,
  // which is the MCLK the ES8311's clock registers are set for. The
  // legacy driver cannot produce a TDM frame at all, and with it the
  // codec never sees the frame it expects.
  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chan_cfg.dma_desc_num = 8;
  chan_cfg.dma_frame_num = 320;
  chan_cfg.auto_clear = true;

  i2s_tdm_config_t rx_tdm = {};
  rx_tdm.clk_cfg = I2S_TDM_CLK_DEFAULT_CONFIG(kSampleRate);
  rx_tdm.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
  {
    // The macro expands to a braced initialiser, which C++ will not
    // assign directly, so copy it out of a const first.
    const i2s_tdm_slot_config_t rx_slot = I2S_TDM_PHILIPS_SLOT_DEFAULT_CONFIG(
        I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO,
        (i2s_tdm_slot_mask_t)(I2S_TDM_SLOT0 | I2S_TDM_SLOT1 | I2S_TDM_SLOT2 |
                              I2S_TDM_SLOT3));
    rx_tdm.slot_cfg = rx_slot;
    // Four slots, for the four microphones -- and, more importantly, the
    // transmit and receive channels of one TDM port share its clock, so
    // changing this changes the frame the speaker gets too. Two slots
    // here made the speaker go silent even though its own configuration
    // was untouched.
    rx_tdm.slot_cfg.total_slot = 4;
  }
  // The two data lines. Waveshare's own board configuration for this
  // board (src/codec_board/board_cfg.h, the table the vendor driver
  // parses at runtime) says:
  //
  //   i2s: {mclk: 38, bclk: 39, ws: 40, din: 42, dout: 41}
  //
  // and cfg_parse.c feeds "dout" straight into the ESP-IDF i2s
  // gpio_cfg.dout, which is the pin the ESP32 TRANSMITS on. So:
  //
  //   dout = 41  -> ESP32 TX -> the ES8311 (the DAC, to the speaker)
  //   din  = 42  -> ESP32 RX <- the ES7210 (the microphone ADC)
  //
  // The names in bsp_config.h (CODEC_I2S_DSDIN_PIN 41 /
  // CODEC_I2S_DSOUT_PIN 42) are from the CODEC's point of view -- the
  // codec's data-IN is the pin the ESP32 writes to -- and they agree.
  //
  // These were swapped (dout=42, din=41). The result was a silent
  // speaker and a dead microphone: the ESP32 drove the ES7210's data
  // line while trying to listen to it, and the ES8311, whose data-in
  // pin the ESP32 was only READING, never received a sample.
  rx_tdm.gpio_cfg.mclk = (gpio_num_t)38;
  rx_tdm.gpio_cfg.bclk = (gpio_num_t)39;
  rx_tdm.gpio_cfg.ws = (gpio_num_t)40;
  rx_tdm.gpio_cfg.dout = (gpio_num_t)41;
  rx_tdm.gpio_cfg.din = (gpio_num_t)42;
  rx_tdm.gpio_cfg.invert_flags.mclk_inv = false;
  rx_tdm.gpio_cfg.invert_flags.bclk_inv = false;
  rx_tdm.gpio_cfg.invert_flags.ws_inv = false;

  if (i2s_new_channel(&chan_cfg, nullptr, &s_rx) != ESP_OK) {
    Serial.printf("audio143: i2s_new_channel(rx) failed\n");
    return false;
  }
  if (i2s_channel_init_tdm_mode(s_rx, &rx_tdm) != ESP_OK) {
    Serial.printf("audio143: i2s_channel_init_tdm_mode(rx) failed\n");
    return false;
  }

  i2s_tdm_config_t tx_tdm = rx_tdm;
  {
    const i2s_tdm_slot_config_t tx_slot = I2S_TDM_PHILIPS_SLOT_DEFAULT_CONFIG(
        I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO,
        (i2s_tdm_slot_mask_t)(I2S_TDM_SLOT0 | I2S_TDM_SLOT1));
    tx_tdm.slot_cfg = tx_slot;
    tx_tdm.slot_cfg.total_slot = 2;   // a stereo pair for the speaker
  }

  if (i2s_new_channel(&chan_cfg, &s_tx, nullptr) != ESP_OK) {
    Serial.printf("audio143: i2s_new_channel(tx) failed\n");
    return false;
  }
  if (i2s_channel_init_tdm_mode(s_tx, &tx_tdm) != ESP_OK) {
    Serial.printf("audio143: i2s_channel_init_tdm_mode(tx) failed\n");
    return false;
  }

  // The TX-done event: how many bytes have actually left the chip.
  // It has to be registered BEFORE the channel is enabled -- the driver
  // refuses once the channel is running -- and the callback has to be
  // in IRAM because CONFIG_I2S_ISR_IRAM_SAFE is on.
  {
    i2s_event_callbacks_t txEvents = {};
    txEvents.on_sent = onTxSent;
    txEvents.on_send_q_ovf = onSendQovf;
    const esp_err_t err = i2s_channel_register_event_callback(s_tx, &txEvents, nullptr);
    Serial.printf("audio143: TX-done + queue-overflow callbacks %s\n",
                  err == ESP_OK ? "registered" : "FAILED");
    if (err != ESP_OK) {
      Serial.printf("audio143: no byte-exact playhead (err %d)\n", (int)err);
    }
  }

  // One lap of the DMA buffer circle. The bytes the writer hands over
  // come out of the speaker one lap later, and that lap is what the
  // playhead has to take off.
  {
    i2s_chan_info_t info = {};
    if (i2s_channel_get_info(s_tx, &info) == ESP_OK) {
      s_ringBytes = info.total_dma_buf_size;
    }
    Serial.printf("audio143: DMA ring %u bytes\n", (unsigned)s_ringBytes);
  }

  // The new API needs the channels enabled explicitly before any read or
  // write; without it every call fails with "the channel is not enabled".
  if (i2s_channel_enable(s_rx) != ESP_OK) {
    Serial.printf("audio143: i2s_channel_enable(rx) failed\n");
    return false;
  }
  if (i2s_channel_enable(s_tx) != ESP_OK) {
    Serial.printf("audio143: i2s_channel_enable(tx) failed\n");
    return false;
  }

  // The speaker amplifier. This board has no TCA9554 expander: the NS415
  // amplifier enable is a plain GPIO (46), and the codec's LDO enable is
  // GPIO 18.
  pinMode(display143::PIN_AMP_EN, OUTPUT);
  digitalWrite(display143::PIN_AMP_EN, HIGH);
  pinMode(display143::PIN_CODEC_LDO_EN, OUTPUT);
  digitalWrite(display143::PIN_CODEC_LDO_EN, HIGH);
  Serial.printf("audio143: amplifier enabled (GPIO%d), codec LDO on (GPIO%d)\n",
                display143::PIN_AMP_EN, display143::PIN_CODEC_LDO_EN);

  if (s_es7210) {
    s_micReady = es7210Begin() && es7210Start();
    Serial.printf("audio143: ES7210 mic %s\n", s_micReady ? "up" : "init failed");
    // Read the registers back so the wiring can be checked against the
    // vendor driver's expected values.
    Serial.printf("audio143: es7210 reg00=%02X reg01=%02X reg08=%02X reg11=%02X reg12=%02X\n",
                  readReg(s_es7210, kReg00), readReg(s_es7210, kReg01),
                  readReg(s_es7210, kReg08), readReg(s_es7210, kReg11),
                  readReg(s_es7210, kReg12));
    Serial.printf("audio143: es7210 reg40=%02X reg41=%02X reg43=%02X reg45=%02X reg4B=%02X reg4C=%02X\n",
                  readReg(s_es7210, kReg40), readReg(s_es7210, kReg41),
                  readReg(s_es7210, kReg43), readReg(s_es7210, kReg45),
                  readReg(s_es7210, kReg4B), readReg(s_es7210, kReg4C));
    Serial.printf("audio143: es7210 reg06=%02X reg47=%02X reg49=%02X\n",
                  readReg(s_es7210, kReg06), readReg(s_es7210, 0x47),
                  readReg(s_es7210, 0x49));
  }

  // The tone queue: beep() enqueues, the audio task drains it in order.
  // Created BEFORE the task starts, so a beep() from the face thread can
  // never find a null queue.
  s_toneQueue = xQueueCreate(8, sizeof(ToneReq));
  if (!s_toneQueue) {
    Serial.printf("audio143: tone queue alloc failed\n");
    return false;
  }

  // The audio task owns every I2S call from here on.
  if (xTaskCreate(audioTask, "audio", 4096, nullptr, 2, nullptr) != pdPASS) {
    Serial.printf("audio143: audio task failed to start\n");
    return false;
  }

  Serial.printf("audio143: ES8311 up, I2S 48 kHz 16 bit TDM, mic %s\n",
                s_micReady ? "up" : "absent");
  return true;
}

bool micReady() { return s_micReady; }

int micLevel() { return s_level; }

bool beep(uint16_t hz, uint16_t ms) {
  if (!hz || !ms || !s_toneQueue) {
    return false;
  }
  const ToneReq req = {hz, ms};
  // CHECK the send. A full queue (depth 8) means the tone was DROPPED, and
  // reporting "played" for a tone nobody heard is worse than reporting the
  // miss: the caller logs a gesture tone that never happened.
  if (xQueueSend(s_toneQueue, &req, 0) != pdTRUE) {
    Serial.printf("audio143: beep(%u,%u) DROPPED -- tone queue full\n",
                  (unsigned)hz, (unsigned)ms);
    return false;
  }
  return true;
}

uint32_t rxBytes() { return s_rxBytes; }

int rxPeak() { return s_peak; }

void requestSpeakerTest() {
  s_testPeak = 0;
  s_testDone = false;
  s_testRequested = true;
}

int speakerTestResult() { return s_testPeak; }

// True once the self-test has run to completion. The peak can legitimately
// be 0 (a silent room, or a mic that is not picking the tone up), so a
// caller cannot use the peak itself to mean "the test has finished".
bool speakerTestDone() { return s_testDone; }

// Open a phrase for streaming playback.
//
// totalBytes is the size of the WHOLE phrase, which the HTTP
// Content-Length header gives us before a single byte of the body has
// arrived. It is what the playhead law needs to know where the phrase
// ends, and it is also what lets the board refuse a phrase that could
// never fit in the ring.
bool beginPcmStream(size_t totalBytes, const WordTiming* words, size_t wordCount) {
  if (s_pcmBusy) {
    return false;
  }
  if (!s_pcmRing) {
    s_pcmRing = static_cast<uint8_t*>(heap_caps_malloc(kPcmRingBytes, MALLOC_CAP_SPIRAM));
    s_pcmLock = xSemaphoreCreateMutex();
    if (!s_pcmRing || !s_pcmLock) {
      Serial.printf("audio143: no PSRAM for the %u byte PCM ring\n",
                    (unsigned)kPcmRingBytes);
      s_pcmRing = nullptr;
      s_pcmLock = nullptr;
      return false;
    }
    Serial.printf("audio143: PCM ring %u bytes\n", (unsigned)kPcmRingBytes);
  }
  s_pcmRead = 0;
  s_pcmWrite = 0;
  s_pcmFill = 0;
  s_pcmPushed = 0;
  s_phraseTotal = totalBytes;
  s_pcmEnded = false;
  s_pcmBusy = true;
  s_pcmPlaying = false;
  s_pcmOpenedMs = millis();
  s_pcmFirstMs = 0;
  s_pcmPushedMs = 0;
  s_pcmDoneMs = 0;
  // The phrase's whole size is known before a byte of it has been
  // pushed, because the HTTP Content-Length header said so. That is
  // what the playhead law needs to know where the phrase ends.
  s_phraseBytes = (uint32_t)totalBytes;
  s_phraseActive = false;
  // The word track: where each word starts, how long it lasts and how
  // loud it is. It travels with the audio, because the board is the only
  // party that knows how far through the phrase it is.
  s_wordCount = 0;
  if (words && wordCount) {
    const size_t n = wordCount > kMaxWords ? kMaxWords : wordCount;
    for (size_t i = 0; i < n; ++i) {
      s_words[i] = words[i];
    }
    s_wordCount = n;
  }
  return true;
}

// Add bytes to the phrase that is being spoken.
//
// It BLOCKS while the ring is full. That is the point: the download is
// slowed to the speed the speaker plays at, so the board never has to
// hold more than the ring's worth of audio, and the network is never
// asked to run faster than the audio can be played.
size_t pushPcm(const uint8_t* data, size_t bytes) {
  size_t done = 0;
  while (done < bytes) {
    size_t room = 0;
    if (xSemaphoreTake(s_pcmLock, pdMS_TO_TICKS(1000)) == pdTRUE) {
      room = kPcmRingBytes - s_pcmFill;
      if (room > 0) {
        const size_t n = bytes - done < room ? bytes - done : room;
        const size_t first = kPcmRingBytes - s_pcmWrite;
        const size_t a = n < first ? n : first;
        memcpy(s_pcmRing + s_pcmWrite, data + done, a);
        if (n > a) {
          memcpy(s_pcmRing, data + done + a, n - a);
        }
        s_pcmWrite = (s_pcmWrite + n) % kPcmRingBytes;
        s_pcmFill += n;
        s_pcmPushed += n;
        done += n;
      }
      xSemaphoreGive(s_pcmLock);
    }
    if (room == 0) {
      // The ring is full: the speaker is behind. Wait for it.
      delay(2);
    }
  }
  return done;
}

// The last byte of the phrase has arrived.
void endPcmStream() {
  s_pcmEnded = true;
  s_pcmPushedMs = millis();
  // The playhead law needs the descriptor the phrase's LAST byte falls
  // in. The length came from the Content-Length header, so it is
  // normally already known -- but the anchor is only taken when the
  // first byte actually goes out, which may be after this call.
  if (!s_phraseBytes) {
    // The server did not say how long the phrase is, so the count of
    // what actually arrived is the best answer there is.
    s_phraseBytes = (uint32_t)s_pcmPushed;
  }
  if (s_phraseActive && s_phraseBytes) {
    s_phraseD1 = (uint32_t)((s_phraseP + s_phraseBytes - 1) / kDmaBufBytes);
  }
}

// Throw the phrase away: stop the speaker, empty the ring, and put the
// mouth back to rest.
void abortPcmStream() {
  if (s_pcmLock && xSemaphoreTake(s_pcmLock, pdMS_TO_TICKS(100)) == pdTRUE) {
    s_pcmRead = s_pcmWrite;
    s_pcmFill = 0;
    xSemaphoreGive(s_pcmLock);
  }
  s_pcmEnded = true;
  s_pcmBusy = false;
  s_pcmPlaying = false;
  s_speechLevel = 0;
  s_speechPeakMax = 0;
  s_phraseActive = false;
}

// True while a phrase is going out of the speaker.
//
// This is NOT the same as "a phrase is open": the board starts the
// download before it has any audio, and the mouth must not move before
// there is a sound to move it to.
bool speaking() { return s_pcmPlaying; }

// True while a phrase is open -- downloading or playing.
bool busy() { return s_pcmBusy; }

// How many times the speaker ran dry mid-phrase. Zero means the
// network kept up with the audio and the phrase played without a gap.
uint32_t underruns() { return s_pcmUnderruns; }

// The timings of the phrase that is playing, for the log:
//   0  the stream was opened
//   1  the first sound went out
//   2  the last byte arrived
// All three are milliseconds since the stream was opened.
uint32_t openedMs() { return s_pcmOpenedMs; }
uint32_t firstMs() { return s_pcmFirstMs; }
uint32_t pushedMs() { return s_pcmPushedMs; }

// When the LAST sound went out -- the end of playback.
//
// This is not the same as pushedMs(), which is when the last byte
// ARRIVED. With the pre-buffer gate the whole phrase can be on the
// board before the first sound goes out, so the two can be in either
// order, and "pushed - first" comes out as a huge unsigned number.
uint32_t doneMs() { return s_pcmDoneMs; }

// How far through the phrase the speaker is, in milliseconds.
//
// THE PLAYHEAD LAW, applied. Descriptor D of the phrase becomes audible
// at completion index D + drops_before_it + 9 (eight descriptors of DMA
// pipeline plus the one being filled). At the current completion count
// C, the descriptors heard are C - A + 1, clamped to the phrase's span.
// The bytes heard are the audible descriptors' worth minus the offset
// of the phrase's first byte inside its descriptor -- a phrase can
// start mid-descriptor when the previous audio did not end on a
// descriptor boundary.
uint32_t playheadMs() {
  if (!s_phraseActive) {
    return 0;
  }
  const uint32_t C = s_completions;
  if (C < s_phraseA) {
    return 0;
  }
  uint32_t audible = C - s_phraseA + 1;
  const uint32_t span = s_phraseD1 - s_phraseD0 + 1;
  if (audible > span) {
    audible = span;
  }
  uint64_t heard = (uint64_t)(s_phraseD0 + audible) * (uint64_t)kDmaBufBytes
                   - s_phraseP;
  if (heard > s_phraseBytes) {
    heard = s_phraseBytes;
  }
  // 48 kHz, 16 bit, stereo: 192000 bytes a second.
  return (uint32_t)(heard * 1000ULL / 192000ULL);
}

size_t wordCount() { return s_wordCount; }

bool wordAt(size_t index, WordTiming* out) {
  if (!out || index >= s_wordCount) {
    return false;
  }
  *out = s_words[index];
  return true;
}

// The mouth openness right now, 0..255.
//
// It comes from the WORD TRACK, not from the loudness of the audio: the
// mouth rises over the first third of the word, holds, and falls over
// the last third, so it opens and shuts once per word. Amplitude alone
// cannot do this -- TTS runs words together with no silence between
// them, so a loudness envelope never closes the mouth inside a phrase.
//
// THE VISIBLE FLOOR
// -----------------
// The panel is redrawn at 24 fps, so a word has to be open for about
// 90 ms before it can be seen at all. TTS words run from 40 ms ("a",
// "is") to half a second ("proper", "Anna"), and a 40 ms word would
// simply be missed. So a word's closing movement is stretched until
// the whole chomp is at least kMinOpenMs long.
//
// The LATEST WORD WINS
// --------------------
// The word that is animating is the last one that has started, not
// the first one that has not finished. That matters because of the
// stretch above: a stretched word runs past the end of its own
// window, and when the next word starts the newest one takes over
// rather than the old one finishing its long decay.
uint8_t mouthOpenness() {
  if (!s_phraseActive || !s_wordCount) {
    return 0;
  }
  const uint32_t ms = playheadMs();

  // The word that is animating: the last one that has started.
  size_t active = s_wordCount;
  for (size_t i = 0; i < s_wordCount; ++i) {
    if (s_words[i].startMs <= ms) {
      active = i;
    } else {
      break;
    }
  }

  if (active < s_wordCount) {
    const WordTiming& w = s_words[active];
    const uint32_t dur = w.durMs ? w.durMs : 1;
    // The mouth rises over the first of the word, stays open while the
    // word sounds, and falls over the last of it.
    float attack = (float)dur * 0.30f;
    float release = (float)dur * 0.35f;
    if (attack + release > (float)dur) {
      const float scale = (float)dur / (attack + release);
      attack *= scale;
      release *= scale;
    }
    // THE VISIBLE FLOOR: a word shorter than two frames would never be
    // seen, so the mouth stays open past the end of the word until the
    // whole chomp is long enough to show. The next word, if there is
    // one, cuts it short.
    float extra = 0.0f;
    if ((float)dur < (float)kMinOpenMs) {
      extra = (float)kMinOpenMs - (float)dur;
      release += extra;
    }
    const uint32_t fallStart = w.startMs + dur - (uint32_t)release;
    const uint32_t end = w.startMs + dur + (uint32_t)extra;
    if (ms >= end) {
      // This word's chomp is over.
      return 0;
    }
    float shape;
    if (ms < w.startMs + (uint32_t)attack) {
      shape = (float)(ms - w.startMs) / attack;
    } else if (ms < fallStart) {
      shape = 1.0f;
    } else {
      shape = 1.0f - (float)(ms - fallStart) / release;
    }
    if (shape < 0.0f) {
      shape = 0.0f;
    }
    shape = shape * shape * (3.0f - 2.0f * shape);   // smooth the corners
    int v = (int)(shape * (float)w.level);
    if (v < 0) {
      v = 0;
    } else if (v > 255) {
      v = 255;
    }
    return (uint8_t)v;
  }

  // In the gap between words the mouth is shut. A word that is about to
  // start gets a small lead-in so it does not snap open: the mouth
  // pre-opens as the word approaches.
  for (size_t i = 0; i < s_wordCount; ++i) {
    const WordTiming& w = s_words[i];
    if (w.startMs > ms) {
      const uint32_t lead = w.startMs - ms;
      if (lead < 60) {
        return (uint8_t)(255.0f * ((60.0f - (float)lead) / 60.0f) * 0.30f);
      }
      break;
    }
  }
  return 0;
}

// Which word the mouth is animating right now, or -1 when it is shut.
//
// This is for the log: the word index moving as the phrase plays is
// the proof that the mouth follows the words and not the clock.
int activeWord() {
  if (!s_phraseActive || !s_wordCount) {
    return -1;
  }
  const uint32_t ms = playheadMs();
  int active = -1;
  for (size_t i = 0; i < s_wordCount; ++i) {
    if (s_words[i].startMs <= ms) {
      active = (int)i;
    } else {
      break;
    }
  }
  return active;
}

int speechLevel() { return s_speechLevel; }

void setVolume(uint8_t pct) {
  s_volume = pct > 100 ? 100 : pct;
  if (s_es8311) {
    // Volume 0 = REAL silence: assert the DAC mute bits and write 0 to the
    // volume register. Guard the -1 so 0 cannot underflow to 255 (louder).
    uint8_t reg31 = readReg(s_es8311, 0x31);
    writeReg(s_es8311, 0x31,
             (s_volume == 0) ? (uint8_t)(reg31 | 0x60)
                             : (uint8_t)(reg31 & 0x9F));
    uint8_t dacVol = (s_volume == 0) ? 0
                                      : (uint8_t)(s_volume * 256 / 100 - 1);
    writeReg(s_es8311, 0x32, dacVol);
  }
}

}  // namespace audio143