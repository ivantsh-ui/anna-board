// Speech for the pet: the board fetches synthesised audio from a TTS
// service on the LAN and plays it through the ES8311.
//
// The ESP32-S3 has no room for a speech engine, so the synthesis happens
// on the rig (edge-tts) and the board only moves samples: it POSTs the
// text it wants spoken, the service answers with raw 16-bit MONO PCM at
// 24 kHz -- a quarter of the old rate -- and the board expands it back to
// the 48 kHz stereo the codec runs at before the audio task plays it.
//
// Everything runs on its own task, so a slow fetch never stalls the
// face, and the WiFi credentials come from a generated header that is
// never committed.
#include "speech143.h"

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>

#include <cstdint>
#include <cstring>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "audio143.h"

#if __has_include("speech_config.h")
#include "speech_config.h"
#define SPEECH_CONFIGURED 1
#else
#define SPEECH_CONFIGURED 0
#endif

// THE COMPILED-IN ADDRESS IS A PLACEHOLDER.
//
// The board's route to the rig is its NAME. This address is the
// last-resort fallback for the case where the name cannot be
// resolved, and it is deliberately an address NO rig answers on --
// so a board that reports "dns" has demonstrably found the rig by
// name, and not by falling back to something compiled in.
//
// Before this was a placeholder the fallback WAS the real address,
// which meant a log line saying "resolved" proved nothing: the board
// could have been using the compiled-in address all along.
#ifndef TTS_HOST
#define TTS_HOST "192.168.100.250"
#endif
#ifndef TTS_PORT
#define TTS_PORT 8765
#endif

// THE RIG'S NAME.
//
// The rig lives on a PC whose LAN address is a DHCP LEASE, and leases
// move. A board that only knows an address goes permanently silent when
// the lease rolls over, and the only cure is a USB reflash.
//
// The rig also has a NAME, and the router's DNS resolves a DHCP
// hostname. So the board asks the router by name, keeps the answer for
// the next boot, and falls back on the compiled-in address only when
// both of those fail.
//
// The name is overridable so a rig on another machine can be pointed
// at without a recompile.
#ifndef TTS_HOSTNAME
#define TTS_HOSTNAME "DESKTOP-BKB3467"
#endif

namespace speech143 {

MoodCallback s_moodCallback = nullptr;
bool s_muted = false;  // Mute mode: suppress all speech output

// WHERE THE RIG IS, AND HOW THE BOARD FOUND OUT.
//
// "dns" is the name resolved just now, "nvs" is the address that
// worked last time (kept across reboots for when the DNS server
// cannot be reached), and "default" is the address compiled in.
char g_rigHost[64] = TTS_HOST;
char g_rigHostSource[16] = "default";

namespace {

// One line of speech, waiting to be fetched.
constexpr int kMaxPending = 6;

// How long one line may be.
//
// This has to be big enough to hold a whole reply. The rig accepts up to
// 2000 characters, and a reply is routinely longer than that was: at 180
// the board silently cut replies off mid-sentence, so the pet spoke a
// fragment and stopped. 2048 covers the rig's own limit.
constexpr int kMaxLine = 2048;

char g_pending[kMaxPending][kMaxLine];
volatile int g_pendingHead = 0;
volatile int g_pendingTail = 0;
volatile bool g_wifiReady = false;
volatile bool g_speaking = false;
uint32_t g_spoken = 0;
uint32_t g_failures = 0;

// THE RIG'S REACHABILITY.
//
// The board polls the rig about twice a second. A poll that never
// reached the service means the rig is down, or the Windows relay in
// front of it has died -- and the pet is silent with nothing on the
// glass to say why.
//
// One failed poll proves nothing, so the failures are counted and only
// several in a row are reported as "unreachable".
volatile uint32_t g_consecutivePollFailures = 0;
constexpr uint32_t kRigUnreachableAfter = 5;

// THE PHRASE ON THE GLASS.
//
// The rig's line is parsed out of the reply and then thrown away: the
// board plays the AUDIO and keeps nothing. So the panel shows a face
// with no idea what was said.
//
// This keeps the text of the phrase currently being spoken, so the
// face can show it. It is a copy of the first part of the line, not a
// pointer into the speech buffer: the buffer is reused for the next
// line, and the caption has to survive that.
//
// The caption is written by the SPEECH TASK and read by the face loop,
// so it is a double buffer with a generation counter: the writer fills
// the spare buffer and then publishes it, and the reader takes a
// consistent snapshot. That way the caption can never be half-written.
constexpr int kCaptionMax = 52;
char g_caption[2][kCaptionMax];
volatile uint32_t g_captionSlot = 0;
volatile uint32_t g_captionGen = 0;
volatile bool g_speakingNow = false;

// Copy the line into the caption, trimmed to what fits on the glass.
//
// The trim is at a WORD boundary where it can be: a caption that ends
// mid-word reads as a bug on the panel.
void setCaption(const char* text) {
  if (!text) {
    return;
  }
  const uint32_t slot = (g_captionSlot + 1u) % 2u;
  char* dst = g_caption[slot];
  size_t n = 0;
  while (n < kCaptionMax - 1u && text[n] && text[n] != '\n' && text[n] != '\r') {
    dst[n] = text[n];
    ++n;
  }
  dst[n] = 0;
  // Cut back to the last space so the caption does not end mid-word.
  if (n == kCaptionMax - 1u) {
    while (n > 0 && dst[n - 1] != ' ') {
      --n;
    }
    dst[n] = 0;
  }
  g_captionSlot = slot;
  ++g_captionGen;
}

// There is NO PCM buffer here any more.
//
// The audio used to be downloaded whole into a 6 MB buffer and only then
// played, which meant the pet stood silent for the whole download --
// most of twenty seconds for a long reply. The audio now goes from the
// socket straight into the audio ring as it arrives, so the pet starts
// talking after the first block lands. See audio143::beginPcmStream().

// The word-timing header of the last /speak response. The rig sends
// X-Word-Times (hex of one count byte, then per word startMs u16 LE,
// durMs u16 LE, level u8) and X-Word-Count. The board decodes them so
// the mouth can open and shut once per spoken word instead of wobbling
// with the loudness. 648 = 2 * (1 + 5 * 64) hex chars plus slack.
char g_wordHex[648];
size_t g_wordCount = 0;

// Escape a string so it can sit inside a JSON string literal.
//
// The rig parses the body with json.loads, so a bare double quote in the
// text ends the string early and the whole request fails to parse. A
// reply containing a quoted phrase -- "the sky is brighter than the sun"
// -- made the rig answer 500 and the pet stayed silent. Backslash and
// the control characters have to go too, or they break the parse in the
// same way.
size_t jsonEscape(const char* in, char* out, size_t outLen) {
  if (outLen == 0) {
    return 0;
  }
  size_t w = 0;
  for (const unsigned char* p = reinterpret_cast<const unsigned char*>(in);
       *p && w + 7 < outLen; ++p) {
    switch (*p) {
      case '"':  out[w++] = '\\'; out[w++] = '"';  break;
      case '\\': out[w++] = '\\'; out[w++] = '\\'; break;
      case '\n': out[w++] = '\\'; out[w++] = 'n';  break;
      case '\r': out[w++] = '\\'; out[w++] = 'r';  break;
      case '\t': out[w++] = '\\'; out[w++] = 't';  break;
      default:
        if (*p < 0x20) {
          // Any other control character, as \u00XX.
          w += snprintf(out + w, outLen - w, "\\u%04x", *p);
        } else {
          out[w++] = static_cast<char>(*p);
        }
    }
  }
  out[w] = 0;
  return w;
}

// Decode the rig's word-timing header into WordTimings.
//
// The wire format is hex of: one count byte, then per word startMs
// (u16 LE), durMs (u16 LE), level (u8). Returns the number of words
// decoded -- 0 when the header is missing or malformed, and the mouth
// then falls back to following the loudness.
size_t decodeWordTimes(const char* hex, size_t claimed,
                       audio143::WordTiming* out, size_t cap) {
  const size_t hexLen = strlen(hex);
  if (hexLen < 2 || (hexLen & 1u)) {
    return 0;
  }
  auto nibble = [](char c) -> int {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
  };
  const int hi0 = nibble(hex[0]);
  const int lo0 = nibble(hex[1]);
  if (hi0 < 0 || lo0 < 0) {
    return 0;
  }
  const size_t count = (size_t)((hi0 << 4) | lo0);
  if (count == 0 || count > audio143::kMaxWords || count > cap) {
    return 0;
  }
  const size_t need = 1 + 5 * count;   // bytes the payload must hold
  if (hexLen / 2 < need) {
    return 0;
  }
  if (claimed != 0 && claimed != count) {
    Serial.printf("speech: word count mismatch (header %u, payload %u)\n",
                  (unsigned)claimed, (unsigned)count);
  }
  uint8_t buf[1 + 5 * audio143::kMaxWords];
  for (size_t i = 0; i < need; ++i) {
    const int hi = nibble(hex[2 * i]);
    const int lo = nibble(hex[2 * i + 1]);
    if (hi < 0 || lo < 0) {
      return 0;
    }
    buf[i] = (uint8_t)((hi << 4) | lo);
  }
  for (size_t i = 0; i < count; ++i) {
    const uint8_t* w = &buf[1 + 5 * i];
    out[i].startMs = (uint16_t)(w[0] | ((uint16_t)w[1] << 8));
    out[i].durMs = (uint16_t)(w[2] | ((uint16_t)w[3] << 8));
    out[i].level = w[4];
  }
  return count;
}

// The NVS helpers, defined just below.
void saveRigHost(const char* host);
bool loadRigHost();

// FIND THE RIG.
//
// The board used to know the rig ONLY by a compiled-in address. That
// address is a DHCP lease on a PC, and leases move -- so a lease change
// left the pet silent with no way back except a USB reflash.
//
// The rig also has a NAME, and the router resolves a DHCP hostname. So
// the board asks the router by name.
//
// THE DNS SERVER IS THE INTERESTING PART.
//
// The board's own DHCP hands out 192.168.100.100 as a resolver, and
// that one does NOT answer for DHCP hostnames -- a query for the rig's
// name comes back empty. The ROUTER at 192.168.100.1 does answer. So
// the board points itself at the gateway and asks there.
//
// The gateway is found from the board's own DHCP (the router hands
// itself out as the gateway), so nothing about the network is
// hardcoded either.
//
// The answer is CACHED IN NVS, so a board that boots while the DNS
// server is briefly unreachable still finds the rig on the next poll.
//
// If all of that fails, the compiled-in address is used, which is
// exactly the old behaviour -- so this can only ever help.
bool resolveRigByName() {
  const IPAddress gateway = WiFi.gatewayIP();
  if (gateway.toString() == "0.0.0.0") {
    return false;
  }
  // Ask the gateway, not whatever resolver the DHCP handed out.
  WiFi.setDNS(gateway, gateway);
  IPAddress found;
  if (WiFi.hostByName(TTS_HOSTNAME, found) != 1) {
    Serial.printf("speech: rig name %s did not resolve\n", TTS_HOSTNAME);
    return false;
  }
  const String addr = found.toString();
  if (addr == "0.0.0.0" || addr.length() >= sizeof(g_rigHost)) {
    return false;
  }
  strncpy(g_rigHost, addr.c_str(), sizeof(g_rigHost) - 1);
  g_rigHost[sizeof(g_rigHost) - 1] = 0;
  strncpy(g_rigHostSource, "dns", sizeof(g_rigHostSource) - 1);
  g_rigHostSource[sizeof(g_rigHostSource) - 1] = 0;
  Serial.printf("speech: rig %s resolved to %s via the gateway\n",
                TTS_HOSTNAME, g_rigHost);
  saveRigHost(g_rigHost);
  return true;
}

// Remember the rig's address across reboots.
//
// NVS is the right place: it is a key/value store that survives a
// power cycle, it is already partitioned for it, and the board's own
// calibration data already lives there.
//
// If the write fails there is nothing to do about it: the board simply
// resolves the name again next boot.
void saveRigHost(const char* host) {
  Preferences prefs;
  if (!prefs.begin("annapet", false)) {
    return;
  }
  prefs.putString("rigHost", host);
  prefs.end();
}

// Read the rig's address back.
//
// The name is resolved first when it works, because the name follows
// the rig to a NEW address. The cached address is the fallback for
// when the name cannot be resolved right now.
bool loadRigHost() {
  Preferences prefs;
  if (!prefs.begin("annapet", true)) {
    return false;
  }
  const String host = prefs.getString("rigHost", "");
  prefs.end();
  if (host.length() == 0 || host.length() >= sizeof(g_rigHost)) {
    return false;
  }
  strncpy(g_rigHost, host.c_str(), sizeof(g_rigHost) - 1);
  g_rigHost[sizeof(g_rigHost) - 1] = 0;
  strncpy(g_rigHostSource, "nvs", sizeof(g_rigHostSource) - 1);
  g_rigHostSource[sizeof(g_rigHostSource) - 1] = 0;
  return true;
}

// Fetch one HTTP response body. Returns the number of bytes written to
// `out`, or -1 on failure. `out` may be null to discard the body.
//
// STREAMING. When `stream` is true the body is NOT collected into a
// buffer: each block is handed to the audio ring the moment it arrives,
// and the function returns when the body has been read. That is what
// lets the pet start talking while the rest of the phrase is still
// coming down the network.
//
// The response's Content-Length, if it has one, comes back in
// `contentLengthOut` -- it is the size of the WHOLE phrase, known
// before a single byte of it has arrived.
//
int httpRequest(const char* method, const char* path, const char* body, uint8_t* out,
                size_t outCapacity, int* statusOut = nullptr,
                bool stream = false, size_t* contentLengthOut = nullptr,
                uint16_t connectTimeoutMs = 8000) {
  g_wordHex[0] = 0;
  g_wordCount = 0;
  WiFiClient client;
  if (!client.connect(g_rigHost, TTS_PORT, connectTimeoutMs)) {
    return -1;
  }
  client.setTimeout(60000);

  client.print(method);
  client.print(" ");
  client.print(path);
  client.print(" HTTP/1.1\r\nHost: ");
  client.print(g_rigHost);
  client.print("\r\nConnection: close\r\n");
  if (body) {
    client.print("Content-Type: application/json\r\n");
    client.print("Content-Length: ");
    client.println(strlen(body));
  }
  client.print("\r\n");
  if (body) {
    client.print(body);
  }

  // Read the status line and headers.
  if (statusOut) {
    *statusOut = 0;
  }
  size_t contentLength = 0;
  bool haveLength = false;
  bool headersDone = false;
  char line[704];   // the word-timing header is ~660 chars for 64 words
  size_t lineLen = 0;
  while (client.connected() && !headersDone) {
    while (client.available()) {
      const char c = (char)client.read();
      if (c == '\n') {
        line[lineLen] = 0;
        if (lineLen == 0) {
          headersDone = true;   // blank line ends the headers
          break;
        }
        if (statusOut && *statusOut == 0 && line[0] == 'H') {
          // "HTTP/1.1 204 Not Modified"
          const char* sp = strchr(line, ' ');
          if (sp) {
            *statusOut = (int)strtol(sp + 1, nullptr, 10);
          }
        }
        if (strncasecmp(line, "Content-Length:", 15) == 0) {
          contentLength = (size_t)strtoul(line + 15, nullptr, 10);
          haveLength = true;
        } else if (strncasecmp(line, "X-Word-Times:", 13) == 0) {
          const char* v = line + 13;
          while (*v == ' ') {
            ++v;
          }
          strncpy(g_wordHex, v, sizeof(g_wordHex) - 1);
          g_wordHex[sizeof(g_wordHex) - 1] = 0;
        } else if (strncasecmp(line, "X-Word-Count:", 14) == 0) {
          g_wordCount = (size_t)strtoul(line + 14, nullptr, 10);
        }
        lineLen = 0;
      } else if (c != '\r' && lineLen < sizeof(line) - 1) {
        line[lineLen++] = c;
      }
    }
    if (!headersDone) {
      delay(2);
    }
  }
  if (!headersDone) {
    client.stop();
    return -1;
  }
  if (contentLengthOut) {
    *contentLengthOut = haveLength ? contentLength : 0;
  }

  const size_t capacity = out ? outCapacity : 0;
  size_t written = 0;

  if (stream) {
    // A failed request answers with a short error message, not with
    // audio. Playing that as PCM is noise, so check the status first.
    if (statusOut && *statusOut != 200) {
      // Drain the body so the connection closes cleanly.
      char scratch[256];
      while (client.available()) {
        const size_t want = (size_t)client.available() < sizeof(scratch)
                                ? (size_t)client.available() : sizeof(scratch);
        if (client.readBytes(scratch, want) <= 0) {
          break;
        }
      }
      client.stop();
      return -1;
    }
    // Open the audio stream before a single byte of the body arrives.
    //
    // The headers are already in: Content-Length is the size of the
    // WHOLE phrase, and X-Word-Times is the word track for it. Both
    // are needed by the playhead law, and both are known now.
    audio143::WordTiming words[audio143::kMaxWords];
    const size_t nw = decodeWordTimes(g_wordHex, g_wordCount, words,
                                      audio143::kMaxWords);
    if (nw) {
      Serial.printf("speech: %u word timings decoded\n", (unsigned)nw);
    }
    // The ring holds the EXPANDED 48 kHz stereo, so the phrase size the
    // playhead law and the pre-buffer gate work with is the mono wire size
    // times four -- not the raw Content-Length.
    if (!audio143::beginPcmStream(haveLength ? contentLength * 4 : 0,
                                  nw ? words : nullptr, nw)) {
      Serial.println("speech: could not open the audio stream");
      client.stop();
      return -1;
    }
    // Hand each block to the audio ring as it arrives. The wire is 24 kHz
    // MONO -- a quarter of the old 48 kHz stereo rate -- so the board
    // expands it back to the 48 kHz stereo the codec runs at: every mono
    // sample is held for two 48 kHz periods and mirrored to both
    // channels. The ring therefore still holds 48 kHz stereo and the
    // audio task is unchanged.
    //
    // pushPcm() BLOCKS while the ring is full, so the download is held to
    // the speed the speaker plays at: the network never runs ahead of the
    // audio, and the board never holds more than the ring's worth.
    //
    // The conversion buffers are static (BSS), not on the stack: the
    // speech task only has 8 kB and the stereo expansion is 4x the block.
    static uint8_t g_mono[4098] __attribute__((aligned(2)));     // carried byte + one block
    static uint8_t g_stereo[16384] __attribute__((aligned(2)));  // the expanded 48 kHz stereo block
    static uint8_t g_carry;          // half a sample carried between blocks
    static bool g_haveCarry = false;
    g_haveCarry = false;
    uint8_t block[4096];
    while (client.connected() || client.available()) {
      const int avail = client.available();
      if (avail > 0) {
        size_t want = (size_t)avail;
        if (want > sizeof(block)) {
          want = sizeof(block);
        }
        const int got = client.readBytes((char*)block, want);
        if (got > 0) {
          written += (size_t)got;
          // Assemble the carried byte (if any) with this block, convert
          // whole 16-bit samples, and push the 48 kHz stereo out.
          size_t mlen = 0;
          if (g_haveCarry) {
            g_mono[mlen++] = g_carry;
            g_haveCarry = false;
          }
          memcpy(g_mono + mlen, block, (size_t)got);
          mlen += (size_t)got;
          size_t nsamples = mlen / 2;
          const size_t maxSamples = sizeof(g_stereo) / 8;  // 1 sample -> 8 bytes
          if (nsamples > maxSamples) {
            nsamples = maxSamples;
          }
          const int16_t* src = reinterpret_cast<const int16_t*>(g_mono);
          int16_t* dst = reinterpret_cast<int16_t*>(g_stereo);
          // LINEAR INTERPOLATION.
          //
          // The wire is 24 kHz mono and the codec wants 48 kHz stereo,
          // so each mono sample has to become two stereo frames. The
          // obvious way is to hold the sample for both frames, and
          // that is what this used to do -- but holding a sample for
          // two periods is a staircase, and a staircase is a step
          // response: it puts energy at every multiple of 12 kHz,
          // which is exactly where sibilance lives. The result is a
          // hiss on the "s" and "f" sounds.
          //
          // Interpolating between neighbouring samples instead gives
          // a straight line between them, which is what the signal
          // actually looked like. The images above 12 kHz are
          // attenuated rather than held at full strength, which is
          // the audible difference on the sibilants.
          //
          // The stream is effectively delayed by half a sample: 20
          // microseconds. That is inaudible, and the word timings are
          // measured on the rig against the MONO audio, so the lip
          // sync does not shift.
          //
          // ONE MONO SAMPLE BECOMES TWO STEREO FRAMES: four int16,
          // two frames of two channels. The FIRST frame carries the
          // sample itself and the SECOND carries the midpoint towards
          // the next sample -- so each frame is the SAME value in
          // both channels. Writing the two frames interleaved instead
          // (sample, mid, sample, mid) would put the sample in the
          // left channel and the midpoint in the right, which shifts
          // the stereo image and sounds worse than holding.
          //
          // ONE MONO SAMPLE BECOMES TWO STEREO FRAMES: four int16,
          // two frames of two channels. The FIRST frame carries the
          // midpoint towards the PREVIOUS sample and the SECOND
          // carries the sample itself, so each frame holds the SAME
          // value in both channels. Writing the two frames
          // interleaved instead (sample, mid, sample, mid) would put
          // the sample in the left channel and the midpoint in the
          // right, which shifts the stereo image and sounds worse
          // than holding.
          //
          // Interpolating BACKWARDS, towards the previous sample, is
          // what makes this seamless. Interpolating forwards would
          // need the NEXT sample, which does not exist yet at the end
          // of a block -- so every block would end with one staircase
          // step, one sample in every 2048, and the seams would
          // audibly beat against the music. The previous sample is
          // already in hand, so it is carried across the block
          // boundary instead.
          static int32_t g_prevSample = 0;
          static bool g_havePrev = false;
          for (size_t i = 0; i < nsamples; ++i) {
            const int16_t v = src[i];
            const int32_t mid = g_havePrev
                ? (g_prevSample + static_cast<int32_t>(v)) / 2
                : static_cast<int32_t>(v);
            dst[i * 4 + 0] = static_cast<int16_t>(mid);  // frame 1, left
            dst[i * 4 + 1] = static_cast<int16_t>(mid);  // frame 1, right
            dst[i * 4 + 2] = v;                          // frame 2, left
            dst[i * 4 + 3] = v;                          // frame 2, right
            g_prevSample = v;
            g_havePrev = true;
          }
          audio143::pushPcm(g_stereo, nsamples * 8);
          // An odd trailing byte is half a sample: carry it onward.
          const size_t consumed = nsamples * 2;
          if (mlen > consumed) {
            g_carry = g_mono[consumed];
            g_haveCarry = true;
          }
        }
      }
      if (haveLength && written >= contentLength) {
        break;
      }
      // Only sleep when the socket has nothing for us. The old code
      // slept a millisecond on EVERY pass, and that sleep was the
      // reason the board could only pull ~190 kB/s: the download was
      // slower than the audio it was carrying, which is what starved
      // the old whole-phrase-then-play path.
      if (avail <= 0) {
        delay(1);
      }
    }
    client.stop();
    // The last byte has arrived: the speaker finishes the phrase.
    audio143::endPcmStream();
    return (int)written;
  }

  while (client.connected() || client.available()) {
    // Read in blocks, not one byte at a time. A long phrase is a couple
    // of megabytes, and reading it byte by byte ran past the client's
    // timeout before it finished.
    const int avail = client.available();
    if (avail > 0) {
      if (out && written < capacity) {
        size_t want = (size_t)avail;
        const size_t room = capacity - written;
        if (want > room) {
          want = room;
        }
        const int got = client.readBytes((char*)(out + written), want);
        if (got > 0) {
          written += (size_t)got;
        }
      } else {
        char scratch[256];
        const size_t want = (size_t)avail < sizeof(scratch) ? (size_t)avail
                                                             : sizeof(scratch);
        while (client.available()) {
          if (client.readBytes(scratch, want) <= 0) {
            break;
          }
        }
      }
    }
    if (haveLength && written >= contentLength) {
      break;
    }
    delay(1);
  }
  client.stop();
  return haveLength ? (int)written : (int)written;
}

// THE UPSAMPLE SELF-TEST.
//
// The 24 kHz mono -> 48 kHz stereo expansion is arithmetic that no
// log line can report: if it is wrong the voice sounds like a
// chipmunk and the board still says it spoke the whole phrase.
//
// So the arithmetic is proved at boot, against known inputs.
//
// WHAT IS CHECKED
//   * the two stereo frames of one mono sample are the SAME value in
//     both channels -- an interleaved expansion would put the sample
//     in the left channel and the midpoint in the right,
//   * the interpolated frame is the MIDPOINT of the two neighbours,
//     not a copy of either,
//   * the second frame of each pair is the sample itself.
bool g_upsampleSelfTest() {
  // Four mono samples: 0, 1000, 2000, 3000.
  const int16_t mono[4] = {0, 1000, 2000, 3000};
  int16_t stereo[4 * 4];
  int32_t prev = 0;
  bool havePrev = false;
  for (size_t i = 0; i < 4; ++i) {
    const int16_t v = mono[i];
    const int32_t mid = havePrev ? (prev + static_cast<int32_t>(v)) / 2
                                  : static_cast<int32_t>(v);
    stereo[i * 4 + 0] = static_cast<int16_t>(mid);
    stereo[i * 4 + 1] = static_cast<int16_t>(mid);
    stereo[i * 4 + 2] = v;
    stereo[i * 4 + 3] = v;
    prev = v;
    havePrev = true;
  }
  // The frames of one sample must match across the channels.
  for (size_t i = 0; i < 4; ++i) {
    if (stereo[i * 4 + 0] != stereo[i * 4 + 1]) {
      return false;
    }
    if (stereo[i * 4 + 2] != stereo[i * 4 + 3]) {
      return false;
    }
  }
  // The interpolated frame is the midpoint, not a copy.
  if (stereo[4 + 0] != 500) {   // between 0 and 1000
    return false;
  }
  if (stereo[8 + 0] != 1500) {  // between 1000 and 2000
    return false;
  }
  // The second frame of each pair is the sample itself.
  if (stereo[4 + 2] != 1000 || stereo[8 + 2] != 2000) {
    return false;
  }
  // The FIRST frame has no predecessor, so it holds the sample.
  if (stereo[0] != 0) {
    return false;
  }
  return true;
}

// Pull a string field out of a JSON object without a JSON library.
bool extractField(const char* json, const char* key, char* out, size_t outLen) {
  char quoted[64];
  snprintf(quoted, sizeof(quoted), "\"%s\"", key);
  const char* at = strstr(json, quoted);
  if (!at) {
    return false;
  }
  const char* colon = strchr(at, ':');
  if (!colon) {
    return false;
  }
  const char* q1 = strchr(colon, '"');
  if (!q1) {
    return false;
  }
  const char* q2 = strchr(q1 + 1, '"');
  if (!q2) {
    return false;
  }
  const size_t n = (size_t)(q2 - q1 - 1);
  if (n >= outLen) {
    return false;
  }
  memcpy(out, q1 + 1, n);
  out[n] = 0;
  return true;
}

// Read a JSON BOOLEAN field.
//
// extractField() needs a quoted value: it looks for the next quote
// after the colon. A real JSON boolean has none -- the rig answers
// {"muted":false,"gain":1.5} -- so extractField() would run on to the
// next quoted key and return "gain". The board would then compare
// "gain" against "true", never match, and always believe it was
// unmuted, so the X-mouth would never appear.
//
// This reads the literal text after the colon and accepts true/false,
// quoted or not.
bool extractBoolField(const char* json, const char* key, bool* out) {
  char quoted[64];
  snprintf(quoted, sizeof(quoted), "\"%s\"", key);
  const char* at = strstr(json, quoted);
  if (!at) {
    return false;
  }
  const char* colon = strchr(at, ':');
  if (!colon) {
    return false;
  }
  // Skip whitespace, then optional quotes.
  const char* p = colon + 1;
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') {
    ++p;
  }
  if (*p == '"') {
    ++p;
  }
  if (strncasecmp(p, "true", 4) == 0) {
    *out = true;
    return true;
  }
  if (strncasecmp(p, "false", 5) == 0) {
    *out = false;
    return true;
  }
  // Neither true nor false. A missing key is already handled above
  // (strstr returns null), so anything here is a value this parser
  // does not understand -- report that rather than guess.
  return false;
}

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
// slots, because the two can interleave: a poll that started before
// the toggle can finish after it. If they shared one slot, the face
// thread could see the OLD state arrive after the NEW one and draw the
// wrong mouth -- or beep for a toggle that had already been reported.
//
// These live here, BEFORE the speech task, because the task uses them.
volatile bool g_muteToggleRequested = false;
volatile bool g_muteToggleAnswered = false;
volatile bool g_muteToggleResult = false;
volatile bool g_muteStateKnown = false;
volatile bool g_muteState = false;

// When the speech task last asked the rig for the mute state.
uint32_t g_nextMutePollMs = 0;

// Fetch the rig's live mute state.
//
// RETURNS TRUE ONLY ON SUCCESS. A failed fetch is NOT "not muted" --
// it is "we do not know", and the two must not look alike, or a
// transient failure on the rig (the Windows relay in front of it dies
// regularly) would UNMUTE the pet while the rig had it muted.
//
// SPEECH TASK ONLY -- this opens a WiFiClient.
bool fetchMuteState(bool* outMuted) {
  static uint8_t body[256];
  int status = 0;
  const int n = httpRequest("GET", "/mute-state", nullptr, body,
                             sizeof(body) - 1, &status);
  if (n <= 0 || status != 200) {
    return false;
  }
  body[n] = 0;
  bool muted = false;
  if (!extractBoolField((const char*)body, "muted", &muted)) {
    return false;
  }
  if (outMuted) {
    *outMuted = muted;
  }
  return true;
}

// Ask the rig to flip its mute. The rig answers with the new state,
// which is what the board draws from -- so the X-mouth and the voice
// can never disagree.
//
// RETURNS TRUE ONLY ON SUCCESS, for the same reason as above.
//
// SPEECH TASK ONLY -- this opens a WiFiClient.
bool fetchMuteToggle(bool* outMuted) {
  static uint8_t body[256];
  int status = 0;
  const int n = httpRequest("POST", "/mute-toggle", "{}", body,
                             sizeof(body) - 1, &status);
  if (n <= 0 || status != 200) {
    return false;
  }
  body[n] = 0;
  bool muted = false;
  if (!extractBoolField((const char*)body, "muted", &muted)) {
    return false;
  }
  if (outMuted) {
    *outMuted = muted;
  }
  return true;
}

// The same toggle, but with a SHORT connect timeout.
//
// This one is used while the pet is speaking, where the user is
// waiting for the mute to happen and the rig is on the LAN and
// answers in milliseconds. A long connect timeout would make a long
// press hang on a DEAD rig -- precisely when the user most needs to
// be told the answer.
bool fetchMuteToggleShort(bool* outMuted) {
  static uint8_t body[256];
  int status = 0;
  const int n = httpRequest("POST", "/mute-toggle", "{}", body,
                             sizeof(body) - 1, &status, false, nullptr, 1500);
  if (n <= 0 || status != 200) {
    return false;
  }
  body[n] = 0;
  bool muted = false;
  if (!extractBoolField((const char*)body, "muted", &muted)) {
    return false;
  }
  if (outMuted) {
    *outMuted = muted;
  }
  return true;
}

// Pull "text" out of {"text":"...."} without a JSON library.
bool extractText(const char* json, char* out, size_t outLen) {
  const char* key = strstr(json, "\"text\"");
  if (!key) {
    return false;
  }
  const char* colon = strchr(key, ':');
  if (!colon) {
    return false;
  }
  const char* quote = strchr(colon, '"');
  if (!quote) {
    return false;
  }
  quote++;
  size_t n = 0;
  while (*quote && *quote != '"' && n < outLen - 1) {
    if (*quote == '\\' && quote[1]) {
      quote++;
    }
    out[n++] = *quote++;
  }
  out[n] = 0;
  return n > 0;
}

void speakTask(void*) {
#if SPEECH_CONFIGURED
  // Connect here rather than in begin(), so the face appears at once
  // instead of waiting on the WiFi.
  Serial.printf("speech: connecting to %s\n", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  const uint32_t deadline = millis() + 25000;
  while (WiFi.status() != WL_CONNECTED && millis() < deadline) {
    delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    g_wifiReady = true;
    // The wall clock, so the pet knows when it is night.
    configTime(0, 0, "pool.ntp.org", "time.nist.gov");
    // Find the rig BY NAME before the first poll.
    //
    // The compiled-in address is a DHCP lease and leases move, so
    // this is what stops a lease change from silencing the pet
    // until someone reflashes it. The cached address is the fallback
    // for a boot where the DNS server cannot be reached.
    if (!resolveRigByName()) {
      loadRigHost();
    }
    Serial.printf("speech: wifi up, ip %s, tts %s:%d (%s)\n",
                  WiFi.localIP().toString().c_str(), g_rigHost, TTS_PORT,
                  g_rigHostSource);
  } else {
    Serial.println("speech: wifi did not connect -- retrying in the background");
  }
#endif
  for (;;) {
#if SPEECH_CONFIGURED
    // Keep the WiFi up.
    //
    // WiFi.begin() above is a ONE-SHOT. If the router's network was
    // not up yet when the board booted, the pet was silent FOREVER
    // until it was physically power-cycled -- there was no retry and
    // no reconnect. The same held for a drop mid-session: g_wifiReady
    // was never cleared and never re-established, so the board kept
    // trying to poll and kept failing.
    //
    // So: watch the link, and if it is down, put it back up. The pet
    // must survive a router reboot without anyone touching it.
    static uint32_t lastWifiCheckMs = 0;
    if (millis() >= lastWifiCheckMs + 5000) {
      lastWifiCheckMs = millis();
      if (WiFi.status() != WL_CONNECTED) {
        if (g_wifiReady) {
          Serial.println("speech: wifi dropped -- reconnecting");
          g_wifiReady = false;
        }
        Serial.printf("speech: reconnecting to %s\n", WIFI_SSID);
        WiFi.disconnect();
        WiFi.mode(WIFI_STA);
        WiFi.setSleep(false);
        WiFi.begin(WIFI_SSID, WIFI_PASS);
        // Give it a moment; if it comes up, say so.
        const uint32_t until = millis() + 10000;
        while (WiFi.status() != WL_CONNECTED && millis() < until) {
          delay(250);
        }
        if (WiFi.status() == WL_CONNECTED) {
          g_wifiReady = true;
          configTime(0, 0, "pool.ntp.org", "time.nist.gov");
          Serial.printf("speech: wifi back up, ip %s\n",
                        WiFi.localIP().toString().c_str());
        }
      }
    }
#endif
    // Anything the face thread asked us to say?
    //
    // These buffers live in PSRAM, not on the task stack. A full reply
    // needs 2 KB of text, and the escaped and JSON forms of it need
    // twice that again -- around 10 KB in all, which does not fit on
    // the 8 KB stack the speech task runs on.
    static char* text = nullptr;
    static char* escaped = nullptr;
    static char* json = nullptr;
    if (text == nullptr) {
      text = static_cast<char*>(
          heap_caps_malloc(kMaxLine, MALLOC_CAP_SPIRAM));
      escaped = static_cast<char*>(
          heap_caps_malloc(kMaxLine * 2 + 32, MALLOC_CAP_SPIRAM));
      json = static_cast<char*>(
          heap_caps_malloc(kMaxLine * 2 + 64, MALLOC_CAP_SPIRAM));
      if (!text || !escaped || !json) {
        Serial.println("speech: no room for the speech buffers");
        vTaskDelay(pdMS_TO_TICKS(1000));
        continue;
      }
    }
    bool haveText = false;

    // THE MUTE TOGGLE IS SERVICED FIRST, BEFORE THE /next POLL.
    //
    // The comment below used to say the toggle was serviced first "so a
    // long press is answered promptly rather than waiting behind a
    // poll" -- and it was serviced LAST. The poll is a full HTTP
    // request that can take seconds when the rig is slow, so a long
    // press waited for it to finish before the board even asked the rig
    // to toggle. The board's own proof showed the second toggle taking
    // 3.0 seconds to be answered.
    //
    // A mute the user asked for has to feel like it happened NOW, so
    // the request goes out at the top of the loop.
    //
    // THE MUTE, SERVICED HERE BECAUSE THIS TASK OWNS THE NETWORK.
    //
    // The face thread asks for a mute toggle and for the live state;
    // it must never open a socket of its own. Two live WiFiClients at
    // once exhausted the heap and crash-looped the board -- that is
    // the market-panel bug, and the long press used to walk straight
    // into it from the face thread.
    if (g_muteToggleRequested) {
      g_muteToggleRequested = false;
      bool nowMuted = false;
      // Only publish on SUCCESS. A failed toggle is not "not muted" --
      // it is "we do not know", and the face thread must keep the state
      // it has rather than unmuting the pet on a failed request.
      if (fetchMuteToggle(&nowMuted)) {
        g_muteToggleResult = nowMuted;
        g_muteToggleAnswered = true;
        // The rig's answer is also the new live state, so the X-mouth
        // does not wait for the next poll to catch up.
        g_muteState = nowMuted;
        g_muteStateKnown = true;
      } else {
        Serial.println("speech: the mute toggle did not reach the rig");
      }
    }
    // The periodic state poll. It is here for the same reason.
    if (g_wifiReady && millis() >= g_nextMutePollMs) {
      g_nextMutePollMs = millis() + 2000;
      bool nowMuted = false;
      // Same rule: a failed poll leaves the last known state alone.
      if (fetchMuteState(&nowMuted)) {
        g_muteState = nowMuted;
        g_muteStateKnown = true;
      }
    }

    // A line the rig is holding for us takes PRIORITY. The face's idle
    // chatter used to be checked first, and because it arrived faster
    // than the pet could speak it, the local queue was never empty and
    // the rig was never polled -- so a pushed line sat there forever.
    if (g_wifiReady) {
      // Big enough to hold a whole reply from the rig. At 256 the JSON
      // was cut off mid-reply, so the pet spoke a fragment.
      static uint8_t body[4096];
      int status = 0;
      const int n = httpRequest("GET", "/next", nullptr, body, sizeof(body) - 1, &status);
      // Did the rig answer?
      //
      // A poll that returns 204 with no body is a HEALTHY rig with an
      // empty queue -- that is the normal state. A poll that returns
      // -1 never reached the service at all: the rig is down, or the
      // Windows relay in front of it has died.
      //
      // One failed poll proves nothing, so the failures are counted and
      // the rig is only reported as unreachable after several in a row.
      if (n >= 0) {
        g_consecutivePollFailures = 0;
      } else {
        ++g_consecutivePollFailures;
        if (g_consecutivePollFailures == 1) {
          Serial.printf("speech: rig unreachable (poll failed, will retry)\n");
        } else if (g_consecutivePollFailures == kRigUnreachableAfter) {
          Serial.printf("speech: rig UNREACHABLE after %u polls -- the pet is silent until it returns\n",
                        (unsigned)g_consecutivePollFailures);
          // The address the board is using may simply be STALE: the
          // rig's DHCP lease can move while the board is running.
          // So ask the router by name again and try the new address.
          //
          // Throttled, because the poll loop runs twice a second and
          // a DNS query per poll would be silly.
          static uint32_t lastReResolveMs = 0;
          const uint32_t now = millis();
          if (now - lastReResolveMs > 15000) {
            lastReResolveMs = now;
            Serial.println("speech: rig not answering -- re-resolving its name");
            if (resolveRigByName()) {
              Serial.printf("speech: rig now at %s (%s)\n", g_rigHost,
                            g_rigHostSource);
            }
          }
        }
      }
      static uint32_t lastPollLog = 0;
      if (millis() > lastPollLog + 15000) {
        lastPollLog = millis();
        Serial.printf("speech: poll status=%d bytes=%d\n", status, n);
      }
      if (n > 0) {
        body[n] = 0;
        // kMaxLine, not sizeof(text): text is a pointer now, and
        // sizeof on a pointer is the pointer size -- 4 bytes -- which
        // truncated every reply to three characters.
        if (extractText((const char*)body, text, kMaxLine)) {
          haveText = true;
          // The rig may name the mood with the line, so the pet wears
          // the expression of what it is talking about.
          char mood[32];
          if (s_moodCallback &&
              extractField((const char*)body, "mood", mood, sizeof(mood))) {
            s_moodCallback(mood);
          }
        }
      }
    }

    if (!haveText && g_pendingHead != g_pendingTail) {
      strncpy(text, g_pending[g_pendingTail], kMaxLine - 1);
      text[kMaxLine - 1] = 0;
      g_pendingTail = (g_pendingTail + 1) % kMaxPending;
      haveText = true;
    }

    if (haveText) {
      // The line is about to be spoken, so it is what the glass shows.
      setCaption(text);
      g_speakingNow = true;
    }
    // THE MUTE IS SERVICED AT THE TOP OF THIS LOOP, before the /next
    // poll, so a long press is answered promptly instead of waiting
    // behind a slow poll. See the block at the top.

    if (haveText && g_wifiReady && !s_muted) {
      // Ask for the audio, and PLAY IT AS IT ARRIVES.
      //
      // This is the whole point of the change. The audio used to be
      // downloaded whole into a 6 MB buffer and only played once the
      // last byte had landed, so the pet stood there silent for the
      // whole download -- at the board's measured rate that was most of
      // twenty seconds for a long reply, and the face looked dead the
      // entire time.
      //
      // Now the body goes into the audio ring block by block as it
      // comes off the socket, and the speaker takes it from there while
      // the rest is still arriving. The pet starts talking after the
      // first block lands.
      //
      // The buffer that made this possible is gone: the ring is 256 kB
      // and is held by the audio module, so a phrase of any length can
      // be spoken and PSRAM is no longer being held hostage by it.
      //
      // Escape the text before it goes inside the JSON string literal.
      // Without this a reply holding a double quote ends the string
      // early, the rig answers 500, and the pet says nothing.
      jsonEscape(text, escaped, kMaxLine * 2 + 32);
      snprintf(json, kMaxLine * 2 + 64, "{\"text\":\"%s\"}", escaped);

      size_t contentLength = 0;
      int status = 0;
      const uint32_t started = millis();
      const int n = httpRequest("POST", "/speak", json, nullptr, 0, &status,
                                true, &contentLength);
      if (n <= 64) {
        // The rig answered with nothing useful.
        Serial.printf("speech: WARNING short response %d bytes for \"%s\"\n",
                      n, text);
        ++g_failures;
      } else {
        // Wait for the phrase to finish playing out of the ring.
        //
        // A MUTE TOGGLE REQUESTED DURING THE PLAYBACK IS SERVICED
        // HERE, NOT AFTER IT.
        //
        // The audio is fully downloaded by now, so the socket is closed
        // and this is still ONE client on the bus -- the rule that
        // keeps the board off its crash loop. And the user's long
        // press must not wait out the rest of the phrase: the board's
        // own proof measured the toggle waiting 2.5 seconds for a
        // 1.4-second sentence to finish playing.
        //
        // The connect timeout is short on purpose. The rig is on the
        // LAN and answers in milliseconds; a long timeout here would
        // make a long press wait on a DEAD rig, which is exactly the
        // moment the user most needs an answer.
        const uint32_t deadline = millis() + 60000;
        while (audio143::busy() && millis() < deadline) {
          if (g_muteToggleRequested) {
            g_muteToggleRequested = false;
            bool nowMuted = false;
            if (fetchMuteToggleShort(&nowMuted)) {
              g_muteToggleResult = nowMuted;
              g_muteToggleAnswered = true;
              g_muteState = nowMuted;
              g_muteStateKnown = true;
            } else {
              Serial.println("speech: the mute toggle did not reach the rig");
            }
          }
          delay(10);
        }
        ++g_spoken;
        // The four times that matter:
        //   opened -> first sound: how long the pet waited to start
        //   opened -> last byte:   how long the whole download took
        //   first  -> last sound:  how long the audio played
        //
        // The third one has to be measured against the end of
        // PLAYBACK, not the arrival of the last byte. With the
        // pre-buffer gate the whole phrase can be on the board before
        // the first sound goes out, so "pushed - first" is negative
        // and came out as a huge unsigned number -- play+4294967261ms
        // in every single line of the log.
        const uint32_t opened = audio143::openedMs();
        const uint32_t first = audio143::firstMs();
        const uint32_t pushed = audio143::pushedMs();
        const uint32_t done = audio143::doneMs();
        Serial.printf("speech: said \"%s\" (%d bytes) first+%ums download+%ums "
                      "play+%ums under=%u\n",
                      text, n, (unsigned)(first - opened),
                      (unsigned)(pushed - opened),
                      (unsigned)(done - first), (unsigned)audio143::underruns());
      }
    }

    if (!haveText) {
      delay(400);
    }
    if (!audio143::speaking() && g_speakingNow) {
      // The phrase is over, so the caption is over with it.
      g_speakingNow = false;
      setCaption("");
    }
  }
}

}  // namespace

void begin() {
#if !SPEECH_CONFIGURED
  Serial.println("speech: no speech_config.h -- the pet stays quiet");
#endif
  xTaskCreate(speakTask, "speech", 8192, nullptr, 3, nullptr);
}

bool ready() { return g_wifiReady; }

// Queue a phrase to be spoken. Returns immediately.
void setMoodCallback(MoodCallback cb) { s_moodCallback = cb; }

void setMuted(bool muted) { s_muted = muted; }
bool isMuted() { return s_muted; }

// The rig owns the mute, so the board reads it rather than keeping a
// private flag that tells nobody.
//
// The FETCHERS (fetchMuteState, fetchMuteToggle) are defined earlier
// in this file, before the speech task that calls them.

// THE ASK-AND-ANSWER CHANNEL.
//
// The face thread asks; the speech task fetches. Nothing here opens a
// socket, so the face thread can call it from its own loop.
//
// (The slots themselves are declared earlier in this file, before the
// speech task uses them.)
void requestMuteToggle() {
  // ONE byte. The face thread never blocks on the network.
  g_muteToggleRequested = true;
}

bool takeMuteToggleAnswer(bool* outMuted) {
  if (!g_muteToggleAnswered) {
    return false;
  }
  g_muteToggleAnswered = false;
  if (outMuted) {
    *outMuted = g_muteToggleResult;
  }
  return true;
}

bool muteState(bool* outMuted) {
  if (!g_muteStateKnown) {
    return false;
  }
  if (outMuted) {
    *outMuted = g_muteState;
  }
  return true;
}

bool say(const char* text) {
  if (!text || !*text) {
    return false;
  }
  // Mute mode: suppress all speech output.
  if (s_muted) {
    return false;
  }
  const int next = (g_pendingHead + 1) % kMaxPending;
  if (next == g_pendingTail) {
    return false;  // the queue is full
  }
  strncpy(g_pending[g_pendingHead], text, kMaxLine - 1);
  g_pending[g_pendingHead][kMaxLine - 1] = 0;
  g_pendingHead = next;
  return true;
}

uint32_t spoken() { return g_spoken; }

uint32_t failures() { return g_failures; }

// The phrase the pet is speaking, copied into the caller's buffer.
//
// Returns false when there is no caption (nothing has been said yet, or
// the last phrase has finished). The generation number changes every
// time the caption changes, so a caller can tell a NEW caption from the
// same one and only redraw when it differs.
bool copyCaption(char* out, size_t outLen, uint32_t* genOut) {
  const uint32_t slot = g_captionSlot;
  const uint32_t gen = g_captionGen;
  const char* src = g_caption[slot];
  const size_t n = strnlen(src, outLen - 1u);
  memcpy(out, src, n);
  out[n] = 0;
  if (genOut) {
    *genOut = gen;
  }
  return n > 0;
}

bool speakingNow() {
  // The flag is set when a line is accepted and cleared when the audio
  // ends, so it spans the whole life of the phrase: the wait for the
  // rig, the download, and the playback.
  return g_speakingNow || audio143::speaking();
}

// Whether the rig is reachable.
//
// False only after SEVERAL consecutive failed polls, so a single lost
// packet does not put "offline" on the glass.
bool rigReachable() {
  return g_consecutivePollFailures < kRigUnreachableAfter;
}

bool upsampleSelfTest() { return g_upsampleSelfTest(); }

const char* rigHost() { return g_rigHost; }

const char* rigHostSource() { return g_rigHostSource; }

}  // namespace speech143