/*
 * esp8266-iq probe v4: serial-driven memory/register probe.
 *
 * Print-before-read protocol: the firmware prints the address it is about to
 * access before it touches it. A bus exception on an unmapped address kills
 * the board with that address as the last thing it said, the auto-reset
 * circuit brings it back, and the host knows exactly where the hole is.
 *
 * Commands (one per line, text):
 *   p aaaaaaaa          peek:  prints "P aaaaaaaa=vvvvvvvv"
 *   P aaaaaaaa vvvvvvvv poke:  prints "W aaaaaaaa=vvvvvvvv(old oooooooo)"
 *   d aaaaaaaa llllllll binary dump: prints "D aaaaaaaa llllllll", then llll
 *                       raw bytes, then "\r\n"
 *   s                   status line
 *   b bbbbbbb           switch baud
 * Banner "esp8266-iq probe v4" followed by "READY" after every boot.
 */
#include <Arduino.h>
#include <ESP8266WiFi.h>

// Capture storage pinned at .data start (the adctrig engine writes DRAM from
// 0x3FFE8000; everything else must sit above it, so the link order puts this
// object first). Checked and reported in the status line.
#ifdef MC_ROLE
#define RF_CAPTURE_WORDS 1728
#endif
#ifndef RF_CAPTURE_WORDS
#define RF_CAPTURE_WORDS 2048
#endif
volatile uint32_t capBuffer[RF_CAPTURE_WORDS + 16] __attribute__((section(".data"), aligned(4), used));

// known RF-interface registers (from the 2glora LoRa source work)
static const uint32_t TONE1 = 0x600005B8u;
static const uint32_t TONE2 = 0x600005BCu;
static const uint32_t TONE3 = 0x600005C4u;
static const uint32_t PBUS_CMD = 0x60000594u;
static const uint32_t PBUS_STAT = 0x600005A0u;
static const uint32_t RX_CTRL = 0x60009B08u;
// v2 forward declarations (constants defined with the radio experiments below)
static const uint32_t IQ_CTRL = 0x6000057Cu, IQ_I = 0x600005DCu, IQ_Q = 0x600005E0u,
                      IQ_POW = 0x600005E4u;
static const uint32_t RX_CTRL_STOP = 0x08000000u; // bit 27, start/stop_dig_rx
static const uint32_t CAP_CTRL = 0x3FF20E20u, CAP_STAT = 0x3FF20E24u, CAP_LAYOUT = 0x3FF20E4Cu;
static uint32_t captureBase();

static inline __attribute__((always_inline)) uint32_t rd32(uint32_t a) {
  uint32_t v;
  __asm__ volatile("memw" ::: "memory");
  v = *(volatile uint32_t *)a;
  __asm__ volatile("memw" ::: "memory");
  return v;
}

static inline __attribute__((always_inline)) void wr32(uint32_t a, uint32_t v) {
  *(volatile uint32_t *)a = v;
  __asm__ volatile("memw" ::: "memory");
}

static void banner() {
  Serial.printf_P(PSTR("\r\nesp8266-iq probe v4\r\n"));
  Serial.printf_P(PSTR("reset=%s\r\n"), ESP.getResetReason().c_str());
  Serial.printf_P(PSTR("READY\r\n"));
  Serial.flush();
}

static void status() {
  Serial.printf_P(PSTR("S cpu=%u heap=%u rst=%s\r\n"), ESP.getCpuFreqMHz(), ESP.getFreeHeap(),
                  ESP.getResetReason().c_str());
  Serial.printf_P(
      PSTR("S TONE1=%08x TONE2=%08x TONE3=%08x PBUS_CMD=%08x PBUS_STAT=%08x RX_CTRL=%08x\r\n"),
      rd32(TONE1), rd32(TONE2), rd32(TONE3), rd32(PBUS_CMD), rd32(PBUS_STAT), rd32(RX_CTRL));
  Serial.printf_P(PSTR("S CAP_CTRL=%08x CAP_STAT=%08x LAYOUT=%08x IQ_CTRL=%08x capbase=%08x\r\n"),
                  rd32(CAP_CTRL), rd32(CAP_STAT), rd32(CAP_LAYOUT), rd32(IQ_CTRL), captureBase());
}

// print the address first: if the read faults, the address is on the wire
static void peek(uint32_t addr) {
  Serial.printf_P(PSTR("P %08x="), addr);
  Serial.flush();
  const uint32_t v = rd32(addr);
  Serial.printf_P(PSTR("%08x\r\n"), v);
}

static void poke(uint32_t addr, uint32_t val) {
  const uint32_t old = rd32(addr); // may fault; address printed by caller below
  Serial.printf_P(PSTR("W %08x=%08x(old %08x)\r\n"), addr, val, old);
  wr32(addr, val);
}

static void dump(uint32_t addr, uint32_t len) {
  Serial.printf_P(PSTR("D %08x %08x\r\n"), addr, len);
  Serial.flush();
  uint32_t left = len;
  while (left) {
    const uint32_t chunk = left > 256 ? 256 : left;
    Serial.write(reinterpret_cast<const uint8_t *>(addr), chunk);
    Serial.flush(); // blocking; keeps the ordering with the trailing marker
    left -= chunk;
    addr += chunk;
    ESP.wdtFeed();
  }
  Serial.print(F("\r\n"));
  Serial.flush();
}

// hex dump with per-line CRC8: "H aaaaaaaa nnnn hhhh...hh cc". The host
// verifies each line and re-requests bad ones, so silent byte drops on the
// CH340 link cannot corrupt the capture silently.
static uint8_t crc8_line(const char *s, size_t n) {
  uint8_t c = 0x31;
  for (size_t i = 0; i < n; i++) {
    c ^= static_cast<uint8_t>(s[i]);
    for (int k = 0; k < 8; k++) {
      c = (c & 0x80) ? static_cast<uint8_t>((c << 1) ^ 0x07) : static_cast<uint8_t>(c << 1);
    }
  }
  return c;
}

static void dumpHex(uint32_t addr, uint32_t len) {
  char linebuf[192]; // 16 header + 128 payload + 4 crc/crlf, with headroom
  uint32_t left = len;
  while (left) {
    if (left < 4)
      break;
    const uint32_t words = left >= 16 ? 16 : left / 4;
    const uint32_t nbytes = words * 4;
    int n = snprintf(linebuf, sizeof(linebuf), "H %08x %04x ", addr, nbytes);
    const char *hexstart = linebuf + n;
    // word loads only: byte loads of ROM raise LoadStoreError on the 8266
    for (uint32_t i = 0; i < nbytes; i++) {
      const uint32_t w = *reinterpret_cast<volatile uint32_t *>(addr + (i & ~3u));
      n += snprintf(linebuf + n, sizeof(linebuf) - n, "%02x",
                    static_cast<unsigned>((w >> ((i & 3) * 8)) & 0xFF));
    }
    const uint8_t crc = crc8_line(hexstart, n - (hexstart - linebuf));
    n += snprintf(linebuf + n, sizeof(linebuf) - n, " %02x\r\n", crc);
    Serial.write(linebuf, n);
    addr += nbytes;
    left -= nbytes;
    ESP.wdtFeed();
  }
  Serial.print(F("H\r\n"));
  Serial.flush();
}

// loopback test source: the Wi-Fi PHY test-tone generator (the 2glora LoRa
// source register sequence), so the capture can be validated against a known
// RF signal without a second board
using SetTxClkFn = void (*)(int);
using SetAnaScaleFn = uint8_t (*)(uint8_t);
static const uint32_t ROM_SET_TXCLK_EN = 0x4000650Cu;
static const uint32_t ROM_SET_ANA_INF_TX_SCALE = 0x4000678Cu;

static bool pbusWrite(uint8_t select, uint8_t bank, uint16_t value) {
  uint32_t c = rd32(PBUS_CMD);
  c &= 0xFFFF0001u;
  c |= static_cast<uint32_t>(bank & 3u) << 14;
  c |= static_cast<uint32_t>(value & 0x1FFu) << 5;
  c |= static_cast<uint32_t>(select & 7u) << 2;
  c |= 2u;
  wr32(PBUS_CMD, c);
  const uint32_t start = micros();
  while (rd32(PBUS_STAT) & 0x80000000u) {
    if (micros() - start > 2500u) {
      return false;
    }
  }
  wr32(PBUS_CMD, rd32(PBUS_CMD) & ~2u);
  return true;
}

static void toneTx(uint32_t code) {
  wr32(RX_CTRL, rd32(RX_CTRL) | RX_CTRL_STOP); // manual mode: stop dig rx
  wr32(PBUS_CMD, rd32(PBUS_CMD) | 1u);         // PBUS manual latch
  pbusWrite(2, 1, 1);                          // tx xpd
  pbusWrite(7, 1, 95);
  pbusWrite(1, 1, 127);
  pbusWrite(6, 1, 127); // drives
  reinterpret_cast<SetTxClkFn>(ROM_SET_TXCLK_EN)(1);
  reinterpret_cast<SetAnaScaleFn>(ROM_SET_ANA_INF_TX_SCALE)(127);
  const uint32_t base = rd32(TONE1) & 0xF0000000u;
  const uint32_t word = base | (code & 0x3FFu) | ((224u & 0xFFu) << 10) | (1u << 18);
  wr32(TONE1, word);
  Serial.printf_P(PSTR("T TONE1=%08x\r\n"), rd32(TONE1));
}

static void toneOff() {
  wr32(TONE1, rd32(TONE1) & ~0x00040000u); // gate off
  reinterpret_cast<SetTxClkFn>(ROM_SET_TXCLK_EN)(0);
  pbusWrite(6, 1, 0);
  pbusWrite(1, 1, 12);
  pbusWrite(2, 1, 0);
  wr32(PBUS_CMD, rd32(PBUS_CMD) & ~1u);
  wr32(RX_CTRL, rd32(RX_CTRL) & ~RX_CTRL_STOP);
  Serial.printf_P(PSTR("T off\r\n"));
}

// tone without stopping the digital RX: the front-end stays where the AGC
// put it, so the capture sees the radiating carrier
static void toneTxLive(uint32_t code) {
  wr32(PBUS_CMD, rd32(PBUS_CMD) | 1u);
  pbusWrite(2, 1, 1);
  pbusWrite(7, 1, 95);
  pbusWrite(1, 1, 127);
  pbusWrite(6, 1, 127);
  reinterpret_cast<SetTxClkFn>(ROM_SET_TXCLK_EN)(1);
  reinterpret_cast<SetAnaScaleFn>(ROM_SET_ANA_INF_TX_SCALE)(127);
  const uint32_t base = rd32(TONE1) & 0xF0000000u;
  wr32(TONE1, base | (code & 0x3FFu) | ((224u & 0xFFu) << 10) | (1u << 18));
  Serial.printf_P(PSTR("T live TONE1=%08x\r\n"), rd32(TONE1));
}

static uint32_t parseHex(const char *s) { return strtoul(s, nullptr, 16); }

// ---- v2: radio experiments (adctrig capture engine, IQ estimator) ----
// Sources: ESPBoOm8266 (ESP8266_WebSDR_V4.ino), kaboom748/esp8266_WLAN_PHY,
// SP8ESA CW_CARRIER_TEST. Control words verified on those boards.
static const uint32_t CAP_ARM = 0x80000000u, CAP_DONE = 0x00040000u, CAP_PULSE = 0x00080000u;
static const uint32_t MAC_RX_CTRL = 0x3FF20004u, MAC_RX_EN = 0x80000000u;
// RX_CTRL_STOP lives with the forward declarations at the top

static bool wifiUp = false;
static uint32_t sentinel = 0x5AA50000u;
static uint32_t captureBase() { return reinterpret_cast<uint32_t>(&capBuffer[0]); }

static void wifiInit() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  wifi_station_set_auto_connect(0);
  wifi_set_sleep_type(NONE_SLEEP_T);
  wifiUp = wifi_set_channel(1);
  Serial.printf_P(PSTR("I wifi=%u ch=%u base=%08x\r\n"), wifiUp ? 1 : 0, wifi_get_channel(),
                  captureBase());
}

// one coherent I/Q measurement: window of n ADC samples (n=2^k), mode 0/1
static void iqEst(uint32_t n, uint32_t mode) {
  const uint32_t cfg = (rd32(IQ_CTRL) & 0x7FF80000u) | ((n - 1) << 2) | (mode ? (1u << 18) : 0u);
  wr32(IQ_CTRL, cfg);      // load window + mode
  wr32(IQ_CTRL, cfg | 1u); // enable
  wr32(IQ_CTRL, cfg | 3u); // start
  const uint32_t start = micros();
  uint32_t c = rd32(IQ_CTRL);
  while (!(c & (1u << 31)) && micros() - start < 50) {
    c = rd32(IQ_CTRL);
  }
  const int32_t si = static_cast<int32_t>(rd32(IQ_I));
  const int32_t sq = static_cast<int32_t>(rd32(IQ_Q));
  const uint32_t pw = rd32(IQ_POW);
  const uint32_t pow2 = rd32(0x60000580u), pow3 = rd32(0x60000584u), pow4 = rd32(0x60000588u),
                 pow5 = rd32(0x6000058Cu);
  wr32(IQ_CTRL, cfg); // stop
  Serial.printf_P(PSTR("E done=%u I=%d Q=%d P=%u s280=%08x s284=%08x s288=%08x s28c=%08x t=%u\r\n"),
                  (c >> 31) & 1u, si, sq, pw, pow2, pow3, pow4, pow5, micros() - start);
}

// raw ADC burst into capBuffer via the WDev capture engine; result words stay
// in place for the host to fetch with the hexdump command
static void capCapture(uint32_t n, unsigned window = 0, unsigned mode = 0) {
  unsigned cfg = (rd32(IQ_CTRL) & 0x7ff80000u) | (((window - 1) & 32767) << 2) | ((mode & 1) << 18);
  if (window) {
    wr32(IQ_CTRL, cfg);
    wr32(IQ_CTRL, cfg | 1);
  }
  if (!wifiUp) {
    Serial.printf_P(PSTR("C need wifi first\r\n"));
    return;
  }
  if (n == 0 || n > 2048) {
    n = 2048;
  }
  const uint32_t base = captureBase();
  if (base != 0x3ffe8000u)
    return;
  for (unsigned i = 2048; i < 2064; i++)
    capBuffer[i] = 0xcafe0000u + i;
  const uint32_t macrx = rd32(MAC_RX_CTRL);
  wr32(MAC_RX_CTRL, macrx & ~MAC_RX_EN); // borrow the RX gate
  const uint32_t rxc = rd32(0x60009B08u);
  wr32(0x60009B08u, rxc | RX_CTRL_STOP); // stop digital rx
  wr32(CAP_LAYOUT, 0x03020100u);
  for (uint32_t i = 0; i < 2048; i++) {
    wr32(base + i * 4u, sentinel ^ i);
  }
  wr32(CAP_CTRL, rd32(CAP_CTRL) & ~CAP_ARM);
  wr32(CAP_CTRL, (n + 1u) | 0x8000u); // count
  wr32(CAP_CTRL, rd32(CAP_CTRL) | CAP_ARM);
  const uint32_t armed = rd32(CAP_CTRL);
  wr32(CAP_CTRL, rd32(CAP_CTRL) | CAP_PULSE);
  wr32(CAP_CTRL, rd32(CAP_CTRL) & ~CAP_PULSE);
  if (window)
    wr32(IQ_CTRL, cfg | 3);
  const uint32_t start = micros();
  uint32_t done = rd32(CAP_CTRL);
  bool sawLow = !(armed & CAP_DONE) || !(done & CAP_DONE);
  while (!(done & CAP_DONE) && micros() - start < 150) {
    sawLow = true;
    done = rd32(CAP_CTRL);
  }
  const uint32_t stat = rd32(CAP_STAT);
  unsigned elapsed = micros() - start;
  unsigned vals[8] = {rd32(IQ_CTRL),    rd32(IQ_I),       rd32(IQ_Q),       rd32(IQ_POW),
                      rd32(0x60000580), rd32(0x60000584), rd32(0x60000588), rd32(0x6000058c)};
  if (window)
    wr32(IQ_CTRL, cfg);
  wr32(CAP_CTRL, rd32(CAP_CTRL) & ~CAP_ARM);
  uint32_t changed = 0, beyond = 0;
  for (uint32_t i = 0; i < n; i++) {
    changed += rd32(base + i * 4u) != (sentinel ^ i);
  }
  for (uint32_t i = n; i < 2048; i++) {
    beyond += rd32(base + i * 4u) != (sentinel ^ i);
  }
  wr32(MAC_RX_CTRL, macrx); // restore exact pre-capture values
  wr32(0x60009B08u, rxc);
  unsigned guard = 0;
  for (unsigned i = 2048; i < 2064; i++)
    guard += capBuffer[i] != 0xcafe0000u + i;
  Serial.printf_P(PSTR("C guard=%u low=%u elapsed=%u armed=%08x done=%08x stat=%08x changed=%u "
                       "beyond=%u n=%u t=%u base=%08x\r\n"),
                  guard, sawLow, elapsed, armed, done, stat, changed, beyond, n, micros() - start,
                  base);
  if (window) {
    Serial.print("V");
    for (auto x : vals)
      Serial.printf(" %08x", x);
    Serial.println();
  }
  sentinel += 0x10000u;
}

#include "gain.h"
#include "live.h"
#include "banks.h"
#ifdef RX_RELAY
#include "relay.h"
#endif
#ifdef RX_KISS
#include "packet_radio_8266.h"
#include <radio_app.h>
#else
void setup() {
  Serial.begin(115200);
  delay(20);
  banner();
}

static void handleLine(char *l); // defined below; parser first

static char line[96];
static size_t len = 0;

void loop() {
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      line[len] = 0;
      if (len) {
        handleLine(line); // declared below to keep the parser readable
      }
      len = 0;
      continue;
    }
    if (len + 1 < sizeof(line)) {
      line[len++] = c;
    }
  }
  ESP.wdtFeed();
}

#endif
static void handleLine(char *l) {
  char *save = nullptr;
  const char *cmd = strtok_r(l, " ", &save);
  if (!cmd)
    return;
  switch (cmd[0]) {
#ifdef RX_RELAY
  case 'R': {
    unsigned v[6] = {7, 250, 1, 0, 1500, 0};
    for (auto &x : v) {
      char *s = strtok_r(nullptr, " ", &save);
      if (s)
        x = parseHex(s);
    }
    runRelay(v[0], v[1], v[2], v[3], v[4], v[5]);
    break;
  }
#endif
  case 'y': {
    unsigned v[4] = {6, 640, 112, 0};
    for (auto &x : v) {
      char *s = strtok_r(nullptr, " ", &save);
      if (s)
        x = parseHex(s);
    }
    streamBanks(v[1], 0, v[2], v[0], true, v[3]);
    break;
  }
  case 'x': {
    unsigned v[3] = {1280, 4, 128};
    for (auto &x : v) {
      char *s = strtok_r(nullptr, " ", &save);
      if (s)
        x = parseHex(s);
    }
    streamBanks(v[0], v[1], v[2]);
    break;
  }
  case 'g': {
    char *a = strtok_r(nullptr, " ", &save), *m = strtok_r(nullptr, " ", &save);
    gain(a ? parseHex(a) : 255, m ? parseHex(m) : 0x184);
    break;
  }
  case 'j':
  case 'q':
  case 'm':
  case 'a':
  case 'r': {
    unsigned v[4] = {7, 640, 70, 16384};
    for (auto &x : v) {
      char *s = strtok_r(nullptr, " ", &save);
      if (s)
        x = parseHex(s);
    }
    receive(v[0], v[1], v[2], v[3], cmd[0] == 'a' || cmd[0] == 'm' || cmd[0] == 'j',
            cmd[0] == 'm' || cmd[0] == 'j', cmd[0] == 'q', cmd[0] == 'j');
    break;
  }
  case 'l': {
    unsigned v[4] = {256, 640, 0, 6};
    for (auto &x : v) {
      char *s = strtok_r(nullptr, " ", &save);
      if (s)
        x = parseHex(s);
    }
    live(v[0], v[1], v[2], v[3]);
    break;
  }
  case 's':
    status();
    break;
  case 'p': {
    const char *a = strtok_r(nullptr, " ", &save);
    if (a)
      peek(parseHex(a));
    break;
  }
  case 'P': {
    const char *a = strtok_r(nullptr, " ", &save);
    const char *v = strtok_r(nullptr, " ", &save);
    if (a && v) {
      const uint32_t addr = parseHex(a);
      const uint32_t val = parseHex(v);
      Serial.printf_P(PSTR("w %08x<=%08x\r\n"), addr, val); // before the read AND the write
      Serial.flush();
      poke(addr, val);
    }
    break;
  }
  case 'd': {
    const char *a = strtok_r(nullptr, " ", &save);
    const char *n = strtok_r(nullptr, " ", &save);
    if (a && n)
      dump(parseHex(a), parseHex(n));
    break;
  }
  case 'b': {
    const char *b = strtok_r(nullptr, " ", &save);
    if (b) {
      Serial.printf_P(PSTR("b %u\r\n"), parseHex(b));
      Serial.flush();
      delay(20);
      Serial.begin(parseHex(b));
    }
    break;
  }
  case 'h': {
    const char *a = strtok_r(nullptr, " ", &save);
    const char *n = strtok_r(nullptr, " ", &save);
    if (a && n)
      dumpHex(parseHex(a), parseHex(n));
    break;
  }
  case 'i':
    wifiInit();
    break;
  case 'e': {
    const char *a = strtok_r(nullptr, " ", &save);
    const char *m = strtok_r(nullptr, " ", &save);
    iqEst(a ? parseHex(a) : 1024, m ? parseHex(m) : 0);
    break;
  }
  case 'n': {
    const char *a = strtok_r(nullptr, " ", &save);
    if (a) {
      const int ch = static_cast<int>(parseHex(a));
      Serial.printf_P(PSTR("N ch=%u->%d\r\n"), wifi_get_channel(), wifi_set_channel(ch) ? ch : -1);
    }
    break;
  }
  case 't': {
    const char *a = strtok_r(nullptr, " ", &save);
    if (a)
      toneTx(parseHex(a));
    break;
  }
  case 'u': {
    const char *a = strtok_r(nullptr, " ", &save);
    if (a)
      toneTxLive(parseHex(a));
    break;
  }
  case 'T':
    toneOff();
    break;
  case 'c': {
    const char *a = strtok_r(nullptr, " ", &save);
    char *w = strtok_r(nullptr, " ", &save), *m = strtok_r(nullptr, " ", &save);
    capCapture(a ? parseHex(a) : 256, w ? parseHex(w) : 0, m ? parseHex(m) : 0);
    break;
  }
  default:
    Serial.printf_P(PSTR("?\r\n"));
    break;
  }
}
