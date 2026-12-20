#pragma once
#include "../../../lora/radio_profile.h"
extern "C" {
#include "../../../lora/lora_enc.h"
}
#define LRSRC_ATTR IRAM_ATTR
#define LRSRC_NOW() Pump::clock()
#define LRSRC_TONE_BASE() (*reinterpret_cast<volatile uint32_t *>(TONE1))
#define LRSRC_TONE_WRITE(word) (LRSRC_TONE_BASE() = (word))
#ifdef GLORA_PACKET_RADIO
#define LRSRC_TICK() do { WDT_FEED(); drainHostFifo(); } while (0)
#else
#define LRSRC_TICK() WDT_FEED()
#endif
#include "../../common/lora_source_8266.h"
#ifdef GLORA_IQ_TX
#include "../../common/dc.h"
#include "../../common/chirp.h"
#endif

// IQ capture is stopped. Reuse the start of its ring, leaving the received bytes separate.
struct FrameTx {
  lrsrc_state radio;
  uint16_t words[LORA_MAX_FRAME_SYMBOLS + 40];
  uint8_t symbols[LORA_MAX_FRAME_SYMBOLS];
};
static_assert(sizeof(FrameTx) <= 32768, "TX scratch");
static bool sendFrame(unsigned sf, unsigned split, const uint8_t *payload = relayPacket.data,
                      unsigned length = relayPacket.len, unsigned cr = 1, unsigned scale = 32) {
  FrameTx &tx = *new ((void *)buf) FrameTx{};
  unsigned n = lora_frame_symbols_sf(payload, length, cr, 1, sf,
                                     tx.symbols, sizeof tx.symbols);
  if (!n || n > sizeof tx.symbols)
    return false;
#ifdef GLORA_PACKET_RADIO
  unsigned k = GLORA_PREAMBLE;
#else
  unsigned k = 8;
#endif
  tx.words[k++] = 24;
  tx.words[k++] = 32;
  tx.words[k++] = 0x100;
  tx.words[k++] = 0x100;
  tx.words[k++] = 0x101;
  if (sf == 6)
    k += 2;
  for (unsigned i = 0; i < n; ++i)
    tx.words[k++] = tx.symbols[i];
#ifdef GLORA_IQ_TX
  Sweep &wave = *new ((void *)capBuffer) Sweep{};
  wave.os = packetBandwidth == 203125 ? 2 : 4;
  wave.period = packetBandwidth == 62500 ? 640 : packetBandwidth == 125000 ? 320 : 394;
  wave.n = (1u << sf) * wave.os;
  wave.acc = (1ULL << 32) / (wave.n * wave.os);
  wave.count = k;
  memcpy(wave.word, tx.words, k * sizeof(uint16_t));
  float amplitude = fminf(63, 40.f * scale / 32.f);
  for (unsigned index = 0; index < 256; index++) {
    float angle = 6.28318530718f * index / 256;
    wave.lut[index] = (64 + lroundf(amplitude * cosf(angle))) |
                      ((64 - lroundf(amplitude * sinf(angle))) << 8);
  }
  unsigned mac = rd32(MAC_RX_CTRL), layout = rd32(CAP_LAYOUT), txLayout = rd32(CAP_LAYOUT + 4);
  wr32(MAC_RX_CTRL, mac & ~MAC_RX_EN);
  wr32(CAP_LAYOUT, 0x03020100);
  wr32(CAP_LAYOUT + 4, 0x03020100);
  unsigned status = ~0u;
#endif
  auto &s = tx.radio;
  lrsrc_init_profile(&s, F_CPU, scale, sf, 125000);
  // Track the incoming carrier. One RX half-bin is BW / (2 * 2^SF).
  s.centre_q16 = int32_t(int64_t(relayCfo) * 125000 * 65536 / ((2 << sf) * LRSRC_K_STEP_HZ));
  s.centre_q16 += int32_t(split) * 8 * 65536; // Eight tone steps = 625 kHz.
  unsigned rx = rd32(RX_CTRL);
  wr32(RX_CTRL, rx | RX_CTRL_STOP);
  wr32(PBUS_CMD, rd32(PBUS_CMD) | 1u);
  bool on = pbusWrite(2, 1, 1) && pbusWrite(7, 1, 95) &&
            pbusWrite(1, 1, 127) && pbusWrite(6, 1, 127);
#ifndef GLORA_IQ_TX
  unsigned turn = 0;
#endif
  if (on) {
    reinterpret_cast<SetAnaScaleFn>(ROM_SET_ANA_INF_TX_SCALE)(127);
    reinterpret_cast<SetTxClkFn>(ROM_SET_TXCLK_EN)(1);
    wr32(TONE2, rd32(TONE2) & ~LRSRC_GATE_MASK);
    wr32(TONE3, rd32(TONE3) & ~LRSRC_GATE_MASK);
#ifdef GLORA_IQ_TX
    wr32(TONE1, rd32(TONE1) & ~LRSRC_GATE_MASK);
    unsigned ps = xt_rsil(15);
    status = emitSweeps(wave);
    xt_wsr_ps(ps);
#else
    wr32(TONE1, lrsrc_slot(rd32(TONE1), lrsrc_idle_code(&s), s.level_bits));
    s.code = lrsrc_code_of(rd32(TONE1));
    unsigned ps = xt_rsil(15);
    turn = Pump::clock() - relayPacket.ready;
    lrsrc_frame_words(&s, tx.words, k);
    wr32(TONE1, rd32(TONE1) & ~LRSRC_GATE_MASK);
    xt_wsr_ps(ps);
#endif
    reinterpret_cast<SetTxClkFn>(ROM_SET_TXCLK_EN)(0);
  }
  bool off = pbusWrite(6, 1, 0);
  off &= pbusWrite(1, 1, 12);
  off &= pbusWrite(2, 1, 0);
  // Power the RX chain back up before releasing the manual latch.
  off &= pbusWrite(2, 1, 0x1c6);
  off &= pbusWrite(3, 1, 0);
  off &= pbusWrite(3, 2, 6);
  wr32(PBUS_CMD, rd32(PBUS_CMD) & ~1u);
  wr32(RX_CTRL, rx);
#ifdef GLORA_IQ_TX
  wr32(CAP_LAYOUT + 4, txLayout);
  wr32(CAP_LAYOUT, layout);
  wr32(MAC_RX_CTRL, mac);
  return on && off && status != ~0u && wave.peak < wave.period;
#endif
#ifndef GLORA_PACKET_RADIO
  Serial.printf("X on=%u off=%u turn_us=%u duration_us=%u skipped=%u late=%u words=%u cfo2=%d\r\n",
                on, off, turn / 160, s.cycles / 160, s.skipped_chips, s.max_late_cycles, k, relayCfo);
#endif
  return on && off && !s.skipped_chips;
}
