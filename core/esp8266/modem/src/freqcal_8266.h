#pragma once
// The 40 Msps DMA cannot hold a whole OFDM symbol. Trigger two bursts
// one useful symbol apart and correlate matching groups at both centres.
namespace fc8266 {
constexpr unsigned words = 384;
static_assert(FC_BYTES + words * 4 <= RX_RING_SIZE / 2, "keep role stack clear");
static_assert(F_CPU == 160000000L, "capture timing requires 160 MHz");
static bool IRAM_ATTR burst(unsigned deadline, unsigned &stamp) {
  wr32(CAP_CTRL, words + 1 + 0x8000);
  wr32(CAP_CTRL, rd32(CAP_CTRL) | CAP_ARM);
  unsigned control = rd32(CAP_CTRL);
  do {
    stamp = Pump::clock();
  } while (int(stamp - deadline) < 0);
  wr32(CAP_CTRL, control | CAP_PULSE);
  wr32(CAP_CTRL, control & ~CAP_PULSE);
  while (!(rd32(CAP_CTRL) & CAP_DONE)) {
    if (Pump::clock() - stamp > 8000)
      return false;
  }
  wr32(CAP_CTRL, rd32(CAP_CTRL) & ~CAP_ARM);
  return true;
}

static bool IRAM_ATTR pair(uint32_t *first, unsigned &a, unsigned &b) {
  if (!burst(Pump::clock() + 256, a))
    return false;
  for (unsigned j = 0; j < words; ++j)
    first[j] = capBuffer[j];
  return burst(a + 10667, b) && b - a < 10680;
}

struct IQ {
  int i, q;
};
static void mix(const volatile uint32_t *p, IQ *channels) {
  static const int cosine[] = {128, 91, 0, -91, -128, -91, 0, 91};
  int ic = 0, is = 0, qc = 0, qs = 0;
  for (int j = 0; j < 16; j++) {
    uint32_t x = p[j];
    int i = int(x << 22) >> 22, q = int(x << 12) >> 22;
    int c = cosine[j & 7], s = cosine[(j + 6) & 7];
    ic += i * c;
    is += i * s;
    qc += q * c;
    qs += q * s;
  }
  channels[0] = {(ic + qs) >> 10, (qc - is) >> 10};
  channels[1] = {(ic - qs) >> 10, (qc + is) >> 10};
}

static bool measure() {
  auto *first = buf + FC_BYTES / 4;
  auto *bins = reinterpret_cast<int32_t *>(buf);
  unsigned start = Pump::clock(), captures = 0;
  // Spread the start of each pair over one OFDM symbol. A fixed loop
  // cadence can otherwise alias the sampler itself into the timing peak.
  uint32_t jitter = 1;
  while (Pump::clock() - start < 327680000u) {
    jitter = jitter * 1664525u + 1013904223u;
    uint32_t target = Pump::clock() + ((jitter >> 16) * 11429u >> 16);
    while (int32_t(Pump::clock() - target) < 0) {}
    unsigned a, b;
    noInterrupts();
    bool ok = pair(first, a, b);
    interrupts();
    if (!ok)
      return false;
    unsigned elapsed = a - start;
    if (elapsed >= 327680000u)
      break;
    // Remove the exact mixer phase at the measured separation of the triggers.
    float angle = (b - a) % 32 * (2.f * PI / 32);
    int c = lroundf(128 * cosf(angle)), s = lroundf(128 * sinf(angle));
    for (unsigned j = 0; j < words; j += 16) {
      IQ x[2], y[2];
      mix(first + j, x);
      mix(capBuffer + j, y);
      unsigned phase = (((elapsed + 4 * j) % 80000) * 7 % 80000) / 3200;
      for (unsigned k = 0; k < 2; k++) {
        int real = (y[k].i * x[k].i + y[k].q * x[k].q) >> 3;
        int imag = (y[k].q * x[k].i - y[k].i * x[k].q) >> 3;
        int sine = k ? -s : s;
        int32_t *v = bins + 2 * ((16 * k + elapsed / 20480000) * FC_BINS + phase);
        v[0] += (real * c + imag * sine) >> 7;
        v[1] += (imag * c - real * sine) >> 7;
      }
    }
    ++captures;
    if (!(captures & 127))
      ESP.wdtFeed();
  }
  return captures >= 2048;
}
} // namespace fc8266

unsigned glora_freqcal(const glora_config *cfg, fc_result out[2]) {
  if (!wifiUp || !buf || captureBase() != 0x3ffe8000u)
    return GLORA_INVALID;
  tunePll(FC_LO);
  unsigned rx = rd32(RX_CTRL), mac = rd32(MAC_RX_CTRL), layout = rd32(CAP_LAYOUT);
  wr32(MAC_RX_CTRL, mac & ~MAC_RX_EN);
  wr32(RX_CTRL, rx | RX_CTRL_STOP);
  wr32(CAP_LAYOUT, 0x03020100u);
  beginGain();
  fc_begin(buf);
  bool ok = gainApplied && fc8266::measure();
  fc_active = false;
  wr32(CAP_CTRL, rd32(CAP_CTRL) & ~CAP_ARM);
  endGain();
  wr32(CAP_LAYOUT, layout);
  wr32(RX_CTRL, rx);
  wr32(MAC_RX_CTRL, mac);
  tunePll(fc_corrected(cfg->hz));
  if (!ok)
    return GLORA_FAILED;
  fc_finish(out);
  return GLORA_OK;
}
