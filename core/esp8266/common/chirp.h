extern "C" {
#include "../../lora/lora_enc.h"
}
// Reuse the stopped ADC buffer. No sample upload or frame-sized IQ allocation.
struct Sweep {
  uint16_t lut[256], word[LORA_MAX_FRAME_SYMBOLS + 40];
  unsigned count, period, os, n, acc, peak;
};
static_assert(sizeof(Sweep) <= sizeof(capBuffer), "scratch");
static unsigned IRAM_ATTR __attribute__((noinline)) emitSweeps(Sweep &s) {
  unsigned fraction = 0, late = 0, peak = 0, target = tick() + 3200;
  unsigned phase = 0;
  for (unsigned j = 0; j < s.count; j++) {
#ifdef GLORA_IQ_TX
    WDT_FEED();
#endif
    unsigned w = s.word[j], sym = w < 256 ? w : 0;
    unsigned length = w == 257 ? s.n / 4 : s.n;
    unsigned wrap = s.n - sym * s.os;
    unsigned delta = s.acc;
    unsigned inc = delta / 2 - (s.n / 2) * delta + sym * s.os * delta;
    if (w >= 256) {
      delta = 0 - delta;
      inc = 0 - inc;
    }
#ifndef GLORA_IQ_TX
    phase = 0;
#endif
    for (unsigned i = 0; i < length; i++) {
#ifdef GLORA_IQ_TX
      if ((i & 15) == 8 && hostCount < sizeof hostBytes && (U0S & 255))
        hostBytes[hostCount++] = U0F;
#endif
      if (i == wrap)
        inc -= s.n * delta;
      unsigned v = s.lut[(phase + 0x800000u) >> 24];
      phase += inc;
      inc += delta;
      while ((int32_t)(tick() - target) < 0) {
      }
      unsigned lag = tick() - target;
      if (lag > peak)
        peak = lag;
      if (!dcWrite(0, v & 255) || !dcWrite(1, v >> 8))
        return ~0u;
      target += s.period;
      // 160 MHz / 406250 = 394 - 2/13 cycles per sample.
      if (s.period == 394) {
        fraction += 2;
        if (fraction >= 13) {
          fraction -= 13;
          --target;
        }
      }
      late += (int32_t)(tick() - target) > 0;
    }
  }
  s.peak = peak;
  return late;
}
