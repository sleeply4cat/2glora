#pragma once
#ifdef RX_KISS
#define RX_RING_SIZE 16384u
// Q25 ratios for the ADC clock estimate. Tuning the LO does not change CCOUNT.
static int bandwidthRatio, pllCorrection;
#ifdef MC_ROLE
static uint8_t hostBytes[384];
#else
static uint8_t hostBytes[1056];
#endif
static unsigned hostCount;
static inline void IRAM_ATTR drainHostFifo() {
  while (hostCount < sizeof hostBytes && (U0S & 255))
    hostBytes[hostCount++] = U0F;
}
#else
#define RX_RING_SIZE 32768u
#endif
// Cooperative ADC service. Deadlines always refer to the original CCOUNT grid.
struct Pump {
#ifdef KISS_IQ_TX
  unsigned fraction;
#endif
  unsigned next, start, step, total, written, cfg, prev, qprev, low, late, half, miss, done, margin;
  unsigned maxcost, whileDecoding, worker, lateAt;
  uint8_t *ring, *magnitude;
  static inline __attribute__((always_inline)) unsigned clock() {
    unsigned t;
    asm volatile("rsr %0,ccount" : "=a"(t));
    return t;
  }
  static inline __attribute__((always_inline)) int encode(int x) {
    unsigned q = abs(x) >> 4;
    if (q >= 32) {
      unsigned e = 27 - __builtin_clz(q);
      q = (e << 4) + (q >> e);
    }
    q = (q + 8) >> 4;
    return (x < 0 ? 8 : 0) | (q > 7 ? 7 : q);
  }
#ifdef RX_PROFILE
  unsigned sampling, fft, corr, retry, transforms, windows, attempts;
  inline __attribute__((always_inline)) unsigned cpu() { return clock() - sampling; }
#endif
  inline __attribute__((always_inline)) unsigned pack(int x) const {
    unsigned q = abs(x) >> 4;
    return (x < 0 ? 8 : 0) | (q >= 768 ? 7 : magnitude[q]);
  }
  void IRAM_ATTR sample() {
#ifdef RX_PROFILE
    unsigned entered = clock();
#endif
    while ((int)(clock() - next) < 0) {
    }
    unsigned t = clock();
    unsigned a = *reinterpret_cast<volatile uint32_t *>(IQ_I);
    unsigned b = *reinterpret_cast<volatile uint32_t *>(IQ_Q);
    unsigned err = t - next;
    if (err > late) {
      late = err;
      lateAt = written;
    }
    half += err >= step / 2;
    miss += err >= step;
    ring[written & (RX_RING_SIZE - 1)] =
        pack((int32_t)(a - prev) >> 6) | (pack((int32_t)(b - qprev) >> 6) << 4);
    prev = a;
    qprev = b;
    unsigned phase = ((next - start) >> (F_CPU == 80000000L ? 1 : 2)) & 32767;
    if ((!low && phase >= 20480) || (low && phase >= 4096 && phase < 8192)) {
      low ^= 1;
      wr32(IQ_CTRL, (cfg & ~0x1fffc) | ((low ? 8191u : 32767u) << 2) | 3);
    }
#if F_CPU == 80000000L
    // DONE stays latched. At 80 MHz record first observation within 16 pairs.
    if (!(written & 15) && (rd32(IQ_CTRL) >> 31) && !done)
#else
    if ((rd32(IQ_CTRL) >> 31) && !done)
#endif
      done = written + 1;
    ++written;
    next += step;
#ifdef KISS_IQ_TX
    // 160 MHz / (2 * 203125) = 394 - 2/13 cycles per ADC sample.
    if (step == 394 && (fraction += 2) >= 13) {
      fraction -= 13;
      --next;
    }
#endif
    whileDecoding += worker;
    unsigned cost = clock() - t;
    if (cost > maxcost)
      maxcost = cost;
#ifdef RX_PROFILE
    sampling += clock() - entered;
#endif
  }
  inline __attribute__((always_inline)) void poll() {
    if (written < total && (int)(clock() - next + margin) >= 0)
      sample();
  }
};
static Pump pump;
static inline __attribute__((always_inline)) void service() { pump.poll(); }
