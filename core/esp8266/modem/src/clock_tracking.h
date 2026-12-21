#pragma once
#include <stdlib.h>

// One turn of the phase discontinuity at the chirp wrap is one chip.
// Keep the sample window and its velocity in Q16 chips, independently of LO.
struct PayloadClock {
  int position, rate, carrier;

  static inline int wrap(int phase) { return ((phase + 32768) & 65535) - 32768; }

  // atan2 in turns, octant reduction and a quadratic approximation.
  static inline __attribute__((always_inline)) int angle(int x, int y) {
    int a = abs(x), b = abs(y);
    int hi = a > b ? a : b, lo = a > b ? b : a;
    if (!hi) return 0;
    int t = (lo << 12) / hi;
    int phase = (t * (11040 - ((2848 * t) >> 12))) >> 12;
    if (b > a) phase = 16384 - phase;
    if (x < 0) phase = 32768 - phase;
    return y < 0 ? -phase : phase;
  }

  // Fit seven phase differences and six inter-symbol phase advances.
  // Slopes in Q16 turns/symbol. Suppress noisy estimates on short trains.
  template <class Poll>
  inline __attribute__((always_inline)) void seed(const int *band, const int *advance, int n, Poll poll) {
    int slope = 0, accel = 0, noise = 0, jitter = 0;
    for (int i = 0; i < 7; ++i)
      slope += (i - 3) * wrap(band[i] - band[3]);
    for (int i = 0; i < 6; ++i)
      accel += (2 * i - 5) * wrap(advance[i] - advance[2]);
    poll();
    slope /= 28;
    accel /= 35;
    for (int i = 0; i < 7; ++i)
      noise += abs(wrap(band[i] - band[3]) - (i - 3) * slope);
    for (int i = 0; i < 6; ++i)
      jitter += abs(wrap(advance[i] - advance[2]) - (i - 2) * accel);
    poll();
    if (noise > 12 * abs(slope) || noise > 7 * 1024) return;
    if (jitter > 10 * abs(accel) || jitter > 6 * 1024) accel = 0;
    int delay = accel - 2 * slope;
    if (abs(delay) <= n * 65536 / 10000 && abs(accel) < 1966) rate = delay;
  }

  // Three equally spaced projections. Two on the same side give the tone
  // slope; subtracting that slope across the wrap leaves only timing error.
  inline __attribute__((always_inline)) void observe(int a, int b, int c, bool early, int shift, int n,
                                                     bool narrowSF8 = false) {
    int slope = wrap(early ? c - b : b - a);
    if (abs(slope) > 8000) return;
    int jump = wrap((early ? b - a : c - b) - slope);
    int error = wrap(jump + shift * 32768 - position);
    if (abs(error) > 16384) return;
    position += error / 5;
    rate += error / 320;
    int limit = n * 65536 / 10000;
    if (rate > limit) rate = limit;
    if (rate < -limit) rate = -limit;
    // A displaced window also moves the dechirped tone. Remove that
    // contribution before refining the derotation (128 units per bin).
    int residual = 4 * slope + jump;
    if (abs(residual) < 24576) carrier += residual / (narrowSF8 ? 4 : 16);
#ifdef GLORA_C3_STREAM
    // A 62.5 kHz SF8 bin is only 244 Hz. Let the digital rotation
    // follow a longer excursion inside this packet. Reset at decodeAt.
    int bound = narrowSF8 ? 4 * 65536 : 65536;
#else
    constexpr int bound = 16384;
#endif
    if (carrier > bound) carrier = bound;
    if (carrier < -bound) carrier = -bound;
  }
};
