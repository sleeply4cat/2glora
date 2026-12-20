// One FFT point per chip. Keep this template inside the IRAM-resident
// caller: out-of-line specializations can land in the flash cache.
template <int M> inline __attribute__((always_inline)) int fastTone(int pos, bool down) {
  constexpr int L = M;
  const uint8_t *p = (const uint8_t *)samples;
  for (unsigned i = 0; i < M; i++) {
#if F_CPU != 80000000L
    if (!(i & 1))
#endif
      service();
    unsigned v = p[(pos + 2 * i) & (RX_RING_SIZE - 1)];
    int x = tables->val[v & 15], y = tables->val[v >> 4];
#ifdef RX_KISS
    int c = bins[256 + i].x, s = down ? -bins[256 + i].y : bins[256 + i].y;
#else
    int k = (2 * i * (M - i)) & (4 * M - 1);
    int c = sine[(k + M) & (4 * M - 1)], s = down ? -sine[k] : sine[k];
#endif
    int a = (x * c - y * s + 8192) >> 14, b = (x * s + y * c + 8192) >> 14;

    int j = tables->rev[i];
    bins[j >> 1] = {a, b};
  }
  // Check after copying inputs. Later FFT stages use private scratch.
#ifdef ESP8266
  if (pump.written > unsigned(pos) + RX_RING_SIZE) {
    stale = true;
    return -10000;
  }
#endif
  // Fuse the first two stages. The only twiddles here are 1 and -i.
  for (int i = 0; i < M; i += 4) {
    service();
    IQ a = bins[i], b = bins[i + 1], c = bins[i + 2], d = bins[i + 3];
    IQ u = {a.x + b.x, a.y + b.y}, v = {a.x - b.x, a.y - b.y};
    IQ w = {c.x + d.x, c.y + d.y}, z = {c.y - d.y, d.x - c.x};
    bins[i] = {u.x + w.x, u.y + w.y};
    bins[i + 1] = {v.x + z.x, v.y + z.y};
    bins[i + 2] = {u.x - w.x, u.y - w.y};
    bins[i + 3] = {v.x - z.x, v.y - z.y};
  }
  for (int h = 4, stride = M / 2; h < L; h *= 2, stride >>= 1) {
    for (int i = 0; i < L; i += 2 * h) {
      for (int j = 0; j < h; j += 2) {
        service();
        for (int q = 0; q < 2; q++) {
#if F_CPU == 80000000L
          if (q)
            service();
#endif
          unsigned k = (j + q) * stride;
          int c = sine[k + M], s = sine[k];
          IQ a = bins[i + j + q], b = bins[i + j + q + h];
          int x = (b.x * c + b.y * s + 8192) >> 14;
          int y = (b.y * c - b.x * s + 8192) >> 14;
          bins[i + j + q] = {a.x + x, a.y + y};
          bins[i + j + q + h] = {a.x - x, a.y - y};
        }
      }
    }
  }
  unsigned best = 0;
#ifdef RX_KISS
  unsigned energy = 0;
#endif
  int peak = 0;
  for (int i = 0; i < L; i++) {
    if (!(i & 3))
      service();
    int x = bins[i].x >> (M / 128), y = bins[i].y >> (M / 128);
    unsigned power = x * x + y * y;
#ifdef RX_KISS
    energy += power >> 9;
#endif
    if (power > best) {
      best = power;
      peak = i;
    }
  }

  // For a rectangular window the in-phase neighbour difference relative
  // to the peak is 2*d/(1-d*d), with d in FFT bins. Round to a half-bin.
  service();
  IQ a = bins[(peak + M - 1) & (M - 1)], b = bins[peak], c = bins[(peak + 1) & (M - 1)];
  int x = b.x >> (M / 128), y = b.y >> (M / 128);
  int diff = ((a.x - c.x) >> (M / 128)) * x + ((a.y - c.y) >> (M / 128)) * y;
#ifdef RX_KISS
  if (rotation || payloadWindow) {
    signalSum += best >> 9;
    noiseSum += energy - (best >> 9);
    if (M == 256 && payloadWindow) {
      int error = diff / int((best >> 6) + 1);
      residual += error < -48 ? -48 : error > 48 ? 48 : error;
    }
    return 2 * peak;
  }
  unsigned scale = (best >> 6) + 1;
  int ratio = diff / int(scale);
  if (ratio > 86) ratio = 86;
  if (ratio < -86) ratio = -86;
  finePeak = 128 * peak + ratio * 20480 / (20480 + ratio * ratio);
  service();
#endif
  unsigned threshold = (best >> 1) + (best >> 5);
  if (unsigned(abs(diff)) <= threshold)
    return 2 * peak;
  ++refined;
  return (2 * peak + (diff > 0 ? 1 : -1)) & (2 * M - 1);
}
