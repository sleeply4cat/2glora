// One FFT point per chip. Keep this template inside the IRAM-resident
// caller: out-of-line specializations can land in the flash cache.
template <int M> inline __attribute__((always_inline)) int fastTone(int pos, bool down) {
  constexpr int L = M;
  for (unsigned i = 0; i < M; i++) {
#ifdef GLORA_C3_STREAM
    if (!(i & 15))
#elif F_CPU != 80000000L
    if (!(i & 1))
#endif
      service();
    IQ z = fftInput((pos + 2 * i) & (RX_RING_SIZE - 1));
    int x = z.x, y = z.y;
#ifdef GLORA_PACKET_RADIO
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
#if defined(ESP8266) || defined(GLORA_C3_STREAM)
#ifdef GLORA_C3_STREAM
  if (pump.written - unsigned(pos) > backlog) backlog = pump.written - unsigned(pos);
#endif
  if (pump.written > unsigned(pos) + RX_RING_SIZE) {
    stale = true;
    return -10000;
  }
#endif
  // Fuse the first two stages. The only twiddles here are 1 and -i.
  for (int i = 0; i < M; i += 4) {
#ifdef GLORA_C3_STREAM
    if (!(i & 15))
#endif
      service();
    IQ a = bins[i], b = bins[i + 1], c = bins[i + 2], d = bins[i + 3];
    IQ u = {a.x + b.x, a.y + b.y}, v = {a.x - b.x, a.y - b.y};
    IQ w = {c.x + d.x, c.y + d.y}, z = {c.y - d.y, d.x - c.x};
    bins[i] = {u.x + w.x, u.y + w.y};
    bins[i + 1] = {v.x + z.x, v.y + z.y};
    bins[i + 2] = {u.x - w.x, u.y - w.y};
    bins[i + 3] = {v.x - z.x, v.y - z.y};
  }
#ifdef GLORA_C3_STREAM
  // After the 4-point butterflies, output bins with different residues
  // modulo four are independent. Compute the most energetic class first.
  // Only payload decisions need a peak without both adjacent bins.
  if (payloadWindow) {
    unsigned energy[4] = {};
    for (int i = 0; i < M; i += 4) {
      if (!(i & 31)) service();
      for (int r = 0; r < 4; ++r) {
        IQ a = bins[i+r];
        energy[r] += a.x*a.x + a.y*a.y;
      }
    }
    unsigned first = 0, total = 0, best = 0;
    int peak = 0;
    // Parseval, in the same power units as the full FFT, before rounding.
    constexpr unsigned scale = (M/4) >> (2 * (M/128));
    for (unsigned r = 0; r < 4; ++r) {
      if (energy[r] > energy[first]) first = r;
      total += (energy[r] >> 5) * scale;
    }
    for (unsigned pass = 0; pass < 4; ++pass) {
      unsigned r = first ^ pass;
      // Cauchy bounds the squared peak by (M/4)*energy. Allow
      // generous headroom for fixed-point twiddles and rounding.
      if ((best >> 5) > 2 * (energy[r] >> 5) * scale + 1024) continue;
      for (unsigned h = 4, stride = M / 2; h < M; h *= 2, stride >>= 1) {
        for (unsigned i = 0; i < M; i += 2 * h) {
          for (unsigned j = r; j < h; j += 4) {
            if (!((i+j) & 60)) service();
            unsigned k = j * stride;
            int c = sine[k+M], s = sine[k];
            IQ a = bins[i+j], b = bins[i+j+h];
            int x = (b.x*c + b.y*s + 8192) >> 14;
            int y = (b.y*c - b.x*s + 8192) >> 14;
            bins[i+j] = {a.x+x, a.y+y};
            bins[i+j+h] = {a.x-x, a.y-y};
          }
        }
      }
      for (int i = r; i < M; i += 4) {
        if (!(i & 60)) service();
        int x = bins[i].x >> (M/128), y = bins[i].y >> (M/128);
        unsigned power = x*x + y*y;
        if (power > best || (power == best && i < peak)) {
          best = power;
          peak = i;
        }
      }
    }
    // A six-bit estimate of peak power divided by total transform power.
    // The saved FFT bin uses the low nine bits of the cached int16_t.
    unsigned fraction = (best >> 6) / ((total >> 7) + 1);
    peakQuality = fraction < 63 ? fraction : 63;
    signalSum += best >> 9;
    if ((total >> 4) > (best >> 9)) noiseSum += (total >> 4) - (best >> 9);
    return 2 * peak;
  }
#endif
  for (int h = 4, stride = M / 2; h < L; h *= 2, stride >>= 1) {
    for (int i = 0; i < L; i += 2 * h) {
      for (int j = 0; j < h; j += 2) {
#ifdef GLORA_C3_STREAM
        if (!((i + j) & 15))
#endif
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
#ifdef GLORA_PACKET_RADIO
  unsigned energy = 0;
#endif
  int peak = 0;
  for (int i = 0; i < L; i++) {
#ifdef GLORA_C3_STREAM
    if (!(i & 31))
#else
    if (!(i & 3))
#endif
      service();
    int x = bins[i].x >> (M / 128), y = bins[i].y >> (M / 128);
    unsigned power = x * x + y * y;
#ifdef GLORA_PACKET_RADIO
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
#ifdef GLORA_PACKET_RADIO
  if (rotation || payloadWindow) {
    signalSum += best >> 9;
    noiseSum += energy - (best >> 9);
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
