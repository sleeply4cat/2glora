#pragma once
#include <initializer_list>
#include "clock_tracking.h"
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
extern "C" {
#include "../../../lora/lora_phy.h"
}
// Burst decoder. Capture RAM is read-only. Reuse the idle ADC buffer for FFT scratch.
#ifdef ESP8266
#include "dual.h"
#define HOT IRAM_ATTR
#elif defined(GLORA_C3_STREAM)
#define HOT
#else
#define HOT
#define RX_RING_SIZE 32768u
static inline void service() {}
#endif
struct Tables {
  uint16_t rev[256];
#ifdef GLORA_PACKET_RADIO
  int16_t peaks[8 * ((LORA_MAX_NIBBLES + 5) / 6)];
  uint8_t decoded[LORA_MAX_NIBBLES + 8];
  static constexpr unsigned capacity = LORA_MAX_PAYLOAD;
#else
  static constexpr unsigned capacity = 12;
#endif
  uint8_t code[480], white[capacity], header[capacity][4];
  int16_t val[16];
  void prepare(int sf = 6) {
    for (int i = 0; i < (1 << sf); i++) {
      unsigned k = 0;
      for (int j = 0; j < sf; j++)
        k = (k << 1) | ((i >> j) & 1);
      rev[i] = 2 * k;
    }
    for (int cr = 1; cr <= 4; cr++)
      for (int i = 0; i < (16 << cr); i++)
        code[(16 << cr) - 32 + i] =
            lora_hamming_decode(i, cr) | ((cr == 1 && __builtin_parity(i)) ? 128 : 0);
    for (unsigned n = 1; n <= capacity; n++)
      for (int cr = 1; cr <= 4; cr++) {
        uint8_t h[5];
        lora_header_nibbles(n, cr, 1, h);
        header[n - 1][cr - 1] = h[3] * 16 + h[4];
      }
    lora_whitening_seq(white, capacity);
    for (int i = 0; i < 16; i++) {
      int q = i & 7;
      val[i] = (i & 8 ? -1 : 1) * (q ? (3 << q) : 0);
    }
  }
};
static Tables *tables;

struct Mini {
  bool circular = false;
  int headerAt = -1;
  unsigned extraCfo = 0, retries = 0, foreign = 0, badCrc = 0;
  unsigned crcFailed = 0;
  bool stale = false, parityFailed = false, shortFrame = false;
#ifdef GLORA_C3_STREAM
  unsigned peakQuality = 0, recovered = 0;
  bool expiredRetry = false;
  // One parity equation can restore one erased bit. A single wrong
  // adjacent Gray symbol changes exactly one row. Require an isolated
  // weak FFT peak, a matching row and a one-bin move. Never search CRC.
  HOT bool restoreErasure(int end, int cfo, int row, int used, const uint8_t *cw) {
    auto *block = tables->peaks + end - 5;
    int worst = 0, low = 64, next = 64;
    for (int i = 0; i < 5; ++i) {
      int q = block[i] >> 9;
      if (q < low) { next = low; low = q; worst = i; }
      else if (q < next) next = q;
    }
    if (low > 36 || low + 6 > next || next < 30) return false;
    service();
    int j = worst - row - 1;
    if (j < 0) j += sf;
    int sym = ((block[worst] - cfo + 1) & (2 * N - 1)) >> 1;
    int bin = (sym - 1) & (N - 1);
    int candidate = bin ^ ((1 << (sf - j)) - 1);
    int distance = abs(candidate - bin);
    if (distance != 1 && distance != N - 1) return false;
    tables->decoded[used + row] = tables->code[cw[row] ^ (16 >> worst)];
    return true;
  }
  // Cached peaks can still be reparsed after the preamble has left the
  // ring. Only another alignment would need the original IQ again.
  bool cannotRetry(int at) {
    if (stale) return true;
    if (!circular || headerAt < 0 || pump.written <= unsigned(at) + RX_RING_SIZE)
      return false;
    expiredRetry = true;
    return true;
  }
#endif
  unsigned shortFFTs = 0, refined = 0;
  unsigned shifted = 0;
  inline __attribute__((always_inline)) bool retryCfo(int at, int ref) {
#ifdef RX_PROFILE
    unsigned start = pump.cpu(), fft = pump.fft;
#endif
    bool ok = parse(at, ref);
#ifdef RX_PROFILE
    pump.retry += pump.cpu() - start - (pump.fft - fft);
    ++pump.attempts;
#endif
    return ok;
  }
  HOT bool decodeAt(int at, int ref) {
    cached = 0;
#ifdef GLORA_PACKET_RADIO
    sampleSlip = -delta(ref);
    signalSum = noiseSum = 0;
    if (tone(at + 8 * N) < 0) return false;
    int up = finePeak;
    if (tone(at + 20 * N, true) < 0) return false;
    int error = ((up - finePeak + 64 * N) & (128 * N - 1)) - 64 * N;
    timing = error / 2;
    if (abs(timing) > 192) return false;
    carrierFine = ((up - timing + 64 * N) & (128 * N - 1)) - 64 * N;
#if (defined(ESP8266) && defined(GLORA_IQ_TX)) || defined(GLORA_C3_STREAM)
    // The payload FFT samples once per chip. Its CFO aliases modulo BW.
    // The other half-chip sample distinguishes the two possible carriers:
    // adding one bandwidth reverses the predicted half-chip phase.
#ifdef ESP8266
    if (narrowBand)
#endif
    {
      int score = 0;
#ifndef GLORA_C3_STREAM
      const auto *ring = reinterpret_cast<const uint8_t *>(samples);
#endif
      for (int j = 0; j < 2 * N; j += 2) {
        service();
#ifdef GLORA_C3_STREAM
        IQ a = code((at + 8 * N + j) & (RX_RING_SIZE - 1));
        IQ b = code((at + 8 * N + j + 1) & (RX_RING_SIZE - 1));
        int x = a.x, y = a.y, u = b.x, v = b.y;
#else
        int a = ring[(at + 8 * N + j) & (RX_RING_SIZE - 1)];
        int b = ring[(at + 8 * N + j + 1) & (RX_RING_SIZE - 1)];
        int x = tables->val[a & 15], y = tables->val[a >> 4];
        int u = tables->val[b & 15], v = tables->val[b >> 4];
#endif
#ifdef GLORA_C3_STREAM
        // FFT bins are unsigned. A wrap by N flips the half-chip phase.
        int k = j - N + ((carrierFine + timing) >> 6);
#else
        int k = j - N + (up >> 6);
#endif
        int c = sine[(k + N) & (4 * N - 1)] >> 8;
        int s = sine[k & (4 * N - 1)] >> 8;
        score += ((x * u + y * v) * c + (x * v - y * u) * s) >> 5;
      }
      if (score < 0) carrierFine += carrierFine < 0 ? 128 * N : -128 * N;
    }
#endif
#endif
#if defined(GLORA_PACKET_RADIO) && (defined(ESP8266) || defined(GLORA_C3_STREAM))
    clock = {-timing * 512, 0, 0};
    if (circular && pump.written <= unsigned(at) + RX_RING_SIZE)
      seedClock(at, (up + 64) >> 7);
#endif
#ifdef GLORA_C3_STREAM
    // The first header may fault in multiple cold flash lines at once.
    if (pump.active && int32_t(esp_cpu_get_cycle_count() - pump.deadline) >= -14500)
      pump.sample();
#endif
    if (parse(at, ref) || retryCfo(at, ref + 1))
      return true;
    if (!circular)
      return false;
    ++retries;
    if (retryCfo(at, ref - 1) || retryCfo(at, ref + 2)) {
      ++extraCfo;
      return true;
    }
    return false;
  }
  struct IQ {
    int x, y;
  };
  IQ bins[512];
  int16_t sine[1024];
  const int16_t *samples;
  bool packed, tiny;
  static int unfold(int x) { return expand((x & 8 ? -1 : 1) * ((x & 7) << 4)); }
  static int expand(int v) {
    int q = abs(v), e = q >> 4;
    int a = e ? ((16 + (q & 15)) << (e - 1)) : q;
    return (v < 0 ? -a : a) * 16;
  }
  int size, N, sf, start, carrier, count;
#ifdef GLORA_PACKET_RADIO
  uint8_t data[LORA_MAX_PAYLOAD];
#else
  uint8_t data[64];
#endif
  inline __attribute__((always_inline)) int delta(int x) const {
    return ((x + N) & (2 * N - 1)) - N;
  }
  // Consecutive attempts at the same chip phase reuse all payload peaks.
#ifndef GLORA_PACKET_RADIO
  int16_t peaks[160];
#endif
  int cached, after;
#ifdef GLORA_PACKET_RADIO
  int sampleSlip = 0;
  int finePeak = 0, carrierFine = 0, timing = 0, rotation = 0;
  int cachedRotation = 0, cachedSize = 0;
  bool payloadWindow = false;
  PayloadClock clock{};
  // Project a short section of the original ring onto the winning FFT
  // bin using the same derotated chirp. No second FFT or IQ copy.
  HOT int project(int pos, int bin, int start) {
    int re = 0, im = 0;
    for (int i = start; i < start + N / 8; i += (N == 256 ? 2 : 1)) {
      service();
      IQ z = fftInput((pos + 2 * i) & (RX_RING_SIZE - 1));
      int x = z.x, y = z.y;
      IQ r = bins[256 + i];
      int a = (x * r.x - y * r.y) >> 14, b = (x * r.y + y * r.x) >> 14;
      int k = (-4 * i * bin) & (4 * N - 1);
      int co = sine[(k + N) & (4 * N - 1)] >> 8, si = sine[k] >> 8;
#ifdef GLORA_C3_STREAM
      // Keep weak int8 projections above the rounding floor. The C3
      // uses at most 16 terms here, including SF8.
      re += (a * co - b * si) >> 2;
      im += (a * si + b * co) >> 2;
#else
      re += (a * co - b * si) >> 8;
      im += (a * si + b * co) >> 8;
#endif
    }
    return re || im ? PayloadClock::angle(re, im) : 65536;
  }
  // The synchronizer anchors the last eight upchirps. As on S3, fit
  // the drift of their two halves separately from carrier acceleration.
  HOT void seedClock(int at, int bin) {
    int band[7], advance[6], previous = 0;
    for (int i = 0; i < 7; ++i) {
      int pos = at + (i + 1) * 2 * N;
      int a = project(pos, bin, N / 8);
      int b = project(pos, bin, 5 * N / 8);
      if (a == 65536 || b == 65536) return;
      band[i] = PayloadClock::wrap(b - a);
      int centre = a + band[i] / 2;
      if (i) advance[i - 1] = PayloadClock::wrap(centre - previous);
      previous = centre;
    }
    service();
    clock.seed(band, advance, N, service);
  }
  HOT void trackClock(int pos, int bin, int shift) {
    int split = N - bin;
    if (split < 3 * N / 16 || split > 13 * N / 16) return;
    bool early = split < N / 2;
    int start = split - (early ? 3 : 7) * N / 16;
    int a = project(pos, bin, start);
    int b = project(pos, bin, start + N / 4);
    int c = project(pos, bin, start + N / 2);
#ifdef GLORA_C3_STREAM
    service();
#endif
    if (a != 65536 && b != 65536 && c != 65536) {
#ifdef GLORA_C3_STREAM
      clock.observe(a, b, c, early, shift, N, sf == 8 && pump.bw == 62500);
#else
      clock.observe(a, b, c, early, shift, N);
#endif
    }
#ifdef GLORA_C3_STREAM
    service();
#endif
  }
  uint32_t signalSum = 0, noiseSum = 0;
  HOT void prepareChirp() {
    int phase = 15;
    int step = 64 * (N - 1) - rotation;
    int mask = 4 * N - 1;
    for (int index = 0; index < N; index++) {
      if (!(index & 3)) service();
      int angle = (phase >> 5) & mask;
      bins[256 + index] = {sine[(angle + N) & mask], sine[angle]};
      phase += step;
      step -= 128;
    }
    cachedSize = N;
    cachedRotation = rotation;
  }
#endif
#include "fft.inc"
#ifdef ESP8266
  IRAM_ATTR
#endif
#ifdef GLORA_C3_STREAM
  __attribute__((noipa))
#endif
  __attribute__((optimize("O3"))) int tone(int pos, bool down = false) {
#ifdef ESP8266
    // On SF8 the payload can still be arriving when the preamble FFT starts.
    if (circular && sf == 8) {
      service();
      size = pump.written;
    }
#endif
    if (pos < 0 || pos + 2 * N > size)
      return -10000;
    if (circular && stale)
      return -10000;
    ++count;
    if (circular) {
      ++shortFFTs;
#ifdef GLORA_PACKET_RADIO
      if (cachedSize != N || cachedRotation != rotation) prepareChirp();
#endif
#ifdef RX_PROFILE
      unsigned start = pump.cpu();
#endif
      int peak = sf == 6   ? fastTone<64>(pos, down)
             : sf == 7 ? fastTone<128>(pos, down)
                       : fastTone<256>(pos, down);
#ifdef RX_PROFILE
      pump.fft += pump.cpu() - start;
      ++pump.transforms;
#endif
      return peak;
    }
    int m = 2 * N, mask = 4 * N - 1;
    for (int i = 0, r = 0; i < N; i++) {
      service();
      IQ a = {0, 0};
      if (i < N) {
        int k = (2 * i * (N - i) * (down ? -1 : 1)) & mask;
        int c = sine[(k + N) & mask], s = sine[k];
        int ix = 2 * (pos + 2 * i);
        const int8_t *p = (const int8_t *)samples;
        int x, y;
        if (tiny) {
          uint8_t b = p[ix / 2];
          x = unfold(b);
          y = unfold(b >> 4);
        } else {
          x = packed ? expand(p[ix]) : samples[ix];
          y = packed ? expand(p[ix + 1]) : samples[ix + 1];
        }
        a = {(x * c - y * s) >> 15, (x * s + y * c) >> 15};
      }
      // Input is zero padded. Fuse the first FFT stage into bit reversal.
      bins[r] = bins[r + 1] = {a.x >> 1, a.y >> 1};
      int b = N;
      while (b && (r & b)) {
        r ^= b;
        b >>= 1;
      }
      r |= b;
    }
    for (int h = 2; h < m; h *= 2) {
      service();
      int stride = m / h;
      for (int j = 0; j < h; j++) {
        int k = (-j * stride) & mask, c = sine[(k + N) & mask], s = sine[k];
        for (int t = j; t < m; t += h * 2) {
          service();
          IQ a = bins[t], b = bins[t + h];
          // Reduce before multiplication to keep 32-bit intermediate products bounded.
          int x = ((b.x >> 1) * c - (b.y >> 1) * s) >> 13;
          int y = ((b.x >> 1) * s + (b.y >> 1) * c) >> 13;
          bins[t] = {(a.x + x) >> 1, (a.y + y) >> 1};
          bins[t + h] = {(a.x - x) >> 1, (a.y - y) >> 1};
        }
      }
    }
    unsigned best = 0;
    int posmax = 0;
    for (int i = 0; i < m; i++) {
      service();
      IQ a = bins[i];
      unsigned q = a.x * a.x + a.y * a.y;
      if (q > best) {
        best = q;
        posmax = i;
      }
    }
    return posmax;
  }
  HOT bool parse(int begin, int cfo) {
    // Sync locates the last eight upchirps, even on a longer preamble.
    int off = begin + 2 * LORA_LEAD_CHIPS_SF(8, sf, N);
#ifdef GLORA_PACKET_RADIO
    auto &peaks = tables->peaks;
    auto &nib = tables->decoded;
#else
    uint8_t nib[150];
#endif
    int used = 0, len = 0, cr = 4, k = 0;
#ifdef GLORA_C3_STREAM
    bool repairedTail = false;
    recovered = 0;
#endif
    while (!used || used < 9 + 2 * len) {
      int rows = used ? sf : LORA_HEADER_ROWS(sf);
      uint8_t cw[8] = {};
      for (int i = 0; i < 4 + cr; i++, off += 2 * N) {
        service();
        if (k >= int(sizeof peaks / sizeof peaks[0]))
          return false;
        if (k == cached) {
#if defined(GLORA_PACKET_RADIO) && (defined(ESP8266) || defined(GLORA_C3_STREAM))
          int shift = (clock.position + 16384) >> 15;
          int position = off + shift;
          if (circular && !stale) {
            while (pump.written < unsigned(position + 2 * N + 1)) {
              if (pump.written >= pump.total) return false;
              pump.sample();
            }
#ifdef ESP8266
            WDT_FEED();
            if (U0S & 255) drainHostFifo();
#endif
            size = pump.written;
          }
          rotation = carrierFine + ((clock.carrier + 2048) >> 12) * 8;
          payloadWindow = true;
          int peak = tone(position);
          payloadWindow = false;
          rotation = 0;
#ifdef GLORA_C3_STREAM
          service();
          int mask = sf != 8 || pump.bw == 203125 ? 3 : pump.bw == 125000 ? 1 : 0;
          if (peak >= 0 && !(cached & mask))
            trackClock(position, peak / 2, shift);
#else
          if (peak >= 0 && (cached & 3) == 0) trackClock(position, peak / 2, shift);
#endif
          clock.position += clock.rate;
          int saved = (peak - sampleSlip) & (2 * N - 1);
#ifdef GLORA_C3_STREAM
          saved |= peakQuality << 9;
#endif
          peaks[cached++] = peak < 0 ? peak : saved;
#else
          peaks[cached++] = tone(off);
#endif
        }
        int v = peaks[k++];
        if (v < 0) {
          shortFrame = true;
          return false;
        }
        int sym = ((v - cfo + 1) & (2 * N - 1)) >> 1;
        int g = (sym - 1) & (N - 1);
        g ^= g >> 1;
        for (int j = 0; j < rows; j++) {
          service();
          int r = i - j - 1;
          if (r < 0)
            r += rows;
          if (r >= rows)
            r -= rows;
          cw[r] = 2 * cw[r] + ((g >> (sf - 1 - j)) & 1);
        }
      }
      for (int j = 0; j < rows; j++) {
        service();
        nib[used + j] =
            circular ? tables->code[(16 << cr) - 32 + cw[j]] : lora_hamming_decode(cw[j], cr);
      }
      // CR 4/5 has a parity bit. Reject invalid payload and CRC rows before
      // accepting a compensated error in the last two bytes and the CRC.
      if (circular && used && cr == 1) {
        for (int j = 0; j < rows && used + j < 9 + 2 * len; j++) {
          service();
          if (nib[used + j] & 128) {
#ifdef GLORA_C3_STREAM
            bool tail = used + j >= 1 + 2 * len;
            bool single = true;
            for (int r = j + 1; r < rows && used + r < 9 + 2 * len; ++r)
              if (nib[used + r] & 128) single = false;
            service();
            if (single && !(tail && repairedTail) && restoreErasure(k, cfo, j, used, cw)) {
              repairedTail |= tail;
              ++recovered;
              continue;
            }
#endif
            parityFailed = true;
            return false;
          }
        }
      }
      if (!used) {
        len = nib[0] * 16 + nib[1];
        cr = nib[2] >> 1;
        unsigned p, q;
        service();
        if (circular) {
          if (len < 1 || len > int(Tables::capacity) || cr < 1 || cr > 4)
            return false;
          unsigned h = tables->header[len - 1][cr - 1];
          p = h >> 4;
          q = h & 15;
        } else
          lora_header_check(nib, &p, &q);
        if (!(nib[2] & 1) || cr < 1 || cr > 4 || len < 1 ||
            len > int(circular ? Tables::capacity : sizeof data) ||
            p != nib[3] || q != nib[4])
          return false;
      }
      if (circular && used == 0)
        headerAt = begin;
#ifdef GLORA_C3_STREAM
      if (!used) service();
#endif
      used += rows;
    }
    service();
    if (!circular)
      lora_whitening_seq(data, len);
    for (int i = 0; i < len; i++) {
      service();
      data[i] = (circular ? tables->white[i] : data[i]) ^ (nib[5 + 2 * i] | (nib[6 + 2 * i] << 4));
    }
    uint8_t *r = nib + 5 + 2 * len;
    service();
    int crc = 0;
    if (circular) {
      for (int i = 0; i < len - 2; i++) {
        service();
        unsigned x = (crc >> 8) ^ data[i];
        x ^= x >> 4;
        crc = (uint16_t)((crc << 8) ^ (x << 12) ^ (x << 5) ^ x);
      }
      if (len >= 2)
        crc ^= data[len - 1] | (data[len - 2] << 8);
      else if (len == 1)
        crc = data[0];
    } else
      crc = lora_frame_crc(data, len);
    if (crc != (r[0] | r[1] << 4 | r[2] << 8 | r[3] << 12)) {
#ifdef GLORA_PACKET_RADIO
      after = off;
      ++crcFailed;
#else
      if (circular && cr == 1)
        ++crcFailed;
#endif
      return false;
    }
    after = off;
    start = begin;
    carrier = delta(cfo);
    length = len;
    return true;
  }
  int length;
  // Compare adjacent symbols in the stored stream. Cost is linear in skipped samples.
  // Quantized codes retain the sign. First differences remove constant offsets.
  IQ fftInput(unsigned i) const {
#ifdef GLORA_C3_STREAM
    IQ z = code(i);
    return {z.x * 2, z.y * 2};
#else
    unsigned v = reinterpret_cast<const uint8_t *>(samples)[i];
    return {tables->val[v & 15], tables->val[v >> 4]};
#endif
  }
  IQ code(int i) const {
#ifdef GLORA_C3_STREAM
    uint16_t pair = history(i);
    return {int8_t(pair), int8_t(pair >> 8)};
#else
    const int8_t *p = (const int8_t *)samples;
    if (!tiny)
      return {p[2 * i], p[2 * i + 1]};
    uint8_t b = p[i];
    return {(b & 8) ? -int(b & 7) : int(b & 7), (b & 128) ? -int((b >> 4) & 7) : int((b >> 4) & 7)};
#endif
  }
  int hint(int from) {
    int lag = 2 * N, hits = 0;
    for (int pos = from + lag; pos + lag <= size; pos += lag) {
      int re = 0, im = 0, energy = 0;
      for (int i = pos + 2; i < pos + lag; i += 4) {
        IQ a = code(i), b = code(i - 2), c = code(i - lag), d = code(i - lag - 2);
        int x = a.x - b.x, y = a.y - b.y, u = c.x - d.x, v = c.y - d.y;
        re += x * u + y * v;
        im += y * u - x * v;
        energy += x * x + y * y + u * u + v * v;
      }
      hits = (abs(re) + abs(im)) * 4 > energy ? hits + 1 : 0;
      if (hits >= 2)
        return pos > from + 4 * lag ? pos - 4 * lag : from;
    }
    return from;
  }
  bool run(const int16_t *in, int pairs, int spreading, bool compact = false, int from = 0,
           bool four = false, bool jump = false) {
    tiny = four;
    packed = compact;
    samples = in;
    size = pairs;
    sf = spreading;
    N = 1 << sf;
    count = 0;
    // A quarter wave and symmetry avoid software double-precision sin in the hot path.
    static const int16_t quarter[] = {
#include "quarter.inc"
    };
    for (int i = 0; i < N; i++) {
      int k = i * (256 / N);
      sine[i] = quarter[k];
      sine[N + i] = quarter[256 - k];
      sine[2 * N + i] = -quarter[k];
      sine[3 * N + i] = -quarter[256 - k];
    }
    int next = jump ? hint(from) : from;
    if (search(next))
      return true;
    return next != from && search(from);
  }
  // Coarse correlation locates the packet within about a symbol. A half-symbol
  // offset centres the down window in the two-symbol SFD. The peak difference
  // gives time modulo N samples. Validate both sync symbols at each hypothesis.
  HOT bool quick(int from) {
    int base = from + N;
    if (base + 40 * N > size)
      return false;
    int up = tone(base + 8 * N);
    int down = tone(base + 21 * N, true);
    int offset = delta(up - down - N) / 2;
    int foreignAt = -1;
    for (int slip = 0; slip < 4; slip++) {
      int aligned = base - offset + (slip == 0 ? 0 : slip == 1 ? N : slip == 2 ? -N : 2 * N);
      if (aligned < from - N / 2 || aligned < 0 || aligned + 40 * N > size)
        continue;
      int ref = tone(aligned + 8 * N);
      int first = delta(tone(aligned + 16 * N) - ref);
      int second = delta(tone(aligned + 18 * N) - ref);
      if (abs(delta(first - 48)) > 2 || abs(delta(second - 64)) > 2) {
        // Both sync chirps must land on the sync grid, with matching
        // repeated upchirps and an SFD, before skipping a foreign frame.
        if (abs(((first + 2) & 15) - 2) <= 2 && abs(((second + 2) & 15) - 2) <= 2 &&
            (abs(first) > 2 || abs(second) > 2) && abs(delta(tone(aligned + 14 * N) - ref)) <= 2 &&
            abs(delta(tone(aligned + 20 * N, true) - ref)) <= 2 &&
            abs(delta(tone(aligned + 22 * N, true) - ref)) <= 2) {
          // Half-symbol offsets can also look like a different sync.
          // Test every timing hypothesis before rejecting the frame.
          foreignAt = aligned;
        }
        continue;
      }
      for (int v = 0; v < 3; v++) {
        int at = aligned + (v & 1 ? -(v + 1) / 2 : v / 2);
        if (at < 0)
          continue;
        if (v)
          ref = tone(at + 8 * N);
        if (decodeAt(at, ref))
          return true;
#ifdef GLORA_C3_STREAM
        if (cannotRetry(at)) return false;
#endif
        if (crcFailed >= 2) {
          ++badCrc;
          return false;
        }
      }
    }
    if (headerAt < 0 && foreignAt >= 0) {
      ++foreign;
      headerAt = foreignAt;
    }
    return false;
  }
  HOT bool search(int from, int until = 0x7fffffff) {
    int pairs = size;
    // Windows spaced by 1/4 symbol. Look for both sync offsets following repeated upchirps.
    int prev[16];
    for (int k = 0; k < 16; k++) {
      service();
      prev[k] = 0;
    }
    for (int t = from + (circular ? 12 : 10) * N; t + 22 * N <= pairs && t < until; t += N / 2) {
      service();
      int i = (t >> (sf - 1)) & 15;
      int u = tone(t), a = prev[(i + 12) & 15], b = prev[(i + 8) & 15], c = prev[(i + 4) & 15];
      prev[i] = u;
      if (t < from + 17 * N - N / 2 || abs(delta(b - c)) > 2 || abs(delta(a - b - 48)) > 3 ||
          abs(delta(u - b - 64)) > 3)
        continue;
      int d = tone(t + 2 * N, true);
      if (d < 0)
        continue;
      int begin = t - 18 * N - delta(b - d) / 2;
      for (int shift : {0, -1, 1, -2, 2}) {
        int at = begin + shift;
        if (at < from || at + 40 * N > pairs)
          continue;
        int ref = tone(at + 8 * N);
        if (abs(delta(tone(at + 16 * N) - ref - 48)) > 2 ||
            abs(delta(tone(at + 18 * N) - ref - 64)) > 2)
          continue;
        if (decodeAt(at, ref))
          return true;
#ifdef GLORA_C3_STREAM
        if (cannotRetry(at)) return false;
#endif
        if (circular && crcFailed) {
          ++badCrc;
          return false;
        }
      }
      if (circular && headerAt >= 0)
        return false;
    }
    return false;
  }
};
