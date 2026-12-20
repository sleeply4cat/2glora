#include "../../common/fir.h"
#include "mini.h"
#include <new>
static inline __attribute__((always_inline)) int packIQ(int v) {
  int q = (v < 0 ? -v : v) >> 4;
  if (q > 2032)
    q = 2032;
  if (q >= 32) {
    unsigned e = 27 - __builtin_clz((unsigned)q);
    q = (e << 4) + (q >> e);
  }
  return v < 0 ? -q : q;
}
static inline __attribute__((always_inline)) uint32_t tick() {
  uint32_t t;
  asm volatile("rsr %0,ccount" : "=a"(t));
  return t;
}
static inline __attribute__((always_inline)) unsigned nibble(int v) {
  unsigned a = (abs(v) + 8) >> 4;
  return (v < 0 ? 8 : 0) | (a > 7 ? 7 : a);
}
static uint32_t *buf;
static unsigned trigger;
static void IRAM_ATTR live(unsigned n, unsigned step, unsigned flags, unsigned shift,
                           unsigned lag = 0) {
  if (!buf)
    buf = (uint32_t *)malloc(38912);
  bool tiny = flags & 256;
  if (!buf || (tiny && (!(flags & 64) || !lag)) ||
      n > (tiny ? 38912 : ((flags & 64) ? 19456 : 9728)) || step < 200 || step > 1600 ||
      shift > 24) {
    Serial.println("L error");
    return;
  }
  unsigned cfg = (rd32(IQ_CTRL) & 0x7ff80000u) | 0x1fffc | ((flags & 1) << 18);
  unsigned rx = rd32(RX_CTRL), mac = rd32(MAC_RX_CTRL);
  if (flags & 4) {
    wr32(MAC_RX_CTRL, mac & ~MAC_RX_EN);
    wr32(RX_CTRL, rx | RX_CTRL_STOP);
  }
  unsigned end = 0, changes = 0, over = 0, prev = 0, qprev = 0, late = 0;
  // Optional circular pre-trigger buffer. Compare adjacent symbols after first differencing.
  unsigned limit = lag ? 60000 : n, write = 0, hits = 0;
  int re = 0, im = 0, power = 0;
  trigger = 0;
  if (lag)
    memset(buf, 0, tiny ? n : n * 2);
  noInterrupts();
  wr32(IQ_CTRL, cfg);
  wr32(IQ_CTRL, cfg | 1);
  wr32(IQ_CTRL, cfg | 3);
  unsigned start = tick(), target = start, low = 0, frac = 0;
  for (unsigned j = 0; j < limit; j++) {
    target += step;
    if (step == 394) {
      frac += 2;
      if (frac >= 13) {
        target--;
        frac -= 13;
      }
    }
    while ((int32_t)(tick() - target) < 0) {
    }
    unsigned t = tick(), a = rd32(IQ_I), b = rd32(IQ_Q);
    unsigned ctl = rd32(IQ_CTRL);
    if ((ctl >> 31) && !end)
      end = j + 1;
    changes += a != prev || b != qprev;
    if (t - target > late)
      late = t - target;
    over += (t - target) > step / 2;
    if (flags & 64) {
      int ia = packIQ((int32_t)(a - prev) >> shift), ib = packIQ((int32_t)(b - qprev) >> shift);
      if (tiny) {
        ((uint8_t *)buf)[write] = nibble(ia) | (nibble(ib) << 4);
        // Keep full precision in a separate preamble detector history.
        if (!trigger)
          ((volatile uint16_t *)capBuffer)[j & 1023] = (ia & 255) | ((ib & 255) << 8);
      } else {
        int8_t *p = (int8_t *)buf;
        p[2 * write] = ia;
        p[2 * write + 1] = ib;
      }
    } else if (flags & 8)
      buf[j] = a;
    else if (flags & 16)
      buf[j] =
          ((a - prev) >> shift & 255) | (((b - qprev) >> shift & 255) << 8) | ((t - target) << 16);
    else
      buf[j] = ((a - prev) >> shift & 65535) | (((b - qprev) >> shift) << 16);
    if (lag && !trigger && j > lag + 2 && (j & 1)) {
      volatile int8_t *p = tiny ? (volatile int8_t *)capBuffer : (volatile int8_t *)buf;
      unsigned pos = tiny ? (j & 1023) : write, cap = tiny ? 1024 : n;
      unsigned old = pos >= lag ? pos - lag : pos + cap - lag;
      unsigned x0 = pos >= 2 ? pos - 2 : pos + cap - 2, y0 = old >= 2 ? old - 2 : old + cap - 2;
      int x = p[2 * pos] - p[2 * x0], y = p[2 * pos + 1] - p[2 * x0 + 1];
      int u = p[2 * old] - p[2 * y0], v = p[2 * old + 1] - p[2 * y0 + 1];
      re += x * u + y * v;
      im += y * u - x * v;
      power += x * x + y * y + u * u + v * v;
      if (((j + 1) & (lag - 1)) == 0) {
        // 2*|correlation| / total power, using a max + 3/8 min magnitude estimate.
        int a0 = abs(re), a1 = abs(im);
        if (a0 < a1) {
          int tmp = a0;
          a0 = a1;
          a1 = tmp;
        }
        bool hit = power > 0 && 16 * a0 + 6 * a1 > 5 * power;
        hits = hit ? hits + 1 : 0;
        if (hits >= 2) {
          trigger = j + 1;
          limit = trigger + n - 5 * lag;
        }
        re = im = power = 0;
      }
    }
    if (++write == n)
      write = 0;
    prev = a;
    qprev = b;
    unsigned phase = ((target - start) >> ((flags & 32) ? 1 : 2)) & 32767;
    if ((flags & 2) && ((!low && phase >= 20480) || (low && phase >= 4096 && phase < 8192))) {
      low ^= 1;
      wr32(IQ_CTRL, (cfg & ~0x1fffc) | ((low ? 8191u : 32767u) << 2) | 3);
    }
  }
  unsigned dt = tick() - start;
  wr32(IQ_CTRL, cfg);
  if (flags & 4) {
    wr32(RX_CTRL, rx);
    wr32(MAC_RX_CTRL, mac);
  }
  interrupts();
  if (lag && trigger) {
    uint8_t *p = (uint8_t *)buf;
    if (!tiny) {
      write *= 2;
      n *= 2;
    }
    auto reverse = [p](int i, int k) {
      while (i < --k) {
        uint8_t q = p[i];
        p[i++] = p[k];
        p[k] = q;
      }
    };
    reverse(0, write);
    reverse(write, n);
    reverse(0, n);
  }
  Serial.printf("L base=%08x end=%u change=%u late=%u over=%u dt=%u cfg=%08x trigger=%u\r\n",
                (unsigned)buf, end, changes, late, over, dt, cfg, trigger);
}
static void receive(unsigned sf, unsigned step, unsigned flags, unsigned n, bool scan = false,
                    bool multi = false, bool compare = false, bool jump = false) {
  if (compare && (flags != 70 || n > 19456 || n < 8192)) {
    Serial.println("R invalid");
    return;
  }
  bool tiny = flags & 256;
  if (tiny && (!multi || !scan)) {
    Serial.println("R invalid");
    return;
  }
  bool filtered = flags & 128;
  flags &= ~128u;
  if (filtered && (scan || !(flags & 64) || step != 640)) {
    Serial.println("R invalid");
    return;
  }
  if (sf < 6 || sf > 8 || !n || n > (tiny ? 38912 : ((flags & 64) ? 19456 : 9728)) || step < 320 ||
      step > 1280 || (flags & ~327u)) {
    Serial.println("R invalid");
    return;
  }
  if (scan && (!(flags & 64) || n < 8192 || step < 394)) {
    Serial.println("R invalid");
    return;
  }
  live(n, filtered ? 320 : step, flags, 6, scan ? 2u << sf : 0);
  if (!buf)
    return;
  if (scan && !trigger) {
    Serial.println("R ok=0 timeout");
    if (multi)
      Serial.println("Z");
    return;
  }
  static_assert(sizeof(Mini) <= 8192, "decoder scratch");
  Mini *rx = new ((void *)capBuffer) Mini;
  unsigned t = micros();
  if (filtered) {
    // Two compressed input pairs occupy the same four bytes as one CS16 output.
    fir_state h = {};
    int8_t *x = (int8_t *)buf;
    int16_t *y = (int16_t *)buf;
    for (unsigned i = 0; i < n; i++) {
      fir_push(&h, Mini::expand(x[2 * i]), Mini::expand(x[2 * i + 1]));
      if (i & 1) {
        y[i - 1] = fir_output(h.i + h.cursor);
        y[i] = fir_output(h.q + h.cursor);
      }
    }
    n /= 2;
    flags &= ~64u;
  }
  // Paired replay uses the same captured samples and timing for both quantizers.
  int from = 0;
  for (unsigned frame = 0; frame < (multi ? 8u : compare ? 2u : 1u); frame++) {
    bool ok = rx->run((int16_t *)buf, n, sf, flags & 64, from, tiny, jump && from > 0);
    unsigned dt = micros() - t;
    Serial.printf("R ok=%u fft=%d us=%u heap=%u", ok, rx->count, dt, ESP.getFreeHeap());
    if (ok) {
      Serial.printf(" start=%d cfo2=%d payload=", rx->start, rx->carrier);
      for (int i = 0; i < rx->length; i++)
        Serial.printf("%02x", rx->data[i]);
    }
    Serial.println();
    if (compare && !frame) {
      int8_t *in = (int8_t *)buf;
      for (unsigned k = 0; k < n; k++) {
        unsigned v = nibble(in[2 * k]) | (nibble(in[2 * k + 1]) << 4);
        ((uint8_t *)buf)[k] = v;
      }
      tiny = true;
      t = micros();
      continue;
    }
    if (!ok || !multi)
      break;
    // Allow for half-symbol ambiguity of the preceding timing estimate.
    from = rx->after - (2 << sf);
    if (from + (48 << sf) > (int)n)
      break;
    t = micros();
  }
  if (multi)
    Serial.println("Z");
}
