struct Hit {
  unsigned at, ready, bank;
  int len;
  uint8_t data[Tables::capacity];
};
#ifdef RX_RELAY
static unsigned relayLimit;
static bool relayAbort;
static Hit relayPacket;
static int relayCfo;
#ifdef GLORA_IQ_TX
static int observedHz;
static uint32_t observedAt;
#endif
#ifdef GLORA_PACKET_RADIO
static unsigned packetBandwidth = 125000;
static int8_t packetSnr;
static unsigned decodeErrors, ringOverruns, noSync, syncMisses;
static bool channelActive;
#include "packet_gain.h"
#endif
#endif
struct Banks {
  Mini *rx;
  unsigned lag, ahead, epoch, streaming;
  unsigned enhanced, weak, recovered, history;
  int rr[8], ii[8], ee[8];
  bool accumulated;
#ifdef RX_DIAG
  unsigned windows, energy, peakEnergy, cross, near, hitsRaw, strong;
#endif
  // Direct FIFO writes keep interrupts masked and let the sampler preempt output.
  HOT void put(unsigned c) {
#ifdef GLORA_PACKET_RADIO
    return;
#endif
    while (((U0S >> USTXC) & 255) >= 120)
      service();
    U0F = c;
    service();
  }
  HOT void hex(unsigned x, int digits = 8) {
    for (int i = digits - 1; i >= 0; i--) {
      unsigned v = (x >> (4 * i)) & 15;
      put(v < 10 ? '0' + v : 'a' + v - 10);
    }
  }
  HOT void emit(unsigned at, unsigned ready) {
    put('F');
    put(' ');
    hex(epoch);
    put(' ');
    hex(at);
    put(' ');
    hex(ready);
    put(' ');
    for (int i = 0; i < rx->length; i++)
      hex(rx->data[i], 2);
    put(10);
  }
  unsigned scan, hits, detected, frames, overrun, ffts, high, liveFrames, cycles, firstLost;
#ifdef GLORA_PACKET_RADIO
  Hit records[1];
#else
  Hit records[36];
#endif
  Tables tab;
  uint8_t magnitude[768];
  static inline __attribute__((always_inline)) int signedQ(unsigned a) {
    return (a & 8) ? -int(a & 7) : int(a & 7);
  }
  HOT bool correlated(unsigned pos) {
    int re = 0, im = 0, en = 0;
    for (unsigned i = pos + 2; i < pos + lag; i += 4) {
      service();
      unsigned a = pump.ring[i & (RX_RING_SIZE - 1)], b = pump.ring[(i - 2) & (RX_RING_SIZE - 1)],
               c = pump.ring[(i - lag) & (RX_RING_SIZE - 1)], d = pump.ring[(i - (lag + 2)) & (RX_RING_SIZE - 1)];
      int x = signedQ(a) - signedQ(b), y = signedQ(a >> 4) - signedQ(b >> 4);
      int u = signedQ(c) - signedQ(d), v = signedQ(c >> 4) - signedQ(d >> 4);
      re += x * u + y * v;
      im += y * u - x * v;
      en += x * x + y * y + u * u + v * v;
    }
    if (enhanced) {
      service();
      // Average the complex products of each pair of consecutive chirps.
      // Remove per-symbol DC before accumulating the weaker correlation.
      int sx = 0, sy = 0, su = 0, sv = 0;
      int cross = 0, quad = 0, power = 0;
      const unsigned shift = rx->sf + (enhanced == 2);
      for (unsigned i = pos; i < pos + lag; i += enhanced == 2 ? 1 : 2) {
        service();
        unsigned a = pump.ring[i & (RX_RING_SIZE - 1)], c = pump.ring[(i - lag) & (RX_RING_SIZE - 1)];
        int x = signedQ(a), y = signedQ(a >> 4), u = signedQ(c), v = signedQ(c >> 4);
        sx += x;
        sy += y;
        su += u;
        sv += v;
        cross += x * u + y * v;
        quad += y * u - x * v;
        power += x * x + y * y + u * u + v * v;
      }
      service();
      unsigned slot = history++ & 7;
      rr[slot] = cross - ((sx * su + sy * sv) >> shift);
      ii[slot] = quad - ((sy * su - sx * sv) >> shift);
      ee[slot] = power - ((sx * sx + sy * sy + su * su + sv * sv) >> shift);
      accumulated = false;
      if (history >= 6) {
        int r = 0, q = 0, e = 0;
        for (unsigned j = 0; j < 6; j++) {
          service();
          r += rr[(slot - j) & 7];
          q += ii[(slot - j) & 7];
          e += ee[(slot - j) & 7];
        }
        int a = abs(r), b = abs(q);
        int mag = a > b ? a + (b >> 1) : b + (a >> 1);
        int threshold = enhanced == 2 ? (rx->sf == 8 ? 22 : 17) : (rx->sf == 8 ? 16 : 12);
        accumulated = e > 0 && mag * threshold > e;
      }
    }
#ifdef RX_DIAG
    // Count all tested windows before the two-consecutive-hit rule.
    service();
    unsigned mag = abs(re) + abs(im);
    ++windows;
    energy += en;
    cross += mag;
    if (unsigned(en) > peakEnergy)
      peakEnergy = en;
    near += mag * 6 > unsigned(en);
    hitsRaw += mag * 4 > unsigned(en);
    strong += mag * 3 > unsigned(en);
    service();
#endif
    return en > 0 && (abs(re) + abs(im)) * 4 > en;
  }
  HOT void consume(unsigned boundary, bool last) {
    unsigned t = Pump::clock();
    pump.worker = 1;
    while (scan + lag <= boundary && (last || scan + ahead <= boundary)) {
      service();
      if (pump.written > scan + RX_RING_SIZE - 768) {
        if (!overrun)
          firstLost = scan;
        ++overrun;
#ifdef GLORA_PACKET_RADIO
        scan = (pump.written - RX_RING_SIZE + 768 + lag - 1) & ~(lag - 1);
#else
        scan += lag;
#endif
        hits = history = 0;
        continue;
      }
#ifdef RX_PROFILE
      unsigned startCorr = pump.cpu();
#endif
      hits = correlated(scan) ? hits + 1 : 0;
#ifdef RX_PROFILE
      pump.corr += pump.cpu() - startCorr;
      ++pump.windows;
#endif
#ifdef GLORA_PACKET_RADIO
      // All packet roles send 32 upchirps. Defer expensive sync searches while
      // the expected sync position still contains repeated upchirps.
      if (hits >= 2 && !enhanced && correlated(scan + 5 * lag)) {
        scan += lag;
        continue;
      }
#endif
      bool faint = enhanced && !hits && accumulated;
      if (hits >= 2 || faint) {
        unsigned from = scan > 3 * lag ? scan - 3 * lag : 0;
        ++detected;
        rx->count = 0;
        rx->size = boundary;
        rx->headerAt = -1;
        rx->crcFailed = 0;
        rx->stale = rx->parityFailed = rx->shortFrame = false;
        bool ok = false;
        if (faint) {
          ++weak;
          // The six correlations overlap. Their first crossing is not
          // tied to one exact symbol. Try nearby positions while data lasts.
          for (unsigned j = 4; j <= 8 && !ok; j++) {
            service();
            if (scan < j * lag || pump.written > scan - j * lag + 30000)
              break;
            from = scan - j * lag;
            rx->headerAt = -1;
            rx->crcFailed = 0;
            ok = rx->quick(from);
            if (rx->stale || rx->headerAt >= 0)
              break;
          }
          if (ok)
            ++recovered;
        } else {
          unsigned before = rx->foreign;
          ok = rx->quick(from);
          // Re-check a suspected foreign sync with a different SFD window.
          // No relaxed sync or CRC thresholds. Bound the work by ring age.
          if (!ok && rx->foreign != before && from >= lag / 2 && pump.written - from < 20500 &&
              !rx->stale) {
            int saved = rx->headerAt;
            rx->headerAt = -1;
            ok = rx->quick(from - lag / 2);
            if (ok)
              ++rx->shifted;
            else if (rx->headerAt < 0)
              rx->headerAt = saved;
          }
          if (!ok && rx->headerAt < 0 && !rx->stale)
            ok = rx->search(from, from + 11 * lag);
        }
        ffts += rx->count;
        if (rx->stale) {
          if (!overrun)
            firstLost = scan;
          overrun++;
          ok = false;
        }
        if (!ok && streaming) {
#ifdef GLORA_PACKET_RADIO
          if (rx->headerAt >= 0 && (rx->crcFailed || rx->parityFailed))
            ++decodeErrors;
          else if (rx->headerAt >= 0)
            ++syncMisses;
          else
            ++noSync;
#endif
          put('D');
          put(32);
          hex(epoch);
          put(32);
          hex(from);
          put(32);
          hex(pump.written - from);
          put(32);
          hex(rx->count, 4);
          put(32);
          hex(rx->stale           ? 1
              : rx->shortFrame    ? 2
              : rx->crcFailed     ? 3
              : rx->parityFailed  ? 4
              : rx->headerAt >= 0 ? 5
                                  : 6,
              1);
          put(10);
        }
#ifdef GLORA_PACKET_RADIO
        if (!ok && rx->crcFailed && rx->headerAt >= 0 && rx->after > rx->headerAt) {
          scan = (rx->after - lag) & ~(lag - 1);
        } else
#endif
        if (ok && streaming) {
          ++frames;
          liveFrames += pump.written < pump.total;
          emit(rx->start, pump.written);
#ifdef RX_RELAY
          if (relayLimit)
            break;
#endif
          scan = (rx->after - lag) & ~(lag - 1);
        } else if (ok && frames < sizeof records / sizeof records[0]) {
          Hit &h = records[frames++];
          h.at = rx->start;
          h.ready = pump.written;
          h.bank = (boundary + 16383) / 16384;
          h.len = rx->length;
          liveFrames += pump.written < pump.total;
          for (int k = 0; k < h.len; k++) {
            service();
            h.data[k] = rx->data[k];
          }
          scan = (rx->after - lag) & ~(lag - 1);
        } else if (!last && rx->shortFrame && !rx->stale && rx->sf == 8 &&
                   boundary < from + 20000) {
          // Retry a partial header/payload once enough new samples arrive.
          hits = 1;
          break;
        } else if (rx->headerAt >= 0) {
          // The sync and header already passed. Skip the rest of this
          // preamble and header, even when payload parity or CRC failed.
          scan = (rx->headerAt + 20 * lag) & ~(lag - 1);
        } else
          scan += 3 * lag;
        hits = history = 0;
      }
      scan += lag;
      if (pump.written > scan && pump.written - scan > high)
        high = pump.written - scan;
    }
    pump.worker = 0;
    cycles += Pump::clock() - t;
  }
};
#ifdef ESP8266
static void HOT streamBanks(unsigned step, unsigned blocks, unsigned margin, unsigned sf = 6,
                            bool streaming = false, unsigned enhanced = 0) {
  if ((step != 640 && step != 1280
#ifdef GLORA_IQ_TX
       && step != 394
#endif
      ) || (!streaming && (blocks < 2 || blocks > 10)) || sf < 6 ||
      sf > 8 || margin > 300) {
    Serial.println("B invalid");
    return;
  }
  if (!buf)
    buf = (uint32_t *)malloc(38912);
  if (!buf) {
    Serial.println("B heap");
    return;
  }
#ifdef GLORA_PACKET_RADIO
  static_assert(sizeof(Banks) < 8192, "records");
#else
  static_assert(sizeof(Banks) < 6144, "records");
#endif
#ifdef GLORA_PACKET_RADIO
  static Banks *b;
  static unsigned prepared;
  if (!b) b = new ((uint8_t *)buf + RX_RING_SIZE) Banks{};
  memset((void *)b, 0, offsetof(Banks, tab));
#else
  auto *b = new ((uint8_t *)buf + RX_RING_SIZE) Banks{};
#endif
  b->streaming = streaming;
  b->enhanced = sf >= 7 && enhanced <= 2 ? enhanced : 0;
  b->lag = 2u << sf;
  b->scan = b->lag;
  b->ahead = sf == 6 ? 6144 : sf == 7 ? 10240 : (step == 640 ? 12288 : 16384);
#ifdef GLORA_PACKET_RADIO
  b->ahead = 22 * b->lag;
#endif
  tables = &b->tab;
#ifdef GLORA_PACKET_RADIO
  if (prepared != sf) {
    tables->prepare(sf);
    prepared = sf;
  }
#else
  tables->prepare(sf);
#endif
  b->rx = new ((void *)capBuffer) Mini;
  b->rx->run((int16_t *)buf, 0, sf, true, 0, true);
  b->rx->circular = true;
  pump = {};
  pump.ring = (uint8_t *)buf;
  pump.magnitude = b->magnitude;
  for (unsigned i = 0; i < sizeof b->magnitude; ++i)
    pump.magnitude[i] = Pump::encode(i << 4);
#if F_CPU == 80000000L
  // UART step and margin are always in 160 MHz ticks.
  step /= 2;
  margin /= 2;
#endif
  pump.step = step;
  pump.total = streaming ? 0x7fffffffu : blocks * 16384;
  pump.margin = margin;
  unsigned rx = rd32(RX_CTRL), mac = rd32(MAC_RX_CTRL);
  unsigned cfg = (rd32(IQ_CTRL) & 0x7ff80000u) | 0x1fffc;
  pump.cfg = cfg;
  wr32(MAC_RX_CTRL, mac & ~MAC_RX_EN);
  wr32(RX_CTRL, rx | RX_CTRL_STOP);
#ifdef GLORA_PACKET_RADIO
  beginGain();
#endif
  noInterrupts();
  wr32(IQ_CTRL, cfg);
  wr32(IQ_CTRL, cfg | 1);
  wr32(IQ_CTRL, cfg | 3);
  pump.start = Pump::clock();
  pump.next = pump.start + step;
  if (streaming) {
    // Rebase by a whole number of rings, keeping a full span of history.
    constexpr unsigned span = 1u << 20;
    unsigned boundary = 0;
    b->put('Y');
    b->put(10);
    while (true) {
#ifdef GLORA_PACKET_RADIO
      boundary += 1024;
#else
      boundary += sf == 8 ? 1024 : 4096;
#endif
      while (pump.written < boundary)
        pump.sample();
      service();
      WDT_FEED();
#ifdef GLORA_PACKET_RADIO
      observeGain();
      if (hostCount || (U0S & 255)) break;
#else
      if ((U0S & 255) && (U0F & 255) == '!') {
#ifdef RX_RELAY
        relayAbort = true;
#endif
        break;
      }
#endif
#ifdef RX_RELAY
      if (relayLimit && pump.written >= relayLimit)
        break;
#endif
      service();
      b->consume(boundary, false);
#ifdef RX_RELAY
      if (relayLimit && b->frames)
        break;
#ifdef GLORA_PACKET_RADIO
      // End a quiet capture so beginGain can apply the recovered step.
      if (gainApplied && receiverGain.idleBlock(b->hits || b->accumulated))
        break;
#endif
#endif
      // One decode can advance capture by several blocks. Poll even if no scan is due.
      service();
      if (boundary >= 2 * span) {
        boundary -= span;
        pump.written -= span;
        b->scan -= span;
        ++b->epoch;
        b->put('E');
        b->hex(b->epoch);
        b->put(10);
      }
    }
    pump.total = pump.written;
  } else
    for (unsigned k = 1; k <= 4 * blocks; k++) {
      while (pump.written < k * 4096)
        pump.sample();
      if (k < 4 * blocks)
        b->consume(k * 4096, false);
    }
  unsigned dt = Pump::clock() - pump.start;
  wr32(IQ_CTRL, cfg);
#ifdef GLORA_PACKET_RADIO
  endGain();
#endif
  wr32(RX_CTRL, rx);
  wr32(MAC_RX_CTRL, mac);
  interrupts();
#ifdef GLORA_PACKET_RADIO
  ringOverruns += b->overrun;
  channelActive = b->hits >= 1 || b->accumulated || receiverGain.active;
  if (gainApplied) receiverGain.finish(b->frames != 0);
#endif
#ifdef RX_RELAY
  if (relayLimit) {
    if (b->frames && !relayAbort) {
      relayPacket.len = b->rx->length;
#ifdef GLORA_PACKET_RADIO
      float ratio = float(b->rx->signalSum + 1) / (b->rx->noiseSum + 1);
      packetSnr = int8_t(fmaxf(-128, fminf(127, roundf(40 * log10f(ratio)))));
#ifdef GLORA_IQ_TX
      observedAt = millis();
      observedHz = int(int64_t(b->rx->carrierFine) * packetBandwidth / (128 << sf));
#endif
#else
      relayCfo = b->rx->carrier;
#endif
      memcpy(relayPacket.data, b->rx->data, relayPacket.len);
      relayPacket.ready = Pump::clock();
    }
#ifdef GLORA_PACKET_RADIO
    return;
#endif
    Serial.printf("A pairs=%u half=%u miss=%u lost=%u heap=%u\r\n", pump.written,
                  pump.half, pump.miss, b->overrun, ESP.getFreeHeap());
    return;
  }
#endif
  b->consume(pump.total, true);
#ifdef RX_DIAG
  Serial.printf("Q windows=%u energy=%u peak=%u cross=%u near=%u hits=%u strong=%u\r\n",
                b->windows, b->energy, b->peakEnergy, b->cross, b->near, b->hitsRaw, b->strong);
#endif
#ifdef RX_PROFILE
  Serial.printf("P mhz=%u fft=%u transforms=%u corr=%u windows=%u retry=%u attempts=%u\r\n",
                ESP.getCpuFreqMHz(), pump.fft, pump.transforms, pump.corr, pump.windows,
                pump.retry, pump.attempts);
#endif
  if (streaming)
    Serial.printf("T epoch=%u pairs=%u retries=%u cfo=%u foreign=%u badcrc=%u weak=%u recovered=%u "
                  "shortFFT=%u refined=%u shifted=%u\r\n",
                  b->epoch, pump.written, b->rx->retries, b->rx->extraCfo, b->rx->foreign,
                  b->rx->badCrc, b->weak, b->recovered, b->rx->shortFFTs, b->rx->refined,
                  b->rx->shifted);
  Serial.printf("B count=%u online=%u detect=%u fft=%u lost=%u firstLost=%u backlog=%u work=%u "
                "cost=%u late=%u at=%u half=%u miss=%u done=%u dt=%u decode=%u heap=%u mhz=%u\r\n",
                b->frames, b->liveFrames, b->detected, b->ffts, b->overrun, b->firstLost, b->high,
                pump.whileDecoding, pump.maxcost, pump.late, pump.lateAt, pump.half, pump.miss,
                pump.done, dt, b->cycles, ESP.getFreeHeap(), ESP.getCpuFreqMHz());
  for (unsigned j = 0; !streaming && j < b->frames; j++) {
    Hit &h = b->records[j];
    Serial.printf("F at=%u ready=%u bank=%u payload=", h.at, h.ready, h.bank);
    for (int i = 0; i < h.len; i++)
      Serial.printf("%02x", h.data[i]);
    Serial.println();
  }
  Serial.println("Z");
}

#endif
