// C3 has one CPU and two usable, mutually exclusive SRAM grants. The ADC
// keeps its ring position across grants. Switch at the half-ring boundary,
// then process the completed half while the next one is being filled.
#include "c3_radio.h"
#include "iq_banks.h"
#ifdef GLORA_FREQCAL
#include "freqcal.h"
#endif
#include <cstdio>
#include "esp_cpu.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <new>
#include <cmath>
#include <cstring>

#define GLORA_C3_STREAM 1
#define RX_RING_SIZE 32768u
#define MMIO(x) (*(volatile uint32_t *)(x))
#define OWNER MMIO(0x600c1020)
#define DUMP MMIO(0x60033d5c)
#define LANES MMIO(0x60033d90)
static constexpr unsigned duration = 81920; // 8192 samples at 160/16 MHz
// One complex int8 pair per phase. A and B mirror phase 1 except for
// B's wrap guard. The active mirror changes only inside sample().
alignas(4) static uint16_t ring[RX_RING_SIZE/2];
static uint16_t *mirror;
static RTC_NOINIT_ATTR uint16_t shared[GUARD_WORDS*2];
static RTC_NOINIT_ATTR uint32_t edge[GUARD_WORDS];
static inline uint16_t history(unsigned i)
{
    unsigned at = (i >> 1) & 16383;
    if (!(i & 1)) return ring[at];
    return at < GUARD_WORDS*2 ? shared[at] : mirror[at];
}
static int level = -128, floor_level = -128;
static unsigned peak, backlog, expired, parity;
static bool receiving;
static int64_t busy_until;

struct Capture {
    unsigned deadline, base, block, written, total, bw, prev;
    uint16_t pending[104];
    int dcx, dcy;
    unsigned energy, clips, misses;
    unsigned preamble_sum, preamble_count;
    bool active;
    void sample();
};
static Capture pump;

static void IRAM_ATTR __attribute__((noinline)) service()
{
    // Keep most of the inter-bank budget for FFTs. Spill absorbs cold fills.
    if (pump.active && (int32_t)(esp_cpu_get_cycle_count() - pump.deadline) >= -3350)
        pump.sample();
}

#include "../../../esp8266/modem/src/mini.h"
static Tables lookup;
static Mini rx;


static inline uint8_t compact(int x)
{
    x = (x + 4) >> 3;
    if (__builtin_expect(unsigned(x + 127) > 254, 0)) x = x < 0 ? -127 : 127;
    return uint8_t(x);
}

static unsigned stack_free, lag_pc, max_slip, merged, overruns, banks;
static unsigned guard_miss, index_miss, words_miss, runs_miss, max_words, max_runs, restored;
extern "C" void c3_capture_stats(char *buf, unsigned n)
{
    snprintf(buf, n, "guard=%u index=%u words=%u runs=%u max_words=%u max_runs=%u restored=%u\n",
             guard_miss, index_miss, words_miss, runs_miss, max_words, max_runs, restored);
}
static int min_free = duration;
extern "C" void c3_timing(char *buf, unsigned n)
{
    snprintf(buf, n, "banks=%u lag=%u free=%d merged=%u overruns=%u backlog=%u peak=%u stack=%u expired=%u parity=%u pc=%08x\n",
             banks, max_slip, min_free, merged, overruns, backlog, peak, stack_free, expired, parity, lag_pc);
}

// A rectangular low-pass over one half chip. Bias both signed fields and
// accumulate each in its own lane, ignoring all twelve metadata bits.
template<int BW> static inline __attribute__((always_inline))
void decimate(Capture &c, const uint32_t *src)
{
    constexpr unsigned count = BW * 1024u / 1000000u;
    constexpr unsigned step = 8000000 / BW;
    static_assert(count * step + (BW == 203125 ? count * 5 / 13 : 0) == HALF);
    unsigned sum = 0, rails = 0, rem = 0, start = (c.written >> 1) & 16383;
    int dcx = c.dcx, dcy = c.dcy;
    for (unsigned j = 0; j < count; ++j) {
        unsigned both = 0, lo = 0;
        #pragma GCC unroll 16
        for (unsigned i = 0; i < step; ++i) {
            unsigned v = src[i] ^ 0x80200;
            both += v & 0xffc00;
            lo += v & 1023;
        }
        src += step;
        int bias = step * 512;
        if (BW == 203125 && (rem += 5) >= 13) {
            rem -= 13;
            unsigned v = *src++ ^ 0x80200;
            both += v & 0xffc00;
            lo += v & 1023;
            bias += 512;
        }
        int x = int(lo) - bias - (dcx >> 7);
        int y = int(both >> 10) - bias - (dcy >> 7);
        dcx += x;
        dcy += y;
        // Power statistics use the first phase. Both phases enter the decoder.
        unsigned at = (start + j/2) & 16383;
        unsigned iq = compact(x) | (compact(-y) << 8);
        if (!(j & 1)) {
            unsigned mag = abs(x) + abs(y);
            sum += mag >> 1;
            rails += mag > step * 288;
            ring[at] = iq;
        } else {
            if (at < GUARD_WORDS*2) shared[at] = iq;
            else mirror[at] = iq;
            c.pending[j/2] = iq;
        }
    }
    c.dcx = dcx;
    c.dcy = dcy;
    c.written += count;
    c.energy = (sum + 16) / 32;
    c.clips += 2 * rails;
}

void IRAM_ATTR Capture::sample()
{
    if (!active) { total = written; return; }
    unsigned bank = block++ & 1;
    while ((int32_t)(esp_cpu_get_cycle_count() - deadline) < 0) {}
    OWNER = base | (bank ? 10 : 4);
    asm volatile("fence rw,rw" ::: "memory");
    unsigned t = esp_cpu_get_cycle_count();
    unsigned slip = t - deadline;
    if (slip > max_slip) {
        max_slip = slip;
        lag_pc = reinterpret_cast<unsigned>(__builtin_return_address(0));
    }
    unsigned span = slip / 10 + 32;
    if (c3_shadow.used > max_words) max_words = c3_shadow.used;
    if (c3_shadow.runs > max_runs) max_runs = c3_shadow.runs;
    if (span > GUARD_WORDS || c3_shadow.overflow) {
        DUMP = 0;
        OWNER = base;
        asm volatile("fence rw,rw" ::: "memory");
        ++misses;
        guard_miss += span > GUARD_WORDS;
        index_miss += !!(c3_shadow.overflow & 1u);
        words_miss += !!(c3_shadow.overflow & 2u);
        runs_miss += !!(c3_shadow.overflow & 4u);
        total = written;
        active = false;
        return;
    }
    deadline += duration;
    volatile uint32_t *raw = bank ? C3_B + HALF : C3_A;
    volatile uint32_t *tail = bank ? C3_B : C3_A + HALF;
    if (bank) {
        unsigned n = 0;
        for (unsigned r = 0; r < c3_shadow.runs; ++r) {
            auto piece = c3_shadow.pieces[r];
            for (unsigned i = 0; i < piece.count; ++i) {
                unsigned w = c3_shadow.words[n++];
                if (w == C3_EMPTY) continue;
                raw[piece.offset+i] = w;
                ++merged;
            }
        }
        c3_shadow.runs = 0;
        c3_shadow.used = 0;
    }
    for (unsigned i = 0; i < prev; ++i) {
        unsigned w = edge[i];
        if (w != C3_EMPTY) raw[i] = w;
    }
    for (unsigned i = 0; i < span; ++i) {
        unsigned w = tail[i];
        edge[i] = w;
        if (w != C3_EMPTY) tail[i] = C3_EMPTY;
    }
    prev = span;
    mirror = reinterpret_cast<uint16_t *>(bank ? 0x3fcc0000 : 0x3fca8000);
    unsigned step = bw == 62500 ? 32 : bw == 125000 ? 64 : 104;
    if (written) {
        for (unsigned i = 0; i < step; ++i) {
            unsigned at = ((written >> 1) - step + i) & 16383;
            if (at >= GUARD_WORDS * 2) mirror[at] = pending[i];
        }
    }
    auto src = const_cast<const uint32_t *>(raw);
#ifdef GLORA_FREQCAL
    if (fc_active) fc_feed(src, HALF);
    else
#endif
    if (bw == 125000) decimate<125000>(*this, src);
    else if (bw == 62500) decimate<62500>(*this, src);
    else decimate<203125>(*this, src);
    unsigned dt = esp_cpu_get_cycle_count() - t;
    int left = int(duration) - int(slip + dt);
    if (left < min_free) min_free = left;
    overruns += left < 0;
    ++banks;
    if (dt > peak) peak = dt;
}

int c3_level(bool noise) { return noise ? floor_level : level; }
unsigned c3_peak_cycles() { return peak; }
bool glora_busy() { return receiving || esp_timer_get_time() < busy_until; }

void c3_reset_rx()
{
    guard_miss = index_miss = words_miss = runs_miss = max_words = max_runs = restored = 0;
    peak = max_slip = merged = overruns = banks = backlog = expired = parity = 0;
    min_free = duration;
    level = floor_level = -128;
    busy_until = 0;
}

// Look for repeated upchirps using half-chip samples. The phase of the
// inter-symbol product absorbs constant CFO. Differencing suppresses DC.
static bool correlated(unsigned at, unsigned n)
{
    int re = 0, im = 0, energy = 0;
    for (unsigned i = 2; i < 2 * n; i += 4) {
        unsigned p = at + i;
        auto a = rx.code(p & (RX_RING_SIZE - 1));
        auto b = rx.code((p - 2) & (RX_RING_SIZE - 1));
        auto c = rx.code((p - 2 * n) & (RX_RING_SIZE - 1));
        auto d = rx.code((p - 2 * n - 2) & (RX_RING_SIZE - 1));
        int x = a.x - b.x, y = a.y - b.y, u = c.x - d.x, v = c.y - d.y;
        re += x * u + y * v;
        im += y * u - x * v;
        energy += x * x + y * y + u * u + v * v;
        if (!(i & 12)) service();
    }
    return energy && 4 * (abs(re) + abs(im)) > energy;
}

static bool capture(unsigned sf, unsigned samples)
{
    unsigned n = 1u << sf;
    pump.base = OWNER & ~15u;
    LANES = 0xc2040;
    DUMP = 0;
    c3_shadow.runs = 0;
    c3_shadow.used = 0;
    c3_shadow.overflow = 0;
    for (unsigned i = HALF; i < 2*HALF; ++i) C3_A[i] = C3_EMPTY;
    for (unsigned i = 0; i < GUARD_WORDS; ++i) C3_B[i] = C3_EMPTY;
    OWNER = pump.base | 10;
    DUMP = 0x80034000;
    pump.deadline = esp_cpu_get_cycle_count() + duration + 160;
    pump.active = true;
#ifdef GLORA_FREQCAL
    if (fc_active) {
        while (pump.active && fc_count < FC_PAIRS) pump.sample();
        return fc_count == FC_PAIRS;
    }
#endif
    unsigned hits = 0, probe = 2 * n, hold = 0;
    while (pump.active && (pump.written < samples || receiving)) {
        pump.sample();
        while (pump.active && probe + 2 * n <= pump.written) {
            if (pump.written - probe + 2*n > RX_RING_SIZE || pump.written >= pump.total) {
                rx.stale = true;
                return false;
            }
            bool match = correlated(probe, n);
            hits = match ? hits + 1 : 0;
            if (hits >= 3) {
                receiving = true;
                hold = probe + 8 * n;
                // The decoder can finish many banks after the RF burst.
                // Measure the repeated preamble while the signal is present.
                if (pump.preamble_count < 16) {
                    pump.preamble_sum += pump.energy;
                    ++pump.preamble_count;
                }
            }
            if (receiving && !match && probe >= 18 * n) {
                unsigned from = probe - 18 * n;
                while (pump.active && pump.written < from + 46 * n) pump.sample();
                rx.size = pump.written;
                if (pump.active && rx.quick(from)) return true;
                if (pump.active && !rx.stale && rx.headerAt < 0 &&
                    rx.search(from, from + 24 * n)) return true;
                if (rx.headerAt >= 0 || rx.stale) return false;
                receiving = false;
                pump.preamble_sum = pump.preamble_count = 0;
                hits = 0;
            }
            probe += 2 * n;
            if (probe > hold || probe > samples + 80 * n) receiving = false;
        }
        if (pump.written > samples + 90 * n) break;
    }
    return false;
}

// The caller's stack may be in either ADC block. The sole highest-priority
// worker stays in block 0. IRQs run with B available to the CPU.
extern "C" bool c3_capture(unsigned sf, unsigned samples)
{
    unsigned owner = OWNER;
    bool ok = capture(sf, samples);
    DUMP = 0;
    OWNER = owner;
    asm volatile("fence rw,rw" ::: "memory");
    pump.active = false;
    return ok && !pump.misses;
}

static StaticTask_t worker;
static StackType_t work_stack[4096];
static TaskHandle_t worker_task;
static StaticSemaphore_t ready_buf;
static SemaphoreHandle_t ready;
static unsigned requested_sf, requested_samples;
static bool result;

static void collect(void *)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        c3_irq_begin(true);
        result = c3_capture(requested_sf, requested_samples);
        c3_irq_end();
        stack_free = uxTaskGetStackHighWaterMark(nullptr);
        xSemaphoreGive(ready);
    }
}

static void run_worker(unsigned sf, unsigned samples)
{
    if (!worker_task) {
        ready = xSemaphoreCreateBinaryStatic(&ready_buf);
        worker_task = xTaskCreateStatic(collect, "iq", sizeof work_stack, nullptr, configMAX_PRIORITIES - 1, work_stack, &worker);
    }
    requested_sf = sf;
    requested_samples = samples;
    xTaskNotifyGive(worker_task);
    xSemaphoreTake(ready, portMAX_DELAY);
}

#ifdef GLORA_FREQCAL
extern "C" unsigned c3_measure_clock(struct fc_result out[2])
{
    static_assert(sizeof ring >= FC_BYTES);
    pump = {};
    pump.bw = 125000;
    unsigned start = overruns;
    fc_begin(ring);
    run_worker(7, 0);
    fc_active = false;
    if (!result || overruns != start) return GLORA_FAILED;
    fc_finish(out);
    return GLORA_OK;
}
#endif

unsigned c3_rx_run(const glora_config *cfg, unsigned ms, glora_receiver receive,
                   bool (*stop)(void), glora_rx_stats *stats)
{
    unsigned sf = cfg->sf, bw = cfg->bandwidth;
    static unsigned prepared_sf;
    tables = &lookup;
    if (prepared_sf != sf) {
        lookup.prepare(sf);
        prepared_sf = sf;
        floor_level = -128;
    }
    int64_t end = esp_timer_get_time() + 1000LL * (ms ? ms : 100);
    do {
        if (stop && stop()) break;
        int64_t left = end - esp_timer_get_time();
        if (left <= 0) break;
        unsigned us = left < 24000 ? left : 24000;
        pump = {};
        pump.bw = bw;
        pump.total = 6 * bw;
        new (&rx) Mini{};
        rx.circular = true;
        rx.run(reinterpret_cast<int16_t *>(ring), 0, sf, true, 0, false);
        receiving = false;
        run_worker(sf, (uint64_t)us * 2 * bw / 1000000);
        bool ok = result;
        receiving = false;
        // The application can poll only between grants. Hold activity
        // for one symbol after a header, including rejected packets.
        if (rx.headerAt >= 0)
            busy_until = esp_timer_get_time() + (1000000u << sf) / bw;
        stats->gaps += pump.misses;
        stats->captures += pump.misses;
        stats->rejected += !ok && rx.headerAt >= 0 && !rx.crcFailed && !pump.misses;
        stats->checked += pump.written;
        stats->clipped += pump.clips;
        expired += rx.expiredRetry;
        parity += !ok && rx.parityFailed;
        stats->lost += rx.stale;
        stats->detected += rx.headerAt >= 0;
        unsigned energy = ok && pump.preamble_count ?
                          pump.preamble_sum / pump.preamble_count : pump.energy;
        level = (int)fminf(0, 20 * log10f(1 + energy) - 60 - c3_gain());
        if (ok) {
            restored += rx.recovered;
            ++stats->decoded;
            glora_signal sig{};
            sig.cfo_hz = int64_t(rx.carrierFine) * bw / (128 * rx.N);
            sig.snr_q2 = 40 * log10f((1.f + rx.signalSum) * rx.N / (1.f + rx.noiseSum));
            sig.gain = c3_gain();
            sig.power = energy;
            sig.scale = 100;
            sig.rssi = level;
            if (receive) receive(rx.data, rx.length, &sig);
            break;
        }
        if (rx.crcFailed) {
            ++stats->failed;
            if (receive) receive(nullptr, 0, nullptr);
        }
        if (!pump.misses && rx.headerAt < 0) {
            if (floor_level == -128 || level < floor_level) floor_level = level;
            else if (level > floor_level + 2) ++floor_level;
        }
        if (pump.clips > pump.written / 50 && c3_gain() > 32) c3_set_gain(c3_gain() - 6);
        else if (!pump.clips && pump.energy < 50 && c3_gain() < 54) c3_set_gain(c3_gain() + 1);
    } while (esp_timer_get_time() < end);
    return GLORA_OK;
}
