#ifdef GLORA_FREQCAL
#include "freqcal.h"
#endif
/*
 * Packet queue between the two DSP lanes and the USB endpoint.
 *
 * Each capture unit becomes one packet (see narrowband.h). Packets are
 * appended to a byte FIFO in unit order; core 0 drains the FIFO into the USB
 * Serial/JTAG endpoint from its idle loops. A packet that does not fit is
 * dropped whole, so the byte stream always stays aligned; the host sees the
 * gap in the packet's sample index.
 */
#include "stream.h"

#include "control.h"
#include "narrowband.h"
#include "board.h"
#include "lora_demod.h"
#include "lora_agc.h"
#include "platform.h"
#include "soc/usb_serial_jtag_reg.h"

#ifdef ESPDR_COMPACT_FIFO
#define FIFO_BYTES LORA_DEM_RING_RAM_BYTES
#else
#define FIFO_BYTES 12288u
#endif
#define USB_PACKET 64u
#define HEADER NB_HEADER_BYTES
#ifdef ESPDR_RX_MEDIUM_RING
#define BENCH_PAIRS LINK_THRESHOLD_PAIRS
#else
#define BENCH_PAIRS 16000u
#endif
#define STAGING_BYTES (HEADER + DSP_MAX_OUTPUTS * 4u)
#define CPU_CYCLES_PER_SECOND 240000000u
#define DRAIN_TIMEOUT_CYCLES (240u * 100000u) /* 100 ms without progress */
/* Shared sample memory: the packet FIFO, and - while the LoRa mode owns the
 * stream - the chip-rate demodulator ring. */
#ifdef ESPDR_LORA
_Static_assert(LORA_DEM_RING_RAM_BYTES >= FIFO_BYTES, "shared RAM is smaller than the USB FIFO");
#ifdef ESPDR_RX_HEAP
uint8_t *stream_ram;
#else
uint8_t stream_ram[LORA_DEM_RING_RAM_BYTES] __attribute__((aligned(16)));
#endif
#define fifo stream_ram
#else
static uint8_t fifo[FIFO_BYTES] __attribute__((aligned(16)));
#endif

#if LORA_RX_PRECISION || (defined(ESPDR_STANDARD_PHY) && LORA_AGC)
#define OBSERVE_ADC 1
#else
#define OBSERVE_ADC 0
#endif

dsp_config stream_cfg = {.r2 = 4, .format = NB_FORMAT_CS8, .shift = 4};
#ifdef ESPDR_STANDARD_PHY
dsp_config stream_run_cfg;
#endif
#if LORA_RX_PRECISION
#ifndef ESPDR_DECIM_CORE0
#error "RX precision telemetry requires a single decimator"
#endif
static bool rx_precision_active;
static unsigned rx_frac_bits;
#endif
#if OBSERVE_ADC
static uint32_t adc_checked, adc_rails;
#endif

#ifdef ESPDR_RX_HEAP
static uint8_t (*staging)[STAGING_BYTES];
uint8_t *lora_test_scratch;
static uint32_t *prefix;
static const uint32_t *prefix_end;
void stream_allocate_rx(void *(*allocate)(unsigned))
{
    dsp_allocate_rx(allocate);
    prefix = allocate((DSP_PREFIX_PAIRS + 4u) * sizeof(*prefix));
    staging = allocate(sizeof(*staging));
    lora_test_scratch = staging[0];
}
#elif defined(ESPDR_DECIM_CORE0)
/* One decimator, on core 0 (2glora): it decimates the units of both lanes, so one staging buffer. */
static uint8_t staging[1][STAGING_BYTES] __attribute__((aligned(16)));
#else
static uint8_t staging[2][STAGING_BYTES] __attribute__((aligned(16)));
#endif
static struct {
    /* head_* are owned by whoever holds the commit turn, tail_* by core 0. */
    volatile uint32_t head_total, tail_total;
    uint32_t head_pos, tail_pos;
    volatile uint32_t commit_seq;
    volatile uint32_t dropped_units, fifo_peak;
    uint32_t dropped_halfword; /* saturating count carried in the packet header */
} q;

volatile uint32_t stream_slips; /* unit joins accepted with a small slip, see capture.c */
volatile uint32_t stream_abort; /* set by capture.c when a run has failed */

void stream_begin(void)
{
    q.head_total = q.tail_total = 0;
    q.head_pos = q.tail_pos = 0;
    q.commit_seq = 0;
    q.dropped_units = 0;
    q.fifo_peak = 0;
    stream_abort = 0;
    stream_slips = 0;
#if OBSERVE_ADC
    adc_checked = adc_rails = 0;
#endif
#if LORA_RX_PRECISION
    rx_precision_active = lora_demod_active();
#endif
#ifdef ESPDR_STANDARD_PHY
    stream_run_cfg = stream_cfg;
    if (lora_demod_active()) {
        stream_run_cfg.r2 = lora_demod_bandwidth() == NBLORA_BW_WIDE ? (LORA_WIDE_INPUT_DIV3 ? 3 : 2) : 4;
#if LORA_RX_PRECISION
        stream_run_cfg.format = lora_demod_bandwidth() == NBLORA_BW_WIDE ? NB_FORMAT_CS8 : NB_FORMAT_CS16;
        rx_frac_bits = stream_cfg.shift < LORA_INPUT_FRAC_BITS ? stream_cfg.shift : LORA_INPUT_FRAC_BITS;
        if (stream_run_cfg.format == NB_FORMAT_CS16)
            stream_run_cfg.shift -= rx_frac_bits;
#else
        stream_run_cfg.format = NB_FORMAT_CS8;
#endif
    }
#endif
#ifdef ESPDR_LORA
    if (lora_demod_active()) {
        lora_demod_set_budget(LORA_UNIT_BUDGET_CYCLES);
#if LORA_RX_SPLIT
        lora_demod_begin_split();
#else
        lora_demod_begin();
#endif
    }
#endif
    memory_barrier();
}

uint32_t stream_stat(unsigned index)
{
    switch (index) {
    case NB_STAT_DROPPED: return q.dropped_units;
    case NB_STAT_FIFO_PEAK: return q.fifo_peak;
    case NB_STAT_SLIPS: return stream_slips;
#if OBSERVE_ADC
    case NB_STAT_ADC_CHECKED: return adc_checked;
    case NB_STAT_ADC_RAILS: return adc_rails;
#endif
#if LORA_RX_PRECISION
    case NB_STAT_CS8_OVERRANGE: return rx_precision_active ? lora_demod_cs8_overrange() : 0;
    case NB_STAT_HISTORY_CLIP: return rx_precision_active ? lora_demod_history_clipped() : 0;
    case NB_STAT_HISTORY_GAIN: return rx_precision_active ? lora_demod_history_scale_percent() : 0;
#endif
    default: return 0;
    }
}

unsigned stream_set(unsigned op, uint32_t value, uint32_t *effective)
{
    switch (op) {
    case NB_SET_DECIM:
        if (value < 2 || value > 4)
            return CTL_BAD_ARGUMENT;
        stream_cfg.r2 = value;
        *effective = stream_cfg.r2;
        return CTL_OK;
    case NB_SET_FORMAT:
        if (value > NB_FORMAT_CS8)
            return CTL_BAD_ARGUMENT;
        stream_cfg.format = value;
        *effective = stream_cfg.format;
        return CTL_OK;
    case NB_SET_OUTSHIFT:
        if (value > 12)
            return CTL_BAD_ARGUMENT;
        stream_cfg.shift = value;
        *effective = stream_cfg.shift;
        return CTL_OK;
    default:
        return CTL_UNKNOWN_OP;
    }
}

/* ---- USB ------------------------------------------------------------------------------ */

static inline uint32_t fifo_fill(void) { return q.head_total - q.tail_total; }

/*
 * Writes one packet if the endpoint has room. A full 64-byte packet waits for the hardware's IN-EMPTY status, which the
 * register description defines as "up to 64 bytes can be written now", and then writes all of it without polling in
 * between (the hardware flushes a full packet by itself): 4 us instead of 10 us, and 0.87 instead of 0.77 MB/s on the test host.
 * A shorter packet uses the byte-wise path and WR_DONE.
 */
static inline int usb_send_packet(const uint8_t *p, unsigned n)
{
    if (n == USB_PACKET) {
        if (!(REG(USB_SERIAL_JTAG_INT_RAW_REG) & USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_RAW))
            return 0;
        REG(USB_SERIAL_JTAG_INT_CLR_REG) = USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_CLR;
        for (unsigned i = 0; i < n; i++)
            REG(USB_SERIAL_JTAG_EP1_REG) = p[i];
        return 1;
    }
    if (!(REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE))
        return 0;
    REG(USB_SERIAL_JTAG_INT_CLR_REG) = USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_CLR; /* keep the status honest for the next packet */
    for (unsigned i = 0; i < n; i++) {
        while (!(REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE)) {
        }
        REG(USB_SERIAL_JTAG_EP1_REG) = p[i];
    }
    REG(USB_SERIAL_JTAG_EP1_CONF_REG) = USB_SERIAL_JTAG_WR_DONE;
    return 1;
}

/* Bench modes for comparison (NB_BENCH, mode 1 and 2): the old byte-wise write with a DATA_FREE poll per byte, and one DATA_FREE check
 * followed by 64 writes. */
static inline int usb_send_polled(const uint8_t *p, unsigned n)
{
    if (!(REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE))
        return 0;
    for (unsigned i = 0; i < n; i++) {
        while (!(REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE)) {
        }
        REG(USB_SERIAL_JTAG_EP1_REG) = p[i];
    }
    REG(USB_SERIAL_JTAG_EP1_CONF_REG) = USB_SERIAL_JTAG_WR_DONE;
    return 1;
}

static inline int usb_send_free(const uint8_t *p, unsigned n)
{
    if (!(REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE))
        return 0;
    for (unsigned i = 0; i < n; i++)
        REG(USB_SERIAL_JTAG_EP1_REG) = p[i];
    return 1;
}

static unsigned pump(unsigned min_bytes)
{
    uint32_t fill = fifo_fill();
    if (fill < min_bytes || fill == 0)
        return 0;
    if (!(REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE))
        return 0;
    unsigned n = fill < USB_PACKET ? fill : USB_PACKET;
    uint8_t chunk[USB_PACKET];
    unsigned pos = q.tail_pos;
    for (unsigned i = 0; i < n; i++) {
        chunk[i] = fifo[pos];
        if (++pos == FIFO_BYTES)
            pos = 0;
    }
    if (!usb_send_packet(chunk, n))
        return 0;
    q.tail_pos = pos;
    memory_barrier();
    q.tail_total += n;
    return n;
}

void stream_pump(void) { pump(USB_PACKET); }

void stream_finish(void)
{
    uint32_t since = cpu_cycles();
    while (fifo_fill()) {
        if (pump(1))
            since = cpu_cycles();
        else if (cpu_cycles() - since > DRAIN_TIMEOUT_CYCLES)
            break; /* host not reading: give up on the rest */
    }
#ifdef ESPDR_LORA
    if (lora_demod_active())
        lora_demod_finish();
#endif
}

/* ---- packets -------------------------------------------------------------------------- */

#if OBSERVE_ADC
/* Sample 1/64 of raw pairs. Rotate the start phase each unit so observations
 * do not always land on the same converter or decimator cadence. */
static unsigned observe_adc(const uint32_t *bank, unsigned first, unsigned count, uint32_t sequence,
                            unsigned *unit_checked)
{
    unsigned checked = 0, rails = 0;
    for (unsigned i = sequence & 63u; i < count; i += 64u) {
        uint32_t iq = bank[link_wrap((int)(first + i))];
        rails += lora_agc_adc_near_rail(iq);
        checked++;
    }
    adc_checked += checked;
    adc_rails += rails;
    *unit_checked = checked;
    return rails;
}
#endif

static inline __attribute__((always_inline)) void put16(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static inline __attribute__((always_inline)) void put32(uint8_t *p, uint32_t v)
{
    put16(p, v);
    put16(p + 2, v >> 16);
}

#ifdef ESPDR_RX_HEAP
/* The prefix and ring have identical alignment modulo 16, even at wrap.
 * No vector may read past the inactive bank or write past the saved tail. */
static inline __attribute__((always_inline)) void prefix_copy(uint32_t *dst, const uint32_t *src, unsigned n)
{
    while (n && ((uintptr_t)src & 15u)) {
        *dst++ = *src++;
        n--;
    }
    unsigned vectors = n >> 2;
    __asm__ volatile("loopnez %[count], 1f\n"
                     "ee.vld.128.ip q6, %[src], 16\n"
                     "ee.vst.128.ip q6, %[dst], 16\n"
                     "1:"
                     : [src] "+&a"(src), [dst] "+&a"(dst)
                     : [count] "a"(vectors) : "memory");
    for (unsigned i = 0; i < (n & 3u); i++)
        dst[i] = src[i];
}

static inline __attribute__((always_inline)) const uint32_t *save_prefix(const uint32_t *bank, unsigned end)
{
    unsigned at = link_wrap((int)end - (int)DSP_PREFIX_PAIRS);
    uint32_t *dst = prefix + (end & 3u);
    unsigned part = LINK_RING_PAIRS - at;
    if (part > DSP_PREFIX_PAIRS)
        part = DSP_PREFIX_PAIRS;
    prefix_copy(dst, bank + at, part);
    if (part < DSP_PREFIX_PAIRS)
        prefix_copy(dst + part, bank, DSP_PREFIX_PAIRS - part);
    return dst + DSP_PREFIX_PAIRS;
}
#endif

/*
 * Body of stream_unit() and stream_unit_core1(), inlined into both so core 1
 * runs its copy from its own instruction bank and never fetches from core 0's.
 * `core1` is a constant at each call site.
 */
static inline __attribute__((always_inline)) void unit_body(const unsigned core1, const bool rf_only,
                                                            uint32_t sequence,
                                                            const uint32_t *cur, const uint32_t *prev,
                                                            unsigned first, unsigned count, uint32_t start,
                                                            uint32_t out_start)
{
    uint8_t *buf = staging[core1];
    void (*idle)(void) = core1 || rf_only ? 0 : stream_pump;
    int have_prev = sequence != 0;
#ifdef ESPDR_RX_HEAP
    /* The ADC owns the entire previous bank already. Keep a linear copy
     * of the last samples outside both banks, aligned for vector loads. */
    if (rf_only && sequence) {
        prev = prefix_end;
        have_prev = DSP_LINEAR_PREFIX;
    }
#endif
    unsigned n = (core1 ? dsp_unit_core1 : dsp_unit)(stream_config(), cur, prev, first, count, start,
                                                     have_prev, buf + HEADER, idle);
#ifdef ESPDR_RX_HEAP
    if (rf_only) {
        unsigned end = link_wrap(first + count);
        prefix_end = save_prefix(cur, end);
    }
#endif

#ifdef ESPDR_LORA
    /* The LoRa demodulator takes the samples (sequence-tagged slots; no FIFO
     * turn needed) and the USB stream stays off in that mode. */
    if (lora_demod_active()) {
        /* Each capture lane owns one parity slot in the demodulator. The
         * core-1 helper copies before its staging buffer is reused, so no
         * shared relay pointer can be overwritten by an early lane. */
#if OBSERVE_ADC
        unsigned checked = 0, rails = 0;
#if !LORA_RX_PRECISION
        if (lora_agc_state.enabled || lora_agc_state.hold_steps)
#endif
            rails = observe_adc(cur, first, count, sequence, &checked);
        unsigned format = 0;
#if LORA_RX_PRECISION
        if (stream_config()->format == NB_FORMAT_CS16)
            format = 1u + rx_frac_bits;
#endif
        lora_demod_put_adc(sequence, buf + HEADER, n, format, checked, rails);
#else
        if (core1)
            lora_demod_put_core1(sequence, buf + HEADER, n);
        else
            lora_demod_put(sequence, buf + HEADER, n);
#endif
    }
#endif

#ifdef ESPDR_RX_HEAP
    if (rf_only && lora_demod_active())
#else
    if (rf_only)
#endif
        return;

    unsigned bytes_per = stream_config()->format == NB_FORMAT_CS16 ? 4 : 2;
    unsigned payload = n * bytes_per;
    unsigned total = HEADER + payload;

    /* Wait for our turn: packets must enter the FIFO in sequence order.
     * No demod pump here - this wait sits inside the unit service window,
     * and a pump step would push the next switch past its deadline. */
    while (q.commit_seq != sequence && !stream_abort) {
        if (!core1)
            stream_pump();
    }
    if (stream_abort)
        return;

#ifdef ESPDR_LORA
    if (!lora_demod_active()) {
#else
    {
#endif
        uint32_t dropped = q.dropped_units;
        buf[0] = NB_MAGIC0;
        buf[1] = NB_MAGIC1;
        put16(buf + 2, stream_config()->format | (stream_config()->r2 << 8));
        put16(buf + 4, n);
        put16(buf + 6, dropped > 0xFFFF ? 0xFFFF : dropped);
        put32(buf + 8, sequence);
        put32(buf + 12, out_start);
        put16(buf + 16, stream_config()->shift);
        uint32_t sum = 0;
        for (unsigned i = 0; i < HEADER - 2; i += 2)
            sum += buf[i] | (buf[i + 1] << 8);
        put16(buf + HEADER - 2, 0xFFFFu - (sum & 0xFFFFu));

        uint32_t fill = fifo_fill();
        if (FIFO_BYTES - fill >= total) {
            unsigned pos = q.head_pos;
            unsigned part = FIFO_BYTES - pos < total ? FIFO_BYTES - pos : total;
            for (unsigned i = 0; i < part; i++)
                fifo[pos + i] = buf[i];
            for (unsigned i = part; i < total; i++)
                fifo[i - part] = buf[i];
            pos += total;
            if (pos >= FIFO_BYTES)
                pos -= FIFO_BYTES;
            q.head_pos = pos;
            memory_barrier();
            q.head_total += total;
            if (fill + total > q.fifo_peak)
                q.fifo_peak = fill + total;
        } else {
            q.dropped_units++;
        }
    }
    memory_barrier();
    q.commit_seq = sequence + 1;
}

void stream_unit(uint32_t sequence, const uint32_t *cur, const uint32_t *prev, unsigned first, unsigned count,
                 uint32_t start, uint32_t out_start)
{
    unit_body(0, false, sequence, cur, prev, first, count, start, out_start);
}

#if LORA_RX_SPLIT
void stream_unit_rf(uint32_t sequence, const uint32_t *cur, const uint32_t *prev, unsigned first, unsigned count,
                    uint32_t start, uint32_t out_start)
{
#ifdef GLORA_FREQCAL
    if (fc_active) {
        unsigned part = LINK_RING_PAIRS - first;
        if (part > count) part = count;
        fc_feed(cur + first, part);
        if (part < count) fc_feed(cur, count - part);
        return;
    }
#endif
    unit_body(0, true, sequence, cur, prev, first, count, start, out_start);
}
#endif

#ifndef ESPDR_DECIM_CORE0
void CORE1_CODE stream_unit_core1(uint32_t sequence, const uint32_t *cur, const uint32_t *prev, unsigned first,
                                  unsigned count, uint32_t start, uint32_t out_start)
{
    unit_body(1, false, sequence, cur, prev, first, count, start, out_start);
}
#endif

/* The decimator the bench runs: core 1's when bit 0x100 of the argument is set - except in the one-decimator
 * build, which has none. */
#ifdef ESPDR_DECIM_CORE0
#define bench_unit(arg) dsp_unit
#else
#define bench_unit(arg) ((arg) & 0x100 ? dsp_unit_core1 : dsp_unit)
#endif

#ifdef PROFILE
volatile uint32_t dsp_prof[4]; /* cycles per section of dsp_unit(), see dsp.c */
#if defined(PROFILE) && defined(DEC_N) && (DEC_N == 2 || DEC_N == 4)
uint32_t dsp_micro(unsigned seq); /* cycles of one piece of the lean stage 1, see dsp.c */
#endif
#endif
volatile uint32_t dsp_scalar_only;
/* ---- decimator timing ------------------------------------------------------------------ */

/* Runs outside a capture, on banks 0 and 1 (bank 3 holds the ROM's working memory). */
uint32_t stream_dsp_bench(uint32_t arg)
{
    if (arg & NB_DSP_VERIFY) { /* bytes that differ between the plain C and the SIMD FIR */
        uint32_t *c = (uint32_t *)CAPTURE_BANK_BASE, *p = (uint32_t *)(CAPTURE_BANK_BASE + CAPTURE_BANK_BYTES);
        uint32_t sd = 777;
        for (unsigned i = 0; i < DSP_RING_PAIRS; i++) {
            sd = sd * 1664525u + 1013904223u; c[i] = (sd >> 8) & 0xFFFFFu;
            sd = sd * 1664525u + 1013904223u; p[i] = (sd >> 8) & 0xFFFFFu;
        }
#ifdef ESPDR_RX_HEAP
        uint8_t *ref = stream_ram; /* FIFO is idle during the DSP bench */
#else
        uint8_t *ref = (uint8_t *)(CAPTURE_BANK_BASE + 2 * CAPTURE_BANK_BYTES);
#endif
        dsp_config vc = {.r2 = arg & 15, .format = (arg >> 4) & 1, .shift = 4};
        /* All four physical alignments, then a block crossing the bank wrap
         * and the join with the previous unit at a nonzero decimator phase. */
        const unsigned first[] = {0, 1, 2, 3, DSP_RING_PAIRS - 15u};
        uint32_t bad = 0;
        for (unsigned a = 0; a < sizeof(first) / sizeof(first[0]); a++) {
            uint32_t start = a == 4 ? 1u : 0u;
            dsp_scalar_only = 1;
            unsigned n0 = bench_unit(arg)(&vc, c, p, first[a], BENCH_PAIRS, start, 1, ref, 0);
            dsp_scalar_only = 0;
#ifdef ESPDR_RX_HEAP
            /* Compare the actual compact prefix with the full previous bank. */
            const uint32_t *saved = save_prefix(p, first[a]);
            unsigned n1 = bench_unit(arg)(&vc, c, saved, first[a], BENCH_PAIRS, start, DSP_LINEAR_PREFIX,
                                          staging[0] + HEADER, 0);
#else
            unsigned n1 = bench_unit(arg)(&vc, c, p, first[a], BENCH_PAIRS, start, 1, staging[0] + HEADER, 0);
#endif
            bad += n0 != n1;
            for (unsigned i = 0; i < n0 * (vc.format ? 2u : 4u) && i < DSP_MAX_OUTPUTS * 4u; i++)
                bad += ref[i] != staging[0][HEADER + i];
        }
        return bad;
    }
#ifdef PROFILE
    if (arg & NB_DSP_PROFILE_RESET)
        dsp_prof[0] = dsp_prof[1] = dsp_prof[2] = 0;
    if ((arg & 0xF000) == NB_DSP_PROFILE) {
#if defined(PROFILE) && defined(DEC_N) && (DEC_N == 2 || DEC_N == 4)
        if ((arg >> 8) & 15u)
            return dsp_micro((arg >> 8) & 15u);
#endif
        return dsp_prof[(arg >> 4) & 3];
    }
#endif
    uint32_t *cur = (uint32_t *)CAPTURE_BANK_BASE, *prev = (uint32_t *)(CAPTURE_BANK_BASE + CAPTURE_BANK_BYTES);
    uint32_t seed = 12345;
    for (unsigned i = 0; i < DSP_RING_PAIRS; i++) {
        seed = seed * 1664525u + 1013904223u;
        cur[i] = (seed >> 8) & 0xFFFFFu;
        seed = seed * 1664525u + 1013904223u;
        prev[i] = (seed >> 8) & 0xFFFFFu;
    }
    memory_barrier();
    dsp_config c = {.r2 = arg & 15, .format = (arg >> 4) & 15, .shift = 4};
    uint32_t t0 = cpu_cycles();
    bench_unit(arg)(&c, cur, prev, 0, BENCH_PAIRS, 0, 1, staging[0] + HEADER, 0);
    return cpu_cycles() - t0;
}

/* ---- throughput test ------------------------------------------------------------------ */

/* Streams 64-byte blocks (0xBE, 0xEF, 16-bit counter, ...) as fast as the host takes them. */
uint32_t stream_bench(unsigned seconds, unsigned mode)
{
    const uint32_t second = CPU_CYCLES_PER_SECOND;
    uint32_t sent = 0, counter = 0;
    uint32_t second_start = cpu_cycles(), last_progress = second_start;
    unsigned elapsed = 0;
    uint8_t block[USB_PACKET];
    while (!serial_rx_pending()) {
        uint32_t now = cpu_cycles();
        if (now - second_start >= second) {
            second_start += second;
            if (++elapsed == seconds)
                break;
        }
        if (now - last_progress > DRAIN_TIMEOUT_CYCLES * 5)
            break;
        block[0] = 0xBE;
        block[1] = 0xEF;
        put16(block + 2, counter);
        for (unsigned i = 4; i < USB_PACKET; i++)
            block[i] = (uint8_t)(i * 3 + counter);
        int sent_one = mode == 0 ? usb_send_packet(block, USB_PACKET)
                       : mode == 1 ? usb_send_polled(block, USB_PACKET)
                                   : usb_send_free(block, USB_PACKET);
        if (sent_one) {
            counter++;
            sent += USB_PACKET;
            last_progress = cpu_cycles();
        }
    }
    return sent;
}
