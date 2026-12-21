#ifdef GLORA_AIR14
#include "air14.h"
#endif
/*
 * Continuous acquisition on both CPU cores.
 *
 * The ADC dump engine writes pairs into whichever of the four capture banks
 * is selected, at a ring index that advances continuously across banks. Core
 * 0 services banks 0 and 2, core 1 banks 1 and 3. For each unit a core:
 *
 *   1. prepares the next bank: sentinel words where that bank's unit is
 *      predicted to start and end, so both edges can be found exactly later;
 *   2. polls until its bank holds LINK_THRESHOLD_PAIRS new pairs;
 *   3. switches the writer to the next bank (handing it to the other core);
 *   4. locates the exact first and last pair written, publishes the end as
 *      the next unit's start, and transmits the unit on its lane.
 *
 * Steady state needs no locking: the stagger alone keeps the cores apart.
 * The ownership, timing and sentinel checks only detect a broken schedule;
 * any failure stops the writer and ends the run on both cores.
 *
 * Each core runs its own copy of the loop from its own instruction SRAM bank
 * and transmits only from its own capture banks, so neither core can stall
 * the other during the cycle-exact transmit kernel.
 *
 * ESPDR_DECIM_CORE0 (narrowband build, the 2glora project): core 0 decimates
 * the units of both lanes. Core 1 only polls its banks, hands each unit to
 * core 0 and, in the legacy LoRa mode, runs the demodulator while it waits.
 *
 * LORA_RX_SPLIT (SDK spectral LoRa): core 1 owns every bank switch and runs
 * the decimator and acquisition FFT as the next bank fills. Core 0 handles
 * spectrum search, decoding and USB independently of the bank deadline.
 */
#include "capture.h"

#include <stdbool.h>

#include "control.h"
#include "hal/dedic_gpio_cpu_ll.h"
#include "link.h"
#include "platform.h"
#include "radio.h"
#include "soc/systimer_reg.h"
#include "soc/usb_serial_jtag_reg.h"
#ifdef ESPDR_NARROWBAND
#include "stream.h"
#ifdef ESPDR_LORA
#include "lora_demod.h"
#endif
#define NB_MAX_SLIP_PAIRS 8u /* see the join check in lane_loop() */
#endif

#define SENTINEL 0xA5C33C5Au
/* Sentinels ahead of a predicted unit start: the whole way a unit may run past the
 * threshold before the bank-age check stops it. With less, a lane that switches late
 * (a demodulator pump step overrunning, see PUMP_YIELD_PAIRS) makes the next bank's
 * start fall outside the probe, and the join fails as "start not found". */
#define START_GUARD (LINK_RING_PAIRS - LINK_THRESHOLD_PAIRS)
#define END_GUARD 1024u    /* sentinels ahead of a predicted unit end */
#define NOT_FOUND 0xFFFFFFFFu
#define TICKS_PER_SECOND 16000000u
/* A bank must be left before the writer could wrap around onto its own
 * unit: within this many pairs, 5 per 16 MHz timer tick at 80 Msps. */
#define MAX_BANK_AGE_PAIRS (LINK_RING_PAIRS - 128u)
/* Samples still in the ADC pipeline land shortly after a bank switch: within
 * 48 CPU cycles at 80 Msps, and five times that at 16 Msps. */
#define SWITCH_SETTLE_CYCLES_PER_PAIR_TICK 240u

#define ALWAYS_INLINE static inline __attribute__((always_inline))
#ifdef ESPDR_RX_HEAP
#define RX_BANKS 2u
#elif defined(ESPDR_RX_THREE_BANKS)
#define RX_BANKS 3u
#else
#define RX_BANKS CAPTURE_BANKS
#endif

/* Transmit descriptor; its layout is fixed by transmit.S. */
typedef struct {
    uint32_t reserved[2]; /* zero: XOR masks for checksum seed and end marker */
    uint32_t sequence;
    uint32_t layout;
    struct {
        uint32_t address;
        uint32_t groups; /* 16-pair groups in this fragment */
    } fragment[4];        /* head, contiguous bulk, wrapped bulk, tail */
} tx_descriptor;

_Static_assert(sizeof(tx_descriptor) == 48, "transmit.S descriptor layout");

#ifndef ESPDR_NARROWBAND
extern void transmit_lane0(tx_descriptor *tx);
extern void transmit_lane1(tx_descriptor *tx);
#endif

typedef struct {
    uint32_t units;
    uint64_t pairs;
    uint32_t service_max;
} lane_stats;

static struct {
    volatile uint32_t core1_ready, started, stopped, core1_done, stop_requested, stopped_by_host;
    /* Per-bank handoff state, published by the core that switched into it. */
    volatile uint32_t busy[CAPTURE_BANKS], valid[CAPTURE_BANKS], start[CAPTURE_BANKS];
    volatile uint32_t start_probe[CAPTURE_BANKS], end_probe[CAPTURE_BANKS];
    volatile uint32_t epoch[CAPTURE_BANKS];
#ifdef ESPDR_NARROWBAND
    /* Narrowband build: pairs and output samples before each bank's unit. */
    volatile uint32_t pair_start[CAPTURE_BANKS], out_start[CAPTURE_BANKS];
#ifdef ESPDR_DECIM_CORE0
    /* One decimator, on core 0 (2glora): the unit lane 1 has located, published as hand_seq. It sits in one of
     * lane 1's banks until core 0 has decimated it and cleared busy[] there. */
    volatile uint32_t hand_first, hand_count, hand_pair_start, hand_out_start, hand_seq, hand_done;
#endif
#endif
#if LORA_RX_SPLIT
    unsigned rf_dedicated;
    volatile uint32_t rf_progress;
#endif
    volatile uint32_t status, fail_lane, fail_detail;
    uint32_t t0, t_stop;
    uint64_t duration_ticks;
    uint32_t dump_control, max_bank_age, switch_settle; /* for the sample rate */
    lane_stats lane[2];
    tx_descriptor tx[2] __attribute__((aligned(16)));
} ring;

static volatile uint32_t core1_request;
#if LORA_RX_SPLIT
static bool rf_unjoined;
static bool (*application_poll)(void);

/* In the legacy layout dedicated mode is only entered for LoRa. */
ALWAYS_INLINE bool dedicated_demod(void)
{
#ifdef ESPDR_RX_HEAP
    return lora_demod_active();
#else
    return true;
#endif
}

void capture_set_application_poll(bool (*poll)(void))
{
    application_poll = poll;
}
_Static_assert(LINK_RING_PAIRS * sizeof(uint32_t) <= CAPTURE_BANK_BYTES / 2u,
               "capture must fit below the modem workspaces");
#endif

static struct {
    uint32_t status, detail, fail_lane, stopped_by_host;
    lane_stats lane[2];
    uint64_t ticks;
} last_run;

ALWAYS_INLINE uint32_t *bank(unsigned b) { return (uint32_t *)(CAPTURE_BANK_BASE + b * CAPTURE_BANK_BYTES); }
ALWAYS_INLINE unsigned capture_bank(uint32_t sequence) { return sequence % RX_BANKS; }
ALWAYS_INLINE unsigned prior_bank(unsigned b) { return (b + RX_BANKS - 1) % RX_BANKS; }

/* Low 32 bits of the 16 MHz system timer, without a function call. */
ALWAYS_INLINE uint32_t tick(void)
{
    REG(SYSTIMER_UNIT0_OP_REG) |= SYSTIMER_TIMER_UNIT0_UPDATE;
    while (!(REG(SYSTIMER_UNIT0_OP_REG) & SYSTIMER_TIMER_UNIT0_VALUE_VALID)) {
    }
    return REG(SYSTIMER_UNIT0_VALUE_LO_REG);
}

ALWAYS_INLINE void wait_cycles(uint32_t cycles)
{
    uint32_t start = cpu_cycles();
    while (cpu_cycles() - start < cycles) {
    }
}

/* Fills ring indices [at, at + count) of a bank with sentinels, wrapping. */
ALWAYS_INLINE void fill_sentinels(unsigned b, unsigned at, unsigned count)
{
    while (count) {
        unsigned n = LINK_RING_PAIRS - at;
        if (n > count)
            n = count;
        uint32_t *p = bank(b) + at;
        unsigned head = (-at) & 3;
        if (head > n)
            head = n;
        for (unsigned i = 0; i < head; i++)
            *p++ = SENTINEL;
        unsigned vectors = (n - head) / 4;
        if (vectors) {
            uint32_t value = SENTINEL;
            __asm__ volatile("ee.movi.32.q q6, %[v], 0\n"
                             "ee.movi.32.q q6, %[v], 1\n"
                             "ee.movi.32.q q6, %[v], 2\n"
                             "ee.movi.32.q q6, %[v], 3\n"
                             "loopnez %[n], 1f\n"
                             "ee.vst.128.ip q6, %[p], 16\n"
                             "1:"
                             : [p] "+a"(p)
                             : [v] "a"(value), [n] "a"(vectors)
                             : "memory");
        }
        for (unsigned i = head + vectors * 4; i < n; i++)
            *p++ = SENTINEL;
        count -= n;
        at = 0;
    }
    memory_barrier();
}

ALWAYS_INLINE void stop_writer(void)
{
    REG(DUMP_CTRL_REG) = ring.dump_control;
    memory_barrier();
    REG(DUMP_BANK_SELECT_REG) &= ~15u;
}

ALWAYS_INLINE void fail(unsigned code, unsigned lane, unsigned detail)
{
    if (!ring.status) {
        ring.fail_lane = lane;
        ring.fail_detail = detail;
        ring.status = code;
    }
    stop_writer();
    memory_barrier();
    ring.t_stop = tick();
    ring.stopped = 1;
#ifdef ESPDR_NARROWBAND
    stream_abort = 1; /* let a lane waiting for its packet turn give up */
#endif
}

/* Offset of the first written pair after a start probe; START_GUARD if none. */
ALWAYS_INLINE unsigned find_first_written(unsigned b, unsigned probe)
{
    const uint32_t *p = bank(b);
    if (p[link_wrap(probe + START_GUARD - 1)] == SENTINEL)
        return START_GUARD;
    unsigned lo = 0, hi = START_GUARD - 1;
    while (lo < hi) {
        unsigned mid = (lo + hi) / 2;
        if (p[link_wrap(probe + mid)] == SENTINEL)
            lo = mid + 1;
        else
            hi = mid;
    }
    return lo;
}

/* Ring index one past the last written pair, searching the end probe region
 * from the write index observed before the switch. */
ALWAYS_INLINE unsigned find_end(unsigned b, unsigned write_index, unsigned guard)
{
    const uint32_t *p = bank(b);
    unsigned origin = ring.end_probe[b];
    unsigned offset = link_wrap((int)write_index - (int)origin);
    if (offset >= guard || p[link_wrap(origin + guard - 1)] != SENTINEL)
        return NOT_FOUND;
    unsigned lo = offset, hi = guard - 1;
    while (lo < hi) {
        unsigned mid = (lo + hi) / 2;
        if (p[link_wrap(origin + mid)] == SENTINEL)
            hi = mid;
        else
            lo = mid + 1;
    }
    return link_wrap(origin + lo);
}

/*
 * Builds the transmit descriptor for pairs [first, first + count) of a bank.
 * The kernel sends whole 16-pair groups from 16-pair-aligned addresses, so a
 * partial head group is moved down to the aligned slot below it, and both
 * partial groups are zero-padded in place. The bank belongs to this core
 * until transmission ends, and the free arc of at least 96 pairs keeps the
 * head and tail groups apart.
 */
ALWAYS_INLINE void prepare_descriptor(unsigned lane, unsigned b, unsigned first, unsigned count,
                                      unsigned sequence)
{
    tx_descriptor *tx = &ring.tx[lane];
    uint32_t *p = bank(b);
    unsigned head = (-first) & 15;
    if (head > count)
        head = count;
    unsigned tail = (count - head) & 15;
    unsigned bulk = count - head - tail;
    unsigned head_at = first & ~15u;
    unsigned tail_at = link_wrap(first + count - tail);

    if (head) {
        for (unsigned i = 0; i < head; i++)
            p[head_at + i] = p[first + i];
        for (unsigned i = head; i < 16; i++)
            p[head_at + i] = 0;
    }
    if (tail)
        for (unsigned i = tail; i < 16; i++)
            p[tail_at + i] = 0;

    unsigned bulk_at = link_wrap(first + head);
    unsigned before_wrap = LINK_RING_PAIRS - bulk_at;
    if (before_wrap > bulk)
        before_wrap = bulk;

    tx->reserved[0] = 0;
    tx->reserved[1] = 0;
    tx->sequence = sequence;
    tx->layout = first | (count << 14) | (b << 28) | ((uint32_t)LINK_VERSION << 30);
    tx->fragment[0].address = (uint32_t)(p + head_at);
    tx->fragment[0].groups = head ? 1 : 0;
    tx->fragment[1].address = (uint32_t)(p + bulk_at);
    tx->fragment[1].groups = before_wrap / 16;
    tx->fragment[2].address = (uint32_t)p;
    tx->fragment[2].groups = (bulk - before_wrap) / 16;
    tx->fragment[3].address = (uint32_t)(p + tail_at);
    tx->fragment[3].groups = tail ? 1 : 0;
    memory_barrier();
}

#ifdef ESPDR_LORA
/* The demodulator's pump runs in a poll loop only while one whole call still ends this
 * many pairs before the threshold: a call returns within LORA_PUMP_CALL_CYCLES
 * (lora_demod.h) and the CPU clock is 15 times the 16 MHz timer. The threshold crossing
 * lands at epoch + 960 us whatever the lane does, so this is a time yield. The vendor's
 * 2800 pairs (175 us) were shorter than a call (up to 258 us measured): the switch came
 * up to 42 us late and the next join failed (measured 2026-12-09). */
#define PUMP_YIELD_PAIRS ((LORA_PUMP_CALL_CYCLES + 6000u) / 15u)
#define PUMP_LIMIT_PAIRS (LINK_THRESHOLD_PAIRS > PUMP_YIELD_PAIRS ? LINK_THRESHOLD_PAIRS - PUMP_YIELD_PAIRS : 0u)
#endif

#ifdef ESPDR_DECIM_CORE0
#ifdef ESPDR_LORA
/* Core 1's share of the demodulator while it polls its bank for the threshold (the poll
 * loop only, where epoch[b] is this bank's own). */
ALWAYS_INLINE void pump_demod(unsigned b)
{
    if (!lora_demod_active())
        return;
    uint32_t age = tick() - ring.epoch[b];
#if PUMP_LIMIT_PAIRS
    if (age < PUMP_LIMIT_PAIRS) {
        lora_demod_pump();
        return;
    }
#endif
#ifdef LORA_PUMP_PAYLOAD_CYCLES
    /* The full SF8 guard is longer than one medium-bank interval. A
     * bounded payload FFT fits in the early poll slot by itself. */
    if (age + (LORA_PUMP_PAYLOAD_CYCLES + 6000u) / 15u < LINK_THRESHOLD_PAIRS) {
        lora_demod_pump_payload();
        return;
    }
#endif
#ifdef ESPDR_STANDARD_PHY
    if (age < LINK_THRESHOLD_PAIRS - 1280u) {
        /* A single input chunk, with 80 us left to poll the bank boundary. */
        lora_demod_pump_feed();
    }
#endif
}
#else
#define pump_demod(b) ((void)0)
#endif

/*
 * Core 0 decimates the unit lane 1 has handed over, in sequence order: lane 1 publishes it before it wakes core 0
 * with valid[], so the unit of sequence 2k - 1 is always done before core 0's own 2k. The unit is read where it
 * lies, in lane 1's bank, which stays busy for the other lane until here.
 */
static void __attribute__((noinline)) decimate_handed(void)
{
    uint32_t sequence = ring.hand_seq;
    if (sequence == ring.hand_done)
        return;
    memory_barrier();
    unsigned b = capture_bank(sequence);
    stream_unit(sequence, bank(b), bank(prior_bank(b)), ring.hand_first, ring.hand_count, ring.hand_pair_start,
                ring.hand_out_start);
    ring.busy[b] = 0;
    memory_barrier();
    ring.hand_done = sequence;
}

#endif

ALWAYS_INLINE void lane_loop(const unsigned lane, void (*const transmit)(tx_descriptor *), const bool dedicated)
{
#ifdef ESPDR_NARROWBAND
    (void)transmit;
#endif
    uint64_t elapsed = 0;
    uint32_t previous_tick = ring.t0;
    for (unsigned sequence = dedicated ? 0u : lane; !ring.stopped; sequence += dedicated ? 1u : 2u) {
        lane_stats *stats = &ring.lane[sequence & 1u];
        unsigned b = capture_bank(sequence);
        unsigned next = (b + 1) % RX_BANKS;

        /* Wait for the other lane to move the writer into this bank and
         * publish its start. At 80 Msps that has always happened by now; at
         * 16 Msps a bank fills five times more slowly than a unit transmits. */
#ifdef ESPDR_DECIM_CORE0
        while (!ring.valid[b] && !ring.stopped) {
#ifdef ESPDR_LORA
            /* Once hardware switches, the deadline runs even before valid[b] is published. */
            if (!dedicated && lane == 1 && (REG(DUMP_BANK_SELECT_REG) & 15u) != (1u << b))
                lora_demod_pump();
#endif
        }
#else
        while (!ring.valid[b] && !ring.stopped) {
        }
#endif
        if (ring.stopped)
            break;
        ring.valid[b] = 0;

        if ((REG(DUMP_BANK_SELECT_REG) & 15u) != (1u << b)) {
            fail(ESP_FAIL_OWNER, lane, REG(DUMP_BANK_SELECT_REG));
            break;
        }
#ifdef ESPDR_DECIM_CORE0
        /* Lane 1's unit goes through the decimator before this lane checks busy[next] and takes its own. */
        if (!dedicated && lane == 0)
            decimate_handed();
#endif

        /* 1. Prepare the next bank before its predicted start. */
        uint32_t prepare_start = cpu_cycles();
        if (ring.busy[next]) {
            fail(ESP_FAIL_REUSE, lane, next);
            break;
        }
        unsigned probe = link_wrap(ring.start[b] + LINK_THRESHOLD_PAIRS);
        unsigned end_probe = link_wrap(probe + LINK_THRESHOLD_PAIRS);
        fill_sentinels(next, probe, START_GUARD);
        fill_sentinels(next, end_probe, END_GUARD);
        ring.start_probe[next] = probe;
        ring.end_probe[next] = end_probe;
        if (!dedicated && lane == 0 &&
            (REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_OUT_EP_DATA_AVAIL))
            ring.stop_requested = 1;
        uint32_t prepare_cycles = cpu_cycles() - prepare_start;

        unsigned written = link_wrap((int)REG(DUMP_WRITE_INDEX_REG) - (int)ring.start[b]);
        if (written >= LINK_THRESHOLD_PAIRS) {
            fail(ESP_FAIL_LATE_PREPARE, lane, written);
            break;
        }

        /* 2. Wait for the threshold. */
        unsigned write_index;
        uint32_t age;
        do {
            write_index = REG(DUMP_WRITE_INDEX_REG) & 0x3fffu;
            age = tick() - ring.epoch[b];
            if (ring.stopped)
                break;
            if (age > ring.max_bank_age) {
                fail(ESP_FAIL_LATE_POLL, lane, age);
                break;
            }
#ifdef ESPDR_NARROWBAND
#ifdef ESPDR_DECIM_CORE0
            /* One decimator (core 0): the demodulator's time is core 1's poll wait, the USB drain core 0's. */
#if LORA_RX_SPLIT
            if (dedicated) {
                unsigned filled = link_wrap((int)write_index - (int)ring.start[b]);
                /* Time against the ADC write position. Core 0 can read the
                 * system timer or finish a USB transaction without changing it. */
#ifdef ESPDR_RX_HEAP
                /* Threshold is the preferred switch time, not the deadline.
                 * Allow the last FFT to use up to 256 of the 896 guard pairs.
                 * The remaining 640 pairs cover jitter, timer and dispatch. */
                _Static_assert(LINK_THRESHOLD_PAIRS + 256u + 640u <= MAX_BANK_AGE_PAIRS,
                               "not enough bank-switch margin");
                if (dedicated_demod() && filled < LINK_THRESHOLD_PAIRS)
                    lora_demod_frontend_step((LINK_THRESHOLD_PAIRS + 256u - filled) * 15u);
#else
                if (filled < LINK_THRESHOLD_PAIRS - 160u)
                    lora_demod_frontend_step((LINK_THRESHOLD_PAIRS - 160u - filled) * 15u);
#endif
            } else
#endif
            if (lane == 1) {
                pump_demod(b); /* defined only in the LoRa build; nothing to do there otherwise */
            } else {
#ifndef ESPDR_LORA
                stream_pump();
#else
                if (!lora_demod_active())
                    stream_pump();
#endif
            }
#else
            /* The USB drain runs always; the LoRa pump yields while the
             * writer is within PUMP_YIELD_PAIRS of the threshold, so a whole
             * pump call still ends before the switch deadline (threshold at
             * 960 us of bank age, hard limit ~1016 us). */
            if (lane == 0) {
#ifdef ESPDR_LORA
                /* In LoRa mode the USB stream is off; the poll wait is the
                 * demodulator's time slice. Time-based yield: the writer is
                 * a fixed-rate clock, so the threshold crossing lands at
                 * epoch + 960 us. */
                if (lora_demod_active()) {
                    if (PUMP_LIMIT_PAIRS && tick() - ring.epoch[b] < PUMP_LIMIT_PAIRS)
                        lora_demod_pump();
                } else
                    stream_pump();
#else
                stream_pump();
#endif
            }
#endif
#endif
        } while (link_wrap((int)write_index - (int)ring.start[b]) < LINK_THRESHOLD_PAIRS);
        if (ring.stopped)
            break;

        /* 3. Switch the writer. Lane 1 ends the run, so both lanes always
         *    carry the same number of units. */
        uint32_t service_start = cpu_cycles();
        uint32_t switched = tick();
        age = switched - ring.epoch[b];
        bool last = false;
        if (sequence & 1u) {
            elapsed += (uint32_t)(switched - previous_tick);
            previous_tick = switched;
            bool expired = ring.duration_ticks && elapsed >= ring.duration_ticks;
            last = expired || ring.stop_requested;
            if (last && !expired)
                ring.stopped_by_host = 1;
        }
        if (age > ring.max_bank_age) {
            fail(ESP_FAIL_LATE_SWITCH, lane, age);
            break;
        }
        ring.busy[b] = 1;
        if (last) {
            stop_writer();
            ring.t_stop = switched;
            ring.stopped = 1;
        } else {
            REG(DUMP_BANK_SELECT_REG) = (REG(DUMP_BANK_SELECT_REG) & ~15u) | (1u << next);
            memory_barrier();
            ring.epoch[next] = switched;
        }

        /* 4. Locate the unit exactly and publish its end. */
        wait_cycles(ring.switch_settle + (dedicated ? 480u : 0u));
        unsigned end = find_end(b, write_index,
                                sequence ? END_GUARD : LINK_RING_PAIRS - LINK_THRESHOLD_PAIRS);
        if (end == NOT_FOUND) {
            fail(ESP_FAIL_END, lane, write_index);
            break;
        }
        /* The writer starts at ring index 0; bank 0 was filled with sentinels. */
        unsigned probe_at = sequence ? ring.start_probe[b] : 0;
        unsigned skip = find_first_written(b, probe_at);
        unsigned first = link_wrap(probe_at + skip);
#ifdef ESPDR_NARROWBAND
        /*
         * The dump engine sometimes writes the last burst of a bank twice, so a unit can end up to a few pairs
         * longer than the stream it carries and the next bank starts that much earlier (seen with dense SIMD loads on
         * core 1). A pair-exact join matters for the lossless FPGA stream; a few pairs (62.5 ns each) are nothing for
         * the decimated narrowband stream, so accept the slip and count it.
         */
        bool start_ok = skip < START_GUARD && first == ring.start[b];
        if (!start_ok && skip < START_GUARD && link_wrap((int)ring.start[b] - (int)first) <= NB_MAX_SLIP_PAIRS) {
            start_ok = true;
            stream_slips++;
        }
        if (!start_ok) {
            fail(ESP_FAIL_START, lane, first | (ring.start[b] << 16));
            break;
        }
#else
        if (skip >= START_GUARD || first != ring.start[b]) {
            fail(ESP_FAIL_START, lane, first | (ring.start[b] << 16));
            break;
        }
#endif
        unsigned count = link_wrap((int)end - (int)first);
        if (count < LINK_MIN_PAIRS || count > LINK_MAX_PAIRS) {
            fail(ESP_FAIL_LENGTH, lane, count);
            break;
        }
#ifdef ESPDR_NARROWBAND
        uint32_t pair_start = ring.pair_start[b], out_start = ring.out_start[b];
        if (!last) {
            ring.pair_start[next] = dsp_advance(pair_start, count);
            ring.out_start[next] = out_start + dsp_outputs(stream_config(), pair_start, count);
        }
#endif
#ifdef ESPDR_DECIM_CORE0
        if (!dedicated && lane == 1) {
            /* Before valid[next] wakes core 0, so that it finds the unit of this bank when it starts. The bank
             * stays busy until core 0 has decimated it (decimate_handed). */
            ring.hand_first = first;
            ring.hand_count = count;
            ring.hand_pair_start = pair_start;
            ring.hand_out_start = out_start;
            memory_barrier();
            ring.hand_seq = sequence;
        }
#endif
        if (!last) {
            ring.start[next] = end;
            memory_barrier();
            ring.valid[next] = 1;
        }

#ifdef ESPDR_NARROWBAND
#ifndef ESPDR_DECIM_CORE0
        (lane == 0 ? stream_unit : stream_unit_core1)(sequence, bank(b), bank(prior_bank(b)), first, count, pair_start,
                                                      out_start);
#else
#if LORA_RX_SPLIT
        if (dedicated) {
            if (!last && dedicated_demod())
                lora_demod_bank_flip(sequence + 1u, age > LINK_THRESHOLD_PAIRS ? age - LINK_THRESHOLD_PAIRS : 0u);
            stream_unit_rf(sequence, bank(b), bank(prior_bank(b)), first, count, pair_start, out_start);
        }
        else
#endif
        if (lane == 0)
            stream_unit(sequence, bank(b), bank(prior_bank(b)), first, count, pair_start, out_start);
#endif
#else
        prepare_descriptor(lane, b, first, count, sequence);
        transmit(&ring.tx[lane]);
#endif
#ifndef ESPDR_DECIM_CORE0
        ring.busy[b] = 0;
#else
        if (dedicated || lane == 0)
            ring.busy[b] = 0;
#endif
        memory_barrier();

#if LORA_RX_SPLIT
        if (dedicated)
            ring.rf_progress = sequence + 1u;
#endif
        stats->units++;
        stats->pairs += count;
        uint32_t service = cpu_cycles() - service_start + prepare_cycles;
        if (service > stats->service_max)
            stats->service_max = service;
    }
    dedic_gpio_cpu_ll_write_all(0);
}

#ifdef ESPDR_NARROWBAND
#define TRANSMIT_LANE0 0
#define TRANSMIT_LANE1 0
#else
#define TRANSMIT_LANE0 transmit_lane0
#define TRANSMIT_LANE1 transmit_lane1
#endif

static void __attribute__((noinline, aligned(16))) lane_loop_core0(void)
{
    lane_loop(0, TRANSMIT_LANE0, false);
}

static void CORE1_CODE __attribute__((aligned(16))) lane_loop_core1(void)
{
    lane_loop(1, TRANSMIT_LANE1, false);
}

#if LORA_RX_SPLIT
static void pump_application(void)
{
    if (application_poll ? application_poll() :
        (REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_OUT_EP_DATA_AVAIL) != 0)
        ring.stop_requested = 1;
    if (!dedicated_demod())
        stream_pump();
    else if (!lora_demod_pump()) {
#ifdef GLORA_AIR14
        if (air14_idle()) return;
#endif
        wait_cycles(480u);
    }
}
#endif

/* Core 1 idles here, in its own code bank, and joins each run. */
void CORE1_CODE __attribute__((noreturn)) core1_main(void)
{
    dedic_gpio_cpu_ll_write_all(0);
    memory_barrier();
    core1_alive = 1;
    uint32_t seen = core1_request;
    for (;;) {
#ifdef ESPDR_TX_CORE1
        if (radio_tx_core1_pending)
            radio_tx_run_core1();
#endif
        if (core1_request == seen)
            continue;
        seen = core1_request;
        ring.core1_ready = 1;
        memory_barrier();
        while (!ring.started) {
        }
#if LORA_RX_SPLIT
        if (ring.rf_dedicated) {
            lane_loop(1, TRANSMIT_LANE1, true);
            if (dedicated_demod())
                lora_demod_frontend_finish();
        } else
#endif
            lane_loop_core1();
        memory_barrier();
        ring.core1_done = 1;
    }
}

#ifndef ESPDR_RX_THREE_BANKS
/* The ROM's working memory, kept here while a run overwrites it. */
static uint32_t rom_data[ROM_DATA_BYTES / 4];

static void copy_words(volatile uint32_t *to, const volatile uint32_t *from, unsigned words)
{
    while (words--)
        *to++ = *from++;
}
#elif !defined(ESPDR_RX_UNMASK)
/* Cover the bank 3 ROM stacks and working data as described in the SDK audit. */
static uint32_t bank3_checksum(void)
{
    const volatile uint32_t *word = (const volatile uint32_t *)ROM_STACK_BASE;
    const volatile uint32_t *end = (const volatile uint32_t *)(ROM_DATA_BASE + ROM_DATA_BYTES);
    uint32_t hash = 2166136261u;
    while (word != end)
        hash = (hash ^ *word++) * 16777619u;
    return hash;
}
#endif

unsigned capture_run(unsigned seconds)
{
#if LORA_RX_SPLIT
    if (rf_unjoined && !ring.core1_done)
        return ESP_FAIL_RF_STALLED;
    rf_unjoined = false;
#endif
    uint32_t *state = (uint32_t *)(void *)&ring;
    for (unsigned i = 0; i < sizeof(ring) / 4; i++)
        state[i] = 0;
    ring.duration_ticks = (uint64_t)seconds * TICKS_PER_SECOND;
    unsigned pairs_per_tick = radio_pairs_per_tick();
    ring.dump_control = radio_dump_control();
    ring.max_bank_age = MAX_BANK_AGE_PAIRS / pairs_per_tick;
    ring.switch_settle = SWITCH_SETTLE_CYCLES_PER_PAIR_TICK / pairs_per_tick;
#ifdef ESPDR_NARROWBAND
    stream_begin();
#if LORA_RX_SPLIT
#ifdef ESPDR_RX_HEAP
    /* One owner must finish the decimator before handing this bank back.
     * Core 0 also drains USB in raw I/Q mode. */
    ring.rf_dedicated = true;
#else
    ring.rf_dedicated = lora_demod_active();
#endif
#endif
#endif

#ifndef ESPDR_RX_THREE_BANKS
    copy_words(rom_data, (volatile uint32_t *)ROM_DATA_BASE, ROM_DATA_BYTES / 4);
#elif !defined(ESPDR_RX_UNMASK)
    uint32_t bank3_before = bank3_checksum();
#endif

    for (unsigned b = 0; b < RX_BANKS; b++)
        fill_sentinels(b, 0, LINK_RING_PAIRS);
    ring.start[0] = 0;
    ring.end_probe[0] = LINK_THRESHOLD_PAIRS;
    ring.valid[0] = 1;

    core1_request++;
    while (!ring.core1_ready) {
    }
    memory_barrier();

    REG(DUMP_CTRL_REG) = ring.dump_control;
    REG(DUMP_BANK_SELECT_REG) = (REG(DUMP_BANK_SELECT_REG) & ~15u) | 1u;
    memory_barrier();
    uint64_t started = timer_ticks();
    ring.t0 = (uint32_t)started;
    ring.epoch[0] = ring.t0;
    REG(DUMP_CTRL_REG) = ring.dump_control | DUMP_CTRL_RUN;
    memory_barrier();
    ring.started = 1;

#if LORA_RX_SPLIT
    if (ring.rf_dedicated) {
        uint32_t progress = 0;
        uint32_t since = cpu_cycles();
        while (!ring.core1_done) {
            pump_application();
            uint32_t current = ring.rf_progress;
            if (current != progress) {
                progress = current;
                since = cpu_cycles();
            } else if (cpu_cycles() - since > 60000000u) { /* 250 ms */
                fail(ESP_FAIL_RF_STALLED, 1u, progress);
                last_run.status = ESP_FAIL_RF_STALLED;
                last_run.detail = progress;
                last_run.fail_lane = 1u;
                rf_unjoined = true;
                return last_run.status;
            }
        }
    } else
#endif
    {
        lane_loop_core0();
        while (!ring.core1_done) {
        }
    }
    memory_barrier();
#ifdef ESPDR_DECIM_CORE0
    while (ring.hand_seq != ring.hand_done)
        decimate_handed(); /* lane 1 ends the run: its last unit is still waiting */
#endif

    /* Extend the 32-bit stop tick with a fresh 64-bit reading. */
    uint64_t finished = timer_ticks();
    uint64_t stop = finished - (uint32_t)((uint32_t)finished - ring.t_stop);
    stop_writer();
    memory_barrier();
#ifndef ESPDR_RX_THREE_BANKS
    copy_words((volatile uint32_t *)ROM_DATA_BASE, rom_data, ROM_DATA_BYTES / 4);
    memory_barrier();
#elif !defined(ESPDR_RX_UNMASK)
    if (!ring.status && bank3_checksum() != bank3_before)
        ring.status = ESP_FAIL_ROM_DATA;
#endif
#ifdef ESPDR_NARROWBAND
    stream_finish(); /* send what is still queued before the reply */
#endif

    last_run.status = ring.status;
    last_run.detail = ring.fail_detail;
    last_run.fail_lane = ring.fail_lane;
    last_run.stopped_by_host = ring.stopped_by_host;
    last_run.lane[0] = ring.lane[0];
    last_run.lane[1] = ring.lane[1];
    last_run.ticks = stop - started;
    return ring.status;
}

uint32_t capture_stat(unsigned index)
{
    switch (index) {
    case ESP_STAT_STATUS: return last_run.status;
    case ESP_STAT_DETAIL: return last_run.detail;
    case ESP_STAT_FAIL_LANE: return last_run.fail_lane;
    case ESP_STAT_UNITS0: return last_run.lane[0].units;
    case ESP_STAT_UNITS1: return last_run.lane[1].units;
    case ESP_STAT_PAIRS0_LO: return (uint32_t)last_run.lane[0].pairs;
    case ESP_STAT_PAIRS0_HI: return (uint32_t)(last_run.lane[0].pairs >> 32);
    case ESP_STAT_PAIRS1_LO: return (uint32_t)last_run.lane[1].pairs;
    case ESP_STAT_PAIRS1_HI: return (uint32_t)(last_run.lane[1].pairs >> 32);
    case ESP_STAT_TICKS_LO: return (uint32_t)last_run.ticks;
    case ESP_STAT_TICKS_HI: return (uint32_t)(last_run.ticks >> 32);
    case ESP_STAT_SERVICE_MAX0: return last_run.lane[0].service_max;
    case ESP_STAT_SERVICE_MAX1: return last_run.lane[1].service_max;
    case ESP_STAT_STOPPED_BY_HOST: return last_run.stopped_by_host;
    default: return 0;
    }
}
