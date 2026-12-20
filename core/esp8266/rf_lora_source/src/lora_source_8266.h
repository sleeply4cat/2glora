/*
 * ESP8266 LoRa source: the frame schedule and the tone-code dither loop.
 *
 * The Wi-Fi PHY's test-tone slot (0x600005B8) carries a 10-bit signed tone
 * code: 78.125 kHz per code from the Wi-Fi channel centre, writable while the
 * transmitter stays on. One code is far coarser than one LoRa chip step
 * (976.6 Hz at SF7 / 125 kHz), so every chip keeps the nearest code in the
 * slot and a phase-error integrator pulses the adjacent code for exactly as
 * long as it takes to hold the phase on the chip's mean frequency - the
 * dither of the SP8ESA/ESP8266_2.4GHz_SSB_TRX firmware (after kaboom748/
 * esp8266_WLAN_PHY).
 *
 * The rest of the slot word is the PHY's: the digital scale in bits 17:10, the
 * mode in bits 27:18 and four more bits on top. The mode has to be exactly 1
 * - the normal tone, bit 18 being its gate: any other bit there is a test
 * flag of the PHY's calibrations, and with one set the generator stays silent
 * and only the carrier leakage goes out (seen on the air with 0x1FF, which a
 * scale field without its 8-bit mask produced; tools/airtest_slot.py).
 *
 * The firmware (esp8266_rf_lora_source.ino) and the host regression
 * (modem_c/host/test_src8266.c) compile this one file. The hardware-facing
 * operations are macros the includer defines beforehand:
 *   uint32_t LRSRC_NOW()          CPU cycle counter
 *   uint32_t LRSRC_TONE_BASE()    the tone slot as it reads (its bits 31:28 are kept)
 *   void LRSRC_TONE_WRITE(word)   store a whole tone-slot word
 * and, optional, LRSRC_TICK() - called once between two frame symbols (the
 * firmware feeds the watchdog there; the host model charges time for it).
 * LRSRC_ATTR decorates the two functions (IRAM_ATTR on the chip).
 */
#ifndef LORA_SOURCE_8266_H
#define LORA_SOURCE_8266_H

#include <stdint.h>

#define LRSRC_N 128          /* chips per SF7 symbol */
#define LRSRC_BW_HZ 125000   /* the chirp bandwidth: also the chip rate */
#define LRSRC_K_STEP_HZ 78125 /* Hz per tone code */
#define LRSRC_TOKENS_MAX (13 + 8 + 8 * ((2 * 255 + 10) / 7)) /* SF7 CR4/8, explicit header + CRC */

/* Frame tokens. 0x00..0x7F: one up-chirp carrying that symbol. */
#define LRSRC_DOWN 0x80u     /* one down-chirp */
#define LRSRC_QDOWN 0x81u    /* the SFD's quarter down-chirp */

#define LRSRC_K_MASK 0x000003FFu
#define LRSRC_SCALE_MASK 0x0003FC00u
#define LRSRC_GATE_MASK 0x00040000u
#define LRSRC_SCALE_SHIFT 10
#define LRSRC_MODE_SHIFT 18
#define LRSRC_SLOT_MODE_NORMAL 1u   /* bits 27:18 of a tone that sounds */
#define LRSRC_SLOT_KEPT 0xF0000000u /* what the PHY keeps when it rebuilds the slot */

#define LRSRC_THRESHOLD (20 << 16) /* Q16 code x cycles: a pulse once the phase is 3.5 deg off */
#define LRSRC_MAX_PULSE 4000       /* cycles */
#define LRSRC_MAX_GAP 8192         /* cycles of stale code the integrator still makes up for */
#define LRSRC_LEAD_CYCLES 256      /* from the call to the first chip: time to get ready */

#ifndef LRSRC_ATTR
#define LRSRC_ATTR
#endif
#ifndef LRSRC_TICK
#define LRSRC_TICK() \
    do {             \
    } while (0)
#endif

typedef struct {
    int32_t sweep_q16[256]; /* chip position p: Q16 codes above the centre */
    uint32_t cycles_per_chip, fractional_cycles; /* Q16 fractional part */
    unsigned chips_per_symbol;
    unsigned refresh_slot;
    uint32_t level_bits;  /* gate and digital scale: the slot bits every write keeps */
    int32_t centre_q16;   /* optional offset from the RF LO */
    int32_t ramp_q32;     /* tone-code increment per complete symbol */
    int32_t err;          /* phase error, Q16 codes x cycles */
    int32_t code;         /* the code in the slot */
    uint32_t last;        /* cycle count of the last slot write */
    uint32_t writes;      /* slot writes of the last frame (diagnostics) */
    uint32_t cycles;      /* CPU cycles of the last frame (diagnostics) */
    uint32_t deadline_cycles, max_late_cycles;
    unsigned skipped_chips;
} lrsrc_state;

/* The signed tone code of a tone-slot word: 10 bits in two's complement. */
static inline int32_t lrsrc_code_of(uint32_t slot)
{
    const int32_t code = (int32_t)(slot & LRSRC_K_MASK);
    return code >= (1 << 9) ? code - (1 << 10) : code;
}

/* Initialize the chirp and the fractional chip period. `ask` is the
 * digital attenuator of the slot, 0 (full scale) .. 127 (about 31 dB down). */
static inline void lrsrc_init_profile(lrsrc_state *s, uint32_t cpu_hz, uint8_t ask,
                                      unsigned sf, unsigned bw)
{
    const int chips = 1 << sf;
    for (int p = 0; p < chips; p++)
        s->sweep_q16[p] = (int32_t)((int64_t)(2*p + 1 - chips) * bw * 32768 /
                                    ((int64_t)chips * LRSRC_K_STEP_HZ));
    uint64_t period = ((uint64_t)cpu_hz << 16) / bw;
    s->cycles_per_chip = (uint32_t)(period >> 16);
    s->fractional_cycles = (uint32_t)period & 0xffffu;
    s->chips_per_symbol = (unsigned)chips;
    /* Reuse the proven 125 kHz writer. At 62.5 kHz most chips need a
     * fractional tone throughout, so avoid flooding the peripheral with
     * writes of an unchanged code between the dither pulses. */
    s->refresh_slot = bw != 62500u;
    /* the digital scale counts down from 256: full scale is 0, so `ask` steps
     * are -ask in the 8-bit field */
    s->level_bits = LRSRC_SLOT_MODE_NORMAL << LRSRC_MODE_SHIFT |
                    (((0u - ask) & 0xFFu) << LRSRC_SCALE_SHIFT);
    s->centre_q16 = 0;
    s->ramp_q32 = 0;
    s->err = 0;
    s->code = 0;
    s->last = 0;
    s->writes = 0;
    s->cycles = 0;
}

static inline void lrsrc_init(lrsrc_state *s, uint32_t cpu_hz, uint8_t ask)
{
    lrsrc_init_profile(s, cpu_hz, ask, 7, LRSRC_BW_HZ);
}

/* A whole tone-slot word: `base` as the slot reads (its top nibble survives),
 * the normal tone, the scale and the code. The firmware's start and the dither
 * loop write the slot only through here. */
static inline uint32_t lrsrc_slot(uint32_t base, int32_t code, uint32_t level_bits)
{
    return (base & LRSRC_SLOT_KEPT) | ((uint32_t)code & LRSRC_K_MASK) | level_bits;
}

/* The code to hold while the transmitter waits for a frame: the first chip's,
 * so that the frame starts without a frequency step. */
static inline uint32_t lrsrc_idle_code(const lrsrc_state *s)
{
    return (uint32_t)((s->centre_q16 + s->sweep_q16[0] + 0x8000) >> 16) & LRSRC_K_MASK;
}

/* Holds the mean tone `target_q16` (Q16 codes) until `end_cycle`. The loop
 * integrates the phase the target gained over the code in the slot; past the
 * threshold it writes the adjacent code for the number of cycles that cancels
 * the error, then the nearest code again. Times are read after each write, so
 * a stall is charged to the code that was actually on. */
static LRSRC_ATTR __attribute__((noinline)) void lrsrc_hold(lrsrc_state *s, int32_t target_q16,
                                                                   uint32_t end_cycle)
{
    const int32_t nearest = (target_q16 + 0x8000) >> 16;
    const int32_t residual = target_q16 - (nearest * 65536);
    const uint32_t base = LRSRC_TONE_BASE(), level = s->level_bits;
    const uint32_t code_down = lrsrc_slot(base, nearest - 1, level);
    const uint32_t code_nearest = lrsrc_slot(base, nearest, level);
    const uint32_t code_up = lrsrc_slot(base, nearest + 1, level);
    int32_t err = s->err;
    int32_t code = s->code;
    uint32_t last = s->last;
    uint32_t writes = 0;

    while ((int32_t)(last - end_cycle) < 0) {
        uint32_t elapsed = LRSRC_NOW() - last;
        if (elapsed > LRSRC_MAX_GAP)
            elapsed = LRSRC_MAX_GAP;
        const int32_t now = err + (target_q16 - (code * 65536)) * (int32_t)elapsed;
        if (now > LRSRC_THRESHOLD || now < -LRSRC_THRESHOLD) {
            /* a pulse of the adjacent code, exactly as long as it takes to cancel the error */
            const int up = now > 0;
            const int32_t rate = up ? 65536 - residual : 65536 + residual;
            int32_t hold = (up ? now : -now) / rate;
            if (hold > LRSRC_MAX_PULSE)
                hold = LRSRC_MAX_PULSE;
            LRSRC_TONE_WRITE(up ? code_up : code_down);
            writes++;
            const uint32_t pulse_start = LRSRC_NOW();
            uint32_t d = pulse_start - last;
            if (d > LRSRC_MAX_GAP)
                d = LRSRC_MAX_GAP;
            err += (target_q16 - (code * 65536)) * (int32_t)d;
            code = up ? nearest + 1 : nearest - 1;
            while ((int32_t)(LRSRC_NOW() - pulse_start) < hold) {
            }
            last = pulse_start;
        }

        if (code != nearest || s->refresh_slot) {
            LRSRC_TONE_WRITE(code_nearest);
            writes++;
        }
        const uint32_t write_time = LRSRC_NOW();
        uint32_t d = write_time - last;
        if (d > LRSRC_MAX_GAP)
            d = LRSRC_MAX_GAP;
        err += (target_q16 - (code * 65536)) * (int32_t)d;
        if (err > (1 << 29))
            err = 1 << 29;
        else if (err < -(1 << 29))
            err = -(1 << 29);
        code = nearest;
        last = write_time;
    }

    s->err = err;
    s->code = code;
    s->last = last;
    s->writes += writes;
}

/* Runs one frame: preamble, sync, SFD and data symbols as tokens, every chip
 * scheduled on one fractional grid from the frame's first chip. Work
 * between two chips (or at a symbol boundary) only shortens the next chip -
 * the grid does not stretch, so the receiver's symbol raster stays aligned
 * to the end of the frame. The state's `code` is the code in the slot when
 * the frame starts; the slot must hold lrsrc_idle_code() (the first chip's). */
static LRSRC_ATTR __attribute__((noinline)) void lrsrc_frame_words(lrsrc_state *s,
                                                                        const uint16_t *tokens,
                                                                        unsigned count)
{
    const int32_t *sweep = s->sweep_q16;
    const uint32_t per_chip = s->cycles_per_chip;
    int32_t ramp = 0;
    /* The frame starts a moment after "now"; until then the slot holds the
     * idle code, which is the first chip's. Every chip of the frame is then
     * scheduled from this one start. */
    const uint32_t start = LRSRC_NOW() + LRSRC_LEAD_CYCLES;
    while ((int32_t)(LRSRC_NOW() - start) < 0) {
    }
    s->err = 0;
    s->last = start;
    s->writes = 0;
    s->cycles = start;
    s->max_late_cycles = 0;
    s->skipped_chips = 0;
    uint32_t end = start, fraction = 0;
    const int n = (int)s->chips_per_symbol;

    for (unsigned i = 0; i < count; i++) {
        const uint16_t token = tokens[i];
        int32_t offset = s->centre_q16 + (ramp >> 16);
        int down = token >= 0x100u;
        int chips = token == 0x101u ? n / 4 : n;
        for (int c = 0; c < chips; c++) {
            fraction += s->fractional_cycles;
            end += per_chip + (fraction >> 16);
            fraction &= 0xffffu;
            /* up: position (c + symbol) mod N; down: the same sweep run backwards */
            const int p = down ? n - 1 - c : (c + token) & (n - 1);
            if ((int32_t)(s->last - end) >= 0)
                s->skipped_chips++;
            lrsrc_hold(s, offset + sweep[p], end);
            uint32_t late = s->last - end;
            if (late > s->max_late_cycles)
                s->max_late_cycles = late;
        }
        ramp += token == 0x101u ? s->ramp_q32 / 4 : s->ramp_q32;
        LRSRC_TICK();
    }
    s->cycles = LRSRC_NOW() - start;
    s->deadline_cycles = end - start;
}

#ifdef LRSRC_ENABLE_PWM
/* Candidate waveform with absolute, centre-aligned pulses of the upper
 * tone code. Residual pulse area carries into the next subperiod. */
static LRSRC_ATTR __attribute__((noinline)) void lrsrc_edge(lrsrc_state *s, uint32_t base,
                                                            uint32_t deadline, int32_t code)
{
    if (s->code == code)
        return;
    uint32_t now;
    do {
        now = LRSRC_NOW();
    } while ((int32_t)(now - deadline) < 0);
    LRSRC_TONE_WRITE(lrsrc_slot(base, code, s->level_bits));
    s->code = code;
    s->writes++;
    uint32_t late = LRSRC_NOW() - deadline;
    if (late > s->max_late_cycles)
        s->max_late_cycles = late;
}

static LRSRC_ATTR __attribute__((noinline)) void lrsrc_frame_pwm(lrsrc_state *s,
                                                                 const uint16_t *tokens, unsigned count, unsigned subdivision)
{
    const uint32_t base = LRSRC_TONE_BASE();
    const uint32_t start = LRSRC_NOW() + LRSRC_LEAD_CYCLES;
    const unsigned n = s->chips_per_symbol;
    uint32_t at = start, frac = 0;
    int32_t area = 0, ramp = 0;
    s->writes = s->max_late_cycles = s->skipped_chips = 0;
    for (unsigned i = 0; i < count; i++) {
        unsigned token = tokens[i];
        unsigned chips = token == 0x101u ? n / 4u : n;
        int32_t offset = s->centre_q16 + (ramp >> 16);
        for (unsigned c = 0; c < chips; c++) {
            unsigned p = token >= 0x100u ? n - 1u - c : (c + token) & (n - 1u);
            int32_t tone = offset + s->sweep_q16[p];
            int32_t low = tone >> 16;
            int32_t duty = tone - low * 65536;
            frac += s->fractional_cycles;
            unsigned length = s->cycles_per_chip + (frac >> 16);
            frac &= 0xffffu;
            if ((int32_t)(LRSRC_NOW() - (at + length)) >= 0)
                s->skipped_chips++;
            unsigned remaining = length;
            unsigned periods = 1u << subdivision;
            for (unsigned pulse = 0; pulse < periods; pulse++) {
                unsigned period = pulse + 1u == periods ? remaining : length >> subdivision;
                int32_t desired = duty * (int32_t)period + area;
                int32_t high = (desired + 32768) >> 16;
                if (high < 72)
                    high = 0;
                else if (high > (int32_t)period - 144)
                    high = (int32_t)period;
                area = desired - high * 65536;
                if ((unsigned)high == period) {
                    lrsrc_edge(s, base, at, low + 1);
                } else {
                    lrsrc_edge(s, base, at, low);
                    if (high) {
                        uint32_t rise = at + (period - (unsigned)high) / 2u;
                        lrsrc_edge(s, base, rise, low + 1);
                        lrsrc_edge(s, base, rise + high, low);
                    }
                }
                at += period;
                remaining -= period;
            }
        }
        ramp += token == 0x101u ? s->ramp_q32 / 4 : s->ramp_q32;
        LRSRC_TICK();
    }
    while ((int32_t)(LRSRC_NOW() - at) < 0) {}
    s->cycles = LRSRC_NOW() - start;
    s->deadline_cycles = at - start;
}

#endif

static inline void lrsrc_frame(lrsrc_state *s, const uint8_t *tokens, unsigned count)
{
    uint16_t words[LRSRC_TOKENS_MAX];
    if (count > LRSRC_TOKENS_MAX)
        return;
    for (unsigned i = 0; i < count; i++)
        words[i] = tokens[i] >= LRSRC_DOWN ? tokens[i] + 0x80u : tokens[i];
    lrsrc_frame_words(s, words, count);
}

#endif /* LORA_SOURCE_8266_H */
