/*
 * The gain law of lora_agc.h. It runs in the demodulator's feed, during a capture: on the
 * ESP32 it is in RAM like the demodulator, and it divides only by shifts.
 */
#include "lora_demod.h" /* LORA_RX_PRECISION: the units of the input */
#include "lora_agc.h"

#if LORA_AGC

#define FLOOR (8u * LORA_AGC_FLOOR_LSB * LORA_AGC_INPUT_SCALE) /* a median magnitude, eighths of an input unit */

struct lora_agc lora_agc_state = {
    .threshold = FLOOR,
    .gain = LORA_AGC_GAIN_MAX,
};

/* The platform's registers of its last gain write, where it has any. Every build names its
   platform: the ESP32 port (s3_sdk/components/espdr/port/rfsdk_agc.c), the host tests
   (modem_c/host/host_support.c), and the vendor's RAM image builds with LORA_AGC off. A weak
   default here does not do: the linker took it for the port's (2026-12-12, on the bench). */
__attribute__((weak)) uint32_t lora_agc_debug[4];

static unsigned clipped_blocks(uint32_t bits)
{
    static const uint8_t nibble[16] = { 0, 1, 1, 2, 1, 2, 2, 3, 1, 2, 2, 3, 2, 3, 3, 4 };
    unsigned count = 0;
    for (unsigned i = 0; i < LORA_AGC_CLIP_BLOCKS / 4u; i++) {
        count += nibble[bits & 15u];
        bits >>= 4;
    }
    return count;
}


static void measure_reset(void)
{
    struct lora_agc *a = &lora_agc_state;
    a->over = a->rail = a->measured = 0;
    a->adc_checked = a->adc_rails = 0;
}

/* Below G60 a nearby transmission can cost the next weak packet several
   dB. Reopen the upward path sooner, but only after the clip veto expires.
   Keep the longer hold where extra gain mostly costs headroom. */
static unsigned hang_blocks(unsigned gain)
{
    return gain < 60u ? LORA_AGC_LOW_HANG : LORA_AGC_HANG_BLOCKS;
}

/* The gain stepped: the threshold of the median moves the gain's own way (about 0.85 dB a
   selector step), and no block is known to be quiet until the new gain is measured. */
static void noise_forget(int steps)
{
    struct lora_agc *a = &lora_agc_state;
    for (; steps > 0; steps--)
        a->threshold += a->threshold / 10u + 1u;
    for (; steps < 0; steps++)
        a->threshold -= a->threshold / 10u;
    for (unsigned i = 0; i < LORA_AGC_SUBS; i++)
        a->over_hist[i] = 0xFFu; /* no stretch is known to be quiet */
    a->over_next = 0;
    a->seen_max = 0;
    a->clip_hist = 0;
    measure_reset();
}

/* Takes the gain `g`. While a frame is in the ring only an urgent step is taken: the input
   is clipping, and the DC estimate has to be taken again either way. */
static int step(unsigned g, int busy, int urgent, int defer)
{
    struct lora_agc *a = &lora_agc_state;
    if (a->hold_steps || g == a->gain || (busy && !urgent))
        return 0;
    if (defer) {
        a->planned = g;
        a->planned_urgent = urgent;
        return 0;
    }
    if (lora_agc_apply(g) != 0)
        return 0;
    lora_agc_record_step(g, (unsigned)busy);
    return 1;
}

void lora_agc_record_step(unsigned g, unsigned busy)
{
    struct lora_agc *a = &lora_agc_state;
    if (g > a->gain)
        a->up++;
    else {
        a->down++;
        a->hang = hang_blocks(g);
    }
    a->settling = 1u;
    a->busy_steps += busy;
    noise_forget((int)g - (int)a->gain);
    a->gain = g;
}

static int measure_block(int busy, int defer)
{
    struct lora_agc *a = &lora_agc_state;

    if (a->pending) { /* the bench: at the next block, whatever was asked for */
        a->pending = 0;
        measure_reset();
        return step(a->asked, busy, 1, defer);
    }
    if (!a->enabled && !a->hold_steps) { /* off: nothing is measured */
        measure_reset();
        return 0;
    }

    if (a->hang)
        a->hang--;
    if (a->recovery_window)
        --a->recovery_window;
    if (a->recovery_lock)
        --a->recovery_lock;
    if (a->settling) {
        a->settling--;
        measure_reset();
        return 0;
    }

    /* A clipped ADC can look quiet after decimation. Use raw rail counts
       for fast attack, and require repeated votes for lighter overload. */
    int fast = a->adc_checked && a->adc_rails * 8u >= a->adc_checked;
    unsigned clipped = (a->adc_checked && a->adc_rails * 64u >= a->adc_checked) ||
                       (a->measured && a->rail * 8u >= a->measured);
    a->clipped += clipped;
    a->clip_hist = (a->clip_hist << 1) | clipped;
    int sustained = clipped && clipped_blocks(a->clip_hist) >= LORA_AGC_CLIP_QUORUM;

    /* The quietest recent sub-block estimates the noise floor in the
       gaps between bursts. A missing observation cannot drive gain up. */
    unsigned half = LORA_AGC_SUB / 2u, least = 0xFFu;
    for (unsigned i = 0; i < LORA_AGC_SUBS; i++)
        if (a->over_hist[i] < least)
            least = a->over_hist[i];
    if (a->measured && least != 0xFFu) {
        if (least > half - 6u)
            a->threshold += a->threshold / 8u + 1u;
        else if (least + 14u < half)
            a->threshold -= a->threshold / 8u;
        a->noise = a->threshold;
        if (a->threshold > a->seen_max)
            a->seen_max = a->threshold;
    }
    /* A large attack from a usable high selector can bury the next
       preamble. Allow one bounded return after six quiet blocks. A new
       clip, a frame, or missing samples invalidate the quiet interval. */
    int quiet = !busy && !clipped && a->adc_checked && !a->adc_rails &&
                a->measured && least != 0xFFu && a->threshold < FLOOR;
    measure_reset();

    if (fast && a->gain >= 66u && !a->recovery_lock)
        a->recovery_window = 64u;
    if (!quiet || !a->recovery_window || a->gain < 47u || a->gain >= 60u)
        a->quiet_blocks = 0;
    else if (++a->quiet_blocks >= 6u) {
        a->quiet_blocks = a->recovery_window = 0;
        a->recovery_lock = 64u;
        return step(a->gain < 54u ? a->gain + 12u : 66u, 0, 0, defer);
    }

    if (fast || sustained) {
        a->hang = hang_blocks(a->gain);
        if (a->gain > LORA_AGC_GAIN_MIN) {
            unsigned down = fast ? LORA_AGC_FAST_DOWN : LORA_AGC_STEP_DOWN;
            return step(lora_agc_clamp(a->gain - down), busy, 1, defer);
        }
        return 0;
    }

    if (a->hold) {
        a->hold--;
        return 0;
    }
    uint32_t floor = a->seen_max;
    a->seen_max = 0;
    /* Below 60 the quiet input can take over a second to reach the
       working range. Recheck sooner, still one selector at a time. Even
       one recent overload vote vetoes these more frequent attempts. */
    int low = a->gain < 60u;
    a->hold = low ? 4u : LORA_AGC_RAISE_HOLD;
    if (low && (a->clip_hist & ((1u << LORA_AGC_CLIP_BLOCKS) - 1u)))
        return 0;

    /* The BB 110 range ends at G46. Its floor rises on the approach
       to G47, then drops by about 8 dB at BB 82. A higher limit only
       at G46 can leave the receiver stuck several steps below it.
       Keep the same clip veto, hang and one-step rate throughout. */
    unsigned limit = a->gain <= 46u ? 2u * FLOOR : FLOOR;
    if (!floor || floor >= limit || a->gain >= LORA_AGC_GAIN_MAX || a->hang)
        return 0;
    return step(a->gain + 1u, busy, 0, defer);
}

int lora_agc_block(int busy)
{
    return measure_block(busy, 0);
}

#if LORA_RX_SPLIT
void lora_agc_plan(int busy)
{
    measure_block(busy, 1);
}

#endif

void lora_agc_begin(void)
{
    lora_agc_state.planned = 0;
    noise_forget(0);
    lora_agc_state.peak = 0;
    lora_agc_state.quiet_blocks = 0;
}

void lora_agc_enable(int on)
{
    lora_agc_state.enabled = (on & 1u) != 0u;
    lora_agc_state.hold_steps = (on & 2u) != 0u; /* measure only */
    lora_agc_state.pending = 0;
    lora_agc_state.planned = 0;
}

unsigned lora_agc_enabled(void) { return lora_agc_state.enabled; }

void lora_agc_set_gain(unsigned selector)
{
    struct lora_agc *a = &lora_agc_state;
    a->gain = selector;
    a->quiet_blocks = a->recovery_window = a->recovery_lock = 0;
    a->hang = 0;
    a->hold = 0;
    a->pending = 0;
    a->planned = 0;
    a->settling = 0;
    a->threshold = FLOOR; /* measured from the first block */
    a->noise = 0;         /* and unknown until it is */
    noise_forget(0);
}

void lora_agc_force(unsigned selector)
{
    lora_agc_state.asked = lora_agc_clamp(selector);
    lora_agc_state.pending = 1;
}

uint32_t lora_agc_stat(unsigned index)
{
    const struct lora_agc *a = &lora_agc_state;
    switch (index) {
    case LORA_AGC_STAT_GAIN: return a->gain;
    case LORA_AGC_STAT_LEVEL: return a->threshold;
    case LORA_AGC_STAT_NOISE: return a->noise;
    case LORA_AGC_STAT_PEAK: return (uint32_t)a->peak;
    case LORA_AGC_STAT_CLIPPED: return a->clipped;
    case LORA_AGC_STAT_UP: return a->up;
    case LORA_AGC_STAT_DOWN: return a->down;
    case LORA_AGC_STAT_BUSY_STEPS: return a->busy_steps;
    case 8: return lora_agc_debug[0]; /* the bench: the PBUS registers of the last write */
    case 9: return lora_agc_debug[1];
    case 10: return lora_agc_debug[2];
    case 11: return lora_agc_debug[3];
    default: return 0;
    }
}

#endif /* LORA_AGC */
