/*
 * Automatic gain control of the receiver, for the on-chip LoRa demodulator.
 *
 * Track the quiet in-band floor for upward steps. Detect overload at the
 * ADC before decimation, with a level check on the demodulator input as
 * well. Strong overload can reduce gain even while a frame is active.
 * A downward step delays upward steps while allowing further attacks.
 */
#ifndef LORA_AGC_H
#define LORA_AGC_H

#include <stdint.h>

#ifndef LORA_AGC
#define LORA_AGC 1
#endif

/* Below 36 the floor is under 2 LSB whatever the input; 77 puts it at about 10 LSB, and more
   gain only costs headroom. */
#define LORA_AGC_GAIN_START 72u
#define LORA_AGC_GAIN_MIN 36u
#define LORA_AGC_GAIN_MAX 77u

/* Input units per LSB of the stream, as the demodulator's feed holds them after its DC
   removal: the fixed feed works in Q6; the precision build feeds CS16 with three fractional
   bits (measured on the bench on 2026-12-12: the law reads the floor of gain 60 at 1.4 LSB
   where the stream's quiet floor is 2.1). A host test that includes this header alone feeds
   LSB. */
#ifndef LORA_AGC_INPUT_SCALE
#if LORA_RX_PRECISION
#define LORA_AGC_INPUT_SCALE 8u
#elif LORA_FEED_FIXED
#define LORA_AGC_INPUT_SCALE 64u
#else
#define LORA_AGC_INPUT_SCALE 1u
#endif
#endif

/* A block is 1024 normalized samples. At BW125 it spans 4.096 ms. */
#define LORA_AGC_FLOOR_LSB 2
#define LORA_AGC_CLIP_LSB 110
#define LORA_AGC_SUB 64u           /* components measured per sub-block */
#define LORA_AGC_SUBS 32u          /* noise floor history, 64 ms at BW125 */
#define LORA_AGC_CLIP_BLOCKS 16u
#define LORA_AGC_CLIP_QUORUM 4u
#define LORA_AGC_STEP_DOWN 2u
#define LORA_AGC_FAST_DOWN 4u
#define LORA_AGC_RAISE_HOLD 16u
#define LORA_AGC_HANG_BLOCKS 460u  /* upward hold, about 1.9 s at BW125 */
#define LORA_AGC_LOW_HANG 24u      /* 98 ms at BW125 below G60 */

/* S3 dump samples are signed 10-bit fields. On a saturated sine the
 * corrected ADC codes can plateau as early as +498 or -500. Count a
 * pair once when either magnitude reaches 496 (about 0.28 dB margin).
 * In unsigned field order the two ends are adjacent, codes 496..528. */
static inline unsigned lora_agc_adc_near_rail(uint32_t iq)
{
    unsigned i = iq & 1023u, q = (iq >> 10) & 1023u;
    return i - 496u <= 32u || q - 496u <= 32u;
}

struct lora_agc {
    uint32_t threshold;    /* tracks the median magnitude, eighths of an input unit */
    uint16_t over;         /* measured components of the sub-block above the threshold */
    uint16_t rail;         /* measured components of the block at or over the clip level */
    uint16_t measured;     /* measured components of the block */
    uint8_t over_hist[LORA_AGC_SUBS]; /* the over counts of the last sub-blocks */
    uint8_t over_next;     /* the one replaced next */
    uint8_t settling;     /* blocks that may still contain pre-step samples */
    uint32_t noise;        /* the threshold once a block was measured, the same units; 0 before */
    uint32_t adc_checked, adc_rails; /* raw ADC pairs and pairs near either rail */
    uint32_t clip_hist;   /* recent overload votes, one bit per block */
    uint32_t hold;         /* blocks to the next decision about a step up */
    uint32_t seen_max;     /* the largest threshold since that decision */
    uint32_t hang;         /* blocks to wait before raising again */
    uint8_t recovery_window, quiet_blocks, recovery_lock;
    uint32_t clipped, up, down, busy_steps;
    int32_t peak;          /* largest magnitude since the run began, input units */
    unsigned gain;         /* in effect */
    unsigned asked;        /* what lora_agc_force() asked for */
    unsigned planned, planned_urgent; /* RF-core decision waiting for the next bank */
    unsigned enabled: 1, pending: 1, hold_steps: 1; /* hold: the law measures and never steps */
};

extern struct lora_agc lora_agc_state;

#if LORA_AGC

/* What the platform does with a selector while a capture runs. 0: done. The ESP32 port
   writes the two gain stages the selector stands for over the PBUS. */
int lora_agc_apply(unsigned selector);

void lora_agc_enable(int on); /* bit 0: the law runs; bit 1: it measures and never steps */
unsigned lora_agc_enabled(void);

static inline unsigned lora_agc_clamp(unsigned g)
{
    return g < LORA_AGC_GAIN_MIN ? LORA_AGC_GAIN_MIN : g > LORA_AGC_GAIN_MAX ? LORA_AGC_GAIN_MAX : g;
}

/* Record the selector already applied by the receiver. */
void lora_agc_set_gain(unsigned selector);

#define CLIP (LORA_AGC_CLIP_LSB * LORA_AGC_INPUT_SCALE) /* a magnitude, input units */

/* One measured sample of the demodulator's input, its DC removed: input units. The demodulator
   takes one in eight, when its DC estimate stands. */
static inline void lora_agc_sample(int re, int im)
{
    struct lora_agc *a = &lora_agc_state;
    int32_t p = (int32_t)(re < 0 ? -re : re), q = (int32_t)(im < 0 ? -im : im);
    int32_t pe = p << 3, qe = q << 3; /* eighths: the step of the threshold stays fine at low floors */
    a->over += (unsigned)(pe > (int32_t)a->threshold) + (unsigned)(qe > (int32_t)a->threshold);
    a->rail += (unsigned)(p > (int32_t)CLIP) + (unsigned)(q > (int32_t)CLIP);
    a->measured += 2u;
    if ((a->measured & (LORA_AGC_SUB - 1u)) == 0u) { /* the sub-block is complete */
        a->over_hist[a->over_next] = (uint8_t)a->over;
        a->over_next = (a->over_next + 1u) % LORA_AGC_SUBS;
        a->over = 0;
    }
    if (p > a->peak)
        a->peak = p;
    if (q > a->peak)
        a->peak = q;
}

static inline void lora_agc_adc(unsigned checked, unsigned rails)
{
    lora_agc_state.adc_checked += checked;
    lora_agc_state.adc_rails += rails;
}

/* The demodulator has taken 1024 samples. `busy`: a frame is in the ring or being decoded.
   Returns 1 when the gain was stepped and the demodulator has to take its DC estimate again. */
int lora_agc_block(int busy);
void lora_agc_record_step(unsigned gain, unsigned busy);
#if LORA_RX_SPLIT
void lora_agc_plan(int busy);
#endif

/* The start of a run: the measurement, not the gain. */
void lora_agc_begin(void);

enum {
    LORA_AGC_STAT_GAIN = 0,   /* selector in effect */
    LORA_AGC_STAT_LEVEL,      /* the threshold: the median magnitude, eighths of an input unit */
    LORA_AGC_STAT_NOISE,      /* the floor: the threshold once a block was measured, the same units */
    LORA_AGC_STAT_PEAK,       /* largest magnitude since the boot, input units */
    LORA_AGC_STAT_CLIPPED,    /* clipped blocks since the run began */
    LORA_AGC_STAT_UP,         /* steps up since the boot */
    LORA_AGC_STAT_DOWN,       /* steps down since the boot */
    LORA_AGC_STAT_BUSY_STEPS, /* of them taken while a frame was in the ring */
    LORA_AGC_STAT_COUNT
};
uint32_t lora_agc_stat(unsigned index);

/* For the bench: step to this selector at the next block, whatever the law says. */
void lora_agc_force(unsigned selector);

#else /* LORA_AGC off */

#define lora_agc_enable(on) ((void)0)
#define lora_agc_enabled() 0u
#define lora_agc_set_gain(g) ((void)(g))
#define lora_agc_sample(re, im) ((void)0)
#define lora_agc_block(busy) 0
#define lora_agc_begin() ((void)0)
#define lora_agc_stat(i) 0u
#define lora_agc_force(g) ((void)(g))

#endif /* LORA_AGC */

#endif /* LORA_AGC_H */
