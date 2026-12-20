/*
 * One update of the polar transmit engine: a quantised frequency record ->
 * the RF PLL's sigma-delta word and the word bytes to write. The firmware's
 * radio_tx_run() (core/esp32s3/components/espdr/src/radio.c) and the host
 * regression test (host/test_tx.c) both call these functions, so the host
 * replay is the exact arithmetic the chip performs.
 *
 * Units: one record counts 1/16 of a PLL step (457.76 Hz / 16 = 28.61 Hz at
 * the 30 MHz reference; docs/transmitter.md "the records count in steps of
 * 28.6 Hz"). The error feedback quantises to whole PLL steps - one LSB of the
 * 24-bit word - and pushes the quantisation noise out of the signal band.
 * The whole word is tracked, so records may cross a byte boundary freely:
 * only the bytes that changed are written (the byte-1/2 write happens once
 * per chirp symbol wrap at BW 125 kHz, where the record moves 274 steps).
 */
#ifndef LORA_TXSTEP_H
#define LORA_TXSTEP_H

#include <stdint.h>

/* Per-update state, kept between calls. */
typedef struct {
    uint32_t base;      /* the tuned word (TX_OP_BEGIN's tx.word), 1 LSB = ref/65536 */
    uint32_t word;      /* the word now programmed: base + dw */
    int32_t e1, e2;     /* quantisation errors of the last two updates, Q16 */
    int64_t c;          /* drift correction in Q24 PLL steps */
    int32_t cacc;       /* residual after rounding, within half a PLL step in Q24 */
    int32_t dw;         /* offset the last update applied (whole PLL steps) */
    uint8_t wr;         /* registers to write: bit 0 = 5, bit 1 = 4, bit 2 = 3 */
    uint8_t b5, b4, b3; /* the bytes for those registers */
} lora_tx_upd;

/* Starts from the tuned word (TX_OP_BEGIN's tx.word). The drift coefficient
 * needs more than 32 signed bits across the protocol's +/-2000 Hz range. */
static inline void lora_tx_upd_init(lora_tx_upd *t, uint32_t word, int32_t drift_hz,
                                    uint32_t rate_hz)
{
    t->base = word;
    t->word = word;
    t->e1 = 0;
    t->e2 = 0;
    t->cacc = 0;
    t->dw = 0;
    t->wr = 0;
    t->c = -(int64_t)drift_hz * (1LL << 40) / 30000000;
    for (uint32_t i = 0; i < rate_hz / 50u; i++)
        t->c -= t->c >> 15;
}

/* Applies one record (the signed 16-bit frequency field, 1/16 PLL steps).
 * The record is the ABSOLUTE offset from the tuned word, as the vendor's
 * low-byte write (base + dw) always was: the word is recomputed from the
 * base every update, and a wrap of the chirp (a record 274 steps below the
 * previous one) moves the word straight across its byte boundary.
 * max_steps clamps the offset in whole steps; on the chip it is tx.max_steps
 * from TX_OP_RANGE (44..137). */
static inline void lora_tx_upd_step(lora_tx_upd *t, int32_t record, int32_t max_steps)
{
    int32_t v = record * 4096; /* 1/16 step in Q16 */
    int64_t acc = t->cacc + t->c;
    int32_t wc = (int32_t)((acc + (1 << 23)) >> 24);
    t->cacc = (int32_t)(acc - wc * (1 << 24));
    t->c -= t->c >> 15;
    int32_t u = v - 2 * t->e1 + t->e2; /* error feedback: noise shape (1 - z^-1)^2 */
    int32_t w = (u + 0x8000) >> 16;
    t->e2 = t->e1;
    t->e1 = w * 65536 - u;
    int32_t dw = w + wc;
    dw = dw > max_steps ? max_steps : dw < -max_steps ? -max_steps : dw;
    t->dw = dw;
    uint32_t nw = t->base + (uint32_t)dw; /* the carry into byte 1/2 is the point */
    uint32_t ch = nw ^ t->word;
    t->wr = (ch & 0xFFu ? 1u : 0u) | (ch & 0xFF00u ? 2u : 0u) | (ch & 0xFF0000u ? 4u : 0u);
    if (t->wr & 4u)
        t->b3 = (uint8_t)(nw >> 16);
    if (t->wr & 2u)
        t->b4 = (uint8_t)(nw >> 8);
    if (t->wr & 1u)
        t->b5 = (uint8_t)nw;
    t->word = nw;
}

#endif /* LORA_TXSTEP_H */
