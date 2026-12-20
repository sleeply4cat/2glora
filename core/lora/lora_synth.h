/*
 * Test-frame synthesizer: a LoRa frame as the receiver's 250 ksps cs8 stream
 * sees it - leading silence, carrier offset, AWGN, DC offset. The on-chip
 * self test and the host tests both take their frames from here.
 */
#ifndef LORA_SYNTH_H
#define LORA_SYNTH_H

#include <stdint.h>

#include "lora_phy.h"

#define LORA_SYNTH_FS 250000.0f /* sample rate of the synthesized stream */
/* Samples per capture unit at 250 ksps: 15360 pairs at 16 Msps through /16 and /4. */
#define LORA_SYNTH_UNIT 240u

typedef struct {
    unsigned preamble; /* preamble symbols */
    uint8_t sync_word;
    int cr;  /* coding rate 1..4 (4/5..4/8) */
    int has_crc;
    unsigned pad;     /* silent samples before the frame */
    float frac;       /* 0..1 sample phase advance; the fractional offset is
                       * applied to the chirp sampled at each stream instant */
    float drift;      /* transmitter samples per input sample minus one;
                       * +50e-6 gives a frame that is 50 ppm shorter */
    float cfo_hz;     /* carrier frequency offset */
    float snr_db;     /* SNR over the symbol bandwidth; -120 or less: no noise */
    float noise_rms;  /* noise per I and Q, in LSB */
    /* Receiver DC offset in LSB, on the silence and the frame alike. Give it
     * whole LSB: the silence carries its rounded value, the frame the exact one. */
    float dc_i, dc_q;
} lora_synth_cfg;

/* Signal amplitude and noise the frame is drawn with for cfg: SNR as asked,
 * the pair scaled down together where the signal would not fit a byte. */
void lora_synth_levels(const lora_synth_cfg *cfg, float *amplitude, float *noise_rms);

/* Writes the frame that carries `payload` as cs8 (I,Q interleaved) to buf
 * (room for max_samples samples), noise from `seed`. Returns the number of
 * samples - a symbol of silence included - or 0 if it does not fit. */
unsigned lora_synth_frame(const uint8_t *payload, unsigned len, const lora_synth_cfg *cfg,
                          uint64_t seed, uint8_t *buf, unsigned max_samples);

typedef void (*lora_synth_consumer)(const uint8_t *buf, unsigned samples, void *context);

/* Generates the same frame in units of LORA_SYNTH_UNIT samples, with the
 * final unit possibly shorter. The consumer processes each unit in place. */
unsigned lora_synth_stream(const uint8_t *payload, unsigned len, const lora_synth_cfg *cfg,
                           uint64_t seed, lora_synth_consumer consume, void *context);
unsigned lora_synth_stream_sf(const uint8_t *payload, unsigned len, const lora_synth_cfg *cfg,
                              unsigned sf, uint64_t seed, lora_synth_consumer consume, void *context);

#endif /* LORA_SYNTH_H */
