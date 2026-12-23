#pragma once
#include "lora_demod.h"

/* Owned by the S3 application core. Allocation is confined to init.
 * Reset discards every in-flight estimate before a new capture/profile. */
void air14_init(void);
void air14_reset(unsigned bits, unsigned hz);
int air14_ready(void);
int air14_busy(void);
/* Called only from the synchronous packet callback. */
unsigned air14_packet_power(void);
unsigned air14_coherent_detections(void);
int air14_stat(unsigned index, uint32_t *value);

/* The producer appends 64 chips at a time, in two adjacent CS8 phases.
 * Positions are absolute chip counts modulo 2^32. */
unsigned air14_cursor(void);
void air14_append(const uint8_t *x, const uint8_t *y);
void air14_read_phase(unsigned at, unsigned phase, unsigned count, int8_t *dst);
void air14_overrun(void);
void air14_gap(void);

/* Offer a synchronized header. freq is in bins and frac in half chips.
 * Each idle call does at most one scheduled step before yielding to RX. */
void air14_offer(unsigned at, float freq, float frac, float quality, unsigned start, unsigned phase,
                 float snr);
int air14_idle(void);
void air14_finish(void);

/* SDK result store and synchronous delivery to the packet API. */
void air14_clear(void);
unsigned air14_count(void);
const lora_result *air14_result(unsigned index);
lora_result *air14_push(void);
void air14_publish(const uint8_t *data, unsigned n, unsigned start, unsigned phase, float snr, float bins,
                   float quality);
/* SF7 PRE32, explicit sync 0x34. Call after reset, before the first chip. */
void air14_start_coherent(void);
void air14_bins(unsigned start, const int16_t *bins);
void air14_residual_fft(const unsigned *src, int8_t *sample, int16_t *fft, int16_t *bins);
