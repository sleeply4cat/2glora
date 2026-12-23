#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "radio_profile.h"

#ifdef __cplusplus
extern "C" {
#endif

// Values shared with the SDK control protocol. Other nonzero values are
// backend-specific failures. FAILED means RF transmission was attempted.
enum { GLORA_OK = 0, GLORA_INVALID = 2, GLORA_BUSY = 3, GLORA_FAILED = 6 };

typedef struct {
    uint32_t hz, bandwidth;
    uint8_t sf, cr;
    int8_t power; // Native TX setting (S3 PBUS, C3 nominal level, ESP8266 gain in dB).
} glora_config;

struct glora_signal {
    int32_t cfo_hz;
    int16_t snr_q2;
    uint16_t quality_q4;
    unsigned power, scale, gain;
    int8_t rssi;  // -128 when only raw power is available
};

struct glora_rx_stats {
    unsigned detected, decoded, failed, rejected, gaps, lost, probes, captures;
    uint64_t checked, rails, clipped, overrange;
};

// Single radio per board. Data and metrics are borrowed until the callback
// returns. A null packet reports a CRC error when delivered by the decoder.
typedef void (*glora_receiver)(const uint8_t *, unsigned, const struct glora_signal *);
// The optional application callback returns true to end capture.
void glora_init(glora_receiver receive, bool (*should_stop)(void));
bool glora_configure(const glora_config *config, int32_t rx_offset_hz);
// Synchronous RX and TX. Zero is success. A zero window uses the backend default
// (application stop on S3, 100 ms on C3, at most 6 s on ESP8266). RX offset excludes TX. Clock correction applies to both.
unsigned glora_poll(unsigned window_ms);
unsigned glora_send(const glora_config *config, const uint8_t *data, unsigned length, uint32_t *stats);
bool glora_busy(void);
const struct glora_rx_stats *glora_stats(void);
void glora_reset_stats(void);
// False if the backend has no RF power management.
bool glora_sleep(void);
bool glora_wake(void);

#ifdef __cplusplus
}
#endif
