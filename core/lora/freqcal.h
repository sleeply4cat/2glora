#pragma once
#include "packet_radio.h"
#ifdef __cplusplus
extern "C" {
#endif
#ifdef ESP8266
#define FC_BINS 25
#else
#define FC_BINS 125
#endif
enum { FC_PAIRS = 512000, FC_BYTES = 16 * FC_BINS * 2 * 8, FC_LO = 2670000000u };
struct fc_result {
    int ppb, timing_ppb, quality;
    bool valid;
};
extern volatile bool fc_active;
extern unsigned fc_count;
void fc_command(const glora_config *cfg, bool apply, char *reply);
uint32_t fc_corrected(uint32_t nominal);
void fc_begin(void *buffer);
void fc_feed(const uint32_t *src, unsigned count);
void fc_finish(struct fc_result result[2]);
unsigned glora_freqcal(const glora_config *profile, struct fc_result result[2]);
#ifdef __cplusplus
}
#endif
