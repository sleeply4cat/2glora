#pragma once
#include "packet_radio.h"
#ifdef __cplusplus
extern "C" {
#endif
void c3_irq_begin(bool rx);
void c3_irq_end(void);
unsigned c3_irq_count(bool rx);
unsigned c3_irq_max(void);
int c3_level(bool noise);
unsigned c3_gain(void);
unsigned c3_power_code(int nominal);
unsigned c3_peak_cycles(void);
void c3_timing(char *buf, unsigned n);
void c3_capture_stats(char *buf, unsigned n);
unsigned c3_rx_run(const glora_config *cfg, unsigned ms, glora_receiver receive,
                   bool (*stop)(void), struct glora_rx_stats *stats);
void c3_reset_rx(void);
void c3_set_gain(unsigned gain);
#ifdef __cplusplus
}
#endif
