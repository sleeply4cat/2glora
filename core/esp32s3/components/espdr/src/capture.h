/* Continuous two-core acquisition and link transmission. */
#pragma once

#include <stdint.h>
#include <stdbool.h>

/*
 * Streams IQ over both link lanes until `seconds` have elapsed (0: until the
 * host sends a byte). Blocks on core 0 and returns 0 or an ESP_FAIL_* code.
 * The link outputs must already be enabled.
 */
unsigned capture_run(unsigned seconds);

#if defined(LORA_RX_SPLIT) && LORA_RX_SPLIT
/* Called on the application core. The hook owns USB input and returns true to stop. */
void capture_set_application_poll(bool (*poll)(void));
#endif
#if defined(LORA_RUNTIME_SF) && LORA_RUNTIME_SF
bool control_bench_poll_profile(void);
bool control_bench_apply_profile(bool capture_ok);
#endif

/* Statistics of the last run, indexed by ESP_STAT_*. */
uint32_t capture_stat(unsigned index);
