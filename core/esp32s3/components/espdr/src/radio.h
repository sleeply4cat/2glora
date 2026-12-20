/* Receiver: PHY calibration, LO tuning, the ADC IQ path and its settings. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Settings at boot. */
#define RADIO_LO_HZ 2440000000u /* LO frequency; the stream covers LO +-40 MHz */
#define RADIO_GAIN 24           /* receive gain selector (not dB) */
/* Narrowband builds: the baseband RC filter code at boot, written to both filter registers. The 16 Msps dump
 * keeps one sample in five, so whatever the analog band lets through beyond +-8 MHz folds into the stream. Code 0
 * passes more than +-40 MHz: the stream's floor is then 3 dB worse at gain 60 and frames decode 98 against 119 of
 * 120. Code 48 passes about +-6 MHz and leaves a tone's level unchanged to +5 MHz (2glora,
 * docs/DUMP_ENGINE_2026-12-09.md, sections 5, 6 and 9). ESP_SET_FILTER still overrides it. */
#define RADIO_RC_FILTER 48

/*
 * Calibrates the PHY, tunes the RF PLL and routes baseband IQ to the sample
 * dump engine with the boot settings: 80 Msps, 40 MHz analog width, RC
 * filter code 0 (16 Msps, 20 MHz and RADIO_RC_FILTER in narrowband builds)
 * and both gain stages from the gain selector. Returns one of ESP_RADIO_*
 * from control.h.
 */
unsigned radio_init(void);

/*
 * Changes one setting (op ESP_SET_*, value in its control.h encoding) with
 * the dump engine stopped, and reconfigures the receive path. Returns a
 * CTL_* status; *effective is the value now in effect.
 */
unsigned radio_set(unsigned op, uint32_t value, uint32_t *effective);

/* Settings in effect, indexed by ESP_STAT_LO_HZ..ESP_STAT_SDM_WORD; 0 otherwise. */
uint32_t radio_stat(unsigned index);

#ifdef ESPDR_TX
/*
 * Transmitter (TX-enabled builds, protocol/transmit.h). radio_tx_set() takes the parameter ops, radio_tx_begin() prepares the PLL with
 * the receiver released, radio_tx_run() keys the carrier and plays the stream until it ends and returns the summary for the final
 * response; the receiver is set up again before it returns.
 */
unsigned radio_tx_set(unsigned op, uint32_t arg);
unsigned radio_tx_analog_info(unsigned arg, uint32_t *value);
unsigned radio_tx_begin(uint32_t *word);
uint32_t radio_tx_temp(unsigned range); /* TX_OP_TEMP */
#ifdef ESPDR_RAW_TX
unsigned radio_raw_upload(unsigned count, unsigned once_power, uint32_t *value);
unsigned radio_raw_transmit(unsigned arg, uint32_t *value);
#endif
#if defined(ESPDR_BENCH_TX) || defined(ESPDR_AIRTEST) || defined(GLORA_PACKET_RADIO)
void radio_bench_sleep(void);
void radio_bench_wake(void);
#endif
uint32_t radio_tx_run(unsigned flags);
#if defined(ESPDR_TX_CORE1) || defined(ESPDR_TX_GPTIMER)
unsigned radio_tx_timing(unsigned arg, uint32_t *value);
#endif
#ifdef ESPDR_TX_CORE1
extern volatile bool radio_tx_core1_pending;
void radio_tx_run_core1(void);     /* dispatched from the idle loop on core 1 */
#endif
#endif

/* The dump engine's control word for the selected sample rate (not running),
 * and the pairs it writes per 16 MHz system timer tick. */
uint32_t radio_dump_control(void);
unsigned radio_pairs_per_tick(void);
