/*
 * What the portable LoRa code needs from the platform it runs on.
 *
 * The firmware build defines LORA_ESP32 and gets real cycle counting from
 * the esp32-sdr-trx runtime. Anything else is a host build: the cycle
 * counter is emulated and advances only where the code reports a cost
 * (LORA_COST_WINDOW / LORA_COST_SAMPLE), so tests can replay any cost model.
 */
#ifndef LORA_PLATFORM_H
#define LORA_PLATFORM_H

#include <stdint.h>

/* Which side of the LO the stream puts a tone that is above it. 0: RF - LO,
 * the convention of the reference decoder - the stream of the test tools. 1:
 * LO - RF, the esp32-sdr-trx receiver (its spectrum is mirrored: an RF
 * up-chirp arrives as a down-chirp), so the firmware build gets 1. The
 * demodulator conjugates such a stream where it enters, in feed(), and the
 * synthesizer draws its frames the way that stream would carry them, so
 * every test runs through the same feed the firmware does. */
#ifndef LORA_STREAM_CONJ
#ifdef LORA_ESP32
#define LORA_STREAM_CONJ 1
#else
#define LORA_STREAM_CONJ 0
#endif
#endif

#ifdef LORA_ESP32

#include "platform.h" /* esp32-sdr-trx: cpu_cycles(), memory_barrier() */

#define LORA_CPU_CYCLES() cpu_cycles()
#define LORA_BARRIER() memory_barrier()
#define LORA_COST_WINDOW() ((void)0)
#define LORA_COST_SAMPLE() ((void)0)
/* Code that runs only between captures; the firmware keeps it in core 1's
 * instruction bank to leave room in core 0's. */
#define LORA_IDLE_CODE __attribute__((section(".core1_text"), noinline))
/* Scratch for what runs between captures and needs more than the work RAM
 * has spare: capture bank 2, which no lane holds then (as stream_dsp_bench
 * assumes too). 8 KiB. */
#ifdef ESPDR_RX_HEAP
/* Self-test uses at most 480 bytes. The RF staging buffer is idle. */
extern uint8_t *lora_test_scratch;
#define LORA_SCRATCH_BUFFER lora_test_scratch
#else
#define LORA_SCRATCH_BUFFER ((uint8_t *)(CAPTURE_BANK_BASE + 2u * CAPTURE_BANK_BYTES))
#endif

#else /* host */

extern uint32_t lora_host_cycles;
extern uint32_t lora_host_cost_window, lora_host_cost_sample;

#define LORA_CPU_CYCLES() (lora_host_cycles)
#define LORA_BARRIER() __asm__ volatile("" ::: "memory")
#define LORA_COST_WINDOW() (lora_host_cycles += lora_host_cost_window)
#define LORA_COST_SAMPLE() (lora_host_cycles += lora_host_cost_sample)
#define LORA_IDLE_CODE
extern uint8_t lora_host_scratch[8192];
#define LORA_SCRATCH_BUFFER lora_host_scratch

#endif

#endif /* LORA_PLATFORM_H */
