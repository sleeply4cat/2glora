#pragma once
#include <stdint.h>

// Each grant disconnects 128 KiB. A is entirely outside the heap, B
// contains SDK allocations above its ADC buffer. Only the worker and
// the IRQ entry/exit code may access these registers during capture.
#define C3_OWNER (*(volatile uint32_t *)0x600c1020)
#define C3_INDEX (*(volatile uint32_t *)0x60033d60)
#define C3_A ((volatile uint32_t *)0x3fcb0000)
#define C3_B ((volatile uint32_t *)0x3fcc0000)
#define C3_EMPTY 0xdeadcafeu
enum { HALF = 8192, GUARD_WORDS = 896, IRQ_WORDS = 512, IRQ_RUNS = 8 };

struct irq_samples {
    uint32_t words[IRQ_WORDS];
    struct { uint16_t offset, count; } pieces[IRQ_RUNS];
    volatile unsigned used, runs, overflow;
};

#ifdef __cplusplus
extern "C" {
#endif
extern struct irq_samples c3_shadow;
void c3_save_samples(unsigned from, unsigned to);
#ifdef __cplusplus
}
#endif
