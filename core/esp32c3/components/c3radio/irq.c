#include "c3_radio.h"
#include "esp_cpu.h"
#include "iq_banks.h"

struct irq_samples c3_shadow;
static volatile unsigned mode, irq_count[3], max_cycles;

void c3_irq_begin(bool rx) { mode = rx ? 2 : 1; }
void c3_irq_end(void) { mode = 0; }
unsigned c3_irq_count(bool rx) { return irq_count[rx ? 2 : 1]; }
unsigned c3_irq_max(void) { return max_cycles; }

// The RV32 vector enters on the static ISR stack. During an interrupt
// A can keep receiving while the SDK uses B. Nested interrupts see A.
// Read only A's second half after returning the writer to B. Samples
// past the wrap already belong to the next A window.
void IRAM_ATTR c3_save_samples(unsigned from, unsigned to)
{
    if (from < HALF) return;
    if (to < from) to = 2 * HALF;
    unsigned end = to + 5 < 2 * HALF ? to + 5 : 2 * HALF;
    unsigned n = c3_shadow.used, r = c3_shadow.runs, len = end - from;
    if (from >= 2 * HALF || len > IRQ_WORDS - n || r >= IRQ_RUNS) {
        c3_shadow.overflow |= (from >= 2 * HALF ? 1u : 0u) |
                              (len > IRQ_WORDS - n ? 2u : 0u) |
                              (r >= IRQ_RUNS ? 4u : 0u);
        return;
    }
    c3_shadow.pieces[r].offset = from - HALF;
    c3_shadow.pieces[r].count = len;
    #pragma GCC unroll 8
    for (unsigned i = 0; i < len; ++i) {
        c3_shadow.words[n+i] = C3_A[from+i];
        C3_A[from+i] = C3_EMPTY;
    }
    c3_shadow.used = n + len;
    c3_shadow.runs = r + 1;
}

extern void __real__global_interrupt_handler(intptr_t sp, int cause);
void IRAM_ATTR __wrap__global_interrupt_handler(intptr_t sp, int cause)
{
    unsigned m = mode;
    if (!m) {
        __real__global_interrupt_handler(sp, cause);
        return;
    }
    unsigned t = esp_cpu_get_cycle_count();
    unsigned saved = C3_OWNER;
#ifdef C3_PROBE_LEGACY
    // Reproduce the original snapshot control in the standalone lab.
    bool divert = false;
#else
    bool divert = m == 2 && (saved & 15u) == 4;
#endif
    unsigned from = 0;
    if (divert) {
        from = C3_INDEX;
        C3_OWNER = (saved & ~15u) | 10;
        asm volatile("fence rw,rw" ::: "memory");
    }
#ifdef C3_PROBE_LEGACY
    if (m == 2) {
        C3_OWNER = saved & ~15u;
        asm volatile("fence rw,rw" ::: "memory");
    }
#endif
    __real__global_interrupt_handler(sp, cause);
#ifdef C3_PROBE_LEGACY
    if (m == 2) {
        C3_OWNER = saved;
        asm volatile("fence rw,rw" ::: "memory");
    }
#endif
    if (divert) {
        unsigned to = C3_INDEX;
        C3_OWNER = saved;
        asm volatile("fence rw,rw" ::: "memory");
        c3_save_samples(from, to);
    }
    ++irq_count[m];
    unsigned dt = esp_cpu_get_cycle_count() - t;
    if (dt > max_cycles) max_cycles = dt;
}
