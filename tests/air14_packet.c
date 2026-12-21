/* Exercise the actual split detector -> AIR14 handoff and the busy predicate
 * used by the MeshCore capture loop. The host gives each unit unlimited CPU. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "air14.h"
#include "lora_synth.h"

uint32_t lora_host_cycles, lora_host_cost_window, lora_host_cost_sample;
uint8_t lora_host_scratch[8192];
uint8_t lora_demod_ring_ram[LORA_DEM_RING_RAM_BYTES] __attribute__((aligned(16)));
int lora_agc_apply(unsigned selector) { (void)selector; return 0; }

static uint8_t payload[255], samples[500000];
static unsigned length, received;

static void collect(const lora_result *f, unsigned slot)
{
    (void)slot;
    assert(f->len == length && (f->flags & 3) == 3);
    assert(!memcmp(f->payload, payload, length));
    assert(lora_demod_window_power(1) > 0);
    received++;
}

static void replay(unsigned cr, unsigned repeats, int overrun)
{
    lora_synth_cfg cfg = {.preamble = 32, .sync_word = 0x34, .cr = cr, .has_crc = 1,
                          .pad = 3072, .snr_db = -120};
    unsigned n = lora_synth_frame(payload, length, &cfg, 1, samples, sizeof(samples) / 2);
    assert(n && n + 4096 < sizeof(samples) / 2);
    memset(samples + n * 2, 0, 8192);
    received = 0;
    lora_demod_begin_split();
    if (overrun) air14_overrun();
    unsigned seq = 0;
    for (unsigned frame = 0; frame < repeats; frame++) {
        int handed_off = 0;
        for (unsigned i = 0; i < n + 3000; i += 256) {
            lora_demod_put(seq++, samples + 2*i, 256);
            for (unsigned j = 0; j < 16; j++) lora_demod_pump_feed();
            while (lora_demod_frontend_step(UINT32_MAX)) {}
            while (lora_demod_pump() || lora_demod_frontend_step(UINT32_MAX)) {}
            while (air14_idle()) {}
            if (air14_busy() && received == frame) {
                handed_off = 1;
                assert(lora_demod_receiving());
            }
        }
        if (overrun) {
            assert(!air14_ready() && !handed_off && !received && !lora_demod_count());
        } else {
            assert(handed_off && received == frame + 1);
        }
    }
    lora_demod_finish();
    assert(!air14_busy() && !lora_demod_receiving());
    assert(!lora_demod_stat(LORA_STAT_GAPS));
}

int main(void)
{
    air14_init();
    assert(air14_ready());
    lora_demod_set_record_hook(collect);
    lora_demod_set_bandwidth(125000);
    lora_demod_set(3u | (32u << 8) | (0x34u << 16));
    lora_demod_set_budget(0);
    for (unsigned i = 0; i < sizeof payload; i++) payload[i] = i;
    const unsigned sizes[] = {6,17,64,255};
    for (unsigned i = 0; i < 4; i++) {
        length = sizes[i];
        for (unsigned cr = 1; cr <= 4; cr++) replay(cr, length == 17 ? 2 : 1, 0);
    }
    length = 17;
    replay(1, 1, 1);
    replay(1, 1, 0);
    lora_demod_set_record_hook(NULL);
    assert(lora_demod_selftest(4) == 4);
    puts("AIR14 handoff, repeats, archive overrun and capture restart OK");
}
