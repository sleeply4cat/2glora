// Host regression test. Link with core/lora/freqcal.c and -lm.
#include "freqcal.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static int32_t bins[FC_BYTES / 4];
static int ppb[2], capture, fail_apply;
static uint32_t tuned;
static unsigned writes;

bool glora_configure(const glora_config *cfg, int32_t offset)
{
    assert(offset == 0);
    ++writes;
    if (fail_apply) {
        fail_apply = 0;
        return false;
    }
    tuned = fc_corrected(cfg->hz);
    return true;
}

// Synthesize a drifting cyclic-prefix peak in each channel. No RF hardware.
unsigned glora_freqcal(const glora_config *cfg, struct fc_result r[2])
{
    (void)cfg;
    if (capture)
        return capture;
    fc_begin(bins);
    for (int k = 0; k < 2; k++) {
        if (!ppb[k])
            continue;
        double hz = ppb[k] * (2665 + 10 * k) / 1000.;
        if (FC_BINS == 125)
            hz += k ? 5000 : -5000;
        double angle = hz * 6.283185307179586 / 15000.;
        for (int t = 0; t < 16; t++) {
            double phase = .1 + ppb[k] * 1e-9 * 14000 * .128 * t;
            int j = (int)lround((phase - floor(phase)) * FC_BINS) % FC_BINS;
            if (FC_BINS == 125)
                j = j * 18 % 125; // inverse of 7 modulo 125
            int i = 2 * ((16 * k + t) * FC_BINS + j);
            bins[i] = lround(100000 * cos(angle));
            bins[i + 1] = lround(100000 * sin(angle));
        }
    }
    fc_finish(r);
    return 0;
}

int main(void)
{
    glora_config cfg = {2447000000u, 125000, 7, 5, 0};
    char line[128];
    fc_command(&cfg, true, line);
    assert(strstr(line, "FAIL reason=weak-reference") && !writes);
    ppb[0] = ppb[1] = -23000;
    fc_command(&cfg, false, line);
    puts(line);
    assert(strstr(line, "OK") && strstr(line, "applied=no") && !writes);
    fc_command(&cfg, true, line);
    puts(line);
    assert(strstr(line, "applied=yes") && tuned == 2447056282u);
    uint32_t saved = tuned;
    fc_command(&cfg, true, line);
    assert(tuned == saved && fc_corrected(2400000000u) == 2400055201u);
    ppb[1] = -18000;
    fc_command(&cfg, true, line);
    puts(line);
    assert(strstr(line, "FAIL reason=disagreement") && writes == 2);
    ppb[1] = 0;
    fc_command(&cfg, true, line);
    assert(strstr(line, "FAIL reason=weak-reference") && writes == 2);
    capture = GLORA_FAILED;
    fc_command(&cfg, true, line);
    assert(strstr(line, "FAIL reason=capture") && writes == 2);
    capture = 0;
    ppb[0] = ppb[1] = 12000;
    fail_apply = 1;
    fc_command(&cfg, true, line);
    assert(strstr(line, "FAIL reason=apply") && tuned == saved);
    fc_command(&cfg, true, line);
    puts(line);
    assert(strstr(line, "OK") && tuned < cfg.hz);
}
