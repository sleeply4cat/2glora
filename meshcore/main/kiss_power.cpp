#include "s3_radio.h"
#include "rx_power.h"
#include "tx_power.h"

static rx_power::Floor floor_estimate;
static int current = rx_power::unknown;

static float relative(unsigned sum, unsigned scale) {
    const float radius = 127.f * scale / 100.f;
    return scale ? sum / (128.f * radius * radius) : 0;
}

extern "C" {
unsigned kiss_tx_code(int dbm) { return tx_power::code(dbm); }

void kiss_power_reset(void) {
    floor_estimate = {};
    current = rx_power::unknown;
}

int kiss_packet_level(const glora_signal *s) {
    return rx_power::nominal(relative(s->power, s->scale), s->gain, rx_power::mean);
}

void kiss_sample(unsigned bandwidth, bool idle) {
    const auto a = s3_radio_agc();
    const float power = relative(a.power, a.scale);
    if (a.gain != floor_estimate.gain) {
        floor_estimate.select(a.gain);
        current = rx_power::unknown;
        return;
    }
    if (!power) return;
    current = rx_power::nominal(power, a.gain, rx_power::mean);
    if (idle) floor_estimate.sample(power, 0, bandwidth, rx_power::mean);
}

int kiss_level(bool noise) { return noise ? floor_estimate.value : current; }
}
