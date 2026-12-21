#pragma once
#include "packet_radio.h"
#include "iq_frame.h"
#include "transmit.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

struct s3_agc {
    unsigned enabled, gain, noise, peak, clipped, up, down, busy_steps;
    unsigned power, scale;
};

struct s3_agc s3_radio_agc(void);
bool s3_air14_active(void);
void espdr_boot(void);
unsigned espdr_send_iq(const struct iq_profile *, unsigned hz, unsigned pbus,
                       const uint8_t *, unsigned length, uint32_t *stats);
#ifdef __cplusplus
}
#endif
