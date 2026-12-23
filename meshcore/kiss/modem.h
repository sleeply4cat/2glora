#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#include "../../core/lora/packet_radio.h"
typedef glora_config kiss_radio;

typedef struct {
    const char *name;
    uint32_t (*millis)(void);
    size_t (*write)(const uint8_t *, size_t);
    void (*random)(uint8_t *, size_t);
    bool (*configure)(const kiss_radio *);
    bool (*busy)(void);
    bool (*send)(const uint8_t *, uint8_t);
    void (*reset_gain)(void);
    void (*reboot)(void);
    int (*telemetry)(uint8_t, uint8_t, uint8_t *);
    int (*poll_tx)(void);
    int (*level)(bool noise);
} kiss_driver;

enum kiss_error {
    KISS_LENGTH = 1, KISS_PARAM, KISS_MISSING, KISS_MAC, KISS_UNKNOWN,
    KISS_ENCRYPT, KISS_BUSY, KISS_UNSUPPORTED
};

#define KISS_DEFAULT_RADIO {2447000000u, 125000, 7, 5, 0}
void kiss_identity(const uint8_t seed[32]);
void kiss_init(const kiss_driver *driver, kiss_radio initial);
void kiss_input(uint8_t byte);
void kiss_tick(void);
void kiss_received(const uint8_t *data, uint8_t length, int8_t snr4, int8_t rssi);
void kiss_rx_error(void);
bool kiss_freqcal_pending(void);
void kiss_freqcal_reply(const char *text);
bool kiss_pending(void);
uint32_t kiss_idle_window(uint32_t maximum_ms);

#ifdef __cplusplus
}
#endif
