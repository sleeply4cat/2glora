#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif
#include "modem.h"
#if defined(ESP_PLATFORM) && !defined(CONFIG_IDF_TARGET_ESP32C3)
#include "iq_frame.h"
#endif
#include <KissModem.h>
#include <ed_25519.h>
#include <new>
#include <cmath>

namespace {
const kiss_driver *io;
kiss_radio active;
uint32_t received, transmitted, errors;
mesh::LocalIdentity identity;

class Random final : public mesh::RNG {
public:
    void random(uint8_t *p, size_t len) override { io->random(p, len); }
} rng;

class Host final : public Stream {
public:
    int available() override { return 0; } // The capture pump pushes bytes via consume().
    int read() override { return -1; }
    int peek() override { return -1; }
    int availableForWrite() override { return 1030; }
    size_t write(uint8_t b) override { return write(&b, 1); }
    size_t write(const uint8_t *p, size_t n) override { return io->write(p,n); }
    void flush() override {}
} host;

class Board final : public mesh::MainBoard {
public:
    uint16_t getBattMilliVolts() override { return 0; }
    uint8_t getStartupReason() const override { return 0; }
    const char *getManufacturerName() const override { return io->name; }
    void reboot() override { io->reboot(); }
    float getMCUTemperature() override {
        int16_t value;
        if (!io->telemetry || io->telemetry(20,0,(uint8_t*)&value) != 2) return NAN;
        return value / 10.f;
    }
} board;

class Sensors final : public SensorManager {
public:
    bool querySensors(uint8_t permissions, CayenneLPP &dest) override {
        if (!io->telemetry) return false;
        int n = io->telemetry(21, permissions, dest.getBuffer());
        return n > 0 && dest.setSize(n);
    }
} sensors;

class Radio final : public mesh::Radio {
public:
    int status = 0;
    int recvRaw(uint8_t*, int) override { return 0; } // async RX via onPacketReceived
    bool isInRecvMode() const override { return true; }
    bool isReceiving() override { return io->busy(); }
    void resetAGC() override { io->reset_gain(); }
    int getNoiseFloor() const override { return io->level ? io->level(true) : -128; }
    float packetScore(float, int) override { return 0; }
    uint32_t getEstAirtimeFor(int size) override {
#if defined(ESP_PLATFORM) && !defined(CONFIG_IDF_TARGET_ESP32C3)
        const iq_profile phy{active.sf, active.bandwidth, active.cr};
        return iq_airtime_ms(&phy, size);
#else
        return glora_airtime_ms(active.sf, active.cr, active.bandwidth, size);
#endif
    }
    bool startSendRaw(const uint8_t *p, int len) override {
        status = -1;
        return len > 0 && len <= 255 && io->send(p, len);
    }
    bool isSendComplete() override {
        status = io->poll_tx ? io->poll_tx() : 1;
        return status >= 0;
    }
    void onSendFinished() override { if (status > 0) ++transmitted; }
} radio;

KissModem modem(host, identity, rng, radio, board, sensors);

bool apply(const RadioConfig &cfg) {
    glora_config next{cfg.freq_hz,cfg.bw_hz,cfg.sf,cfg.cr,static_cast<int8_t>(cfg.tx_power)};
    if (!glora_valid_frequency(next.hz) ||
        !glora_valid_modulation(next.bandwidth, next.sf, next.cr) ||
        !io->configure(&next)) return false;
    active = next;
    return true;
}
}

#ifndef ESP8266
uint32_t millis() { return io->millis(); }
#endif

void kiss_identity(const uint8_t seed[32]) {
    uint8_t keys[PRV_KEY_SIZE + PUB_KEY_SIZE];
    ed25519_create_keypair(keys + PRV_KEY_SIZE, keys, seed);
    identity.readFrom(keys, sizeof(keys));
    for (volatile auto &byte : keys) byte = 0;
}

void kiss_init(const kiss_driver *driver, kiss_radio initial) {
    io = driver;
    active = initial;
    received = transmitted = errors = 0;
    new (&modem) KissModem(host, identity, rng, radio, board, sensors);
    modem.attach({initial.hz, initial.bandwidth, initial.sf, initial.cr, (uint8_t)initial.power},
                 apply, []{ return radio.status > 0; });
    modem.setGetCurrentRssiCallback([]{ return io->level ? float(io->level(false)) : -128.f; });
    modem.setGetStatsCallback([](uint32_t *rx, uint32_t *tx, uint32_t *err) {
        *rx = received; *tx = transmitted; *err = errors;
    });
    modem.begin();
}

void kiss_input(uint8_t byte) { modem.consume(byte); }
void kiss_tick() { modem.loop(); }
void kiss_received(const uint8_t *p, uint8_t len, int8_t snr, int8_t rssi) {
    ++received;
    modem.onPacketReceived(snr, rssi, p, len);
}
void kiss_rx_error() { ++errors; }
bool kiss_freqcal_pending() { return modem.freqcal_pending; }
void kiss_freqcal_reply(const char *text) { modem.freqcalReply(text); }
bool kiss_pending() { return modem.pending(); }
uint32_t kiss_idle_window(uint32_t maximum) { return modem.idleWindow(maximum); }
