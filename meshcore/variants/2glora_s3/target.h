#pragma once
#include "sdkconfig.h"
#include <Arduino.h>
#include <Mesh.h>
#include <helpers/SensorManager.h>
#ifdef CONFIG_IDF_TARGET_ESP32C3
#include "c3_radio.h"
#define TX_MIN_HZ GLORA_MIN_HZ
#define TX_MAX_HZ GLORA_MAX_HZ
namespace tx_power {
constexpr int default_code = LORA_TX_POWER;
constexpr int maximum = 20;
constexpr bool valid(int dbm) { return dbm >= -5 && dbm <= maximum; }
}
#else
#include "s3_radio.h"
#include "tx_power.h"
#include "rx_power.h"

#endif
#include "role_radio.h"

class GloraRadio : public RoleRadio {
    glora_config profile{uint32_t(LORA_FREQ * 1000000.0), unsigned(LORA_BW * 1000),
                         LORA_SF, LORA_CR, tx_power::default_code};
    unsigned tx_status = 0, tx_stats = 0, tx_failures = 0;
    unsigned dropped = 0;
    struct Received {
        uint8_t payload[255];
        unsigned length;
        glora_signal signal;
    };
    Received queue[3]{};
    unsigned head = 0, queued = 0;
    glora_signal last{};
    bool have_rx = false, have_tx = false;
    unsigned last_length = 0, last_frequency = 0;
    bool detected = false, interference = false;
    unsigned deferrals = 0, interrupts = 0;
    unsigned cad_deferrals = 0, energy_deferrals = 0;
#ifdef CONFIG_IDF_TARGET_ESP32C3
    int last_rssi = -128;
#else
    float current_power = 0;
    rx_power::Floor noise;
    int last_rssi = rx_power::unknown;
#endif
    bool busy = false;
public:
    bool setParams(float mhz, float khz, uint8_t sf, uint8_t cr) override;
#ifdef CONFIG_IDF_TARGET_ESP32C3
    int getTxPower() const override { return profile.power; }
    bool setTxPower(int dbm) override;
    void loadPower(int dbm) { if (tx_power::valid(dbm)) profile.power = dbm; }
#else
    int getTxPower() const override { return tx_power::dbm(profile.power); }
    bool setTxPower(int dbm) override { return savePbus(tx_power::code(dbm)); }
    bool savePbus(unsigned setting);
    bool setPbus(unsigned setting);
    void sampleChannel();
    unsigned getPbus() const { return profile.power; }
#endif
    unsigned getTxStatus() const { return tx_status; }
    int recvRaw(uint8_t *bytes, int size) override;
    uint32_t getEstAirtimeFor(int length) override;
    bool startSendRaw(const uint8_t *bytes, int len) override;
    bool isReceiving() override;
    void endCapture(bool ok, bool interrupted, bool activity);
    const glora_config &activeProfile() const { return profile; }
    bool diagnostics(const char *command, char *reply) const;
    float getLastRSSI() const override { return last_rssi; }
#ifdef CONFIG_IDF_TARGET_ESP32C3
    int getNoiseFloor() const override { return c3_level(true); }
#else
    int getNoiseFloor() const override { return noise.value; }
#endif
    float getLastSNR() const override { return std::clamp<int>(last.snr_q2, -128, 127) * 0.25f; }
    unsigned getPacketsRecvErrors() const override { return glora_stats()->captures + dropped; }
    void resetStats() override;
    void accept(const uint8_t *data, unsigned length, const glora_signal &signal);
    bool hasPacket() const { return queued != 0; }
    bool queueFull() const { return queued == sizeof(queue) / sizeof(queue[0]); }
};

class GloraBoard : public mesh::MainBoard {
public:
    void attachDynamicPrefs(void *) {}
#ifdef CONFIG_IDF_TARGET_ESP32C3
    const char *getManufacturerName() const override { return "2glora ESP32-C3"; }
#else
    const char *getManufacturerName() const override { return "2glora ESP32-S3"; }
#endif
    uint16_t getBattMilliVolts() override { return 0; }
    float getMCUTemperature() override;
    uint8_t getStartupReason() const override { return BD_STARTUP_NORMAL; }
    void reboot() override;
    bool handleCommand(const char *command, uint32_t timestamp, char *reply) override;
};
extern GloraRadio radio_driver;
extern GloraBoard board;
extern SensorManager sensors;
extern mesh::RTCClock &rtc_clock;
mesh::LocalIdentity radio_new_identity();
