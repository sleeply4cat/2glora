#pragma once
#include <Arduino.h>
#include <Mesh.h>
#include <helpers/SensorManager.h>
#include "../../../core/lora/radio_profile.h"
namespace tx_power { inline bool valid(int dbm) {return dbm >= -30 && dbm <= 12;} }
#define TX_MIN_HZ GLORA_MIN_HZ
#define TX_MAX_HZ GLORA_MAX_HZ
#define ALLOWED_REPEAT_FREQ_RANGE {GLORA_MIN_HZ/1000u,GLORA_MAX_HZ/1000u}
#include "../../platform/role_radio.h"

class GloraRadio : public RoleRadio {
    float snr = 0;
    int last_rssi = -128;
public:
    bool setParams(float mhz, float khz, uint8_t sf, uint8_t cr) override;
    int getTxPower() const override;
    bool setTxPower(int dbm) override;
    int recvRaw(uint8_t *bytes, int size) override;
    uint32_t getEstAirtimeFor(int length) override;
    bool startSendRaw(const uint8_t *bytes, int len) override;
    bool isReceiving() override;
    int getNoiseFloor() const override;
    float getLastSNR() const override {return snr;}
    float getLastRSSI() const override {return last_rssi;}
    unsigned getPacketsRecvErrors() const override;
    void resetStats() override;
};

class GloraBoard : public mesh::MainBoard {
public:
    void attachDynamicPrefs(void *) {}
    const char *getManufacturerName() const override { return "2glora ESP8266"; }
    uint16_t getBattMilliVolts() override { return 0; }
    float getMCUTemperature() override {return NAN;}
    uint8_t getStartupReason() const override { return BD_STARTUP_NORMAL; }
    void reboot() override;
    bool handleCommand(const char *command, uint32_t timestamp, char *reply) override;
};
extern GloraRadio radio_driver;
extern GloraBoard board;
extern SensorManager sensors;
extern mesh::RTCClock &rtc_clock;
mesh::LocalIdentity radio_new_identity();

#if MC_COMPANION
uint8_t *signatureStart(size_t maximum);
bool signatureAppend(const uint8_t *bytes, size_t count);
bool signatureRead(size_t count);
void signatureClose();
#endif
