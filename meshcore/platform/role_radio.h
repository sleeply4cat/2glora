#pragma once
#include <algorithm>
#include <cmath>
#include <Mesh.h>
#include "../../core/lora/radio_profile.h"

// Protocol-facing state common to both synchronous IQ drivers.
class RoleRadio : public mesh::Radio {
protected:
    bool delivered = false, cad = false;
    unsigned threshold = 0, received = 0, sent = 0;
public:
    static bool validParams(float mhz, float khz, uint8_t sf, uint8_t cr);
    static bool parseFrequency(const char *text, float &mhz);
    static bool parseParams(const char *const fields[4], float &mhz, float &khz, uint8_t &sf, uint8_t &cr);
    virtual bool setParams(float mhz, float khz, uint8_t sf, uint8_t cr) = 0;
    virtual int getTxPower() const = 0;
    virtual bool setTxPower(int dbm) = 0;
    virtual unsigned getPacketsRecvErrors() const = 0;
    virtual void resetStats() = 0;
    float packetScore(float snr, int) override {
        return std::clamp((snr + 20.0f) / 35.0f, 0.0f, 1.0f);
    }
    bool setRxBoostedGainMode(bool enabled) { return !enabled; }
    bool getRxBoostedGainMode() const { return false; }
    bool isSendComplete() override { return delivered; }
    void onSendFinished() override { delivered = false; }
    bool isInRecvMode() const override { return !delivered; }
    void setCADEnabled(bool enabled) override { cad = enabled; }
    void triggerNoiseFloorCalibrate(int db) override { threshold = db; }
    unsigned getPacketsRecv() const { return received; }
    unsigned getPacketsSent() const { return sent; }
};

inline bool RoleRadio::validParams(float mhz, float khz, uint8_t sf, uint8_t cr)
{
    if (!std::isfinite(mhz) || mhz < GLORA_MIN_HZ / 1000000.0f || mhz > GLORA_MAX_HZ / 1000000.0f ||
        (khz != 62.5f && khz != 125.0f && khz != 203.125f))
        return false;
    return glora_valid_modulation(unsigned(khz * 1000), sf, cr);
}

inline bool RoleRadio::parseFrequency(const char *text, float &mhz)
{
    char *end;
    const double center = strtod(text, &end);
    if (end == text || *end || !std::isfinite(center) ||
        center < GLORA_MIN_HZ / 1000000.0 || center > GLORA_MAX_HZ / 1000000.0 ||
        fabs(center * 1000.0 - round(center * 1000.0)) > 1e-6) return false;
    mhz = static_cast<float>(center);
    return true;
}

inline bool RoleRadio::parseParams(const char *const fields[4], float &mhz, float &khz,
                             uint8_t &sf, uint8_t &cr)
{
    if (!parseFrequency(fields[0], mhz)) return false;
    char *end;
    khz = strtof(fields[1], &end);
    if (end == fields[1] || *end) return false;
    const long spreading = strtol(fields[2], &end, 10);
    if (end == fields[2] || *end || spreading < 6 || spreading > 8) return false;
    const long coding = strtol(fields[3], &end, 10);
    if (end == fields[3] || *end || coding < 5 || coding > 8) return false;
    sf = spreading;
    cr = coding;
    return validParams(mhz, khz, sf, cr);
}
