#pragma once
#include <helpers/sensors/LPPDataHelpers.h>

class CayenneLPP {
    uint8_t data[255];
    const uint8_t capacity;
    LPPWriter writer;
public:
    explicit CayenneLPP(uint8_t size) : capacity(size), writer(data, size) {}
    void reset() { writer = LPPWriter(data, capacity); }
    uint8_t getSize() { return writer.length(); }
    uint8_t *getBuffer() { return data; }
    void addVoltage(uint8_t channel, float value) { writer.writeVoltage(channel, value); }
    void addTemperature(uint8_t channel, float value) { writer.writeData(channel, LPP_TEMPERATURE, value); }
};
