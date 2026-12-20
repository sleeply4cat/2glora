#pragma once
#include "frame_reader.h"
#include <helpers/BaseSerialInterface.h>

class UsbFrames : public BaseSerialInterface {
    static constexpr size_t capacity = 8192;
    std::array<uint8_t, capacity> outgoing{};
    FrameReader reader;
    size_t head = 0, count = 0;
    bool active = false;
public:
    void enable() override;
    void disable() override;
    bool isEnabled() const override { return active; }
    bool isConnected() const override { return active; }
    bool isWriteBusy() const override { return count != 0; }
    void loop() override;
    size_t writeFrame(const uint8_t *data, size_t size) override;
    size_t checkRecvFrame(uint8_t *dest) override;
};
