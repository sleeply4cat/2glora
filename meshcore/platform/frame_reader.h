#pragma once
#include <array>
#include <helpers/BaseSerialInterface.h>

class FrameReader {
    std::array<uint8_t, MAX_FRAME_SIZE> incoming{};
    unsigned stage = 0, length = 0, got = 0;
    unsigned long received_at = 0;
public:
    void reset() { stage = 0; }
    template<typename Read>
    size_t read(uint8_t *dest, Read next) {
        const auto now = millis();
        if (stage && now - received_at > 1000) stage = 0;
        uint8_t value;
        unsigned budget = 512;
        while (budget-- && next(value)) {
            received_at = now;
            switch (stage) {
            case 0:
                if (value == '<') stage = 1;
                break;
            case 1:
                length = value;
                stage = 2;
                break;
            case 2:
                length |= static_cast<unsigned>(value) << 8;
                stage = length ? 3 : 0;
                got = 0;
                break;
            case 3:
                if (length <= incoming.size()) incoming[got] = value;
                if (++got == length) {
                    stage = 0;
                    if (length <= incoming.size()) {
                        memcpy(dest, incoming.data(), length);
                        return length;
                    }
                }
                break;
            }
        }
        return 0;
    }
};
