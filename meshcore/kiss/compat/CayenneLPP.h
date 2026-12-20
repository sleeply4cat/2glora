#pragma once
#include <stdint.h>

// Platform sensors already return encoded LPP records.
class CayenneLPP {
    uint8_t data[512]; // also accommodates optional bench traces
    uint16_t used = 0;
public:
    explicit CayenneLPP(uint8_t) {}
    uint8_t *getBuffer() { return data; }
    uint16_t getSize() const { return used; }
    bool setSize(unsigned n) {
        if (n > sizeof data) return false;
        used = n;
        return true;
    }
};
