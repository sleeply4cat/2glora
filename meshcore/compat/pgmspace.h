#pragma once
#include <cstdint>
#include <cstring>

#ifndef PROGMEM
#define PROGMEM
#endif
inline uint8_t pgm_read_byte(const void *p) { return *static_cast<const uint8_t *>(p); }
inline uint16_t pgm_read_word(const void *p) {
    uint16_t value;
    memcpy(&value, p, sizeof(value));
    return value;
}
inline uint32_t pgm_read_dword(const void *p) {
    uint32_t value;
    memcpy(&value, p, sizeof(value));
    return value;
}
#define memcpy_P memcpy
