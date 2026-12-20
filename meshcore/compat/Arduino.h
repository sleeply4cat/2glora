#pragma once

#include <algorithm>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <type_traits>

using std::min;
using std::max;
template<class T, class L, class H>
constexpr auto constrain(T value, L low, H high) { return value < low ? low : (value > high ? high : value); }
using byte = uint8_t;
#define F(text) text
#define PROGMEM

#ifdef MC_KISS
uint32_t millis();
#else
unsigned long millis();
#endif
void delay(unsigned long ms);
long random(long first, long last);
void randomSeed(unsigned long seed);
void mesh_random_init();
void mesh_random_bytes(uint8_t *out, size_t size);
inline char *ltoa(long value, char *out, int base) {
    if (base == 16) sprintf(out, "%lx", static_cast<unsigned long>(value));
    else sprintf(out, "%ld", value);
    return out;
}

class Print {
public:
    virtual int availableForWrite() { return 0; }
    virtual ~Print() = default;
    virtual size_t write(const uint8_t *data, size_t size) = 0;
    virtual size_t write(uint8_t byte) { return write(&byte, 1); }
    size_t print(const char *s) { return write(reinterpret_cast<const uint8_t *>(s), strlen(s)); }
    size_t print(char *s) { return print(static_cast<const char *>(s)); }
    size_t print(char c) { return write(static_cast<uint8_t>(c)); }
    template<class T> requires std::is_integral_v<T>
    size_t print(T value, int base = 10) {
        if (base == 16) return printf("%lX", static_cast<unsigned long>(value));
        if constexpr (std::is_signed_v<T>) return printf("%ld", static_cast<long>(value));
        return printf("%lu", static_cast<unsigned long>(value));
    }
    size_t print(double value, int digits = 2) { return printf("%.*f", digits, value); }
    size_t printf(const char *format, ...) __attribute__((format(printf, 2, 3)));
    size_t println() { return print("\r\n"); }
    template<class T> size_t println(T value) { return print(value) + println(); }
};

class Stream : public Print {
public:
    virtual int available() = 0;
    virtual int read() = 0;
    virtual int peek() { return -1; }
    virtual void flush() {}
    virtual size_t readBytes(uint8_t *dest, size_t size) {
        size_t used = 0;
        while (used < size) {
            int c = read();
            if (c < 0) break;
            dest[used++] = c;
        }
        return used;
    }
    size_t readBytes(char *dest, size_t size) {
        return readBytes(reinterpret_cast<uint8_t *>(dest), size);
    }
};

class BoardSerial : public Stream {
    int pending = -1;
public:
    using Print::write;
    int available() override;
    int read() override;
    size_t write(const uint8_t *data, size_t size) override;
};

extern BoardSerial Serial;
