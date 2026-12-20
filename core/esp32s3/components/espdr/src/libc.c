/* Capture-safe memory operations from eSpDR. */
#include <stddef.h>
#include <stdint.h>

void *memset(void *destination, int value, size_t size)
{
    unsigned char *d = destination;
    for (size_t i = 0; i < size; i++)
        d[i] = (unsigned char)value;
    return destination;
}

void *memcpy(void *destination, const void *source, size_t size)
{
    unsigned char *d = destination;
    const unsigned char *s = source;
    for (size_t i = 0; i < size; i++)
        d[i] = s[i];
    return destination;
}

void *memmove(void *destination, const void *source, size_t size)
{
    unsigned char *d = destination;
    const unsigned char *s = source;
    if (d < s) {
        for (size_t i = 0; i < size; i++)
            d[i] = s[i];
    } else {
        while (size) {
            size--;
            d[size] = s[size];
        }
    }
    return destination;
}
