#pragma once
#include <mbedtls/base64.h>

inline size_t decode_base64(const unsigned char *in, size_t size, unsigned char *out)
{
    size_t length = 0;
    return mbedtls_base64_decode(out, 32, &length, in, size) == 0 ? length : 0;
}
