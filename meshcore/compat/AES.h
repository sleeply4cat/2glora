#pragma once
#include <mbedtls/aes.h>
#include <mbedtls/platform_util.h>
#include <cstring>
#include <cstdlib>

class AES128 {
    mbedtls_aes_context context;
    unsigned char key[16]{};
public:
    AES128() { mbedtls_aes_init(&context); }
    ~AES128() {
        mbedtls_platform_zeroize(key, sizeof(key));
        mbedtls_aes_free(&context);
    }
    void setKey(const unsigned char *value, size_t length) {
        if (length != sizeof(key)) abort();
        memcpy(key, value, sizeof(key));
    }
    void encryptBlock(unsigned char *out, const unsigned char *in) {
        if (mbedtls_aes_setkey_enc(&context, key, 128) != 0 ||
            mbedtls_aes_crypt_ecb(&context, MBEDTLS_AES_ENCRYPT, in, out) != 0) abort();
    }
    void decryptBlock(unsigned char *out, const unsigned char *in) {
        if (mbedtls_aes_setkey_dec(&context, key, 128) != 0 ||
            mbedtls_aes_crypt_ecb(&context, MBEDTLS_AES_DECRYPT, in, out) != 0) abort();
    }
};
