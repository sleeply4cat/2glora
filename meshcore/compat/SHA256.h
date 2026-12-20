#pragma once
#include <algorithm>
#include <cstring>
#include <cstdlib>
#include <mbedtls/md.h>
#include <mbedtls/sha256.h>
#include <mbedtls/platform_util.h>

class SHA256 {
    mbedtls_sha256_context digest;
    mbedtls_md_context_t hmac;
    bool keyed = false;
    static void check(int status) { if (status != 0) abort(); }
public:
    SHA256() {
        mbedtls_md_init(&hmac);
        mbedtls_sha256_init(&digest);
        reset();
    }
    ~SHA256() {
        mbedtls_sha256_free(&digest);
        mbedtls_md_free(&hmac);
    }
    void reset() {
        keyed = false;
        check(mbedtls_sha256_starts(&digest, 0));
    }
    void resetHMAC(const void *key, size_t size) {
        if (!mbedtls_md_info_from_ctx(&hmac))
            check(mbedtls_md_setup(&hmac, mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), 1));
        keyed = true;
        check(mbedtls_md_hmac_starts(&hmac, static_cast<const unsigned char *>(key), size));
    }
    void update(const void *data, size_t size) {
        const auto *bytes = static_cast<const unsigned char *>(data);
        if (keyed) check(mbedtls_md_hmac_update(&hmac, bytes, size));
        else check(mbedtls_sha256_update(&digest, bytes, size));
    }
    void finalize(void *out, size_t size) {
        unsigned char full[32]{};
        if (keyed) check(mbedtls_md_hmac_finish(&hmac, full));
        else check(mbedtls_sha256_finish(&digest, full));
        memcpy(out, full, std::min(size, sizeof(full)));
        mbedtls_platform_zeroize(full, sizeof(full));
    }
    void finalizeHMAC(const void *, size_t, void *out, size_t size) { finalize(out, size); }
};
