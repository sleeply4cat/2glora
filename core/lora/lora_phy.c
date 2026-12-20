/*
 * LoRa PHY frame coding, SF7 @ 125 kHz (see lora_phy.h).
 * Port of modem_py/phy.py; host/test_vectors.h holds frames the Python
 * reference produced, test_phy checks the C coder against them.
 */
#include "lora_phy.h"

#include "lora_platform.h"

uint16_t lora_crc16(const uint8_t *data, unsigned len)
{
    uint16_t crc = 0;
    for (unsigned i = 0; i < len; i++) {
        /* Fold eight MSB-first steps of the 0x1021 recurrence into one. */
        unsigned x = (crc >> 8) ^ data[i];
        x ^= x >> 4;
        crc = (uint16_t)((crc << 8) ^ (x << 12) ^ (x << 5) ^ x);
    }
    return crc;
}

uint16_t lora_frame_crc(const uint8_t *payload, unsigned len)
{
    if (len == 1) return payload[0];
    uint16_t crc = lora_crc16(payload, len >= 2 ? len - 2 : 0);
    if (len >= 2)
        crc ^= (uint16_t)(payload[len - 1] | (payload[len - 2] << 8));
    return crc;
}

void lora_whitening_seq(uint8_t *seq, unsigned n)
{
    uint8_t c = 0xFF;
    for (unsigned i = 0; i < n; i++) {
        seq[i] = c;
        uint8_t bit = (uint8_t)(((c >> 7) ^ (c >> 5) ^ (c >> 4) ^ (c >> 3)) & 1u);
        c = (uint8_t)(((c << 1) & 0xFFu) | bit);
    }
}

LORA_IDLE_CODE unsigned lora_hamming_encode(unsigned nibble, unsigned cr)
{
    unsigned b0 = nibble & 1u, b1 = (nibble >> 1) & 1u, b2 = (nibble >> 2) & 1u,
             b3 = (nibble >> 3) & 1u;
    if (cr <= 1)
        return (b0 << 4) | (b1 << 3) | (b2 << 2) | (b3 << 1) | (b0 ^ b1 ^ b2 ^ b3);
    unsigned p0 = b0 ^ b1 ^ b2, p1 = b1 ^ b2 ^ b3, p2 = b0 ^ b1 ^ b3, p3 = b0 ^ b2 ^ b3;
    unsigned cw = (b0 << 7) | (b1 << 6) | (b2 << 5) | (b3 << 4) | (p0 << 3) | (p1 << 2) | (p2 << 1) | p3;
    return cw >> (4 - cr);
}

unsigned lora_hamming_decode(unsigned cw, unsigned cr)
{
    unsigned n = 4 + cr;
    unsigned d[4], p[4] = { 0, 0, 0, 0 };
    for (unsigned k = 0; k < n; k++) {
        unsigned bit = (cw >> (n - 1 - k)) & 1u;
        if (k < 4)
            d[k] = bit;
        else
            p[k - 4] = bit;
    }
    if (cr >= 3) {
        unsigned par[4];
        par[0] = d[0] ^ d[1] ^ d[2];
        par[1] = d[1] ^ d[2] ^ d[3];
        par[2] = d[0] ^ d[1] ^ d[3];
        par[3] = d[0] ^ d[2] ^ d[3];
        unsigned bad = 0;
        for (unsigned k = 0; k < cr; k++)
            if (par[k] != p[k])
                bad++;
        if (bad) {
            for (unsigned k = 0; k < 4; k++) {
                unsigned e[4] = { d[0], d[1], d[2], d[3] };
                e[k] ^= 1;
                unsigned par2[4];
                par2[0] = e[0] ^ e[1] ^ e[2];
                par2[1] = e[1] ^ e[2] ^ e[3];
                par2[2] = e[0] ^ e[1] ^ e[3];
                par2[3] = e[0] ^ e[2] ^ e[3];
                unsigned bad2 = 0;
                for (unsigned t = 0; t < cr; t++)
                    if (par2[t] != p[t])
                        bad2++;
                if (!bad2) {
                    d[0] = e[0];
                    d[1] = e[1];
                    d[2] = e[2];
                    d[3] = e[3];
                    break;
                }
            }
        }
    }
    return d[0] | (d[1] << 1) | (d[2] << 2) | (d[3] << 3);
}

LORA_IDLE_CODE void lora_header_nibbles(unsigned len, unsigned cr, int has_crc, uint8_t out[5])
{
    unsigned h0 = len >> 4, h1 = len & 0xF, h2 = (cr << 1) | (has_crc ? 1u : 0u);
#define B(v, k) (((v) >> (k)) & 1u)
    unsigned c4 = B(h0, 3) ^ B(h0, 2) ^ B(h0, 1) ^ B(h0, 0);
    unsigned c3 = B(h0, 3) ^ B(h1, 3) ^ B(h1, 2) ^ B(h1, 1) ^ B(h2, 0);
    unsigned c2 = B(h0, 2) ^ B(h1, 3) ^ B(h1, 0) ^ B(h2, 3) ^ B(h2, 1);
    unsigned c1 = B(h0, 1) ^ B(h1, 2) ^ B(h1, 0) ^ B(h2, 2) ^ B(h2, 1) ^ B(h2, 0);
    unsigned c0 = B(h0, 0) ^ B(h1, 1) ^ B(h2, 3) ^ B(h2, 2) ^ B(h2, 1) ^ B(h2, 0);
#undef B
    out[0] = (uint8_t)h0;
    out[1] = (uint8_t)h1;
    out[2] = (uint8_t)h2;
    out[3] = (uint8_t)c4;
    out[4] = (uint8_t)((c3 << 3) | (c2 << 2) | (c1 << 1) | c0);
}

void lora_header_check(const uint8_t *nib, unsigned *h4, unsigned *h5)
{
    unsigned len = (unsigned)((nib[0] << 4) | nib[1]);
    unsigned cr = LORA_CR_OF_NIB2(nib[2]);
    uint8_t hdr[5];
    lora_header_nibbles(len, cr, nib[2] & 1u, hdr);
    *h4 = hdr[3];
    *h5 = hdr[4];
}
