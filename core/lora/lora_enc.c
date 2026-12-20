/*
 * LoRa frame encoder (see lora_enc.h).
 */
#include "lora_enc.h"

#include "lora_platform.h"

LORA_IDLE_CODE unsigned lora_frame_symbols_sf(const uint8_t *payload, unsigned len, int cr, int has_crc,
                                              unsigned sf, uint8_t *syms, unsigned max_syms)
{
    if (len > LORA_MAX_PAYLOAD || cr < 1 || cr > 4 || sf < 6u || sf > 8u)
        return 0;
    unsigned mask = (1u << sf) - 1u;
    uint8_t seq[LORA_MAX_PAYLOAD];
    lora_whitening_seq(seq, len);
    uint8_t nib[LORA_MAX_NIBBLES];
    unsigned nib_len = 0;
    lora_header_nibbles(len, (unsigned)cr, has_crc, nib);
    nib_len = 5u;
    for (unsigned i = 0; i < len; i++) {
        uint8_t w = (uint8_t)(payload[i] ^ seq[i]);
        nib[nib_len++] = (uint8_t)(w & 0x0Fu); /* low nibble first */
        nib[nib_len++] = (uint8_t)(w >> 4);
    }
    if (has_crc) {
        uint16_t crc = lora_frame_crc(payload, len);
        nib[nib_len++] = (uint8_t)(crc & 0xFu);
        nib[nib_len++] = (uint8_t)((crc >> 4) & 0xFu);
        nib[nib_len++] = (uint8_t)((crc >> 8) & 0xFu);
        nib[nib_len++] = (uint8_t)((crc >> 12) & 0xFu);
    }

    unsigned pos = 0, out = 0, first = 1;
    while (pos < nib_len) {
        unsigned sf_app = first ? LORA_HEADER_ROWS(sf) : sf; /* nibbles per block */
        unsigned cw_len = first ? 8u : 4u + (unsigned)cr;           /* symbols per block */
        unsigned cws[8];
        for (unsigned i = 0; i < sf_app; i++) {
            unsigned nibble = pos + i < nib_len ? nib[pos + i] : 0u; /* zero padding behind */
            cws[i] = lora_hamming_encode(nibble, first ? 4u : (unsigned)cr);
        }
        for (unsigned i = 0; i < cw_len; i++) {
            unsigned v = 0, parity = 0;
            /* symbol i: bit (cw_len-1-i) of the codewords, diagonally shifted */
            for (unsigned j = 0; j < sf_app; j++) {
                unsigned bit = (cws[(i + sf_app - 1u - j) % sf_app] >> (cw_len - 1u - i)) & 1u;
                v = (v << 1) | bit;
                parity ^= bit;
            }
            if (first && sf_app != sf) /* reduced rate: a parity bit behind, the lowest bit zero */
                v = (v << 2) | (parity << 1);
            /* inverse Gray mapping, then the +1 offset of the symbol alphabet */
            unsigned g = v;
            for (unsigned j = 1; j < sf; j++)
                g ^= v >> j;
            if (out < max_syms)
                syms[out] = (uint8_t)((g + 1u) & mask);
            out++;
        }
        pos += sf_app;
        first = 0;
    }
    return out;
}

LORA_IDLE_CODE unsigned lora_frame_symbols(const uint8_t *payload, unsigned len, int cr, int has_crc,
                                           uint8_t *syms, unsigned max_syms)
{
    return lora_frame_symbols_sf(payload, len, cr, has_crc, LORA_SF, syms, max_syms);
}
