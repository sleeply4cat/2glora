/*
 * LoRa PHY frame coding, SF7 @ 125 kHz: CRC, whitening, Hamming, the explicit
 * header. Byte and nibble functions only - nothing here touches samples.
 *
 * Conventions follow the usual open-source receivers (gr-lora_sdr) and the
 * Python reference (modem_py/phy.py): a block carries one nibble per row,
 * low nibble of a byte first; the header block has SF-2 rows plus a parity
 * bit; the CRC is the SX127x one (lora_frame_crc).
 */
#ifndef LORA_PHY_H
#define LORA_PHY_H

#include <stdint.h>

#ifndef LORA_SF
#define LORA_SF 7
#endif
#if LORA_SF < 6 || LORA_SF > 8
#error "The C modem supports SF6 through SF8"
#endif
#define LORA_N (1 << LORA_SF)      /* chips per symbol = 2^SF */
#ifndef LORA_RUNTIME_SF
#define LORA_RUNTIME_SF 0
#endif
#define LORA_STORAGE_SF (LORA_RUNTIME_SF ? 8 : LORA_SF)
#define LORA_STORAGE_N (1 << LORA_STORAGE_SF)
#define LORA_BW_HZ 125000.0f       /* chirp bandwidth = chip rate */
#define LORA_MAX_PAYLOAD 255u      /* explicit header carries one byte of length */
#define LORA_MAX_NIBBLES (5 + 2 * LORA_MAX_PAYLOAD + 4)

/* Preamble, sync word and SFD in front of the payload. */
#define LORA_LEAD_SYMBOLS(preamble) ((float)(preamble) + (LORA_SF == 6 ? 6.25f : 4.25f))
#define LORA_LEAD_CHIPS_SF(preamble, sf, n) (((preamble) + ((sf) == 6 ? 6u : 4u)) * (n) + (n) / 4u)
#define LORA_LEAD_CHIPS(preamble) LORA_LEAD_CHIPS_SF(preamble, LORA_SF, LORA_N)
#define LORA_HEADER_ROWS(sf) ((sf) == 6 ? 6u : (sf) - 2u)

/* Coding rate as sent in the header: 1..4 means 4/5..4/8. */

/* Audit switch, shared by all decoders: 1 masks the header's coding rate to
 * two bits - the old wrong decode that loses CR 4/8 (docs/AUDIT.md). */
#ifndef LORA_CR_MASK_OLD
#define LORA_CR_MASK_OLD 0
#endif

/* The coding-rate field of header nibble 2: bits 3..1, values 1..4. */
#if LORA_CR_MASK_OLD
#define LORA_CR_OF_NIB2(nib2) (((nib2) >> 1) & 3u)
#else
#define LORA_CR_OF_NIB2(nib2) ((nib2) >> 1)
#endif

/* CRC-16/XMODEM (polynomial 0x1021, start 0), most significant bit first. */
uint16_t lora_crc16(const uint8_t *data, unsigned len);

/* The CRC a LoRa frame carries: CRC-16/XMODEM over payload[0 .. len-2], XORed
 * with the last two payload bytes (the SX127x quirk). A frame shorter than
 * two bytes has no bytes to XOR in; it carries the CRC of its empty prefix. */
uint16_t lora_frame_crc(const uint8_t *payload, unsigned len);

/* Whitening sequence, starting at 0xFF. */
void lora_whitening_seq(uint8_t *seq, unsigned n);

/* Hamming code of one nibble for coding rate cr (1..4): a 5..8 bit word,
 * most significant bit first. */
unsigned lora_hamming_encode(unsigned nibble, unsigned cr);
/* Nibble back from a codeword; corrects one bit error when cr >= 3. */
unsigned lora_hamming_decode(unsigned codeword, unsigned cr);

/* The five header nibbles as transmitted: payload length (2), coding rate and
 * CRC flag (1), parities (2). */
void lora_header_nibbles(unsigned len, unsigned cr, int has_crc, uint8_t out[5]);
/* Parity nibbles 3 and 4 that received header nibbles 0..2 require. Nibble 2
 * holds the coding rate in bits 3..1 and the CRC flag in bit 0. */
void lora_header_check(const uint8_t *nib, unsigned *h4, unsigned *h5);

#endif /* LORA_PHY_H */
