/*
 * LoRa frame encoder (transmit side): payload bytes -> symbol values in
 * transmit order, SF7 @ 125 kHz, explicit header. Port of modem_py/phy.py;
 * test_phy checks it against frames the Python reference produced.
 */
#ifndef LORA_ENC_H
#define LORA_ENC_H

#include <stdint.h>

#include "lora_phy.h"

/* Maximum across supported SFs. SF6 packs six nibbles into each 4/8 block. */
#define LORA_MAX_FRAME_SYMBOLS (8u * ((LORA_MAX_NIBBLES + 5u) / 6u))

/* Symbol values (0..2^SF-1) of the payload part - header block first - for a
 * frame with `len` payload bytes, coding rate cr (1..4 = 4/5..4/8) and an
 * optional CRC. Preamble and sync word are the transmitter's business.
 * Returns the symbol count; writes at most max_syms. */
unsigned lora_frame_symbols(const uint8_t *payload, unsigned len, int cr, int has_crc,
                            uint8_t *syms, unsigned max_syms);
unsigned lora_frame_symbols_sf(const uint8_t *payload, unsigned len, int cr, int has_crc,
                               unsigned sf, uint8_t *syms, unsigned max_syms);

#endif /* LORA_ENC_H */
