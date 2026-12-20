#pragma once
#include <libb64/cdecode.h>

inline size_t decode_base64(const unsigned char *in, size_t size, unsigned char *out) {
  if (size > 44) return 0;
  char decoded[34];
  int n = base64_decode_chars(reinterpret_cast<const char *>(in), size, decoded);
  if (n != 16 && n != 32) return 0;
  memcpy(out, decoded, n);
  return n;
}
