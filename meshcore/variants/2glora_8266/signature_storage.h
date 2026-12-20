#pragma once
// RX owns the ring between commands. Only SIGN_FINISH may use its lower
// half, while the handlers run on the stack in the upper half.
static File signing;
static constexpr char signingPath[] = "/pending-sign";

void signatureClose() {
  signing.close();
  LittleFS.remove(signingPath);
}

uint8_t *signatureStart(size_t maximum) {
  if (maximum > RX_RING_SIZE / 2) return nullptr;
  signing.close();
  signing = LittleFS.open(signingPath, "w+");
  return signing ? reinterpret_cast<uint8_t *>(buf) : nullptr;
}

bool signatureAppend(const uint8_t *bytes, size_t count) {
  return signing && signing.write(bytes, count) == count;
}

bool signatureRead(size_t count) {
  return count <= RX_RING_SIZE / 2 && signing && signing.seek(0, SeekSet) &&
         signing.read(reinterpret_cast<uint8_t *>(buf), count) == count;
}
