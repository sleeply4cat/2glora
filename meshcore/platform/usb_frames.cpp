#include <Arduino.h>
#include "usb_frames.h"
#include "driver/usb_serial_jtag.h"

void UsbFrames::enable()
{
    if (!active) reader.reset();
    active = true;
}

void UsbFrames::disable()
{
    active = false;
    reader.reset();
    count = 0;
}

void UsbFrames::loop()
{
    while (count) {
        const size_t contiguous = std::min({count, capacity - head, size_t(1024)});
        const int sent = usb_serial_jtag_write_bytes(outgoing.data() + head, contiguous, 0);
        if (sent <= 0) return;
        head = (head + static_cast<size_t>(sent)) % capacity;
        count -= static_cast<size_t>(sent);
    }
}

size_t UsbFrames::writeFrame(const uint8_t *data, size_t size)
{
    if (!active || !size || size > MAX_FRAME_SIZE) return 0;
    loop();
    if (capacity - count < size + 3) return 0;

    const uint8_t header[]{'>', static_cast<uint8_t>(size), static_cast<uint8_t>(size >> 8)};
    auto append = [&](const uint8_t *bytes, size_t length) {
        const size_t tail = (head + count) % capacity;
        const size_t first = std::min(length, capacity - tail);
        memcpy(outgoing.data() + tail, bytes, first);
        memcpy(outgoing.data(), bytes + first, length - first);
        count += length;
    };
    append(header, sizeof(header));
    append(data, size);
    loop();
    return size;
}

size_t UsbFrames::checkRecvFrame(uint8_t *dest)
{
    if (!active || capacity - count < MAX_FRAME_SIZE + 3) return 0;
    return reader.read(dest, [](uint8_t &value) {
        // The S3 capture poll may have peeked one byte into BoardSerial.
        const int byte = Serial.read();
        if (byte < 0) return false;
        value = static_cast<uint8_t>(byte);
        return true;
    });
}
