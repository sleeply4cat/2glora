"""Query an already flashed S3 role over USB. No flash or settings writes."""
import argparse
import time

import serial


def query(port, role):
    requests = {
        "companion": b"<\x02\x00\x16\x03",  # DEVICE_QUERY
        "repeater": b"get radio.backend\r",
        "kiss": bytes.fromhex("c0 06 11 c0"),  # GET_VERSION
    }
    deadline = time.monotonic() + 15
    data = bytearray()
    with serial.Serial(port, 115200, timeout=0.45, write_timeout=1) as usb:
        while time.monotonic() < deadline:
            usb.write(requests[role])
            data.extend(usb.read(512))
            if role == "companion":
                # DEVICE_INFO contains the board name after the build date.
                if data[:1] == b">" and len(data) >= 4:
                    length = int.from_bytes(data[1:3], "little")
                    if (len(data) >= length + 3 and data[3] == 13
                            and b"2glora ESP32-S3" in data[4:3 + length]):
                        return
            elif role == "repeater":
                if b"> AIR14\r\n" in data:
                    return
            elif b"\xc0\x06\x91\x02\x00\xc0" in data:
                return
            time.sleep(0.4)
    raise SystemExit(f"No valid {role} reply on {port} in 15 seconds")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=["companion", "repeater", "kiss"])
    parser.add_argument("port")
    args = parser.parse_args()
    query(args.port, args.role)
    print(f"{args.role} responded on {args.port}")
