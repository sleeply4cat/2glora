#!/usr/bin/env python3
"""Run the firmware's external-reference calibration over a local serial port."""

import argparse
import os
import sys
import time

import serial
from serial.tools import list_ports


def read_frame(port, end, delimiter, limit=2048):
    data = bytearray()
    while time.monotonic() < end:
        byte = port.read(1)
        if byte == delimiter:
            return bytes(data)
        data.extend(byte)
        if len(data) > limit:
            raise ValueError("oversized frame")
    raise TimeoutError("no reply")


def companion(port, end, request, code):
    port.write(b"<" + len(request).to_bytes(2, "little") + request)
    while True:
        read_frame(port, end, b">")
        header = port.read(2)
        length = int.from_bytes(header, "little")
        if len(header) != 2 or not 0 < length <= 255:
            raise ValueError("bad Companion header")
        data = port.read(length)
        if len(data) != length or data[0] == 1:
            raise ValueError("Companion error " + data.hex())
        if data[0] == code:
            return data[1:]


def run(port, role, auto=None):
    cmd = b"freqcal"
    if auto:
        if role == "kiss":
            raise ValueError("KISS supports measurement only")
        cmd = (
            b"get freqcal.auto"
            if auto == "status"
            else b"set freqcal.auto " + auto.encode()
        )
    end = time.monotonic() + 15
    if role == "companion":
        companion(port, end, b"\x16\x0e", 13)
        companion(port, end, b"\x01" + bytes(7) + b"freqcal", 5)
        return companion(port, end, b"B" + cmd, 29)
    if role == "repeater":
        port.write(cmd + b"\r")
        return read_frame(port, end, b"\n").strip()
    port.write(b"\xc0\x06\x6a\xc0")
    while True:
        frame = read_frame(port, end, b"\xc0")
        if frame.startswith(b"\x06\xea"):
            # The reply is ASCII and cannot contain KISS escape bytes.
            return frame[2:]
        if frame.startswith(b"\x06\xf1"):
            raise ValueError("KISS hardware error " + frame[2:].hex())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=["companion", "repeater", "kiss"])
    parser.add_argument("port")
    parser.add_argument(
        "--auto", choices=["on", "off", "status"], help="boot and daily calibration"
    )
    args = parser.parse_args()
    if args.auto and args.role == "kiss":
        parser.error("KISS supports measurement only")
    try:
        # Keep the CH340 boot and reset lines inactive when opening an ESP8266.
        connection = serial.Serial(None, 115200, timeout=0.25, write_timeout=2)
        # Toggling these lines on native Espressif USB would reboot the board
        # on every status query. Only release the lines on the CH340 adapter.
        ch340 = any(
            (dev.vid, dev.pid) == (0x1A86, 0x7523)
            and os.path.realpath(dev.device) == os.path.realpath(args.port)
            for dev in list_ports.comports()
        )
        if ch340:
            connection.dtr = connection.rts = False
        connection.port = args.port
        with connection as port:
            time.sleep(1.2 if ch340 else 0.2)
            port.reset_input_buffer()
            result = run(port, args.role, args.auto).decode("ascii").strip()
            prefixes = (
                ("> freqcal.auto on ", "> freqcal.auto off ")
                if args.auto
                else ("> freqcal OK ", "> freqcal FAIL ")
            )
            if not result.startswith(prefixes):
                raise ValueError("unexpected reply " + repr(result))
            print(result)
            return int("freqcal FAIL " in result and args.auto != "off")
    except (OSError, ValueError, serial.SerialException) as exc:
        print(f"> freqcal FAIL reason=transport ({exc})", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
