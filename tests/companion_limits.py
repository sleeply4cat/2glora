"""Check the nominal channel limits with an active LTE correction on a bench Companion."""
import argparse
import struct
import time

import serial

from s3_exchange import app


def check(port):
    device = app(port, b"\x16\x0e", 13)
    original = app(port, b"\x01" + bytes(7), 5)[48:58] + device[80:81]
    status = app(port, b"Bget freqcal.auto", 29)
    assert b"freqcal OK " in status and b"applied=yes" in status, status
    assert struct.unpack("<II", app(port, b"\x3c", 26)[1:]) == (2400000, 2485000)
    try:
        for edge, outside in [(2400000, 2399999), (2485000, 2485001)]:
            params = struct.pack("<IIBBB", edge, 125000, 7, 5, 0)
            app(port, b"\x0b" + params)
            assert app(port, b"\x01" + bytes(7), 5)[48:58] == params[:10]
            assert app(port, b"\x0b" + struct.pack("<I", outside) + params[4:], 1) == b"\x01\x06"
            assert app(port, b"\x01" + bytes(7), 5)[48:58] == params[:10]
            print("accepted", edge, "rejected", outside, "kHz")
    finally:
        app(port, b"\x0b" + original)
    assert app(port, b"\x01" + bytes(7), 5)[48:58] == original[:10]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--ch340", action="store_true")
    args = parser.parse_args()
    link = serial.Serial(None, 115200, timeout=2, write_timeout=2)
    if args.ch340:
        link.dtr = link.rts = False
    link.port = args.port
    with link:
        time.sleep(6)
        link.reset_input_buffer()
        check(link)
