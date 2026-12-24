"""Test S3 against a production KISS peer or an explicitly selected C3 bench modem."""
import argparse
import os
import struct
import time

import serial


class C3Bench:
    """Raw C3 test modem. A fixed test frequency is supplied by the operator."""

    def __init__(self, port, hz):
        self.port = port
        self.hz = hz

    def line(self):
        end = time.monotonic() + 9
        data = b""
        while time.monotonic() < end:
            data += self.port.readline()
            if data.endswith(b"\n"):
                return data.decode().strip()
        raise TimeoutError((self.port.port, data))

    def set(self, hz, sf, bw, cr):
        self.port.write(f"set {hz} {bw} {sf} {cr} 7\n".encode())
        reply = self.line()
        assert reply == "OK", reply

    def send(self, packet):
        self.port.write(b"tx " + packet.hex().encode() + b"\n")
        reply = self.line()
        assert reply.startswith("TX 0 ") and reply.endswith("skipped=0"), reply

    def receive(self):
        reply = self.line()
        assert reply.startswith("RX "), reply
        return bytes.fromhex(reply.split()[-1])


def encode(data):
    return b"\xc0" + data.replace(b"\xdb", b"\xdb\xdd").replace(b"\xc0", b"\xdb\xdc") + b"\xc0"


def frame(port, timeout=9):
    end = time.monotonic() + timeout
    data = bytearray()
    while time.monotonic() < end:
        byte = port.read()
        if byte == b"\xc0":
            if data:
                return bytes(data).replace(b"\xdb\xdc", b"\xc0").replace(b"\xdb\xdd", b"\xdb")
        else:
            data.extend(byte)
    raise TimeoutError((port.port, data.hex()))


def request(port, code, data=b"", response=None):
    port.write(encode(bytes([6, code]) + data))
    result = frame(port)
    assert result[:2] == bytes([6, response or code | 128]), result.hex()
    return result[2:]


def configure(port, sf, bw, cr, power=18):
    if isinstance(port, C3Bench):
        return port.set(port.hz, sf, bw, cr)
    profile = struct.pack("<IIBB", 2447000000, bw, sf, cr)
    request(port, 9, profile, 0xf0)
    assert request(port, 11) == profile
    request(port, 10, bytes([power]), 0xf0)
    assert request(port, 12) == bytes([power])
    port.write(encode(b"\x01\x02") + encode(b"\x02\xff") + encode(b"\x05\0"))
    assert request(port, 25, b"\1", 0x9a) == b"\1"


def send(port, packet):
    if isinstance(port, C3Bench):
        return port.send(packet)
    port.write(encode(b"\0" + packet))
    result = frame(port)
    assert result == b"\x06\xf8\1", result.hex()


def receive(port):
    if isinstance(port, C3Bench):
        return port.receive()
    data = frame(port)
    assert data[:1] == b"\0", data.hex()
    meta = frame(port)
    assert len(meta) == 4 and meta[:2] == b"\x06\xf9", meta.hex()
    return data[1:]


def cli(port, text):
    port.write(text.encode() + b"\r")
    end = time.monotonic() + 5
    result = b""
    while time.monotonic() < end:
        result += port.readline()
        if result.endswith(b"\n"):
            return result.decode().strip()
    raise TimeoutError((text, result))


def repeater_profile(port, sf, bw, cr):
    target = f"> 2447.000,{bw/1000:.3f},{sf},{cr}"
    if cli(port, "get radio.active") != target:
        result = cli(port, f"tempradio 2447,{bw/1000},{sf},{cr},30")
        assert result.startswith("OK"), result
        time.sleep(2.15)
        actual = cli(port, "get radio.active")
        assert actual == target, (actual, target)


def discovery(port):
    tag = os.urandom(4)
    send(port, bytes.fromhex("2e008004") + tag + bytes(4))
    reply = receive(port)
    assert len(reply) == 40 and reply[:3] == bytes.fromhex("2e0092") and reply[4:8] == tag
    return reply[8:]


def app(port, command=None, expected=0):
    if command is not None:
        port.write(b"<" + struct.pack("<H", len(command)) + command)
    end = time.monotonic() + 6
    while time.monotonic() < end:
        start = port.read()
        if not start:
            continue
        assert start == b">", start
        size, = struct.unpack("<H", port.read(2))
        data = port.read(size)
        assert len(data) == size and data[0] == expected, (expected, data.hex())
        return data
    raise TimeoutError((command, expected))


def companion_profile(port, sf, bw, cr):
    app(port, b"\x0b" + struct.pack("<IIBB", 2447000, bw, sf, cr))


def companion_exchange(dut, peer, packet):
    send(peer, packet)
    assert app(dut, expected=0x88)[3:] == packet
    assert app(dut, expected=0x84)[3:] == b"\xff" + packet[2:]
    app(dut, b"\x19\0" + packet[2:])
    assert receive(peer) == packet


def routed(public, n):
    # 2-byte path hashes allow 32 hops and the entire 184-byte payload.
    if n == 250:
        body = os.urandom(62 + 184)
        return b"\x3e\x60" + public[:2] + body, b"\x3e\x5f" + body
    assert 7 <= n <= 187
    body = os.urandom(n - 3)
    return b"\x3e\1" + public[:1] + body, b"\x3e\0" + body


def run(dut, peer, role, lengths, kiss_power=18):
    if role == "repeater":
        repeater_profile(dut, 7, 125000, 5)
        configure(peer, 7, 125000, 5, kiss_power)
        time.sleep(.2)
        public = discovery(peer)
        print("Discovery", public.hex())
    if role == "companion":
        app(dut, b"\x16\x03", 13)
        assert len(app(dut, b"\x01" + bytes(7), 5)) >= 36
        # Complete contact sync without downloading or modifying saved contacts.
        app(dut, b"\x04" + bytes.fromhex("ffffffff"), 2)
        app(dut, expected=4)
    for sf in [7, 6, 8]:
        for bw in [125000, 203125, 62500]:
            for cr in range(5, 9):
                print(sf, bw, cr, flush=True)
                configure(peer, sf, bw, cr, kiss_power)
                if role == "repeater":
                    repeater_profile(dut, sf, bw, cr)
                elif role == "companion":
                    companion_profile(dut, sf, bw, cr)
                else:
                    configure(dut, sf, bw, cr, kiss_power)
                for n in lengths:
                    time.sleep(.12)
                    packet = b"\x3e\0" + os.urandom(n-2)
                    print("TX", n, flush=True)
                    if role == "repeater":
                        data, expected = routed(public, n)
                        send(peer, data)
                        reply = receive(peer)
                        # A periodic zero-hop advert can arrive while waiting
                        # for a delayed forward. Match its type and public key.
                        if reply.startswith(b"\x12\0" + public) and len(reply) >= 102:
                            print("Periodic self-advert", len(reply))
                            reply = receive(peer)
                        assert reply == expected
                    elif role == "companion":
                        assert 6 <= n <= 173
                        companion_exchange(dut, peer, packet)
                    else:
                        send(peer, packet)
                        assert receive(dut) == packet
                        time.sleep(.12)
                        send(dut, packet)
                        assert receive(peer) == packet
                    print("OK", n)


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Assertions are required for the radio checks")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=["kiss", "repeater", "companion"])
    parser.add_argument("dut")
    parser.add_argument("peer")
    parser.add_argument("lengths", nargs="*", type=int)
    parser.add_argument("--c3-test-hz", type=int, help="Use a C3 raw test modem at a fixed test frequency")
    parser.add_argument("--kiss-power", type=int, choices=range(21), default=18, metavar="DBM",
                        help="Nominal power for KISS endpoints, 0 to 20 dBm (default 18)")
    args = parser.parse_args()
    lengths = args.lengths or [47, 161]
    bounds = {"kiss": range(2, 256), "repeater": (*range(7, 188), 250),
              "companion": range(6, 174)}
    if not all(n in bounds[args.role] for n in lengths):
        parser.error("Unsupported length for the selected test frame format")
    if os.path.samefile(args.dut, args.peer):
        parser.error("Use two distinct serial ports")
    with serial.Serial(args.dut, 115200, timeout=.08, write_timeout=2) as dut, \
            serial.Serial(args.peer, 115200, timeout=.08, write_timeout=2) as peer:
        if args.c3_test_hz is not None:
            peer = C3Bench(peer, args.c3_test_hz)
            print("C3 bench only, Hz", peer.hz)
        try:
            run(dut, peer, args.role, lengths, args.kiss_power)
        finally:
            if isinstance(peer, C3Bench):
                peer.set(2447000000, 7, 125000, 5)
            else:
                configure(peer, 7, 125000, 5, args.kiss_power)
            if args.role == "kiss":
                configure(dut, 7, 125000, 5, args.kiss_power)
            else:
                {"repeater": repeater_profile, "companion": companion_profile}[args.role](dut, 7, 125000, 5)
