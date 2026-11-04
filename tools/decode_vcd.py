#!/usr/bin/env python3
"""Independent decoder for the simulator's VCD captures.

Shares no code with the C side: its own VCD parser, its own ideal rising-edge sampler,
its own CRC-16/CCITT-FALSE and its own sync hunt. It decodes every frame on the wire,
compares them byte for byte with what the transmitter sent, and counts I2C STARTs and
STOPs (SDA changing while SCL is high).

usage: decode_vcd.py [--negative] capture.vcd sent.json
  --negative  expect the capture to break the I2C rules (STARTs > 0); exit 0 if so.
"""
import json
import sys

SYNC = 0xB5C3
MAX_PAYLOAD = 32


def crc16(data):
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


assert crc16(b"123456789") == 0x29B1


def parse_vcd(path):
    """Yields (time_in_timescale_units, {name: value}) for each timestamp."""
    ids, names = {}, {}
    cur = {}
    t = None
    with open(path) as f:
        header = True
        for line in f:
            line = line.strip()
            if not line:
                continue
            if header:
                if line.startswith("$var"):
                    parts = line.split()
                    ids[parts[3]] = parts[4]
                elif line.startswith("$enddefinitions"):
                    header = False
                continue
            if line.startswith("#"):
                if t is not None:
                    yield t, cur
                    cur = {}
                t = int(line[1:])
            elif line[0] in "01":
                cur[ids[line[1:]]] = int(line[0])
    if t is not None:
        yield t, cur
    names.update(ids)


def decode(path, idle_timeout_ns, timescale_ns=10):
    scl = sda = 1
    starts = stops = 0
    frames = []
    state, hunt, hunt_bits = "hunt", 0, 0
    cur = nbits = 0
    body = []
    need = 0
    last_edge = None
    for t, ch in parse_vcd(path):
        new_scl = ch.get("scl", scl)
        new_sda = ch.get("sda", sda)
        if scl == 1 and new_scl == 1 and new_sda != sda:
            if new_sda == 0:
                starts += 1
            else:
                stops += 1
        rising = scl == 0 and new_scl == 1
        scl, sda = new_scl, new_sda
        if not rising:
            continue
        now = t * timescale_ns
        if last_edge is not None and now - last_edge > idle_timeout_ns:
            state, hunt, hunt_bits = "hunt", 0, 0
        last_edge = now
        bit = sda
        if state == "hunt":
            hunt = ((hunt << 1) | bit) & 0xFFFF
            hunt_bits = min(hunt_bits + 1, 16)
            if hunt_bits == 16 and hunt == SYNC:
                state, cur, nbits, body = "len", 0, 0, []
            continue
        cur = (cur << 1) | bit
        nbits += 1
        if nbits < 8:
            continue
        byte, cur, nbits = cur, 0, 0
        if state == "len":
            if byte == 0 or byte > MAX_PAYLOAD:
                state, hunt, hunt_bits = "hunt", 0, 0
                continue
            body, need, state = [byte], 1 + byte + 2, "body"
            continue
        body.append(byte)
        if len(body) < need:
            continue
        n = body[0]
        want = (body[1 + n] << 8) | body[2 + n]
        if crc16(bytes(body[: 1 + n])) == want:
            frames.append(bytes([0xB5, 0xC3] + body).hex())
        state, hunt, hunt_bits = "hunt", 0, 0
    return frames, starts, stops


def main():
    args = sys.argv[1:]
    negative = False
    if args and args[0] == "--negative":
        negative, args = True, args[1:]
    vcd, sent_path = args
    sent = json.load(open(sent_path))
    frames, starts, stops = decode(vcd, sent["idle_timeout_ns"])
    want = sent["frames"]
    matched = sum(1 for a, b in zip(frames, want) if a == b)
    exact = frames == want
    print(f"{vcd}: decoded {len(frames)} valid frames, sent {len(want)}, "
          f"in-order byte-exact matches {matched}, all exact: {exact}")
    print(f"  I2C STARTs {starts}, STOPs {stops}")
    if negative:
        # The bystander gate is what this tool checks independently. An ideal sampler that
        # reads SDA exactly at each rising edge can still recover the data, because the
        # broken writes land after the edge; the C receiver, which samples after a real
        # interrupt latency, is the one that loses frames.
        red = starts > 0
        print(f"  ideal-sampler decode exact: {exact} (information, not a gate)")
        print(f"  negative control red (STARTs > 0): {'PASS' if red else 'FAIL'}")
        return 0 if red else 1
    ok = exact and starts == 0 and stops == len(want)
    print(f"  G1 (Python decoder) and G2: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
