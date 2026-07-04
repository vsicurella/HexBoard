#!/usr/bin/env python3
"""Upload tuning tables to a HexBoard over MIDI SysEx.

The HexBoard (vitos-mods branch) accepts serialized tuning tables into
its user tuning library; all Scala (.scl) parsing happens here on the
host. See docs/delegated-control.md for the protocol.

Usage:
    python hexboard_tuning.py upload myscale.scl [--name "My Scale"] [--port PORT]
    python hexboard_tuning.py list [--port PORT]
    python hexboard_tuning.py delete "My Scale" [--port PORT]

Requires: pip install mido python-rtmidi   (only for device commands;
parsing and packing run standalone, which is what the unit tests use).
"""

import argparse
import math
import struct
import sys
import time
import zlib

MANUFACTURER_ID = 0x7D
SYSEX_XFER_BEGIN = 0x10
SYSEX_XFER_DATA = 0x11
SYSEX_XFER_END = 0x12
SYSEX_LIB_LIST = 0x13
SYSEX_LIB_DELETE = 0x14
SYSEX_XFER_ACK = 0x15

XFER_ERRORS = {
    0: "OK",
    1: "refused in delegated mode",
    2: "bad transfer state",
    3: "unknown entry type",
    4: "bad name",
    5: "bad size",
    6: "sequence mismatch",
    7: "CRC mismatch",
    8: "validation failed (bad table or more than 87 notes)",
    9: "library is full",
    10: "filesystem error",
}

MAX_SCALE_DIVISIONS = 87
NAME_MAX = 14
NAME_FIELD_LEN = 16
CHUNK_RAW_BYTES = 84  # 12 groups of 7 raw bytes -> 96 septets on the wire


class SclError(ValueError):
    pass


def parse_scl(text):
    """Parse Scala .scl text -> (description, [cents...]).

    The returned list holds degrees 1..N (the implicit 1/1 is not
    included); the last entry is the period.
    """
    lines = [ln.rstrip("\r\n") for ln in text.splitlines()]
    body = [ln for ln in lines if not ln.startswith("!")]
    if len(body) < 2:
        raise SclError("file too short: missing description or note count")
    description = body[0].strip()
    try:
        count = int(body[1].split()[0])
    except (IndexError, ValueError):
        raise SclError(f"bad note count line: {body[1]!r}")
    if count < 1:
        raise SclError("a scale needs at least 1 note to drive a keyboard")
    if count > MAX_SCALE_DIVISIONS:
        raise SclError(f"{count} notes exceeds the HexBoard limit of {MAX_SCALE_DIVISIONS}")
    pitch_lines = body[2:]
    if len(pitch_lines) < count:
        raise SclError(f"expected {count} pitch lines, found {len(pitch_lines)}")
    cents = []
    for ln in pitch_lines[:count]:
        tokens = ln.split()
        if not tokens:
            raise SclError("empty pitch line")
        cents.append(_parse_pitch_token(tokens[0]))
    prev = 0.0
    for i, c in enumerate(cents):
        if not c > prev:
            raise SclError(f"degree {i + 1} ({c:.3f}c) is not above the previous degree")
        prev = c
    return description, cents


def _parse_pitch_token(token):
    if "." in token:  # cents value
        try:
            return float(token)
        except ValueError:
            raise SclError(f"bad cents value: {token!r}")
    if "/" in token:  # ratio n/d
        num_s, _, den_s = token.partition("/")
        try:
            num, den = int(num_s), int(den_s)
        except ValueError:
            raise SclError(f"bad ratio: {token!r}")
        if num <= 0 or den <= 0:
            raise SclError(f"ratio must be positive: {token!r}")
        return 1200.0 * math.log2(num / den)
    try:  # bare integer = ratio n/1
        num = int(token)
    except ValueError:
        raise SclError(f"unrecognized pitch value: {token!r}")
    if num <= 0:
        raise SclError(f"ratio must be positive: {token!r}")
    return 1200.0 * math.log2(num)


def pack_tuning_rec(name, cents):
    """Serialize a TuningRec exactly as the firmware lays it out (372 bytes)."""
    count = len(cents)
    if not 1 <= count <= MAX_SCALE_DIVISIONS:
        raise SclError(f"note count {count} out of range")
    name_bytes = name.encode("ascii", errors="replace")[: NAME_FIELD_LEN - 1]
    table = list(cents) + [0.0] * (MAX_SCALE_DIVISIONS - count)
    period = cents[-1]
    step = period / count
    is_equal = all(abs(c - step * (i + 1)) < 1e-4 for i, c in enumerate(cents))
    return struct.pack(
        "<16sBbBBf87f",
        name_bytes,
        count,
        -1,  # factoryIndex: uploaded tables are never factory references
        1 if is_equal else 0,
        0,
        step,
        *table,
    )


def encode_7bit(raw):
    """Standard 8-into-7 packing: 1 MSB septet then 7 low-7-bit bytes."""
    out = []
    for group_start in range(0, len(raw), 7):
        group = raw[group_start : group_start + 7]
        msbs = 0
        for bit, b in enumerate(group):
            if b & 0x80:
                msbs |= 1 << bit
        out.append(msbs)
        out.extend(b & 0x7F for b in group)
    return bytes(out)


def encode_u32(value):
    """32-bit value as 5 septets, MSB first."""
    return bytes((value >> shift) & 0x7F for shift in (28, 21, 14, 7, 0))


def build_upload_messages(name, rec):
    """All SysEx payloads (without F0/F7) for one upload, in order."""
    crc = zlib.crc32(rec) & 0xFFFFFFFF
    name_bytes = name.encode("ascii", errors="replace")[:NAME_MAX]
    begin = bytes([MANUFACTURER_ID, SYSEX_XFER_BEGIN, 0, len(name_bytes)])
    begin += bytes(b & 0x7F for b in name_bytes)
    begin += encode_u32(len(rec)) + encode_u32(crc)
    messages = [begin]
    seq = 0
    for start in range(0, len(rec), CHUNK_RAW_BYTES):
        chunk = rec[start : start + CHUNK_RAW_BYTES]
        data = bytes([MANUFACTURER_ID, SYSEX_XFER_DATA, (seq >> 7) & 0x7F, seq & 0x7F])
        data += encode_7bit(chunk)
        messages.append(data)
        seq += 1
    messages.append(bytes([MANUFACTURER_ID, SYSEX_XFER_END]))
    return messages


# ---------------------------------------------------------------- MIDI I/O


def open_ports(port_hint):
    import mido

    names = mido.get_output_names()
    matches = [n for n in names if (port_hint or "hexboard") .lower() in n.lower()]
    if not matches and port_hint:
        matches = [n for n in names if port_hint.lower() in n.lower()]
    if not matches:
        sys.exit(f"No MIDI port matching {port_hint or 'hexboard'!r}. Available: {names}")
    out_name = matches[0]
    in_matches = [n for n in mido.get_input_names() if out_name.split()[0].lower() in n.lower()]
    if not in_matches:
        sys.exit(f"No matching MIDI input port for {out_name!r}.")
    return mido.open_output(out_name), mido.open_input(in_matches[0])


def wait_for_ack(inport, for_command, timeout=2.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        for msg in inport.iter_pending():
            if msg.type != "sysex":
                continue
            d = bytes(msg.data)
            if len(d) >= 6 and d[0] == MANUFACTURER_ID and d[1] == SYSEX_XFER_ACK and d[2] == for_command:
                seq = (d[3] << 7) | d[4]
                return seq, d[5]
        time.sleep(0.002)
    raise TimeoutError(f"no ACK for command 0x{for_command:02X}")


def send_expect_ok(outport, inport, payload, retries=2):
    import mido

    command = payload[1]
    for attempt in range(retries + 1):
        outport.send(mido.Message("sysex", data=payload))
        seq, status = wait_for_ack(inport, command)
        if status == 0:
            return
        if status == 6 and attempt < retries:  # sequence NACK: retransmit
            continue
        sys.exit(f"Device refused command 0x{command:02X}: {XFER_ERRORS.get(status, status)}")
    sys.exit(f"Command 0x{command:02X} failed after retries.")


def cmd_upload(args):
    text = open(args.file, encoding="utf-8", errors="replace").read()
    description, cents = parse_scl(text)
    name = (args.name or description or args.file).strip()[:NAME_MAX]
    if not name:
        name = "Uploaded"
    rec = pack_tuning_rec(name, cents)
    messages = build_upload_messages(name, rec)
    print(f"Uploading {len(cents)}-note tuning {name!r} "
          f"(period {cents[-1]:.3f}c, {len(messages) - 2} data chunks)...")
    outport, inport = open_ports(args.port)
    with outport, inport:
        for payload in messages:
            send_expect_ok(outport, inport, payload)
    print("Committed to the HexBoard tuning library.")


def cmd_list(args):
    import mido

    outport, inport = open_ports(args.port)
    with outport, inport:
        outport.send(mido.Message("sysex", data=bytes([MANUFACTURER_ID, SYSEX_LIB_LIST, 0])))
        deadline = time.time() + 2.0
        entries = []
        while time.time() < deadline:
            for msg in inport.iter_pending():
                if msg.type != "sysex":
                    continue
                d = bytes(msg.data)
                if len(d) >= 3 and d[0] == MANUFACTURER_ID and d[1] == SYSEX_LIB_LIST:
                    if d[2] == 0x7F:  # terminator
                        for idx, name in entries:
                            print(f"{idx:3d}: {name}")
                        if not entries:
                            print("(tuning library is empty)")
                        return
                    name = bytes(d[4 : 4 + d[3]]).decode("ascii", errors="replace")
                    entries.append((d[2], name))
            time.sleep(0.002)
        sys.exit("Timed out waiting for the library list.")


def cmd_delete(args):
    import mido

    name_bytes = args.name.encode("ascii", errors="replace")[:NAME_MAX]
    payload = bytes([MANUFACTURER_ID, SYSEX_LIB_DELETE, 0, len(name_bytes)]) + bytes(
        b & 0x7F for b in name_bytes
    )
    outport, inport = open_ports(args.port)
    with outport, inport:
        outport.send(mido.Message("sysex", data=payload))
        _, status = wait_for_ack(inport, SYSEX_LIB_DELETE)
    if status == 0:
        print(f"Deleted {args.name!r}.")
    else:
        sys.exit(f"Delete failed: {XFER_ERRORS.get(status, status)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", help="substring of the MIDI port name (default: hexboard)")
    sub = parser.add_subparsers(dest="command", required=True)
    p_upload = sub.add_parser("upload", help="parse a .scl file and upload it")
    p_upload.add_argument("file")
    p_upload.add_argument("--name", help="library name (default: the .scl description)")
    p_upload.set_defaults(func=cmd_upload)
    p_list = sub.add_parser("list", help="list the tuning library")
    p_list.set_defaults(func=cmd_list)
    p_delete = sub.add_parser("delete", help="delete a library entry by name")
    p_delete.add_argument("name")
    p_delete.set_defaults(func=cmd_delete)
    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
