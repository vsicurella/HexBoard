"""Unit tests for the host-side tuning tool (no hardware needed).

Run with:  python tools/test_hexboard_tuning.py
"""

import math
import struct
import sys
import zlib

from hexboard_tuning import (
    SclError,
    build_upload_messages,
    encode_7bit,
    encode_u32,
    pack_tuning_rec,
    parse_scl,
)

failures = 0


def check(cond, message):
    global failures
    if not cond:
        failures += 1
        print(f"FAIL: {message}")


def expect_error(text, fragment):
    try:
        parse_scl(text)
    except SclError as e:
        check(fragment in str(e).lower(), f"wrong error for {fragment!r}: {e}")
    else:
        check(False, f"expected SclError mentioning {fragment!r}")


# ---- parser: valid files ----
desc, cents = parse_scl("""! meanquar.scl
!
1/4-comma meantone scale
 12
!
 76.04900
 193.15686
 310.26471
 5/4
 503.42157
 579.47057
 696.57843
 25/16
 889.73529
 1006.84314
 1082.89214
 2/1
""")
check(desc == "1/4-comma meantone scale", f"description: {desc!r}")
check(len(cents) == 12, "meantone note count")
check(abs(cents[3] - 1200 * math.log2(5 / 4)) < 1e-9, "ratio 5/4 conversion")
check(abs(cents[-1] - 1200.0) < 1e-9, "2/1 period")

_, bp = parse_scl("Bohlen-Pierce\n1\n3/1\n")
check(abs(bp[0] - 1200 * math.log2(3)) < 1e-9, "3/1 tritave")

_, mixed = parse_scl("! c\nmixed\n2\n100.0 cents comment after token\n2\n")
check(abs(mixed[0] - 100.0) < 1e-9, "token with trailing comment")
check(abs(mixed[1] - 2400 * 0.5) < 1e-6, "bare integer 2 = 1200c")

_, crlf = parse_scl("crlf\r\n2\r\n600.0\r\n1200.0\r\n")
check(len(crlf) == 2, "CRLF handling")

# ---- parser: rejected files ----
expect_error("empty\n0\n", "at least 1")
expect_error("too many\n88\n" + "\n".join(f"{(i + 1) * 10}.0" for i in range(88)) + "\n", "limit")
expect_error("bad ratio\n1\n0/1\n", "positive")
expect_error("not ascending\n2\n700.0\n300.0\n", "not above")
expect_error("garbage\n1\nxyz\n", "unrecognized")
expect_error("short\n", "too short")

# ---- TuningRec packing ----
rec = pack_tuning_rec("12 EDO test", [100.0 * (i + 1) for i in range(12)])
check(len(rec) == 372, f"TuningRec size {len(rec)} != 372")
name, count, factory, flags, pad, step = struct.unpack_from("<16sBbBBf", rec)
check(name.rstrip(b"\0") == b"12 EDO test", "packed name")
check(count == 12 and factory == -1, "count/factoryIndex")
check(flags == 1, "equal-step flag detected")
check(abs(step - 100.0) < 1e-6, "step cents")
table = struct.unpack_from("<87f", rec, 24)
check(abs(table[11] - 1200.0) < 1e-6 and table[12] == 0.0, "cents table layout")

uneq = pack_tuning_rec("uneq", [90.0, 210.0, 1200.0])
check(struct.unpack_from("<16sBbBBf", uneq)[3] == 0, "unequal flag")

# ---- 7-bit encoding ----
raw = bytes(range(256)) * 2
enc = encode_7bit(raw)
check(all(b < 0x80 for b in enc), "7-bit clean")


def decode_7bit(data):  # mirror of the firmware decoder
    out = bytearray()
    idx = 0
    while idx < len(data):
        msbs = data[idx]
        idx += 1
        for bit in range(7):
            if idx >= len(data):
                break
            out.append(data[idx] | (0x80 if (msbs >> bit) & 1 else 0))
            idx += 1
    return bytes(out)


check(decode_7bit(enc) == raw, "8-into-7 round trip")
expected_septets = bytes((0x12345678 >> s) & 0x7F for s in (28, 21, 14, 7, 0))
check(encode_u32(0x12345678) == expected_septets == bytes([0x01, 0x11, 0x51, 0x2C, 0x78]),
      "u32 septets")

# ---- message building ----
msgs = build_upload_messages("Test", rec)
check(len(msgs) == 2 + (372 + 83) // 84, f"message count {len(msgs)}")
check(all(len(m) + 2 <= 128 for m in msgs), "every message fits a 128-byte SysEx buffer")
check(all(b < 0x80 for m in msgs for b in m), "payloads are 7-bit clean")
begin = msgs[0]
check(begin[1] == 0x10 and begin[2] == 0, "begin header")
crc_field = begin[-5:]
crc = 0
for b in crc_field:
    crc = (crc << 7) | b
check(crc == (zlib.crc32(rec) & 0xFFFFFFFF), "CRC field matches zlib.crc32")
payload = bytearray()
for m in msgs[1:-1]:
    payload += decode_7bit(bytes(m[4:]))
check(bytes(payload) == rec, "reassembled payload matches the record")

if failures == 0:
    print("ALL TESTS PASSED")
    sys.exit(0)
print(f"{failures} FAILURES")
sys.exit(1)
