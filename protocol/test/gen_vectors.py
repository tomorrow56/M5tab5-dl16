# -*- coding: utf-8 -*-
"""Golden-vector generator for the C protocol-layer tests.

Imports the reference Python implementation (atkproto.py) and emits:
  vectors/*.bin  - inputs and expected outputs
  vectors.h      - expected scalar values (CRC results, offsets, counts)

Run: python3 gen_vectors.py   (standard library only; atkproto imports
usb lazily inside functions, so no pyusb is needed here.)
"""
import os
import random
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REF = os.path.join(HERE, "..", "..", "..", "atk-logic-mcp", "atk-logic")
sys.path.insert(0, REF)
import atkproto as P  # noqa: E402

VEC = os.path.join(HERE, "vectors")
os.makedirs(VEC, exist_ok=True)

scalars = {}


def wbin(name, data):
    with open(os.path.join(VEC, name), "wb") as f:
        f.write(bytes(data))


def mkframe(order, payload):
    return (b"\x0a" + bytes([order]) + len(payload).to_bytes(2, "little")
            + payload + b"\x00\x0b")


# ---------------------------------------------------------------- CRC
wbin("crc_in_1.bin", b"ATK-LOGIC-ANALYZER")
wbin("crc_in_2.bin", bytes(range(256)))
random.seed(42)
wbin("crc_in_3.bin", bytes(random.randrange(256) for _ in range(1024)))
for name, key in (("crc_in_1.bin", "CRC_EXP_1"), ("crc_in_2.bin", "CRC_EXP_2"),
                  ("crc_in_3.bin", "CRC_EXP_3")):
    with open(os.path.join(VEC, name), "rb") as f:
        scalars[key] = P.crc32(f.read())
scalars["CRC_EXP_EMPTY"] = P.crc32(b"")

# ------------------------------------------------- 0x11 config frames
cfg1 = P.parameter_setting_data(25, 1000000, 1.5)          # buffer, 25 MHz
wbin("cfg_data_1.bin", cfg1)
wbin("cfg_frame_1.bin", P.framed_cmd(P.CMD_PARAM_SETTING, cfg1))
# buffer + RLE, negative threshold -2.5 V, explicit trigger depth
cfg2 = P.parameter_setting_data(1, 8000, -2.5, trigger_depth=1234, rle=True)
wbin("cfg_data_2.bin", cfg2)
# non-buffer, no RLE, 200 MHz top rate
cfg3 = P.parameter_setting_data(200, 400000, 3.3, buffer_mode=False)
wbin("cfg_data_3.bin", cfg3)

# ------------------------------------------------- 0x12 trigger frame
trig1 = P.trigger_bytes({0: "R", 3: "F", 15: "X"}, immediate=True)
wbin("trig_data_1.bin", trig1)
wbin("trig_frame_1.bin", P.framed_cmd(P.CMD_SIMPLE_TRIGGER, trig1))
trig2 = P.trigger_bytes({1: "1", 2: "0"}, immediate=False)
wbin("trig_data_2.bin", trig2)

# ------------------------------------------------- 0x17 PWM payloads
def pwm_data(hz, duty_pct, index=0):
    maxhz = int(round(200000000 / hz))
    cnt = int(round(maxhz * max(0, min(100, duty_pct)) / 100.0))
    head = 0x11 if index == 0 else 0x21
    return bytes([head]) + maxhz.to_bytes(4, "little") + cnt.to_bytes(4, "little")


pwm1 = pwm_data(1000, 50)
wbin("pwm_data_1.bin", pwm1)
wbin("pwm_frame_1.bin", P.framed_cmd(P.CMD_PWM, pwm1))
wbin("pwm_data_2.bin", pwm_data(440, 33.3, index=1))

# ------------------------------------------------- raw command (wake)
wbin("raw_wake.bin", P.raw_cmd(0x0A, 0x87, 0x01))

# ------------------------------------------------- interleave
random.seed(1234)
il_in = bytes(random.randrange(256) for _ in range(4096))
il_out = P.interleave(il_in)
assert P.deinterleave(il_out) == il_in
wbin("il_in_1.bin", il_in)
wbin("il_out_1.bin", il_out)

# ------------------------------------------------- RLE
blob300 = bytes([0xFF]) * 300
rle_cases = [
    ("rle_pay_1.bin", "rle_exp_1.bin",
     bytes([3, 0]) + P.encode_rle(bytes([0x00] * 10 + [0xFF] * 5 + [0xAA]))),
    ("rle_pay_2.bin", "rle_exp_2.bin", bytes([0, 0, 5, 0xFF, 0x77])),   # odd tail
    ("rle_pay_3.bin", "rle_exp_3.bin", bytes([0, 0, 0, 0xFF, 2, 0x01])),  # count=0
    ("rle_pay_4.bin", "rle_exp_4.bin", bytes([0, 0]) + P.encode_rle(blob300)),
]
for pay_name, exp_name, pay in rle_cases:
    wbin(pay_name, pay)
    wbin(exp_name, P.decode_rle(pay))

# ------------------------------------------------- response stream
ch0_data = bytes(range(32))
ch1_data = bytes(range(16))
info_payload = (b"\xff\x00" + (100008).to_bytes(5, "little")
                + (2501).to_bytes(5, "little") * 16 + b"\x00")
assert len(info_payload) == 88
stream = bytearray()
stream += mkframe(1, bytes([0, 0x00]) + ch0_data)
stream += mkframe(5, b"\x10\x00")
stream += mkframe(1, bytes([1, 0x00]) + ch1_data)
stream += mkframe(3, info_payload)
stream += mkframe(4, b"\xff\x00\x11\x03")
stream += mkframe(6, b"")
stream = bytes(stream)

# Cross-check expectations with the reference incremental parser.
fs = P.FrameStream()
fs.feed(stream)
assert dict(fs.orders) == {1: 2, 5: 1, 3: 1, 4: 1, 6: 1}, dict(fs.orders)
assert bytes(fs.chan[0]) == ch0_data and bytes(fs.chan[1]) == ch1_data
assert fs.trig_offset == 100008
wbin("stream_1.bin", stream)
wbin("stream_ch0_exp.bin", ch0_data)
wbin("stream_ch1_exp.bin", ch1_data)
scalars["STREAM_TRIG_OFFSET"] = 100008
scalars["STREAM_INFO_AMOUNT"] = 2501

# Same stream, padded to 2048 and interleaved (one USB record).
padded = stream + b"\x00" * (2048 - len(stream) % 2048)
wbin("stream_1_il.bin", P.interleave(padded))

# Short record (< 2048): ack + complete only, parsed raw.
short = mkframe(4, b"\xff\x00\x11\x03") + mkframe(6, b"")
assert len(short) < 2048
wbin("stream_short.bin", short)

# RLE stream: one order-1 frame (ch2) + order-6.
rle_blob = b"\xff" * 64 + b"\x00" * 64
rle_stream = (mkframe(1, bytes([2, 0]) + P.encode_rle(rle_blob))
              + mkframe(6, b""))
fs2 = P.FrameStream(rle=True)
fs2.feed(rle_stream)
assert bytes(fs2.chan[2]) == rle_blob
wbin("stream_rle.bin", rle_stream)
wbin("stream_rle_ch_exp.bin", rle_blob)
scalars["STREAM_RLE_PAIRS"] = fs2.rle_pairs
scalars["STREAM_RLE_WIRE"] = fs2.raw_bytes

# ------------------------------------------------- vectors.h
with open(os.path.join(HERE, "vectors.h"), "w") as f:
    f.write("/* Generated by gen_vectors.py - do not edit. */\n")
    f.write("#ifndef TEST_VECTORS_H\n#define TEST_VECTORS_H\n\n")
    f.write("#include <stdint.h>\n\n")
    for k in sorted(scalars):
        v = scalars[k]
        f.write("#define %s %s\n" % (k, ("0x%08Xu" % v) if k.startswith("CRC") else v))
    f.write("\n#endif\n")

print("vectors written to %s" % VEC)
print("scalars: %s" % scalars)
