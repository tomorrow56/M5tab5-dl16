#!/bin/sh
# Build and run the host-side protocol tests.
# Regenerates the golden vectors from the reference Python
# implementation first, so the C code is always checked against a
# fresh extraction of atkproto.py behaviour.
set -e
cd "$(dirname "$0")"

python3 gen_vectors.py

gcc -std=c99 -Wall -Wextra -O1 -I.. -I. \
    test_protocol.c ../atk_crc.c ../atk_proto.c ../atk_stream.c \
    -lm -o test_protocol

./test_protocol
