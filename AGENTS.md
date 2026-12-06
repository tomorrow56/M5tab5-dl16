# Project verification

- Follow the existing C formatting and keep decoder modules ESP-IDF-independent.
- Local ESP-IDF is `../esp-idf-v5.4.4`; set `IDF_TOOLS_PATH` to the absolute path of `../idf-tools-v5.4.4`, source the IDF `export.sh`, then run `idf.py -C firmware build`.
- `protocol/test/run_tests.sh` regenerates vectors using the sibling `../atk-logic-mcp/atk-logic/atkproto.py`, which may not be installed. To test committed vectors without it, run from `protocol/test`: `cc -std=c99 -Wall -Wextra -Werror -O1 -I.. -I. test_protocol.c ../atk_crc.c ../atk_proto.c ../atk_stream.c -lm -o test_protocol && ./test_protocol`.
- Synthetic decoder tests and successful builds do not establish real-bus or official sample-waveform validation; report those separately.
