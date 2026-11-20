# ESP-IDF component wrapper for the portable ATK/DL16 protocol layer.
# The sources themselves have no ESP-IDF dependencies (standard C only),
# so the host tests in test/ keep working unchanged.
idf_component_register(
    SRCS "atk_crc.c" "atk_proto.c" "atk_stream.c"
    INCLUDE_DIRS "."
)
