cmake_minimum_required(VERSION 3.16)

# The Phase 1 protocol layer lives next to this project and is used
# as an ESP-IDF component via its own CMakeLists.txt.
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../protocol")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(tab5_dl16)
