# pair_window ztest suite (host, native_sim): BLE pairing window (step 10a).
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sismo_test_pair_window LANGUAGES C)

set(SISMO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)

target_include_directories(app PRIVATE ${SISMO_ROOT}/src/security)

target_sources(app PRIVATE
    src/test_pair_window.c
    ${SISMO_ROOT}/src/security/pair_window.c
)
