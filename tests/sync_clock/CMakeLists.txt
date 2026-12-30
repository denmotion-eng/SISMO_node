# sync_clock ztest suite (host, native_sim): node clock on receiver time (step 9c).
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sismo_test_sync_clock LANGUAGES C)

set(SISMO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)

target_include_directories(app PRIVATE ${SISMO_ROOT}/src/timesync)

target_sources(app PRIVATE
    src/test_sync_clock.c
    ${SISMO_ROOT}/src/timesync/sync_clock.c
)
