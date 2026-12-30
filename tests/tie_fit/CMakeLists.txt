# tie_fit ztest suite (host, native_sim): LFXO-HFXO tie line fit (step 9a).
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sismo_test_tie_fit LANGUAGES C)

set(SISMO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)

target_include_directories(app PRIVATE ${SISMO_ROOT}/src/timesync)

target_sources(app PRIVATE
    src/test_tie_fit.c
    ${SISMO_ROOT}/src/timesync/tie_fit.c
)
