# DSP ztest suite (host, native_sim).
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sismo_test_dsp LANGUAGES C)

set(SISMO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)

target_include_directories(app PRIVATE
    ${SISMO_ROOT}/src/dsp
)

target_sources(app PRIVATE
    src/test_dsp.c
    ${SISMO_ROOT}/src/dsp/dsp_fir_tables.c
    ${SISMO_ROOT}/src/dsp/dsp_decim.c
    ${SISMO_ROOT}/src/dsp/dsp_spectrum.c
)
