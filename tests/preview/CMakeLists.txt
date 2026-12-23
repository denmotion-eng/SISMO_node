# Preview engine ztest suite (host, native_sim).
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sismo_test_preview LANGUAGES C)

set(SISMO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)

target_include_directories(app PRIVATE
    ${SISMO_ROOT}/src/common
    ${SISMO_ROOT}/src/dsp
    ${SISMO_ROOT}/src/protocol
    ${SISMO_ROOT}/src/preview
)

target_sources(app PRIVATE
    src/test_preview.c
    ${SISMO_ROOT}/src/dsp/dsp_fir_tables.c
    ${SISMO_ROOT}/src/dsp/dsp_decim.c
    ${SISMO_ROOT}/src/dsp/dsp_spectrum.c
    ${SISMO_ROOT}/src/protocol/proto_frame.c
    ${SISMO_ROOT}/src/preview/preview_engine.c
)
