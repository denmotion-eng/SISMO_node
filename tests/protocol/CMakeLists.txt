# protocol ztest suite (host, native_sim).
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sismo_test_protocol LANGUAGES C)

set(SISMO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)

target_include_directories(app PRIVATE
    ${SISMO_ROOT}/src/common
    ${SISMO_ROOT}/src/log
    ${SISMO_ROOT}/src/protocol
    ${SISMO_ROOT}/src/dsp
    ${SISMO_ROOT}/tests/common
)

target_sources(app PRIVATE
    src/test_protocol.c
    ${SISMO_ROOT}/tests/common/flash_fake.c
    ${SISMO_ROOT}/src/log/log_format.c
    ${SISMO_ROOT}/src/log/log_index.c
    ${SISMO_ROOT}/src/log/log_store.c
    ${SISMO_ROOT}/src/protocol/proto_frame.c
    ${SISMO_ROOT}/src/protocol/proto_cmd.c
)
