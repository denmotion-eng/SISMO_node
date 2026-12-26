# sampling ztest suite (host, native_sim): drain time check (lost samples,
# time step back).
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sismo_test_sampling LANGUAGES C)

set(SISMO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)

target_include_directories(app PRIVATE ${SISMO_ROOT}/src/sampling)

target_sources(app PRIVATE
    src/test_samp_check.c
    ${SISMO_ROOT}/src/sampling/samp_check.c
)
