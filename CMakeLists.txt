# SISMO node firmware: application build (nRF5340 app core).
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sismo_node LANGUAGES C)

target_include_directories(app PRIVATE
    src/common
    src/log
    src/protocol
)

target_sources(app PRIVATE
    src/main.c
    src/log/log_format.c
    src/log/log_index.c
    src/log/log_store.c
    src/protocol/proto_frame.c
    src/protocol/proto_cmd.c
)
