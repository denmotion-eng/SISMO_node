# SISMO node firmware: application build (nRF5340 app core).
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sismo_node LANGUAGES C)

target_sources(app PRIVATE
    src/main.c
)
