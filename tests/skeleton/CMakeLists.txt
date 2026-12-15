# Skeleton ztest suite: proves the host test toolchain works.
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sismo_test_skeleton LANGUAGES C)

target_sources(app PRIVATE src/test_skeleton.c)
