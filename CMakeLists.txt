# SISMO node firmware: application build (nRF5340 app core).
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sismo_node LANGUAGES C)

target_include_directories(app PRIVATE
    src/common
    src/log
    src/protocol
    src/dsp
    src/sampling
    src/recorder
    src/timesync
    lib/adxl313
)

target_sources(app PRIVATE
    src/main.c
    src/log/log_format.c
    src/log/log_index.c
    src/log/log_store.c
    src/protocol/proto_frame.c
    src/protocol/proto_cmd.c
    src/dsp/dsp_fir_tables.c
    src/dsp/dsp_decim.c
    src/dsp/dsp_spectrum.c
    src/sampling/sampling.c
    src/sampling/ts_capture.c
    src/log/log_flash_zephyr.c
    src/recorder/recorder.c
    src/timesync/timebase.c
    src/bench_shell.c
    # ADXL313: driver core + Zephyr port only. adxl313_port_xspi.* and
    # main_probe.* are Vitis references and are not built.
    lib/adxl313/adxl313.c
    lib/adxl313/adxl313_port_zephyr.c
)
