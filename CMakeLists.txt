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
    src/health
    src/transport/usb
    src/transport/ble
    src/security
    src/preview
    src/dfu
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
    src/sampling/samp_check.c
    src/sampling/ts_capture.c
    src/log/log_flash_zephyr.c
    src/recorder/recorder.c
    src/timesync/timebase.c
    src/timesync/sync_clock.c
    src/timesync/anchor.c
    src/timesync/tie_fit.c
    src/timesync/anchor_ring.c
    src/health/temp_sensor.c
    src/protocol/proto_service.c
    src/transport/usb/usb_transport.c
    src/transport/usb/usb_device.c
    src/transport/ble/ble_transport.c
    src/transport/ble/ble_security.c
    src/security/pair_window.c
    src/dfu/dfu_smp.c
    src/preview/preview_engine.c
    src/preview/preview.c
    src/bench_shell.c
    # ADXL313: driver core + Zephyr port only. adxl313_port_xspi.* and
    # main_probe.* are Vitis references and are not built.
    lib/adxl313/adxl313.c
    lib/adxl313/adxl313_port_zephyr.c
)

target_sources_ifdef(CONFIG_SISMO_CPU_CLOCK_128MHZ app PRIVATE
    src/common/cpu_clock.c)

# Bench sync pulse input (step 9d, TS-6), pulse.conf only.
target_sources_ifdef(CONFIG_SISMO_SYNC_PULSE app PRIVATE
    src/timesync/pulse_in.c)

# SISMO copy of the USB CDC ACM class (Apache-2.0, from Zephyr); it uses the
# stack's private usbd_msg.h like the upstream class does.
if(CONFIG_SISMO_CDC_ACM)
    target_sources(app PRIVATE src/transport/usb/sismo_cdc_acm.c)
    target_include_directories(app PRIVATE
        ${ZEPHYR_BASE}/subsys/usb/device_next)
endif()
