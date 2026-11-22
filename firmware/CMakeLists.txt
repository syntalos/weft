cmake_minimum_required(VERSION 3.13)

# Select the target board before including the SDK, e.g.:
#   cmake -B build-pico  -DPICO_BOARD=pico
#   cmake -B build-pico2 -DPICO_BOARD=pico2
include(pico_sdk_import.cmake)
project(SyntalosWeft C CXX ASM)

pico_sdk_init()

set(WEFT_VERSION_MAJOR 0)
set(WEFT_VERSION_MINOR 1)
set(WEFT_VERSION_PATCH 0)
set(WEFT_VERSION "${WEFT_VERSION_MAJOR}.${WEFT_VERSION_MINOR}.${WEFT_VERSION_PATCH}")

set(WEFT_TARGET syntalos-weft)
add_executable(${WEFT_TARGET}
    src/main.c
    src/usb-descriptors.c
    src/usb-link.c
    src/usb-reset-iface.c
    src/pins.c
    src/outputs.c
    src/adc-stream.c
    protocol/weft-frame.c
)

target_include_directories(${WEFT_TARGET} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/src
    ${CMAKE_CURRENT_LIST_DIR}/protocol
)

target_compile_definitions(${WEFT_TARGET} PRIVATE
    WEFT_FW_VERSION_MAJOR=${WEFT_VERSION_MAJOR}
    WEFT_FW_VERSION_MINOR=${WEFT_VERSION_MINOR}
    WEFT_FW_VERSION_PATCH=${WEFT_VERSION_PATCH}
    # more headroom for the frame scratch buffers
    PICO_STACK_SIZE=0x1000
    # the default alarm pool also holds one pending debounce re-check per input pin
    PICO_TIME_DEFAULT_ALARM_POOL_MAX_TIMERS=64
)

target_compile_options(${WEFT_TARGET} PRIVATE -Wall -Wextra)

target_link_libraries(${WEFT_TARGET}
    pico_stdlib
    pico_unique_id
    pico_bootrom
    pico_usb_reset_interface_headers
    tinyusb_device
    hardware_adc
    hardware_dma
    hardware_pwm
    hardware_timer
    hardware_gpio
    hardware_clocks
    hardware_irq
    hardware_watchdog
)

# keep the SDK's stdio off USB (we drive TinyUSB ourselves) and off the UART
pico_enable_stdio_usb(${WEFT_TARGET} 0)
pico_enable_stdio_uart(${WEFT_TARGET} 0)

# create map/bin/hex/uf2 files
pico_add_extra_outputs(${WEFT_TARGET})

# metadata (visible via `picotool info`)
pico_set_program_name(${WEFT_TARGET} "Syntalos Weft TRX")
pico_set_program_description(${WEFT_TARGET} "Timestamped low-latency digital/analog I/O for Syntalos")
pico_set_program_version(${WEFT_TARGET} "${WEFT_VERSION}")
pico_set_program_url(${WEFT_TARGET} "https://github.com/syntalos/weft")
