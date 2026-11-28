# Weft: firmware for Raspberry Pi Pico boards, the host library libweft and Weft Workbench.
#
# A default build makes everything. CMake uses one toolchain per build tree, so the firmware,
# which needs the ARM cross-compiler, is built as a separate project for each board in
# FIRMWARE_BOARDS: this very file, configured with FIRMWARE_BOARD set.
#
# That firmware mode can also be used directly, e.g. as a second CLion profile, so that IDEs
# know how the firmware sources are compiled:
#   cmake -B build-pico2 -DFIRMWARE_BOARD=pico2
cmake_minimum_required(VERSION 3.21)

set(WEFT_VERSION 0.1.0)

# Debian's pico-sdk-source package installs the SDK to /usr/src/pico-sdk
set(PICO_SDK_PATH "$ENV{PICO_SDK_PATH}" CACHE PATH "Location of the Raspberry Pi Pico SDK")
if(NOT PICO_SDK_PATH AND EXISTS /usr/src/pico-sdk)
    set_property(CACHE PICO_SDK_PATH PROPERTY VALUE /usr/src/pico-sdk)
endif()
if(NOT DEFINED PICO_SDK_FETCH_FROM_GIT AND DEFINED ENV{PICO_SDK_FETCH_FROM_GIT})
    set(PICO_SDK_FETCH_FROM_GIT $ENV{PICO_SDK_FETCH_FROM_GIT})
endif()

set(FIRMWARE_BOARD "" CACHE STRING "Only build the firmware, for this Pico board (e.g. pico2)")
if(FIRMWARE_BOARD)
    # the Pico SDK sets up the cross-compiler, so it has to come before project()
    set(PICO_BOARD ${FIRMWARE_BOARD})
    include(firmware/pico_sdk_import.cmake)
    project(WeftFirmware VERSION ${WEFT_VERSION} LANGUAGES C CXX ASM)
    pico_sdk_init()
    add_subdirectory(firmware)
    return()
endif()

project(Weft
    VERSION ${WEFT_VERSION}
    DESCRIPTION "Firmware, host library and tools for Weft I/O boards"
    LANGUAGES C CXX
)

option(FIRMWARE "Build the firmware for the boards in FIRMWARE_BOARDS" ON)
option(GUI "Build Weft Workbench (needs Qt 6)" ON)
option(TESTS "Build the unit tests" ON)
option(SANITIZE "Build the host code with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
set(FIRMWARE_BOARDS "pico;pico2" CACHE STRING "Pico boards to build the firmware for")

if(SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined)
endif()

add_subdirectory(lib)
if(GUI)
    add_subdirectory(app)
endif()
if(TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

if(FIRMWARE)
    if(NOT PICO_SDK_PATH AND NOT PICO_SDK_FETCH_FROM_GIT)
        message(FATAL_ERROR
            "The firmware needs the Raspberry Pi Pico SDK. Set PICO_SDK_PATH, pass -DPICO_SDK_FETCH_FROM_GIT=ON "
            "to download it, or configure with -DFIRMWARE=OFF.")
    endif()

    # Every firmware build runs a build tool of its own, which would otherwise start as many jobs as
    # there are CPU cores, next to the jobs of this build. So they run one after another (in the
    # console pool, which also shows their output) and with a bounded number of jobs.
    set(FIRMWARE_BUILD_JOBS 4 CACHE STRING "Parallel jobs of each firmware build")

    include(ExternalProject)
    foreach(board IN LISTS FIRMWARE_BOARDS)
        ExternalProject_Add(firmware-${board}
            SOURCE_DIR ${PROJECT_SOURCE_DIR}
            PREFIX ${PROJECT_BINARY_DIR}/firmware-${board}
            BINARY_DIR ${PROJECT_BINARY_DIR}/firmware-${board}/build
            CMAKE_ARGS
                -DFIRMWARE_BOARD=${board}
                # images are always optimized, use a firmware-only build (FIRMWARE_BOARD) for debugging
                -DCMAKE_BUILD_TYPE=RelWithDebInfo
                -DPICO_SDK_PATH=${PICO_SDK_PATH}
                -DPICO_SDK_FETCH_FROM_GIT=${PICO_SDK_FETCH_FROM_GIT}
            BUILD_COMMAND ${CMAKE_COMMAND} --build <BINARY_DIR> --parallel ${FIRMWARE_BUILD_JOBS}
            BUILD_ALWAYS ON
            USES_TERMINAL_BUILD ON
            INSTALL_COMMAND ""
        )
    endforeach()
endif()
