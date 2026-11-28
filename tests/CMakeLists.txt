#
# Unit tests for the protocol codec and the firmware's ADC and PWM timing,
# and for the host library against a simulated board (Catch2)
#

add_executable(test-protocol test-protocol.c)
target_link_libraries(test-protocol PRIVATE weft-protocol)
set_target_properties(test-protocol PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON)
add_test(NAME protocol COMMAND test-protocol)

# weft-adc.h and weft-pwm.h are firmware code, but free of SDK dependencies
foreach(kind adc pwm)
    add_executable(test-${kind}-timing test-${kind}-timing.c)
    target_include_directories(test-${kind}-timing PRIVATE ../firmware/src)
    set_target_properties(test-${kind}-timing PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON)
    add_test(NAME ${kind}-timing COMMAND test-${kind}-timing)
endforeach()

find_package(Catch2 3 QUIET)
if(NOT Catch2_FOUND)
    message(STATUS "Catch2 3 was not found, the library tests will not be built")
    return()
endif()

add_executable(test-lib
    lib/fakeboard.cpp
    lib/test-board.cpp
    lib/test-clockfilter.cpp
    lib/test-session.cpp
    lib/test-types.cpp
)
# lib/src has the library internals the tests use (e.g. setHostClock(), ClockFilter), and firmware/src has
# weft-adc.h and weft-pwm.h, so the simulated board picks ADC and PWM timing like the firmware
target_include_directories(test-lib PRIVATE ../lib/src ../firmware/src)
target_link_libraries(test-lib PRIVATE weft::weft weft-protocol Catch2::Catch2WithMain)
add_test(NAME lib COMMAND test-lib)
