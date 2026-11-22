# Unit tests: the protocol codec (plain C) and the host library (Catch2), against a simulated board.

add_executable(test-protocol
    test-protocol.c
    ../protocol/weft-frame.c
)
target_include_directories(test-protocol PRIVATE ../protocol)
set_target_properties(test-protocol PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test-protocol PRIVATE -Wall -Wextra)
endif()
add_test(NAME protocol COMMAND test-protocol)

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
# the simulated board speaks the protocol with the C codec, like the firmware does
target_include_directories(test-lib PRIVATE ../protocol)
target_link_libraries(test-lib PRIVATE weft::weft Catch2::Catch2WithMain)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test-lib PRIVATE -Wall -Wextra)
endif()
add_test(NAME lib COMMAND test-lib)
