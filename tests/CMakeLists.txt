# Unit tests for the protocol codec.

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
