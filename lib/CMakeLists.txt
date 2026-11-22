# libweft: talks to Weft boards from a host computer.
#
# Usable from the top-level project, standalone (cmake -S lib), or from other CMake projects
# via add_subdirectory(). Programs link against weft::weft.
cmake_minimum_required(VERSION 3.21)
project(libweft VERSION 0.1.0 LANGUAGES C CXX)

set(WEFT_PROTOCOL_DIR ${CMAKE_CURRENT_LIST_DIR}/../protocol)

add_library(weft STATIC
    src/board.cpp
    src/clockfilter.cpp
    src/messages.cpp
    src/session.cpp
    src/types.cpp
    ${WEFT_PROTOCOL_DIR}/weft-frame.c
)
if(NOT WIN32)
    target_sources(weft PRIVATE src/serialport-posix.cpp)
endif()
add_library(weft::weft ALIAS weft)

target_include_directories(weft
    PUBLIC ${CMAKE_CURRENT_LIST_DIR}/include
    PRIVATE ${WEFT_PROTOCOL_DIR}
)
target_compile_features(weft PUBLIC cxx_std_23)
set_target_properties(weft PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED ON
    # programs may link the library into shared objects, like Syntalos modules
    POSITION_INDEPENDENT_CODE ON
)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(weft PRIVATE -Wall -Wextra)
endif()
