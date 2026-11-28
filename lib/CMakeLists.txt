# libweft: talks to Weft boards from a host computer.
#
# Usable from the top-level project, standalone (cmake -S lib), or from other CMake projects
# via add_subdirectory(). Programs link against weft::weft.
# Keep the source list in sync with meson.build.
cmake_minimum_required(VERSION 3.21)
if(DEFINED WEFT_VERSION)
    project(libweft VERSION ${WEFT_VERSION} LANGUAGES C CXX)
else()
    project(libweft LANGUAGES C CXX)
endif()

# the protocol codec, also used by the tests
add_library(weft-protocol OBJECT ${CMAKE_CURRENT_LIST_DIR}/../protocol/weft-frame.c)
target_include_directories(weft-protocol PUBLIC ${CMAKE_CURRENT_LIST_DIR}/../protocol)
set_target_properties(weft-protocol PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED ON
    POSITION_INDEPENDENT_CODE ON
)

add_library(weft STATIC
    src/board.cpp
    src/clockfilter.cpp
    src/messages.cpp
    src/session.cpp
    src/types.cpp
)
if(NOT WIN32)
    target_sources(weft PRIVATE src/serialport-posix.cpp)
endif()
add_library(weft::weft ALIAS weft)

target_include_directories(weft PUBLIC ${CMAKE_CURRENT_LIST_DIR}/include)
target_link_libraries(weft PRIVATE weft-protocol)
target_compile_features(weft PUBLIC cxx_std_23)
set_target_properties(weft PROPERTIES
    # programs may link the library into shared objects, like Syntalos modules
    POSITION_INDEPENDENT_CODE ON
)

# MrDocs configures this project with MRDOCS_BUILD set, see docs/mrdocs.yml
if(MRDOCS_BUILD)
    add_library(weft-docs OBJECT ${CMAKE_CURRENT_LIST_DIR}/../docs/mrdocs.cpp)
    target_link_libraries(weft-docs PRIVATE weft)
endif()

# warnings for standalone builds, the top-level Weft project enables them for all host code
if(PROJECT_IS_TOP_LEVEL AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(weft-protocol PRIVATE -Wall -Wextra)
    target_compile_options(weft PRIVATE -Wall -Wextra)
endif()
