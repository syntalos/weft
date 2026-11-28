# The libweft API reference, generated with MrDocs (https://www.mrdocs.com/).
#
# The docs target is not part of the default build, run it with
#   cmake --build --preset dev --target docs
find_program(MRDOCS_EXECUTABLE mrdocs)
if(NOT MRDOCS_EXECUTABLE)
    message(STATUS "MrDocs not found, the docs target is unavailable")
    return()
endif()

add_custom_target(docs
    COMMAND ${MRDOCS_EXECUTABLE}
        --config=${CMAKE_CURRENT_SOURCE_DIR}/mrdocs.yml
        --output=${CMAKE_CURRENT_BINARY_DIR}/html
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    COMMENT "Generating the libweft API documentation in ${CMAKE_CURRENT_BINARY_DIR}/html"
    USES_TERMINAL
    VERBATIM
)
