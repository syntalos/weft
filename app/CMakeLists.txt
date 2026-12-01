# Weft Workbench: a Qt application for trying out and testing Weft boards.

find_package(Qt6 6.5 QUIET COMPONENTS Widgets SerialPort)
if(NOT Qt6_FOUND)
    message(FATAL_ERROR
        "Weft Workbench needs Qt 6.5 or newer with the Widgets and SerialPort modules. "
        "Install them, or configure with -DGUI=OFF.")
endif()
qt_standard_project_setup()
include(GNUInstallDirs)

if(WIN32)
    # The executable and the installer use a multi-resolution .ico rendered from the SVG icon
    find_program(RSVG_CONVERT rsvg-convert REQUIRED)
    find_program(ICOTOOL icotool REQUIRED)

    set(icon_svg ${PROJECT_SOURCE_DIR}/app/data/weft-workbench.svg)
    set(icon_ico ${CMAKE_CURRENT_BINARY_DIR}/weft-workbench.ico)
    set(icon_pngs)
    foreach(size 16 24 32 48 64 256)
        set(png ${CMAKE_CURRENT_BINARY_DIR}/weft-workbench-${size}.png)
        add_custom_command(
            OUTPUT ${png}
            COMMAND ${RSVG_CONVERT} -w ${size} -h ${size} -o ${png} ${icon_svg}
            DEPENDS ${icon_svg}
            VERBATIM
        )
        list(APPEND icon_pngs ${png})
    endforeach()
    add_custom_command(
        OUTPUT ${icon_ico}
        COMMAND ${ICOTOOL} -c -o ${icon_ico} ${icon_pngs}
        DEPENDS ${icon_pngs}
        COMMENT "Creating weft-workbench.ico"
        VERBATIM
    )

    # windres is run by hand, as CMake would pass it the compiler flags (like -Wall) it rejects
    file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/weft-workbench.rc "IDI_ICON1 ICON \"${icon_ico}\"\n")
    set(icon_obj ${CMAKE_CURRENT_BINARY_DIR}/weft-workbench.rc.obj)
    add_custom_command(
        OUTPUT ${icon_obj}
        COMMAND windres ${CMAKE_CURRENT_BINARY_DIR}/weft-workbench.rc ${icon_obj}
        DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/weft-workbench.rc ${icon_ico}
        VERBATIM
    )
    install(FILES ${icon_ico} DESTINATION ${CMAKE_INSTALL_DATADIR}/icons)
endif()

qt_add_executable(weft-workbench WIN32 MACOSX_BUNDLE
    main.cpp
    boardworker.cpp
    boardworker.h
    linkdata.h
    mainwindow.cpp
    mainwindow.h
    pintable.cpp
    pintable.h
    plotutils.cpp
    plotutils.h
    qserialtransport.cpp
    qserialtransport.h
    rtthistogram.cpp
    rtthistogram.h
    scopeview.cpp
    scopeview.h
    utils.cpp
    utils.h
)
if(WIN32)
    target_sources(weft-workbench PRIVATE ${icon_obj})
endif()

qt_add_resources(weft-workbench icons
    PREFIX /
    BASE ${PROJECT_SOURCE_DIR}/app/data
    FILES ${PROJECT_SOURCE_DIR}/app/data/weft-workbench.png
)

target_compile_definitions(weft-workbench PRIVATE WEFT_VERSION="${PROJECT_VERSION}")
target_link_libraries(weft-workbench PRIVATE
    weft::weft
    Qt6::SerialPort
    Qt6::Widgets
)

install(TARGETS weft-workbench
    BUNDLE DESTINATION .
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
