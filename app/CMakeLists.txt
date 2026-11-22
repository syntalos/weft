# Weft Workbench: a Qt application for trying out and testing Weft boards.

find_package(Qt6 6.5 QUIET COMPONENTS Widgets SerialPort)
if(NOT Qt6_FOUND)
    message(FATAL_ERROR
        "Weft Workbench needs Qt 6.5 or newer with the Widgets and SerialPort modules. "
        "Install them, or configure with -DGUI=OFF.")
endif()
qt_standard_project_setup()

qt_add_executable(weft-workbench WIN32 MACOSX_BUNDLE
    main.cpp
    boardworker.cpp
    boardworker.h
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
)

target_compile_definitions(weft-workbench PRIVATE WEFT_VERSION="${PROJECT_VERSION}")
target_link_libraries(weft-workbench PRIVATE
    weft::weft
    Qt6::SerialPort
    Qt6::Widgets
)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(weft-workbench PRIVATE -Wall -Wextra)
endif()

install(TARGETS weft-workbench
    BUNDLE DESTINATION .
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
