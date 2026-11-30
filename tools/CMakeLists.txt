# weft-cli: talk to a Weft board from the command line, POSIX only since it uses weft::SerialPort

include(GNUInstallDirs)

add_executable(weft-cli weft-cli.cpp)
target_link_libraries(weft-cli PRIVATE weft::weft)

install(TARGETS weft-cli RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
