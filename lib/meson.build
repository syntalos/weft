# libweft, see CMakeLists.txt next to this file for the CMake variant

weft_inc = include_directories('include')

weft_src = files(
    'src/board.cpp',
    'src/clockfilter.cpp',
    'src/messages.cpp',
    'src/session.cpp',
    'src/types.cpp',
)
if host_machine.system() != 'windows'
    weft_src += files('src/serialport-posix.cpp')
endif

weft_lib = static_library('weft',
    weft_src, weft_protocol_src,
    include_directories: [weft_inc, weft_protocol_inc],
    pic: true,
    install: false,
)

weft_dep = declare_dependency(
    link_with: weft_lib,
    include_directories: weft_inc,
)
meson.override_dependency('weft', weft_dep)
