# Meson builds only the host library. The firmware, tests and tools are built with CMake.
project('weft', 'c', 'cpp',
    version: '0.1.1',
    license: 'MPL-2.0',
    meson_version: '>=1.1',
    default_options: [
        'c_std=c11',
        'cpp_std=c++23',
        'warning_level=2',
    ],
)

weft_protocol_inc = include_directories('protocol')
weft_protocol_src = files('protocol/weft-frame.c')

subdir('lib')
