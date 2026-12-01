# Weft

Weft turns a RP2040/RP2350 device (usually a Raspberry Pi Pico or Pico 2) into a low-latency
digital/analog I/O board with precise timestamps. It is commonly used with [Syntalos](https://github.com/syntalos/syntalos),
but its design is generic and can be integrated into any preexisting software.

This repository holds the firmware and the wire protocol as well as some utilities.
For the host side, there are `libweft`, a small C++ library for talking to Weft boards;
`weft-cli`, a command-line tool built on it; and Weft Workbench, a desktop application
for trying out and testing boards.

Features:

- USB CDC-ACM link (shows up as `/dev/ttyACM*`), no driver required
- Digital inputs with edge timestamps taken in the GPIO interrupt from the 1 µs hardware
  timer, optional debouncing and pull-up/pull-down
- Digital outputs, hardware-timed pulses (µs resolution) and PWM outputs (16-bit duty)
- Analog inputs streamed continuously (DMA-driven at high rates, timer-driven at low rates)
- Ping/pong messages to estimate the offset and drift between the device and host clocks,
  so event times are independent of USB latency
- Optional "execute at device time" field on all output commands
- Compatible with `picotool` (`picotool load -f` re-flashes a running board)

The wire protocol is documented in [`protocol/weft-protocol.h`](protocol/weft-protocol.h).
The `protocol/` directory is the canonical source of the codec, used by the firmware and by
`libweft`.

## Prerequisites

- CMake ≥ 3.21 and Ninja
- For the firmware: `gcc-arm-none-eabi` (with newlib/picolibc), `picotool` and the Raspberry
  Pi Pico SDK ≥ 2.0 (`pico-sdk-source` on Debian installs it to `/usr/src/pico-sdk`, where
  the build finds it). Elsewhere, set `PICO_SDK_PATH`, or set `PICO_SDK_FETCH_FROM_GIT=ON`
  (as environment variable or CMake option) to let CMake download it.
- For the host side: a C++23 compiler, Catch2 3 for the library tests (`catch2` on Debian),
  and Qt ≥ 6.5 with the Widgets and SerialPort modules for Weft Workbench.

## Building

One build makes everything: the firmware for the Pico and the Pico 2, the library,
`weft-cli`, Weft Workbench and the tests. The `dev` preset builds it in `build/dev`:

```sh
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

Build options (e.g. `cmake --preset dev -DGUI=OFF`):

| Option                | Default      | Description                                                                   |
|-----------------------|--------------|-------------------------------------------------------------------------------|
| `FIRMWARE`            | `ON`         | build the firmware images                                                     |
| `FIRMWARE_BOARDS`     | `pico;pico2` | boards to build images for; `pico_w` and `pico2_w` work too                   |
| `FIRMWARE_BUILD_JOBS` | `4`          | parallel jobs of each firmware build                                          |
| `GUI`                 | `ON`         | build Weft Workbench                                                          |
| `TESTS`               | `ON`         | build the unit tests; the library tests are skipped without Catch2            |
| `DOCS`                | `ON`         | add the `docs` target for the `libweft` API reference, if MrDocs is installed |
| `SANITIZE`            | `OFF`        | build the host code with AddressSanitizer and UndefinedBehaviorSanitizer      |

The images end up in `build/dev/firmware-<board>/build/firmware/syntalos-weft.uf2`. The
wireless board variants do not use the wireless chip, but GPIO 23, 24, 25 and 29 are reserved
for it.

CMake only knows one compiler per build directory, so every firmware image is built by a
separate CMake project: the top-level `CMakeLists.txt` again, configured with `FIRMWARE_BOARD`
set to a single board. The `firmware-pico2` preset sets up such a build on its own, e.g. for
debugging the firmware:

```sh
cmake --preset firmware-pico2
cmake --build --preset firmware-pico2
```

Its image is `build/fw-pico2/firmware/syntalos-weft.uf2`. Loading both presets in an IDE
(e.g. as two CLion profiles) gives code insight for the host code and the firmware.

## Flashing

Every [release](https://github.com/syntalos/weft/releases) has prebuilt firmware images,
so there is no need to build the firmware yourself. Pick the one for your board:

| Board    | Image                         |
|----------|-------------------------------|
| Pico     | `weft-<version>_rp2040.uf2`   |
| Pico W   | `weft-<version>_rp2040_w.uf2` |
| Pico 2   | `weft-<version>_rp2350.uf2`   |
| Pico 2 W | `weft-<version>_rp2350_w.uf2` |

The Windows installer of Weft Workbench ships the same images, the "Weft Firmware Images"
entry in the start menu opens their folder.

First time (or if the firmware is broken): Hold the BOOTSEL button while plugging the board in,
then either copy the `.uf2` file onto the `RPI-RP2` / `RP2350` mass-storage drive or run

```sh
picotool load -x weft-0.1.0_rp2350.uf2
```

A board that already runs Weft can be re-flashed without touching the button:

```sh
picotool load -f -x weft-0.1.0_rp2350.uf2
```

Images you built yourself (see above) are flashed the same way.


## Host library

`libweft` speaks the protocol from a host computer. It is plain C++23 without further
dependencies and builds on Linux and Windows (with clang-cl or MinGW, as MSVC itself can not
compile the protocol headers). `weft::SerialPort` is only available on POSIX systems, so
Windows programs need their own `weft::Transport` (Weft Workbench has one for QSerialPort).

A program sets a board up with `weft::Board`, and from then on talks to it through the
board's `weft::Session`:
```cpp
weft::SerialPort port;
if (auto r = port.open("/dev/ttyACM0"); !r)
    return r;
weft::Board board(port, handler, {.pingInterval = 100ms});
const auto info = board.connect();
...
board.configure(config);
board.calibrateClock();
board.session().send(weft::CmdStartStreams{.streams = config.adc ? weft::Streams::All : weft::Streams::Digital});
// from here on: an event loop on port.fd() with board.session()
```

Other CMake projects can use the library with `add_subdirectory(weft/lib)` and link
against `weft::weft`. Meson projects (like Syntalos) can use this repository as a
subproject; its `meson.build` only builds the library:

```meson
weft_dep = dependency('weft', fallback: ['weft', 'weft_dep'])
```

## Weft Workbench

Weft Workbench connects to a board and lets you configure every pin, switch outputs and watch
inputs, plot the streamed analog inputs, and look at the USB link: the clock offset and
drift, the round trips of the synchronization pings and any transmission errors. Its
loopback test pulses one pin wired to another and measures the latency and pulse widths with
the board's own timestamps. It can also reboot a board into its bootloader for flashing.


## Command-line tool

`weft-cli` talks to a board without Syntalos (Linux and other POSIX systems only). Without
`--port PATH`, it uses the first Weft board it finds:

```sh
weft-cli list                  # connected boards
weft-cli ident                 # firmware / chip / pin information
weft-cli pin 2 dout            # configure GPIO 2 as output
weft-cli write 2 1             # set GPIO 2 high
weft-cli pulse 2 5000          # 5 ms high pulse on GPIO 2
weft-cli pin 3 din-pulldown    # GPIO 3 as input, report both edges
weft-cli pin 4 pwm --freq 2000 # GPIO 4 as PWM output at 2 kHz
weft-cli pwm 4 32768           # 50 % duty on GPIO 4
weft-cli read 3                # read GPIO 3
weft-cli read 4 --analog       # read ADC channel 4 (temperature sensor)
weft-cli monitor --adc-mask 0x3 --adc-rate 1000   # stream events + ADC 0/1 @ 1 kHz
weft-cli bootsel               # reboot into the USB bootloader
```

`weft-cli --help` lists all commands and options. The binary is
`build/dev/tools/weft-cli`. Pin configuration persists between CLI invocations,
and `weft-cli reset` clears it. For round-trip and clock measurements and the loopback test,
use Weft Workbench.
