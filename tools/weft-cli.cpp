/*
 * Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <print>
#include <string>
#include <string_view>
#include <vector>

#include <weft/weft.h>

namespace fs = std::filesystem;
using namespace std::chrono_literals;

namespace
{

volatile std::sig_atomic_t g_stop = 0;

// nominal ADC reference of the Pico boards, for display only
constexpr double ADC_REFERENCE_V = 3.3;

[[noreturn]] void usageError(std::string_view message)
{
    std::println(stderr, "weft-cli: {}\nRun 'weft-cli --help' for usage.", message);
    std::exit(2);
}

int fail(const weft::Error &error)
{
    std::println(stderr, "weft-cli: {}", error.message);
    return 1;
}

/// decimal, or hexadecimal with 0x prefix
uint64_t parseUnsigned(std::string_view text, uint64_t max, std::string_view what)
{
    std::string_view digits = text;
    int base = 10;
    if (digits.starts_with("0x") || digits.starts_with("0X")) {
        digits.remove_prefix(2);
        base = 16;
    }
    uint64_t value = 0;
    const auto end = digits.data() + digits.size();
    const auto [ptr, ec] = std::from_chars(digits.data(), end, value, base);
    if (digits.empty() || ec != std::errc{} || ptr != end || value > max)
        usageError(std::format("invalid {}: '{}'", what, text));
    return value;
}

double parsePositive(std::string_view text, std::string_view what)
{
    double value = 0;
    const auto end = text.data() + text.size();
    const auto [ptr, ec] = std::from_chars(text.data(), end, value);
    if (ec != std::errc{} || ptr != end || !(value > 0))
        usageError(std::format("invalid {}: '{}'", what, text));
    return value;
}

uint8_t parseGpio(std::string_view text)
{
    return static_cast<uint8_t>(parseUnsigned(text, UINT8_MAX, "GPIO"));
}

bool parseLevel(std::string_view text)
{
    return parseUnsigned(text, 1, "level (0 or 1)") != 0;
}

constexpr std::array<std::pair<std::string_view, weft::PinMode>, 7> PIN_MODES{{
    {"unused", weft::PinMode::Unused},
    {"din", weft::PinMode::DigitalIn},
    {"din-pullup", weft::PinMode::DigitalInPullUp},
    {"din-pulldown", weft::PinMode::DigitalInPullDown},
    {"dout", weft::PinMode::DigitalOut},
    {"ain", weft::PinMode::AnalogIn},
    {"pwm", weft::PinMode::Pwm},
}};

weft::PinMode parseMode(std::string_view text)
{
    for (const auto &[name, mode] : PIN_MODES) {
        if (name == text)
            return mode;
    }
    usageError(std::format("unknown pin mode '{}'", text));
}

/*
 * Port discovery
 */

struct PortInfo {
    std::string path;
    std::string product;
    std::string serial;
    weft::PortMatch match{weft::PortMatch::None};
};

std::string readAttribute(const fs::path &path)
{
    std::ifstream file(path);
    std::string value;
    std::getline(file, value);
    return value;
}

uint16_t readHexAttribute(const fs::path &path)
{
    const auto text = readAttribute(path);
    uint16_t value = 0;
    std::from_chars(text.data(), text.data() + text.size(), value, 16);
    return value;
}

/// serial ports of Weft boards, best match first
std::vector<PortInfo> findPorts()
{
    std::vector<PortInfo> ports;
    std::error_code ec;
    for (const auto &tty : fs::directory_iterator("/sys/class/tty", ec)) {
        // the tty's device is a USB interface, its parent the USB device
        const auto usbDevice = tty.path() / "device" / "..";
        if (!fs::exists(usbDevice / "idVendor", ec))
            continue;

        PortInfo port{
            .path = "/dev/" + tty.path().filename().string(),
            .product = readAttribute(usbDevice / "product"),
            .serial = readAttribute(usbDevice / "serial"),
        };
        port.match = weft::matchPort(
            port.product,
            readHexAttribute(usbDevice / "idVendor"),
            readHexAttribute(usbDevice / "idProduct"));
        if (port.match != weft::PortMatch::None)
            ports.push_back(std::move(port));
    }

    std::ranges::sort(ports, [](const PortInfo &a, const PortInfo &b) {
        return a.match != b.match ? a.match > b.match : a.path < b.path;
    });
    return ports;
}

int listPorts()
{
    for (const auto &port : findPorts()) {
        const auto note = port.match == weft::PortMatch::UsbId ? "  (USB ID only, may be another Pico program)" : "";
        std::println("{}  {}  serial {}{}", port.path, port.product, port.serial, note);
    }
    return 0;
}

/*
 * Commands
 */

/// prints streamed data, with host times in seconds since the monitor started
class Printer : public weft::SessionHandler
{
public:
    void begin(const weft::Session &session)
    {
        m_session = &session;
        m_startUs = session.hostNowUs();
    }

    void onDigitalEvent(const weft::DigitalEvent &event) override
    {
        std::string_view note;
        switch (event.kind) {
        case weft::DigitalEventKind::Edge:
            break;
        case weft::DigitalEventKind::Snapshot:
            note = " (snapshot)";
            break;
        case weft::DigitalEventKind::Paused:
            note = " (too many edges, paused)";
            break;
        case weft::DigitalEventKind::Resumed:
            note = " (resumed)";
            break;
        }
        std::println(
            "{}  GPIO {} {}{}{}",
            timeOf(event.tDevUs),
            event.pin,
            event.level ? "high" : "low",
            note,
            event.lostBefore ? ", events were lost before" : "");
    }

    void onAdcBlock(const weft::AdcBlock &block) override
    {
        std::string firstRow;
        for (unsigned col = 0; block.rowCount() > 0 && col < block.channelCount(); col++)
            firstRow += std::format(" ch{}={}", block.columnChannel(col), block.sample(0, col));
        std::println(
            "{}  ADC {} rows, first:{}{}",
            timeOf(block.tFirstUs),
            block.rowCount(),
            firstRow,
            block.droppedBefore > 0 ? std::format(" ({} blocks dropped before)", block.droppedBefore) : "");
    }

    void onEventOverflow(uint32_t lostCount) override
    {
        std::println(stderr, "The board lost {} digital events", lostCount);
    }

    void onDeviceLog(weft::LogLevel level, std::string_view text) override
    {
        constexpr std::array<std::string_view, 4> names{"debug", "info", "warning", "error"};
        const auto index = static_cast<size_t>(level);
        std::println(stderr, "board {}: {}", index < names.size() ? names[index] : "log", text);
    }

private:
    const weft::Session *m_session{nullptr};
    int64_t m_startUs{0};

    std::string timeOf(uint64_t tDevUs) const
    {
        const auto hostUs = m_session != nullptr ? m_session->deviceToHostUs(tDevUs) : std::nullopt;
        if (!hostUs.has_value())
            return std::format("device {} µs", tDevUs);
        return std::format("{:12.6f}", static_cast<double>(*hostUs - m_startUs) / 1e6);
    }
};

struct Args {
    std::vector<std::string_view> positional;
    std::map<std::string_view, std::string_view, std::less<>> options;

    bool has(std::string_view name) const
    {
        return options.contains(name);
    }

    std::optional<std::string_view> value(std::string_view name) const
    {
        const auto it = options.find(name);
        if (it == options.end())
            return std::nullopt;
        return it->second;
    }
};

struct Context {
    weft::Board &board;
    const weft::BoardInfo &info;
    Printer &printer;
};

/// what a command does once the board is connected, its arguments are parsed before the port is opened
using Action = std::function<int(Context &)>;

/// send @p command and wait for its reply, print the error and return nullopt on failure
std::optional<weft::ReplyValue> request(Context &ctx, const weft::Command &command)
{
    const auto reply = ctx.board.request(command);
    if (!reply) {
        fail(reply.error());
        return std::nullopt;
    }
    return *reply;
}

/// action that sends @p command and prints the PwmTiming from its reply, if there is one
Action send(const weft::Command &command)
{
    return [command](Context &ctx) {
        const auto reply = request(ctx, command);
        if (!reply)
            return 1;
        if (const auto *pwm = std::get_if<weft::PwmTiming>(&*reply))
            std::println("PWM: {:.3f} Hz, {} duty steps", pwm->frequencyHz(), pwm->dutySteps);
        return 0;
    };
}

Action parseIdent(const Args &)
{
    return [](Context &ctx) {
        const auto &info = ctx.info;
        std::string reserved;
        for (unsigned pin = 0; pin < info.gpioCount; pin++) {
            if (info.isReserved(pin))
                reserved += std::format("{}{}", reserved.empty() ? "" : ", ", pin);
        }
        std::string adcPins;
        for (unsigned ch = 0; ch < info.adcChannelCount; ch++) {
            if ((info.adcExtChannelMask >> ch) & 1u)
                adcPins += std::format("{}{} = GPIO {}", adcPins.empty() ? "" : ", ", ch, info.adcBasePin + ch);
        }

        std::println("Board:          {} ({})", info.boardName, weft::toString(info.chip));
        std::println("Serial number:  {}", info.serialNumber());
        std::println("Firmware:       {}", info.firmwareVersion());
        std::println("Protocol:       {}.{}", info.protoMajor, info.protoMinor);
        std::println("System clock:   {} MHz", info.sysClockHz / 1e6);
        std::println("GPIOs:          {} (reserved: {})", info.gpioCount, reserved.empty() ? "none" : reserved);
        std::println("ADC channels:   {} (on pins: {})", info.adcChannelCount, adcPins.empty() ? "none" : adcPins);
        std::println("ADC streams:    up to {} samples/s over all channels", info.adcMaxRate);
        std::println("PWM slices:     {}, at {} Hz to {} Hz", info.pwmSlices, info.pwmMinFreqHz, info.pwmMaxFreqHz);
        std::println("Max. payload:   {} bytes", info.maxPayload);
        return 0;
    };
}

Action parsePin(const Args &args)
{
    weft::CmdSetPinMode command{
        .pin = parseGpio(args.positional[0]),
        .mode = parseMode(args.positional[1]),
        .reportInitial = args.has("--initial"),
    };
    // report both edges, unless only one of --rising and --falling is given
    if (args.has("--rising") != args.has("--falling"))
        command.edges = args.has("--rising") ? weft::Edges::Rising : weft::Edges::Falling;
    if (const auto v = args.value("--debounce"))
        command.debounceUs = static_cast<uint32_t>(parseUnsigned(*v, UINT32_MAX, "debounce time"));
    if (const auto v = args.value("--freq"))
        command.pwmFreqHz = static_cast<uint32_t>(parseUnsigned(*v, UINT32_MAX, "frequency"));
    return send(command);
}

Action parseWrite(const Args &args)
{
    return send(
        weft::CmdWriteDigital{
            .pin = parseGpio(args.positional[0]),
            .level = parseLevel(args.positional[1]),
        });
}

Action parsePwm(const Args &args)
{
    weft::CmdWritePwm command{
        .pin = parseGpio(args.positional[0]),
        .duty = static_cast<uint16_t>(parseUnsigned(args.positional[1], UINT16_MAX, "duty")),
    };
    if (const auto v = args.value("--freq"))
        command.freqHz = static_cast<uint32_t>(parseUnsigned(*v, UINT32_MAX, "frequency"));
    return send(command);
}

Action parsePulse(const Args &args)
{
    const auto level = args.value("--level");
    return send(
        weft::CmdPulseDigital{
            .pin = parseGpio(args.positional[0]),
            .level = level.has_value() ? parseLevel(*level) : true,
            .durationUs = static_cast<uint32_t>(parseUnsigned(args.positional[1], UINT32_MAX, "duration")),
        });
}

Action parseRead(const Args &args)
{
    const auto index = static_cast<uint8_t>(parseUnsigned(args.positional[0], UINT8_MAX, "GPIO or ADC channel"));
    if (args.has("--analog")) {
        return [index](Context &ctx) {
            const auto reply = request(ctx, weft::CmdReadAnalog{.channel = index});
            if (!reply)
                return 1;
            const auto value = std::get<weft::AnalogValue>(*reply).value;
            std::println(
                "ADC channel {}: {} ({:.3f} V at {} V reference)",
                index,
                value,
                value * ADC_REFERENCE_V / weft::ADC_FULL_SCALE,
                ADC_REFERENCE_V);
            return 0;
        };
    }
    return [index](Context &ctx) {
        const auto reply = request(ctx, weft::CmdReadDigital{.pin = index});
        if (!reply)
            return 1;
        std::println("GPIO {}: {}", index, std::get<weft::DigitalValue>(*reply).level ? 1 : 0);
        return 0;
    };
}

int monitor(Context &ctx, std::optional<weft::CmdSetAdc> adc, std::optional<std::chrono::steady_clock::duration> duration)
{
    using clock = std::chrono::steady_clock;

    const auto streams = adc.has_value() ? weft::Streams::All : weft::Streams::Digital;
    if (adc.has_value()) {
        const auto reply = request(ctx, *adc);
        if (!reply)
            return 1;
        const auto &timing = std::get<weft::AdcTiming>(*reply);
        std::println(
            stderr,
            "ADC: {} channel(s), each sampled at {:.4f} Hz",
            std::popcount(adc->channelMask),
            timing.rateHz());
    }

    auto &session = ctx.board.session();
    session.setPingInterval(100ms);
    if (auto r = ctx.board.calibrateClock(); !r) {
        if (r.error().kind != weft::ErrorKind::Timeout)
            return fail(r.error());
        // the 100 ms pings may still produce a clock estimate, until then Printer shows device times
        std::println(stderr, "weft-cli: warning: {}", r.error().message);
    }

    std::signal(SIGINT, [](int) {
        g_stop = 1;
    });
    std::signal(SIGTERM, [](int) {
        g_stop = 1;
    });

    // line-buffered, so the output can be followed through a pipe
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    ctx.printer.begin(session);
    if (!request(ctx, weft::CmdStartStreams{streams}))
        return 1;
    std::println(stderr, "Streaming, press Ctrl+C to stop");

    const auto end = duration.has_value() ? clock::now() + *duration : clock::time_point::max();
    int status = 0;
    while (!g_stop && clock::now() < end) {
        if (auto r = ctx.board.processEvents(100ms); !r) {
            status = fail(r.error());
            break;
        }
    }
    // stopping all streams ends the session, so the pin configuration survives closing the port
    if (status == 0 && !request(ctx, weft::CmdStopStreams{streams}))
        status = 1;

    const auto &stats = session.stats();
    std::println(
        stderr,
        "{} digital events ({} lost), {} ADC blocks ({} dropped)",
        stats.digitalEvents,
        stats.lostDigitalEvents,
        stats.adcBlocks,
        stats.droppedAdcBlocks);
    if (stats.crcErrors > 0 || stats.framingErrors > 0)
        std::println(stderr, "{} CRC errors, {} framing errors", stats.crcErrors, stats.framingErrors);
    return status;
}

Action parseMonitor(const Args &args)
{
    if (args.has("--adc-rate") && !args.has("--adc-mask"))
        usageError("--adc-rate needs --adc-mask");
    std::optional<weft::CmdSetAdc> adc;
    if (const auto mask = args.value("--adc-mask")) {
        const auto rate = parsePositive(args.value("--adc-rate").value_or("1000"), "ADC rate");
        const double periodNs = std::round(1e9 / rate);
        if (periodNs > UINT32_MAX)
            usageError(std::format("ADC rate {} Hz is too low", rate));
        adc = weft::CmdSetAdc{
            .channelMask = static_cast<uint16_t>(parseUnsigned(*mask, UINT16_MAX, "ADC channel mask")),
            .periodNs = static_cast<uint32_t>(periodNs),
        };
    }
    std::optional<std::chrono::steady_clock::duration> duration;
    if (const auto seconds = args.value("--seconds"))
        duration = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(parsePositive(*seconds, "number of seconds")));

    return [adc, duration](Context &ctx) {
        return monitor(ctx, adc, duration);
    };
}

Action parseReset(const Args &)
{
    return send(weft::CmdReset{});
}

Action parseBootsel(const Args &)
{
    return [](Context &ctx) {
        if (!request(ctx, weft::CmdRebootBootsel{}))
            return 1;
        std::println("The board reboots into its USB bootloader");
        return 0;
    };
}

struct CommandSpec {
    std::string_view name;
    std::string_view usage;
    std::string_view help;
    size_t positionalCount;
    std::vector<std::string_view> flags;
    std::vector<std::string_view> valueOptions;
    Action (*parse)(const Args &); ///< nullptr for "list", which needs no board
};

const std::vector<CommandSpec> COMMANDS = {
    {"list", "", "list connected Weft boards", 0, {}, {}, nullptr},
    {"ident", "", "show board and firmware information", 0, {}, {}, parseIdent},
    {"pin",
     "GPIO MODE [--rising] [--falling] [--initial] [--debounce US] [--freq HZ]",
     "configure a pin, see below for the modes",
     2,
     {"--rising", "--falling", "--initial"},
     {"--debounce", "--freq"},
     parsePin},
    {"write", "GPIO 0|1", "set a digital output", 2, {}, {}, parseWrite},
    {"pwm", "GPIO DUTY [--freq HZ]", "set the duty (0 to 65535) of a PWM output", 2, {}, {"--freq"}, parsePwm},
    {"pulse", "GPIO DURATION_US [--level 0|1]", "pulse a digital output", 2, {}, {"--level"}, parsePulse},
    {"read", "INDEX [--analog]", "read a GPIO, or an ADC channel with --analog", 1, {"--analog"}, {}, parseRead},
    {"monitor",
     "[--adc-mask MASK] [--adc-rate HZ] [--seconds S]",
     "print digital events, and ADC data of the channels in MASK sampled at HZ (default 1000)",
     0,
     {},
     {"--adc-mask", "--adc-rate", "--seconds"},
     parseMonitor},
    {"reset", "", "reset all pins and stop all streams", 0, {}, {}, parseReset},
    {"bootsel", "", "reboot the board into its USB bootloader", 0, {}, {}, parseBootsel},
};

void printUsage()
{
    std::println("Usage: weft-cli [--port PATH] COMMAND [ARGS]\n");
    std::println("Talk to a Weft board. Without --port, the first Weft board found is used.\n");
    std::println("Commands:");
    for (const auto &c : COMMANDS)
        std::println("  {}{}{}\n      {}", c.name, c.usage.empty() ? "" : " ", c.usage, c.help);

    std::string modes;
    for (const auto &[name, mode] : PIN_MODES)
        modes += std::format("{}{}", modes.empty() ? "" : ", ", name);
    std::println("\nPin modes: {}", modes);
    std::println("The highest ADC rate of a board is in the output of `ident`.");
}

} // namespace

int main(int argc, char *argv[])
{
    const std::vector<std::string_view> argList(argv + 1, argv + argc);
    const CommandSpec *spec = nullptr;
    std::string portPath;
    Args args;
    for (size_t i = 0; i < argList.size(); i++) {
        const auto arg = argList[i];
        const auto takeValue = [&] {
            if (i + 1 >= argList.size())
                usageError(std::format("{} needs a value", arg));
            return argList[++i];
        };

        if (arg == "-h" || arg == "--help") {
            printUsage();
            return 0;
        }
        if (arg == "-p" || arg == "--port") {
            portPath = takeValue();
        } else if (arg.starts_with("-")) {
            if (spec != nullptr && std::ranges::contains(spec->flags, arg))
                args.options[arg] = "";
            else if (spec != nullptr && std::ranges::contains(spec->valueOptions, arg))
                args.options[arg] = takeValue();
            else
                usageError(std::format("unknown option '{}'", arg));
        } else if (spec == nullptr) {
            const auto it = std::ranges::find(COMMANDS, arg, &CommandSpec::name);
            if (it == COMMANDS.end())
                usageError(std::format("unknown command '{}'", arg));
            spec = &*it;
        } else {
            args.positional.push_back(arg);
        }
    }
    if (spec == nullptr)
        usageError("no command given");
    if (args.positional.size() != spec->positionalCount)
        usageError(std::format("usage: weft-cli {} {}", spec->name, spec->usage));

    if (spec->parse == nullptr)
        return listPorts();
    const auto action = spec->parse(args);

    if (portPath.empty()) {
        const auto ports = findPorts();
        if (ports.empty()) {
            std::println(stderr, "weft-cli: no Weft board found, pick a serial port with --port");
            return 1;
        }
        portPath = ports.front().path;
    }

    weft::SerialPort port;
    if (auto r = port.open(portPath); !r)
        return fail(r.error());
    Printer printer;
    weft::Board board(port, printer);

    const auto info = board.identify();
    if (!info)
        return fail(info.error());

    Context ctx{.board = board, .info = *info, .printer = printer};
    return action(ctx);
}
