#!/usr/bin/env python3
#
# Copyright (C) 2026 Matthias Klumpp <matthias@tenstral.net>
#
# SPDX-License-Identifier: MPL-2.0
#
"""
Small command-line tool to talk to a Syntalos Weft board directly.

Useful for checking a freshly flashed board, measuring USB round-trip latency and
poking at pins without running Syntalos. Requires pyserial.
"""

import argparse
import statistics
import struct
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("This tool needs pyserial (python3-serial).", file=sys.stderr)
    sys.exit(1)

MAX_PAYLOAD = 1024
# longest COBS-encoded frame body, without the delimiters (see WEFT_ENCODED_MAX)
MAX_FRAME_BODY = MAX_PAYLOAD + 3 + 1 + (MAX_PAYLOAD + 3) // 254

MSG_IDENT_REQ = 0x01
MSG_RESET = 0x02
MSG_SET_PIN_MODE = 0x03
MSG_SET_ADC = 0x04
MSG_WRITE_DIGITAL = 0x05
MSG_WRITE_PWM = 0x06
MSG_PULSE_DIGITAL = 0x07
MSG_PULSE_PWM = 0x08
MSG_READ_ANALOG_ONCE = 0x09
MSG_PING = 0x0A
MSG_STREAM_START = 0x0B
MSG_STREAM_STOP = 0x0C
MSG_READ_DIGITAL_ONCE = 0x0D
MSG_REBOOT_BOOTSEL = 0x0E

MSG_IDENT_REPLY = 0x80
MSG_ACK = 0x81
MSG_NACK = 0x82
MSG_DIGITAL_EVENT = 0x83
MSG_ADC_BLOCK = 0x84
MSG_ADC_ONCE = 0x85
MSG_PONG = 0x86
MSG_LOG = 0x87
MSG_EVENT_OVERFLOW = 0x88
MSG_DIGITAL_ONCE = 0x89

RESET_MAGIC = struct.pack('<I', 0x54464557)  # "WEFT": required by RESET / REBOOT_BOOTSEL

MSG_NAMES = {
    MSG_IDENT_REPLY: 'IDENT_REPLY',
    MSG_ACK: 'ACK',
    MSG_NACK: 'NACK',
    MSG_DIGITAL_EVENT: 'DIGITAL_EVENT',
    MSG_ADC_BLOCK: 'ADC_BLOCK',
    MSG_ADC_ONCE: 'ADC_ONCE',
    MSG_PONG: 'PONG',
    MSG_LOG: 'LOG',
    MSG_EVENT_OVERFLOW: 'EVENT_OVERFLOW',
    MSG_DIGITAL_ONCE: 'DIGITAL_ONCE',
}

ERRORS = [
    'OK',
    'BAD_PIN',
    'BAD_MODE',
    'PIN_NOT_OUTPUT',
    'PIN_NOT_PWM',
    'PIN_NOT_ADC',
    'BAD_RATE',
    'PWM_SLICE_CONFLICT',
    'NO_ALARM_SLOT',
    'BAD_LENGTH',
    'UNKNOWN_TYPE',
    'NOT_SUPPORTED',
    'BUSY',
    'BAD_VALUE',
]

PIN_MODES = {
    'unused': 0,
    'din': 1,
    'din-pullup': 2,
    'din-pulldown': 3,
    'dout': 4,
    'ain': 5,
    'pwm': 6,
}

CHIPS = {0: 'unknown', 1: 'RP2040', 2: 'RP2350A', 3: 'RP2350B'}

EVF_SNAPSHOT = 1 << 0
EVF_OVERFLOW_BEFORE = 1 << 1


def error_name(code: int) -> str:
    return ERRORS[code] if code < len(ERRORS) else str(code)


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    out = bytearray([0])
    code_idx = 0
    code = 1
    last = len(data) - 1
    for i, b in enumerate(data):
        if b == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF and i < last:
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    n = len(data)
    while i < n:
        code = data[i]
        i += 1
        if code == 0:
            raise ValueError('zero inside COBS block')
        block = data[i : i + code - 1]
        if len(block) != code - 1 or 0 in block:
            raise ValueError('truncated COBS block')
        out += block
        i += code - 1
        if code != 0xFF and i < n:
            out.append(0)
    return bytes(out)


def encode(msg_type: int, seq: int, payload: bytes = b'') -> bytes:
    """Build one frame: 0x00 + COBS([type, seq, payload, crc8]) + 0x00."""
    raw = bytes([msg_type, seq]) + payload
    raw += bytes([crc8(raw)])
    return b'\x00' + cobs_encode(raw) + b'\x00'


class Decoder:
    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.framing_errors = 0

    def feed(self, data: bytes):
        self.buf += data
        frames = []
        while True:
            end = self.buf.find(0)
            if end < 0:
                if len(self.buf) > MAX_FRAME_BODY:
                    self.buf.clear()
                    self.framing_errors += 1
                break
            chunk = bytes(self.buf[:end])
            del self.buf[: end + 1]
            if not chunk:
                continue  # idle / flush delimiter
            try:
                raw = cobs_decode(chunk)
            except ValueError:
                self.framing_errors += 1
                continue
            if len(raw) < 3:
                self.framing_errors += 1
                continue
            if crc8(raw[:-1]) != raw[-1]:
                self.crc_errors += 1
                continue
            frames.append((raw[0], raw[1], raw[2:-1]))
        return frames


class Weft:
    def __init__(self, port: str):
        self.ser = serial.Serial(port, baudrate=115200, timeout=0.05, exclusive=True)
        self.dec = Decoder()
        self.seq = 0
        self.pending = []

    def close(self):
        self.ser.close()

    def next_seq(self):
        self.seq = (self.seq + 1) & 0xFF
        return self.seq

    def send(self, msg_type, payload=b''):
        seq = self.next_seq()
        self.ser.write(encode(msg_type, seq, payload))
        self.ser.flush()
        return seq

    def poll(self, timeout=0.05):
        """Read whatever is available and return decoded frames."""
        deadline = time.monotonic() + timeout
        frames = []
        while True:
            n = self.ser.in_waiting
            data = self.ser.read(n if n > 0 else 1)
            if data:
                frames += self.dec.feed(data)
            if frames or time.monotonic() >= deadline:
                break
        return frames

    def wait_for(self, types, seq=None, timeout=1.0):
        """Wait for a frame of one of the given types (and seq), queueing the others."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for f in self.poll(min(0.05, max(0.0, deadline - time.monotonic()))):
                if f[0] in types and (seq is None or f[1] == seq):
                    return f
                self.pending.append(f)
        return None

    def request(self, msg_type, payload=b'', reply_types=(MSG_ACK, MSG_NACK), timeout=1.0):
        seq = self.send(msg_type, payload)
        f = self.wait_for(reply_types, seq=seq, timeout=timeout)
        if f is None:
            raise TimeoutError(f'no reply to message 0x{msg_type:02x}')
        if f[0] == MSG_NACK:
            raise RuntimeError(f'device rejected message 0x{msg_type:02x}: {error_name(f[2][1])}')
        return f

    # convenience wrappers
    def ident(self):
        _, _, p = self.request(MSG_IDENT_REQ, reply_types=(MSG_IDENT_REPLY, MSG_NACK))
        fields = struct.unpack('<BBBBBBBBHHHBB8s16sIQ', p)
        return {
            'proto': f'{fields[0]}.{fields[1]}',
            'firmware': f'{fields[2]}.{fields[3]}.{fields[4]}',
            'chip': CHIPS.get(fields[5], str(fields[5])),
            'gpio_count': fields[6],
            'adc_channels': fields[7],
            'adc_ext_mask': fields[8],
            'pwm_slices': fields[9],
            'max_payload': fields[10],
            'adc_base_pin': fields[11],
            'unique_id': fields[13].hex(),
            'board': fields[14].split(b'\0')[0].decode(),
            'sys_clock_hz': fields[15],
            'reserved_pins': [i for i in range(64) if fields[16] & (1 << i)],
        }

    def reset(self):
        self.request(MSG_RESET, RESET_MAGIC)

    def set_pin_mode(self, pin, mode, flags=0, param=0):
        self.request(MSG_SET_PIN_MODE, struct.pack('<BBBBI', pin, mode, flags, 0, param))

    def set_adc(self, mask, period_ns, block_samples=0):
        self.request(MSG_SET_ADC, struct.pack('<HHI', mask, block_samples, period_ns))

    def write_digital(self, pin, level, exec_at=0):
        self.request(MSG_WRITE_DIGITAL, struct.pack('<BBHQ', pin, level, 0, exec_at))

    def write_pwm(self, pin, duty, freq=0, exec_at=0):
        self.request(MSG_WRITE_PWM, struct.pack('<BBHIQ', pin, 0, duty, freq, exec_at))

    def pulse_digital(self, pin, level, duration_us, exec_at=0):
        self.request(MSG_PULSE_DIGITAL, struct.pack('<BBHIQ', pin, level, 0, duration_us, exec_at))

    def stream(self, start, mask=3):
        self.request(MSG_STREAM_START if start else MSG_STREAM_STOP, bytes([mask]))

    def read_analog(self, channel):
        _, _, p = self.request(
            MSG_READ_ANALOG_ONCE, bytes([channel]), reply_types=(MSG_ADC_ONCE, MSG_NACK)
        )
        _, _, value, t = struct.unpack('<BBHQ', p)
        return value, t

    def read_digital(self, pin):
        _, _, p = self.request(
            MSG_READ_DIGITAL_ONCE, bytes([pin]), reply_types=(MSG_DIGITAL_ONCE, MSG_NACK)
        )
        _, level, _, t = struct.unpack('<BBHQ', p)
        return level, t

    def ping(self):
        t1 = time.perf_counter_ns() // 1000
        seq = self.send(MSG_PING, struct.pack('<Q', t1))
        f = self.wait_for((MSG_PONG,), seq=seq, timeout=1.0)
        t4 = time.perf_counter_ns() // 1000
        if f is None:
            raise TimeoutError('no PONG')
        t1_echo, t_rx, t_tx = struct.unpack('<QQQ', f[2])
        rtt = (t4 - t1) - (t_tx - t_rx)
        offset = (t_rx + t_tx) / 2 - (t1 + t4) / 2
        return rtt, offset, t_tx - t_rx


def describe_frame(f):
    t, seq, p = f
    name = MSG_NAMES.get(t, f'0x{t:02x}')
    if t == MSG_DIGITAL_EVENT:
        pin, level, flags, _, ts = struct.unpack('<BBBBQ', p)
        kind = 'snapshot' if flags & EVF_SNAPSHOT else 'edge'
        lost = ', events lost before' if flags & EVF_OVERFLOW_BEFORE else ''
        return f'{name} pin={pin} level={level} t={ts} µs ({kind}{lost})'
    if t == MSG_ADC_BLOCK:
        mask, count, period_ns, t_first, dropped, _ = struct.unpack('<HHIQHH', p[:20])
        samples = struct.unpack(f'<{count}H', p[20 : 20 + 2 * count])
        nchan = bin(mask).count('1')
        first = samples[:nchan]
        return (
            f'{name} mask=0x{mask:x} rows={count // nchan} period={period_ns} ns t_first={t_first} µs '
            f'dropped={dropped} first_row={first}'
        )
    if t == MSG_LOG:
        return f'{name} level={p[0]} {p[1:].decode(errors="replace")}'
    if t == MSG_EVENT_OVERFLOW:
        return f'{name} lost={struct.unpack("<I", p)[0]}'
    if t == MSG_NACK:
        return f'{name} seq={seq} req_type=0x{p[0]:02x} error={error_name(p[1])}'
    return f'{name} seq={seq} len={len(p)}'


def find_port(explicit):
    if explicit:
        return explicit
    for p in serial.tools.list_ports.comports():
        if 'Weft' in (p.description or '') or 'Weft' in (p.product or ''):
            return p.device
    print('No Weft device found; specify --port.', file=sys.stderr)
    sys.exit(1)


def cmd_list(_args):
    for p in serial.tools.list_ports.comports():
        if 'Weft' in (p.description or '') or 'Weft' in (p.product or ''):
            print(f'{p.device}  serial={p.serial_number}  {p.description}')


def cmd_ident(dev, _args):
    for k, v in dev.ident().items():
        print(f'{k:>14}: {v}')


def cmd_ping(dev, args):
    rtts, offsets, devs = [], [], []
    for _ in range(args.count):
        rtt, offset, dev_time = dev.ping()
        rtts.append(rtt)
        offsets.append(offset)
        devs.append(dev_time)
        time.sleep(args.interval)
    rtts.sort()
    print(f'{len(rtts)} pings')
    print(
        f'  RTT  min {rtts[0]} µs  median {statistics.median(rtts):.0f} µs  p90 {rtts[int(len(rtts) * 0.9)]} µs  max {rtts[-1]} µs'
    )
    print(f'  device turnaround  median {statistics.median(devs):.0f} µs')
    print(
        f'  offset (device - host) median {statistics.median(offsets):.0f} µs  spread ±{statistics.pstdev(offsets):.0f} µs'
    )


def cmd_pin(dev, args):
    flags = 0
    if args.rising or not (args.rising or args.falling):
        flags |= 1
    if args.falling or not (args.rising or args.falling):
        flags |= 2
    if args.initial:
        flags |= 4
    dev.set_pin_mode(args.pin, PIN_MODES[args.mode], flags, args.param)
    print('ok')


def cmd_write(dev, args):
    dev.write_digital(args.pin, args.level)
    print('ok')


def cmd_pwm(dev, args):
    dev.write_pwm(args.pin, args.duty, args.freq)
    print('ok')


def cmd_pulse(dev, args):
    dev.pulse_digital(args.pin, args.level, args.duration_us)
    print('ok')


def cmd_read(dev, args):
    if args.analog:
        value, t = dev.read_analog(args.channel)
        print(f'channel {args.channel}: {value} ({value * 3.3 / 4095:.3f} V at 3.3 V ref) t={t} µs')
    else:
        level, t = dev.read_digital(args.pin)
        print(f'pin {args.pin}: {level} t={t} µs')


def cmd_monitor(dev, args):
    if args.adc_mask:
        dev.set_adc(args.adc_mask, int(1e9 / args.adc_rate))
    mask = 1 | (2 if args.adc_mask else 0)
    dev.stream(True, mask)
    print('streaming; Ctrl+C to stop')
    t_end = time.monotonic() + args.seconds if args.seconds else None
    n_ev = n_blk = 0
    try:
        while t_end is None or time.monotonic() < t_end:
            for f in dev.pending + dev.poll(0.1):
                if f[0] == MSG_DIGITAL_EVENT:
                    n_ev += 1
                elif f[0] == MSG_ADC_BLOCK:
                    n_blk += 1
                    if args.quiet_adc:
                        continue
                print(describe_frame(f))
            dev.pending.clear()
    except KeyboardInterrupt:
        pass
    dev.stream(False, mask)
    print(f'{n_ev} digital events, {n_blk} ADC blocks')


def cmd_loopback(dev, args):
    """Pulse an output pin wired to an input pin and compare on-device timestamps."""
    dev.reset()
    dev.set_pin_mode(args.out_pin, PIN_MODES['dout'])
    dev.set_pin_mode(args.in_pin, PIN_MODES['din-pulldown'], 3, 0)
    dev.stream(True, 1)
    cmd_lat, edge_lat = [], []
    for _ in range(args.count):
        t_cmd = time.perf_counter_ns() // 1000
        dev.pulse_digital(args.out_pin, 1, args.duration_us)
        t_ack = time.perf_counter_ns() // 1000
        cmd_lat.append(t_ack - t_cmd)
        edges = []
        deadline = time.monotonic() + 0.5
        while len(edges) < 2 and time.monotonic() < deadline:
            for f in dev.pending + dev.poll(0.05):
                if f[0] == MSG_DIGITAL_EVENT:
                    edges.append(struct.unpack('<BBBBQ', f[2]))
            dev.pending.clear()
        if len(edges) == 2:
            edge_lat.append(edges[1][4] - edges[0][4] - args.duration_us)
        time.sleep(args.interval)
    dev.stream(False, 1)
    cmd_lat.sort()
    print(
        f'command->ACK round trip: min {cmd_lat[0]} µs median {statistics.median(cmd_lat):.0f} µs max {cmd_lat[-1]} µs'
    )
    if edge_lat:
        print(
            f'pulse width error (measured - requested {args.duration_us} µs): '
            f'min {min(edge_lat)} µs median {statistics.median(edge_lat):.0f} µs max {max(edge_lat)} µs '
            f'({len(edge_lat)}/{args.count} pulses captured)'
        )
    else:
        print('no edges captured: is the jumper between the pins in place?')


def cmd_reset(dev, _args):
    dev.reset()
    print('ok')


def cmd_bootsel(dev, _args):
    dev.send(MSG_REBOOT_BOOTSEL, RESET_MAGIC)
    time.sleep(0.2)
    print('reboot requested; the board should show up as a USB mass storage device')


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument('--port', help='serial device (default: first Weft device found)')
    sub = ap.add_subparsers(dest='cmd', required=True)

    sub.add_parser('list', help='list connected Weft boards')
    sub.add_parser('ident', help='show firmware / board information')
    p = sub.add_parser('ping', help='measure USB round-trip time and clock offset')
    p.add_argument('-n', '--count', type=int, default=200)
    p.add_argument('-i', '--interval', type=float, default=0.005)
    p = sub.add_parser('pin', help='configure a pin')
    p.add_argument('pin', type=int)
    p.add_argument('mode', choices=PIN_MODES.keys())
    p.add_argument('--param', type=int, default=0, help='debounce µs (inputs) or PWM frequency Hz')
    p.add_argument('--rising', action='store_true')
    p.add_argument('--falling', action='store_true')
    p.add_argument('--initial', action='store_true', help='report the initial level')
    p = sub.add_parser('write', help='set a digital output')
    p.add_argument('pin', type=int)
    p.add_argument('level', type=int, choices=(0, 1))
    p = sub.add_parser('pwm', help='set a PWM duty (0..65535)')
    p.add_argument('pin', type=int)
    p.add_argument('duty', type=int)
    p.add_argument('--freq', type=int, default=0)
    p = sub.add_parser('pulse', help='pulse a digital output')
    p.add_argument('pin', type=int)
    p.add_argument('duration_us', type=int)
    p.add_argument('--level', type=int, default=1, choices=(0, 1))
    p = sub.add_parser('read', help='read a pin or ADC channel once')
    p.add_argument('pin', type=int, nargs='?', default=0)
    p.add_argument(
        '--analog',
        action='store_true',
        help='read ADC channel --channel; its pin must be configured as "ain" (internal channels always work)',
    )
    p.add_argument('--channel', type=int, default=0)
    p = sub.add_parser('monitor', help='stream digital events (and optionally ADC data)')
    p.add_argument(
        '--adc-mask', type=lambda s: int(s, 0), default=0, help='ADC channel mask, e.g. 0x3'
    )
    p.add_argument('--adc-rate', type=float, default=1000.0, help='per-channel sample rate in Hz')
    p.add_argument('--seconds', type=float, default=0)
    p.add_argument(
        '--quiet-adc', action='store_true', help='count ADC blocks instead of printing them'
    )
    p = sub.add_parser('loopback', help='pulse OUT_PIN wired to IN_PIN and measure timing')
    p.add_argument('out_pin', type=int)
    p.add_argument('in_pin', type=int)
    p.add_argument('-n', '--count', type=int, default=50)
    p.add_argument('-i', '--interval', type=float, default=0.02)
    p.add_argument('--duration-us', type=int, default=5000)
    sub.add_parser('reset', help='reset all pins and streams')
    sub.add_parser('bootsel', help='reboot the board into the USB bootloader')

    args = ap.parse_args()
    if args.cmd == 'list':
        cmd_list(args)
        return 0

    dev = Weft(find_port(args.port))
    try:
        handler = {
            'ident': cmd_ident,
            'ping': cmd_ping,
            'pin': cmd_pin,
            'write': cmd_write,
            'pwm': cmd_pwm,
            'pulse': cmd_pulse,
            'read': cmd_read,
            'monitor': cmd_monitor,
            'loopback': cmd_loopback,
            'reset': cmd_reset,
            'bootsel': cmd_bootsel,
        }[args.cmd]
        handler(dev, args)
    except (TimeoutError, RuntimeError) as e:
        print(f'error: {e}', file=sys.stderr)
        return 1
    finally:
        dev.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
