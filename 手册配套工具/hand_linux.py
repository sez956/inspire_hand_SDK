"""RH56DFTP Linux quickstart. Read-only unless --move --confirm-safe are set.

TCP uses the Python standard library; RS485 requires pyserial==3.5.
Only the RH56DFTP six-axis register layout is supported, not RH56F1.
No firmware, flash, IP, ID or device baud-rate changes are made.
"""
import argparse
import json
import math
import os
from pathlib import Path
import struct
import sys
import time

from hand_quickstart import HandTCP, measure, read_state, tactile


class SerialPort:
    """POSIX VCP port, 8N1, no flow control, bounded reads and writes."""

    def __init__(self, device, baud=115200, timeout=1.0):
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError('Install requirements-linux.txt in your venv for RS485') from exc
        self.timeout = timeout
        self.port = serial.Serial(
            port=device, baudrate=baud, bytesize=8, parity='N', stopbits=1,
            timeout=timeout, write_timeout=timeout, xonxoff=False,
            rtscts=False, dsrdtr=False, exclusive=True if os.name == 'posix' else None)
        try:
            self.port.reset_input_buffer()
        except BaseException:
            self.port.close()
            raise

    def write(self, data):
        if self.port.write(data) != len(data):
            raise OSError('Short serial write; close and reconnect')

    def read_some(self, remaining):
        self.port.timeout = min(self.timeout, remaining)
        first = self.port.read(1)
        if not first:
            raise TimeoutError('No complete RS485 reply before deadline')
        return first + self.port.read(min(4096, self.port.in_waiting))

    def close(self):
        self.port.close()


class HandRS485:
    """Vendor EB90/90EB framing, NOT Modbus RTU. Byte-offset addresses."""

    def __init__(self, uart, hand_id=1, timeout=1.0):
        if not 1 <= hand_id <= 254:
            raise ValueError('Device ID must be 1..254; broadcast is not allowed')
        self.uart, self.hand_id, self.timeout = uart, hand_id, timeout
        self.rx = bytearray()

    def close(self):
        self.uart.close()

    def transact(self, address, command, payload):
        body = bytes([self.hand_id, len(payload) + 3, command])
        body += struct.pack('<H', address) + payload
        packet = b'\xeb\x90' + body + bytes([sum(body) & 255])
        self.uart.write(packet)
        deadline = time.monotonic() + self.timeout
        while True:
            offset = self.rx.find(b'\x90\xeb')
            if offset < 0:
                # Preserve a partial header without growing on line noise.
                self.rx[:] = self.rx[-1:] if self.rx[-1:] == b'\x90' else b''
            else:
                del self.rx[:offset]
                if len(self.rx) >= 4:
                    length = self.rx[3] + 5
                    if not 8 <= length <= 260:
                        raise ValueError('Invalid RS485 frame length')
                    if len(self.rx) >= length:
                        reply = bytes(self.rx[:length])
                        del self.rx[:length]
                        if (reply[2] != self.hand_id or reply[4] != command or
                                reply[5:7] != struct.pack('<H', address) or
                                reply[-1] != sum(reply[2:-1]) & 255):
                            raise ValueError('RS485 ID/command/address/checksum mismatch')
                        return reply[7:-1]
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('RS485 transaction deadline exceeded')
            self.rx.extend(self.uart.read_some(remaining))

    def read_bytes(self, address, count):
        if not 1 <= count <= 250:
            raise ValueError('Read count must be 1..250 bytes')
        result = self.transact(address, 0x11, bytes([count]))
        if len(result) != count:
            raise ValueError('Unexpected RS485 register data length')
        return result

    def read(self, address, count):
        if not 1 <= count <= 125:
            raise ValueError('Read count must be 1..125 words')
        return list(struct.unpack('<' + 'H' * count, self.read_bytes(address, count * 2)))

    def write6(self, address, values):
        bounds = {1486: (-1, 1000), 1498: (0, 3000), 1522: (0, 1000)}
        if address not in bounds or len(values) != 6:
            raise ValueError('Only six-axis angle, speed and force-limit writes are allowed')
        low, high = bounds[address]
        if any(type(x) is not int or not low <= x <= high for x in values):
            raise ValueError('Out-of-range register value')
        if self.transact(address, 0x12, struct.pack('<6h', *values)) != b'\x01':
            raise RuntimeError('Device rejected the write')


def check_motion_state(state):
    if any(state['error_code']):
        raise RuntimeError('Actuator error; do not continue motion')
    if any(not 0 <= x <= 1000 for x in state['angle_raw']):
        raise RuntimeError('Unexpected angle; verify model and register map')
    if any(x >= 50 for x in state['temperature_C']):
        raise RuntimeError('Temperature at least 50 C; motion test refused')


def move_index(hand, before, timeout=3.0):
    """One 20-raw target; poll feedback, never command an automatic return."""
    check_motion_state(before)
    speed, force = hand.read(1522, 6), hand.read(1498, 6)
    if (any(not 0 <= x <= 1000 for x in speed) or
            any(not 0 <= x <= 3000 for x in force) or
            speed[3] <= 0 or force[3] <= 0):
        raise RuntimeError('Invalid or zero speed/force limit; no writes made')
    # Never raise an already lower positive index speed or force limit.
    speed[3], force[3] = min(speed[3], 100), min(force[3], 200)
    current = before['angle_raw'][3]
    target_raw = current + 20 if current <= 980 else current - 20
    target = [-1, -1, -1, target_raw, -1, -1]
    hand.write6(1522, speed)
    hand.write6(1498, force)
    hand.write6(1486, target)
    if hand.read(1486, 6)[3] != target_raw:
        raise RuntimeError('Target readback mismatch; inspect device before proceeding')
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        time.sleep(0.05)
        after = read_state(hand)
        check_motion_state(after)
        if abs(after['angle_raw'][3] - target_raw) <= 5:
            return {'index_target_raw': target_raw, 'feedback_within_5_raw': True,
                    'after': after, 'automatic_return': False,
                    'parameters_restored': False}
    raise TimeoutError('No feedback within target +/-5 raw; inspect before any further command')


def positive(value):
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError('Use a finite positive value')
    return result


def build_parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--transport', choices=['tcp', 'rs485'], default='tcp')
    p.add_argument('--ip', default='192.168.11.210')
    p.add_argument('--port', type=int, default=6000, help='TCP port, not a serial path')
    p.add_argument('--device', help='RS485 path, preferably /dev/serial/by-id/...')
    p.add_argument('--baud', type=int, default=115200)
    p.add_argument('--id', type=int, default=1, help='RS485 ID; TCP uses Unit ID 0xFF')
    p.add_argument('--timeout', type=positive, default=1.0)
    actions = p.add_mutually_exclusive_group()
    actions.add_argument('--move', action='store_true')
    actions.add_argument('--touch', choices=['resistive', 'capacitive'], help='TCP only')
    actions.add_argument('--measure', choices=['angle', 'state', 'resistive', 'capacitive'])
    p.add_argument('--confirm-safe', action='store_true', help='Required with --move')
    p.add_argument('--hz', type=positive, default=10.0)
    p.add_argument('--duration', type=positive, default=60.0)
    p.add_argument('--csv', default='hand_measurement_linux.csv')
    return p


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if not 1 <= args.port <= 65535 or not 1 <= args.id <= 254 or args.baud <= 0:
        parser.error('Invalid port, device ID or baud rate')
    if args.move and not args.confirm_safe:
        parser.error('--move requires --confirm-safe after checking power, fixture and clearance')
    if args.transport == 'rs485' and not args.device:
        parser.error('--transport rs485 requires --device /dev/serial/by-id/...')
    if args.transport == 'tcp' and args.device:
        parser.error('--device is only valid with --transport rs485')
    if args.transport == 'rs485' and (args.touch or args.measure in ('resistive', 'capacitive')):
        parser.error('Tactile examples require TCP; serial tactile is not validated')
    if args.measure and Path(args.csv).exists():
        parser.error('CSV already exists; choose a new path to preserve previous measurements')
    hand = None
    try:
        if args.transport == 'tcp':
            hand = HandTCP(args.ip, args.port, timeout=args.timeout)
        else:
            hand = HandRS485(SerialPort(args.device, args.baud, args.timeout),
                             args.id, args.timeout)
            reported_id = hand.read_bytes(1000, 1)[0]
            if reported_id != args.id:
                raise RuntimeError('ID register differs from requested device ID')
        if args.measure:
            measure(hand, args)
        elif args.touch:
            data = tactile(hand, args.touch)
            print(json.dumps({'tactile': data, 'host_receive_unix_ns': time.time_ns(),
                              'timestamp_source': 'host batch completion; no device timestamp'},
                             ensure_ascii=False, indent=2))
        else:
            state = read_state(hand)
            print(json.dumps({'transport': args.transport, 'state': state}, indent=2))
            if args.move:
                print(json.dumps(move_index(hand, state), indent=2))
        return 0
    except (OSError, ValueError, RuntimeError) as exc:
        print(f'{type(exc).__name__}: {exc}', file=sys.stderr)
        if args.move:
            print('No further writes or automatic return. Inspect the hand; use the external '
                  'power-disconnect procedure if needed. Closing a port is not an emergency stop.',
                  file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print('Interrupted; no automatic return or safety-stop command is sent.', file=sys.stderr)
        return 130
    finally:
        if hand is not None:
            hand.close()


if __name__ == '__main__':
    sys.exit(main())
