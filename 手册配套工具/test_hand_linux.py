"""Offline tests. POSIX PTY and localhost TCP only; never open real hardware."""
import contextlib
import io
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import threading
import time
import unittest
from unittest.mock import patch

import hand_linux as linux
from hand_quickstart import read_state
from test_hand_quickstart import simulated_hand, recv_exact


def response(address, command, data, hand_id=1):
    body = bytes([hand_id, len(data) + 3, command]) + struct.pack('<H', address) + data
    return b'\x90\xeb' + body + bytes([sum(body) & 255])


class FakePort:
    def __init__(self, parts):
        self.parts, self.writes = list(parts), []

    def write(self, packet):
        self.writes.append(packet)

    def read_some(self, remaining):
        if not self.parts:
            raise TimeoutError('simulated timeout')
        return self.parts.pop(0)

    def close(self):
        pass


class MotionHand:
    def __init__(self, angle=860, errors=False, hot=False, reached=True):
        self.index, self.errors, self.hot, self.reached = angle, errors, hot, reached
        self.writes = []
        self.speed, self.force, self.target = [1000]*6, [2000]*6, [angle]*6

    def read(self, address, count):
        if address == 1546:
            return [600, 700, 800, self.index, 900, 950]
        if address == 1522:
            return list(self.speed)
        if address == 1498:
            return list(self.force)
        if address == 1486:
            return list(self.target)
        if address == 1606:
            return [1 if self.errors else 0, 0, 0]
        if address == 1618:
            return [0x3232 if self.hot else 0x1919]*3
        return [0]*count

    def write6(self, address, values):
        self.writes.append((address, list(values)))
        if address == 1486:
            self.target = list(values)
            if self.reached:
                self.index = values[3]

    def close(self):
        pass


class LinuxTests(unittest.TestCase):
    def test_fragmented_rs485_read(self):
        reply = response(1546, 0x11, struct.pack('<6H', 1, 2, 3, 4, 5, 6))
        uart = FakePort([b'noise'+reply[:1], reply[1:4], reply[4:]])
        self.assertEqual(linux.HandRS485(uart).read(1546, 6), [1, 2, 3, 4, 5, 6])
        self.assertEqual(uart.writes[0].hex(), 'eb900104110a060c32')

    def test_rs485_checksum_rejected(self):
        reply = bytearray(response(1546, 0x11, b'\x01\x00'))
        reply[-1] ^= 1
        with self.assertRaisesRegex(ValueError, 'checksum'):
            linux.HandRS485(FakePort([reply])).read(1546, 1)

    def test_wrong_id_rejected(self):
        reply = response(1546, 0x11, b'\x01\x00', 2)
        with self.assertRaises(ValueError):
            linux.HandRS485(FakePort([reply])).read(1546, 1)

    def test_wrong_address_and_command_rejected(self):
        for address, cmd in [(1548, 0x11), (1546, 0x12)]:
            with self.subTest(address=address, cmd=cmd), self.assertRaises(ValueError):
                linux.HandRS485(FakePort([response(address, cmd, b'\x01\x00')])).read(1546, 1)

    def test_short_payload_rejected(self):
        with self.assertRaisesRegex(ValueError, 'data length'):
            linux.HandRS485(FakePort([response(1546, 0x11, b'\x01')])).read(1546, 1)

    def test_rs485_write_and_mask(self):
        uart = FakePort([response(1486, 0x12, b'\x01')])
        hand = linux.HandRS485(uart)
        hand.write6(1486, [-1, -1, -1, 880, -1, -1])
        self.assertEqual(uart.writes[0][7:19], struct.pack('<6h', -1, -1, -1, 880, -1, -1))
        with self.assertRaises(ValueError):
            hand.write6(1486, [1001]*6)
        with self.assertRaises(ValueError):
            hand.write6(1000, [1]*6)

    def test_rejected_write(self):
        with self.assertRaises(RuntimeError):
            linux.HandRS485(FakePort([response(1486, 0x12, b'\x00')])).write6(1486, [1]*6)

    def test_timeout(self):
        with self.assertRaises(TimeoutError):
            linux.HandRS485(FakePort([])).read(1546, 6)

    def test_noisy_serial_stream_has_deadline(self):
        class Noise(FakePort):
            def read_some(self, remaining):
                return b'x'*4096
        hand = linux.HandRS485(Noise([]), timeout=0.01)
        with self.assertRaises(TimeoutError):
            hand.read(1546, 6)
        self.assertLessEqual(len(hand.rx), 4096)

    def test_default_tcp_cli_is_read_only(self):
        with simulated_hand() as (hand, requests):
            with patch.object(linux, 'HandTCP', return_value=hand):
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(linux.main([]), 0)
            self.assertTrue(all(pdu[0] == 3 for _, pdu in requests))

    def test_unsafe_arguments_rejected_before_connect(self):
        cases = [['--move'], ['--transport', 'rs485'], ['--hz', 'nan'],
                 ['--duration', 'inf'], ['--id', '0'], ['--port', '0'],
                 ['--transport', 'rs485', '--device', '/dev/fake', '--touch', 'resistive'],
                 ['--move', '--measure', 'angle']]
        for args in cases:
            with self.subTest(args=args), patch.object(linux, 'HandTCP') as connect:
                with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    linux.main(args)
                connect.assert_not_called()

    def test_motion_targets_index_only_and_preserves_others(self):
        hand = MotionHand()
        result = linux.move_index(hand, read_state(hand))
        self.assertTrue(result['feedback_within_5_raw'])
        self.assertEqual(hand.writes, [(1522, [1000,1000,1000,100,1000,1000]),
                                       (1498, [2000,2000,2000,200,2000,2000]),
                                       (1486, [-1,-1,-1,880,-1,-1])])

    def test_motion_respects_existing_lower_limits(self):
        hand = MotionHand(angle=990)
        hand.speed[3], hand.force[3] = 50, 100
        linux.move_index(hand, read_state(hand))
        self.assertEqual(hand.writes[0][1][3], 50)
        self.assertEqual(hand.writes[1][1][3], 100)
        self.assertEqual(hand.writes[2][1][3], 970)

    def test_error_or_hot_or_zero_limit_refuses_motion(self):
        for hand in [MotionHand(errors=True), MotionHand(hot=True), MotionHand(angle=1001)]:
            with self.assertRaises(RuntimeError):
                linux.move_index(hand, read_state(hand))
            self.assertEqual(hand.writes, [])
        hand = MotionHand()
        hand.speed[3] = 0
        with self.assertRaises(RuntimeError):
            linux.move_index(hand, read_state(hand))
        self.assertEqual(hand.writes, [])

    def test_motion_timeout_is_not_success(self):
        hand = MotionHand(reached=False)
        with self.assertRaises(TimeoutError):
            linux.move_index(hand, read_state(hand), timeout=0.06)
        self.assertEqual(len(hand.writes), 3)

    def test_posix_pty_with_real_pyserial(self):
        if os.name != 'posix':
            self.skipTest('POSIX PTY test runs on Linux')
        import pty
        master, slave = pty.openpty()
        device = os.ttyname(slave)
        uart = linux.SerialPort(device)
        errors = []

        def respond():
            try:
                packet = bytearray()
                while len(packet) < 9:
                    packet.extend(os.read(master, 100))
                self.assertEqual(bytes(packet), bytes.fromhex('eb900104110a060c32'))
                reply = response(1546, 0x11, struct.pack('<6H', 100, 200, 300, 400, 500, 600))
                os.write(master, reply[:3])
                time.sleep(0.005)
                os.write(master, reply[3:])
            except Exception as exc:
                errors.append(exc)

        worker = threading.Thread(target=respond, daemon=True)
        worker.start()
        try:
            self.assertEqual(linux.HandRS485(uart).read(1546, 6), [100,200,300,400,500,600])
        finally:
            uart.close()
            os.close(master)
            os.close(slave)
            worker.join(timeout=2)
        if errors:
            raise errors[0]

    def test_tcp_cli_against_localhost_mock(self):
        with socket.socket() as listener:
            listener.bind(('127.0.0.1', 0))
            listener.listen(1)
            listener.settimeout(5)
            port = listener.getsockname()[1]
            errors, functions = [], []

            def respond():
                try:
                    conn, _ = listener.accept()
                    with conn:
                        conn.settimeout(2)
                        for _ in range(6):
                            tid, proto, length, unit = struct.unpack('>HHHB', recv_exact(conn, 7))
                            pdu = recv_exact(conn, length-1)
                            functions.append(pdu[0])
                            _, address, count = struct.unpack('>BHH', pdu)
                            values = [500]*count if address == 1546 else [0]*count
                            data = bytes([3, count*2]) + struct.pack('>'+'H'*count, *values)
                            conn.sendall(struct.pack('>HHHB', tid, proto, len(data)+1, unit)+data)
                except Exception as exc:
                    errors.append(exc)

            worker = threading.Thread(target=respond, daemon=True)
            worker.start()
            result = subprocess.run([sys.executable, '-B', str(Path(linux.__file__)),
                                     '--ip', '127.0.0.1', '--port', str(port)],
                                    capture_output=True, text=True, timeout=8)
            worker.join(timeout=3)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(functions, [3]*6)
            self.assertIn('host_rx_unix_ns', result.stdout)
            if errors:
                raise errors[0]


if __name__ == '__main__':
    unittest.main(verbosity=2)
