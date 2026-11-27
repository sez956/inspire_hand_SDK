"""Read-only by default. RH56DFTP legacy Modbus TCP, not RH56F1.

The device uses byte-offset start addresses even though Modbus counts words.
Based on SDK 2025_09_12; RH56DFTP-2L hardware checked on 2026-11-27.
Device sampling rates and out-of-range current semantics remain unverified.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import socket
import statistics
import struct
import time


class HandTCP:
    def __init__(self, ip, port=6000, timeout=1.0):
        self.sock = socket.create_connection((ip, port), timeout=timeout)
        self.sock.settimeout(timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.transaction = 0

    def close(self):
        self.sock.close()

    def _recv_exact(self, size):
        chunks = bytearray()
        while len(chunks) < size:
            part = self.sock.recv(size - len(chunks))
            if not part:
                raise ConnectionError('Device closed the connection')
            chunks.extend(part)
        return bytes(chunks)

    def request(self, pdu):
        self.transaction = (self.transaction + 1) & 0xFFFF
        tid = self.transaction
        packet = struct.pack('>HHHB', tid, 0, len(pdu) + 1, 0xFF) + pdu
        self.sock.sendall(packet)
        rx_tid, protocol, length, unit = struct.unpack('>HHHB', self._recv_exact(7))
        if rx_tid != tid or protocol != 0 or unit != 0xFF or not 2 <= length <= 254:
            raise ValueError('Invalid MBAP header; close and reconnect')
        result = self._recv_exact(length - 1)
        if result[0] & 0x80:
            raise RuntimeError(f'Modbus exception {result.hex()}')
        if result[0] != pdu[0]:
            raise ValueError('Unexpected Modbus function')
        return result

    def read(self, byte_address, count):
        if not 1 <= count <= 125:
            raise ValueError('Read count must be in 1..125 words')
        response = self.request(struct.pack('>BHH', 3, byte_address, count))
        if len(response) != 2 + count * 2 or response[1] != count * 2:
            raise ValueError('Incomplete register response')
        return list(struct.unpack('>' + 'H' * count, response[2:]))

    def write6(self, address, values):
        if len(values) != 6:
            raise ValueError('Exactly six values are required')
        bounds = {1486: (-1, 1000), 1498: (0, 3000), 1522: (0, 1000)}
        if address not in bounds:
            raise ValueError('Only angle, force-limit and speed groups may be written')
        low, high = bounds[address]
        if any(not low <= value <= high for value in values):
            raise ValueError('Value outside the selected register range')
        words = [value & 0xFFFF for value in values]
        pdu = struct.pack('>BHHB', 16, address, 6, 12) + struct.pack('>6H', *words)
        response = self.request(pdu)
        if response != struct.pack('>BHH', 16, address, 6):
            raise ValueError('Write acknowledgement mismatch')


def signed16(value):
    return value - 65536 if value & 0x8000 else value


def packed_bytes(words):
    return [byte for word in words for byte in (word & 255, word >> 8)]


def read_state(hand):
    start = time.perf_counter_ns()
    angles = hand.read(1546, 6)
    forces = [signed16(x) for x in hand.read(1582, 6)]
    current_words = hand.read(1594, 6)
    current_valid = [0 <= x <= 2000 for x in current_words]
    currents = [x if valid else None for x, valid in zip(current_words, current_valid)]
    errors = packed_bytes(hand.read(1606, 3))
    status = packed_bytes(hand.read(1612, 3))
    temperatures = packed_bytes(hand.read(1618, 3))
    return {
        'host_rx_unix_ns': time.time_ns(),
        'host_start_monotonic_ns': start,
        'host_end_monotonic_ns': time.perf_counter_ns(),
        'angle_raw': angles,
        'force_g_equivalent': forces,
        'force_N_equivalent': [round(x * 0.00980665, 4) for x in forces],
        'current_mA': currents,
        'current_raw_u16': current_words,
        'current_valid': current_valid,
        'current_signed_i16_candidate': [signed16(x) for x in current_words],
        'current_interpretation': '0..2000 mA documented; other raw words are invalid until firmware semantics confirmed',
        'error_code': errors,
        'status_code': status, 'temperature_C': temperatures,
        'timestamp_source': 'host; sequential reads; no device sample timestamp',
    }


def tactile(hand, variant):
    if variant == 'resistive':
        groups = [(3000, 185), (3370, 185), (3740, 185),
                  (4110, 185), (4480, 210), (4900, 112)]
    else:
        groups = [(base, 29) for base in (3000, 3058, 3116, 3174, 3232)]
    result = {}
    for base, total in groups:
        words = []
        for offset in range(0, total, 125):
            words.extend(hand.read(base + 2 * offset, min(125, total - offset)))
        if variant == 'resistive':
            result[str(base)] = words
        else:
            raw = b''.join(struct.pack('<H', w) for w in words)
            result[str(base)] = {
                'normal_force_vendor_units': struct.unpack_from('<f', raw, 32)[0],
                'tangential_force_vendor_units': struct.unpack_from('<f', raw, 40)[0],
                'raw_hex': raw.hex(),
                'checksum_verified': False,
            }
    return result


def measure(hand, args):
    # Measures successful response batches and host RTT, not sensor fresh frames.
    rows = []
    interval = 1.0 / args.hz
    start = time.perf_counter()
    deadline = start
    last_rx = None
    while time.perf_counter() - start < args.duration:
        sent = time.perf_counter_ns()
        if args.measure == 'angle':
            hand.read(1546, 6)
        elif args.measure == 'state':
            read_state(hand)
        elif args.measure in ('resistive', 'capacitive'):
            tactile(hand, args.measure)
        received = time.perf_counter_ns()
        now_s = received / 1e9
        rows.append({'seq': len(rows) + 1, 'tx_monotonic_ns': sent,
                     'rx_monotonic_ns': received,
                     'batch_rtt_ms': (received - sent) / 1e6,
                     'receive_interval_ms': '' if last_rx is None else (received-last_rx)/1e6,
                     'fresh_device_sample_verified': False})
        last_rx = received
        deadline += interval
        if deadline < now_s:
            deadline = now_s
        time.sleep(max(0.0, deadline - time.perf_counter()))
    if not rows:
        raise RuntimeError('No batches completed; use a longer duration')
    path = Path(args.csv)
    with path.open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    rtt = sorted(row['batch_rtt_ms'] for row in rows)
    span = (rows[-1]['rx_monotonic_ns'] - rows[0]['rx_monotonic_ns']) / 1e9
    result = {'responses': len(rows),
              'successful_batch_rate_Hz': (len(rows)-1)/span if span > 0 else None,
              'rtt_median_ms': statistics.median(rtt),
              'rtt_p95_ms': rtt[math.ceil(0.95*len(rtt))-1],
              'rtt_p99_ms': rtt[math.ceil(0.99*len(rtt))-1],
              'rtt_max_ms': max(rtt), 'csv': str(path),
              'device_refresh_rate_Hz': 'not established',
              'sensor_to_host_latency_ms': 'not established'}
    print(json.dumps(result, ensure_ascii=False, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ip', default='192.168.11.210')
    parser.add_argument('--port', type=int, default=6000)
    parser.add_argument('--move', action='store_true', help='One low-speed index-finger test')
    parser.add_argument('--measure', choices=['angle', 'state', 'resistive', 'capacitive'])
    parser.add_argument('--hz', type=float, default=10)
    parser.add_argument('--duration', type=float, default=60)
    parser.add_argument('--csv', default='hand_measurement.csv')
    args = parser.parse_args()
    if args.hz <= 0 or args.duration <= 0 or args.move and args.measure:
        parser.error('Positive rate/duration required; --move and --measure are exclusive')
    hand = HandTCP(args.ip, args.port)
    try:
        if args.measure:
            measure(hand, args)
            return
        before = read_state(hand)
        print(json.dumps(before, ensure_ascii=False, indent=2))
        if args.move:
            if any(before['error_code']):
                raise RuntimeError('Fix actuator errors before movement')
            current = before['angle_raw'][3]
            if not 0 <= current <= 1000:
                raise RuntimeError('Unexpected angle; verify model and register map')
            # Keep other axes' speed and force limits. No persistent SAVE writes.
            speed = hand.read(1522, 6)
            force = hand.read(1498, 6)
            speed[3], force[3] = 100, 200
            hand.write6(1522, speed)
            hand.write6(1498, force)
            target = [-1] * 6
            target[3] = current + 20 if current <= 980 else current - 20
            hand.write6(1486, target)
            print('Index target:', target[3])
            time.sleep(1)
            print(json.dumps(read_state(hand), ensure_ascii=False, indent=2))
    finally:
        hand.close()


if __name__ == '__main__':
    main()
