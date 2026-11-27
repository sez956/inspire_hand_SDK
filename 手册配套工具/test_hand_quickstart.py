import contextlib
import io
import socket
import struct
import threading
import unittest
from unittest.mock import patch

import hand_quickstart as handmod


def recv_exact(sock, size):
    data = bytearray()
    while len(data) < size:
        part = sock.recv(size - len(data))
        if not part:
            raise EOFError
        data.extend(part)
    return bytes(data)


@contextlib.contextmanager
def simulated_hand(transform=None):
    client, server = socket.socketpair()
    client.settimeout(1)
    server.settimeout(1)
    instance = handmod.HandTCP.__new__(handmod.HandTCP)
    instance.sock = client
    instance.transaction = 0
    requests = []
    errors = []

    def respond():
        try:
            while True:
                header = recv_exact(server, 7)
                tid, proto, length, unit = struct.unpack('>HHHB', header)
                pdu = recv_exact(server, length - 1)
                requests.append((header, pdu))
                if pdu[0] == 3:
                    _, address, count = struct.unpack('>BHH', pdu)
                    table = {1546: [100, 200, 300, 400, 500, 600],
                             1582: [0xFFFF, 0x8000, 0, 1, 4000, 32767],
                             1594: [1, 2, 3, 4, 5, 6],
                             1606: [0x0201, 0x0403, 0x0605],
                             1612: [0x0201, 0x0302, 0x0705],
                             1618: [0x1A19, 0x1C1B, 0x1E1D]}
                    values = table.get(address, [123] * count)
                    body = bytes([3, count * 2]) + struct.pack('>'+'H'*count, *values)
                else:
                    body = pdu[:5]
                packet = struct.pack('>HHHB', tid, proto, len(body)+1, unit) + body
                if transform:
                    packet = transform(packet)
                # Deliberately split headers and payloads across send calls.
                server.sendall(packet[:3])
                server.sendall(packet[3:8])
                server.sendall(packet[8:])
        except (EOFError, BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:
            errors.append(exc)
        finally:
            server.close()

    worker = threading.Thread(target=respond)
    worker.start()
    try:
        yield instance, requests
    finally:
        client.close()
        worker.join(timeout=2)
        if errors:
            raise errors[0]


class ProtocolTests(unittest.TestCase):
    def test_fragmented_read_and_mbap(self):
        with simulated_hand() as (hand, requests):
            self.assertEqual(hand.read(1546, 6), [100,200,300,400,500,600])
            self.assertEqual(requests[0][0], bytes.fromhex('000100000006ff'))
            self.assertEqual(requests[0][1], bytes.fromhex('03060a0006'))

    def test_signed_force_and_packed_status(self):
        with simulated_hand() as (hand, requests):
            state = handmod.read_state(hand)
            self.assertEqual(state['force_g_equivalent'][:2], [-1,-32768])
            self.assertEqual(state['temperature_C'], [25,26,27,28,29,30])
            self.assertEqual(state['error_code'], [1,2,3,4,5,6])
            self.assertEqual(state['status_code'], [1,2,2,3,5,7])
            self.assertEqual(len(requests), 6)

    def test_mask_serialization_and_bounds(self):
        with simulated_hand() as (hand, requests):
            hand.write6(1486, [-1,-1,-1,420,-1,-1])
            self.assertEqual(requests[0][1], bytes.fromhex('1005ce00060cffffffffffff01a4ffffffff'))
            with self.assertRaises(ValueError):
                hand.write6(1486, [1001]*6)

    def test_out_of_range_current_is_not_a_physical_value(self):
        class FakeHand:
            def read(self,address,count):
                if address==1594:return [0,2000,2001,65483,65535,100]
                if address==1546:return [500]*6
                return [0]*count
        state=handmod.read_state(FakeHand())
        self.assertEqual(state['current_mA'],[0,2000,None,None,None,100])
        self.assertEqual(state['current_raw_u16'][3],65483)
        self.assertEqual(state['current_signed_i16_candidate'][3],-53)
        self.assertFalse(state['current_valid'][3])

    def test_full_resistive_address_steps(self):
        with simulated_hand() as (hand, requests):
            result = handmod.tactile(hand, 'resistive')
            self.assertEqual(sum(len(x) for x in result.values()), 1062)
            actual = [struct.unpack('>BHH', pdu)[1:] for _,pdu in requests]
            self.assertEqual(actual, [(3000,125),(3250,60),(3370,125),(3620,60),
                                      (3740,125),(3990,60),(4110,125),(4360,60),
                                      (4480,125),(4730,85),(4900,112)])

    def test_wrong_transaction_rejected(self):
        with simulated_hand(lambda packet: b'\x00\x09'+packet[2:]) as (hand, _):
            with self.assertRaisesRegex(ValueError,'MBAP'):
                hand.read(1546,6)

    def test_modbus_exception_rejected(self):
        def exception(packet):
            return packet[:4] + bytes.fromhex('0003ff8302')
        with simulated_hand(exception) as (hand, _):
            with self.assertRaisesRegex(RuntimeError,'exception'):
                hand.read(1546,6)

    def test_default_cli_is_read_only(self):
        with simulated_hand() as (hand, requests):
            with patch.object(handmod,'HandTCP',return_value=hand):
                with patch('sys.argv',['hand_quickstart.py']):
                    with contextlib.redirect_stdout(io.StringIO()):
                        handmod.main()
            self.assertTrue(all(pdu[0]==3 for _,pdu in requests))


if __name__=='__main__':
    unittest.main(verbosity=2)
