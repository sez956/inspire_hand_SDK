"""Offline checks only: never open a hardware connection."""
import csv
import io
import struct
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from hand_rs485_test import SerialHand
import hardware_suite as suite


class FakeUART:
    def __init__(self,address=1546,data=None,corrupt=False,wrong_id=False):
        self.written=[]
        data=struct.pack('<6H',100,200,300,400,500,600) if data is None else data
        body=bytes([2 if wrong_id else 1,len(data)+3,0x11])+struct.pack('<H',address)+data
        reply=b'\x90\xeb'+body+bytes([(sum(body)+int(corrupt))&255])
        self.parts=[b'noise'+reply[:3],reply[3:8],reply[8:]]

    def write(self,data):self.written.append(data)

    def read_some(self):
        if not self.parts:raise TimeoutError('simulated timeout')
        return self.parts.pop(0)


class MeasurementTests(unittest.TestCase):
    def test_uart_fragmented_packet_and_checksum(self):
        uart=FakeUART();hand=SerialHand(uart,1)
        self.assertEqual(hand.read_words(1546,6),[100,200,300,400,500,600])
        self.assertEqual(uart.written[0].hex(),'eb900104110a060c32')

    def test_uart_wrong_checksum_rejected(self):
        with self.assertRaises(ValueError):SerialHand(FakeUART(corrupt=True),1).read_words(1546,6)

    def test_uart_wrong_id_rejected(self):
        with self.assertRaises(ValueError):SerialHand(FakeUART(wrong_id=True),1).read_words(1546,6)

    def test_uart_signed_words(self):
        uart=FakeUART(data=struct.pack('<6h',-1,-32768,0,1,4000,32767))
        self.assertEqual(SerialHand(uart,1).read_words(1546,6,True)[:2],[-1,-32768])

    def test_parameter_masks_not_accepted_without_documented_support(self):
        uart=FakeUART();hand=SerialHand(uart,1)
        for address in (1498,1522):
            with self.assertRaises(ValueError):hand.write6(address,[-1]*6)
        self.assertEqual(uart.written,[])

    def test_percentiles_are_nearest_rank(self):
        self.assertEqual(suite.quantile(list(range(1,101)),.95),95)
        self.assertEqual(suite.quantile([9],.99),9)
        self.assertIsNone(suite.quantile([],.5))

    def test_trial_records_failure_without_pretending_completed(self):
        with tempfile.TemporaryDirectory() as temp:
            def broken():raise TimeoutError('offline failure')
            with patch.object(suite,'OUT',Path(temp)),patch('sys.stdout',io.StringIO()):
                result,last=suite.trial('offline_failure',broken,10,.01,'angle')
            self.assertFalse(result['completed']);self.assertFalse(result['rate_pass'])
            self.assertEqual(result['samples'],0);self.assertEqual(len(result['errors']),1)

    def test_trial_does_not_claim_device_freshness(self):
        with tempfile.TemporaryDirectory() as temp:
            with patch.object(suite,'OUT',Path(temp)),patch('sys.stdout',io.StringIO()):
                result,last=suite.trial('offline_success',lambda:[1,2,3],None,.002,'angle')
            self.assertTrue(result['completed']);self.assertFalse(result['device_sample_rate_verified'])
            self.assertEqual(result['payload_changes'],0)
            with (Path(temp)/'offline_success.csv').open(encoding='utf-8-sig',newline='') as stream:
                first=next(csv.DictReader(stream))
            self.assertEqual(first['device_new_sample_verified'],'False')


if __name__=='__main__':unittest.main()
