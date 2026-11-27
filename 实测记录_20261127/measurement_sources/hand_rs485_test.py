"""RH56DFTP serial verification through an already installed FTDI D2XX driver.

No EEPROM, IP, ID, flash or device baud-rate writes are performed.
"""
import argparse
import ctypes as c
import json
from pathlib import Path
import struct
import time


class WinSerial:
    """Synchronous Windows COM port with no third-party Python dependency."""
    class DCB(c.Structure):
        _fields_=[('length',c.c_uint32),('baud',c.c_uint32),('flags',c.c_uint32),
                  ('reserved',c.c_uint16),('xon_limit',c.c_uint16),('xoff_limit',c.c_uint16),
                  ('byte_size',c.c_ubyte),('parity',c.c_ubyte),('stop_bits',c.c_ubyte),
                  ('xon_char',c.c_char),('xoff_char',c.c_char),('error_char',c.c_char),
                  ('eof_char',c.c_char),('evt_char',c.c_char),('reserved1',c.c_uint16)]

    class Timeouts(c.Structure):
        _fields_=[(name,c.c_uint32) for name in ('interval','read_multiplier','read_constant',
                                               'write_multiplier','write_constant')]

    class COMSTAT(c.Structure):
        _fields_=[('flags',c.c_uint32),('in_queue',c.c_uint32),('out_queue',c.c_uint32)]

    def __init__(self,port='COM18',baud=115200):
        self.dll=c.WinDLL('kernel32',use_last_error=True)
        self.original_latency=None
        self.dll.CreateFileW.argtypes=[c.c_wchar_p,c.c_uint32,c.c_uint32,c.c_void_p,
                                      c.c_uint32,c.c_uint32,c.c_void_p]
        self.dll.CreateFileW.restype=c.c_void_p
        for name,args in {
            'CloseHandle':[c.c_void_p],
            'GetCommState':[c.c_void_p,c.POINTER(self.DCB)],
            'SetCommState':[c.c_void_p,c.POINTER(self.DCB)],
            'SetCommTimeouts':[c.c_void_p,c.POINTER(self.Timeouts)],
            'PurgeComm':[c.c_void_p,c.c_uint32],
            'ClearCommError':[c.c_void_p,c.POINTER(c.c_uint32),c.POINTER(self.COMSTAT)],
            'ReadFile':[c.c_void_p,c.c_void_p,c.c_uint32,c.POINTER(c.c_uint32),c.c_void_p],
            'WriteFile':[c.c_void_p,c.c_void_p,c.c_uint32,c.POINTER(c.c_uint32),c.c_void_p],
        }.items():
            getattr(self.dll,name).argtypes=args
            getattr(self.dll,name).restype=c.c_int
        self.handle=self.dll.CreateFileW('\\\\.\\'+port,0xC0000000,0,None,3,0,None)
        if self.handle==c.c_void_p(-1).value:
            raise c.WinError(c.get_last_error())
        try:
            settings=self.DCB();settings.length=c.sizeof(settings)
            self.check(self.dll.GetCommState(self.handle,c.byref(settings)))
            settings.baud=baud;settings.byte_size=8;settings.parity=0;settings.stop_bits=0
            settings.flags=1
            self.check(self.dll.SetCommState(self.handle,c.byref(settings)))
            timeouts=self.Timeouts(0xFFFFFFFF,0,400,0,400)
            self.check(self.dll.SetCommTimeouts(self.handle,c.byref(timeouts)))
            self.check(self.dll.PurgeComm(self.handle,0x000C))
        except BaseException:
            self.close();raise

    @staticmethod
    def check(result):
        if not result:raise c.WinError(c.get_last_error())

    def write(self,data):
        buffer=c.create_string_buffer(data);written=c.c_uint32()
        self.check(self.dll.WriteFile(self.handle,buffer,len(data),c.byref(written),None))
        if written.value!=len(data):raise OSError('Short COM write')

    def read_some(self):
        buffer=c.create_string_buffer(4096);received=c.c_uint32()
        # Wait for one byte, then drain only bytes already queued. Asking for
        # 4096 bytes would add the configured total timeout to a short reply.
        self.check(self.dll.ReadFile(self.handle,buffer,1,c.byref(received),None))
        if not received.value:raise TimeoutError('No COM reply within 400 ms')
        first=buffer.raw[:received.value]
        errors=c.c_uint32();status=self.COMSTAT()
        self.check(self.dll.ClearCommError(self.handle,c.byref(errors),c.byref(status)))
        if errors.value:raise OSError(f'UART communication error bits: {errors.value}')
        queued=min(4096,status.in_queue)
        if queued:
            self.check(self.dll.ReadFile(self.handle,buffer,queued,c.byref(received),None))
            first+=buffer.raw[:received.value]
        return first

    def close(self):
        if self.handle is not None:
            self.dll.CloseHandle(self.handle);self.handle=None


class FTDI:
    def __init__(self, serial='REDACTED_ADAPTER_SN', baud=115200, latency=None):
        self.dll = c.WinDLL(r'C:\Windows\System32\ftd2xx.dll')
        self.handle = c.c_void_p()
        self.dll.FT_OpenEx.argtypes = [c.c_void_p,c.c_ulong,c.POINTER(c.c_void_p)]
        for name,args in {
            'FT_Close':[c.c_void_p],
            'FT_SetBaudRate':[c.c_void_p,c.c_ulong],
            'FT_SetDataCharacteristics':[c.c_void_p,c.c_ubyte,c.c_ubyte,c.c_ubyte],
            'FT_SetFlowControl':[c.c_void_p,c.c_ushort,c.c_ubyte,c.c_ubyte],
            'FT_SetTimeouts':[c.c_void_p,c.c_ulong,c.c_ulong],
            'FT_GetLatencyTimer':[c.c_void_p,c.POINTER(c.c_ubyte)],
            'FT_SetLatencyTimer':[c.c_void_p,c.c_ubyte],
            'FT_Purge':[c.c_void_p,c.c_ulong],
            'FT_GetQueueStatus':[c.c_void_p,c.POINTER(c.c_ulong)],
            'FT_Write':[c.c_void_p,c.c_void_p,c.c_ulong,c.POINTER(c.c_ulong)],
            'FT_Read':[c.c_void_p,c.c_void_p,c.c_ulong,c.POINTER(c.c_ulong)],
        }.items():
            function=getattr(self.dll,name);function.argtypes=args;function.restype=c.c_ulong
        self.check(self.dll.FT_OpenEx(c.cast(c.c_char_p(serial.encode('ascii')),c.c_void_p),1,c.byref(self.handle)), 'FT_OpenEx')
        self.original_latency=None
        try:
            self.call('FT_SetBaudRate',baud)
            self.call('FT_SetDataCharacteristics',8,0,0)
            self.call('FT_SetFlowControl',0,0,0)
            self.call('FT_SetTimeouts',400,400)
            value=c.c_ubyte();self.call('FT_GetLatencyTimer',c.byref(value))
            self.original_latency=value.value
            if latency is not None:self.set_latency(latency)
            self.call('FT_Purge',3)
        except BaseException:
            self.close();raise

    @staticmethod
    def check(status,name):
        if status:raise OSError(f'{name}: FT_STATUS={status}')

    def call(self,name,*args):
        self.check(getattr(self.dll,name)(self.handle,*args),name)

    def set_latency(self,value):
        self.call('FT_SetLatencyTimer',value)

    def write(self,data):
        buffer=c.create_string_buffer(data);count=c.c_ulong()
        self.call('FT_Write',buffer,len(data),c.byref(count))
        if count.value!=len(data):raise OSError('Short FTDI write')

    def read_some(self):
        queued=c.c_ulong();self.call('FT_GetQueueStatus',c.byref(queued))
        size=min(4096,max(1,queued.value));buffer=c.create_string_buffer(size);count=c.c_ulong()
        self.call('FT_Read',buffer,size,c.byref(count))
        if not count.value:raise TimeoutError('No UART reply within 400 ms')
        return buffer.raw[:count.value]

    def close(self):
        if self.handle.value:
            try:
                if self.original_latency is not None:self.set_latency(self.original_latency)
            finally:
                self.dll.FT_Close(self.handle);self.handle=c.c_void_p()


class SerialHand:
    def __init__(self,uart,hand_id=1):
        self.uart=uart;self.hand_id=hand_id;self.rx=bytearray();self.history=[]

    def transact(self,address,command,payload):
        body=bytes([self.hand_id,len(payload)+3,command])+struct.pack('<H',address)+payload
        packet=b'\xeb\x90'+body+bytes([sum(body)&255])
        start=time.perf_counter_ns();self.uart.write(packet)
        while True:
            offset=self.rx.find(b'\x90\xeb')
            if offset>=0:
                if offset:del self.rx[:offset]
                if len(self.rx)>=4:
                    length=self.rx[3]+5
                    if length<8 or length>260:raise ValueError('Invalid response length')
                    if len(self.rx)>=length:
                        response=bytes(self.rx[:length]);del self.rx[:length]
                        end=time.perf_counter_ns()
                        record={'address':address,'command':command,'tx_hex':packet.hex(),
                                'rx_hex':response.hex(),'tx_monotonic_ns':start,
                                'rx_monotonic_ns':end,'rtt_ms':(end-start)/1e6}
                        self.history.append(record)
                        if (response[2]!=self.hand_id or response[4]!=command or
                            response[5:7]!=struct.pack('<H',address) or
                            response[-1]!=(sum(response[2:-1])&255)):
                            raise ValueError(f'ID/command/address/checksum mismatch: {response.hex()}')
                        return response[7:-1]
            self.rx.extend(self.uart.read_some())

    def read_bytes(self,address,count):
        if not 1<=count<=250:raise ValueError('Serial byte count outside 1..250')
        data=self.transact(address,0x11,bytes([count]))
        if len(data)!=count:raise ValueError(f'Expected {count} bytes, got {len(data)}')
        return data

    def read_words(self,address,count,signed=False):
        return list(struct.unpack('<'+('h' if signed else 'H')*count,self.read_bytes(address,count*2)))

    def write6(self,address,values):
        ranges={1486:(-1,1000),1498:(-1,3000),1522:(-1,1000)}
        if address not in ranges or len(values)!=6:raise ValueError('Unsupported write')
        low,high=ranges[address]
        if any(not low<=x<=high for x in values):raise ValueError('Out-of-range write')
        reply=self.transact(address,0x12,struct.pack('<6h',*values))
        if reply!=b'\x01':raise RuntimeError(f'Write not accepted: {reply.hex()}')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--serial',default='REDACTED_ADAPTER_SN')
    p.add_argument('--baud',type=int,default=115200)
    p.add_argument('--id',type=int,default=1)
    p.add_argument('--transport',choices=['com','d2xx'],default='com')
    p.add_argument('--port',default='COM18')
    p.add_argument('--out',required=True)
    args=p.parse_args()
    out=Path(args.out);out.parent.mkdir(parents=True,exist_ok=True)
    result={'declared_model':'RH56DFTP-2L','transport':args.transport+' / vendor RS485',
            'port':args.port,
            'adapter_serial':args.serial,'baud':args.baud,'hand_id':args.id,
            'device_serial_number':'not established','motion_commands_sent':False}
    uart=None;hand=None
    try:
        uart=WinSerial(args.port,args.baud) if args.transport=='com' else FTDI(args.serial,args.baud)
        hand=SerialHand(uart,args.id)
        result['ftdi_original_latency_ms']=uart.original_latency
        result['id_raw_hex']=hand.read_bytes(1000,1).hex()
        result['angle_raw']=hand.read_words(1546,6)
        result['force_g_equivalent']=hand.read_words(1582,6,True)
        result['current_mA']=hand.read_words(1594,6)
        result['error_code']=list(hand.read_bytes(1606,6))
        result['status_code']=list(hand.read_bytes(1612,6))
        result['temperature_C']=list(hand.read_bytes(1618,6))
        result['speed_set']=hand.read_words(1522,6)
        result['force_limit_set']=hand.read_words(1498,6)
        result['ok']=True
    except Exception as exc:
        result['ok']=False;result['error']=f'{type(exc).__name__}: {exc}'
    finally:
        result['transactions']=hand.history if hand else []
        if uart:uart.close()
        out.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
