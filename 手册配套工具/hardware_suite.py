"""Reproducible RH56DFTP measurements. Real hardware; bounded index motion only.

All rates describe successful host transactions/batches, not device sample rate.
The controls phase repeats an unchanged target; it is not motion-bandwidth testing.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import platform
import statistics
import time
from datetime import datetime, timezone, timedelta

from hand_quickstart import HandTCP, read_state, tactile
from hand_rs485_test import WinSerial, SerialHand

WORK=Path(__file__).parent
OUT=WORK/'hardware_test_20261127_COM18'
OUT.mkdir(exist_ok=True)


def save(name,value):
    (OUT/name).write_text(json.dumps(value,ensure_ascii=False,indent=2),encoding='utf-8')


def quantile(values,q):
    return sorted(values)[max(0,math.ceil(q*len(values))-1)] if values else None


def open_hand():
    return HandTCP('192.168.11.210',6000,timeout=1.0)


def state_ok(state):
    if any(state['error_code']):
        save('anomaly_state_'+str(time.time_ns())+'.json',state)
        raise RuntimeError('Actuator error: '+str(state['error_code']))
    if max(state['temperature_C'])>=60:
        save('anomaly_state_'+str(time.time_ns())+'.json',state)
        raise RuntimeError('Project test cutoff: 60 C')
    if any(not 0<=x<=1000 for x in state['angle_raw']):raise RuntimeError('Unexpected angle range')


def trial(name,operation,hz,duration,kind,request_count=1,full_payload=False):
    print(json.dumps({'event':'trial_start','name':name,'target_hz':hz,'seconds':duration}),flush=True)
    periods=[];rtts=[];errors=[];changes=0;last_payload=None;last_rx=None;overruns=0
    started=time.perf_counter();due=started;sequence=0
    path=OUT/(name+'.csv')
    first_rx=None;last=None
    fields=['seq','tx_monotonic_ns','rx_monotonic_ns','batch_rtt_ms','receive_interval_ms',
            'payload_changed','device_new_sample_verified','payload_sha256','payload_json']
    with path.open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
        while time.perf_counter()-started<duration:
            if hz:time.sleep(max(0,due-time.perf_counter()))
            tx=time.perf_counter_ns()
            try:value=operation()
            except Exception as exc:
                errors.append({'seq':sequence+1,'error':f'{type(exc).__name__}: {exc}'})
                break
            rx=time.perf_counter_ns();sequence+=1
            encoded=json.dumps(value,sort_keys=True,separators=(',',':')).encode()
            digest=hashlib.sha256(encoded).hexdigest()
            changed=last_payload is not None and digest!=last_payload
            changes+=int(changed);last_payload=digest
            rtt=(rx-tx)/1e6;rtts.append(rtt)
            period='' if last_rx is None else (rx-last_rx)/1e6
            if last_rx is not None:periods.append(period)
            first_rx=rx if first_rx is None else first_rx;last_rx=rx;last=value
            writer.writerow({'seq':sequence,'tx_monotonic_ns':tx,'rx_monotonic_ns':rx,
                             'batch_rtt_ms':rtt,'receive_interval_ms':period,
                             'payload_changed':changed,'device_new_sample_verified':False,
                             'payload_sha256':digest,
                             'payload_json':encoded.decode() if full_payload or sequence<=3 else ''})
            if hz:
                due+=1/hz
                if due<time.perf_counter():
                    overruns+=1;due=time.perf_counter()
    elapsed=time.perf_counter()-started
    rate=(sequence-1)/((last_rx-first_rx)/1e9) if sequence>1 else None
    result={'name':name,'kind':kind,'transport':'Modbus TCP' if not name.startswith('serial_') else 'RS485 COM18',
            'target_hz':hz,'duration_s_requested':duration,'elapsed_s':elapsed,'samples':sequence,
            'request_count_per_batch':request_count,'response_batch_Hz':rate,
            'rtt_p50_ms':quantile(rtts,.5),'rtt_p95_ms':quantile(rtts,.95),
            'rtt_p99_ms':quantile(rtts,.99),'rtt_max_ms':max(rtts) if rtts else None,
            'interval_p50_ms':quantile(periods,.5),'interval_p95_ms':quantile(periods,.95),
            'interval_p99_ms':quantile(periods,.99),'interval_max_ms':max(periods) if periods else None,
            'overrun_count':overruns,'errors':errors,'payload_changes':changes,
            'device_sample_rate_verified':False,'sensor_to_host_latency_verified':False,
            'raw_csv':path.name,'completed':not errors and elapsed>=duration,
            'rate_pass':not errors and rate is not None and (not hz or .98*hz<=rate<=1.02*hz)}
    save(name+'.json',result)
    print(json.dumps({'event':'trial_end',**result},ensure_ascii=False),flush=True)
    return result,last


def feedback_operation(hand,kind):
    if kind=='angle':return lambda:hand.read(1546,6),1
    if kind=='state':
        def read():
            state=read_state(hand)
            state_ok(state)
            return {k:v for k,v in state.items() if k in ('angle_raw','force_g_equivalent','current_mA','error_code','status_code','temperature_C')}
        return read,6
    if kind=='touch':
        def read_touch():
            raw=tactile(hand,'resistive')
            if sum(len(v) for v in raw.values())!=1062:raise RuntimeError('Wrong tactile size')
            if any(not 0<=value<=4096 for values in raw.values() for value in values):
                raise RuntimeError('Tactile outside manual range')
            return raw
        return read_touch,11
    raise ValueError(kind)


def motion():
    hand=open_hand();records=[];result={'test':'low_speed_index_only','index':3,'raw_step':20,
                                     'user_confirmed_clearance':True,'serial_number_not_verified':True}
    original_speed=None;original_force=None;last_angle=None;changed=False
    try:
        before=read_state(hand);state_ok(before);result['before']=before
        original_speed=hand.read(1522,6);original_force=hand.read(1498,6)
        result['original_speed']=original_speed;result['original_force']=original_force
        speed=original_speed.copy();force=original_force.copy();speed[3]=100;force[3]=200
        hand.write6(1522,speed);hand.write6(1498,force);changed=True
        start_angle=before['angle_raw'][3]
        target=start_angle+20 if start_angle<=980 else start_angle-20
        command=[-1]*6;command[3]=target
        t0=time.perf_counter_ns();hand.write6(1486,command);ack=time.perf_counter_ns()
        result['command_target']=command;result['command_rtt_ms']=(ack-t0)/1e6
        first_change=None;first_near=None
        limit=time.perf_counter()+2.5
        while time.perf_counter()<limit:
            state=read_state(hand);state_ok(state);last_angle=state['angle_raw'][3]
            now=time.perf_counter_ns()
            delta=abs(last_angle-start_angle)
            row={'elapsed_ms':(now-t0)/1e6,'index_angle':last_angle,'delta_raw':last_angle-start_angle,
                 'index_force_g':state['force_g_equivalent'][3],
                 'index_current_mA':state['current_mA'][3],
                 'angles':state['angle_raw'],'errors':state['error_code']}
            records.append(row)
            if delta>=3 and first_change is None:first_change=row['elapsed_ms']
            if abs(last_angle-target)<=5 and first_near is None:first_near=row['elapsed_ms']
            if any(abs(state['angle_raw'][i]-before['angle_raw'][i])>30 for i in (0,1,2,4,5)):
                raise RuntimeError('Unexpected movement on another axis')
            time.sleep(.025)
        result['first_observed_change_ms']=first_change
        result['first_within_5_raw_ms']=first_near
        result['motion_feedback_confirmed']=first_change is not None
        result['final_outbound_angle']=last_angle
        # Return only the tested index to its measured starting pose. Do not
        # replay the pre-existing all-hand target, which may be far away.
        command[3]=start_angle;hand.write6(1486,command)
        time.sleep(1.5)
        after=read_state(hand);state_ok(after);result['after_return']=after
        last_angle=after['angle_raw'][3]
        result['return_error_raw']=last_angle-start_angle
    except BaseException as exc:
        result['error']=f'{type(exc).__name__}: {exc}'
        raise
    finally:
        try:
            if changed:
                # Freeze the tested axis at the latest observed pose before
                # restoring its original speed and force limit.
                actual=hand.read(1546,6);hold=[-1]*6;hold[3]=actual[3]
                hand.write6(1486,hold)
                hand.write6(1522,original_speed);hand.write6(1498,original_force)
                result['parameters_restored']=True
                result['final_state']=read_state(hand)
        finally:
            hand.close();result['feedback_series']=records;save('motion_test.json',result)
    print(json.dumps(result,ensure_ascii=False,indent=2),flush=True)


def sweep():
    hand=open_hand();all_results=[]
    try:
        for kind,rates in [('angle',[50,100,200,300,400,500,700,1000]),
                           ('state',[10,20,30,40,50,60,80,100]),
                           ('touch',[5,10,15,20,25,30,40,50])]:
            op,count=feedback_operation(hand,kind)
            trial('warmup_'+kind,op,5,2,kind,count)
            for rate in rates:
                result,_=trial(f'sweep_{kind}_{rate}Hz',op,rate,3,kind,count)
                all_results.append(result)
                if result['errors']:raise RuntimeError('Protocol error during sweep')
                if not result['rate_pass']:break
        save('sweep_summary.json',all_results)
    finally:hand.close()


def baseline():
    hand=open_hand();results=[]
    try:
        for kind in ('angle','state','touch'):
            op,count=feedback_operation(hand,kind)
            results.append(trial('baseline_'+kind+'_10Hz',op,10,60,kind,count)[0])
        save('baseline_summary.json',results)
        save('state_after_baseline.json',read_state(hand))
    finally:hand.close()


def stable():
    sweep_results=json.loads((OUT/'sweep_summary.json').read_text(encoding='utf-8'))
    hand=open_hand();results=[]
    try:
        for kind in ('angle','state','touch'):
            passed=[r['target_hz'] for r in sweep_results if r['kind']==kind and r['rate_pass']]
            if not passed:raise RuntimeError('No passing sweep rate for '+kind)
            target=max(passed);op,count=feedback_operation(hand,kind)
            while True:
                verified=True
                for repeat in (1,2,3):
                    result=trial(f'stable_{kind}_{target}Hz_run{repeat}',op,target,60,kind,count)[0]
                    results.append(result)
                    save('stable_progress.json',results)
                    if result['errors']:raise RuntimeError('Stable test protocol error')
                    if not result['rate_pass']:
                        verified=False
                        break
                if verified:break
                lower=[r for r in passed if r<target]
                if not lower:raise RuntimeError('No fallback passing rate')
                target=max(lower)
        save('stable_summary.json',results)
        save('state_after_stable.json',read_state(hand))
    finally:hand.close()


def controls():
    hand=open_hand();results=[];original_speed=None;original_force=None
    try:
        state=read_state(hand);state_ok(state)
        original_speed=hand.read(1522,6);original_force=hand.read(1498,6)
        save('control_original_parameters.json',{'speed':original_speed,'force':original_force,'before':state})
        speed=original_speed.copy();force=original_force.copy();speed[3]=100;force[3]=200
        hand.write6(1522,speed);hand.write6(1498,force)
        held=hand.read(1546,6)[3];target=[-1]*6;target[3]=held
        hand.write6(1486,target)
        for kind,address,values in [('angle_command',1486,target),('speed_parameter',1522,speed),('force_parameter',1498,force)]:
            def operation(a=address,v=values):
                hand.write6(a,v);return {'address':a,'values':v,'unchanged_target':True}
            if kind=='angle_command':results.append(trial('baseline_write_angle_10Hz',operation,10,60,kind)[0])
            results.append(trial('maximum_write_'+kind,operation,None,60,kind)[0])
            state_ok(read_state(hand))
        save('control_summary.json',results)
    finally:
        try:
            if original_speed is not None:
                actual=hand.read(1546,6);hold=[-1]*6;hold[3]=actual[3];hand.write6(1486,hold)
                hand.write6(1522,original_speed);hand.write6(1498,original_force)
                save('state_after_controls.json',read_state(hand))
                restored={'speed':hand.read(1522,6),'force':hand.read(1498,6)}
                restored['verified']=restored['speed']==original_speed and restored['force']==original_force
                save('control_parameters_restored.json',restored)
        finally:hand.close()


def serial():
    uart=WinSerial('COM18',115200);hand=SerialHand(uart,1);results=[]
    try:
        for name,hz,duration in [('serial_angle_default_10Hz',10,60),('serial_angle_maximum',None,60)]:
            def operation():
                value=hand.read_words(1546,6)
                hand.history.clear()
                return value
            results.append(trial(name,operation,hz,duration,'angle',1)[0])
        save('serial_summary.json',results)
    finally:uart.close()


def touch_event():
    hand=open_hand()
    try:
        op,count=feedback_operation(hand,'touch')
        result,_=trial('touch_interaction_10Hz',op,10,60,'touch',count,True)
        save('touch_interaction_summary.json',result)
    finally:hand.close()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('phase',choices=['motion','sweep','baseline','stable','controls','serial','touch_event','remaining'])
    args=parser.parse_args()
    metadata={'client_date':'2026-11-27','timezone':'Asia/Shanghai',
              'host_time_iso':datetime.now(timezone(timedelta(hours=8))).isoformat(),
              'python':platform.python_version(),'platform':platform.platform(),
              'ip':'192.168.11.210','tcp_port':6000,'host_ip':'192.168.11.222',
              'ethernet_link_Mbps':100,'serial_port':'COM18','serial_baud':115200,
              'serial_adapter_SN':'REDACTED_ADAPTER_SN','serial_driver_latency_ms':16,
              'device_model_declared':'RH56DFTP-2L','device_SN':'not verified',
              'firmware_register_14_raw':'0x0118','tactile':'resistive 1062 uint16 / 17 regions',
              'motion_clearance_confirmed_by_user':True,
              'device_sample_sequence_available':False,'device_sample_timestamp_available':False}
    save('conditions.json',metadata)
    if args.phase=='remaining':
        for phase in ('controls','baseline','serial','stable'):
            print(json.dumps({'event':'phase_start','phase':phase}),flush=True)
            globals()[phase]()
        save('remaining_completed.json',{'completed':True,'time':datetime.now().isoformat()})
    else:
        globals()[args.phase]()


if __name__=='__main__':main()
