"""Conservative read-only continuation after an unconfirmed temperature transient."""
import json
import time
import argparse
from hardware_suite import OUT,open_hand,feedback_operation,trial,read_state,state_ok,save


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--touch-only',action='store_true');args=parser.parse_args()
    previous=json.loads((OUT/'stable_progress.json').read_text(encoding='utf-8'))
    results=previous.copy();hand=open_hand()
    try:
        checks=[]
        for _ in range(5):
            state=read_state(hand);checks.append(state);state_ok(state);time.sleep(1)
        save('pre_resume_temperature_checks.json',checks)
        phases=[('touch',30)] if args.touch_only else [('state',60),('touch',40)]
        for kind,target in phases:
            op,count=feedback_operation(hand,kind)
            for repeat in (1,2,3):
                state_ok(read_state(hand))
                result,_=trial(f'verified_{kind}_{target}Hz_run{repeat}',op,target,60,kind,count)
                results.append(result)
                save('stable_summary.json',results)
                save('stable_progress.json',results)
                save(f'state_after_verified_{kind}_run{repeat}.json',read_state(hand))
                if not result['rate_pass']:raise RuntimeError('Read-only continuation did not pass')
        save('state_after_stable.json',read_state(hand))
        save('remaining_completed.json',{'completed':True,'readonly_continuation':True,
             'previous_80Hz_state_run_interrupted':True,'reason':'transient temperature report not reproduced in low-rate checks'})
    finally:hand.close()


if __name__=='__main__':main()
