"""Read-only, manually prompted tactile coverage check; not a latency test."""
import argparse
import csv
import json
from pathlib import Path
from hardware_suite import open_hand,feedback_operation,trial,save,OUT

WORK=Path(__file__).parent
STAGES={'baseline':10,'index':15,'release':5,'palm':15,'final_release':5,'held_index':6,'held_palm':6}


def records(stage):
    with (OUT/f'contact_{stage}.csv').open(encoding='utf-8-sig',newline='') as stream:
        return [json.loads(row['payload_json']) for row in csv.DictReader(stream)]


def analyze():
    base=records('baseline')
    envelopes={key:[max(frame[key][i] for frame in base) for i in range(len(base[0][key]))] for key in base[0]}
    stages={stage:records('held_'+stage) if (OUT/f'contact_held_{stage}.csv').exists() else records(stage) for stage in ('index','palm')}
    results={}
    for stage,frames in stages.items():
        delta={key:[max(frame[key][i] for frame in frames)-envelopes[key][i] for i in range(len(envelopes[key]))] for key in envelopes}
        results[stage]={'baseline_subtracted_max_by_group':{k:max(v) for k,v in delta.items()},
                        'index_tip_max_delta_raw':max(delta['4110'][9:105]),
                        'index_tip_points_delta_gt_20':sum(x>20 for x in delta['4110'][9:105]),
                        'index_pad_max_delta_raw':max(delta['4110'][105:185]),
                        'palm_max_delta_raw':max(delta['4900']),
                        'index_pad_points_delta_gt_20':sum(x>20 for x in delta['4110'][105:185]),
                        'palm_points_delta_gt_20':sum(x>20 for x in delta['4900'])}
    save('contact_validation_analysis.json',{'type':'user prompted spatial response check',
          'physical_contact_timestamp_known':False,'latency_verified':False,'results':results,
          'threshold_note':'20 raw above maximum baseline is a project observation threshold, not factory sensitivity',
          'contact_execution_confirmed_by_user':all((OUT/f'contact_held_{stage}.csv').exists() for stage in ('index','palm'))})
    print(json.dumps(results,ensure_ascii=False),flush=True)
    try:
        from PIL import Image,ImageDraw,ImageFont
    except ImportError:
        print('JSON analysis saved; optional image generation requires Pillow.')
        return
    im=Image.new('RGB',(1600,780),'white');d=ImageDraw.Draw(im)
    font=lambda size:ImageFont.truetype(r'C:\Windows\Fonts\msyh.ttc',size)
    d.text((60,20),'本机触觉原始值  按提示接触期间的空间响应',font=font(36),fill='#172b38')
    d.text((60,80),'网格按 SDK 输出顺序铺开；不宣称已完成左右手物理坐标标定',font=font(25),fill='#172b38')
    for col,(stage,key,start,rows,cols,label) in enumerate([
        ('index','4110',9,12,8,'按住食指期间 指尖区 12×8'),
        ('palm','4900',0,8,14,'提示轻触掌心期间 8×14')]):
        frames=stages[stage];chosen=max(frames,key=lambda frame:sum(frame[key][start:start+rows*cols]))
        values=chosen[key][start:start+rows*cols];high=max(20,max(values));x0=60+col*800;y0=200
        d.text((x0,140),label,font=font(27),fill='#172b38')
        cell=min(40,650//cols)
        for i,value in enumerate(values):
            r,c=divmod(i,cols);ratio=min(1,value/high)
            color=(int(239-15*ratio),int(245-135*ratio),int(248-210*ratio))
            box=(x0+c*cell,y0+r*cell,x0+(c+1)*cell-2,y0+(r+1)*cell-2)
            d.rectangle(box,fill=color,outline='#cdd8de')
            d.text((box[0]+4,box[1]+10),str(value),font=font(16),fill='#152c39')
        d.text((x0,705),f'该批最大值 {max(values)} raw；两图区各自归一化色阶',font=font(23),fill='#172b38')
    im.save(WORK/'assets'/'measured_contact.png')


def main():
    p=argparse.ArgumentParser();p.add_argument('stage',choices=[*STAGES,'analyze']);args=p.parse_args()
    if args.stage=='analyze':analyze();return
    hand=open_hand()
    try:
        op,count=feedback_operation(hand,'touch')
        result,_=trial('contact_'+args.stage,op,10,STAGES[args.stage],'touch',count,True)
        if result['errors']:raise RuntimeError('Contact capture error')
    finally:hand.close()


if __name__=='__main__':main()
