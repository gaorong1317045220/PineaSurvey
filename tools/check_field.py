"""Recompute the recording ledger and the indoor checks, offline, with the Python standard library."""
import argparse,csv,json,math
from pathlib import Path
from collections import Counter
from statistics import median
here=Path(__file__).resolve().parents[1]/'docs'/'field-check'
def quant(v,p):
    a=sorted(v);k=(len(a)-1)*p;l=int(k)
    return a[l]+(k-l)*(a[min(l+1,len(a)-1)]-a[l])
def read(p):
    with p.open(encoding='utf-8-sig',newline='') as f:
        return list(csv.DictReader(f))
def valid(x,why):
    if not x:raise ValueError(why)
def metric(p):
    v=read(p);train=[];hold=[]
    for r in v:
        d=float(r['d']);ratio=float(r['ratio'])
        valid(math.isfinite(d+ratio) and ratio>0 and d>0,'nonpositive sample')
        valid(r['test']in ('0','1'),'test is binary')
        if r['test']=='1':hold.append((int(r['frame']),d,ratio))
        else:train.append(ratio)
    valid(train and hold,'need both training and hold-out records')
    k=median(train)
    err={i:abs(d*(k/r-1)) for i,d,r in hold}
    valid(len(err)==len(hold),'duplicate hold-out index')
    return err
def display(title,arr):
    valid(len(arr)>0,'empty sample')
    print(f'{title}   n={len(arr)}   p50={median(arr):.3f} m   p90={quant(arr,.90):.3f} m')
def inspect(root):
    after=metric(root/'indoor.csv')
    display('室内深度一致性',list(after.values()))
    val=[abs(float(r['d'])-float(r['predicted'])) for r in read(root/'planes-indoor.csv')]
    display('室内局部平面一致性',val)
    ev=read(root/'cues.csv');events=Counter(e['event']for e in ev)
    valid(events['map_response']+events['map_fail']==events['map_attempt'],'incomplete response ledger')
    cues=Counter(e['origin']for e in ev if e['event']=='cue')
    print('视觉请求 / 回执 / 失败',events['map_attempt'],events['map_response'],events['map_fail'])
    print('提示来源',dict(cues))
    info=json.loads((root/'sample.json').read_text('utf8'))
    print('平均帧率',round((info['n']-1)/info['seconds'],2),'fps')
    valid(info['n']==14956 and len(ev)>0,'check recording')
    valid(sum(cues.values())==50 and cues['面壁']==18,'check cue attribution')
    print('全程画面与提示按记录计数，几何检查仅限室内，无整屋实尺真值。')
def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--input',type=Path,default=here);args=ap.parse_args()
    inspect(args.input)
if __name__=='__main__':main()

