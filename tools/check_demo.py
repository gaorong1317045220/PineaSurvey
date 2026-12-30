"""Verify the published, de-identified evidence. No credentials or network access required."""
from pathlib import Path
import sys, os, json, subprocess, math
root=Path(__file__).resolve().parents[1]
base=root/'docs'/'sample'/'06_复算材料'
def check(cond,message):
    if not cond: raise ValueError(message)
def main():
    data=json.loads((base/'提示事件.json').read_text(encoding='utf-8'))
    visual=data['vision']
    spoken=[e for e in data['guide']if e['played']]
    check(len(spoken)==25 and len(visual)==30,'event counts changed')
    check(sum(e['state']=='ok'for e in visual)==29,'reply count changed')
    check(sum(e['origin']=='面壁'for e in spoken)==7,'model cue count changed')
    from collections import Counter
    local=Counter(e['origin'] for e in spoken if e.get('ref') is None)
    check(local==Counter({'补扫':10,'本地':4,'朝向':1,'墙段':1,'复查':1,'清单':1}),'on-device categories changed')
    check(sum(local.values())==18,'on-device cue count changed')
    check((data['frames'],data['imu'],data['laser'])==(9065,62841,4799),'sample counts changed')
    check(math.isclose((data['frames']-1)/data['span'],30.03,abs_tol=.005),'frame interval changed')
    for args in [['guide_check.py'],['batch_replay.py'],['batch_replay.py','all'],['batch_replay.py','local']]:
        subprocess.run([sys.executable,'-B',*args],cwd=base,check=True,env=dict(os.environ,PYTHONIOENCODING='utf-8'))
    print('PASS / saved data only')
if __name__=='__main__':main()

