"""Pinea Survey | decision thresholds. Python 3.9+."""
import json, math
from pathlib import Path
p=Path(__file__).resolve().with_name('evidence.json')
data=json.loads(p.read_text(encoding='utf8'))
def check(ok,what):
    if not ok:raise ValueError(what)
def baseline(r):
    n,v=r['laser'],r['visual']
    if n>=3 and v>=4:return 'joint'
    if n>=3 or v>=9:return 'single'
    return 'gap'
def semantic(v):
    k=v['opening']
    if k in ('door','window') and v['left']==v['right']==k and v['same']=='yes' and v['surface'] in (k,'glass') and v['risk']=='clear':
        return k
def risky(v):
    same=bool(semantic(v)) or (v['same']=='yes' and v['surface']!='unknown' and v['surface'] in (v['left'],v['right']))
    return v['risk']!='clear' or v['surface'] in ('glass','screen','desk','rack','cabinet') or not same
