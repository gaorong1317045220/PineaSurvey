"""Pinea Survey | examine the decisions made with any subset of the 14 valid replies.
Python 3.9+, standard library only. No network, camera, hardware, secrets or raw images.
    python batch_replay.py
    python batch_replay.py A03 A12
    python batch_replay.py all
    python batch_replay.py local
"""
from pathlib import Path
import json, sys
from collections import Counter, defaultdict
sys.dont_write_bytecode=True
from replay_check import baseline, semantic, risky, data as evidence
source=json.loads(Path(__file__).with_name('inputs.json').read_text(encoding='utf8'))
tasks=source['tasks']
valid=[k for k,t in tasks.items() if t['reply'] is not None]
def compute(selected):
    active=set(selected)
    invalid=active-set(valid)
    if invalid:raise ValueError('No valid reply for '+', '.join(sorted(invalid)))
    actions={}; tips=[]; labels=defaultdict(Counter)
    tags=[]; names={}; accepted=[]; flagged=set()
    for wall,w in source['walls'].items():
        candidates=[(k,t) for k,t in tasks.items() if t['wall']==wall]
        risks=[]; openings=[]
        for k,t in candidates:
            if k not in active:continue
            v=t['reply']
            kind=semantic(v)
            same=bool(kind) or (v['same']=='yes' and v['surface']!='unknown' and v['surface'] in (v['left'],v['right']))
            risk=risky(v)
            if risk:risks.append(t['idx'])
            u,z=t['cells']
            if u is not None and u==z and v['zone'] not in ('unknown','other'):
                labels[u][v['zone']]+=1
            edge=t['edge'] if kind else None  # stored result of the local image search
            ident=wall+' / '+k
            if kind and edge is None:
                tips.append([ident,'疑似'+source['surface'][kind]+'，边线未通过多视角校验。请横移补拍完整外框。'])
            if edge:
                left,right=edge['span']
                if any(max(left,l)<min(right,r) for l,r,_ in openings):edge=None
            if edge:
                openings.append((left,right,kind))
                accepted.append(k)
                if kind=='window':tips.append([ident,'当前只能确认窗格线，补拍窗框最外两端、上沿和窗台。'])
            act=[]
            if risk:
                act.append('标记局部风险')
                if not edge and not kind:
                    tips.append([ident,'换角度拍清后方边界，避免将前景当墙。' if same else '两个视角无法确认相同构件，请从正面和侧面各拍一次。'])
            if same:act.append('保留材质候选')
            if edge:act.append(str(edge['supports'])+' 个本地视角支持框线候选')
            elif v['opening'] in ('door','window'):act.append('门窗边缘待核')
            actions[k]='、'.join(act) or '仅记录'
        gap=False
        for i,(nl,nv,passage) in enumerate(w['bins']):
            state=baseline({'laser':nl,'visual':nv})
            if state!='gap' and any(abs(norm-i-.5)*w['step_m']<.55 for norm in risks):state='review'
            if passage:state='passage'
            parts=[i]+sorted({p for l,r,_ in openings for p in (l,r) if i<p<i+1})+[i+1]
            for lo,hi in zip(parts,parts[1:]):
                tag=next((s for l,r,s in openings if l<=(lo+hi)/2<=r),state)
                tags.append(tag)
                if tag=='gap':gap=True
                if tag=='review':flagged.add((wall,i))
        if gap:tips.append([wall,'沿墙横移补扫虚线处，保留两侧转角和墙顶交线。'])
        if not candidates:tips.append([wall,'缺少能共同观察该边界的视角。'])
        if w['cross'] and not any(s=='door' for _,_,s in openings):
            tips.append([wall,'轨迹穿过候选分界，门宽未核定。请从两侧拍全框。'])
    for cell,counts in labels.items():
        top=counts.most_common()
        if top[0][1]>=2 and (len(top)==1 or top[0][1]>top[1][1]):
            names[cell]=source['zone'][top[0][0]]
    metrics=dict(usable=len(active),named=len(names),frames=len(accepted),flagged=len(flagged),
                 tips=len(tips),widths=sum(bool(o['verified_clear_width']) for o in evidence['openings'] if o['id'] in accepted),
                 states=dict(Counter(tags)))
    return dict(metrics=metrics,actions=actions,alerts=tips,zones=names,tags=tags)
def main():
    cases={'local':[],'A03':['A03'],'A07':['A07'],'A12':['A12'],'all':valid}
    print('condition  valid  named  frames  review  tips  verified_widths')
    for k,ids in cases.items():
        got=compute(ids)['metrics']
        if got!=evidence['runs'][k]:raise ValueError('Mismatch in '+k+': '+str(got))
        print(k.ljust(10),*(str(got[key]).ljust(6) for key in ('usable','named','frames','flagged','tips','widths')))
    print('PASS | five historical conditions | geometry search results are fixed inputs')
    if len(sys.argv)>1:
        ids=sys.argv[1:]
        if len(ids)==1 and ids[0] in cases:ids=cases[ids[0]]
        out=compute(ids)
        out.pop('tags')
        if hasattr(sys.stdout,'reconfigure'):sys.stdout.reconfigure(errors='backslashreplace')
        print(json.dumps(out,ensure_ascii=False,indent=2))
if __name__=='__main__':main()
