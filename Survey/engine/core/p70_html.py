from html import escape as esc
import numpy as np
from p70 import get,put
from p70_ai import SURF,RISK,ZONE,TASK
def write(job,m,spec,layout,data,ans,status,actions,alerts,counts,zones,openings):
 tasks=spec['tasks'];n=len(ans);no=len(tasks)
 sources=get(job/'input.json')['sources']
 c=sum(len(d['C']) for d in data.values())
 tot=sum(get(job/k/'ready.json')['selected'] for k in data)
 pending=sum(v=='未发送' for v in status.values())
 diffs=[abs(d['err'][d['test']]) for d in data.values()]
 vals=np.percentile(np.concatenate(diffs)*100,[50,90])
 retained=sum(len(arr) for arr in diffs)
 board=sum(len(v) for v in layout['board'].values())
 changed=sum(x for k,x in counts.items() if k=='review')
 x,y=layout['grid']
 notes=[]
 for k,d in data.items():
  a=get(job/k/'ready.json')
  notes.append(f"<tr><td>{esc(a['take'])}</td><td>{a['camera']['n']:,}</td><td>{a['camera']['hz']:.2f}</td><td>{a['imu']['n']:,}</td><td>{a['laser']['n']:,}</td><td>{len(d['C'])} / {a['selected']}</td><td>{max(np.diff(d['t'])):.2f} s</td></tr>")
 pins=get(job/'pins.json');markers=[]
 cards=[]
 for t in tasks:
  k=t['id'];a=ans.get(k)
  tone='wait' if not a else ('risk' if '风险' in actions[k] or '待核' in actions[k] else 'seen')
  x0,y0=pins[k]
  markers.append(f'<a class="pin {tone}" style="left:{x0:.3f}%;top:{y0:.3f}%" href="#{k}" title="{k} · {t["wall"]} · {TASK[t["role"]]}">{k}</a>')
  desc='未形成有效意见' 
  if a:desc=f"{SURF[a['left']]} / {SURF[a['right']]} · {RISK[a['risk']]} · {ZONE[a['zone']]}<p>{esc(a['evidence'])}</p><b>{actions[k]}</b> · {esc(a['action'])}"
  cards.append(f"""<article id="{k}"><a href="cards/{k}.jpg"><img loading="lazy" src="cards/{k}.jpg"></a><div><b>{t['wall']}　{TASK[t['role']]}　/　{k}</b>　{status[k]}<p>{desc}</p><a href="#drawing">返回图面</a></div></article>""")
 from p70_edges import overlays
 checked=[]
 for wid,e in openings:
  w=next(w for w in layout['walls'] if w['id']==wid)
  checked.append(f"""<h3>{wid}　/　{e['task']} · {'窗格' if e['kind']=='window' else '门框'}线候选</h3><p>检索 {e['searched']} 个视角，{e['full']} 个可同时观察两条竖边与横边，合计 {len(e['views'])} 个支持。两线间隔约 {e['b']-e['a']:.2f} 米，单边跨视角最大极差 {100*e['spread']:.1f} 厘米。</p><div class="cards">{overlays(job,data,w,e,layout)}</div>""")
 source=get(job/'registered.json').get('source','')
 origin='复用已逐帧核验的自动稀疏模型，重新定尺、提取墙线和判读。' if source=='verified_sparse' else '使用本次任务的自动稀疏重建。'
 scales=[m[k]['scale_train'] for k in data if 'scale_train' in m[k]]
 if len(scales)<len(data):origin+=' 含无独立定尺片段，仅按共同特征对齐，跨段尺寸待复核。'
 if len(scales)>1:origin+=f' 各段定尺比例最大相差 {(max(scales)/min(scales)-1)*100:.2f}%。'
 stats=wall_stats(get(job/'evidence.json')['segments'],layout)
 put(job/'walls.json',stats)
 table=[];priorities=[]
 for r in stats:
  wid=r['wall'];s=r['meters']
  links='　'.join(f'<a href="#{k}">{k}</a>' for k in r['tasks']) or '无'
  table.append(f"""<tr><td>{wid}</td><td>{s['joint']:.1f}</td><td>{s['single']:.1f}</td><td>{s['gap']:.1f}</td><td>{s['review']:.1f}</td><td>{s['candidate']:.1f}</td><td>{links}</td></tr>""")
  if r['missing']>.25 or r['cross_unchecked']:
   todo='先拍全通行口两侧边框，保留两边房间的共同参照。' if r['cross_unchecked'] else '沿橙色虚线横移，尽量拍到前景背后的固定边界。'
   priorities.append((wid,f"候选边界中约 {r['missing']:.1f} m 缺证或待核。"+todo))
 gaps=sorted(set(alerts))
 if pending:gaps.append(('面壁复核',f'{pending} 组尚未发送。回到工作台确认本批次后可自动更新图纸。'))
 if no>n+pending:gaps.append(('回执',f'{no-n-pending} 组无有效答复，未自动重试。'))
 if not openings:gaps.append(('门窗','暂无多视角边缘同时通过的门窗。请从两侧拍全固定框和上下边。'))
 if c<tot*.85:gaps.append(('轨迹','超过 15% 的关键帧未注册到主模型，建议补拍过渡区域。'))
 if any(max(np.diff(d['t']))>2 for d in data.values()):gaps.append(('过渡区域','存在超过两秒的关键帧间隔。穿门时同时保留门框和两侧固定物。'))
 adv=''.join(f'<li><b>{esc(i)}</b>　{esc(action)}</li>' for i,action in gaps)
 (job/'rescan.txt').write_text('\n'.join(f'{i}  {text}' for i,text in priorities+gaps),encoding='utf-8-sig')
 priority=''.join(f'<li><b>{wid}</b>　{txt}</li>' for wid,txt in priorities[:3])
 repeat=get(job/'repeat_check.json')
 reason=' '.join(repeat['warnings'])
 warning=f'<p class="note"><b>尺寸待核　</b>{esc(reason)}</p>' if reason else ''
 if repeat['delta']:
  diff=''.join(f"<tr><td>{k}</td><td>{v['first']:.3f}</td><td>{v['repeat']:.3f}</td><td>{v['delta']*100:.1f}</td></tr>" for k,v in repeat['delta'].items())
  warning+=f"""<details open><summary>相同录像独立重建对照</summary><div style="overflow:auto"><table><tr><th>方向</th><th>本图 m</th><th>从原件重跑 m</th><th>相差 cm</th></tr>{diff}</table></div>
<p>重跑定位 {repeat['repeat_frames']} 帧，两段定尺最大相差 {repeat['repeat_gap']:.2%}。X 从左到右，Y 从下往上。两次差异反映重建稳定性，不是实测误差。重跑未发送新图片。</p></details>"""
 head=f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>松果 CAM · P7 量房复核</title>
<style>
*{{box-sizing:border-box}}body{{background:#edf2f2;font:16px/1.7 'Microsoft YaHei',sans-serif;color:#183443;margin:0}}main{{max-width:1140px;margin:auto;padding:20px}}header,section{{padding:clamp(16px,3vw,32px);border-radius:14px;background:white;margin-bottom:16px}}header{{background:#143747;color:white}}h1,h2,h3{{margin:0 0 12px;line-height:1.35}}h1{{font-size:clamp(24px,3vw,34px)}}a{{color:#016e6f;text-underline-offset:4px}}header a,small{{color:#a7e6de}}nav{{display:flex;gap:18px;flex-wrap:wrap}}.cards{{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(415px,100%),1fr));gap:16px}}article{{background:#f2f6f6;border-radius:9px;overflow:hidden}}article div{{padding:14px}}img{{width:100%;display:block}}.note{{background:#fff4e1;border-left:4px solid #b26c20;padding:12px 18px}}td,th{{padding:8px 13px;white-space:nowrap;text-align:right;border-bottom:1px solid #dbe5e6}}table{{border-collapse:collapse;width:100%}}th:first-child,td:first-child{{text-align:left}}summary{{cursor:pointer;color:#006e70}}button{{font:inherit;padding:7px 16px;border-radius:8px;color:#046861;background:white;border:1px solid #b9cece;cursor:pointer}}button.active{{color:white;background:#076e68}}li{{padding:.2em 0}}@media print{{header{{color:#183443;background:white}}nav,button,.cards{{display:none}}section{{break-inside:avoid}}}}.map{{position:relative}}.pin{{position:absolute;transform:translate(-50%,-50%);border:2px solid white;box-shadow:0 1px 5px #132f4360;font:bold clamp(8px,1.3vw,12px)/1.8 Arial;color:#fff;text-decoration:none;border-radius:12px;padding:0 4px;background:#53687a}}.pin:hover,.pin:focus{{z-index:5;outline:3px solid #44cbb6}}.pin.risk{{background:#a64619}}.pin.seen{{background:#036a60}}article:target{{outline:4px solid #0c847e;scroll-margin-top:12px}}@media print{{#pins{{display:none}}}}</style>
<main><header><small>PINEA SURVEY　 ·　 {job.name}</small><h1>空间测绘复核　·　{(len(x)-1)*(len(y)-1)} 个候选分区</h1>
<p>{len(sources)} 段录像　 /　 {c} 个主模型视角　 /　 {m['features']:,} 个三维点　 /　 面壁有效复核 {n} 组</p>
<nav><a href="plan.svg">矢量图</a><a href="plan.dxf">CAD 毫米图</a><a href="measurements.csv">估算尺寸</a><a href="rescan.txt">补扫清单</a><a href="#review">面壁判读</a><a href="evidence.json">追溯记录</a></nav></header>
<section id="drawing">{warning}<button class="active" onclick="choose(0)">户型草图</button> <button onclick="choose(1)">观测与轨迹</button> <button onclick="choose(2)">面壁定位</button>
<div class="map"><img id="view" src="plan.png" alt="户型与采集证据"><div id="pins" hidden>{''.join(markers)}</div></div><p id="hint" hidden>点编号查看现场照片和判读。橙色待核，青色已判读，灰色暂无有效回执。标记为目标投影，可能被前景遮挡。</p><p class="note">仅供复核。按主方向正交拟合，分区不能直接等同于实际房间。缺口、玻璃及前景可能影响净尺寸。请勿据此计算合同面积或施工。</p>
<p>按约 30 cm 分段，在候选框线处细分，双源支持 {counts.get('joint',0)} 段，单源 {counts.get('single',0)} 段，缺少证据 {counts.get('gap',0)} 段，AI 提示风险后转为待核 {changed} 段。通行位置由相机轨迹穿越推测，门窗候选另需多视角线段检验。</p></section>
<section><h2>面壁提议与本地多视角验证</h2><p class="note">绿色线标出当前拟合的框线，可能只覆盖窗格或装饰边。跨视角极差反映重复性，不能当作实测误差。未确认外框或净口时，请现场复测。</p>{''.join(checked) or '暂无通过几何验证的门窗。'}</section>
<section><h2>优先补扫</h2><ol>{priority or '<li>请复测主要净距。</li>'}</ol>
<p>下表按图面长度统计，单位为米。优先列出未核定的通行口，其次按缺证及待核的总长度排序。统计对应候选线的观测情况，无法推断画面外是否还有房间。</p>
<div style="overflow:auto"><table><tr><th>边界</th><th>双源</th><th>单源</th><th>缺证</th><th>待核</th><th>框线或通行</th><th>查看现场</th></tr>{''.join(table)}</table></div>
<details><summary>全部补扫与异常记录</summary><ul>{adv or '<li>请在现场复测主要净距。</li>'}</ul></details></section>
<section><h2>从采集到出图</h2><div style="overflow:auto"><table><tr><th>录像</th><th>原图</th><th>fps</th><th>IMU</th><th>激光</th><th>已定位 / 选帧</th><th>最长位姿间隔</th></tr>{''.join(notes)}</table></div>
<p>{origin}主模型平均重投影误差 {m['px']:.3f} 像素。IMU 辅助竖直对齐，激光用于定尺和边界支持。相机时移 −15.8 ms、激光时延 60 ms 为试算设置，未做硬件同步或三路联合 BA。</p>
<p>未用于整体比例估计的 {retained} 组邻域深度对照，绝对差中位数 {vals[0]:.1f} cm，第 90 百分位 {vals[1]:.1f} cm。光斑附近的特征可能属于其他物体，这些统计无法替代独立尺量。</p></section>
<section id="review"><h2>面壁智能 · {spec['model']}</h2>
<p>采集端读到 {board} 条已有判读，在可见的候选视角中优先复看先前提示的区域。下方保留模型原始建议，发生冲突时请按上方补扫清单执行。本机自动准备 {no} 张双视角图，有效回执 {n} 张。依据投票命名 {len(zones)} 个候选区域，本地多视角复核后保留 {len(openings)} 处门窗候选。未通过时不推算宽度。</p>
<p><a href="preview.html">逐张查看复核范围和指令</a>　·　包含现场照片，请在本机查看。</p><div class="cards">{''.join(cards)}</div></section>
<script>function choose(i){{document.getElementById('view').src=['plan.png','evidence.png','plan.png'][i];document.getElementById('pins').hidden=document.getElementById('hint').hidden=i!==2;document.querySelectorAll('button').forEach((e,j)=>e.classList.toggle('active',i===j))}}</script></main></html>"""
 (job/'index.html').write_text(head,encoding='utf8')


def wall_stats(rows,layout):
 result=[]
 for w in layout['walls']:
  m=dict(joint=0.,single=0.,gap=0.,review=0.,candidate=0.)
  for item in rows:
   if item['wall']==w['id']:
    cat=item['state']
    m[cat if cat in m else 'candidate']+=float(np.linalg.norm(np.subtract(item['b'],item['a'])))
  missed=any(not any(e['kind']=='door' and e['a']<=v['u']<=e['b'] for e in w['openings']) for v in w['cross'])
  result.append(dict(wall=w['id'],meters=m,missing=m['review']+m['gap'],cross_unchecked=missed,tasks=w['requests']))
 return sorted(result,key=lambda r:(not r['cross_unchecked'],-r['missing']))
