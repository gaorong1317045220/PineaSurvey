"""Pass only the current job's display geometry to the optional offline renderer."""
import hashlib,json
from pathlib import Path
def make(data,style):
 m=data['model']
 args=dict(format=1,parts=m['structure'],bounds=m['bounds'],axes=m['base'],items=style['scheme']['items'],colors=style['colors'],mode=style['scheme']['id'])
 return args
def export(job,data,encode):
 j=Path(job)
 if not (data.get('model') or {}).get('structure'):return
 base=j/'concepts';base.mkdir(exist_ok=True)
 for i,style in enumerate(data.get('styles',[])):
  if not style.get('scheme',{}).get('items'):continue
  args=make(data,style)
  raw=json.dumps(args,sort_keys=True,ensure_ascii=False,allow_nan=False,separators=(',',':')).encode('utf8')
  sha=hashlib.sha256(raw).hexdigest()[:20]
  stem=base/(str(i)+'_'+sha)
  with stem.with_suffix('.tmp').open('wb')as fp:fp.write(raw)
  stem.with_suffix('.tmp').replace(stem.with_suffix('.json'))
  style['designId']=stem.name
  art=stem.with_suffix('.jpg');style.pop('render',None)
  if art.is_file()and not art.is_symlink() and 4000<art.stat().st_size<12000000:
   b=art.read_bytes()
   if b.startswith(b'\xff\xd8\xff') and b.endswith(b'\xff\xd9'):style['render']=encode(b)
