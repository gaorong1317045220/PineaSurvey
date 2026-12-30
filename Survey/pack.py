"""Create an independent install. No credentials, no recording or raw assets."""
from pathlib import Path
import hashlib,json,sys,zipfile,os
app=Path(__file__).resolve().parent/'device'
def build():
 assets=sorted([x for x in app.iterdir() if x.suffix in ('.yaml','.png','.py') and x.stem not in ('install69','package69','verify69')]+list((app/'voice').glob('*.wav')))
 keys={x.relative_to(app).as_posix():hashlib.sha256(x.read_bytes()).hexdigest() for x in assets}
 s=json.dumps(keys,ensure_ascii=True,indent=2).encode()
 out=app.parent/'release/PineaSurvey_CAM.zip'
 out.parent.mkdir(exist_ok=True)
 with zipfile.ZipFile(out,'w',zipfile.ZIP_DEFLATED) as zip:
  for item in assets:
   if item.suffix=='.py':compile(item.read_bytes(),str(item),'exec')
   zip.write(item,'pinea_survey/'+item.relative_to(app).as_posix())
  zip.writestr(zipfile.ZipInfo('pinea_survey/manifest.json'),s)
 with zipfile.ZipFile(out) as z:assert z.testzip() is None
 return out
if __name__=='__main__': print(build())
