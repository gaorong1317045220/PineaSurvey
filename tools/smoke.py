"""Check the unpacked source in isolation. Does not deploy, connect, record or start a laser."""
from pathlib import Path
import importlib.util
import tempfile, json, hashlib, subprocess, zipfile, os, sys

root=Path(__file__).resolve().parents[1]
survey=root/'Survey'
def check(condition,label):
    if not condition:
        raise RuntimeError(label)
def check_sources():
    f=root/'native/board/local_vio/build_with_zig.py'
    spec=importlib.util.spec_from_file_location('builder',f)
    builder=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(builder)
    items=builder.collect_sources()
    for p in items:
        check(Path(p).resolve().is_relative_to(root) and Path(p).is_file(),'Missing '+p)
    print('VIO sources present',len(items),flush=True)
def run():
    if os.name!='nt':
        raise SystemExit('Windows x64 required. For the offline replay alone run tools/check_demo.py.')
    check_sources()
    with tempfile.TemporaryDirectory(prefix='pineasurvey_')as temp:
        env=os.environ.copy()
        env.update(PYTHONIOENCODING='utf-8',PYTHONDONTWRITEBYTECODE='1',PINEA_CHECK=temp,PINEA_JOBS=str(Path(temp)/'jobs'),QT_QPA_PLATFORM='offscreen',MPLCONFIGDIR=str(Path(temp)/'mpl'))
        env.pop('PYTHONPATH',None)
        def call(*args):
            print('>',*args,flush=True)
            subprocess.run([sys.executable,'-B',*args],cwd=survey,env=env,check=True)
        call('engine/build.py','--stage')
        call('engine/cli.py','--self-test')
        call('desk/app.py','--check')
        call('-m','unittest','discover','-s','engine','-p','test_*.py')
        env['PYTHONPATH']=str(root/'native/board')
        call('-m','unittest','discover','-s','device','-p','test_*.py')
        call('pack.py')
        with zipfile.ZipFile(survey/'release/PineaSurvey_CAM.zip')as z:
            manifest=json.loads(z.read('pinea_survey/manifest.json'))
            check(z.testzip()is None,'CRC problem')
            check(len(manifest)+1==len(z.infolist()),'Unexpected archive entries')
            for k,h in manifest.items():
                check(hashlib.sha256(z.read('pinea_survey/'+k)).hexdigest()==h,k)
            print('Board files verified',len(manifest))
    print('PASS')
if __name__=='__main__':
    run()

