"""Build PineaEngine for Windows x64 from a small allowlist. Run with Python 3.14."""
import ast, os, sys, shutil, subprocess, sysconfig, hashlib, json
from pathlib import Path
from importlib.metadata import distribution
from fontTools.ttLib import TTFont
here=Path(__file__).resolve().parent
src=here.parent.parent
staging=here/'staging'
os.chdir(here)
for var, name in dict(PYINSTALLER_CONFIG_DIR='cache', MPLCONFIGDIR='build-mpl', TEMP='temp', TMP='temp').items():
    p=here/name
    p.mkdir(exist_ok=True)
    os.environ[var]=str(p)
os.environ.update(PYTHONDONTWRITEBYTECODE='1',MPLBACKEND='Agg')
staging.mkdir(exist_ok=True)
site=Path(sysconfig.get_paths()['purelib'])
hashes={}
s=here/'core'
for f in sorted([*s.glob('*.py'),s/'NotoSansSC-VF.ttf',s/'NotoSansSC-OFL.txt',src/'p70_calibration.json']):
    if f.suffix=='.py':
        compile(f.read_bytes(),f.name,'exec')
    hashes[f.name]=hashlib.sha256(f.read_bytes()).hexdigest()
    shutil.copyfile(f,staging/f.name)
(staging/'sources.json').write_text(json.dumps(hashes,indent=2),encoding='utf-8')
(staging/'notices').mkdir(exist_ok=True)
for package in ['pycolmap','scipy','numpy','opencv-python','opencv-python-headless','pillow','matplotlib','fonttools','ezdxf','pywin32','pyparsing','python-dateutil','packaging','kiwisolver','cycler','contourpy','six','typing-extensions']:
    try:dist=distribution(package)
    except Exception:continue
    for item in dist.files or []:
        if '.dist-info/' in str(item) and item.name.lower().startswith(('license','copying','notice')) and not item.name.endswith(('.py','.pyc')):
            dst=staging/'notices'/package/Path(*item.parts[1:])
            dst.parent.mkdir(parents=True,exist_ok=True)
            shutil.copy2(item.locate(),dst)
(staging/'notices'/'pywin32').mkdir(exist_ok=True)
shutil.copy2(site/'win32/license.txt',staging/'notices/pywin32/license.txt')
shutil.copy2(Path(sys.base_prefix)/'LICENSE.txt',staging/'notices/Python-LICENSE.txt')
if '--stage' not in sys.argv:
    subprocess.run([sys.executable,'-B','-m','PyInstaller','--noconfirm','--distpath',str(here/'dist'),'--workpath',str(here/'work'),'PineaEngine.spec'],check=True)
