"""Reproducible native installation with a separate Windows reconstruction worker."""
import os,sys,shutil,subprocess,hashlib,json
from pathlib import Path
from importlib.metadata import distribution
desk=Path(__file__).resolve().parent;os.chdir(desk)
src=desk.parent
dist=src/'release'/('windows' if len(sys.argv)<2 else sys.argv[1])
if dist.exists():raise FileExistsError('保留已打包版本，请指定新文件夹。')
for key,relative in [('PYINSTALLER_CONFIG_DIR','cache'),('TMP','temp'),('TEMP','temp')]:
 folder=desk/relative;folder.mkdir(exist_ok=True);os.environ[key]=str(folder)
shutil.copyfile(src/'../docs/field.pdf',desk/'field.pdf')
cmd=[sys.executable,'-m','PyInstaller','--windowed','--onedir','--name','PineaSurvey','--icon','pinea.ico','--upx-exclude','*','--distpath',str(dist),'--workpath',str(desk/'build'),'--paths',str(src/'engine')]
for fn in ['field.pdf','pinea.ico','pinea.png','main_t.png','../engine/book.html','../engine/rooms.js','../design/interior.py','../../p70_calibration.json']:
 cmd+=['--add-data',fn+':.']
for mod in ['socketserver','http.server','urllib.parse','PyQt5.QtSvg','win32timezone']:
 cmd+=['--hidden-import',mod]
for mod in ['torch','pandas','numpy','matplotlib','PIL','IPython','setuptools','scipy','cv2','PyQt5.QtWebEngine','PySide6','vtk','pytest','tkinter','cryptography','notebook','unittest.test','test']:
 cmd+=['--exclude-module',mod]
subprocess.run(cmd+['app.py'],check=True)
app=dist/'PineaSurvey'
shutil.copytree(src/'engine/dist/PineaEngine',app/'PineaEngine')
note=app/'_internal/notices';note.mkdir(exist_ok=True)
for name in ['PyQt5','PyQt5-Qt5','PyQt5-sip']:
 lib=distribution(name)
 for item in lib.files:
  if '.dist-info' in str(item)and item.name.lower().startswith(('license','copying','notice')):
   shutil.copy2(lib.locate_file(item),note/(name+'_'+item.name))
shutil.copy2(Path(sys.base_prefix)/'LICENSE.txt',note/'Python-LICENSE.txt')
(app/'本机使用说明.txt').write_text('''松果智能量房仪  /  Pinea Survey

双击 PineaSurvey.exe。请保留同一目录里的 _internal 与 PineaEngine。
本机默认项目目录为 当前用户的 Documents 文件夹下的 PineaSurvey 目录。
已有设备的配对、标定与面壁凭据继续沿用 Windows 当前用户的设置，未随程序打包。
请使用「连接与设置」核对机身。支持本机文件夹拖入、手动接收设备原件和打开时自动接收新录像。
在「项目成果」中点「提示回放」可对照面壁所看画面与播报时画面。guide.html 含现场原图，请勿直接公开。
点击一段或同一场地、相互重叠的多段，选择「生成项目报告」。勾选面壁辅助会在线复核候选照片，关闭后仅本地处理。
若已安装 Blender 5.2，勾选「室内效果」可以根据有布置数据的定尺图生成概念图。
户型、门窗和陈设是待核草图。DXF 是证据图。设备改装后请核对外参，现场关键尺寸仍需尺量。
原片及带原图的项目报告请妥善保管。此程序为个人电脑内部使用版，未做第三方分发授权或代码签名。''','utf-8-sig')
print(app/'PineaSurvey.exe')
