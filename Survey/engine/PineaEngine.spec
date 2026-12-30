from pathlib import Path
from PyInstaller.utils.hooks import collect_data_files, collect_delvewheel_libs_directory
p=Path(SPECPATH)
d=p/'staging'
data,binaries=collect_delvewheel_libs_directory('pycolmap')
data+=collect_data_files('ezdxf',includes=['resources/**','fonts/**/*.*'])
data+=[(str(d/k),'.') for k in ['NotoSansSC-VF.ttf','NotoSansSC-OFL.txt','p70_calibration.json','sources.json']]
data.append((str(d/'notices'),'notices'))
data.append((str(p/'book.html'),'.'))
data.append((str(p/'review_template.html'),'.'))
data.append((str(p.parent/'device'/'voice'),'voice'))
data.append((str(p/'rooms.js'),'.'))
excludes='PyQt5 PyQt6 PySide2 PySide6 tkinter _tkinter torch torchvision tensorflow torchgen numba IPython jupyter jupyter_core notebook sympy pandas sklearn pytest docutils sphinx wx PyQt5_sip qtpy pyqtgraph networkx plotly vtk open3d pydantic setuptools.tests setuptools._vendor.jaraco.text.tests pyarrow h5py botocore lxml'.split()
a=Analysis([str(p/'cli.py')],pathex=[str(d)],binaries=binaries,datas=data,
           hiddenimports=['pycolmap._core','win32cred','pywintypes','win32timezone','matplotlib.backends.backend_svg','matplotlib.backends.backend_agg','scipy.special._ufuncs_cxx'],
           hooksconfig={'matplotlib':{'backends':['Agg','svg']}},excludes=excludes)
for mod in ('p70','p70_ai','map_store','review'):
    if not any(name==mod and Path(path).resolve().parent==d.resolve() for name,path,_ in a.pure):
        raise RuntimeError('Unexpected import '+mod)
pyz=PYZ(a.pure)
exe=EXE(pyz,a.scripts,[],exclude_binaries=True,name='PineaEngine',console=True,upx=False,strip=False)
coll=COLLECT(exe,a.binaries,a.datas,name='PineaEngine',upx=False,strip=False)
