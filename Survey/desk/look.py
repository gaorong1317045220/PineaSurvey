"""Visual language and real-data item renderers for the local survey desk."""
import re
from pathlib import Path
from PyQt5.QtCore import Qt,QRectF,QRect,QSize,QPointF
from PyQt5.QtGui import (QPainter,QPixmap,QPen,QBrush,QColor,QFont,QPainterPath,QIcon,QLinearGradient)
from PyQt5.QtSvg import QSvgRenderer
from PyQt5.QtWidgets import QWidget,QLabel,QVBoxLayout,QHBoxLayout,QPushButton,QFrame,QStyledItemDelegate
import transfer as api
HERE=Path(__file__).parent
ink='#142f35'; pine='#007861'; muted='#587176'; lime='#6de5c5'; gold='#ef973b'
symbols={
'add':'M12 4V20M4 12H20',
'camera':'M3 6H15Q17 6 17 8V16Q17 18 15 18H3ZM17 10L22 7V17L17 14',
'check':'M5 12L10 17L20 6',
'data':'M4 4H20V20H4ZM4 13H11V4M14 13H20M11 17V20',
'unit':'M6 4Q6 2 8 2H16Q18 2 18 4V20Q18 22 16 22H8Q6 22 6 20ZM10 18H14M9 6H15V12H9Z',
'folder':'M2 19V5H9L11 7H22V19ZM4 11H20',
'refresh':'M21 10A9 9 0 0 0 4 8M3 3V9H9M3 14A9 9 0 0 0 20 16M15 15H21V21',
'right':'M4 12H20M14 6L20 12L14 18',
'play':'M7 4L20 12L7 20Z',
'beam':'M3 10V4H9M15 4H21V10M21 14V20H15M9 20H3V14M9 12a3 3 0 1 0 6 0a3 3 0 1 0 -6 0',
'go':'M10 4H4V20H20V14M11 13L20 4M14 4H20V10',
'down':'M4 16V20H20V16M12 3V15M7 10L12 15L17 10',
'spark':'M3 13Q11 12 12 4Q13 12 21 13Q13 14 12 22Q11 14 3 13ZM19 2V7M16.5 4.5H21.5',
'notes':'M5 3H14L19 8V21H5ZM14 3V8H19M9 12H15M9 16H14',
'plan':'M3 7L12 2L21 7L12 12ZM3 7V17L12 22L21 17V7M12 12V22',
'colors':'M3 17V3H9V17a3 3 0 0 1 -6 0M9 11L15 5L19 9L9 19M14 15H21V21H6M6 17V17.1',
}
def icon(k,col=muted,w=17):
 size=w*3;ic=QPixmap(size,size);ic.fill(Qt.transparent)
 p=QPainter(ic)
 QSvgRenderer(f'<svg viewBox="0 0 24 24" xmlns="http://www.w3.org/2000/svg"><path d="{symbols[k]}" fill="none" stroke="{col}" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"/></svg>'.encode()).render(p)
 p.end();ic.setDevicePixelRatio(3);return QIcon(ic)
def box(o=None,space=8,m=(0,0,0,0),horizontal=False):
 b=(QHBoxLayout if horizontal else QVBoxLayout)(o);b.setSpacing(space);b.setContentsMargins(*m);return b
def row(o=None,space=8,m=(0,0,0,0)):return box(o,space,m,True)
def L(t,sz=14,c=ink,b=False,f='',wrap=False):
 l=QLabel(t);l.setTextFormat(Qt.PlainText);l.setWordWrap(wrap)
 l.setStyleSheet(('font-family:"'+f+'";' if f else '')+f'font-size:{sz}px;font-weight:{700 if b else 400};color:{c};background:transparent;border:none;')
 return l
def button(t,cb,k=None,form='line',h=39):
 b=QPushButton(t);b.setObjectName(form);b.clicked.connect(lambda checked=False:cb());b.setCursor(Qt.PointingHandCursor);b.setFixedHeight(h)
 if k:b.setIcon(icon(k,'white' if form=='go' else pine if form=='line' else muted));b.setIconSize(QSize(17,17))
 return b
def card(pad=20,gap=10):
 q=QFrame();q.setObjectName('card');return q,box(q,gap,(pad,pad,pad,pad))
def font(n,b=False,f='Microsoft YaHei UI'):
 q=QFont(f);q.setPixelSize(n);q.setBold(b);return q
def text(p,x,y,w,h,s,n=14,c=ink,b=False,align=Qt.AlignLeft,f='Microsoft YaHei UI'):
 p.setFont(font(n,b,f));p.setPen(QColor(c));s=p.fontMetrics().elidedText(str(s),Qt.ElideRight,max(1,int(w)))
 p.drawText(QRectF(x,y,w,h),align|Qt.AlignVCenter,s)
def roundbox(p,x,y,w,h,r,color,line=None):
 p.setPen(QPen(QColor(line),1) if line else Qt.NoPen);p.setBrush(QColor(color));p.drawRoundedRect(QRectF(x,y,w,h),r,r)
def clipped(p,r,px,rad):
 path=QPainterPath();path.addRoundedRect(r,rad,rad);p.save();p.setClipPath(path)
 if px and not px.isNull():
  s=max(r.width()/px.width(),r.height()/px.height());w=px.width()*s;h=px.height()*s
  p.drawPixmap(QRectF(r.x()+(r.width()-w)/2,r.y()+(r.height()-h)/2,w,h),px,QRectF(px.rect()))
 else:p.fillRect(r,QColor('#17383f'))
 p.restore()
def date(k):
 m=re.fullmatch(r"rec_(\d{4})(\d\d)(\d\d)_(\d\d)(\d\d)(\d\d)",k)
 if m:
  y,mo,d,h,mi,s=m.groups();return f'{mo} 月 {d} 日   {h}:{mi}:{s}'
 return k[:28]
class Library(QStyledItemDelegate):
 def sizeHint(self,opt,index):return QSize(300,77)
 def paint(self,p,opt,index):
  p.save();p.setRenderHints(QPainter.Antialiasing|QPainter.SmoothPixmapTransform)
  o=index.data(Qt.UserRole);k=o['key'];sel=bool(o.get('selected'));detail=self.parent().currentIndex()==index
  p.translate(opt.rect.topLeft());w=opt.rect.width()
  roundbox(p,1,2,w-4,71,10,'#ebf8f3' if sel else '#f4f8f6' if detail or opt.state&8192 else '#ffffff', '#77c6b1' if sel else '#c6dcd5' if detail else '#e2eae7')
  if 'report' in o:
   roundbox(p,15,15,47,45,10,'#c9efdf' if o.get('metric') else '#edf2f1')
   icon('data' if o.get('metric') else 'notes',pine,23).paint(p,QRect(26,25,24,24))
   text(p,76,11,w-105,25,o['title'],15,ink,True)
   text(p,76,38,w-100,21,o['time']+'    /    '+str(len(o['sources']))+' 段',12,muted)
   icon('right',pine,15).paint(p,QRect(w-31,30,15,15))
  else:
   roundbox(p,16,29,18,18,5,pine if sel else '#fff',pine if sel else '#b6c7c5')
   if sel:icon('check','white',15).paint(p,QRect(17,30,16,16))
   clipped(p,QRectF(48,12,72,52),o['img'],6)
   if not o['path']:icon('unit',lime,24).paint(p,QRect(71,26,25,25))
   text(p,134,11,w-152,23,date(k),14,ink,True)
   text(p,134,38,w-146,22,'   ·   '.join(str(t) for t in(o['where'],o['tm'],o['size']) if t),12,muted)
   if w>=402:
    bw=84;label=o['state']
    roundbox(p,w-bw-13,22,bw,29,7,'#def3e9' if o['valid'] else '#f5ead7' if o['warn'] else '#e9efef')
    text(p,w-bw-13,22,bw,29,label,12,pine if o['valid'] else '#8d5508' if o['warn'] else muted,True,Qt.AlignCenter)
  p.restore()

class Preview(QWidget):
 def __init__(self):
  super().__init__();self.setMinimumHeight(120);self.setMaximumHeight(400);self.data={};self.product=QPixmap(str(HERE/'main_t.png'))
 def set(self,v):self.data=v;self.update()
 def paintEvent(self,e):
  p=QPainter(self);p.setRenderHints(QPainter.Antialiasing|QPainter.SmoothPixmapTransform)
  w,h=self.width(),self.height();o=self.data;img=o.get('img')
  r=QRectF(0,0,w,h)
  clipped(p,r,img,12)
  if img and not img.isNull():
   path=QPainterPath();path.addRoundedRect(r,12,12)
   g=QLinearGradient(0,h*.48,0,h);g.setColorAt(0,QColor(0,24,30,0));g.setColorAt(1,QColor(0,24,30,190));p.fillPath(path,QBrush(g))
   text(p,16,h-38,w-120,28,date(o['key']),15,'#ffffff',True)
   text(p,w-130,h-37,114,26,'原始画面',12,'#e2f8ef',False,Qt.AlignRight)
  else:
   self.poster(p,w,h,o)
  p.end()
 def poster(self,p,w,h,o):
  px=self.product
  for i in range(20,int(w),24):
   for j in range(13,int(h),24):
    p.setPen(QColor('#3f6065'));p.drawPoint(i,j)
  iw=(h-14)*.70
  p.drawPixmap(QRectF(w-iw-6,8,iw,h-16),px,QRectF(px.rect()))
  text(p,20,h*.22,w-100,23,'P I N E A    S U R V E Y',11,lime,True,f='Segoe UI')
  text(p,20,h*.42,w-110,32,'松果智能量房仪',21,'white',True)
  text(p,20,h*.70,w-105,23,date(o['key']) if 'key' in o else '量房现场，回到桌面',13,'#cee5df')

class Sheet(Preview):
 def paintEvent(self,e):
  o=self.data;g=o.get('plan')
  if not g:return super().paintEvent(e)
  p=QPainter(self);p.setRenderHints(QPainter.Antialiasing|QPainter.SmoothPixmapTransform)
  w,h=self.width(),self.height();roundbox(p,0,0,w,h,13,'#13373c')
  for i in range(6,int(w),17):
   for j in range(9,int(h),17):
    p.setPen(QColor('#33545a'));p.drawPoint(i,j)
  xx,yy=g['layout']['grid'];sx=xx[-1]-xx[0];sy=yy[-1]-yy[0]
  z=min((w-92)/sx,(h-50)/sy)
  def xy(x,y):return QPointF(w/2+(x-.5*(xx[0]+xx[-1]))*z,h/2-(y-.5*(yy[0]+yy[-1]))*z)
  for i,x in enumerate(xx[:-1]):
   for j,y in enumerate(yy[:-1]):
    a,b=xy(x,yy[j+1]),xy(xx[i+1],y)
    p.fillRect(QRectF(a,b),QColor('#1e4d50' if (i+j)%2 else '#204346'))
    text(p,a.x(),a.y(),b.x()-a.x(),b.y()-a.y(),g['zones'].get(f'{i}-{j}',''),12,'#e0ffef',False,Qt.AlignCenter)
  for seg in g['segments']:
   c=seg['state'];p.setPen(QPen(QColor(lime if c in ('door','window','passage') else '#fff9e6' if c in ('joint','single') else '#eda74f'),3,Qt.SolidLine,Qt.FlatCap))
   p.drawLine(xy(*seg['a']),xy(*seg['b']))
  text(p,17,9,120,18,'PLAN  /  草图',11,'#9decd6',True)
  text(p,w-144,h-31,124,21,'橙色位置待核',11,'#f3c47d',False,Qt.AlignRight)
  p.end()
stylesheet="""
QWidget{background:transparent;font-family:'Microsoft YaHei UI';font-size:14px;color:#1d383d}
QMainWindow,#root{background:#f3f6f4}
QFrame#top{background:white;border-bottom:1px solid #dce6e2}
QFrame#card{background:#ffffff;border:1px solid #dee8e4;border-radius:16px}
QListWidget{background:transparent;border:none;outline:none}
QToolTip{background:#13353a;color:white;padding:7px;border:0}
QPushButton{padding:0 15px;color:#456168;border:1px solid transparent;font-weight:600;border-radius:9px}
QPushButton:hover{background:#ebf4f0;color:#007d68}
QPushButton:focus{border:1px solid #3da98b}
QPushButton#tab{font-size:15px;border-radius:0;padding:0 12px;border-width:0 0 3px}
QPushButton#tab:checked{border-bottom:3px solid #008169;color:#007763}
QPushButton#line{border:1px solid #d9e4df;color:#186052;background:#fff}
QPushButton#line:hover{background:#e8f6ef;border-color:#bbd9ce}
QPushButton#go{background:#007966;font-size:15px;color:white;border:1px solid #007966}
QPushButton#go:hover{background:#006650}
QPushButton#go:pressed{background:#004d44}
QPushButton#go:disabled{background:#92b5ac;border-color:#92b5ac;color:white}
QPushButton#pill{background:#eef4f1;border:1px solid #dbe7e1;color:#54716a;padding:0 12px}
QPushButton#pill:checked{background:#d9f6e8;color:#007360;border-color:#b2dfce}
QPushButton#pill:hover{border-color:#007360}
QPushButton#tool:disabled,QPushButton#line:disabled{color:#a9b7b5}
QLineEdit,QComboBox{background:#fff;padding:5px 9px;border:1px solid #d3e0db;border-radius:7px;selection-background-color:#0c826c}
QLineEdit:focus,QComboBox:focus{border:1px solid #08816c}
QComboBox QAbstractItemView{background:white;color:#16393b;border:1px solid #d9e4df;outline:none}
QScrollBar:vertical{background:transparent;width:8px;margin:3px 0px}
QScrollBar::handle:vertical{background:#c8dad3;min-height:28px;border-radius:4px}
QScrollBar::handle:hover{background:#84afa2}
QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical{height:0}
QScrollBar::add-page:vertical,QScrollBar::sub-page:vertical{background:transparent}
QProgressBar{background:#e6efec;border-radius:3px;border:none}
QProgressBar::chunk{background:#24ac8f;border-radius:3px}
QMessageBox{background:white}
QMessageBox QPushButton{background:#057562;color:white;min-height:32px}
"""

