"""Native desktop for paired PineaCAM sessions. No camera or emitter control."""
import os,sys,traceback,time,json,hashlib,threading,shutil,re
from pathlib import Path
from PyQt5.QtCore import Qt,QThread,QTimer,pyqtSignal,QUrl,QSize,QLockFile,QEvent
from PyQt5.QtWidgets import QApplication,QMainWindow,QListWidget,QListWidgetItem,QWidget,QHBoxLayout,QVBoxLayout,QStackedWidget,QMessageBox,QLineEdit,QProgressBar,QComboBox,QFileDialog,QAbstractItemView,QFrame,QSizePolicy,QShortcut
from PyQt5.QtGui import QPixmap,QDesktopServices,QKeySequence
from look import *
import paired,renderstudio

def open_target(file,frag=''):
 file=Path(file)
 if not file.exists():return False
 url=QUrl.fromLocalFile(str(file.resolve()));url.setFragment(frag)
 return QDesktopServices.openUrl(url)
def hint(t):return L(t,13,muted,False,wrap=True)
def strip(parent,t):
 r=row(None,12);lab=L(t,17,ink,True);r.addWidget(lab);r.addStretch();parent.addLayout(r);return r
def format_count(n):
 return '—' if n is None else format(n,',')
def mib(n):
 return ('%.1f GB'%(n/1e9))if n>=1e9 else ('%d MB'%max(1,round(n/1e6)))
def info(k,d,remote,cache):
 o=dict(key=k,path=d,img=None,selected=False,valid=False,warn=False,state='待导入',size=mib(remote.get(k,0)),where='松果 CAM',tm='',stats=[None]*3)
 if not d:return o
 try:
  s,t,good=api.inspect_take(d)
  if k not in cache:
   pix=QPixmap();pix.loadFromData(api.preview_file(d),'JPG');cache[k]=pix
  q=api.read(d/'quality63.json').get('status',{})
  numbers=q.get('saved',[])[:3]
  mode='三路' if s=='三路已存' else '仅视觉' if s=='无激光' else s
  o.update(valid=good,where='本机' if k not in remote else '已接收',size=mib((d/'session.pvio').stat().st_size),img=cache[k],state=mode,tm=t,warn=s not in ('三路已存','待校验'),stats=numbers if len(numbers)==3 else [None]*3)
 except Exception:o.update(state='文件异常',warn=True,where='请检查')
 return o
class Runner(QThread):
 progress=pyqtSignal(int,str)
 success=pyqtSignal(object)
 problem=pyqtSignal(str)
 def __init__(self,fn,owner):
  super().__init__(owner);self.fn=fn
 def run(self):
  try:self.success.emit(self.fn(self.progress.emit))
  except paired.Busy:self.problem.emit('设备使用中，保存并退出采集后自动检查')
  except paired.Stop:self.problem.emit('本轮接收已取消')
  except Exception as e:self.problem.emit(str(e)[:500] or type(e).__name__)
class Desk(QMainWindow):
 def __init__(self,test=False):
  super().__init__()
  self.test=test;self.isBusy=False;self.job=None;self.reading=False;self.scanner=None;self.quitPending=False;self.epoch=0;self.stop=threading.Event()
  self.local={};self.remote={};self.cards={};self.thumbs={};self.selected=set();self.projects={};self.current='';self.result=None;self.connected=False
  api.ROOT.mkdir(exist_ok=True,parents=True)
  self.state=paired.load() or dict(mode='off',ip='')
  self.prefs=api.ROOT/'desk.json';self.config=api.read(self.prefs)
  self.setWindowTitle('松果智能量房仪  ·  Pinea Survey');self.resize(1256,812);self.setMinimumSize(985,646)
  self.setWindowIcon(QIcon(str(HERE/'pinea.ico')));self.setAcceptDrops(True)
  root=QWidget();root.setObjectName('root');self.setCentralWidget(root)
  self.base=box(root,0);header=QFrame();header.setObjectName('top');header.setFixedHeight(73);self.base.addWidget(header)
  top=row(header,10,(31,0,29,0))
  iconPanel=QLabel();iconPanel.setPixmap(QPixmap(str(HERE/'pinea.png')).scaled(41,41,Qt.KeepAspectRatio,Qt.SmoothTransformation))
  top.addWidget(iconPanel);mark=box(None,1);mark.addWidget(L('松果智能量房仪',17,ink,True));mark.addWidget(L('P I N E A   S U R V E Y',10,pine,True,'Segoe UI'));mark.setContentsMargins(0,12,0,12);top.addLayout(mark)
  top.addStretch()
  self.nav=[]
  for i,label in enumerate(['采集库','项目成果','连接与设置']):
   b=button(label,lambda i=i:self.goto(i),['camera','data','unit'][i],'tab',72);b.setCheckable(True);top.addWidget(b);self.nav.append(b)
  top.addStretch()
  self.link=button('检查设备',lambda:self.goto(2),None,'pill',32);self.link.setMinimumWidth(132);top.addWidget(self.link)
  self.stack=QStackedWidget();self.base.addWidget(self.stack,1)
  self.capture();self.results();self.settings()
  self.workbar=QFrame();self.base.addWidget(self.workbar)
  bar=box(self.workbar,6,(33,4,33,4))
  r=row();self.msg=L('',13,pine,True);r.addWidget(self.msg,1);self.steps=L('',12,muted);r.addWidget(self.steps);bar.addLayout(r)
  self.progress=QProgressBar();self.progress.setRange(0,7);self.progress.setFixedHeight(6);self.progress.setTextVisible(False);bar.addWidget(self.progress)
  self.workbar.hide()
  foot=row(None,12,(34,3,31,11));self.status=L('',12,muted);self.status.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Preferred)
  foot.addWidget(self.status,1)
  self.storage=button('工作目录',lambda:open_target(api.ROOT),'folder','tool',32);foot.addWidget(self.storage)
  self.base.addLayout(foot)
  self.goto(0);self.refresh_local();self.refresh_projects();self.notice('选择同一现场的一段或多段录像。导入会保留设备原件。')
  self.scanTimer=QTimer(self);self.scanTimer.setInterval(40000);self.scanTimer.timeout.connect(self.scan)
  if not test:self.scanTimer.start();QTimer.singleShot(280,self.scan)
  QShortcut(QKeySequence('F5'),self,activated=self.refresh)
  self.stopKey=QShortcut(QKeySequence('Space'),self,activated=self.space)
  self.stopKey.setContext(Qt.WidgetWithChildrenShortcut)
  self.stopKey.setParent(self.lst)
 def goto(self,i):
  for j,b in enumerate(self.nav):b.setChecked(i==j)
  self.stack.setCurrentIndex(i)
  if i==1 and hasattr(self,'status'):self.refresh_projects()
 def page(self,title,sub):
  page=QWidget();self.stack.addWidget(page);frame=box(page,16,(32,19,32,10))
  r=row(None,10);titleblock=box(None,3);titleblock.addWidget(L(title,24,ink,True));titleblock.addWidget(L(sub,13,muted))
  r.addLayout(titleblock);r.addStretch();frame.addLayout(r)
  body=row(None,18);frame.addLayout(body,1)
  return r,body
 def listing(self):
  ls=QListWidget();ls.setSelectionMode(QAbstractItemView.SingleSelection);ls.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff);ls.setVerticalScrollMode(QAbstractItemView.ScrollPerPixel)
  ls.setItemDelegate(Library(ls));ls.setMouseTracking(True);ls.setCursor(Qt.PointingHandCursor);ls.setUniformItemSizes(True);ls.setSpacing(1);return ls
 def stats(self,b,names):
  rr=row(None,8);labs=[]
  for nm in names:
   z=box(None,1);a=L('',21,ink,True,'Segoe UI');labs.append(a);z.addWidget(a);z.addWidget(L(nm,12,muted));rr.addLayout(z,1)
  b.addLayout(rr);return labs
 def capture(self):
  tools,body=self.page('采集库','将同一现场、有重叠视角的录像放进一个项目。')
  self.importer=button('从文件夹导入',self.pickdir,'add');tools.addWidget(self.importer)
  self.reload=button('检查新录像',self.refresh,'refresh');tools.addWidget(self.reload)
  card1,b=card(17,8);body.addWidget(card1,56);summary=row(None,8);self.summary=L('采集记录',15,ink,True);summary.addWidget(self.summary);summary.addStretch()
  self.filter=QComboBox();self.filter.addItems(['全部来源','本机录像','松果 CAM','待接收']);self.filter.setFixedWidth(128);self.filter.currentIndexChanged.connect(self.refresh_list);summary.addWidget(self.filter);b.addLayout(summary)
  self.lst=self.listing();self.lst.itemClicked.connect(self.clicked);self.lst.currentItemChanged.connect(self.focus);b.addWidget(self.lst,1)
  self.empty=hint('未找到录像。连接设备或拖入包含 session.pvio 的原始文件夹。');self.empty.setAlignment(Qt.AlignCenter);b.addWidget(self.empty,1)
  rr=row(None,9);self.checked=L('未选择',13,pine,True);rr.addWidget(self.checked);rr.addStretch();self.clear=button('清空选择',self.unselect,None,'tool',30);rr.addWidget(self.clear);b.addLayout(rr)
  card2,b=card(19,10);body.addWidget(card2,44);line=strip(b,'原始画面')
  self.rawLink=button('所在文件夹',self.viewlocal,'go','tool',31);line.addWidget(self.rawLink)
  self.picture=Preview();b.addWidget(self.picture,4)
  self.numbers=self.stats(b,['相机帧','惯性采样','激光采样'])
  self.caption=hint('');self.caption.setMinimumHeight(35);b.addWidget(self.caption)
  r=row(None,5)
  self.assist=button('面壁辅助',self.toggle_ai,'spark','pill',34);self.assist.setCheckable(True);self.assist.setChecked(bool(self.config.get('assist',False)));self.assist.setToolTip('开启时，处理选中录像会用本机保存的面壁凭据复核候选画面。关闭后仅本地处理。')
  self.render=button('室内效果',self.toggle_render,'colors','pill',34);self.render.setCheckable(True)
  self.render.setChecked(bool(self.config.get('render',True)) and bool(renderstudio.blender()));self.render.setEnabled(bool(renderstudio.blender()))
  self.render.setStyleSheet('padding:0px 8px;');self.downloadTip=''
  self.render.setToolTip('生成定尺方案后，使用本机 Blender 按各套家具位置绘制效果图。可关闭以缩短处理时间。')
  r.addWidget(self.assist);r.addWidget(self.render);r.addStretch();self.download=button('只接收原件',self.receive,'down','tool',34);self.download.setStyleSheet('padding:0px 4px');r.addWidget(self.download);b.addLayout(r)
  self.processButton=button('选择录像开始处理',self.run,'right','go',46);b.addWidget(self.processButton)
  self.update_ai()
 def results(self):
  tools,body=self.page('项目成果','查看图纸和布置提案，或从「提示回放」核对每次面壁判断与本机提醒。')
  tools.addWidget(button('回到采集库',lambda:self.goto(0),'camera'))
  left,b=card(18,10);body.addWidget(left,43)
  q=strip(b,'已保存项目');q.addWidget(button('刷新',self.refresh_projects,'refresh','tool',30))
  self.jobs=self.listing();self.jobs.currentItemChanged.connect(self.display_report);self.jobs.itemDoubleClicked.connect(lambda *_:self.report());b.addWidget(self.jobs,1)
  self.noProject=hint('处理完成后，项目会出现在这里。');self.noProject.setAlignment(Qt.AlignCenter);b.addWidget(self.noProject,1)
  right,b=card(19,11);body.addWidget(right,57)
  r=row(None,6);self.outTitle=L('空间图纸',18,ink,True);r.addWidget(self.outTitle,1);self.folder=button('项目文件夹',self.openjob,'folder','tool',30);r.addWidget(self.folder);b.addLayout(r)
  self.plan=Sheet();b.addWidget(self.plan,4);self.metrics=self.stats(b,['定位视角','空间点','有效判读','布置提案'])
  self.takeInfo=hint('');b.addWidget(self.takeInfo)
  self.details=[];r=row(None,8)
  for nm,ico,to in [('现场手记','notes','notes'),('提示回放','notes','guide'),('面壁复核','spark','review'),('设计提案','colors','design')]:
   q=button(nm,lambda to=to:self.report(to),ico,'pill',36);self.details.append(q);r.addWidget(q,1)
  b.addLayout(r)
  r=row();self.makeArt=button('生成效果',self.renderReport,'colors','line',45);self.cad=button('打开 DXF',self.openCad,'go','line',45);self.read=button('查看交互报告',self.report,'go','go',45);r.addWidget(self.cad);r.addWidget(self.makeArt);r.addWidget(self.read,1);b.addLayout(r)
 def settings(self):
  tools,body=self.page('连接与设置','工作台只读取已经保存的录像。录制和出光都由现场操作者控制。')
  tools.addWidget(button('查看拍摄卡',self.guide,'notes'))
  card1,b=card(23,13);body.addWidget(card1,56)
  b.addWidget(L('已配对的松果 CAM',18,ink,True))
  b.addWidget(hint('电脑和设备连到同一局域网。若地址变化，在下方更新，只连接你已经配对的机身。'))
  b.addWidget(L('局域网地址',13,muted,True));r=row();self.ip=QLineEdit(self.state['ip']);self.ip.setFixedHeight(39);r.addWidget(self.ip,1);self.connect=button('检查连接',self.change,'refresh');r.addWidget(self.connect);b.addLayout(r)
  b.addWidget(L('工作台打开时',13,muted,True));self.receiveMode=QComboBox();self.receiveMode.addItems(['仅提示新录像','自动接收新录像到电脑','手动检查']);self.receiveMode.setCurrentIndex(['notice','auto','off'].index(self.state['mode']));self.receiveMode.setFixedHeight(40);b.addWidget(self.receiveMode)
  b.addWidget(hint('自动接收只复制启用后新保存的原件。旧录像仍可在采集库手动选择。接收时会核对文件摘要。'))
  self.connText=hint('正在等待检查');self.connText.setMinimumHeight(42);b.addWidget(self.connText);b.addStretch()
  self.apply=button('保存连接设置',self.change,'check','go',45);b.addWidget(self.apply)
  card2,b=card(22,11);body.addWidget(card2,44)
  self.product=Preview();b.addWidget(self.product,3);b.addWidget(L('采集到交付',17,ink,True))
  for t in ('01    房间之间连续拍，进出门时放慢。','02    多段录制请保留共同门框和墙角。','03    保存后回到采集库，选中需要的几段。','04    打开报告，核对门窗、墙体和漏拍位置。'):
   b.addWidget(hint(t))
  b.addWidget(hint('当前支持这台松果 CAM 的同步采集包。普通手机视频可用于演示剪辑。'))
 def guide(self):
  f=HERE/'field.pdf' if getattr(sys,'frozen',False) else HERE.parent/'../docs/field.pdf'
  if not open_target(f):self.notice('请从现场与填报文件夹打开双人实拍卡。')
 def notice(self,t):
  self.status.setToolTip(t);self.status.setText(self.status.fontMetrics().elidedText(t,Qt.ElideRight,max(620,self.width()-280)))
 def update_ai(self):
  self.assist.setText('面壁辅助  ·  开' if self.assist.isChecked() else '仅本地处理')
 def toggle_render(self):
  self.config['render']=self.render.isChecked()
  if not self.test:self.prefs.write_text(json.dumps(self.config),'utf8')
  self.notice('完成定尺后将尝试渲染三套效果。' if self.render.isChecked()else '保留三维布置，跳过室内效果渲染。')
 def toggle_ai(self):
  self.update_ai()
  self.config['assist']=self.assist.isChecked()
  if not self.test:self.prefs.write_text(json.dumps(self.config),'utf8')
 def refresh(self):
  self.refresh_local();self.refresh_projects();self.scan(True)
 def refresh_local(self):
  self.local=api.candidates();self.refresh_list()
 def refresh_list(self,*a):
  idx=self.filter.currentIndex();self.lst.blockSignals(True);self.lst.clear()
  keys=set(self.local)|set(self.remote)
  self.selected&=keys;self.cards={k:info(k,self.local.get(k),self.remote,self.thumbs)for k in keys}
  for k in sorted(keys,reverse=True):
   o=self.cards[k];o['selected']=k in self.selected
   if idx==1 and not o['path'] or idx==2 and k not in self.remote or idx==3 and (k not in self.remote or o['path']):continue
   it=QListWidgetItem();it.setData(Qt.UserRole,o);it.setToolTip(k+'  ·  '+o['state']);self.lst.addItem(it)
   if k==self.current:self.lst.setCurrentItem(it)
  n=self.lst.count();self.empty.setVisible(n==0);self.lst.setVisible(n>0);self.summary.setText(f'采集记录   /   {n}')
  if n and not self.lst.currentItem():self.lst.setCurrentRow(0)
  self.lst.blockSignals(False);self.focus(self.lst.currentItem())
 def focus(self,it,*args):
  if not it:
   self.picture.set({});self.current=''
   for lab in self.numbers:lab.setText('—')
   self.caption.setText('可拖入整段录像文件夹，或连接松果 CAM。')
  else:
   o=it.data(Qt.UserRole);self.current=o['key'];self.picture.set(o)
   for lab,v in zip(self.numbers,o['stats']):lab.setText(format_count(v))
   msg='录像保存在设备端。接收后可回看首帧，检查惯性和激光记录。' if not o['path'] else '本段没有激光。可保留手记，或与同一现场有重叠的三路录像拼接。' if o['state']=='仅视觉' else '三路均有记录。是否能形成定尺草图，还要核对相机运动和激光落点。' if o['state']=='三路' else '处理时逐帧校验原件与时间戳。文件异常时请重新导入完整的采集包。'
   self.caption.setText(msg)
  self.rawLink.setEnabled(self.current in self.local);self.updateActions()
 def clicked(self,it):
  if self.isBusy:return
  o=it.data(Qt.UserRole);k=o['key']
  if k in self.selected:self.selected.remove(k)
  elif len(self.selected)>=8:self.notice('单个项目最多合并八段。请先处理同一现场的录像。');return
  else:self.selected.add(k)
  o['selected']=k in self.selected;it.setData(Qt.UserRole,o);self.updateActions()
 def space(self):
  if self.lst.hasFocus()and self.lst.currentItem():self.clicked(self.lst.currentItem())
 def unselect(self):
  self.selected.clear();self.refresh_list()
 def updateActions(self):
  n=len(self.selected);nremote=sum(k not in self.local for k in self.selected)
  hasbad=any(self.cards[k]['state'] in ('文件异常','写入异常','文件不全','格式待查','分辨率不符') for k in self.selected)
  self.checked.setText(f'已选 {n} 段'+(f'    ·    {nremote} 段待接收' if nremote else ''))
  self.clear.setEnabled(n>0 and not self.isBusy)
  self.download.setEnabled(nremote>0 and self.connected and not self.isBusy and not self.reading)
  self.processButton.setEnabled(n>0 and not hasbad and not self.isBusy and (not nremote or self.connected and not self.reading))
  self.processButton.setText(('接收并处理' if nremote else '生成项目报告')+f'   ·   {n} 段' if n else '选择录像开始处理')
 def viewlocal(self):
  if self.current in self.local:open_target(self.local[self.current])
 def refresh_projects(self,target=None):
  self.jobs.blockSignals(True);self.jobs.clear();self.projects={}
  for p in api.reports():
   data=api.read(p.parent/'project.json')
   if not data or 'sources'not in data:continue
   k=p.parent.name;info=dict(data);rooms=info.get('rooms',[])or []
   title=' · '.join(rooms[:3]) if rooms else info.get('mode','现场记录')
   tag='辅助' if info.get('ai')else '本地'
   info.update(key=k,report=p,title=title+'    /    '+tag,time=info.get('created',''),selected=False)
   self.projects[k]=info;it=QListWidgetItem();it.setData(Qt.UserRole,info);it.setToolTip('、'.join(info['sources']));self.jobs.addItem(it)
   if k==(target or self.result):self.jobs.setCurrentItem(it)
  if self.jobs.count()and not self.jobs.currentItem():self.jobs.setCurrentRow(0)
  self.jobs.blockSignals(False)
  self.jobs.setVisible(bool(self.projects));self.noProject.setVisible(not self.projects)
  self.display_report(self.jobs.currentItem())
 def display_report(self,item,*args):
  if item:
   o=item.data(Qt.UserRole);self.result=o['key'];base=o['report'].parent
   self.outTitle.setText(o['mode']+'  /  '+(str(o.get('doors','—'))+' 门位  ·  '+str(o.get('windows','—'))+' 窗位' if o.get('metric') else str(o.get('shots',0))+' 条记录'))
   img=next((self.cards[k]['img']for k in o['sources']if k in self.cards and self.cards[k]['path']),None)
   self.plan.set(dict(img=img,plan=api.read(base/'evidence.json') if o.get('metric')else None,key=o['sources'][0]))
   for a,num in zip(self.metrics,['registered','points','review','styles']):a.setText(format_count(o.get(num)))
   g=o.get('guidance') or {}
   suffix='    ·    面壁触发 %d 条，本机触发 %d 条'%(g['direct'],g['local']) if g.get('total') else ''
   self.takeInfo.setText('、'.join(date(k)for k in o['sources'][:2])+(' 等' if len(o['sources'])>2 else '')+'    ·    '+format_count(o.get('frames'))+' 帧'+suffix)
   self.takeInfo.setToolTip(o.get('why','') or '门窗位置为候选，建议对照现场核实。')
   for b,ok in zip(self.details,[True,(base/'guide.html').is_file(),True,bool(o.get('styles'))]):b.setEnabled(ok)
   self.makeArt.setText('效果原图' if o.get('renders') else '生成效果')
   self.makeArt.setEnabled(bool(o.get('metric')and o.get('styles') and (o.get('renders') or renderstudio.blender()))and not self.isBusy)
   self.cad.setEnabled(bool(o.get('metric'))and (base/'plan.dxf').exists())
  else:
   self.outTitle.setText('空间图纸');self.result=None;self.plan.set({})
   for a in self.metrics:a.setText('—')
   for b in [self.cad,self.makeArt,*self.details]:b.setEnabled(False)
   self.takeInfo.setText('尚未生成项目。')
  self.folder.setEnabled(bool(item));self.read.setEnabled(bool(item))
 def report(self,to='space'):
  if not self.result:return
  rec=self.projects[self.result]
  if to=='guide':
   if not open_target(rec['report'].parent/'guide.html'):self.notice('该项目没有提示回放。')
   return
  if to=='space' and not rec.get('registered'):to='notes'
  if not open_target(rec['report'],to):self.notice('报告无法打开，请检查文件是否被移动。')
 def renderReport(self):
  if self.isBusy or not self.result:return
  info=self.projects[self.result];job=info['report'].parent
  if info.get('renders') and info.get('renders')==info.get('styles'):open_target(job/'concepts');return
  def create(send):
   renderstudio.render_all(job,send)
   return 'result',job
  self.running(create)
 def openCad(self):
  if self.result:
   p=self.projects[self.result]['report'].parent/'plan.dxf'
   if not open_target(p):open_target(p.parent)
 def openjob(self):
  if self.result:open_target(self.projects[self.result]['report'].parent)
 def change(self):
  if self.reading or self.isBusy:return
  try:ip=paired.addr(self.ip.text().strip())
  except Exception as e:self.connText.setText(str(e));return
  mode=['notice','auto','off'][self.receiveMode.currentIndex()]
  self.scan(True,dict(ip=ip,mode=mode))
 def scan(self,manual=False,proposal=None):
  if self.isBusy or self.reading or self.quitPending:return
  if not manual and self.state['mode']=='off':self.link.setText('手动检查');return
  mode=(proposal or self.state)['mode'];ip=(proposal or self.state)['ip']
  self.reading=True;self.stop.clear();self.autoCopy=mode=='auto'and not proposal
  self.connect.setEnabled(False);self.apply.setEnabled(False);self.reload.setEnabled(False);self.updateActions()
  if manual:self.connText.setText('核对机身、标定与完整录像…')
  local=set(self.local);previous=dict(self.state)
  def fn(send):
   cli=paired.Client(ip,self.stop)
   rows=cli.saved()
   fresh=bool(proposal or not previous.get('cal'))
   cfg=dict(mode=mode,ip=ip,seen=sorted(rows),cal=api.sha(api.CAL))if fresh else previous
   todo=paired.pending(rows,cfg,local)
   copy=None
   if mode=='auto'and not fresh and todo:
    k=todo[0];copy=paired.pull(cli,k,lambda s:send(0,s))
   return dict(state=cfg,rows=rows,todo=todo,copy=copy)
  self.scanner=Runner(fn,self)
  self.scanner.progress.connect(self.syncProgress)
  self.scanner.success.connect(self.found)
  self.scanner.problem.connect(self.disconnected)
  self.scanner.finished.connect(self.scanned);self.scanner.start()
 def syncProgress(self,idx,t):self.notice(t)
 def found(self,result):
  cfg=result['state'];self.connected=True;self.state=cfg;self.remote=result['rows']
  n=len(result['todo']);ready=result['copy'];self.link.setChecked(False)
  if ready:self.current=ready.name;self.notice('已接收新录像  '+date(ready.name));n-=1
  cfg['seen']=sorted(set(cfg.get('seen',[]))|(set(self.remote)&set(self.local))|({ready.name}if ready else set()))
  if not self.test:paired.save(cfg)
  self.link.setText('●   设备在线'+(f'  ·  {n} 段新录像'if n else ''))
  self.link.setStyleSheet('color:#007b5e;background:#def6e9;border:1px solid #c9e8dc')
  self.connText.setText('机身与相机标定已匹配。设备内有 '+str(len(self.remote))+' 段完整录像。')
  if not self.isBusy:self.refresh_local()
 def disconnected(self,s):
  self.connected=False;self.link.setStyleSheet('');self.link.setText('设备使用中' if '使用中' in s else '设备未连接')
  self.connText.setText(s)
  if not self.isBusy:self.updateActions()
 def scanned(self):
  self.reading=False;self.reload.setEnabled(not self.isBusy);self.apply.setEnabled(not self.isBusy);self.connect.setEnabled(not self.isBusy);self.scanner.deleteLater();self.scanner=None;self.updateActions()
  if self.quitPending:self.close()
 def changeBusy(self,active):
  self.isBusy=active;self.render.setEnabled(not active and bool(renderstudio.blender()))
  for b in [self.assist,self.importer,self.filter]:b.setEnabled(not active)
  for b in [self.reload,self.apply,self.connect]:b.setEnabled(not active and not self.reading)
  self.updateActions();self.workbar.setVisible(active)
 def running(self,fn):
  if self.isBusy:return
  self.changeBusy(True);self.updateProgress(0,'核对原始采集包');self.job=Runner(fn,self)
  self.job.progress.connect(self.updateProgress);self.job.success.connect(self.completed);self.job.problem.connect(self.failed);self.job.finished.connect(self.idle);self.job.start()
 def updateProgress(self,i,txt):
  self.progress.setValue(i+1)
  self.msg.setText(self.msg.fontMetrics().elidedText(txt,Qt.ElideRight,max(380,self.width()-288)))
  self.steps.setText('处理中    ·    阶段  %d / 7'%(i+1))
 def completed(self,res):
  k,p=res;self.filter.setCurrentIndex(0)
  if k in ('result','partial'):
   self.selected.clear();self.refresh_local();self.refresh_projects(p.name)
   self.goto(1);t=self.projects.get(p.name,{})
   self.notice('已生成'+t.get('mode','报告')+'。'+(t.get('why')or'打开报告查看依据。'))
   if k=='partial':self.notice('图纸已生成，效果图未完成。可在项目成果中单独重试。')
  else:
   self.selected=set(w.name for w in p);self.current=p[-1].name;self.refresh_local()
   self.notice('共 '+str(len(p))+' 段已校验，勾选需要一起处理的录像。')
 def failed(self,msg):
  self.notice(msg)
  if not self.test:QMessageBox.warning(self,'处理未完成',msg)
 def idle(self):
  self.job.deleteLater();self.job=None;self.changeBusy(False);self.refresh_projects()
 def pickdir(self):
  path=QFileDialog.getExistingDirectory(self,'导入原始录像文件夹或包含多段录像的目录',str(api.ROOT))
  if path:self.addDirs([Path(path)])
 def addDirs(self,paths):
  incoming=[]
  for p in paths:
   if not p.is_dir():continue
   if api.complete(p):incoming.append(p)
   else:incoming.extend(d for d in sorted(p.iterdir()) if d.is_dir()and api.complete(d))
  src=sorted(set(d.resolve()for d in incoming))
  if not src:
   self.failed('请选择含 session.pvio、cam0.csv、imu0.csv 和 laser0.csv 的松果 CAM 录像目录。');return
  if len(src)>8:self.failed('请分批导入，每次最多选择八段录像。');return
  self.running(lambda send:('copy',[api.local_take(p,send)for p in src]))
 def dragEnterEvent(self,e):
  if not self.isBusy and e.mimeData().hasUrls() and all(u.isLocalFile()for u in e.mimeData().urls()):e.acceptProposedAction()
 def dropEvent(self,e):
  if not self.isBusy:self.goto(0);self.addDirs([Path(u.toLocalFile())for u in e.mimeData().urls()if u.isLocalFile()]);e.acceptProposedAction()
 def receive(self):self.run(True)
 def run(self,only=False):
  if self.isBusy or not self.selected:return
  if not only and not self.processButton.isEnabled():return
  items=[(k,self.local.get(k)) for k in sorted(self.selected)]
  ip=self.state['ip'];assist=self.assist.isChecked();render=self.render.isChecked()
  def f(send):
   paths=[]
   for k,p in items:
    if not p:p=api.pull(ip,k,lambda s:send(0,s))
    paths.append(p)
   if only:return 'copy',paths
   args=(['--assist'] if assist else [])+[str(p.resolve())for p in paths]
   project=api.engine(args,send);info=api.read(project/'project.json')
   if render and assist and info.get('metric') and info.get('styles') and info.get('renders',0)<info['styles']:
    try:renderstudio.render_all(project,send)
    except Exception as e:
     with (project/'rendering.log').open('a',encoding='utf8')as out:traceback.print_exc(file=out)
     return 'partial',project
   return 'result',project
  self.running(f)
 def closeEvent(self,e):
  if self.isBusy:
   self.notice('正在校验或生成成果。请在处理结束后关闭工作台。');e.ignore();return
  self.scanTimer.stop()
  if self.reading:self.quitPending=True;self.stop.set();e.ignore();return
  super().closeEvent(e)

def main():
 test='--check'in sys.argv
 out=Path(os.environ.get('PINEA_CHECK',str(api.BASE/'work'))) if test else api.ROOT/'logs'
 out.mkdir(exist_ok=True,parents=True)
 if not sys.stderr:sys.stderr=(out/'desk.log').open('a',encoding='utf8')
 if not sys.stdout:sys.stdout=sys.stderr
 def errors(cls,exc,tb):
  traceback.print_exception(cls,exc,tb);sys.stderr.flush()
  if test:app.exit(42)
  else:QMessageBox.warning(None,'工作台','本次操作未完成，请核对原始文件。\n'+str(exc)[:175])
 QApplication.setAttribute(Qt.AA_EnableHighDpiScaling);QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps)
 app=QApplication(sys.argv[:1]);app.setApplicationName('松果智能量房仪');app.setStyle('Fusion');app.setStyleSheet(stylesheet)
 sys.excepthook=errors
 if not test:
  lock=QLockFile(str(out/'desktop.lock'))
  if not lock.tryLock(80):
   QMessageBox.information(None,'松果智能量房仪','工作台已打开，请从任务栏切换到原窗口。');return 0
 w=Desk(test);avail=app.primaryScreen().availableGeometry()
 if not test:
  w.resize(max(985,min(1320,int(avail.width()*.86))),max(646,min(837,int(avail.height()*.9))))
  if avail.width()<1100 or avail.height()<765:w.showMaximized()
 if test:w.setAttribute(Qt.WA_DontShowOnScreen,True)
 w.show()
 if test:
  def capture():
   try:
    for index in range(3):
     w.goto(index)
     app.processEvents()
     assert not w.grab().isNull()
    print('PASS PyQt',flush=True)
    app.exit(0)
   except BaseException:
    traceback.print_exc();app.exit(3)
  QTimer.singleShot(300,capture)
 return app.exec_()
if __name__=='__main__':sys.exit(main())

