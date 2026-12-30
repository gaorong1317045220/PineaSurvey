"""Pinea Survey. Maix RGB888 at 640x480. Nothing in this module drives a sensor."""
from field67 import acknowledged,space_label
import panel69
ZONES=('自动分区','房间一','走廊','房间二','客厅','卧室','厨房','卫生间','办公室','设备间','阳台')
DURATION=(12,68,110,42)
ZONE=(245,68,144,42)
REC_ZONE=(10,6,113,44)
GROUPS=((1,3,2),(8,9,0),(4,5,6),(7,10,0))
ZONE_ORDER=(0,1,3,2,8,9,4,5,6,7,10)
def step_zone(index,step,guide,seq,stamp,now):
 # Use the same first three choices as the on-screen picker. Keep old stored IDs.
 slot=(ZONE_ORDER.index(index)+step)%len(ZONE_ORDER)
 return change(ZONE_ORDER[slot]-1,guide,seq,stamp,now)
ROW=tuple((10+156*i,122,151,48) for i in range(4))
def select(x,y,page):
 for i,(bx,by,bw,bh) in enumerate(ROW):
  if bx<=x<bx+bw and by<=y<by+bh:
   return GROUPS[page%len(GROUPS)][i] if i<3 else -2
 return -1
def selector(g,rect,txt,p,idx,page):
 bg,br,white,gray,mint,gold,green,red,card=p
 for box,n in zip(ROW,GROUPS[page%len(GROUPS)]+(-2,)):
  rect(g,*box,10,fill_col=mint if n==idx else bg,border_col=br,border_w=1)
  txt(g,box,'更多分区' if n<0 else room(n),bg if n==idx else mint if n<0 else white,.91)
def room(index):return ZONES[index%len(ZONES)]
def change(index,guide,seq,stamp,now):
 index=(index+1)%len(ZONES)
 if guide is not None:
  guide.log(max(0,now-guide.start),'zone_mark',label=room(index),seq=seq,ts_ns=stamp)
  guide.next_due=min(guide.next_due,max(0,now-guide.start)+1.5)
 return index
def logo(g,x,y,c,white):
 for a,b,d,e in ((0,8,15,0),(15,0,30,8),(30,8,30,26),(30,26,15,34),(0,8,0,26),(0,26,10,31),(15,17,15,34),(15,17,29,10)):
  g.draw_line(x+a,y+b,x+d,y+e,c,thickness=2)
 g.draw_circle(x+9,y+15,3,white,thickness=-1)
def top(g,rect,txt,p,hw,battery,fps,imu,net,space,recording,elapsed,idx,using,mm,age,hz,ack,mode=''):
 bg,border,white,gray,mint,gold,green,red,card=p
 g.draw_rect(0,0,640,56,bg,thickness=-1)
 if not recording:
  logo(g,14,11,mint,white)
  g.draw_string(57,6,'松果智能量房仪',white,scale=.91)
  g.draw_string(58,30,'PINEA SURVEY',mint,scale=.61)
  txt(g,(215,2,121,27),('IMU 就绪' if imu else '等待 IMU'),green if imu else gold,.79)
  txt(g,(215,27,121,26),('%.0f fps'%fps if fps else '取景中'),gray,.71)
  txt(g,(332,2,190,27),net,mint if ' ' in net else gold,.71)
  txt(g,(332,27,190,25),space_label(space),gray if space>=192 else red,.72)
 else:
  rect(g,*REC_ZONE,10,fill_col=card)
  txt(g,REC_ZONE,room(idx)+'  +',mint,.78)
  g.draw_circle(142,28,5,red,thickness=-1)
  txt(g,(148,1,84,54),'%02d:%02d'%(elapsed//60,elapsed%60),white,1.02)
  if using:
   txt(g,(235,1,156,51),'%.3f m'%(mm/1000.) if mm>20 and age<1.2 else '等待距离',gold if mm<=20 or age>=1.2 else white,1.19)
   txt(g,(386,2,138,26),'斜距  %.0f Hz'%hz if age<1.2 else '检查回包',gold,.75)
  else:
   unsafe=ack and not acknowledged(ack)
   txt(g,(240,1,145,52),'核对关光' if unsafe else '无光采集',red if unsafe else white,1.)
   txt(g,(386,2,138,26),mode or '定位准备',mint,.75)
  txt(g,(380,28,150,25),('%.0f fps'%fps)+('  ·  IMU' if imu else '  ·  待查'),gray if imu else red,.70)
 for x in (207,332,527) if not recording else (527,):
  g.draw_line(x,11,x,45,border,thickness=1)
 for i,(name,v) in enumerate((('机身',battery),('手柄',hw.get('soc') if hw.get('det') else None))):
  pct=panel69.pct(v)
  txt(g,(531,2+i*25,108,26),name+' '+pct,gray if pct=='--' else red if v<15 else gold if v<30 else white,.76)
 g.draw_line(0,55,640-1,55,border,thickness=1)
def home(g,rect,txt,p,short,idx,hw,ack,ready,arm,ai,ctrl):
 bg,border,white,gray,mint,gold,green,red,card=p
 for box,name,c in [(DURATION,'70 秒' if short else '10 分钟',white),(ZONE,room(idx)+'  +',mint),(panel69.TEST,'手柄检查' if panel69.available(hw) else '连接检查',white if panel69.available(hw) else gold)]:
  rect(g,*box,11,fill_col=bg)
  txt(g,box,name,c,.86)
 danger=not hw.get('low') or bool(ack and not acknowledged(ack))
 if danger:msg='请核对激光是否已关闭，检查手柄连接'
 elif arm:msg='确认光路安全，再点开始。避开人眼、玻璃和镜面'
 elif not ready:msg='等待惯性数据，检查剩余空间'
 elif panel69.available(hw):msg='左右切房间   ·   长按测量准备   ·   中键看操作'
 else:msg='先停稳三秒，再沿墙缓慢移动' if ai else '本地模式  ·  长按中键说口令'
 rect(g,10,351,620,43,11,fill_col=bg)
 g.draw_circle(30,372,5,red if danger else gold if arm or not ready else mint,thickness=-1)
 txt(g,(42,351,578,43),msg,red if danger else gold if arm or not ready else white,.89)
def dock(g,rect,txt,p,buttons,recording,ai,busy,using,sweep,armed,shot):
 bg,br,white,gray,mint,gold,green,red,card=p
 g.draw_rect(0,402,640,78,bg,thickness=-1)
 if recording:
  labels=['标墙中' if sweep else '按住标墙' if using else '记位置',shot if using else '查遗漏','取消' if busy else '问面壁' if ai else '口令','AI 开' if ai else '本地','停光保存' if using else '结束保存']
  colors=[(mint,bg) if sweep else (card,white),(card,white),(card,mint if ai else white),(card,mint if ai else gray),(red,bg)]
 else:
  labels=['无光采集','确认出光' if armed else '激光采集','取消' if busy else '问面壁' if ai else '口令','AI 开' if ai else '本地','退出']
  colors=[(mint,bg),(red if armed else gold,bg),(card,mint if ai else white),(card,mint if ai else gray),(card,gray)]
 for idx,(box,lbl,(base,ink)) in enumerate(zip(buttons,labels,colors)):
  rect(g,*box,12,fill_col=base)
  txt(g,box,lbl,ink,.98 if idx in (0,1,4) else .88)
def speak_bar(g,rect,txt,p,s):
 bg,br,white,gray,mint,gold,green,red,card=p
 rect(g,8,351,624,48,12,fill_col=bg)
 for i,n in enumerate((4,9,15,6,12,4)):
  g.draw_line(31+i*5,375-n,31+i*5,375+n,mint,thickness=2)
 msg=s.status+('   ·   不说话就帮你看画面' if '请说话' in s.status else '')
 txt(g,(64,351,550,48),msg,white,.92 if len(msg)<=23 else .77)

def help_card(g,rect,txt,p,live,ai):
 bg,br,white,gray,mint,gold,green,red,card=p
 rect(g,38,71,564,277,17,fill_col=bg,border_col=br,border_w=1)
 txt(g,(54,79,124,39),'手柄操作',mint,1.)
 txt(g,(193,79,383,39),'采集中   /   按键可直接操作' if live else '取景   /   按中键收起',gray,.83)
 lines=[
  ('测量键','短按结束采集，进清单' if live else '长按，松开后按中键确认出光'),
  ('中键',('短按记点' if live else '短按看操作')+'    '+('长按提问，不说话看图' if ai else '长按说口令')),
  ('左 / 右','切换房间    长按看操作' if live else '切换房间    长按左进入自检'),
  ('上拨',('查遗漏' if live else '切换录制时长')+'    长按切换 AI'),
  ('下拨','切换小地图    长按标墙' if live else '短按无光采集    长按退出')]
 for i,(k,act)in enumerate(lines):
  y=121+36*i
  if i%2==0:rect(g,49,y,542,36,6,fill_col=card)
  txt(g,(52,y,127,36),k,gold if not i else mint,.83)
  txt(g,(182,y,399,36),act,white,.82)

