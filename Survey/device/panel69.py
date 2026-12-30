"""RM01 RunLock R2 rear screen and strictly local key routing. No hardware imports."""
import os
import json
from pathlib import Path

ORDER=('MEAS','OK','UP','DOWN','PREV','NEXT')
WORDS=('测量','中键','上','下','左','右')
PINS=('MEAS','OK','NEXT','PREV','UP','DOWN')
DIRECTIONS=set(ORDER[2:])
TEST=(504,68,124,42)
RESET=(16,400,156,64)
SAVE=(184,400,254,64)
EXIT=(450,400,174,64)

def available(d):
    return bool(d.get('det') and d.get('stable') and d.get('online') and d.get('ready') and not d.get('fault'))

class Controls:
    def __init__(self,config):
        self.config=Path(config)
        self.directions={}
        self.blocked=False
        self.cancel()
        self.reset()
        try:
            sample=json.loads(self.config.read_bytes())
            if isinstance(sample,dict) and set(sample)==DIRECTIONS and set(sample.values())==DIRECTIONS:
                self.directions=sample
        except (OSError,TypeError,ValueError):pass

    def cancel(self):
        self.until=0.
        self.pending_mode=''
        self.neutral=False
        self.shown=False

    def reset(self):
        self.cancel()
        self.learn=[]
        self.message=''

    def teach(self,d,events):
        self.cancel()
        if not available(d):
            if not d.get('stable'):self.reset()
            return
        if len(events)!=1 or len(self.learn)==6:return
        key,kind=events[0]
        i=len(self.learn)
        if kind!='short':
            self.message='请短按后松开'
        elif (i<2 and key!=ORDER[i]) or (i>=2 and key not in DIRECTIONS):
            self.message='收到 P%d，请核对按键位置'%PINS.index(key)
        elif key in self.learn:
            self.message='这个触点已测，请检查键帽'
        else:
            self.message=''
            self.learn.append(key)

    def commit(self,d):
        if len(self.learn)!=6 or not available(d) or d.get('keys'):
            self.message='请先测完六键并松开'
            return False
        data=dict(zip(self.learn[2:],ORDER[2:]))
        tmp=self.config.with_suffix('.tmp')
        try:
            tmp.write_text(json.dumps(data),encoding='ascii')
            os.replace(tmp,self.config)
        except OSError:
            self.message='方向保存失败，请检查存储'
            return False
        self.directions=data
        self.message='方向已保存'
        return True

    def route(self,mode,d,events,now,touch=False):
        # Emergency stop must still win if a finger is resting on the screen.
        if mode=='rec' and available(d) and any(k=='MEAS' for k,t in events):
            self.cancel()
            return 'stop'
        if touch or not available(d) or len(events)>1:
            self.cancel()
            return ''
        if self.blocked:
            if not d.get('keys') and not events:self.blocked=False
            return ''
        if self.until and (now>=self.until or mode!=self.pending_mode):
            self.cancel()
            return 'cancel' if events else ''
        if self.until and not events and not d.get('keys'):self.neutral=True
        if not events:return ''
        key,kind=events[0]
        if self.until:
            confirm=(self.shown and self.neutral and key=='OK' and kind=='short'
                     and not d.get('keys') and self.until-4.55<=now<self.until)
            self.cancel()
            return ('resume_confirm' if mode=='review' else 'confirm') if confirm else 'cancel'
        if key in DIRECTIONS:
            if not self.directions:return 'learn' if mode=='idle' else ''
            key=self.directions[key]
        if mode=='idle' and key=='MEAS':
            if kind=='long':
                self.until=now+5.
                self.pending_mode='idle'
                return 'arm'
            return 'hint'
        if mode in ('idle','rec') and key=='OK' and kind=='long':return 'mic'
        if mode=='review' and key=='UP' and kind=='long':
            self.until=now+5.
            self.pending_mode='review'
            return 'resume_arm'
        if kind=='long':
            return {
                'idle':{'UP':'ai','DOWN':'exit','PREV':'learn','NEXT':'help'},
                'rec':{'UP':'ai','DOWN':'sweep','PREV':'help','NEXT':'help'},
                'saved':{'DOWN':'exit'},
            }.get(mode,{}).get(key,'')
        if kind!='short':return ''
        return {
            'idle':{'OK':'help','UP':'time','DOWN':'unlit','PREV':'room_prev','NEXT':'room_next'},
            'rec':{'OK':'mark','UP':'check','DOWN':'map','PREV':'room_prev','NEXT':'room_next'},
            'review':{'OK':'save','MEAS':'save','PREV':'prev_page','NEXT':'page','UP':'resume_hint'},
            'saved':{'OK':'back','MEAS':'back','PREV':'switch','NEXT':'switch'},
        }.get(mode,{}).get(key,'')

    def diagnostic(self,d,events):
        if not available(d) or len(events)!=1:return ''
        key,kind=events[0]
        if kind=='long':
            if key=='MEAS':return 'back'
            if key=='OK':return 'commit'
            return 'reset'
        return ''

def pct(n):
    return str(n)+'%' if isinstance(n,int) and 0<=n<=100 else '--'

def power(hud,w,label,palette,d,cam):
    bg,border,white,gray,cyan,yellow,green,red,dark=palette
    for i,(title,n) in enumerate((('机身',cam),('手柄',d.get('soc') if d.get('det') else None))):
        c=gray if pct(n)=='--' else red if n<15 else yellow if n<30 else white
        label(hud,(w-99,3+i*24,96,25),title+' '+pct(n),c,scale=.73)

def draw(hud,rect,label,palette,d,cam,ctrl,ack_failed=False):
    bg,border,white,gray,cyan,yellow,green,red,dark=palette
    hud.draw_rect(0,0,640,480,bg,thickness=-1)
    hud.draw_string(18,14,'装机自检',white,scale=1.15)
    hud.draw_string(134,20,'PINEA SURVEY',gray,scale=.76)
    label(hud,(322,8,302,44),'不录制   ·   不启动激光',cyan,scale=.82)
    v=d.get('volts') if d.get('det') else None
    raw=d.get('raw')
    cards=[('手柄连接','已接入' if d.get('det') else '检查排线',green if d.get('det') else yellow),
           ('按键芯片','在线' if d.get('online') else '无响应',green if d.get('online') else yellow),
           ('机身电量',pct(cam),white),
           ('手柄电量',('%s  %.2f V'%(pct(d.get('soc')),v)) if v else '--',yellow if d.get('alert') else white)]
    for i,(name,val,c) in enumerate(cards):
        x=16+i*154
        rect(hud,x,64,146,80,10,fill_col=dark)
        label(hud,(x,70,146,28),name,gray,scale=.74)
        label(hud,(x,98,146,40),val,c,scale=.90)
    n=len(ctrl.learn)
    problem=d.get('fault') or ('检查 J2 到 J102 排线' if not d.get('det') else
             d.get('error') or ('等待连接稳定' if not available(d) else ''))
    title='请短按「'+('上方测量键' if n==0 else WORDS[n])+'」并松开' if n<6 else '六个触点已测完，请保存方向'
    label(hud,(14,151,612,46),problem or title,yellow if problem else white,scale=1.)
    for i,name in enumerate(WORDS):
        x=16+103*i
        color=green if i<n else cyan if n==i else gray
        rect(hud,x,206,94,79,10,fill_col=dark,border_col=color if i<=n else border)
        label(hud,(x,211,94,36),name,color,scale=.90)
        sub='P'+str(PINS.index(ctrl.learn[i])) if i<n else ('待按' if i==n else '·')
        label(hud,(x,247,94,30),sub,color,scale=.74)
    down=', '.join('P'+str(j) for j in range(6) if raw is not None and not raw&(1<<j))
    text=ctrl.message or ('当前触点  '+down if down else '按实际方向操作，五向键可以重新学习')
    label(hud,(12,291,616,34),text,cyan,scale=.80)
    good=d.get('low') and not ack_failed
    label(hud,(12,329,616,30),('L_ON 低电平' if good else '请立即核对关光')+
        '   ·   UART2 未测试   ·   滑锁请看实物',gray if good else red,scale=.71)
    label(hud,(12,361,616,27),'电池告警信号有效，请检查电量' if d.get('alert') else
          '长按方向重测   ·   长按中键保存   ·   长按测量返回',yellow if d.get('alert') else gray,scale=.71)
    for slot,name,color in [(RESET,'重测',white),(SAVE,'保存方向',cyan if n==6 and not problem else gray),(EXIT,'返回取景',white)]:
        rect(hud,*slot,12,fill_col=dark,border_col=color if color==cyan else border)
        label(hud,slot,name,color,scale=.92)

