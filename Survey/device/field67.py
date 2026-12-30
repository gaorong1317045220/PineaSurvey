"""P6.9 handheld policy. Pure functions except the explicit OS status probes."""
import os
import socket
import struct
import shutil

class Cadence:
    """Change only VIO frame selection, never packet ingress or raw recording."""
    def __init__(self):
        self.floor=2
        self.last_release=None
        self.delay=1200000000
        self.healthy_since=None
    def step(self,t,queue_ms,age_ms,queued):
        # A queue duration on its own can reflect unrelated clock offsets.
        # Confirm with queued packets or delayed poses. Hysteresis prevents
        # alternating cadence on adjacent frames. All times are sensor times.
        if (queue_ms>=650 and queued>=24) or age_ms>=560:
            want=5
        elif queue_ms>=280 and queued>=14 or age_ms>=385:
            want=4
        elif queue_ms>=145 and queued>=9 or age_ms>=310:
            want=3
        else:
            want=2
        if want>self.floor:
            if self.last_release and 0<t-self.last_release<3000000000:
                self.delay=min(10000000000,self.delay*2)
            elif not self.last_release or t-self.last_release>16000000000:
                self.delay=1200000000
            self.floor=want
            self.healthy_since=None
        elif self.floor>2 and queue_ms<95 and age_ms<265 and queued<10:
            if self.healthy_since is None:self.healthy_since=t
            elif t-self.healthy_since>=self.delay:
                self.last_release=t
                self.floor-=1
                self.healthy_since=t
        else:self.healthy_since=None
        return self.floor

def issue(vio):
    if vio is None:return 'offline'
    if getattr(vio,'error',None) or getattr(vio,'live',None) is False:return 'offline'
    if getattr(vio,'state64','')=='PLACE':return 'place'
    if getattr(getattr(vio,'guard63',None),'lost_at',None) is not None:
        cause=getattr(vio,'loss_cause','')
        if cause=='overflow':return 'overflow'
        if cause in ('imu_gap','camera_gap'):return cause
        if cause in ('jump','stationary_drift','clock','invalid_pose'):return 'jump'
        return 'restart'
    if getattr(getattr(vio,'pace',None),'floor',2)>2:return 'pressure'
    return ''

HINTS={
    'offline':('定位离线','保留原始记录，电脑重建'),
    'place':('已认出旧场景','原坐标待核对'),
    'overflow':('定位队列已满','停稳 3 秒再慢移'),
    'imu_gap':('定位惯性数据断续','停稳后检查采集状态'),
    'camera_gap':('定位图像断续','停稳后检查采集状态'),
    'jump':('位置跳变','停稳 3 秒后缓慢横移'),
    'restart':('定位恢复中','停稳 3 秒再慢移'),
    'pressure':('定位减负','原始采集优先'),
}

def space_mib(root):
    try:return shutil.disk_usage(root).free//(1024**2)
    except OSError:return -1

def net_label():
    # SIOCGIFADDR reads local link metadata. No external network probe.
    try:
        import fcntl
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
            for _,name in sorted(socket.if_nameindex(),key=lambda p:not p[1].startswith('wl')):
                if not name.startswith(('wl','eth','en')):continue
                try:
                    info=fcntl.ioctl(s.fileno(),0x8915,struct.pack('256s',name[:15].encode()))
                    ip=socket.inet_ntoa(info[20:24])
                    if not ip.startswith(('127.','169.254.','0.')):
                        return ('Wi-Fi ' if name.startswith('wl') else 'LAN ')+ip
                except OSError:continue
        return '未联网'
    except (AttributeError,ImportError,OSError):return 'IP 未知'

def space_label(mib):
    if mib<0:return '空间未知'
    return ('余 %.1f GB'%(mib/1024)) if mib>=1024 else ('余 %d MB'%mib)

def acknowledged(ack):
    return ack.get('iHALT') is True and ack.get('iLD:0') is True and ack.get('L_ON_low',True) is True

def preflight(space,imu,laser,ack):
    if space<0:return '无法读取存储，检查设备'
    if space<192:return '空间不足，先导出录像'
    if laser and not imu:return 'IMU 未就绪，暂不启动激光'
    if laser and ack and not acknowledged(ack):return '上段关光未确认，已禁用激光'
    return ''

def confirm(until,now,duration=5.0):
    # Two separate touches, not a button bounce or a latent callback.
    if until<=now:return now+duration,False
    if now<until-duration+.45:return until,False
    return 0.,True

def summary(data,l1,ack):
    cam,imu,laser=data.get('saved',[0,0,0])
    if l1 and not acknowledged(ack):return '请核对激光已关闭',False
    if data.get('write_error') or data.get('quality_error'):return '保存异常，请核对存储',False
    if not cam or not imu or l1 and not laser:return '采集通道不全，请复查',False
    if any(data.get(k) for k in ('dropped','imu_loss','l1_loss','events_loss')):return '已保存，有丢包',False
    if data.get('vio_error') or data.get('guide_error'):return '已保存，辅助功能异常',False
    if data.get('stop_cause'):return '已自动停录，请复查',False
    return ('三路已保存' if l1 else '无激光录像已保存'),True
