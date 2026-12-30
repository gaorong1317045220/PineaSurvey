"""P6.9. Never block a sensor on VIO, image features, disk or a process reset."""
import collections, json, math, os, queue, struct, subprocess, threading, time
try:
    import cv2 as cv, numpy as np
    from anchors64 import AnchorBank
    cv.setNumThreads(1)
except Exception:
    AnchorBank=None
from vio63 import (LiveLocalVIO as Bridge, draw_live_minimap, VIO_BIN,
                   PKT_HEADER,IMG_HEADER,LASER_SAMPLE,quat_xyzw_to_rotmat as rot)
from field67 import Cadence
from guard64 import Health, IDENTITY, Consensus, transform, apply, mm, mv
IMU=struct.Struct('<qI6f')
VIO_CFG=os.path.join(os.path.dirname(os.path.realpath(__file__)),'estimator_config_board.yaml')
ACCEL_BIAS=(-.103,-.265,.037)
USE_ACCEL_PRIOR=True
SHIFT_MS=-15.8
REFINE_OFFSET=True
def debias_imu(data):
    # Native static initialization estimates the residual. Never alter PVIO,
    # the motion detector, timestamps or history on repeated replay.
    bx,by,bz=ACCEL_BIAS
    return b''.join(IMU.pack(t,seq,x-bx,y-by,z-bz,a,b,c)
                    for t,seq,x,y,z,a,b,c in IMU.iter_unpack(data))

def normalized(R):
    u=np.asarray(R,dtype=float)
    x,s,y=np.linalg.svd(u)
    if s[-1]<.98 or s[0]>1.02 or np.linalg.det(u)<0:raise ValueError('not a rotation')
    return tuple(map(tuple,(x@y).tolist()))

def overlap_fit(pairs):
    # The overlap is short, so do not infer scale or a new reference from an
    # almost stationary baseline. Check full poses and the latest match.
    if len(pairs)<5:return None
    window=list(pairs)[-5:]
    if any(not 0 < b[0]-a[0] <= .18 for a,b in zip(window,window[1:])):return None
    if window[-1][0]-window[0][0]<.2:return None
    positions=np.array([x[1][1] for x in window])
    rotations=np.array([x[1][0] for x in window])
    if not np.isfinite(positions).all() or not np.isfinite(rotations).all():return None
    p=np.median(positions,axis=0)
    try:R=normalized(rotations.mean(axis=0))
    except (ValueError,np.linalg.LinAlgError):return None
    dp=float(np.max(np.linalg.norm(positions-p,axis=1)))
    da=math.degrees(math.acos(float(np.clip(((rotations*R).sum(axis=(1,2)).min()-1)/2,-1,1))))
    if dp>.03 or da>1.5 or R[2][2]<.9848:return None
    return (R,tuple(p.tolist())),dp,da
NS=1_000_000_000
BASE=1700000000.
def still_pair(a,b):
    """Two independent stationary views. Never infer stationarity on a blank wall."""
    if AnchorBank is None:return None
    try:
        x,y=[cv.imdecode(np.frombuffer(s,np.uint8),cv.IMREAD_REDUCED_GRAYSCALE_2) for s in (a,b)]
        u=cv.goodFeaturesToTrack(x,80,.012,10)
        if u is None or len(u)<22:return None
        v,st,_=cv.calcOpticalFlowPyrLK(x,y,u,None,winSize=(17,17),maxLevel=2)
        back,s2,_=cv.calcOpticalFlowPyrLK(y,x,v,None,winSize=(17,17),maxLevel=2)
        ok=(st[:,0]*s2[:,0]>0)&(np.linalg.norm(back-u,axis=2)[:,0]<.55)
        if ok.sum()<max(20,.62*len(u)) or cv.contourArea(cv.convexHull(u[ok]))<12500:return None
        d=np.linalg.norm(u[ok]-v[ok],axis=2)
        m=float(np.median(d))
        if m>.85:return False
        if m<.20 and np.percentile(d,85)<.45:return True
    except Exception:pass
    return None

class LiveLocalVIO(Bridge):
    @staticmethod
    def is_available():
        return (AnchorBank is not None and os.path.isfile(VIO_BIN) and
                all(os.path.isfile(os.path.join(os.path.dirname(VIO_CFG),n))
                    for n in ('estimator_config_board.yaml','kalibr_imu_chain.yaml','kalibr_imucam_chain.yaml')))

    def __init__(self,calib,session_dir=None,cam_stride=2,max_vio_hz=15.5):
        super().__init__(calib,session_dir,cam_stride,max_vio_hz)
        self.guard63=Health()
        self.state64='INIT'
        self._in_q=queue.Queue(maxsize=980)
        self.out=queue.SimpleQueue()
        self.jobs=queue.Queue(maxsize=2)
        self.c=collections.Counter()
        self.origin=self.first=None
        # Pair the first two images before sampling. In particular avoid using
        # the first JPEG while the first IMU batch can still be pending.
        self.seq=0
        self.now=0
        self.frames=collections.deque(maxlen=230)
        self.history=collections.deque(maxlen=2050)
        self.trusted=collections.deque(maxlen=210)
        self.logs={}
        self.thread=None
        self.generation=-1
        self.failed=None
        self.live=False
        self.wait=False
        self.last_cam=self.last_imu=self.last_sent=self.last_accept=0
        self.last_in=0
        self.cooldown=0
        self.last_job=-10
        self.busy_at=0
        self.last_active=0
        self.hints=[]
        self.old={}
        self.T=IDENTITY
        self.reference=False
        self.last_pose_ns=0
        self.stationary=None
        self.settling=None
        self.rest=None
        self.overlap_candidate=None
        self.fit_pairs=collections.deque(maxlen=5)
        self.fallback_used=False
        self.init_index=0
        self.motion=collections.deque(maxlen=96)
        self.turn_until=0
        self.thin=False
        self.pace=Cadence()
        self.skip_before=0
        self.loss_cause='' 
        self.overrun=threading.Event()
        self.shutdown=threading.Event()

    def log(self,name,line):
        if not self.session_dir:return
        if name not in self.logs:
            self.logs[name]=open(os.path.join(self.session_dir,name),'x',encoding='utf8',buffering=16384)
        self.logs[name].write(line+'\n')

    def event(self,event,**kw):
        self.log('vio64.jsonl',json.dumps(dict(event=event,t=round(self.rel(self.now),5),
             input_s=round(self.rel(self.last_in),5),wall=round(time.monotonic(),5),
             state=self.state64,epoch=self.epoch63,gen=self.generation,**kw),separators=(',',':')))
        if 'vio64.jsonl' in self.logs:self.logs['vio64.jsonl'].flush()

    def rel(self,ts):
        return (ts-(self.origin or ts))/NS

    def start(self):
        if not self.is_available() or self.thread:return False
        self.live=True
        self.vision=threading.Thread(target=self._vision,daemon=True,name='anchor64')
        self.thread=threading.Thread(target=self._run,daemon=True,name='super64')
        self.vision.start()
        self.thread.start()
        threading.Thread(target=self._watch,daemon=True,name='watch64').start()
        return True

    def _enqueue(self,k,t,data):
        if not self.live:return
        self.last_in=max(self.last_in,t)
        try:self._in_q.put_nowait((k,t,data))
        except queue.Full:
            self.c['overflow_'+str(k)]+=1
            self.overrun.set()

    def feed_imu(self,first_ts_ns,payload):self._enqueue(1,first_ts_ns,payload)
    def feed_img(self,ts_ns,seq,w,h,exp_us,gain,jpg_bytes):
        self._enqueue(5,ts_ns,(w,h,seq,exp_us,gain,jpg_bytes))
    def feed_laser(self,ts_ns,dist_mm,seq,src,flags,quality):
        if 250<=dist_mm<=12000 and flags!=2:
            self._enqueue(4,ts_ns,LASER_SAMPLE.pack(ts_ns,dist_mm,seq,src,flags,quality))

    def _watch(self):
        while not self.shutdown.wait(.2):
            p=self._proc
            if p and self.busy_at and time.monotonic()-self.busy_at>1.6 and p is self._proc:
                self.c['blocked_pipe']+=1
                try:p.kill()
                except OSError:pass

    def _spawn(self):
        cmd=[VIO_BIN,VIO_CFG,'--stream','--cam-stride','1']
        if os.path.isfile('/usr/bin/taskset'):cmd=['/usr/bin/taskset','-c','1','/usr/bin/nice','-n','5']+cmd
        p=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,bufsize=0)
        self._proc=p
        self.first=None
        self.generation+=1
        g=self.generation
        self.health=Health()
        self.rest=None
        self.stationary=self.settling=None
        self.fit_pairs.clear()
        self.overlap_candidate=None
        self.pnp=Consensus()
        self.reference=g==0
        self.T=IDENTITY
        self.last_pose_ns=self.last_sent=0
        self.last_job=-10
        self.hints.clear()
        self.frames.clear()
        self.event('start',profile='P6.9',shift_ms=SHIFT_MS,refine_offset=REFINE_OFFSET,
                   accel_bias=ACCEL_BIAS if USE_ACCEL_PRIOR else None)
        def reader():
            try:
                for s in p.stdout:
                    if s.startswith(b'POSE '):self.out.put((g,'pose',s))
            finally:self.out.put((g,'exit',None))
        self.reader=threading.Thread(target=reader,daemon=True,name='poses64')
        self.reader.start()

    def _close(self,flush=False):
        p=self._proc
        if p is None:return
        try:
            p.stdin.close()
            if not flush and p.poll() is None:p.terminate()
            p.wait(timeout=1.2 if flush else .24)
        except (OSError,subprocess.TimeoutExpired):
            p.kill()
            p.wait(timeout=1.)
        self.reader.join(.3)
        p.stdout.close()
        self._proc=None
        if flush:self._drain(final=True)

    def _split(self,lost):
        with self._lock:
            self.epoch63+=1
            self.initialized=False
            self.health_warn=True
            self.guard63.lost_at=self.rel(self.now) if lost else None
            self.state64='LOST' if lost else 'RELOC'
            self.wall_xy.clear()
            self.traj_xy.clear()
            self.poses63.clear()
            self.ranges63.clear()
            self.path_len_m=0
            self._last_traj_pt=None

    def _lose(self,reason):
        if self.wait:return
        replay_rejected=(self.guard63.lost_at is not None and self.generation>0 and
                         not self.fallback_used and self.last_accept and self.history and
                         self.history[0][1]==self.origin and reason in ('jump','pose_gap','stationary_drift'))
        self.c['losses']+=1
        self.loss_cause=reason
        self._split(True)
        self.event('lost',reason=reason)
        self._close()
        self.wait=True
        self.last_job=-10
        self.hints.clear()
        self.old={ts:(R,p) for ts,R,p in self.trusted}
        # When the input is continuous, restart from an earlier quiet interval.
        # If samples are genuinely missing, never integrate across the break.
        self.seed=0
        if replay_rejected:
            self.seed=self.origin
            self.fallback_used=True
            self.event('retry_origin',reason=reason)
        if reason in ('exit','pipe','pose_gap','timeout') and self.now>=self.cooldown:
            quiet=0
            for k,t,b,still in self.history:
                if k!=1:continue
                if not still:quiet=0
                elif not quiet:quiet=t
                if quiet and t-quiet>2.1*NS and t<self.last_accept-500000000:
                    self.seed=max(quiet,t-2600000000)
            # If possible reproduce the original IMU initialization exactly:
            # moving the time origin changes the bias estimated by the native EKF.
            if self.history and self.history[0][1]==self.origin and self.last_accept:
                self.seed=self.origin
        if not self.seed:
            self.history.clear()
            self.last_active=self.now
        self.cooldown=self.now+4*NS

    def _restart(self):
        if not self.seed and (self.now-self.last_active<1.7*NS or not self.last_imu
            or self.now-self.last_imu>140000000 or self.now<self.cooldown):return
        start=self.seed or self.now-1.65*NS
        self.wait=False
        self._spawn()
        self.c['restarts']+=1
        self.event('restart',rewind_s=round((self.now-start)/NS,3))
        for k,t,b,still in list(self.history):
            if t>=start:
                if self.failed or self.shutdown.is_set():break
                self._write(k,t,b,still)
                self._drain()

    def _write(self,k,t,data,still):
        if k==1 and USE_ACCEL_PRIOR:data=debias_imu(data)
        if k==5:
            w,h,seq,us,gain,jpg=data
            self.frames.append((t,jpg,still))
            self.last_sent=t
            data=IMG_HEADER.pack(w,h,seq,us,gain)+jpg
            self.c['vio_img_sent']+=1
        if self.first is None:self.first=t
        pkt=memoryview(PKT_HEADER.pack(b'PVIO',k,t,len(data))+data)
        self.busy_at=time.monotonic()
        try:
            while pkt:
                n=self._proc.stdin.write(pkt)
                if not n:raise BrokenPipeError()
                pkt=pkt[n:]
        except OSError:self.failed='pipe'
        finally:self.busy_at=0

    def _vision(self):
        # OpenCV never touches the sensor process. Never retain photos on disk.
        try:
            c=self.calib
            if AnchorBank is None:raise ImportError('OpenCV')
            bank=AnchorBank([[c['fx'],0,c['cx']],[0,c['fy'],c['cy']],[0,0,1]],compact=True)
            while not self.shutdown.is_set():
                try:g,t,jpg,action,pose=self.jobs.get(timeout=.3)
                except queue.Empty:continue
                if g!=self.generation:continue
                gray=cv.imdecode(np.frombuffer(jpg,np.uint8),cv.IMREAD_GRAYSCALE)
                if action=='save':
                    if bank.remember(t,gray,*pose):self.c['anchors']+=1
                else:
                    self.c['queries']+=1
                    ans=bank.query(t,gray)
                    self.out.put((g,'query',(t,pose,ans)))
        except Exception as exc:self.out.put((-1,'vision_error',type(exc).__name__))

    def _job(self,t,jpg,action,pose):
        if t-self.last_job<(.55 if action=='save' else .80):return
        self.last_job=t
        try:self.jobs.put_nowait((self.generation,t,jpg,action,pose))
        except queue.Full:self.c['busy_anchor']+=1

    def _answer(self,t,pose,ans):
        if self.reference and not self.wait:return
        if self.rel(self.now)-t>1.6:return
        if not ans:
            self.hints.clear()
            if self.state64=='PLACE':self.state64='LOST'
            return
        self.c['matches']+=1
        self.hints=[s for s in self.hints if t-s<2.4]+[t]
        if len(self.hints)==2:
            self.event('place',anchor_s=ans['anchor_t'],inliers=ans['inliers'],err_px=ans['err'])
            if not self.initialized:self.state64='PLACE'
        if pose is not None and ans['metric'] and not self.wait and not self.reference:
            T=self.pnp.add(t,transform((ans['R'],ans['p']),pose),2,2.5)
            if T is not None:
                self._split(False)
                self._align(T,'pnp')

    def _align(self,T,source):
        T=normalized(T[0]),T[1]
        self.reference=True
        self.T=T
        self.c['aligned_'+source]+=1
        self.event('alignment',source=source,T=T)

    def _settle(self,ts,Rc,pc,jpg,still):
        # Require stable consecutive raw poses and confirm the same still scene
        # at both ends. Reject continuing motion and large or persistent drift.
        if not still or not self.stationary:
            self.failed='unconfirmed_rest'
            return False
        frozen,anchor=self.stationary
        if self.settling is None:
            same=still_pair(frozen,jpg)
            if same is False:
                # Low angular velocity alone does not exclude translation.
                self.health.quiet=None
                self.stationary=None
                self.c['imu_quiet_but_moving']+=1
                return True
            if not same:
                self.failed='stationary_drift'
                return False
            self.settling=ts,collections.deque(maxlen=6)
            self.event('pause_stationary')
            with self._lock:
                self.health_warn=True
                self.initialized=False
        start,buf=self.settling
        A,p=apply(self.T,Rc,pc)
        if ts-start>2200000000 or math.dist(p,anchor[1])>.24:
            self.failed='stationary_drift'
            return False
        buf.append(p)
        if len(buf)<6 or max(math.dist(x,p) for x in buf)>.014:return False
        T=transform(anchor,(Rc,pc))
        if (not still_pair(frozen,jpg) or sum(x*y for r,s in zip(A,anchor[0])
                for x,y in zip(r,s))<2.998):
            self.failed='rest_mismatch'
            return False
        self.T=T
        self.event('still_reanchor',T=T,delta=math.dist(p,anchor[1]))
        self.c['still_reanchor']+=1
        self.health.quiet=None
        self.stationary=self.settling=None
        return True

    def _rest_gate(self,ts,jpg,local,still):
        # Do not follow a slowly moving object by replacing the reference image.
        def release():
            if self.rest is not None and self.rest[3]>=2:
                # Roll back provisional offsets since the last positive LK check.
                self.T=self.rest[4]
                self.c['rest_releases']+=1
            self.rest=None
            return False
        if not still or not self.reference or self.settling or ts<=self.last_accept or max(self.last_in,self.now)-ts>360000000:
            return release()
        if self.rest is None:
            self.rest=[ts,jpg,local,0,self.T]
            return False
        prev,key,(R0,p0),votes,_=self.rest
        R,p=local
        if (sum(x*y for a,b in zip(R0,R) for x,y in zip(a,b))<2.9993
            or math.dist(p0,p)>.24):
            return release()
        if ts-prev>=210000000:
            if not still_pair(key,jpg):
                return release()
            self.rest[0]=ts
            self.rest[3]=votes+1
            if votes==1:
                self.event('rest_begin',pose_s=self.rel(ts))
            self.c['rest_checks']+=1
        if self.rest[3]<2:return False
        # Hold the last trusted camera centre only. Let attitude continue to update.
        A,b=self.T
        _,pc=apply(self.T,R,p)
        if math.dist(pc,self.last_p_wc)>.055:
            return release()
        self.T=A,tuple(v+a-z for v,a,z in zip(b,self.last_p_wc,pc))
        if self.rest[0]==ts:self.rest[4]=self.T
        self.c['rest_frames']+=1
        return True

    def _pose(self,s):
        a=list(map(float,s.split()[1:]))
        if len(a)!=10 or not math.isfinite(a[0]):self.failed='format';return
        ts=self.first+round((a[0]-BASE)*NS)
        t=self.rel(ts)
        p=tuple(a[1:4])
        q=tuple(a[4:8])
        self.c['raw']+=1
        row=' '.join('%.7f'%v for v in (BASE+t,*p,*q))
        self.log('raw64_%03d.txt'%self.generation,row)
        frame=min(self.frames,key=lambda f:abs(f[0]-ts)) if self.frames else None
        if not frame or abs(frame[0]-ts)>2000000:self.failed='timestamp';return
        ts,jpg,still=frame
        t=self.rel(ts)
        self.last_pose_ns=ts
        was=self.health.quiet
        why=self.health.update(t,p,q,still)
        if why and why!='stationary_drift':self.failed=why;return
        norm=math.sqrt(sum(x*x for x in q))
        R=rot(*(x/norm for x in q))
        Rc,pc=apply((R,p),self.R_ic,self.p_ic)
        held=self.initialized and self._rest_gate(ts,jpg,(Rc,pc),still)
        if held and why=='stationary_drift':
            self.health.prev=t,p
            why=None
        if why or self.settling is not None:
            self.health.prev=t,p
            if not self._settle(ts,Rc,pc,jpg,still):return
        elif still and not was:
            self.stationary=jpg,apply(self.T,Rc,pc)
        elif not still:self.stationary=None
        if ts<=self.last_accept:
            old=self.old.get(ts)
            if old is not None and not self.reference:
                # A good match at the beginning must not hide disagreement at
                # the end of the replayed interval.
                self.fit_pairs.append((t,transform(old,(Rc,pc))))
                self.overlap_candidate=overlap_fit(self.fit_pairs)
                self.overlap_ns=ts
            return
        if self.overlap_candidate is not None and not self.reference:
            if 0<=self.last_accept-self.overlap_ns<=150000000:
                T,dp,da=self.overlap_candidate
                self.event('overlap_check',max_delta_mm=dp*1000,max_delta_deg=da,frames=5)
                self._align(T,'overlap')
            self.overlap_candidate=None
        if self.health.good<5:return
        # Skip old results during replay. Only live poses go to the HUD and map.
        lag=max(self.now,self.last_in)-ts
        self.c['max_lag_ms']=max(self.c['max_lag_ms'],int(lag*1e-6))
        if lag>480000000:
            self.c['stale']+=1
            return
        local_pose=Rc,pc
        Rc,pc=apply(self.T,*local_pose)
        if self.reference:
            self.trusted.append((ts,Rc,pc))
            self._job(t,jpg,'save',(Rc,pc))
        else:self._job(t,jpg,'query',local_pose)
        st=('TRACK' if self.generation==0 else 'RELOC') if self.reference else 'LOCAL'
        changed=self.state64!=st
        self.last_accept=ts
        with self._lock:
            self.state64=st
            self.guard63.lost_at=None
            self.last_frame_ns63=ts
            self.last_pose_wall=time.monotonic()
            self.last_p_wc,self.last_R_wc=pc,Rc
            self.last_n_slam,self.last_proc_ms=int(a[8]),a[9]
            self.pose_count+=1
            self.initialized=True
            self.health_warn=False
            self.poses63.append((ts,pc,Rc,False,self.epoch63))
            step=math.dist(self._last_traj_pt,pc[:2]) if self._last_traj_pt else 0
            if self._last_traj_pt is None or step>=.04:
                self.traj_xy.append(pc[:2])
                self.path_len_m+=step
                self._last_traj_pt=pc[:2]
        if changed:self.event('ready',pose_s=round(t,5))
        self.c['accepted']+=1
        # Legacy files are local IMU poses before reference-frame transforms.
        name='vio_board_traj.txt' if not self.epoch63 else 'vio_segment_%03d.txt'%self.epoch63
        self.log(name,row)
        self.log('poses64.csv',','.join(map(str,(ts,t,self.epoch63,st,*pc,*sum(map(tuple,Rc),()),a[8],a[9],lag/1e6,int(held),*self.T[1]))))

    def _drain(self,final=False):
        while not self.out.empty() and not self.failed:
            g,k,x=self.out.get()
            if k=='vision_error':
                self.c[k]+=1
                self.event(k,detail=x)
            elif g==self.generation:
                if k=='query':self._answer(*x)
                elif self.wait:continue
                elif k=='pose':self._pose(x)
                elif k=='exit' and not final:self.failed='exit'

    def _consume(self,k,t,b):
        if self.origin is None:
            self.origin=self.base_ns63=t
            self.now=self.last_active=t
            self._spawn()
            self.event('timebase',origin_ns=t)
        self.now=max(t,self.now)
        if self.overrun.is_set():
            self.overrun.clear()
            self._lose('overflow')
            # Packets already queued predate the gap. Do not restart on them
            # and present a stale coordinate as the new real-time solution.
            self.skip_before=self.last_in
            self.last_imu=self.last_cam=self.last_pose_ns=0
            self.pace=Cadence()
            self.history.clear()
            self.seed=0
            self.last_active=self.skip_before
        if t<=self.skip_before and self.skip_before:
            self.c['discarded_pre_gap']+=1
            return
        if k==1:
            if self.last_imu and (t<=self.last_imu or t-self.last_imu>50000000):
                self.c['imu_breaks']+=1
                self._lose('imu_gap')
                self.history.clear()
                self.seed=0
                self.last_active=t
            for u,_,ax,ay,az,x,y,z in IMU.iter_unpack(b):
                self.last_imu=u
                self.c['imu']+=1
                w=(x-.0158)**2+(y+.0003)**2+(z+.0115)**2
                if w>.55**2:self.turn_until=u+180000000
                acc=abs(ax*ax+ay*ay+az*az-96)
                self.motion.append(w>.015**2 or acc>12)
                if w>.052**2 or acc>22 or sum(self.motion)>4:
                    self.last_active=u
        elif k==4:
            self.c['laser']+=1
            if self.initialized:
                with self._lock:self.ranges63.append((t,LASER_SAMPLE.unpack(b)[1]))
        elif k==5:
            self.c['images']+=1
            if self.last_cam and (t<=self.last_cam or t-self.last_cam>280000000):
                self.c['camera_breaks']+=1
                self._lose('camera_gap')
                self.history.clear()
                self.seed=0
                self.last_active=t
            self.last_cam=t
            if self.wait or (self.guard63.lost_at is not None and not self.last_pose_ns):
                self._job(self.rel(t),b[-1],'query',None)
            backlog=max(self.last_in-t,0)
            self.c['max_queue_ms']=max(self.c['max_queue_ms'],round(backlog/1e6))
            age=t-self.last_pose_ns if self.last_pose_ns else 0
            if self.thin and backlog<55000000 and age<185000000:self.thin=False
            if backlog>145000000 or age>310000000:self.thin=True
            if self.last_pose_ns and not self.wait and self.last_sent-self.last_pose_ns>900000000:
                self._lose('timeout')
            # Normal cadence follows motion. Apply a separate pressure
            # floor only to new frames. Replayed history is already sampled.
            self.seq+=1
            nominal=self._stride(t,backlog,age)
            before=self.pace.floor
            floor=self.pace.step(t,backlog/1e6,0. if self.wait else age/1e6,self._in_q.qsize())
            if before!=floor:
                self.c['cadence_changes']+=1
                self.event('cadence',stride=floor,queue_ms=round(backlog/1e6),age_ms=round(age/1e6))
            stride=max(nominal,floor)
            if floor>2:self.c['load_level_'+str(floor)]+=1
            # Keep a sensor-driven sampling phase even during catch-up. Load
            # must not permanently change the phase of later camera/IMU pairs.
            if self.generation==0 and not self.last_pose_ns:
                # Retain the same frame parity regardless of task scheduling.
                # Only the static warmup is decimated; all IMU samples survive.
                stride=max(2,floor)
            due=self.seq>=stride
            if due:self.seq=0
            if not due:return
            if self.last_sent and t-self.last_sent<44000000:return
            if self.generation==0 and not self.last_pose_ns:
                self.init_index+=1
                if (t-self.origin>1900000000 and t-self.last_active>450000000
                    and self.init_index%5 and self.last_imu and abs(t-self.last_imu)<95000000):
                    self.c['static_init_skips']+=1
                    return
            if self.thin:self.c['pressure_frames']+=1
            if stride==3:self.c['turn_cadence']+=1
            if backlog>360000000:self.c['backfill_frames']+=1
            self.c['selected']+=1
        self.now=max(self.now,self.last_imu)
        still=self.now-self.last_active>.38*NS and 0<=self.now-self.last_imu<100000000
        if k==5 and (abs(t-self.last_imu)>=100000000 or t-self.last_active<=.38*NS):
            still=False
        self.history.append((k,t,b,still))
        while self.history and self.now-self.history[0][1]>14*NS:self.history.popleft()
        if self.wait:self._restart()
        else:self._write(k,t,b,still)

    def _stride(self,t,backlog,age):
        # During fast turns this board needs about 90-100 ms per update.
        # Budget three frames instead of oscillating between two and four.
        if t<=self.turn_until and abs(t-self.last_imu)<100000000:return 3
        return 2

    def _run(self):
        try:
            self.log('poses64.csv','ts_ns,t_s,epoch,state,x,y,z,r00,r01,r02,r10,r11,r12,r20,r21,r22,n_slam,proc_ms,lag_ms,visual_rest,tx,ty,tz')
            self.log('vio_board_traj.txt','# timestamp(s) tx ty tz qx qy qz qw')
            while True:
                self._drain()
                if self.failed:
                    reason,self.failed=self.failed,None
                    self._lose(reason)
                try:item=self._in_q.get(timeout=.04)
                except queue.Empty:
                    if not self.live:break
                    continue
                if item is None:break
                self.c['max_queue']=max(self.c['max_queue'],self._in_q.qsize())
                self._consume(*item)
            self._close(True)
            if self.failed:self._lose(self.failed)
            self.event('end',counts=dict(self.c))
        except Exception as e:
            self.c['worker_error']+=1
            self.error=repr(e)
            self.event('worker_error',detail=self.error)
        finally:
            self.live=False
            self.shutdown.set()
            self._close()
            for f in self.logs.values():f.close()

    def stop(self):
        self.live=False
        try:self._in_q.put_nowait(None)
        except queue.Full:pass
        if self.thread:
            self.thread.join(2.4)
            if self.thread.is_alive():
                self.shutdown.set()
                p=self._proc
                if p is not None:p.kill()
                self.thread.join(1.2)
            if self.thread.is_alive() or self.c['worker_error']:raise RuntimeError('VIO supervision stopped')
