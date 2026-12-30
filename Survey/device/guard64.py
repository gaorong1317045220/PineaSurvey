"""Sensor-clock plausibility checks and rigid local-to-reference recovery."""
from collections import deque
from math import dist,isfinite
from vio63 import mat3_mul_mat3 as mm,mat3_mul_vec3 as mv

ID=((1.,0.,0.),(0.,1.,0.),(0.,0.,1.))
IDENTITY=(ID,(0.,0.,0.))
def apply(T,R,p):
    A,b=T
    return mm(A,R),tuple(x+y for x,y in zip(mv(A,p),b))

def transform(old,new):
    # Both arguments are camera-to-world poses at the SAME exposure.
    R,p=old
    S,q=new
    A=mm(R,tuple(zip(*S)))
    return A,tuple(x-y for x,y in zip(p,mv(A,q)))

def trace(R,S):
    return sum(x*y for a,b in zip(R,S) for x,y in zip(a,b))

class Consensus:
    def __init__(self):
        self.obs=deque(maxlen=8)
    def add(self,t,T,need,window):
        # Reject gravity flips, duplicates, stale evidence and inconsistent poses.
        if not all(isfinite(x) for x in (*T[1],*sum(map(tuple,T[0]),()))) or T[0][2][2]<.9848:
            self.obs.clear()
            return None
        if self.obs and t-self.obs[-1][0]<.055:return None
        self.obs.append((t,T))
        keep=[(tt,V) for tt,V in self.obs if 0<=t-tt<=window and
              trace(T[0],V[0])>2.995 and dist(T[1],V[1])<.075]
        if len(keep)<need or t-keep[0][0] < (.2 if need>2 else .35):return None
        return min((v for _,v in keep),key=lambda v:sum(dist(v[1],u[1])+3-trace(v[0],u[0]) for _,u in keep))

class Health:
    def __init__(self):
        self.prev=None
        self.quiet=None
        self.good=0
        self.lost_at=None
    def update(self,t,p,q,still=False):
        if not all(isfinite(x) for x in (t,*p,*q)) or abs(sum(x*x for x in q)-1)>.025:
            return 'invalid_pose'
        if self.prev:
            t0,p0=self.prev
            if t<=t0:return 'clock'
            if t-t0>.32:return 'pose_gap'
            step=dist(p,p0)
            if step>.65 or step>4.5*(t-t0):return 'jump'
        if still:
            if not self.quiet:self.quiet=t,p
            if dist(self.quiet[1],p)>.075:return 'stationary_drift'
        else:self.quiet=None
        self.prev=t,p
        self.good+=1
        return None
