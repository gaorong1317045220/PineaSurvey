"""Bounded ORB place recognition and conservative metric pose recovery.

Use one bank per trusted world frame, called on a single worker. Timestamps in seconds.
Only submit keyframes after the VIO health window has passed. Images are never kept.
A "place" result carries the old anchor pose only; it is NOT a new camera pose.
"""
import math
from collections import deque
import cv2 as cv
import numpy as np


def _spread(p):
    """Guard against a tiny visible patch, a single line, or repeated keypoint scales."""
    if len(p)<12:
        return False
    cells=np.floor(p/[128.,120.]).astype(np.int32)
    return (np.ptp(p[:,0])>150 and np.ptp(p[:,1])>100 and
            len(set(cells[:,0]+5*cells[:,1]))>=5 and
            cv.contourArea(cv.convexHull(p.astype(np.float32)))>18000.)


class AnchorBank:
    """All poses are camera-to-world rotations and camera centres in metres."""
    def __init__(self,K,compact=False):
        self.K=np.array(K,dtype=np.float64).reshape(3,3)
        # Search at lower resolution only. All geometry and errors use 640x480.
        self.size=(320,240) if compact else (480,360)
        self.scale=self.size[0]/640.
        self.orb=cv.ORB_create(nfeatures=240 if compact else 360,scaleFactor=1.22,nlevels=4,
                               edgeThreshold=18,fastThreshold=13)
        self.bf=cv.BFMatcher(cv.NORM_HAMMING)
        self.frames=deque(maxlen=16)
        self._pool=None

    def _detect(self,gray):
        if gray is None or gray.shape!=(480,640) or gray.dtype!=np.uint8:
            return None
        small=cv.resize(gray,self.size,interpolation=cv.INTER_AREA)
        kp,desc=self.orb.detectAndCompute(small,None)
        if desc is None or len(kp)<35:
            return None
        pts=(np.asarray([q.pt for q in kp],np.float64)+.5)/self.scale-.5
        if not _spread(pts):
            return None
        return pts,desc

    def _shortlist(self,desc,frames):
        if len(frames)<=3:
            return frames
        if self._pool is None:
            # Draw probes from all pyramid levels. Restrict expensive two-way matching.
            samples=[f['desc'][::4] for f in frames]
            self._pool=(np.concatenate(samples),np.repeat(np.arange(len(frames)),[len(a) for a in samples]))
        samples,ids=self._pool
        counts=np.zeros(len(frames),np.float64)
        for q in self.bf.match(desc[::3],samples):
            if q.distance<65:
                counts[ids[q.trainIdx]]+=1+(65-q.distance)/24.
        return [frames[i] for i in np.argsort(-counts)[:3]]

    def _match(self,desc,frame):
        old=frame['desc']
        pairs=self.bf.knnMatch(desc,old,k=2)
        good=[a for a,b in pairs if a.distance<57 and a.distance<.79*b.distance]
        if len(good)<13:
            return None
        ix=np.array([m.trainIdx for m in good],int)
        back=self.bf.match(old[ix],desc)
        pairs=[(a.queryIdx,a.trainIdx) for a,b in zip(good,back) if b.trainIdx==a.queryIdx]
        if len(pairs)<13:
            return None
        return np.asarray(pairs).T

    def remember(self,ts_s,gray_640x480,R_wc3x3,p_wc3):
        t=float(ts_s)
        R=np.array(R_wc3x3,dtype=np.float64).reshape(3,3)
        p=np.array(p_wc3,dtype=np.float64).reshape(3)
        if (not math.isfinite(t) or not np.isfinite(R).all() or not np.isfinite(p).all()
            or np.linalg.det(R)<.99 or np.linalg.norm(R.T@R-np.eye(3))>.012):
            return False
        if self.frames:
            prev=self.frames[-1]
            if t-prev['t']<.38:
                return False
            if np.linalg.norm(prev['p']-p)<.085 and np.trace(prev['R'].T@R)>2.986 and t-prev['t']<3:
                return False
        obs=self._detect(gray_640x480)
        if obs is None:return False
        pts,desc=obs
        f=dict(t=t,R=R,p=p,pts=pts,desc=desc,
               X=np.zeros((len(pts),3)),support=np.zeros(len(pts),dtype=np.int32),
               P=self.K@np.column_stack((R.T,-R.T@p)))
        # Use recent, reasonably separated baselines only. Ray parallax additionally
        # excludes small baselines on distant walls and pure camera rotation.
        candidates=[q for q in reversed(self.frames) if .12<=np.linalg.norm(q['p']-p)<=2.5 and q['R'][:,2]@R[:,2]>.58]
        for old in candidates[:3]:
            pairs=self._match(desc,old)
            if pairs is not None:
                self._triangulate(f,old,*pairs)
        self.frames.append(f)
        self._pool=None
        return True

    def _triangulate(self,f,g,i,j):
        a,b=f['pts'][i],g['pts'][j]
        h=cv.triangulatePoints(f['P'],g['P'],a.T,b.T).T
        with np.errstate(invalid='ignore',divide='ignore'):
            X=h[:,:3]/h[:,3,None]
            u=X-f['p']
            v=X-g['p']
            cosine=(u*v).sum(axis=1)/(np.linalg.norm(u,axis=1)*np.linalg.norm(v,axis=1))
            good=(cosine<.9990)&(cosine>.5)
            for k,im in ((f,a),(g,b)):
                c=(X-k['p'])@k['R']
                px=c@self.K.T
                error=np.linalg.norm(px[:,:2]/px[:,2,None]-im,axis=1)
                good&=(c[:,2]>.38)&(c[:,2]<9.)&(error<1.8)
        if np.sum(good)<max(12,.52*len(i)) or not _spread(a[good]):
            return
        # A 3-D correspondence becomes usable only after at least three keyframes
        # observe it with mutually consistent depths. Never seed from a query.
        for k,ids in ((f,i),(g,j)):
            ix=ids[good]
            Y=X[good]
            n=k['support'][ix]
            prev=k['X'][ix]
            first=n==0
            consistent=np.linalg.norm(prev-Y,axis=1)<.035+.055*np.linalg.norm(Y-k['p'],axis=1)
            keep=first|consistent
            if not keep.any():continue
            w=n[keep,None]
            k['X'][ix[keep]]=(prev[keep]*w+Y[keep])/(1+w)
            k['support'][ix[keep]]+=1

    def _pnp(self,f,i,j,pts):
        valid=f['support'][j]>=2
        if np.sum(valid)<16:return None
        obj=f['X'][j[valid]]
        obs=pts[i[valid]]
        if not _spread(obs):return None
        try:
            ok,r,t,ix=cv.solvePnPRansac(obj,obs,self.K,None,iterationsCount=100,
                                    reprojectionError=3.2,confidence=.995,flags=cv.SOLVEPNP_EPNP)
            if not ok or ix is None or len(ix)<max(15,.65*len(obj)):return None
            obj,obs=obj[ix.ravel()],obs[ix.ravel()]
            if not _spread(obs):return None
            if np.linalg.svd(obj-obj.mean(axis=0),compute_uv=False)[-1]<.12:
                return None
            ok,r,t=cv.solvePnP(obj,obs,self.K,None,r,t,True,flags=cv.SOLVEPNP_ITERATIVE)
            if not ok:return None
            R=cv.Rodrigues(r)[0].T
            p=-R@t.ravel()
            if (not np.isfinite(p).all() or not np.isfinite(R).all() or
                R[:,2]@f['R'][:,2]<.55 or np.linalg.norm(p-f['p'])>2.0):
                return None
            cam=(obj-p)@R
            if np.min(cam[:,2])<=.2:return None
            # Reject near-coplanar scene support rather than choose a mirror solution.
            if np.percentile(cam[:,2],90)-np.percentile(cam[:,2],10)<.18:return None
            proj=cam@self.K.T
            err=np.linalg.norm(proj[:,:2]/proj[:,2,None]-obs,axis=1)
            if np.median(err)>1.9 or np.percentile(err,90)>3.5:return None
            return dict(kind='pnp',metric=True,R=R.tolist(),p=p.tolist(),
                        anchor_t=f['t'],inliers=len(ix),err=float(np.median(err)))
        except (cv.error,np.linalg.LinAlgError):
            return None

    def query(self,ts_s,gray):
        t=float(ts_s)
        if not self.frames or not math.isfinite(t) or t<=self.frames[-1]['t']:
            return None
        obs=self._detect(gray)
        if obs is None:return None
        pts,desc=obs
        metric=[]
        places=[]
        for f in self._shortlist(desc,list(self.frames)):
            pairs=self._match(desc,f)
            if pairs is None:continue
            i,j=pairs
            ans=self._pnp(f,i,j,pts)
            if ans:metric.append(ans)
            if len(i)<19 or not _spread(pts[i]):continue
            a=f['pts'][j]
            b=pts[i]
            H,mask=cv.findHomography(a,b,cv.RANSAC,3.3,maxIters=150,confidence=.995)
            if H is None or mask is None:continue
            ix=mask.ravel().astype(bool)
            if ix.sum()<max(18,.51*len(i)) or not _spread(a[ix]) or not _spread(b[ix]):continue
            corners=cv.perspectiveTransform(np.float32([[[0,0],[640,0],[640,480],[0,480]]]),H)[0]
            if not cv.isContourConvex(corners) or not .38<cv.contourArea(corners,oriented=True)/(640*480)<2.65:continue
            reproj=cv.perspectiveTransform(a[ix,None,:],H)[:,0]
            error=float(np.median(np.linalg.norm(reproj-b[ix],axis=1)))
            if error>2.:continue
            places.append(dict(kind='place',metric=False,anchor_t=f['t'],R=f['R'].tolist(),
                               p=f['p'].tolist(),inliers=int(ix.sum()),err=error))
        if metric:
            best=max(metric,key=lambda m:m['inliers'])
            # Conflicting independent anchor poses must not reset world coordinates.
            if all(np.linalg.norm(np.subtract(best['p'],m['p']))<.20 and
                   np.trace(np.asarray(m['R']).T@best['R'])>2.985 for m in metric):
                return best
        return max(places,key=lambda m:m['inliers'],default=None)
