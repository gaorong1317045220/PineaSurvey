"""P6 geometry. Camera pose Q maps camera axes into world; all times in seconds."""
from pathlib import Path
import json
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

def tp(A): return A.swapaxes(-1,-2)
def act(A,x): return np.einsum('...ij,...j->...i',A,x)
def exp(x): return Rotation.from_rotvec(x).as_matrix()
def log(R): return Rotation.from_matrix(R).as_rotvec()
def norm(x): return np.linalg.norm(x,axis=-1)
def unit(x): return x/np.maximum(norm(x)[...,None],1.e-12)
def skew(x):
    a,b,c=x.T;z=a*0
    return np.stack([z,-c,b,c,z,-a,-b,a,z],-1).reshape((-1,3,3))
def sums(i,x,n):
    f=x.reshape(len(i),-1)
    return np.stack([np.bincount(i,weights=f[:,k],minlength=n) for k in range(f.shape[1])],1).reshape(n,*x.shape[1:])
def stationary(v):
    # Robust block norm / IRLS weight for pseudo-Huber cost.
    return 1/np.sqrt(1+v*v)
def angle(Q,C,X,i,j):
    return act(tp(Q[i]),X[j]-C[i])
def rays(uv,K):
    return np.c_[(uv-K[:2,2])/K.diagonal()[:2],np.ones(len(uv))]
def project(x,K):
    return x[:,:2]/np.maximum(x[:,2,None],.01)*K.diagonal()[:2]+K[:2,2]
def uv_deriv(x,K):
    D=(np.eye(3)[:2][None]-np.einsum('ni,j->nij',x[:,:2]/np.maximum(x[:,2,None],.01),np.eye(3)[2]))
    return D*K.diagonal()[None,:2,None]/np.maximum(x[:,2,None,None],.01)
def triangulate(c,b,j,M,weight=None):
    # Least-squares intersection of viewing rays, with optional robust per-ray weights.
    b=unit(b)
    P=np.eye(3)-b[:,:,None]*b[:,None,:]
    if weight is not None:P*=weight[:,None,None]
    A=sums(j,P,M)
    return np.linalg.solve(A+np.eye(3)*1.e-10,sums(j,act(P,c),M)[...,None])[...,0]

def diff_velocity(C,t):
    # Approximate rolling translation over one readout, smoothed over three to five views.
    n=len(C)
    a=np.maximum(np.arange(n)-2,0); b=np.minimum(np.arange(n)+2,n-1)
    return (C[b]-C[a])/(t[b]-t[a])[:,None]

def split_l1(t):
    return np.where((t%5>=2)&(t%5<3),'test',np.where((t%5>=1.6)&(t%5<=3.4),'guard','train'))

def setup(root):
    d=dict(np.load(root/'input/raw.npz'))
    idx=d['pose_idx'];t=d['t'][idx]
    R=Rotation.from_matrix(d['Ric']).as_matrix()
    Q=d['Rwi']@R
    C=d['pwi']+act(d['Rwi'],d['pic_prior'])
    # Integrate all gyro samples, and use relative rotations only.
    ti=d['ti'];w=d['gyro']@R
    dR=exp(.5*(w[1:]+w[:-1])*np.diff(ti)[:,None])
    U=np.empty((len(ti),3,3));U[0]=np.eye(3)
    for k,r in enumerate(dR): U[k+1]=U[k]@r
    interp=Slerp(ti,Rotation.from_matrix(U))
    # Motion-correlation initializer only. Later stages never use the test features or test L1 for timing.
    motion=norm(log(tp(Q[:-1])@Q[1:]))/np.diff(t)
    use=(motion>.15)&(np.diff(t)<.4)
    scores=[]
    for taums in range(-60,41):
        Z=interp(t+taums*.001).as_matrix()
        err=log(tp(tp(Z[:-1])@Z[1:])@(tp(Q[:-1])@Q[1:]))
        scores.append([taums,float(np.median(norm(err)[use])*1e3)])
    tau=min(scores,key=lambda x:x[1])[0]*.001
    Z=interp(t+tau).as_matrix()
    omega=log(tp(interp(t+tau-.01).as_matrix())@interp(t+tau+.01).as_matrix())/.02
    # Acceleration factors across symmetric time windows integrate specific force
    # with a triangular kernel. Each integral is expressed in the middle camera axes.
    mids=np.arange(1,len(t)-1)
    a=np.searchsorted(t,t[mids]-.32).clip(1,len(t)-1)
    a-=np.abs(t[a-1]-t[mids]+.32)<np.abs(t[a]-t[mids]+.32)
    b=np.searchsorted(t,t[mids]+.32).clip(1,len(t)-1)
    b-=np.abs(t[b-1]-t[mids]-.32)<np.abs(t[b]-t[mids]-.32)
    use=(a<mids)&(b>mids)&(t[b]-t[a]>.33)
    ai=np.c_[a[use],mids[use],b[use]][::2]
    ci=R.T@d['pic_prior']
    az=act(U,d['acc']@R)
    av=[];aw=[]
    for left,m,right in ai:
        x,y,z=t[[left,m,right]]+tau
        sl=slice(np.searchsorted(ti,x),np.searchsorted(ti,z))
        weight=np.maximum(0,np.minimum((ti[sl]-x)/(y-x),(z-ti[sl])/(z-y)))
        av.append(Z[m].T@np.average(az[sl],axis=0,weights=weight))
        aw.append(np.array([1/(y-x),-1/(y-x)-1/(z-y),1/(z-y)])*2/(z-x))
    cfg=dict(t=t,idx=idx,omega=omega,Q0=Q,C0=C,K=d['K'],D=d['D'],ci=ci,tau=tau,
             dg=tp(Z[:-1])@Z[1:],ai=ai,av=np.array(av),aw=np.array(aw),ti=ti,U=U)
    np.savez(root/'motion.npz',**cfg)
    (root/'timing.json').write_text(json.dumps(dict(offset_s=tau,method="board VIO relative rotation vs integrated gyro",dt_ms_resid_mrad=scores),indent=2))
    return cfg

def init_points(root,cfg):
    tr=dict(np.load(root/'tracks.npz'))
    Q,C,K=cfg['Q0'],cfg['C0'],cfg['K']
    assert np.array_equal(cfg['idx'],tr['idx'])
    i,j,uv=tr['i'],tr['j'],tr['uv']
    M=len(tr['test'])
    b=act(Q[i],rays(uv,K))
    X=triangulate(C[i],b,j,M)
    # Gate only on training tracks. All reserved feature tracks stay out of BA.
    for step in range(3):
        y=angle(Q,C,X,i,j)
        e=norm(project(y,K)-uv)
        w=stationary(e/5.)**2/np.maximum(y[:,2],.35)**2
        w[y[:,2]<.15]=0
        X=triangulate(C[i],b,j,M,w)
    y=angle(Q,C,X,i,j)
    e=norm(project(y,K)-uv)
    ok=(y[:,2]>.28)&(y[:,2]<16)&(e<13)&(~tr['test'][j])
    counts=np.bincount(j[ok],minlength=M)
    sep=norm(unit(X[j]-C[i])-unit(sums(j,unit(X[j]-C[i])*ok[:,None],M))[j])
    maxsep=np.zeros(M);np.maximum.at(maxsep,j[ok],sep[ok])
    good=(counts>=4)&(maxsep>.011)
    # Deterministically limit high-density regions, preserving longer tracks.
    keys=np.flatnonzero(good)
    if len(keys)>18500:
        prio=np.random.default_rng(463).random(len(keys))+np.minimum(.9,counts[keys]/18)
        good[keys[np.argsort(prio)[:-18500]]]=False
    obs=np.flatnonzero(ok & good[j]);obs=obs[np.argsort(i[obs],kind='stable')]
    train=dict(i=i[obs],j=(np.cumsum(good)-1)[j[obs]],uv=uv[obs],row=(tr['raw'][obs,1]+.5)/480-.5,
               X0=X[good],orig=np.flatnonzero(good))
    print('track pool',M,'test',tr['test'].sum(),'train',len(train['X0']),'obs',len(obs),
          'per camera',np.percentile(np.bincount(i[obs],minlength=len(Q)),[0,10,50,90,100]),flush=True)
    np.savez(root/'train.npz',**train)
    return train
