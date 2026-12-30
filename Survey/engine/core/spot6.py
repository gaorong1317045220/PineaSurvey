"""Estimate the observed red spot vs range from training slices only.
Camera Z offset is not separately identifiable; held fixed at calibration prior.
"""
import argparse,cv2
from geometry6 import *
from scipy.optimize import least_squares
from scipy.ndimage import gaussian_filter
def extract(root,d):
    peaks=[]
    for i in np.flatnonzero(split_l1(d['t'])=='train'):
        a=cv2.imdecode(np.fromfile(root/'input/images'/f'{i:06d}.jpg',np.uint8),1)
        b,g,r=np.moveaxis(a[160:306,260:419].astype(np.float32),-1,0)
        red=r-np.maximum(g,b)
        # central brightness plus the red halo. local contrast suppresses coloured flat objects
        def blur(x,s):return cv2.GaussianBlur(x,(0,0),s)
        sr=blur(red,1.)-blur(red,5.)
        sl=blur(r,.65)-blur(r,4.)
        score=sr+.40*sl
        y,x=np.where((score==cv2.dilate(score,np.ones((7,7),np.uint8)))&(score>34)&(sr>10)&(r>145))
        for k in np.argsort(-score[y,x])[:8]:
            v,u=y[k],x[k]
            if v<3 or u<3 or v>=len(r)-3 or u>=r.shape[1]-3:continue
            patch=score[v-2:v+3,u-2:u+3]
            w=np.maximum(0,patch-score[v,u]*.5)
            dy,dx=np.mgrid[-2:3,-2:3]
            peaks.append([i,u+260+(w*dx).sum()/w.sum(),v+160+(w*dy).sum()/w.sum(),score[v,u]])
    return np.array(peaks)

def fit(root):
    d=dict(np.load(root/'input/raw.npz'))
    peaks=extract(root,d)
    if peaks.ndim!=2 or len(peaks)<25:raise ValueError("weak spot support")
    K=d['K'];D=d['D']
    p=d['laser_p'];v=d['laser_d']
    t=d['t'][peaks[:,0].astype(int)]
    xy=cv2.undistortPoints(peaks[:,1:3].copy()[:,None],K,D,P=K)[:,0]
    tl=d['tl'];L=d['dist']
    near=np.searchsorted(tl,t).clip(1,len(tl)-2)
    near-=(abs(tl[near-1]-t)<abs(tl[near]-t))
    a,z=near-1,near+1
    ok=(abs(tl[near]-t)<.055)&(tl[z]-tl[a]<.19)&(np.abs(L[z]-L[a])<.12)&(L[near]>.65)&(L[near]<6.5)
    for i in (a,near,z):ok &= (split_l1(tl[i])=='train')
    ii=peaks[ok,0].astype(int); obs=xy[ok]
    l=L[near[ok]]
    if len(l)<30:raise ValueError('weak spot support')
    # RANSAC line in inverse depth, one vote per frame.
    inv=1/(l+p[2]);rnd=np.random.default_rng(135)
    best=-1
    for _ in range(2300):
        a,b=rnd.choice(len(l),2,replace=False)
        if abs(inv[a]-inv[b])<.15:continue
        slope=(obs[a]-obs[b])/(inv[a]-inv[b])
        if norm(slope)>70:continue
        uv=obs[a]+(inv-inv[a])[:,None]*slope
        e=norm(obs-uv)
        score=len(np.unique(ii[e<2.8]))
        if score>best:
            best=score; x=uv[0]-inv[0]*slope
            d0=(x-K[:2,2])/K.diagonal()[:2]
            init=np.r_[slope/K.diagonal()[:2]+p[2]*d0,d0]
    def model(u):
        return np.r_[u[:2],p[2]],unit(np.r_[u[2:],1.])
    def delta(u):
        org,axis=model(u)
        return project(org+l[:,None]*axis,K)-obs
    def select(u,thr):
        errs=norm(delta(u))
        j=np.argsort(errs)
        ids=j[np.unique(ii[j],return_index=True)[1]]
        return ids[errs[ids]<thr]
    if best<24:raise ValueError("insufficient spread")
    u=init
    for gate in (3.5,3.,2.8,2.8):
        use=select(u,gate)
        if len(use)<24 or np.ptp(inv[use])<.2:raise ValueError('insufficient spread')
        u=least_squares(lambda a:delta(a)[use].ravel(),u,loss='soft_l1',f_scale=1.).x
    org,axis=model(u)
    old=norm(project(p+l[use,None]*v,K)-obs[use]);new=norm(delta(u)[use])
    print(len(peaks),len(l),len(use),'train inliers',np.percentile(l[use],[0,50,100]),org,axis,np.median(old),np.median(new))
    print('t',np.histogram(t[ok][use],np.arange(0,111,10))[0])
    if len(np.unique(np.floor(t[ok][use]/5)))<5:raise ValueError('too few temporal groups for calibration')
    np.savez(root/'spot.npz',laser_p=org,laser_d=axis,frame=ii[use],range_m=l[use],uv=obs[use],row=near[ok][use],old_px=old,new_px=new)
    (root/'spot.json').write_text(json.dumps(dict(p_m=org.tolist(),direction=axis.tolist(),usable_frames=int(len(use)),
        distinct_frames_tried=len(np.unique(ii)),old_median_px=float(np.median(old)),fit_median_px=float(np.median(new)),
        spread_m=np.percentile(l[use],[0,50,100]).tolist(),old_p=p.tolist(),old_direction=v.tolist(),z_fixed=True,
        note="apparent light ray, training inliers only; not an external calibration"),indent=2))
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('root',type=Path)
    fit(parser.parse_args().root)
