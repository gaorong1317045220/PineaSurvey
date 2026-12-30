import numpy as np,pycolmap as p
def retrieve(db,dest,mode="all"):
    with p.Database.open(db) as f:
     ims=sorted(f.read_all_images(),key=lambda a:a.name)
     vec=[f.read_descriptors(a.image_id).data.copy()[::2] for a in ims]
    mu=np.vstack([x[::25] for x in vec]).mean(axis=0).astype('f')
    rng=np.random.default_rng(13)
    S=np.zeros((len(vec),len(vec)))
    for _ in range(6):
     W=rng.normal(size=(128,13)).astype('f')
     X=np.zeros((len(vec),8192),'f')
     for i,x in enumerate(vec):
      idx=(((x-mu)@W)>0).astype('i')@(1<<np.arange(13,dtype='i'))
      X[i]=np.minimum(np.bincount(idx,minlength=8192),2)
     X*=np.log((len(vec)+1)/(1+(X>0).sum(axis=0)))
     X/=np.linalg.norm(X,axis=1,keepdims=True).clip(.01)
     X-=X.mean(axis=0)
     S+=X@X.T
    take=np.array([a.name[:6] for a in ims]);
    if mode=='between':S[take[:,None]==take]=-1
    else:S[np.abs(np.subtract.outer(np.arange(len(ims)),np.arange(len(ims))))<16]=-1
    pairs=set()
    for i in range(len(ims)):
     order=np.argsort(-S[i]);same=take[order]==take[i]
     for j in (order[:4] if mode=='within' else order[:3] if mode=='between' else np.r_[order[same][:4],order[~same][:3]]):
      if S[i,j]>(.085 if mode=='between' else .08):pairs.add(tuple(sorted((i,j))))
    l=dest/'pairs.txt'
    l.write_text(''.join(f'{ims[i].name} {ims[j].name}\n' for i,j in sorted(pairs)))
    print('loop pairs',len(pairs),flush=True)
    if not pairs:return
    p.match_image_pairs(db,matching_options=p.FeatureMatchingOptions(num_threads=6),pairing_options=p.ImportedPairingOptions(match_list_path=l),device=p.Device.cpu)
