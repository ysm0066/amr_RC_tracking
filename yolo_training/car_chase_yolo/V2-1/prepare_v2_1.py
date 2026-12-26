"""Group original captures by time and appearance, then balance each split."""
from pathlib import Path
from datetime import datetime
from scipy.spatial.distance import cdist
import numpy as np
import csv, cv2, hashlib, zipfile

out=Path(__file__).resolve().parent
root=out.parents[2]
rows=list(csv.DictReader((root/'new_dataset/index.csv').open()))
splits=['train','val','test']
manifest=[]
for category in ['car','dummy']:
    samples=sorted((r for r in rows if r['class_folder']==category),key=lambda r:int(r['number']))
    assert len(samples)==100
    times=[]; full=[]; objects=[]
    for r in samples:
        path=root/r['image']
        times.append(datetime.strptime(path.stem,'robot3_%Y%m%d_%H%M%S_%f').timestamp())
        img=cv2.imread(str(path),0)
        x,y,u,v=[int(r[k]) for k in ('left','top','right','bottom')]
        full.append(cv2.resize(img,(88,88),interpolation=cv2.INTER_AREA).flatten())
        objects.append(cv2.resize(img[y:v,x:u],(40,40),interpolation=cv2.INTER_AREA).flatten())
    def dist(arr):
        d=cdist(arr,arr,metric='cityblock')
        return d/np.median(d)
    d=dist(full)*0.5+dist(objects)*0.5
    dt=np.abs(np.subtract.outer(times,times))
    # Prefer boundaries at time gaps or large changes of appearance.
    change=np.log1p(np.diff(times)/2)+np.minimum(np.diag(d,1),2)
    cuts=[]
    for _ in range(14):
        edges=sorted([0,*cuts,100])
        _,cut=max((change[k-1]+1.5*(times[k]-times[k-1]>3)+0.15*min(k-l,h-k),k) for l,h in zip(edges,edges[1:]) for k in range(l+1,h))
        cuts.append(cut)
    group=np.searchsorted(sorted(cuts),np.arange(100),side='right')
    # Penalize splitting near neighbours in appearance or time.
    w=np.exp(-4*d)+np.exp(-dt/5)
    near=d+np.eye(100)*100
    w+=2*(near<0.22)+50*(dt<3)
    H=np.eye(15)[group]
    W=H.T@w@H
    masks=np.arange(1<<15)
    bits=(masks[:,None]>>np.arange(15))&1
    options=masks[bits@H.sum(0)==20]
    costs=np.einsum('ij,ij->i',bits@W,1-bits)
    pairs=[(costs[i]+costs[j]+costs[i|j],i,j) for i in options for j in options if i<j and not i&j]
    _,a,b=min(pairs)
    # Seeded assignment of equal-size validation/test sets.
    if np.random.default_rng(42).integers(2)==0:a,b=b,a
    ids=bits[a,group]+2*bits[b,group]
    print(category, np.bincount(ids), [(i+1,splits[k]) for i,k in enumerate(ids) if not i or k!=ids[i-1]])
    print("Closest cross-split distance",d[ids[:,None]!=ids].min(),"min time gap",dt[ids[:,None]!=ids].min())
    for i,r in enumerate(samples):
        manifest.append(dict(category=category,group=f'{category}_{group[i]+1:02}',split=splits[ids[i]],old_split=r['split'],source=r['image']))
with (out/'split_v2_1.csv').open('w',newline='') as f:
    writer=csv.DictWriter(f,fieldnames=manifest[0].keys())
    writer.writeheader()
    writer.writerows(manifest)
seen=set()
with zipfile.ZipFile(out/'new_dataset_v2_1.zip','w') as z:
    z.writestr('data.yaml',(root/'new_dataset/data.yaml').read_bytes())
    for r in manifest:
        im=root/r['source']
        lb=root/'new_dataset/labels'/r['old_split']/(im.stem+'.txt')
        cls,*box=lb.read_text().split()
        assert int(cls)==int(r['category']=='dummy') and len(box)==4
        digest=hashlib.sha256(im.read_bytes()).digest()
        assert digest not in seen
        seen.add(digest)
        for kind,path in [('images',im),('labels',lb)]:
            z.writestr(f"{kind}/{r['split']}/{path.name}",path.read_bytes())
print("Reassigned",sum(r['old_split']!=r['split'] for r in manifest))
