"""두 운용 모델의 RCcar 검출을 투영 영역과 대조한다. 좌표는 추론 이후에만 쓰인다."""
import csv,sys,math
from itertools import product
from pathlib import Path
import cv2,numpy as np
from ultralytics import YOLO
from layout import CAM,car

ROOT=Path.home()/'rokey_ws'
WEIGHTS={'oak':(ROOT/'etc/yolo26n_v3_best.pt',704),'web':(ROOT/'yolo26s_default_best.pt',640)}

def projection(cam,distance,angle,small=False):
    x,y,z,r,p,yaw,hf,w,h=CAM[cam]
    a,b,c,t=car(cam,distance,angle)
    # 공통 평가 영역은 기존 차량과 동일한 크기의 직육면체로 둔다.
    xw,yw,hz=(.0685,.057,.058) if small else (.066,.133,.096)
    u,v,q=np.array(list(product([-xw,xw],[-yw,yw],[0,hz]))).T
    X=a+u*np.cos(t)-v*np.sin(t)-x
    Y=b+u*np.sin(t)+v*np.cos(t)-y
    Z=c+q-z
    f=X*np.cos(yaw)+Y*np.sin(yaw);l=-X*np.sin(yaw)+Y*np.cos(yaw)
    f,up=f*np.cos(p)-Z*np.sin(p),f*np.sin(p)+Z*np.cos(p)
    l,up=l*np.cos(r)+up*np.sin(r),-l*np.sin(r)+up*np.cos(r)
    fx=w/(2*math.tan(hf/2))
    px=w/2-l*fx/f;py=h/2-up*fx/f
    return np.array([max(0,px.min()),max(0,py.min()),min(w,px.max()),min(h,py.max())])

def overlap(a,b):
    area=lambda l,r:np.prod(np.maximum(0,r-l))
    i=area(np.maximum(a[:2],b[:2]),np.minimum(a[2:],b[2:]))
    return i/(area(a[:2],a[2:])+area(b[:2],b[2:])-i)

def main(version):
    small=version.startswith('dummy')
    target='dummy' if small else 'RCcar'
    folder=Path('data')/version
    rows=list(csv.DictReader(open(folder/'grid.csv')))
    assert len({(r['camera'],r['distance'],r['angle']) for r in rows})==384
    with open(folder/'scores.csv','w',newline='') as f:
        out=csv.writer(f);out.writerow('version camera distance angle file confidence iou hit other_target wrong_class x1 y1 x2 y2'.split())
        for cam,(path,size) in WEIGHTS.items():
            model=YOLO(path)
            part=[r for r in rows if r['camera']==cam]
            for j in range(0,len(part),4):
                group=part[j:j+4]
                imgs=[cv2.imread(str(folder/r['file'])) for r in group]
                results=model.predict(imgs,conf=.01,imgsz=size,verbose=False,device='cpu')
                for r,result in zip(group,results):
                    truth=projection(cam,float(r['distance']),int(r['angle']),small)
                    candidates=[];other=dummy=0
                    for box in result.boxes:
                        name=result.names[int(box.cls.item())]
                        score=float(box.conf.item());bb=box.xyxy.cpu().numpy()[0]
                        iou=overlap(truth,bb)
                        if name==target and iou>=.4:candidates.append((score,iou,list(bb)))
                        elif name==target and score>=.6:other+=1
                        elif name!=target and score>=.6 and iou>=.4:dummy+=1
                    conf,iou,box=max(candidates,default=(0,0,['']*4))
                    out.writerow([version,cam,r['distance'],r['angle'],r['file'],conf,iou,int(conf>=.6),other,dummy,*box])
                f.flush()
                if (j+4)%24==0:print(cam,j+4,flush=True)
if __name__=='__main__':
    main(sys.argv[1])
