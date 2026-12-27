"""동일한 실물 사진의 입력 해상도만 바꿔 기존 모델을 대조한다."""
import csv
from pathlib import Path
import cv2
import numpy as np
from ultralytics import YOLO
from score import ROOT,overlap,projection

def main():
    base=ROOT/'yolo_training/car_chase_yolo'
    with open(base/'V2-1/split_v2_1.csv') as f:
        files=[base/r['source'] for r in csv.DictReader(f) if r['split']=='test' and r['category']=='dummy']
    with open('data/real.csv','w',newline='') as f:
        writer=csv.writer(f);writer.writerow('model input file confidence width'.split())
        for version in ('v3','v2_1_A'):
            net=YOLO(ROOT/f'etc/yolo26n_{version}_best.pt')
            for size in (704,320,192,128,96):
                for file in files:
                    im=cv2.imread(str(file))
                    box=Path(str(file).replace('/images/','/labels/')).with_suffix('.txt')
                    _,x,y,w,h=map(float,box.read_text().strip().splitlines()[0].split())
                    truth=np.array([x-w/2,y-h/2,x+w/2,y+h/2])*size
                    if size!=704:im=cv2.resize(im,(size,size),interpolation=cv2.INTER_AREA)
                    r=net.predict(im,imgsz=704,conf=.01,device='cpu',verbose=False)[0]
                    conf=max([float(b.conf.item()) for b in r.boxes if r.names[int(b.cls.item())]=='dummy' and overlap(truth,b.xyxy.cpu().numpy()[0])>=.4]+[0])
                    writer.writerow([version,size,file.name,conf,w*size])
                print(version,size,len(files),flush=True)
                f.flush()
if __name__=='__main__':main()
