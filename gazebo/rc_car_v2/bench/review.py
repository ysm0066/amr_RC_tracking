"""고정 카메라와 실제 시뮬레이션 로봇의 결과는 구분해서 집계한다."""
import json,csv
import numpy as np
import cv2,yaml
from pathlib import Path
from collections import defaultdict
def main():
    hull=cv2.convexHull(np.float32(yaml.safe_load((Path.home()/'rokey_ws/maps/turtlebot_map2_homography_2.yaml').read_text())['camera_points']))
    for folder in ('sync',):
        r=json.load(open('data/'+folder+'/results.json'))
        for name in sorted(set(k['version'] for k in r)):
            rows=[k for k in r if k['version']==name]
            print(name,len(rows))
            for cam in ('webcam','oakd'):
                for cls in ('RCcar','dummy'):
                    values=[];accepted=0
                    for row in rows:
                        candidates=[b for b in row[cam][1] if b[0]==cls]
                        best=max([c[1] for c in candidates]+[0]);values.append(best)
                        if cam=='webcam' and best>=.60:
                            x,y,w,h=candidates[0][2]
                            if cv2.pointPolygonTest(hull,((x+w)/2,h if cls=='dummy' else (y+h)/2),False)>=0:accepted+=1
                    print(cam,cls,sum(v>=.60 for v in values),max(values),'inside',accepted if cam=='webcam' else '-')
    for folder in ('old','new','dummy','dummy_finish'):
        p=Path('data')/folder/'scores.csv'
        if not p.exists():continue
        rows=list(csv.DictReader(open(p)))
        for cam in ('web','oak'):
            selected=[r for r in rows if r['camera']==cam]
            hit=[r for r in selected if int(r['hit'])]
            print(folder,cam,len(hit),len(selected),'wrong',sum(int(r['wrong_class']) for r in selected),'other',sum(int(r['other_target']) for r in selected))
            if cam=='web':
                counts=defaultdict(int)
                for row in hit:
                    x,y,w,h=[float(row[k]) for k in ('x1','y1','x2','y2')]
                    counts[row['distance']]+=cv2.pointPolygonTest(hull,((x+w)/2,h if folder.startswith('dummy') else (y+h)/2),False)>=0
                print('hull',dict(counts))
if __name__=='__main__':main()
