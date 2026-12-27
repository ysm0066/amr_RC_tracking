"""검출 수, 거리별 평균 신뢰도와 두 대상 동시 검출을 내보낸다."""
import csv,json
from pathlib import Path

def main():
    data=Path('data')
    scores={}
    with (data/'by_distance.csv').open('w',newline='') as stream:
        w=csv.writer(stream)
        w.writerow(['model','camera','distance_m','hits','n','mean_score','angles_detected'])
        for v in ('old','new','dummy','dummy_finish'):
            rows=list(csv.DictReader(open(data/v/'scores.csv')))
            assert len(rows)==384 and len(set((r['camera'],r['distance'],r['angle']) for r in rows))==384
            for r in rows:
                key=v+'_'+r['camera']
                scores.setdefault(key,{}).setdefault(r['distance'],[]).append(float(r['confidence']))
            for cam in ['oak','web']:
                for d,vals in scores[v+'_'+cam].items():
                    angles=[str(i*15) for i,val in enumerate(vals) if val>=.60]
                    w.writerow([v,cam,d,len(angles),len(vals),round(sum(vals)/len(vals),4),' '.join(angles)])
    with (data/'by_scene.csv').open('w',newline='') as stream:
        w=csv.writer(stream);w.writerow(['scene','model','camera','n','car','dummy','both','both_yaw_deg'])
        for folder in ('sync',):
            rows=json.load(open(data/folder/'results.json'))
            for v in sorted(set(r['version'] for r in rows)):
                for sensor in ['webcam','oakd']:
                    subset=[r for r in rows if r['version']==v]
                    found={k:{r['yaw'] for r in subset if any(b[0]==k and b[1]>=.60 for b in r[sensor][1])} for k in ('RCcar','dummy')}
                    both=found['RCcar']&found['dummy']
                    w.writerow([folder,v,sensor,len(subset),len(found['RCcar']),len(found['dummy']),len(both),' '.join(map(str,sorted(both)))])
    (data/'stats.json').write_text(json.dumps(scores))
if __name__=='__main__':main()
