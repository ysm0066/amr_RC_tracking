"""Gazebo 원본 PNG와 수치 자료만 사용해 오프라인 보고서를 만든다."""
from pathlib import Path
import json,base64,sys
import csv
def src(p):
    return 'data:image/png;base64,'+base64.b64encode(Path('data',p).read_bytes()).decode()
def main(out):
    d={'scores':json.load(open('data/stats.json')),'pair':{},'old':src('old/portrait_2_045.png'),
       'cars':[src(f'new/portrait_2_{a:03}.png') for a in range(0,360,15)]}
    rows=json.load(open('data/sync/results.json'))
    assert len(rows)==348
    d['control']=[]
    for version in ('dummy_center','dummy_closer'):
        cases=[r for r in rows if r['version']==version]
        assert [r['yaw'] for r in cases]==list(range(0,360,30))
        values=[max([b[1] for b in r['oakd'][1] if b[0]=='dummy']+[0]) for r in cases]
        d['control'].append([src(f'sync/{version}_oakd_0.png'),sum(x>=.6 for x in values),values[0]])
    real=list(csv.DictReader(open('data/real.csv')))
    d['photos']=[sum(float(r['confidence'])>=.6 for r in real if r['model']==v and r['input']=='704') for v in ('v2_1_A','v3')]
    for r in rows:
        v=r['version']
        if v.split('_')[0] not in ('old','new','dark'):continue
        assert all(r[k][0]>r['pose_time']+.11 for k in ('webcam','oakd'))
        x=[max([b[1] for b in r[c][1] if b[0]==label]+[0]) for c in ('webcam','oakd') for label in ('RCcar','dummy')]
        x.append(src(f"sync/{v}_oakd_{r['yaw']}.png"))
        group=d['pair'].setdefault(v,[])
        assert len(group)*15==r['yaw']
        group.append(x)
    assert len(d['pair'])==12 and all(len(x)==24 for x in d['pair'].values())
    out.write_text(Path('bench/dashboard.html').read_text().replace('RESULTS',json.dumps(d)))
if __name__=='__main__':main(Path(sys.argv[1]))
