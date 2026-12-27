"""장면만 변경한다. 추론 노드에는 변경 완료 시각만 보낸다."""
import math,os,sys,time
import gz.transport13 as gz
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_v_pb2 import Pose_V
from conditions import tests

assert os.environ['GZ_PARTITION'].startswith('rokey_rc_pair_v2_') and os.environ['GZ_IP']=='127.0.0.1'
node=gz.Node()
models=('old','new','black_box_A','dark')
actual={}
def read(msg):
    for p in msg.pose:
        if p.name in models:
            actual[p.name]=(p.position.x,p.position.y,p.orientation.z,p.orientation.w,msg.header.stamp.sec+msg.header.stamp.nsec*1e-9)

def check(p):
    if p.name not in actual:return False
    x,y,z,w,_=actual[p.name]
    return math.hypot(x-p.position.x,y-p.position.y)<.001 and abs(z*p.orientation.z+w*p.orientation.w)>.99999

def place(target,yaw):
    controls={t[0]:t[1:] for t in tests}
    if target in controls:
        cx,cy,dx,dy=controls[target]
        version='new'
    else:
        version,step=target.split('_')
        offset=int(step)*.01
        cx,cy,dx,dy=1.365,-1.52-offset,1.165,-1.715-offset
    poses={v:(11.+i,12.) for i,v in enumerate(models)}
    poses['old' if version=='old' else 'new']=(cx,cy)
    poses['dark' if version=='dark' else 'black_box_A']=(dx,dy)
    req=Pose_V()
    for v,xy in poses.items():
        p=req.pose.add()
        p.name=v
        p.position.x,p.position.y=xy
        box=v in ('black_box_A','dark')
        p.position.z=0. if box else .001
        a=math.radians(yaw)
        if box:a=.38+(a if target in controls else 0)
        p.orientation.w=math.cos(a/2);p.orientation.z=math.sin(a/2)
    for attempt in range(6):
        node.request('/world/rokey_lab/set_pose_vector',req,Pose_V,Boolean,250)
        for j in range(30):
            time.sleep(.006)
            if all(check(p) for p in req.pose):return max(t[-1] for t in actual.values())
    raise RuntimeError('model update failed')

if __name__=='__main__':
    node.subscribe(Pose_V,'/world/rokey_lab/pose/info',read)
    for line in sys.stdin:
        target,yaw=line.split()
        print(place(target,float(yaw)),flush=True)
