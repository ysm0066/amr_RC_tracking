"""Gazebo의 실제 포즈 변경과 프레임 시각을 확인한 뒤 원본 영상을 저장한다."""
import sys,math,os,time,csv
from pathlib import Path
import cv2,numpy as np
import gz.transport13 as gz
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.image_pb2 import Image
from gz.msgs10.boolean_pb2 import Boolean
from layout import DIST,car

def stamp(msg):
    return msg.header.stamp.sec+msg.header.stamp.nsec*1e-9

def wait_for(fn,timeout=8):
    deadline=time.monotonic()+timeout
    while not fn():
        if time.monotonic()>deadline:raise TimeoutError('Gazebo 응답 대기 초과')
        time.sleep(.003)

def main(version,mode="grid"):
    assert os.getenv('GZ_IP')=='127.0.0.1' and os.getenv('GZ_PARTITION','').startswith('rokey_rc_visual_v2_')
    out=Path('data')/version
    out.mkdir(exist_ok=True)
    node=gz.Node()
    poses={};images={}
    def pose(msg):
        for p in msg.pose:
            if p.name in ('car_web','car_oak'):
                poses[p.name]=(p.position.x,p.position.y,p.orientation.z,p.orientation.w,stamp(msg))
    node.subscribe(Pose_V,'/world/rc_bench/pose/info',pose)
    cameras=['oak','web','portrait'] if mode=='preview' else ['oak','web']
    for cam in cameras:
        node.subscribe(Image,'/bench/'+cam,lambda m,k=cam:images.update({k:(stamp(m),m)}))
    wait_for(lambda:len(images)==len(cameras) and len(poses)==2,20)
    print('ready',poses,flush=True)
    with open(out/(mode+'.csv'),'w',newline='') as f:
        writer=csv.writer(f);writer.writerow(['camera','distance','angle','file','pose_time','frame_time'])
        for index in ([2] if mode=='preview' else range(len(DIST['oak']))):
            for angle in range(0,360,15):
                req=Pose_V()
                for cam in DIST:
                    x,y,z,a=car(cam,DIST[cam][index],angle)
                    p=req.pose.add();p.name='car_'+cam
                    p.position.x=x;p.position.y=y;p.position.z=z
                    p.orientation.z=math.sin(a/2);p.orientation.w=math.cos(a/2)
                def same(p):
                    x,y,z,w,t=poses[p.name]
                    return math.hypot(x-p.position.x,y-p.position.y)<.0001 and abs(z*p.orientation.z+w*p.orientation.w)>.999999
                for attempt in range(5):
                    ok,res=node.request('/world/rc_bench/set_pose_vector',req,Pose_V,Boolean,150)
                    try:wait_for(lambda:all(same(p) for p in req.pose),.4)
                    except TimeoutError:
                        if attempt==4:raise
                    else:break
                t=max(r[-1] for r in poses.values())
                wait_for(lambda:all(v[0]>=t+.085 for v in images.values()))
                for cam in cameras:
                    if mode=='preview' and cam!='portrait':continue
                    when,img=images[cam]
                    a=np.frombuffer(img.data,np.uint8).reshape(img.height,img.width,3)
                    fn=f'{cam}_{index}_{angle:03}.png'
                    assert cv2.imwrite(str(out/fn),a[:,:,::-1],[cv2.IMWRITE_PNG_COMPRESSION,2])
                    writer.writerow([cam,DIST['oak' if cam=='portrait' else cam][index],angle,fn,t,when])
                f.flush()
            print('done',version,index,flush=True)
    for cam in cameras:node.unsubscribe('/bench/'+cam)
    node.unsubscribe('/world/rc_bench/pose/info')
if __name__=='__main__':
    main(*sys.argv[1:])
