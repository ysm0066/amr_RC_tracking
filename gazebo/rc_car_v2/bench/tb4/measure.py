import os,time,cv2,rclpy,sys,json
import numpy as np
from pathlib import Path
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from irobot_create_msgs.action import Undock
from rclpy.action import ActionClient
from cv_bridge import CvBridge
from ultralytics import YOLO
assert os.environ['ROS_DOMAIN_ID']=="94" and os.environ['GZ_IP']=='127.0.0.1'
rclpy.init()
n=rclpy.create_node('vision_check',namespace='/robot3')
bridge=CvBridge()
frames={}
out=Path(sys.argv[1]);out.mkdir(exist_ok=True)
topics=['/rokey/webcam/image','oakd/rgb/preview/image_raw','oakd/rgb/preview/depth']
def save(m,i):
    frames[i]=(m.header.stamp.sec+m.header.stamp.nanosec*1e-9,bridge.imgmsg_to_cv2(m,'passthrough' if i==2 else 'bgr8').copy())
for i,topic in enumerate(topics):n.create_subscription(Image,topic,lambda m,i=i:save(m,i),qos_profile_sensor_data)
def wait(fn,limit):
    end=time.monotonic()+limit
    while not fn() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
    print('streams',[(k,v[0],v[1].shape) for k,v in frames.items()],flush=True)
    return fn()
wait(lambda:len(frames)==3,25)
print([k for k,v in n.get_topic_names_and_types() if 'sensor_msgs/msg/Image' in v],flush=True)
if 'undock' in sys.argv:
    a=ActionClient(n,Undock,'undock')
    assert a.wait_for_server(timeout_sec=20)
    q=a.send_goal_async(Undock.Goal());assert wait(q.done,6)
    q=q.result().get_result_async();assert wait(q.done,35);print('undock',q.result().status,flush=True)
    assert q.result().status==4
    wait(lambda:False,2)
root=Path.home()/'rokey_ws'
models=[YOLO(root/'yolo26s_default_best.pt'),YOLO(root/'etc/yolo26n_v3_best.pt')]
for m in models:print(m.names,flush=True)
import subprocess
p=subprocess.Popen(['/usr/bin/python3','bench/tb4/move_pair.py'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
from conditions import tests
data=[]
conditions=[(f'{v}_{step}',15) for step in (0,20,40,60) for v in ('old','new','dark')]
conditions.extend((t[0],30) for t in tests)
try:
    for v,step in conditions:
        for angle in range(0,360,step):
            print(v,angle,file=p.stdin,flush=True)
            stamp=float(p.stdout.readline())
            assert wait(lambda:all(frames[i][0]>stamp+.11 for i in (0,1)),6)
            rec={'version':v,'yaw':angle,'pose_time':stamp}
            for i,name in enumerate(['webcam','oakd']):
                t,im=frames[i]
                assert cv2.imwrite(str(out/f'{v}_{name}_{angle}.png'),im)
                r=models[i].predict(im,imgsz=[640,704][i],conf=.01,verbose=False)[0]
                rec[name]=[t,[[r.names[int(b.cls.item())],float(b.conf.item()),b.xyxy.tolist()[0]] for b in r.boxes]]
            data.append(rec)
            print('angle',v,angle,flush=True)
            (out/'results.json').write_text(json.dumps(data))
finally:
    p.stdin.close();p.wait()
    n.destroy_node();rclpy.shutdown()
