"""거리 기준은 광학 중심에서 차체 중심까지의 수평 거리(m)."""
import math
from pathlib import Path
LAB = Path.home()/'rokey_ws/gazebo/rokey_lab'
CAM = {'oak': (1.67,-.5,.24353,0,0,math.pi/2,1.25,320,240),
       'web': (-.556223,-1.304961,.782559,.045199,.455677,-.143565,.647024,640,480)}
DIST = {'oak': [.5,.6,.8,1.,1.5,2.,2.5,3.], 'web': [1.2,1.4,1.6,1.8,2.,2.2,2.4,2.6]}
def car(cam,dist,angle):
    x,y,z,r,p,yaw,*_=CAM[cam]
    # 차량의 앞은 모델 로컬 +Y, 0도는 카메라를 마주보는 상태
    return (x+dist*math.cos(yaw),y+dist*math.sin(yaw),.001,yaw+math.pi/2+math.radians(angle))
