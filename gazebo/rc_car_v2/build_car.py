"""학습 사진의 쿠페 형태를 단면으로 구성한다. 설계 단위 mm, OBJ 단위 m, +Y 전진."""
from pathlib import Path
from collections import defaultdict
from math import pi, sin, cos, sqrt, exp
import numpy as np
from scipy.interpolate import PchipInterpolator
from xml.etree import ElementTree as ET

OUT=Path(__file__).resolve().parent/'model'
materials={'pearl':'f4f6fb','edge':'b9c2d2','blue':'1048b7','navy':'092f74','yellow':'ffe516',
           'glass':'02040a','shade':'192434','rubber':'13151a','gap':'05070c','dark':'323840',
           'rim':'a3aabb','trim':'e5eaf2','red':'af1730','brake':'ff5263','lens':'195bce',
           'shine':'6eb6fa','lamp':'8796aa','line':'8995a5','vent':'1c2129'}
surfaces=defaultdict(list)
X,Y,Z=np.eye(3)
def grid(mat,pts,normal=None):
    xyz=np.array(pts,float)
    n=np.cross(np.gradient(xyz,axis=0),np.gradient(xyz,axis=1))
    if normal is not None and np.sum(n*normal)<0:
        xyz=xyz[:,::-1];n=-n[:,::-1]
    if len(n)==2 and np.all(xyz[1,0]==xyz[1,1]):n[1]=n[0]
    n/=np.maximum(np.linalg.norm(n,axis=2,keepdims=True),1e-12)
    surfaces[mat].append((xyz,n))

def sweep(mat,fn,us,vs,n=None):
    grid(mat,[[fn(u,v) for v in vs] for u in us],n)

def panel(mat,points,n):
    # 볼록한 얇은 패널
    pts=np.array(points)
    mid=pts.mean(axis=0)
    for a,b in zip(pts,np.roll(pts,-1,axis=0)):
        grid(mat,[[a,b],[mid,mid]],n)

def tube(mat,path,r,sides=8):
    pts=np.array(path,float)
    d=np.gradient(pts,axis=0);d/=np.linalg.norm(d,axis=1,keepdims=True)
    u=np.cross(d,np.eye(3)[np.argmin(np.max(abs(d),axis=0))])
    u/=np.maximum(np.linalg.norm(u,axis=1,keepdims=True),1e-8)
    v=np.cross(u,d)
    grid(mat,[p+r*(np.cos(t[:,None])*a+np.sin(t[:,None])*b) for p,a,b in zip(pts,u,v)
              for t in [np.linspace(0,2*pi,sides+1)]])

def oval(mat,ctr,size,power=1):
    def pow1(v):return np.sign(v)*abs(v)**power
    def ell(a,b):return np.array(ctr)+np.array(size)*[pow1(cos(b)*cos(a)),pow1(cos(b)*sin(a)),pow1(sin(b))]
    sweep(mat,ell,np.linspace(0,2*pi,29),np.linspace(-pi/2,pi/2,15))

def curve(knots):
    f=PchipInterpolator(*zip(*knots))
    return lambda y:float(f(y))
width=curve([(-132,27),(-130,44),(-125,52),(-110,57),(-83,59),(-44,56),(10,55),
             (75,58),(100,57),(119,53),(129,45),(132,33)])
hood=curve([(-132,44),(-121,52),(-96,54),(-53,56),(20,56),(52,54),(90,51),(116,45),(132,38)])
def arch(y):
    u=min(abs(y-80),abs(y+80))
    if u<25:return 22.5+sqrt(25**2-u*u)
    return 8+14.5*max(0,1-(u-25)/2)
def side_x(y,z):
    return width(y)-.0038*(z-34)**2-1.8*exp(-((z-15)/5)**2)
def top(y,x):
    u=abs(x)/width(y)
    return hood(y)-3*u**2+4.6*exp(-((u-.81)/.16)**2)*exp(-((abs(y)-82)/44)**2)-5*u**14
def body():
    ys=np.linspace(-132,132,265)
    # 중앙 보닛, 앞뒤 펜더와 휠 아치
    sweep('pearl',lambda y,u:(width(y)*u,y,top(y,width(y)*u)),ys,np.linspace(-.94,.94,43),Z)
    for s in (-1,1):
        rows=[]
        for y in ys:
            w=width(y);z=top(y,w*.94);base=arch(y)
            belt=max(z-4,base+.6)
            rows.append([(s*w*.94,y,z),(s*(w-1.7),y,z-1.1)]+
                        [(s*side_x(y,q),y,q) for q in np.linspace(belt,base,12)])
        grid('pearl',rows,s*X)
        for j in (-80,80):
            tube('edge',[(s*side_x(y,arch(y)),y,arch(y)) for y in np.linspace(j-26,j+26,65)],.62)
        tube('gap',[(s*side_x(y,9),y,9) for y in np.linspace(-53,53,20)],1.5)
        # 경광등 아래 유리와 외부 거울
        tube('dark',[(s*48,9,55),(s*59,12,57)],1.6)
        oval('pearl',(s*61,12,57),(6.5,4.5,3.4),.7)
        oval('shade',(s*61,8.5,57),(5.4,1.1,2.6),.75)
        for x in [12,31]:
            tube('edge',[(s*x,y,top(y,x)+.15) for y in np.linspace(30,111,28)],.45)
        for y in range(33,46,3):
            tube('dark',[(s*x,y,top(y,x)+.42) for x in range(20,32)],.65)
        def stripe(mat,knots):
            ya,lo,hi=zip(*knots);low=curve(zip(ya,lo));high=curve(zip(ya,hi))
            rows=[]
            for y in np.linspace(min(ya),max(ya),int(max(ya)-min(ya))+1):
                lowz=max(low(y),arch(y)+.2)
                highz=min(high(y),top(y,.94*width(y))-4.4)
                if highz>lowz:rows.append([(s*(side_x(y,z)+.34),y,z) for z in np.linspace(lowz,highz,7)])
                elif len(rows)>1:grid(mat,rows,s*X);rows=[]
            if len(rows)>1:grid(mat,rows,s*X)
        stripe('blue',[(-123,20,30),(-105,23,42),(-80,38,48),(-55,36,48),(-28,29,45),(19,26,43),(53,26,44),(81,34,48),(112,23,33),(124,25,28)])
        stripe('yellow',[(-101,47,49),(-81,44,49),(-59,31,37),(-36,23,30),(0,19,26),(50,17,26),(65,18,23)])
        tube('blue',[(s*(side_x(y,46)+.55),y,46) for y in np.linspace(-54,53,51)],.9)
        for y in [-52,39]:
            tube('line',[(s*(side_x(y,z)+.48),y,z) for z in np.linspace(12,47,24)],.32)
        oval('trim',(s*56.7,-40,42),(1.2,6,1.15))
        for mat,a,b,off in [('rim',10,5.6,.8),('gap',8.5,4.3,1.2)]:
            oval(mat,(s*(width(29)+off),29,35),(1,a,b),.55)
        # 도어 POLICE 레터링
        letters=['7557444','7555557','4444447','7222227','7444447','7446447']
        for j,letter in enumerate(letters):
            for row,bits in enumerate(letter):
                for k in range(3):
                    if int(bits)&(4>>k):
                        y=s*(j*5+k*1.26-14)-8;z=39-row
                        panel('pearl',[(s*(side_x(b,a)+.87),b,a) for a,b in [(z,y),(z,y+1.29),(z-1.04,y+1.29),(z-1.04,y)]],s*X)
    # 앞뒤 범퍼
    for s in [-1,1]:
        y=132*s
        sweep('pearl',lambda u,v:(width(y)*u,y,8+(top(y,u*width(y))-8)*v),np.linspace(-1,1,37),[0,1],s*Y)
        oval('pearl',(0,s*124,23),(49,8.6,14),.6)
    oval('gap',(0,0,10),(44,124,3.8),.34)

def cabin():
    # 높이가 다른 타원 단면을 이어 사방으로 휘어진 유리를 만든다.
    def shape(a,t):
        def sp(n):return np.sign(n)*abs(n)**.58
        u,v=sp(cos(a)),sp(sin(a))
        w=47-9*t-2*t*t
        y0=-37+5*t;length=66-34*t
        z=51+26*(1-(1-t)**1.32)+2.3*v*v
        return np.array([w*u,y0+length*v,z])
    for i in range(4):
        lo=-.77+i*pi/2;hi=lo+pi/2
        sweep('glass',shape,np.linspace(lo,hi,35),np.linspace(0,1,12))
        sweep('pearl',shape,np.linspace(lo-.061,lo+.061,6),np.linspace(.10,1,21))
        # 3차원 테두리
        tube('yellow' if i in [0,3] else 'pearl',[shape(lo,t) for t in np.linspace(.1,1,20)],2.1)
        tube('pearl',[shape(a,.145) for a in np.linspace(lo,hi,32)],1.65)
    for s in [-1,1]:
        tube('yellow',[shape(a,1) for a in np.linspace((0 if s==1 else pi)-.8,(0 if s==1 else pi)+.8,25)],2.1)
        tube('pearl',[shape(a,1) for a in np.linspace(s*pi/2-.8,s*pi/2+.8,25)],1.3)
    # 뒤쪽 유리의 양옆을 흰색 필러로 덮는다.
    for s in [-1,1]:
        sweep('pearl',lambda u,t:shape(-pi/2+s*u,t)*[1.013,1.004,1.003],np.linspace(.49,.83,12),np.linspace(0,.99,18),[s,-1,1])
        tube('trim',[shape(pi/2+s*.63,t)+[0,.12,.2] for t in np.linspace(.14,.9,17)],.56)
        oval('lamp',(s*21,16.2,62.1),(2.4,.55,.65))
    oval('pearl',(0,-32,77.8),(37,34,4.2),.62)
    oval('navy',(0,-24,82),(33,7.8,1.4),.54)
    oval('lens',(0,-24,85.7),(34,8,4),.54)
    for x in [-28,-20,-11,0,11,20,28]:
        oval('shine',(x,-24,89.36),(2.8,4,.45),.7)
    for s in (-1,1):
        tube('shine',[(-30,-24+7.9*s,86.7),(30,-24+7.9*s,86.7)],.45)

def details():
    oval('rim',(0,132,29),(31,1.7,10),.68)
    oval('gap',(0,133,29),(29.2,1.5,8.7),.68)
    tube('trim',[(-28,134.65,29),(28,134.65,29)],.86)
    ring=np.linspace(0,2*pi,49)
    tube('trim',[(6.8*cos(a),135,29+6.8*sin(a)) for a in ring],.8)
    for i in range(3):
        a=i*2*pi/3
        tube('trim',[(0,135,29),(6.7*sin(a),135,29+6.7*cos(a))],.93)
    oval('gap',(0,132.5,13),(25,1.3,4.4),.6)
    oval('gap',(0,-131,16),(44,2.3,7.6),.58)
    oval('line',(0,-132,29),(16,1.1,4),.42)
    oval('pearl',(0,-132.9,29),(14,1,3),.42)
    tube('edge',[(-37,-130,45),(0,-132.5,46),(37,-130,45)],1.3)
    for s in (-1,1):
        # 전조등과 후미등
        def lamp(y,t):
            x=width(y)*(.70+.22*t)
            return (s*x,y,top(y,x)+.5)
        sweep('dark',lamp,np.linspace(110,128,15),np.linspace(0,1,8),Z)
        tube('trim',[lamp(y,.20) for y in np.linspace(111,127,25)],.93)
        tube('lamp',[lamp(y,.71) for y in np.linspace(113,126,20)],1.5)
        oval('glass',(s*39,129.9,35),(7.4,2,3.6),.62)
        oval('lamp',(s*39,131.4,35.6),(5.8,.9,1.35),.7)
        tube('trim',[(s*34,132.1,34),(s*43,131.4,34.6)],.45)
        oval('gap',(s*39,129.8,17),(7.6,2.8,5.6),.68)
        for q in [15,18,21]:tube('dark',[(s*33.5,132.5,q),(s*44,132.2,q)],.38)
        oval('red',(s*34,-130,38),(14,2.2,3.4),.58)
        tube('brake',[(s*22,-132.1,38),(s*44,-132.1,38)],.6)
        tube('red',[(s*43,-131,38),(s*52,-126,39),(s*55,-121,40)],1.6)
        oval('rim',(s*33,-133.3,15),(7,1.4,3),.6)
        oval('gap',(s*33,-134.2,15),(5.3,1,2),.6)

def wheels():
    for s in [-1,1]:
        for cy in [-80,80]:
            def hub(a,r,x):
                return np.array([s*x,cy+r*cos(a),22+r*sin(a)])
            ts=np.linspace(0,2*pi,49)
            # 타이어 옆면과 림은 회전체로 구성한다.
            for mat,profile in [('rubber',[(40,15),(40,20),(42,22),(55,22),(57,21),(58,19),(58,15)]),
                                ('rim',[(58,16.7),(58.6,16.6),(58.6,15),(57.6,14.8)]),
                                ('dark',[(57,15),(57,1)]),('rim',[(59.1,3.7),(59.1,.01)])]:
                rows=[[hub(a,r,x) for a in ts] for x,r in profile]
                grid(mat,rows if s==-1 else rows[::-1])
            for k in range(10):
                a=k*pi/5
                for sign in [-1,1]:
                    grid('rim',[[hub(a+sign*.04+u,3,59),hub(a+sign*.19+u*.32,15.2,58.4)] for u in [-.14,.14]],s*X)
            oval('dark',(s*59.1,cy,22),(.85,2.3,2.3))
            # 윤곽선
            tube('rubber',[hub(a,22.9,54.5) for a in np.linspace(-.45,pi+.45,44)],.87)

def write():
    OUT.mkdir(exist_ok=True)
    def vec(v):return ' '.join('%.7f'%x for x in v)
    with open(OUT/'coupe.mtl','w') as f:
        for name,color in materials.items():
            v=vec(np.array(list(bytes.fromhex(color)))/255.)
            spec=.45 if name in ['glass','pearl','rim','trim','lens'] else .09
            f.write(f'newmtl {name}\nKa {v}\nKd {v}\nKs {spec} {spec} {spec}\nNs 65\nd 1\nillum 2\n\n')
    with open(OUT/'coupe.obj','w') as f:
        f.write('mtllib coupe.mtl\n')
        index=1
        for name,items in surfaces.items():
            f.write(f'g {name}\nusemtl {name}\n')
            for xyz,n in items:
                h,w,_=xyz.shape
                for p,d in zip(xyz.reshape(-1,3),n.reshape(-1,3)):
                    f.write('v '+vec(p/1000)+'\nvn '+vec(d)+'\n')
                for i in range(h-1):
                    for j in range(w-1):
                        k=index+i*w+j
                        for face in [(k,k+w,k+w+1),(k,k+w+1,k+1)]:
                            if h==w==2 and face[1]==k+w and np.all(xyz[1,0]==xyz[1,1]):continue
                            f.write('f '+' '.join(f'{a}//{a}' for a in face)+'\n')
                index+=w*h
    print('vertices',index-1)
    (OUT/'model.config').write_text('<model><name>Rokey RC Coupe V2</name><version>2.0</version><sdf version="1.9">model.sdf</sdf><description>Camera test coupe, +Y forward</description></model>\n')
    (OUT/'model.sdf').write_text("""<sdf version="1.9">
  <model name="rc_car">
    <static>true</static>
    <pose>0 0 0 0 0 0</pose>
    <link name="body">
      <collision name="solid">
        <pose>0 0 .048 0 0 0</pose>
        <geometry><box><size>.132 .266 .096</size></box></geometry>
      </collision>
      <visual name="coupe">
        <geometry><mesh><uri>coupe.obj</uri></mesh></geometry>
      </visual>
      <sensor name="contact" type="contact">
        <always_on>true</always_on><contact><collision>solid</collision></contact>
      </sensor>
    </link>
  </model>
</sdf>
""")

if __name__=='__main__':
    body()
    cabin()
    details()
    wheels()
    write()
