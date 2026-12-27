#!/usr/bin/env python3
"""Rebuild the lab in ROS map coordinates. Requires Python 3, NumPy and Pillow."""
import math as M
import xml.etree.ElementTree as ET
from pathlib import Path
from collections import defaultdict
import numpy as np
from PIL import Image, ImageDraw

ROOT=Path(__file__).resolve().parent
AS=ROOT/'assets'
AS.mkdir(exist_ok=True)
HEIGHT=0.30
THICKNESS=0.009
# Each chain is a sequence of (x,y) in m. The suffix _photo marks inferred closures.
CHAINS={
 'west_window':[(-.246,-3.68),(-.24,-1.045),(-.223,2.35),(-.201,6.02)],
 'south_recess':[(-.246,-3.68),(.72,-3.68),(.72,-4.268),(2.73,-4.268),(4.45,-4.355),(5.44,-4.32)],
 'east_glass':[(5.44,-4.32),(5.418,-1.31),(4.05,-1.398),(2.806,-1.287)],
 'instructor_side':[(2.806,-1.287),(2.81,-.13),(2.866,.51),(2.92,1.45),(2.917,3.15),(2.993,4.1),(2.105,4.1)],
 'short_finger':[(2.866,.51),(1.94,.575)],
 'pillar_A':[(-.24,-1.045),(.945,-1.045),(1.337,-1.045),(1.337,-.638),(.945,-.638),(.945,-1.045)],
 'yellow_divider':[(2.73,-4.268),(2.73,-2.804),(3.13,-2.804),(3.13,-3.197)],
 'yellow_pillar_photo':[(3.13,-3.197),(2.73,-3.197)],
 'crossing':[(-.223,2.35),(1.02,2.35)],
 'north_bay':[(-.201,6.02),(1.03,6.02),(1.03,5.646),(1.419,5.646)],
 'north_pillar_photo':[(1.419,5.646),(1.419,6.04),(1.03,6.02)],
 'far_spine':[(2.038,9.57),(2.038,7.88),(2.258,7.88)],
 'far_pillar_photo':[(2.038,7.88),(1.834,7.88),(1.834,8.28),(2.258,8.28),(2.258,7.88)],
 'far_wall':[(.82,9.593),(2.038,9.57),(3.98,9.564),(3.98,8.738),(4.235,8.738)],
 'locker_wall':[(.54,11.16),(1.75,11.16)],
 'window_return_photo':[(-.201,6.02),(-.19,8.83),(.25,8.83),(.25,9.593),(.82,9.593)],
 'desk_return_photo':[(2.993,4.1),(3.03,6.43),(3.98,6.43),(3.98,8.738)],
 'desk_pillar_photo':[(3.03,6.43),(2.78,6.43),(2.78,6.21),(3.03,6.21)]
}
# The 60 cm square is from turtlebot_map2_homography_2.yaml. Other marks are estimates.
ZONES=[('A',1.246,-1.585,.60,'single'),('B',1.9,.053,.79,'five'),
       ('C',1.25,1.50,.60,'corners'),('D',1.27,3.52,.60,'corners'),
       ('Y',3.60,-3.61,.60,'yellow')]
CAMERA=(-.556223,-1.304961,.782559,.045199,.455677,-.143565)
rng=np.random.default_rng(8421)
def texture(name,w,h,color,power):
    noise=np.zeros((h,w))
    for scale,amp in power:
        small=rng.normal(0,amp,(max(2,h//scale),max(2,w//scale))).astype('float32')
        noise+=np.asarray(Image.fromarray(small).resize((w,h),Image.Resampling.BICUBIC))
    im=Image.fromarray(np.clip(np.array(color)+noise[:,:,None],0,255).astype('uint8'))
    draw=ImageDraw.Draw(im)
    if name=='stone':
        for i in range(0,w,w//4):
            draw.line((i,0,i,h),fill=(103,102,99),width=2)
            draw.line((0,i,w,i),fill=(102,101,99),width=2)
    if name=='birch':
        for x in range(100,1000,100):
            depth=52 if x in (100,900) else 31
            for a,b in [(0,depth),(h-depth,h)]:draw.rectangle((x-2,a,x+2,b),fill=(83,55,34))
        draw.rectangle((0,0,w-1,h-1),outline=(107,77,45),width=3)
    im.save(AS/(name+'.jpg'),quality=96)
texture('birch',1000,500,(201,168,125),[(1,5),(8,2),(68,3)])
texture('stone',2048,2048,(159,156,152),[(1,10),(3,6),(9,4),(46,3),(135,3)])
colors={'stone':'ffffff','birch':'ffffff','edge':'795334','foot':'c09863','cap':'ebcf97','ink':'392b20',
        'orange':'ff6805','yellow':'ffe528','buff':'e0c595','line':'b49867','coal':'15171c',
        'jet':'090a0d','steel':'6e7579','white':'eef0ea','mint':'83bfbb','cyan':'269eda',
        'screen':'161f28','rubber':'14181a','glass':'aac0be','blue':'45738d','desk':'69503e'}
def vec(seq):return ' '.join(f'{x:.6f}' for x in seq)
with (AS/'lab.mtl').open('w') as f:
    for k,v in colors.items():
        rgb=vec([x/255 for x in bytes.fromhex(v)])
        f.write(f'newmtl {k}\nKa {rgb}\nKd {rgb}\nKs 0.035 0.035 0.035\nNs 14\nd 1\nillum 2\n')
        if k in ['stone','birch']: f.write('map_Kd '+k+'.jpg\n')
class Mesh:
    def __init__(self):
        self.faces=defaultdict(list)
    def surface(self,c,points,uv=None):
        if uv is None:uv=[(0,0),(1,0),(1,1),(0,1)][:len(points)]
        self.faces[c].append((points,uv))
    def box(self,x,y,z,l,w,h,c,yaw=0,pan=False):
        # z is the bottom, local x is the length
        co,si=M.cos(yaw),M.sin(yaw)
        p=[(x+co*a-si*b,y+si*a+co*b,z+dz) for dz in (0,h)
           for a,b in [(-l/2,-w/2),(l/2,-w/2),(l/2,w/2),(-l/2,w/2)]]
        for j,ids in enumerate([[0,1,5,4],[2,3,7,6],[1,2,6,5],[3,0,4,7],[4,5,6,7],[3,2,1,0]]):
            self.surface('edge' if pan and j>1 else c,[p[i] for i in ids])
    def write(self,name):
        with (AS/(name+'.obj')).open('w') as f:
            f.write('mtllib lab.mtl\n')
            i=1
            for material,faces in self.faces.items():
                f.write('o '+material+'\nusemtl '+material+'\ns off\n')
                for points,uv in faces:
                    a,b,c=np.array(points[:3])
                    n=np.cross(b-a,c-a); n/=np.linalg.norm(n)
                    for v,t in zip(points,uv):f.write('v '+vec(v)+'\nvt '+vec(t)+'\nvn '+vec(n)+'\n')
                    for j in range(1,len(points)-1):
                        f.write('f '+' '.join(f'{k}/{k}/{k}' for k in [i,i+j,i+j+1])+'\n')
                    i+=len(points)
def sub(parent,tag,value=None,**attrs):
    el=ET.SubElement(parent,tag,**attrs)
    if value is not None:el.text=str(value)
    return el
root=ET.Element('sdf',version='1.9')
world=sub(root,'world',name='rokey_lab')
phys=sub(world,'physics',type='ignored',name='step')
sub(phys,'max_step_size',.001);sub(phys,'real_time_factor',1)
for sys,lib in [('Physics','physics'),('UserCommands','user-commands'),('SceneBroadcaster','scene-broadcaster'),('Contact','contact'),('Sensors','sensors'),('Imu','imu')]:
    pl=sub(world,'plugin',name='gz::sim::systems::'+sys,filename='gz-sim-'+lib+'-system')
    if sys=='Sensors':sub(pl,'render_engine','ogre2')
scene=sub(world,'scene')
sub(scene,'ambient','.72 .72 .74 1');sub(scene,'background','.77 .82 .86 1');sub(scene,'shadows','true')
sun=sub(world,'light',type='directional',name='daylight')
sub(sun,'pose','2 2 10 0 0 0');sub(sun,'cast_shadows','true')
sub(sun,'diffuse','.86 .85 .82 1');sub(sun,'specular','.15 .15 .15 1');sub(sun,'direction','.32 -.41 -1')
def model(name,pose=None):
    md=sub(world,'model',name=name);sub(md,'static','true')
    if pose:sub(md,'pose',vec(pose))
    return sub(md,'link',name='fixed')
def render(link,mesh,name):
    mesh.write(name)
    v=sub(link,'visual',name=name);sub(sub(sub(v,'geometry'),'mesh'),'uri','assets/'+name+'.obj')
def solid(link,name,x,y,z,l,w,h,yaw=0):
    cl=sub(link,'collision',name=name)
    sub(cl,'pose',vec([x,y,z+h/2,0,0,yaw]))
    sub(sub(sub(cl,'geometry'),'box'),'size',vec([l,w,h]))
floor=model('ground_plane')
solid(floor,'flat_floor',2.4,3,-.1,9.6,19.2,.1)
m=Mesh()
m.surface('stone',[(-2.4,-6.6,0),(7.2,-6.6,0),(7.2,12.6,0),(-2.4,12.6,0)],[(0,0),(4,0),(4,8),(0,8)])
for i in range(8):
    for j in range(2):
        m.box(.005+i*.392,2.78+j*.305,.0004,.389,.302,.001,'buff')
for name,x,y,L,t in ZONES:
    c='yellow' if t=='yellow' else 'orange'
    for k in range(4):
        a=k*M.pi/2
        def tape(u,v,l,w=.018,theta=0):
            m.box(x+u*M.cos(a)-v*M.sin(a),y+u*M.sin(a)+v*M.cos(a),.002,l,w,.0008,c,a+theta)
        if t=='corners':
            for s in [-1,1]:tape(s*.34*L,.5*L,.32*L+.015)
        else:tape(0,.5*L,L+.015)
        if t=='five':
            for s in [-1,1]:tape(0,.50*L,.118,.018,s*M.pi/4)
    if t in ['single','five']:
        for s in [-1,1]:m.box(x,y,.0021,.15 if t=='single' else .078,.021,.001,'orange',s*M.pi/4 if t=='single' else (s+1)*M.pi/4)
render(floor,m,'tile_and_tape')
walls=model('map_walls')
m=Mesh()
corners=set()
for name,chain in CHAINS.items():
    corners.update(chain[1:-1] if name in ['east_glass','instructor_side','west_window'] else chain)
    for i,((x0,y0),(x1,y1)) in enumerate(zip(chain,chain[1:])):
        L=M.hypot(x1-x0,y1-y0);a=M.atan2(y1-y0,x1-x0)
        solid(walls,name+'_'+str(i),.5*(x0+x1),.5*(y0+y1),0,L+.004,THICKNESS,HEIGHT,a)
        def pt(u,v):return (x0+u*M.cos(a)-v*M.sin(a),y0+u*M.sin(a)+v*M.cos(a))
        count=max(1,round(L/.57));step=L/count
        for j in range(count):
            m.box(*pt((j+.5)*step,0),0,step-.0005,THICKNESS,HEIGHT,'birch',a,True)
        for j in range(count+1):
            if step<.32:continue
            u=max(.04,min(L-.04,j*step))
            m.box(*pt(u,0),.0001,.053,.108,.004,'foot',a)
            for side in (-1,1):
                v=.006*side
                p=[(*pt(u-.004,v),.004),(*pt(u-.004,.052*side),.004),(*pt(u-.004,v),.054)]
                q=[(*pt(u+.004,v),.004),(*pt(u+.004,.052*side),.004),(*pt(u+.004,v),.054)]
                if side<0:p.reverse();q.reverse()
                m.surface('foot',p[::-1]);m.surface('foot',q)
                for b in range(3):m.surface('edge',[p[b],p[(b+1)%3],q[(b+1)%3],q[b]])
for x,y in sorted(corners):
    m.box(x,y,HEIGHT,.067,.067,.005,'cap')
    for s in (-1,1):m.box(x+s*.021,y,HEIGHT+.005,.003,.019,.0007,'ink')
render(walls,m,'mdf_partitions')
# Low props are separate static models so a scenario can remove them individually.
for name,x,y,yaw in [('A',1.09,-1.436,.38),('C',.994,1.763,-.14),('Y',3.85,-3.84,.1)]:
    link=model('black_box_'+name,(x,y,0,0,0,yaw));m=Mesh()
    solid(link,'case',0,0,.003,.125,.109,.054)
    m.box(0,0,.003,.137,.114,.007,'jet')
    m.box(0,0,.01,.122,.104,.047,'coal')
    for j in range(6):m.box(0,(j-2.5)*.006,.057,.041,.002,.0006,'jet')
    for j in range(4):m.box(-.061,(j-1.5)*.021,.014,.002,.013,.012,'jet')
    render(link,m,'case_'+name)
m=Mesh()
def tripod(x,y,h):
    m.box(x,y,.02,.017,.017,h-.02,'coal')
    m.box(x,y,h,.041,.087,.035,'jet')
    for a in (0,2.094,4.189):
        for i in range(12):
            r=.13*(1-i/12)
            m.box(x+r*M.cos(a),y+r*M.sin(a),.018*i,.024,.012,.020,'coal',a)
tripod(*CAMERA[:3])
for args in [(3.11,.24,1.04),(5.62,-4.44,.81),(-.44,2.45,1.03),(1.19,5.86,.91),(2.16,9.76,.92)]:tripod(*args)
for x,y in [(-.24,-1.045),(-.223,2.35),(-.2,6.02),(2.04,9.57)]:
    m.box(x,y,.306,.22,.115,.008,'foot')
    m.box(x,y,.314,.171,.1,.029,'white')
    for t in range(4):m.box(x-.075+.05*t,y+.042,.343,.006,.006,.117,'white')
    for t in range(5):m.box(x-.069+.02*t,y-.05,.323,.013,.002,.009,'cyan' if t==0 else 'coal')
render(model('tripods_and_routers'),m,'instruments')
m=Mesh()
# Classroom landmarks sit beyond the course, not in the driveable lane.
for x,y,l in [(3.56,1.42,1.45),(3.57,3.04,1.54)]:
    m.box(x,y,.71,.85,l,.048,'desk' if y<2 else 'white')
    if y<2:m.box(x-.37,y,.03,.048,l-.05,.68,'desk')
    for dx in [-.35,.35]:
        for dy in [-l/2+.09,l/2-.09]:m.box(x+dx,y+dy,0,.043,.043,.71,'steel')
    m.box(x,y,.76,.16,.27,.024,'coal')
    m.box(x,y,.78,.044,.044,.27,'coal')
    m.box(x,y,.89,.043,.59,.34,'jet')
    m.box(x-.022,y,.907,.002,.556,.306,'screen')
    m.box(x-.17,y,.762,.135,.39,.011,'coal')
for y in [-.27,2.98]:
    m.box(5.19,y,.02,.42,1.15,.09,'white')
    m.box(5.19,y,.11,.098,.1,.92,'white')
    m.box(5.19,y,.72,.082,1.57,.923,'white')
    m.box(5.147,y,.751,.008,1.525,.87,'screen')
for j in range(17):
    y=-4.39+.895*j
    m.box(5.92,y,0,.04,.882,2.18,'glass')
    m.box(5.886,y-.44,0,.045,.042,2.19,'white')
    m.box(5.86,y-.38,.83,.025,.016,.27,'coal')
for j in range(8):
    for k in range(5):
        x=.30+j*.408;z=.06+.345*k
        m.box(x,11.344,z,.403,.335,.341,'white')
        m.box(x-.147,11.173,z+.184,.046,.019,.083,'steel')
        m.box(x-.147,11.162,z+.203,.022,.01,.02,'jet')
for j in range(8):
    for k in range(4):
        x=1.38+.41*j;z=.06+.35*k
        m.box(x,-4.975,z,.405,.34,.346,'white')
        m.box(x+.144,-4.80,z+.188,.045,.012,.075,'steel')
# Cart, stacked boxes and practical classroom props behind the monitor wall
for x,y,l,w,h,base,material in [
    (3.13,-.90,.44,.59,.39,0,'steel'),(3.13,-.90,.465,.61,.031,.39,'mint'),
    (3.13,-.90,.424,.57,.012,.42,'white'),(3.64,-1.077,.40,.36,.235,0,'foot'),
    (4.01,-1.074,.33,.35,.265,0,'birch'),(3.68,-1.07,.21,.17,.09,.236,'cap'),
    (3.86,-1.11,.16,.2,.114,.265,'buff'),(4.38,-1.04,.43,.45,.265,0,'white'),
    (4.36,-1.03,.34,.32,.10,.265,'yellow'),(4.98,-.516,.23,.22,.18,.12,'orange'),
    (4.94,-.043,.26,.27,.071,.12,'coal'),(4.99,.206,.28,.13,.062,.12,'steel')]:
    m.box(x,y,base,l,w,h,material)
for y in [1.42,3.04]:
    m.box(3.305,y+.438,.76,.23,.255,.013,'coal')
    m.box(3.31,y+.438,.773,.19,.23,.003,'steel')
    m.box(3.41,y+.438,.773,.013,.255,.178,'screen')
    m.box(3.55,y-.49,.76,.07,.07,.106,'white')
    m.box(3.55,y-.49,.866,.063,.063,.002,'desk')
# Low white tote at the far side of the landing
for s in [-1,1]:
    m.box(.136+.20*s,3.58,0,.012,.56,.226,'white')
    m.box(.136,3.58+.278*s,0,.40,.012,.226,'white')
    m.box(.136+.2*s,3.58,.22,.024,.576,.015,'white')
    m.box(.136,3.58+.278*s,.22,.412,.025,.015,'white')
m.box(.136,3.58,0,.41,.555,.012,'white')
solid(model('white_tote'),'bin',.136,3.58,0,.41,.57,.235)
render(model('classroom_landmarks'),m,'classroom')
link=model('webcam_2',CAMERA)
sensor=sub(link,'sensor',name='webcam_2',type='camera')
sub(sensor,'always_on','true');sub(sensor,'update_rate',12);sub(sensor,'topic','/rokey/webcam/image')
cam=sub(sensor,'camera');sub(cam,'horizontal_fov',.647024)
img=sub(cam,'image');sub(img,'width',640);sub(img,'height',480);sub(img,'format','R8G8B8')
clip=sub(cam,'clip');sub(clip,'near',.035);sub(clip,'far',20)
ET.indent(root);ET.ElementTree(root).write(ROOT/'rokey_lab.sdf',encoding='utf-8',xml_declaration=True)
# Jazzy Create 3 adds Sensors and Contact via its URDF. A second Sensors plugin
# duplicates every visual and may crash OGRE when the robot is spawned.
for plugin in list(world.findall('plugin')):
    if plugin.get('name').split('::')[-1] in ('Sensors','Contact'):world.remove(plugin)
ET.ElementTree(root).write(ROOT/'rokey_lab_tb4.sdf',encoding='utf-8',xml_declaration=True)
