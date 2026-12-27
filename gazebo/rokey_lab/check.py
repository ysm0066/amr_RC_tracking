"""Check actual SDF box colliders vs occupied map cells. numpy, Pillow, PyYAML."""
from pathlib import Path
import xml.etree.ElementTree as E
import math
import numpy as np
from PIL import Image
import yaml
root=Path(__file__).resolve().parent
cfg=yaml.safe_load((root/'maps/turtlebot_map2.yaml').read_text())
grid=np.asarray(Image.open(root/'maps'/cfg['image']))[::-1]
step=cfg['resolution'];ox,oy,ang=cfg['origin']
assert ang==0 and grid.shape==(323,117) and (ox,oy,step)==(-.288,-4.897,.05)
r,c=np.where(grid<=(1-cfg['occupied_thresh'])*255)
occupied=np.c_[ox+(c+.5)*step,oy+(r+.5)*step]
def boxes(path):
    w=E.parse(path).find('world')
    assert w.get('name')=='rokey_lab'
    for uri in w.findall('.//uri'):assert (root/uri.text).is_file(),uri.text
    walls=[]
    for e in w.findall('./model[@name="map_walls"]/link/collision'):
        x,y,z,_,_,yaw=map(float,e.findtext('pose').split())
        l,b,h=map(float,e.findtext('geometry/box/size').split())
        assert abs(z-h/2)<1e-5 and l>0 and h>0
        d=np.array([math.cos(yaw),math.sin(yaw)])*l/2
        walls.append((e.get('name'),np.array([x,y])-d,np.array([x,y])+d,b))
    return walls
walls=boxes(root/'rokey_lab.sdf')
twin=boxes(root/'rokey_lab_tb4.sdf')
assert len(walls)==len(twin) and all(a[0]==b[0] and np.allclose(a[1:3],b[1:3]) and a[3]==b[3] for a,b in zip(walls,twin))
def distance(p):
    ds=[]
    for name,a,b,width in walls:
        v=b-a
        q=p-a
        across=np.abs(q[:,0]*v[1]-q[:,1]*v[0])/np.linalg.norm(v)-width/2
        along=np.abs(q@v/np.linalg.norm(v)-np.linalg.norm(v)/2)-np.linalg.norm(v)/2
        ds.append(np.hypot(np.maximum(along,0),np.maximum(across,0)))
    return np.min(ds,axis=0)
d=distance(occupied)
if __name__=='__main__':
    print('wall segments',len(walls),'photo',sum('_photo_' in n for n,*_ in walls))
    print('occupied cell centers',len(d),'median (m)',round(np.median(d),4))
    for t in [.025,.05,.075,.10,.15]:
        print('within',t,'m',int(sum(d<=t)),round(100*np.mean(d<=t),1),'%')
    print('points farther than 15 cm')
    pts=occupied[d>.15]
    print(sorted(set(map(tuple,np.round(pts*2)/2))))
    assert np.mean(d<=.05)>.65
