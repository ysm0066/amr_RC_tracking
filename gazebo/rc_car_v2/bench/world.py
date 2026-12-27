"""원본 실습실과 분리된 카메라 시험 월드를 생성한다."""
import sys,math
from xml.etree import ElementTree as ET
from layout import CAM,LAB,car

def camera(world,name,pose,fov,w,h,near):
    xyz=' '.join(str(x) for x in pose)
    world.append(ET.fromstring(f"""<model name="{name}_rig"><static>true</static><pose>{xyz}</pose>
    <link name="fixed"><sensor name="{name}" type="camera"><always_on>true</always_on>
    <update_rate>24</update_rate><topic>/bench/{name}</topic>
    <camera><horizontal_fov>{fov}</horizontal_fov><image><width>{w}</width>
    <height>{h}</height><format>R8G8B8</format></image><clip><near>{near}</near>
    <far>30</far></clip></camera></sensor></link></model>"""))

def main(version):
    tree=ET.parse(LAB/'rokey_lab.sdf')
    world=tree.find('world')
    world.set('name','rc_bench')
    for name in ['webcam_2','black_box_A']:
        world.remove(world.find(f"model[@name='{name}']"))
    for name,params in CAM.items():
        camera(world,name,params[:6],*params[6:],.30 if name=='oak' else .035)
        model=(ET.parse('bench/previous.xml').getroot() if version in ('old','dummy')
               else ET.parse('model/model.sdf').find('model'))
        model.set('name','car_'+name)
        if version=='dummy_finish':
            model=ET.parse('dummy_finish/model.sdf').find('model')
            model.set('name','car_'+name)
            model.find('.//uri').text='dummy_finish/case.obj'
        elif version=='dummy':
            model=ET.parse(LAB/'rokey_lab.sdf').find(".//model[@name='black_box_A']")
            model.set('name','car_'+name)
        else:
            for uri in model.findall('.//uri'):uri.text='model/'+uri.text
        x,y,z,yaw=car(name,.8 if name=='oak' else 1.8,45)
        model.find('pose').text=f'{x} {y} {z} 0 0 {yaw}'
        world.append(model)
    camera(world,'portrait',[1.67,-.32,.25,0,.31,math.pi/2],.64,1280,800,.02)
    ET.indent(tree);tree.write('data/'+version+'.sdf')
if __name__=='__main__':
    main(sys.argv[1])
