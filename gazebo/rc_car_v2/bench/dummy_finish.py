"""원래 더미의 크기와 포트를 유지하고 뚜껑과 측면의 밝기만 나눈다."""
from layout import LAB
from pathlib import Path
from xml.etree import ElementTree as ET

def main():
    folder=Path('dummy_finish')
    folder.mkdir(exist_ok=True)
    normals=[None]
    with (folder/'case.obj').open('w') as f:
        for line in (LAB/'assets/case_A.obj').read_text().splitlines():
            if line.startswith('mtllib '):line='mtllib case.mtl'
            if line.startswith('usemtl '):mat=line.split()[1];prev=mat
            if line.startswith('vn '):normals.append(float(line.split()[-1]))
            if line.startswith('f '):
                j=int(line.split()[1].split('/')[-1])
                m='lid' if mat=='coal' and normals[j]>.99 else mat
                if prev!=m:print('g',m+'_'+str(j),file=f);print('usemtl',m,file=f);prev=m
            print(line,file=f)
    with (folder/'case.mtl').open('w') as f:
        for name,rgb in [('lid','.068 .071 .087'),('jet','.013 .014 .018'),('coal','.004 .005 .007')]:
            rgb=rgb.replace('.', '0.')
            f.write(f'newmtl {name}\nKa {rgb}\nKd {rgb}\nKs 0.035 0.035 0.035\nNs 14\nd 1\nillum 2\n')
    m=ET.parse(LAB/'rokey_lab.sdf').find(".//model[@name='black_box_A']")
    m.find('pose').text='0 0 0 0 0 0'
    m.find('.//uri').text='case.obj'
    sdf=ET.Element('sdf',version='1.9');sdf.append(m)
    ET.ElementTree(sdf).write(folder/'model.sdf')
    (folder/'model.config').write_text('<model><name>Black case V2</name><version>2.0</version><sdf version="1.9">model.sdf</sdf></model>\n')
if __name__=='__main__':main()
