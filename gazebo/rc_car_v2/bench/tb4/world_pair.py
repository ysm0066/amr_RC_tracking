import sys
from pathlib import Path
from xml.etree import ElementTree as ET

def main():
    path=Path.home()/'rokey_ws/gazebo/rokey_lab/rokey_lab_tb4.sdf'
    tree=ET.parse(path)
    w=tree.find('world')
    w.find("model[@name='black_box_A']/pose").text='1.165 -1.715 0 0 0 0.38'
    case=ET.parse('dummy_finish/model.sdf').find('model')
    case.set('name','dark')
    case.find('pose').text='12 12 0 0 0 0'
    case.find('.//uri').text='dummy_finish/case.obj'
    w.append(case)
    for version in ('old','new'):
        m=ET.parse('bench/previous.xml').getroot() if version=='old' else ET.parse('model/model.sdf').find('model')
        m.set('name',version)
        m.find('pose').text='1.365 -1.52 .001 0 0 0' if version=='old' else '10 10 .001 0 0 0'
        for uri in m.findall('.//uri'):uri.text='model/'+uri.text
        w.append(m)
    tree.write('data/pair.sdf')
if __name__=='__main__':main()
