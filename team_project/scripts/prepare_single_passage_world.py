from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
(root/'_local_only/prepare_single_passage_world.py').write_text('''from pathlib import Path
import xml.etree.ElementTree as ET,yaml
root=Path(__file__).resolve().parents[1]
p=root/'ros_ws/src/cafe_autonomy/worlds/validation_cafe.world.sdf';doc=ET.parse(p);world=doc.getroot().find('world')
for name,y in [('partition_north',2.125),('partition_south',-2.125)]:
    if world.find("model[@name='"+name+"']") is not None:continue
    m=ET.SubElement(world,'model',{'name':name});ET.SubElement(m,'static').text='true';ET.SubElement(m,'pose').text=f'0 {y} 1.0 0 0 0'
    link=ET.SubElement(m,'link',{'name':'body'})
    for kind in ('collision','visual'):
        c=ET.SubElement(link,kind,{'name':kind});ET.SubElement(ET.SubElement(ET.SubElement(c,'geometry'),'box'),'size').text='.2 2.75 2.0'
doc.write(p,encoding='utf-8',xml_declaration=True)
p=root/'config/integration/sites/validation_cafe.yaml';s=yaml.safe_load(p.read_text())
s['mapping_route']=[[1.8,2.],[6.2,2.],[8.,0.],[8.,4.],[6.2,2.],[1.8,2.],[0.,3.5],[1.,3.9],[0.,3.5],[0.,0.]]
p.write_text(yaml.safe_dump(s,sort_keys=False))
print('Different physical layout now has a single 1.1 m passage between the two halves')
''',encoding='utf-8')
print('Single-passage world preparation written')
