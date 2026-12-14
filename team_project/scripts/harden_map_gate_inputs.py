from pathlib import Path
r=Path(r'F:\ROS2\serving_robot_team\team_project')
p=r/'ros_ws/src/cafe_autonomy/cafe_autonomy/site_map_checks.py';s=p.read_text()
s=s.replace("    mode=meta.get('mode','trinary')", "    if not math.isfinite(resolution) or resolution<=0 or not all(math.isfinite(v) for v in (ox,oy,yaw)):raise ValueError('Invalid map geometry')\n    threshold=float(meta.get('free_thresh',.25))\n    if not 0.<threshold<1.:raise ValueError('Invalid free map threshold')\n    if meta.get('negate',0) not in (0,1):raise ValueError('Invalid map negate')\n    mode=meta.get('mode','trinary')")
s=s.replace("    def safe(pose):", "    if not math.isfinite(radius) or radius<=0:raise ValueError('Invalid robot body radius')\n    def safe(pose):")
p.write_text(s,encoding='utf-8',newline='\n')
p=r/'tests/integration/test_site_map_checks.py';s=p.read_text()+'''
@pytest.mark.parametrize('field,value',[('free_thresh',1.5),('resolution',0.),('negate',2)])
def test_invalid_map_cannot_turn_obstacles_into_free_space(tmp_path,field,value):
    c=site(tmp_path);p=tmp_path/'map.yaml';m=yaml.safe_load(p.read_text());m[field]=value;p.write_text(yaml.safe_dump(m))
    with pytest.raises(ValueError,match='Invalid'):validate_site_map(c)
''';p.write_text(s,encoding='utf-8')
