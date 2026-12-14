from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/fleet.py';s=p.read_text(encoding='utf-8').replace("self.discover_corridors=preentry.get('discover_from_map',not bool(zone_map))", "self.discover_corridors=preentry.get('enabled',True) and preentry.get('discover_from_map',True)");p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_map_corridor_discovery.py';s=p.read_text(encoding='utf-8')+'''

def test_discovery_does_not_duplicate_or_replace_registered_corridor_geometry():
    from cafe_autonomy.map_corridors import same_corridor
    g,p=scene();regions=discover_corridors(g,p,.66,1.8)
    assert regions and all(same_corridor(b,[-1.2,1.2,-.65,.65]) for b in regions)
    assert not same_corridor(regions[0],[5.,6.,5.,6.])
''';p.write_text(s,encoding='utf-8',newline='\n')
