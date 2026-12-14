from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/rgbd_projection.py';s=p.read_text(encoding='utf-8').replace('count>=5 and .12<=radius<=.40','count>=5 and .08<=radius<=.40');s=s.replace('actual foreground body arc','actual foreground body/leg arc');p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_person_candidate_corroboration.py';s=p.read_text(encoding='utf-8')+'''

def test_observed_leg_arc_is_valid_corroboration_for_side_view():
    assert lidar_corroborates_person((.9266,-.0619),(1.0927,-.0228),.09158,True,17,.5)
    assert not lidar_corroborates_person((.9266,-.0619),(1.0927,-.0228),.03,True,17,.5)
''';p.write_text(s,encoding='utf-8',newline='\n')
