from pathlib import Path
p=Path('F:/ROS2/serving_robot_team/team_project/scripts/configure_runtime.py')
s=p.read_text(encoding='utf-8')
s=s.replace("    data['perception']['weights']=absolute(data['perception']['weights'])", "    if data.get('mission_state_directory'):\n        data['mission_state_directory']=absolute(data['mission_state_directory'])\n    data['perception']['weights']=absolute(data['perception']['weights'])")
p.write_text(s,encoding='utf-8',newline='\n')
