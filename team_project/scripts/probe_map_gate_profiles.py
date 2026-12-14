import json,yaml
from pathlib import Path
from cafe_autonomy.site_map_checks import validate_site_map
r=Path('/mnt/f/ROS2/serving_robot_team/team_project');result={}
for name in ('validation_meeting','validation_priority_auto','validation_cafe'):
 c=yaml.safe_load((r/'config/integration/sites'/f'{name}.yaml').read_text())
 for k in ('map_yaml','waypoints_file'):c[k]=str(r/c[k])
 try:result[name]=validate_site_map(c)
 except Exception as e:result[name]=str(e)
print(json.dumps(result,indent=2))
