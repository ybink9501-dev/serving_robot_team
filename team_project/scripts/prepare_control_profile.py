from pathlib import Path
import yaml
root=Path('/mnt/f/ROS2/serving_robot_team/team_project')
profile=yaml.safe_load((root/'config/integration/sites/demo_store.yaml').read_text())
profile['site_id']='shim_demo_check'
profile['static_world_geometry']=True
(root/'_local_only/shim_demo_check.yaml').write_text(yaml.safe_dump(profile,sort_keys=False))
print('Prepared comparison profile: original demo geometry enabled')
