from pathlib import Path
p=Path('F:/ROS2/serving_robot_team/team_project/config/integration/system.yaml')
s=p.read_text(encoding='utf-8').replace('site_id: demo_store','site_id: demo_lidar_operation').replace('static_world_geometry: true','static_world_geometry: false').replace('map_yaml: maps/stores/demo_store/team_full_aligned.yaml','map_yaml: maps/stores/demo_store/team_lidar_complete.yaml').replace('database_path: _local_only/evidence/fleet.sqlite3','database_path: _local_only/sites/demo_lidar_operation/fleet.sqlite3\nmission_state_directory: _local_only/sites/demo_lidar_operation/missions')
p.write_text(s,encoding='utf-8',newline='\n')
