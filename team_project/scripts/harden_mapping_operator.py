from pathlib import Path
p=Path(r'F:\ROS2\serving_robot_team\team_project\scripts\scan_site_map.py')
s=p.read_text(encoding='utf-8').replace("if runtime['mode']!='mapping':raise SystemExit('Refusing cmd_vel: managed runtime is not mapping')", "if runtime['mode']!='mapping':raise SystemExit('Refusing cmd_vel: managed runtime is not mapping')\nif runtime.get('mapping_stack','personal')!='personal':\n    raise SystemExit('Refusing direct cmd_vel: TEAM mapping owns the safety/control chain; use run_mapping_session.sh')")
p.write_text(s,encoding='utf-8',newline='\n')
