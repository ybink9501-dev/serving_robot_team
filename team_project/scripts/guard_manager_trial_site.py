from pathlib import Path
p=Path(r'F:\ROS2\serving_robot_team\team_project\scripts\trial_manager_chain.py')
s=p.read_text(encoding='utf-8').replace('import json,math,time,uuid,urllib.request','import json,math,time,uuid,urllib.request,yaml')
s=s.replace("root=Path(__file__).resolve().parents[1];rclpy.init();", "root=Path(__file__).resolve().parents[1]\nentry=json.loads((root/'_local_only/runtime.json').read_text())\nconfig=yaml.safe_load(Path(entry['config']).read_text())\nif entry.get('mode')!='operation' or config.get('site_id')!='validation_cafe':\n    raise SystemExit('This fixed blocking-person scenario requires --site config/integration/sites/validation_cafe.yaml --people; corridor spawn poses are a different scenario')\nrclpy.init();")
p.write_text(s,encoding='utf-8',newline='\n')
