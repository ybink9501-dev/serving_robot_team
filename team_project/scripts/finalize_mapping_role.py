from pathlib import Path
r=Path(r'F:\ROS2\serving_robot_team\team_project')
p=r/'scripts/mapping_session.py';s=p.read_text(encoding='utf-8')
s=s.replace('time,shutil','time,shutil,hashlib,yaml')
s=s.replace("if args.max_seconds<=0:", "if args.ready_timeout<=0:raise SystemExit('Use a positive --ready-timeout')\nif args.max_seconds<=0:")
s=s.replace("lock=open(root/", "config=yaml.safe_load(Path(entry['config']).read_text());map_path=Path(config['map_yaml'])\ndef map_digest():\n    paths=[map_path]\n    if map_path.exists():\n        image=yaml.safe_load(map_path.read_text()).get('image')\n        if image:paths.append(map_path.parent/image)\n    return {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths if p.is_file()}\noriginal_map=map_digest()\nlock=open(root/",1)
s=s.replace("'operation_map_changed':False", "'operation_map_changed':map_digest()!=original_map,'operation_map_sha256':original_map")
p.write_text(s,encoding='utf-8',newline='\n')
p=r/'ros_ws/src/cafe_autonomy/launch/mapping_robot.launch.py';s=p.read_text(encoding='utf-8').replace("/'worlds/cafe.world.sdf'", "/'worlds/cafe_closed.world.sdf'");p.write_text(s,encoding='utf-8',newline='\n')
