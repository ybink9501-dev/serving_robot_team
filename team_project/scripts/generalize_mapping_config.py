from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'scripts/configure_runtime.py';s=p.read_text(encoding='utf-8')
s=s.replace('def configure(root, site=None, people=False):','def configure(root, site=None, people=False, mode="operation"):\n    if mode not in ("mapping","operation"):raise ValueError("Invalid mode")')
s=s.replace("        if not Path(data[key]).is_file():raise ValueError('Missing '+key+': '+data[key])", "        if key=='map_yaml' and mode=='mapping':continue\n        if not Path(data[key]).is_file():raise ValueError('Missing '+key+': '+data[key])")
start=s.index("    map_data=yaml.safe_load(");end=s.index('    from sys import path as module_path',start)
block=s[start:end];s=s[:start]+"    if mode=='operation':\n"+''.join('    '+line+'\n' for line in block.splitlines())+s[end:]
s=s.replace("ap.add_argument('--site');", "ap.add_argument('--mode',choices=['mapping','operation'],default='operation');ap.add_argument('--site');")
s=s.replace('args.site,args.people))','args.site,args.people,args.mode))')
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'scripts/team_control.py';s=p.read_text(encoding='utf-8');s=s.replace('configure(root,args.site,args.people)','configure(root,args.site,args.people,args.mode)');p.write_text(s,encoding='utf-8',newline='\n')
p=root/'config/integration/sites/validation_cafe.yaml';s=p.read_text(encoding='utf-8')
s=s.replace('map_yaml: maps/stores/demo_store/team_full_aligned.yaml','map_yaml: maps/stores/validation_cafe/lidar_map.yaml');p.write_text(s,encoding='utf-8')
print('New-site mapping no longer requires an unrelated pre-existing map')
