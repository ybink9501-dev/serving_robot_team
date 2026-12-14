from pathlib import Path
p=Path('F:/ROS2/serving_robot_team/team_project/tests/integration/test_corridor_arbitration.py')
s=p.read_text(encoding='utf-8')
s=s.replace('    clients={r:Client()',"    monkeypatch.setattr(module,'yield_goal_clear',lambda *a:True)\n    clients={r:Client()")
s=s.replace('m=SimpleNamespace(yield_generation=0,pose_yaw={}', 'm=SimpleNamespace(yield_generation=0,yield_grid=None,pose_yaw={}')
s=s.replace("'dynamic_obstacles':{'detour_plan_timeout_s':5.}","'dynamic_obstacles':{'detour_plan_timeout_s':5.,'robot_radius_m':.33,'prediction_margin_m':.15}")
p.write_text(s,encoding='utf-8',newline='\n')
