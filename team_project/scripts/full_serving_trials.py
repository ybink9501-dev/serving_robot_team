import json,subprocess,time,urllib.request
from pathlib import Path
r=Path('/mnt/f/ROS2/serving_robot_team/team_project');report=[]
deadline=time.monotonic()+120
while time.monotonic()<deadline:
 try:
  s=json.load(urllib.request.urlopen('http://127.0.0.1:8765/api/status',timeout=3))
  if all(s.get('supervisors',{}).get(v,{}).get('nav_ready') and s.get('safety',{}).get(v,{}).get('detector_fresh') for v in ('robot_01','robot_02')):break
 except Exception:pass
 time.sleep(1)
else:raise SystemExit('Both robots did not become ready')
for mode in ('DELIVER_DIRECT','KITCHEN_PICKUP','TABLE_COLLECT'):
 print('START '+mode,flush=True)
 p=subprocess.run(['python3','scripts/trial_serving.py','--mode',mode,'--timeout','300','--wait-home'],cwd=r)
 report.append({'mode':mode,'returncode':p.returncode})
 (r/'_local_only/full_serving_trials_20261101.json').write_text(json.dumps(report,indent=2))
 if p.returncode:raise SystemExit(p.returncode)
