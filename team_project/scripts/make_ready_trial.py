from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
(root/'_local_only/ready_trial.py').write_text('''import json,time,urllib.request,subprocess,sys
from pathlib import Path
root=Path(__file__).resolve().parents[1]
deadline=time.monotonic()+80
while time.monotonic()<deadline:
    try:
        s=json.load(urllib.request.urlopen('http://127.0.0.1:8765/api/status',timeout=3))
        if all(s.get('supervisors',{}).get(r,{}).get('nav_ready') and
               s.get('safety',{}).get(r,{}).get('detector_fresh') and
               s.get('safety',{}).get(r,{}).get('dynamic_fresh')
               for r in ('robot_01','robot_02')):break
    except Exception:pass
    time.sleep(1)
else:raise SystemExit('Readiness timeout; no orders sent')
raise SystemExit(subprocess.call([sys.executable,str(root/'scripts/trial_serving.py'),'--timeout','150']))
''',encoding='utf-8')
