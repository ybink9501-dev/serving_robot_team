from pathlib import Path
import json,subprocess,sys,time,urllib.request

root=Path('/mnt/f/ROS2/serving_robot_team/team_project')
rid='detector-stale-20261029-home'
def post(data):
    request=urllib.request.Request('http://127.0.0.1:8765/api/request',json.dumps(data).encode(),{'Content-Type':'application/json'})
    with urllib.request.urlopen(request,timeout=5) as response:reply=json.load(response)
    if not reply.get('ok'):raise RuntimeError(reply)
    print(reply,flush=True)
post({'action':'SUBMIT','robot_id':'robot_02','table':'table_02','mode':'DELIVER_DIRECT','request_id':rid})
try:
    time.sleep(2)
    result=subprocess.run([sys.executable,str(root/'scripts/test_detector_stale.py')])
finally:
    post({'action':'CANCEL','request_id':rid})
raise SystemExit(result.returncode)
