import json, os, signal, urllib.request
from pathlib import Path

root=Path('/mnt/f/ROS2/serving_robot_team/team_project')
with urllib.request.urlopen('http://127.0.0.1:8765/api/status',timeout=5) as response:
    state=json.load(response)
restarted=[]
for robot,mission in state['supervisors'].items():
    error=mission.get('pose_error')
    if not (mission.get('fine') and mission.get('dynamic_hold') and error and error[0]<=.1 and abs(error[1])<=.18):
        continue
    pid=mission['process_id']
    command=Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0',b' ').decode()
    expected=str(root/'ros_ws/install/cafe_autonomy/lib/cafe_autonomy/mission')
    if expected not in command or '__ns:=/'+robot not in command:
        raise RuntimeError('Refusing to signal a process outside this robot mission: '+command)
    os.kill(pid,signal.SIGTERM)
    restarted.append({'robot':robot,'pid':pid,'request_id':mission['request_id']})
print(json.dumps({'managed_missions_restarted_for_fix':restarted},indent=2),flush=True)
