import json,urllib.request
s=json.load(urllib.request.urlopen('http://127.0.0.1:8765/api/status',timeout=5))
print(json.dumps({'supervisors':{r:{k:v.get(k) for k in ('state','mode','request_id','reason','pose_error','goal_feedback')} for r,v in s.get('supervisors',{}).items()},'queue':s.get('queue'),'poses':s.get('robot_poses'),'traffic':s.get('traffic')},indent=2))
