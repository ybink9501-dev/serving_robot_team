import urllib.request,json
s=json.load(urllib.request.urlopen('http://127.0.0.1:8765/api/status',timeout=4))
print({r:(v.get('state'),v.get('mode'),v.get('pose_error'),v.get('reason'),v.get('fine')) for r,v in s['supervisors'].items()})
print('hold',s.get('traffic_hold'),'err',s.get('last_error'),'recovery',s.get('recovery'))
print('pose',s.get('robot_poses'))
