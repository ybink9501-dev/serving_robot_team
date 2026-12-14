import json,urllib.request
s=json.load(urllib.request.urlopen('http://127.0.0.1:8765/api/status'))
print('supervisors',s.get('supervisors'));print('safety',s.get('safety'));print('dynamic',s.get('dynamic',{}).get('robot_02'));print('arrivals',s.get('corridor_arrivals'));print('queue',s.get('queued'))
