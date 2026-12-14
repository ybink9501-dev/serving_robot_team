from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
(root/'_local_only/cancel_test_orders.py').write_text('''import json,urllib.request
def api(path,body=None):
    request=urllib.request.Request('http://127.0.0.1:8765/api/'+path,
        data=json.dumps(body).encode() if body is not None else None,
        headers={'Content-Type':'application/json'})
    return json.load(urllib.request.urlopen(request,timeout=5))
s=api('status')
for rid in set(s.get('active',{}).values())|set(s.get('queued',[])):
    if rid.startswith(('trial-','idle-home-','person-test-')):
        print(api('request',{'action':'CANCEL','request_id':rid}))
''',encoding='utf-8')
print('Scoped test order cleanup prepared')
