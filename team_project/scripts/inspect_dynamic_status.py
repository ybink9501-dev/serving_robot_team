import json,urllib.request
s=json.load(urllib.request.urlopen('http://127.0.0.1:8765/api/status'))
for r,d in s.get('dynamic',{}).items():
    print(r,d.get('stage'),d.get('stop'),d.get('static_registration'))
    for t in d.get('tracks',[]):print(t)
