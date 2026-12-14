from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
profile=(root/'config/integration/sites/demo_store.yaml').read_text(encoding='utf-8')
(root/'_local_only/uncertainty_check.yaml').write_text(profile.replace('site_id: demo_store','site_id: uncertainty_regression'),encoding='utf-8')
(root/'_local_only/uncertainty_runtime_probe.py').write_text('''import collections,json,time,urllib.request
from pathlib import Path
root=Path(__file__).resolve().parents[1]
def status():return json.load(urllib.request.urlopen('http://127.0.0.1:8765/api/status',timeout=5))
deadline=time.monotonic()+100
while time.monotonic()<deadline:
    try:
        s=status()
        if all(s.get('supervisors',{}).get(r,{}).get('nav_ready') and
               s.get('safety',{}).get(r,{}).get('detector_fresh') and
               s.get('dynamic',{}).get(r,{}).get('sensor_fresh')
               for r in ('robot_01','robot_02')):break
    except Exception:pass
    time.sleep(1)
else:raise SystemExit('Readiness timeout; no mission or fake detections sent')
samples=[];deadline=time.monotonic()+20
while time.monotonic()<deadline:
    samples.append(status());time.sleep(.5)
summary={}
for robot in ('robot_01','robot_02'):
    reports=[s.get('dynamic',{}).get(robot,{}) for s in samples]
    tracks=[t for r in reports for t in r.get('tracks',[])]
    reasons=collections.Counter(t.get('uncertainty_reason') for t in tracks if t.get('uncertain'))
    summary[robot]={'accepted_map_registration_samples':sum(r.get('static_registration',{}).get('accepted') is True
        and r.get('static_registration',{}).get('frame')=='map' for r in reports),
        'fresh_sensor_samples':sum(r.get('sensor_fresh') is True for r in reports),
        'track_samples':len(tracks),'uncertain_samples':sum(bool(t.get('uncertain')) for t in tracks),
        'stationary_samples':sum(t.get('motion_state')=='STATIONARY' for t in tracks),
        'missing_reason_fields':sum('uncertainty_reason' not in t for t in tracks),
        'reasons':dict(reasons)}
ok=all(s['accepted_map_registration_samples']>0 and s['fresh_sensor_samples']>0 and
       s['missing_reason_fields']==0 and None not in s['reasons'] for s in summary.values())
report={'success':ok,'scope':'map-based registration, track states and diagnostic fields; no route safety claim',
        'summary':summary,'samples':samples}
path=root/'_local_only'/('uncertainty_runtime_'+time.strftime('%Y%m%d_%H%M%S')+'.json')
path.write_text(json.dumps(report,indent=2))
print(json.dumps({'success':ok,'summary':summary,'evidence':str(path)},indent=2),flush=True)
raise SystemExit(0 if ok else 1)
''',encoding='utf-8')
print('Prepared occupancy-only runtime verification')
