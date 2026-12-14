import json
from pathlib import Path
r=Path('/mnt/f/ROS2/serving_robot_team/team_project');reports=[]
for p in sorted((r/'_local_only').glob('serving_trial_20261101*.summary.json')):
 summary=json.loads(p.read_text());arrival={};contacts=0
 for line in p.with_name(p.name.replace('.summary.json','.jsonl')).open():
  s=json.loads(line)['fleet']
  for robot,v in s.get('supervisors',{}).items():
   if v.get('state') in ('WAIT_LOAD','WAIT_HANDOVER','WAIT_COLLECTION','COMPLETED') and v.get('pose_error'):
    key=(robot,v.get('request_id'),v.get('state'))
    arrival[key]={'robot':robot,'state':v['state'],'mode':v['mode'],'xy_error_m':v['pose_error'][0],'yaw_error_rad':v['pose_error'][1],'pose_valid':v.get('confirmation_pose_valid')}
  for v in s.get('safety',{}).values():
   contacts+=bool(v.get('contact_active') or v.get('contact_latched'))
 reports.append({'file':str(p),'success':summary['success'],'elapsed_s':summary['elapsed_s'],'home_verified':summary['home_verified'],'arrival_samples':list(arrival.values()),'safety_contact_samples':contacts})
contacts={}
for p in (r/'_local_only/dynamic').glob('*_20261101_000644.jsonl'):
 count=0;total=0
 for line in p.open():
  v=json.loads(line);total+=1;count+=bool(v.get('contact_active') or v.get('contact_latched') or v.get('stage')=='CONTACT')
 contacts[p.name]={'records':total,'contact_records':count}
out={'serving_trials':reports,'dynamic_contact_logs':contacts}
(r/'_local_only/full_chain_summary_20261101.json').write_text(json.dumps(out,indent=2))
print(json.dumps({'trials':[(v['success'],v['elapsed_s']) for v in reports],'contacts':contacts},indent=2))
