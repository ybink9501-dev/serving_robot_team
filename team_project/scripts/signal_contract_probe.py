import concurrent.futures,json,time,urllib.request,uuid
from pathlib import Path
r=Path('/mnt/f/ROS2/serving_robot_team/team_project')
def api(body=None):
 req=urllib.request.Request('http://127.0.0.1:8765/api/'+('request' if body else 'status'),data=json.dumps(body).encode() if body else None,headers={'Content-Type':'application/json'})
 return json.load(urllib.request.urlopen(req,timeout=5))
s=api();active=next((v for v in s['supervisors'].values() if v.get('mode')=='KITCHEN_PICKUP' and v.get('state') in ('GOING_PICKUP','GOING_TABLE','WAIT_LOAD')),None)
if not active:raise SystemExit('No active kitchen mission for this bounded probe')
body=dict(action='SUBMIT',request_id=active['request_id'],robot_id=active['robot_id'],table=active['table'],mode=active['mode'])
with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:replies=list(pool.map(api,[body]*8))
report={'duplicate_retry_all_ok':all(v.get('ok') for v in replies),'duplicate_retry_new_count':sum(v.get('new',False) for v in replies)}
report['conflicting_same_id_rejected']=not api({**body,'table':'table_02' if body['table']!='table_02' else 'table_01'}).get('ok')
report['unknown_confirmation_rejected']=not api(dict(action='LOAD',request_id='unknown-'+uuid.uuid4().hex,source='kitchen')).get('ok')
report['wrong_source_confirmation_rejected']=not api(dict(action='LOAD',request_id=body['request_id'],source='table')).get('ok')
rid='queued-probe-'+uuid.uuid4().hex[:10]
try:
 reply=api({**body,'request_id':rid,'mode':'DELIVER_DIRECT'})
 time.sleep(1);current=api()
 report['busy_new_task_queued']=reply.get('ok') and current['requests'][rid]['state']=='QUEUED' and current['supervisors'][body['robot_id']]['request_id']==body['request_id']
finally:report['queued_probe_canceled']=bool(api(dict(action='CANCEL',request_id=rid)).get('ok'))
report['success']=all(v for k,v in report.items() if k!='duplicate_retry_new_count') and report['duplicate_retry_new_count']==0
(r/'_local_only/signal_contract_probe_20261101.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
raise SystemExit(0 if report['success'] else 1)
