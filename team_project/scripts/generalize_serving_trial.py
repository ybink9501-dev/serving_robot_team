from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'scripts/trial_serving.py';s=p.read_text(encoding='utf-8')
s=s.replace("choices=['DELIVER_DIRECT','KITCHEN_PICKUP']","choices=['DELIVER_DIRECT','KITCHEN_PICKUP','TABLE_COLLECT']")
s=s.replace('args=ap.parse_args()',"ap.add_argument('--tables',nargs=2,help='Two destination names from the selected site');ap.add_argument('--wait-home',action='store_true');args=ap.parse_args()")
s=s.replace("for r,table in ([('robot_01'", "for r,table in (list(zip(('robot_01','robot_02'),args.tables)) if args.tables else [('robot_01'",1)
s=s.replace("if st in ('WAIT_LOAD','WAIT_HANDOVER') and", "if st in ('WAIT_LOAD','WAIT_HANDOVER','WAIT_COLLECTION') and")
s=s.replace("cmd='LOAD' if st=='WAIT_LOAD' else 'COMPLETE'", "cmd='LOAD' if st=='WAIT_LOAD' else 'COLLECTED' if st=='WAIT_COLLECTION' else 'COMPLETE'")
s=s.replace("        if len(terminal)==2:break", """        # Fleet persists terminal acknowledgements even if auto HOME changes
        # the supervisor request before the observer's next polling sample.
        for r,rid in ids.items():
            task=status.get('requests',{}).get(rid,{})
            if r not in terminal and task.get('state')=='SUCCEEDED':
                terminal[r]={'state':'COMPLETED','request_id':rid,'proof':'Fleet persisted supervisor completion'}
        if len(terminal)==2:break""")
s=s.replace("report={'elapsed_s'", """home_verified=not args.wait_home
if args.wait_home and len(terminal)==2:
    while time.monotonic()-start<args.timeout:
        status=get('/api/status');further={r:status.get('supervisors',{}).get(r,{}) for r in ids}
        if all(v.get('mode')=='GO_HOME' and v.get('state')=='COMPLETED' for v in further.values()):home_verified=True;break
        time.sleep(.5)
report={'home_verified':home_verified,'elapsed_s'""")
s=s.replace("'success':len(terminal)==2 and all", "'success':home_verified and len(terminal)==2 and all")
p.write_text(s,encoding='utf-8',newline='\n')
print('Serving observer supports site destinations, collection, persisted completion and HOME verification')
