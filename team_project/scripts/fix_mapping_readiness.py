from pathlib import Path
p=Path(r'F:\ROS2\serving_robot_team\team_project\scripts\mapping_session.py')
s=p.read_text(encoding='utf-8')
s=s.replace('pending={};active=set();before=', 'pending={};sent={};active=set();before=')
s=s.replace("deadline=time.monotonic()+args.ready_timeout", "deadline=time.monotonic()+args.ready_timeout;next_status=0.")
s=s.replace("if future and future.done():", "if future is not None and not future.done() and time.monotonic()-sent[name]>3.:\n                client.remove_pending_request(future);pending.pop(name);future=None\n            if future is not None and future.done():")
s=s.replace("pending[name]=client.call_async(GetState.Request())", "pending[name]=client.call_async(GetState.Request());sent[name]=time.monotonic()")
s=s.replace("        if active==set(names)", "        if time.monotonic()>=next_status:\n            print('Waiting for mapping: '+str({'active':sorted(active),'services_ready':[n for n,c in clients.items() if c.service_is_ready()],'map_updates':state['map_updates'],'odom':state['odom'],'forbidden':sorted(forbidden)}),flush=True);next_status=time.monotonic()+5.\n        if active==set(names)")
p.write_text(s,encoding='utf-8',newline='\n')
