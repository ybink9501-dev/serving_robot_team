from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
module='''"""Map-local corridor presence order, with durable request order as tie-break."""
import math
from .policy import in_bounds
from .yield_policy import yield_goal_clear

def portals(bounds):
    x0,x1,y0,y1=bounds
    return ((x0,(y0+y1)/2),(x1,(y0+y1)/2)) if x1-x0>=y1-y0 else (((x0+x1)/2,y0),((x0+x1)/2,y1))

def distance_to_portal(position,bounds):
    return min(math.dist(position[:2],p) for p in portals(bounds))

def forward_entry_observed(position,heading,bounds,report,grid,recognition,half_angle):
    if not all(report.get(k) is True for k in ('sensor_fresh','camera_fresh','lidar_fresh')):return False
    entry=min(portals(bounds),key=lambda p:math.dist(position[:2],p))
    d=math.dist(position[:2],entry)
    if not 0.<d<=recognition:return False
    bearing=math.atan2(entry[1]-position[1],entry[0]-position[0])-heading
    if abs(math.atan2(math.sin(bearing),math.cos(bearing)))>half_angle:return False
    if report.get('front_clear_m',0.)+0.1<d:return False
    if grid is None:return False
    steps=max(1,math.ceil(d/max(.01,grid.info.resolution/2)))
    return all(yield_goal_clear(grid,(position[0]+(entry[0]-position[0])*i/steps,position[1]+(entry[1]-position[1])*i/steps),0.) for i in range(steps+1))

class CorridorArrivalPriority:
    def __init__(self):self.entries={};self.batch=0;self.map_key=None
    def reset(self,map_key):
        self.entries.clear();self.batch=0;self.map_key=map_key
    def observe(self,poses,zones,now,margin):
        self.batch+=1
        for zone,bounds in zones.items():
            seen=self.entries.setdefault(zone,{})
            for robot,position in poses.items():
                present=in_bounds(position,bounds) or distance_to_portal(position,bounds)<=margin
                if present:seen.setdefault(robot,{'batch':self.batch,'observed_at':now})
                else:seen.pop(robot,None)
    def choose(self,zone,robots,request_sequences,poses,bounds):
        inside=[r for r in robots if in_bounds(poses.get(r),bounds)]
        available=[r for r in robots if r in self.entries.get(zone,{})]
        if len(inside)==1:winner=inside[0];reason='ALREADY_INSIDE'
        elif not available:return None
        else:
            earliest=min(self.entries[zone][r]['batch'] for r in available)
            tied=[r for r in available if self.entries[zone][r]['batch']==earliest]
            if len(tied)==1:winner=tied[0];reason='FIRST_ARRIVAL'
            else:
                if any(request_sequences.get(r) is None for r in tied):return None
                order=min(request_sequences[r] for r in tied)
                candidates=[r for r in tied if request_sequences[r]==order]
                if len(candidates)!=1:return None
                winner=candidates[0];reason='EARLIER_REQUEST'
        return {'zone':zone,'winner':winner,'reason':reason,
            'arrivals':{r:dict(self.entries.get(zone,{}).get(r,{})) for r in robots},
            'request_sequences':dict(request_sequences),'map_key':self.map_key}

def priority_yield_options(options,priority):
    return [o for o in options if not priority or o['robot']!=priority['winner']]
'''
(root/'ros_ws/src/cafe_autonomy/cafe_autonomy/corridor_priority.py').write_text(module,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/policy.py';s=p.read_text(encoding='utf-8').replace('import math\n','import math\nimport time\n',1)
s=s.replace('    assigned_side:str|None=None','    assigned_side:str|None=None\n    received_seq:int|None=None\n    received_at:float|None=None')
s=s.replace('        task=Task(rid,table,robot,mode,side=side)',"        receipt=max((t.received_seq or 0 for t in self.tasks.values()),default=0)+1\n        task=Task(rid,table,robot,mode,side=side,received_seq=receipt,received_at=time.time())")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/fleet.py';s=p.read_text(encoding='utf-8')
s=s.replace('import uuid\n','import uuid\nimport zlib\n',1)
s=s.replace('from .runtime_config import load_limits','from .corridor_priority import CorridorArrivalPriority, forward_entry_observed, priority_yield_options\nfrom .runtime_config import load_limits')
s=s.replace('self.route_paths={};self.route_wall={};self.preentry_retry_after=0.', 'self.route_paths={};self.route_wall={};self.route_context={};self.preentry_retry_after=0.\n        self.arrival_priority=CorridorArrivalPriority();self.arrival_ready=False;self.map_signature=None;self.map_change_hold=False')
s=s.replace("lambda m:setattr(self,'yield_grid',m)", 'self.on_yield_map')
s=s.replace("for rid,fingerprint,payload in self.db.execute('SELECT request_id,fingerprint,task FROM requests'):","for receipt,rid,fingerprint,payload in self.db.execute('SELECT rowid,request_id,fingerprint,task FROM requests ORDER BY rowid'):")
s=s.replace('            task=Task(**json.loads(payload))','            task=Task(**json.loads(payload))\n            if task.received_seq is None:\n                task.received_seq=receipt;self.save_task(task)')
s=s.replace('        self.route_wall[robot]=time.monotonic()',"        self.route_wall[robot]=time.monotonic()\n        state=self.status.get(robot,{})\n        self.route_context[robot]=(state.get('request_id'),tuple(state.get('target_pose') or ()))")
needle='    def record(self,event,payload):'
at=s.index(needle)
s=s[:at]+'''    def on_yield_map(self,msg):
        if msg.header.frame_id!='map':return
        p=msg.info.origin.position;q=msg.info.origin.orientation
        signature=(msg.info.width,msg.info.height,msg.info.resolution,p.x,p.y,q.x,q.y,q.z,q.w,zlib.crc32(bytes((v+1) for v in msg.data)))
        if signature!=self.map_signature:
            if self.map_signature is not None:
                self.map_change_hold=True
                self.last_error='Map changed: restart with the matching site profile and initial localization'
                if self.yield_probe:
                    for handle in self.yield_probe.get('handles',[]):handle.cancel_goal_async()
                self.yield_probe=None;self.recovery=None
            self.map_signature=signature;self.arrival_priority.reset(str(signature));self.arrival_ready=False
            self.route_paths.clear();self.route_wall.clear();self.route_context.clear()
        self.yield_grid=msg

    def corridor_priority_for(self,names,poses):
        orders={r:self.core.tasks.get(self.status[r].get('request_id')) for r in ROBOT_IDS}
        sequences={r:t.received_seq if t else None for r,t in orders.items()}
        for name in names:
            priority=self.arrival_priority.choose(name,ROBOT_IDS,sequences,poses,self.zones.zones[name])
            if priority:return priority
        return None

'''+s[at:]
s=s.replace("choice=choose_yield(probe['results'],self.last_yielder)","choice=choose_yield(priority_yield_options(probe['results'],probe.get('priority')),self.last_yielder)")
s=s.replace("            self.record('YIELD_NO_SAFE_ROUTE',{'rejected':probe['rejected']})\n            return", """            self.record('YIELD_NO_SAFE_ROUTE',{'rejected':probe['rejected'],'priority':probe.get('priority')})
            if probe.get('proactive') and probe.get('priority'):
                probe['priority_route_blocked']=True;probe['retry_at']=time.monotonic()+5.
                self.yield_probe=probe
            return""")
s=s.replace("'proactive':probe.get('proactive',False),'reserved_zones':", "'priority':probe.get('priority'),'proactive':probe.get('proactive',False),'reserved_zones':")
s=s.replace('def _start_yield_probe(self,now,poses,goals,proactive=False,reserved_zones=None):','def _start_yield_probe(self,now,poses,goals,proactive=False,reserved_zones=None,priority=None):')
s=s.replace("'awaiting_pause':proactive,'request_ids'", "'priority':priority,'map_signature':getattr(self,'map_signature',None),'awaiting_pause':proactive,'request_ids'")
s=s.replace("            clear_candidates=[c for c in candidates if yield_goal_clear(self.yield_grid,c,radius)]", "            clear_candidates=[c for c in candidates if yield_goal_clear(self.yield_grid,c,radius)]\n            if priority and robot==priority['winner']:clear_candidates=[]")
# Known priority is retained if a safe parking route is temporarily unavailable.
needle="        if self.yield_probe and self.yield_probe.get('awaiting_pause'):"
at=s.index(needle)
s=s[:at]+'''        if self.yield_probe and self.yield_probe.get('priority_route_blocked'):
            probe=self.yield_probe
            if any(self.status[r].get('request_id')!=rid or self.status[r].get('state') in ('CANCELED','ERROR','COMPLETED') for r,rid in probe['request_ids'].items()):
                self.yield_probe=None;self.yield_attempted.clear()
            elif now>=probe['retry_at']:
                self.yield_probe=None
                self._start_yield_probe(now,dict(self.poses),{r:self.status[r].get('target_pose') for r in ROBOT_IDS},
                    proactive=True,reserved_zones=probe['reserved_zones'],priority=probe['priority'])
'''+s[at:]
s=s.replace("if self.yield_probe and now-self.yield_probe['started']>","if self.yield_probe and not self.yield_probe.get('priority_route_blocked') and now-self.yield_probe['started']>")
needle="        traffic_conflict=set(self.zones.update(self.poses,self.limits['fleet']['zone_approach_margin_m']))"
s=s.replace(needle,"""        arrival_poses={r:p for r,p in current_map_poses.items() if now-self.pose_wall.get(r,-1e9)<.5}
        if not self.arrival_ready:
            self.arrival_ready=(len(arrival_poses)==len(ROBOT_IDS) and not any(health_hold.values()))
        if self.arrival_ready and not self.map_change_hold:
            self.arrival_priority.observe(arrival_poses,self.zones.zones,now,
                self.limits['fleet']['zone_approach_margin_m']+self.limits['dynamic_obstacles']['robot_radius_m'])
        traffic_conflict=set(self.zones.update(self.poses,self.limits['fleet']['zone_approach_margin_m']))""")
s=s.replace('        early_zones=[]','        early_zones=[];early_priority=None',1)
s=s.replace("if (self.preentry_zones and now>=", "if (not self.map_change_hold and self.preentry_zones and now>=")
s=s.replace("and all(now-self.route_wall.get(r,-1e9)<2. for r in ROBOT_IDS)):","and all(now-self.route_wall.get(r,-1e9)<2. and self.route_context.get(r)==(self.status[r].get('request_id'),tuple(goals[r])) for r in ROBOT_IDS)):")
needle="                {name:self.zones.zones[name] for name in self.preentry_zones})"
s=s.replace(needle,needle+'''
            early_priority=self.corridor_priority_for(early_zones,current_map_poses)
            if early_priority:
                winner=early_priority['winner'];name=early_priority['zone']
                report=self.dynamic.get(winner,{})
                if forward_entry_observed(current_map_poses[winner],self.pose_yaw.get(winner,0.),self.zones.zones[name],report,self.yield_grid,
                        self.limits['dynamic_obstacles']['recognition_m'],self.limits['dynamic_obstacles']['front_clear_half_angle_rad']):
                    early_zones=[name]
                else:early_zones=[]
            else:early_zones=[]
''')
s=s.replace("self._start_yield_probe(now,current_map_poses,goals)\n", "self._start_yield_probe(now,current_map_poses,goals,priority=self.corridor_priority_for(self.preentry_zones,current_map_poses))\n")
s=s.replace("'zones':early_zones,'robot_poses':current_map_poses}","'zones':early_zones,'robot_poses':current_map_poses,'priority':early_priority}")
s=s.replace('goals,proactive=True,reserved_zones=early_zones)','goals,proactive=True,reserved_zones=early_zones,priority=early_priority)')
s=s.replace("            self.holds[r].publish(Bool(data=bool(self.traffic[r])))", "            if self.map_change_hold:self.traffic[r]=True\n            self.holds[r].publish(Bool(data=bool(self.traffic[r])))")
s=s.replace("snapshot.update({'destinations':", "snapshot.update({'corridor_arrivals':self.arrival_priority.entries,'map_change_hold':self.map_change_hold,'destinations':")
p.write_text(s,encoding='utf-8',newline='\n')
