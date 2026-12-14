from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/yield_policy.py';s=p.read_text(encoding='utf-8')+'''

def segment_crosses_rectangle(a,b,bounds):
    lo,hi=0.,1.
    for axis in (0,1):
        lower,upper=sorted(bounds[axis*2:axis*2+2])
        delta=b[axis]-a[axis]
        if abs(delta)<1e-9:
            if not lower<=a[axis]<=upper:return False
        else:
            t0,t1=sorted(((lower-a[axis])/delta,(upper-a[axis])/delta))
            lo=max(lo,t0);hi=min(hi,t1)
            if lo>hi:return False
    return True

def opposed_corridor_paths(poses,goals,paths,zones):
    """Reserve only a shared corridor on both actual Nav2 paths before entry."""
    robots=('robot_01','robot_02');shared=[]
    if any(r not in poses or not goals.get(r) or len(paths.get(r,[]))<2 for r in robots):return shared
    for name,b in zones.items():
        axis=0 if b[1]-b[0]>=b[3]-b[2] else 1
        lower,upper=b[axis*2:axis*2+2];sides=[];valid=True
        for r in robots:
            p,g=poses[r][axis],goals[r][axis]
            side=-1 if p<lower else 1 if p>upper else 0
            if not side or not (g>upper if side<0 else g<lower):valid=False;break
            if not any(segment_crosses_rectangle(a,c,b) for a,c in zip(paths[r],paths[r][1:])):valid=False;break
            sides.append(side)
        if valid and sides[0]!=sides[1]:shared.append(name)
    return shared

def reserved_winner_clear(poses,winner,loser,zones,names,separation,body_margin):
    if winner not in poses or loser not in poses:return False
    if distance(poses[winner],poses[loser])<separation:return False
    return not any(in_rectangle(poses[loser],zones[name],body_margin) for name in names)
''';p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/fleet.py';s=p.read_text(encoding='utf-8')
s=s.replace('from nav_msgs.msg import Odometry, OccupancyGrid','from nav_msgs.msg import Odometry, OccupancyGrid, Path as NavPath')
s=s.replace('yield_goal_clear, passed_blocking_position','yield_goal_clear, passed_blocking_position, opposed_corridor_paths, reserved_winner_clear, in_rectangle')
s=s.replace("        self.blocked_since={};self.block_alerted=set();self.yield_attempted=set()", """        self.blocked_since={};self.block_alerted=set();self.yield_attempted=set()
        self.route_paths={};self.route_wall={}
        preentry=self.zone_config.get('preentry',{})
        self.preentry_zones=preentry.get('zones',[]) if preentry.get('enabled',False) else []
        if not isinstance(self.preentry_zones,list) or any(z not in zone_map for z in self.preentry_zones):raise ValueError('Invalid preentry corridor names')""")
s=s.replace("        for r in ROBOT_IDS:\n            self.create_subscription(String,f'/{r}/serving/status'", "        for r in ROBOT_IDS:\n            self.create_subscription(NavPath,f'/{r}/plan',lambda m,bot=r:self.on_route(bot,m),10)\n            self.create_subscription(String,f'/{r}/serving/status'")
s=s.replace('    def record(self,event,payload):',"    def on_route(self,robot,msg):\n        if msg.header.frame_id!='map':return\n        self.route_paths[robot]=[(p.pose.position.x,p.pose.position.y) for p in msg.poses]\n        self.route_wall[robot]=time.monotonic()\n\n    def record(self,event,payload):")
s=s.replace("'winner_start':probe['robot_poses'][winner],", "'proactive':probe.get('proactive',False),'reserved_zones':probe.get('reserved_zones',[]),\n                       'winner_start':probe['robot_poses'][winner],")
s=s.replace("                    if proof:\n                        accepted=True", "                    if proof and probe.get('proactive') and any(in_rectangle(point,self.zones.zones[name]) for name in probe['reserved_zones'] for point in points):\n                        proof=None;reason='YIELD_ROUTE_ENTERS_RESERVED_CORRIDOR'\n                    if proof:\n                        accepted=True")
s=s.replace('def _start_yield_probe(self,now,poses,goals):','def _start_yield_probe(self,now,poses,goals,proactive=False,reserved_zones=None):')
s=s.replace("probe={'generation':generation,'started':now,'pending':0,'results':[],", "probe={'generation':generation,'started':now,'pending':0,'results':[],'proactive':proactive,'reserved_zones':list(reserved_zones or []),")
s=s.replace("'robot_poses':poses,'goals':goals,'sequential_per_robot':True", "'robot_poses':poses,'goals':goals,'sequential_per_robot':True,'proactive':proactive,'reserved_zones':probe['reserved_zones']")
s=s.replace('        # Fleet-owned zone arbitration and collision separation.', '        health_hold=dict(self.traffic)\n        # Fleet-owned zone arbitration and collision separation.')
needle="        mutual_goal_occupancy=(active and distance(goals['robot_01'],goals['robot_02'])"
idx=s.index(needle)
s=s[:idx]+'''        early_zones=[]
        if (self.preentry_zones and active and self.recovery is None and self.yield_probe is None
                and not self.yield_attempted and not any(health_hold.values())
                and distance(current_map_poses['robot_01'],current_map_poses['robot_02'])<=self.limits['dynamic_obstacles']['recognition_m']
                and all(now-self.route_wall.get(r,-1e9)<2. for r in ROBOT_IDS)):
            early_zones=opposed_corridor_paths(current_map_poses,goals,self.route_paths,
                {name:self.zones.zones[name] for name in self.preentry_zones})
        if early_zones:traffic_conflict.update(ROBOT_IDS)
'''+s[idx:]
s=s.replace("                self.traffic[loser]=not safe;self.traffic[winner]=True", "                self.traffic[loser]=not safe;self.traffic[winner]=True\n                if self.recovery.get('proactive') and reserved_winner_clear(current_map_poses,winner,loser,self.zones.zones,self.recovery['reserved_zones'],self.limits['fleet']['robot_separation_m'],self.limits['dynamic_obstacles']['robot_radius_m']):\n                    self.traffic[winner]=health_hold[winner]")
s=s.replace("            elif st=='YIELD_WAIT':\n                self.traffic[loser]=True", "            elif st=='YIELD_WAIT':\n                self.traffic[loser]=True\n                if self.recovery.get('proactive') and reserved_winner_clear(current_map_poses,winner,loser,self.zones.zones,self.recovery['reserved_zones'],self.limits['fleet']['robot_separation_m'],self.limits['dynamic_obstacles']['robot_radius_m']):\n                    self.traffic[winner]=health_hold[winner]")
s=s.replace("        ready={r for r in ROBOT_IDS", "        if early_zones and self.recovery is None and self.yield_probe is None and not self.yield_attempted:\n            self.yield_attempted.update(ROBOT_IDS)\n            self.record('PREENTRY_RESERVATION_REQUEST',{'zones':early_zones,'robot_poses':current_map_poses})\n            self._start_yield_probe(now,current_map_poses,goals,proactive=True,reserved_zones=early_zones)\n        ready={r for r in ROBOT_IDS")
p.write_text(s,encoding='utf-8',newline='\n')
# Only the experiment enables preentry reservations; baseline remains available.
p=root/'config/integration/sites/validation_zones.yaml';z=p.read_text(encoding='utf-8')+'\npreentry:\n  enabled: true\n  zones: [central_lane]\n'
(p.parent/'validation_preentry_zones.yaml').write_text(z,encoding='utf-8',newline='\n')
p=root/'config/integration/sites/validation_meeting.yaml';site=p.read_text(encoding='utf-8').replace('site_id: validation_meeting_passage','site_id: validation_preentry').replace('sites/validation_zones.yaml','sites/validation_preentry_zones.yaml')
(p.parent/'validation_preentry.yaml').write_text(site,encoding='utf-8',newline='\n')
p=root/'scripts/trial_corridor_meeting.py';s=p.read_text(encoding='utf-8')
s=s.replace('confirmed=set();success=False;error=None','confirmed=set();success=False;error=None;mission_start=None;first_recovery=None;completion_times={}')
s=s.replace("    for r,goal in [('robot_01'", "    mission_start=time.monotonic()\n    for r,goal in [('robot_01'")
s=s.replace("        recovery_seen=recovery_seen or bool(s.get('recovery'))", "        if s.get('recovery') and first_recovery is None:first_recovery=time.monotonic()-mission_start\n        recovery_seen=recovery_seen or bool(s.get('recovery'))")
s=s.replace("        if all(s.get('requests'", "        for r,rid in ids.items():\n            if s.get('requests',{}).get(rid,{}).get('state')=='SUCCEEDED':completion_times.setdefault(r,time.monotonic()-mission_start)\n        if all(s.get('requests'")
s=s.replace("report=dict(success=success,error=error,request_ids=ids", "report=dict(success=success,error=error,elapsed_s=time.monotonic()-mission_start if mission_start else None,first_recovery_s=first_recovery,completion_times_s=completion_times,request_ids=ids")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_preentry_corridors.py';p.write_text('''from cafe_autonomy.yield_policy import opposed_corridor_paths,reserved_winner_clear

def fixture():
    poses={'robot_01':(-2.,0.),'robot_02':(2.,0.)}
    goals={'robot_01':(3.,0.),'robot_02':(-3.,0.)}
    paths={r:[poses[r],goals[r]] for r in poses}
    return poses,goals,paths,{'lane':[-1.,1.,-.5,.5]}

def test_opposite_actual_paths_are_reserved_before_entry():
    p,g,paths,z=fixture();assert opposed_corridor_paths(p,g,paths,z)==['lane']
    paths['robot_01']=[(-2.,2.),(2.,2.)]
    assert not opposed_corridor_paths(p,g,paths,z)

def test_same_direction_inside_and_missing_path_use_normal_safe_policy():
    p,g,paths,z=fixture();p['robot_01']=(0.,0.)
    assert not opposed_corridor_paths(p,g,paths,z)
    p['robot_01']=(-2.,0.);g['robot_02']=(3.,0.)
    assert not opposed_corridor_paths(p,g,paths,z)
    g['robot_02']=(-3.,0.);paths['robot_02']=[]
    assert not opposed_corridor_paths(p,g,paths,z)

def test_reservation_never_overrides_close_robot_or_occupied_corridor():
    p,g,paths,z=fixture()
    assert reserved_winner_clear(p,'robot_01','robot_02',z,['lane'],.9,.33)
    p['robot_02']=(.8,0.)
    assert not reserved_winner_clear(p,'robot_01','robot_02',z,['lane'],.9,.33)
    p['robot_01']=(1.9,0.);p['robot_02']=(2.,0.)
    assert not reserved_winner_clear(p,'robot_01','robot_02',z,['lane'],.9,.33)
''',encoding='utf-8',newline='\n')
