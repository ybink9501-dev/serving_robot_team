from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/corridor_priority.py';s=p.read_text(encoding='utf-8')
s=s.replace("    return min(math.dist(position[:2],p) for p in portals(bounds))", "    x,y=position[:2];x0,x1,y0,y1=bounds\n    return math.hypot(max(x0-x,0.,x-x1),max(y0-y,0.,y-y1))")
s=s.replace('def forward_entry_observed(position,heading,bounds,report,grid,recognition,half_angle):', 'def forward_entry_observed(position,heading,bounds,report,grid,recognition,half_angle,path=None):')
s=s.replace("    entry=min(portals(bounds),key=lambda p:math.dist(position[:2],p))", "    entry=entry_on_path(path or [],bounds)\n    if entry is None:entry=(min(bounds[1],max(bounds[0],position[0])),min(bounds[3],max(bounds[2],position[1])))")
s+='''

def entry_on_path(path,bounds):
    for a,b in zip(path,path[1:]):
        lo,hi=0.,1.
        for axis in (0,1):
            lower,upper=bounds[axis*2:axis*2+2];delta=b[axis]-a[axis]
            if abs(delta)<1e-9:
                if not lower<=a[axis]<=upper:hi=-1.;break
            else:
                t0,t1=sorted(((lower-a[axis])/delta,(upper-a[axis])/delta));lo=max(lo,t0);hi=min(hi,t1)
        if lo<=hi:return (a[0]+lo*(b[0]-a[0]),a[1]+lo*(b[1]-a[1]))
    return None
''';p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/yield_policy.py';s=p.read_text(encoding='utf-8')
a=s.index('    for name,b in zones.items():',s.index('def opposed_corridor_paths'));b=s.index('    return shared',a)
s=s[:a]+'''    for name,b in zones.items():
        if not all(any(segment_crosses_rectangle(a,c,b) for a,c in zip(paths[r],paths[r][1:])) for r in robots):continue
        # Opposing paths can cross either dimension of a map's traffic region.
        # No assumed world orientation or fixed corridor name is needed.
        for axis in (0,1):
            lower,upper=b[axis*2:axis*2+2];sides=[]
            for r in robots:
                p,g=poses[r][axis],goals[r][axis]
                side=-1 if p<lower else 1 if p>upper else 0
                if not side or not (g>upper if side<0 else g<lower):break
                sides.append(side)
            if len(sides)==2 and sides[0]!=sides[1]:shared.append(name);break
'''+s[b:];p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/fleet.py';s=p.read_text(encoding='utf-8')
s=s.replace("preentry=self.zone_config.get('preentry',{})\n        self.preentry_zones=preentry.get('zones',[]) if preentry.get('enabled',False) else []", "preentry=self.zone_config.get('preentry',{})\n        self.preentry_zones=preentry.get('zones',list(zone_map)) if preentry.get('enabled',True) else []")
s=s.replace("self.limits['dynamic_obstacles']['front_clear_half_angle_rad']):", "self.limits['dynamic_obstacles']['front_clear_half_angle_rad'],path=self.route_paths.get(winner,[])):")
s=s.replace("    def on_request(self,msg):\n        try:self.process(jparse(msg.data))", "    def enqueue_request(self,data,response=None):\n        # HTTP and ROS share one FIFO receipt order. Rejected/duplicate requests\n        # do not acquire a new accepted Task receipt sequence.\n        self.http_queue.put((data,response,time.time()))\n\n    def on_request(self,msg):\n        try:self.enqueue_request(jparse(msg.data))")
s=s.replace('    def process(self,data):','    def process(self,data,received_at=None):')
s=s.replace("                    if new:\n                        self.db.execute('INSERT INTO requests VALUES", "                    if new:\n                        if received_at is not None:task.received_at=received_at\n                        self.db.execute('INSERT INTO requests VALUES")
s=s.replace("            try:body,resq=self.http_queue.get_nowait()", "            try:body,resq,received_at=self.http_queue.get_nowait()")
s=s.replace("            resq.put(self.process(body))", "            reply=self.process(body,received_at=received_at)\n            if resq is not None:resq.put(reply)")
s=s.replace("parent.http_queue.put((payload,q))", "parent.enqueue_request(payload,q)")
s=s.replace("                    self.process({'action':'SUBMIT','request_id':'idle-home-'", "                    self.enqueue_request({'action':'SUBMIT','request_id':'idle-home-'")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_corridor_arrival_priority.py';s=p.read_text(encoding='utf-8')+'''

def test_corridor_gate_uses_actual_path_entry_for_either_map_axis():
    from cafe_autonomy.corridor_priority import entry_on_path,distance_to_portal
    from cafe_autonomy.yield_policy import opposed_corridor_paths
    z={'arbitrary-name':[10.,11.,20.,24.]}
    p={'robot_01':(9.5,22.),'robot_02':(11.5,22.)};g={'robot_01':(12.,22.),'robot_02':(9.,22.)}
    paths={r:[p[r],g[r]] for r in p}
    assert opposed_corridor_paths(p,g,paths,z)==['arbitrary-name']
    assert entry_on_path(paths['robot_01'],z['arbitrary-name'])==(10.,22.)
    assert distance_to_portal(p['robot_01'],z['arbitrary-name'])==.5

def test_ros_and_http_input_share_one_fifo_before_task_assignment():
    import queue
    from std_msgs.msg import String
    from cafe_autonomy.fleet import Fleet
    m=NS(http_queue=queue.Queue())
    from types import MethodType
    m.enqueue_request=MethodType(Fleet.enqueue_request,m)
    m.enqueue_request({'action':'SUBMIT','request_id':'http-first'})
    Fleet.on_request(m,String(data=json.dumps({'action':'SUBMIT','request_id':'ros-second'})))
    assert m.http_queue.get_nowait()[0]['request_id']=='http-first'
    assert m.http_queue.get_nowait()[0]['request_id']=='ros-second'
''';p.write_text(s,encoding='utf-8',newline='\n')
