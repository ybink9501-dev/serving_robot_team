from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
pkg=root/'ros_ws/src/cafe_autonomy/cafe_autonomy'
p=pkg/'policy.py';s=p.read_text(encoding='utf-8')
s=s.replace("            if owner not in inside:\n                owner=(inside or candidates or [None])[0]", "            if owner not in inside:\n                if inside:owner=inside[0]\n                elif owner not in candidates:owner=(candidates or [None])[0]")
p.write_text(s,encoding='utf-8',newline='\n')
p=pkg/'yield_policy.py';s=p.read_text(encoding='utf-8')
s=s.replace('                goal_tolerance):','                goal_tolerance, contact_clearance=0.0):')
s=s.replace("    if clearance < separation:\n        return None", """    initial=distance(points[0],peer)
    escaping=initial<separation
    if escaping:
        if initial<contact_clearance:return None
        recovered=False
        for a,b in zip(points,points[1:]):
            before=distance(a,peer);after=distance(b,peer)
            required=separation if recovered else before
            if segment_distance(peer,a,b)+1e-6<required:return None
            if not recovered and after+1e-6<before:return None
            recovered=recovered or after>=separation
        if not recovered:return None
    elif clearance<separation:return None""")
s=s.replace('return {"length_m": length, "peer_clearance_m": clearance}', 'return {"length_m": length, "peer_clearance_m": clearance, "escape_from_close_start":escaping,"initial_peer_clearance_m":initial}')
p.write_text(s,encoding='utf-8',newline='\n')
p=pkg/'fleet.py';s=p.read_text(encoding='utf-8')
start=s.index('    def _yield_plan_done(');end=s.index('    def tick(self):',start)
s=s[:start]+'''    def _yield_plan_done(self,generation,robot,candidate,here,peer,reply=None,reason=None,planner_id='ForwardPath'):
        probe=self.yield_probe
        if not probe or probe['generation']!=generation:return
        accepted=False
        if reply is not None:
            try:
                result=reply.result();path=result.result.path
                if result.status==GoalStatus.STATUS_SUCCEEDED and result.result.error_code==0:
                    points=[(p.pose.position.x,p.pose.position.y) for p in path.poses]
                    proof=assess_path(points,here,candidate,peer,
                        self.limits['fleet']['robot_separation_m'],self.limits['fleet']['robot_separation_m']/2,
                        self.limits['arrival']['xy_tolerance_m'],
                        contact_clearance=2*self.limits['dynamic_obstacles']['robot_radius_m'])
                    if proof:
                        accepted=True
                        probe['results'].append({'robot':robot,'pose':candidate[:3],
                            'rear_turn':candidate[3],'planner_id':planner_id,
                            'turn_rad':abs(math.atan2(math.sin(candidate[2]-here[2]),math.cos(candidate[2]-here[2]))),
                            'route_sha256':hashlib.sha256(json.dumps(points).encode()).hexdigest(),**proof})
                    else:reason='PATH_TOO_CLOSE_TO_PEER_OR_STALE'
                else:reason='NAV2_NO_VALID_PATH'
            except Exception as exc:reason='NAV2_PATH_ERROR: '+str(exc)
        if reason:probe['rejected'].append({'robot':robot,'pose':candidate[:3],'planner_id':planner_id,'reason':reason})
        probe['pending']-=1;probe['busy'].discard(robot)
        if accepted:probe['queues'][robot].clear()
        elif planner_id=='ForwardPath':probe['queues'][robot].insert(0,(candidate,'GridBased'))
        self._next_yield_candidate(generation,robot)
        if probe['pending']==0 and not probe['dispatching']:self._finish_yield_probe()

    def _yield_plan_response(self,f,generation,robot,candidate,here,peer,planner_id='ForwardPath'):
        probe=self.yield_probe
        if not probe or probe['generation']!=generation:return
        try:handle=f.result()
        except Exception as exc:
            self._yield_plan_done(generation,robot,candidate,here,peer,reason=str(exc),planner_id=planner_id);return
        if not handle or not handle.accepted:
            self._yield_plan_done(generation,robot,candidate,here,peer,reason='NAV2_PLAN_REJECTED',planner_id=planner_id);return
        probe['handles'].append(handle)
        handle.get_result_async().add_done_callback(
            lambda result:self._yield_plan_done(generation,robot,candidate,here,peer,reply=result,planner_id=planner_id))

    def _next_yield_candidate(self,generation,robot):
        probe=self.yield_probe
        if not probe or probe['generation']!=generation or robot in probe['busy'] or not probe['queues'][robot]:return
        candidate,planner=probe['queues'][robot].pop(0)
        here,peer=probe['contexts'][robot]
        client=self.yield_planners[robot]
        if not client.server_is_ready():
            probe['queues'][robot].clear();probe['rejected'].append({'robot':robot,'reason':'NAV2_PLANNER_UNAVAILABLE'});return
        goal=ComputePathToPose.Goal();goal.planner_id=planner;goal.use_start=False
        goal.goal.header.frame_id='map';goal.goal.header.stamp=self.get_clock().now().to_msg()
        goal.goal.pose.position.x=candidate[0];goal.goal.pose.position.y=candidate[1]
        goal.goal.pose.orientation.z=math.sin(candidate[2]/2);goal.goal.pose.orientation.w=math.cos(candidate[2]/2)
        probe['busy'].add(robot);probe['pending']+=1
        client.send_goal_async(goal).add_done_callback(
            lambda f:self._yield_plan_response(f,generation,robot,candidate,here,peer,planner))

    def _start_yield_probe(self,now,poses,goals):
        self.yield_generation+=1;generation=self.yield_generation
        probe={'generation':generation,'started':now,'pending':0,'results':[],
               'rejected':[],'handles':[],'robot_poses':dict(poses),
               'queues':{},'contexts':{},'busy':set(),'dispatching':True}
        self.yield_probe=probe
        separation=self.limits['fleet']['robot_separation_m'];margin=self.limits['fleet']['zone_approach_margin_m']
        for robot in ROBOT_IDS:
            peer=next(r for r in ROBOT_IDS if r!=robot);here=(*poses[robot],self.pose_yaw.get(robot,0.))
            candidates=candidate_poses(here,poses[peer],self.pose_history[robot],self.zones.zones,
                self.zone_config.get('no_go',{}),self.home_poses,goals.get(peer),separation,margin)
            probe['queues'][robot]=[(c,'ForwardPath') for c in sorted(candidates,key=lambda c:c[3])[:8]]
            probe['contexts'][robot]=(here,poses[peer])
        probe['deadline_s']=2*max(1,max(len(q) for q in probe['queues'].values()))*self.limits['dynamic_obstacles']['detour_plan_timeout_s']
        for robot in ROBOT_IDS:self._next_yield_candidate(generation,robot)
        probe['dispatching']=False
        self.record('YIELD_ROUTE_PROBE',{'candidates':sum(len(q) for q in probe['queues'].values())+probe['pending'],
                    'robot_poses':poses,'goals':goals,'sequential_per_robot':True})
        if probe['pending']==0:self._finish_yield_probe()

'''+s[end:]
s=s.replace("now-self.yield_probe['started']>self.limits['dynamic_obstacles']['detour_plan_timeout_s']", "now-self.yield_probe['started']>self.yield_probe.get('deadline_s',self.limits['dynamic_obstacles']['detour_plan_timeout_s'])")
p.write_text(s,encoding='utf-8',newline='\n')
(root/'tests/integration/test_corridor_arbitration.py').write_text('''from types import SimpleNamespace,MethodType
from rclpy.time import Time
from cafe_autonomy.policy import ZoneArbiter
from cafe_autonomy.yield_policy import assess_path
from cafe_autonomy.fleet import Fleet
import cafe_autonomy.fleet as module

def test_first_approaching_robot_keeps_grant_until_clear():
    arb=ZoneArbiter(zones={'lane':(0.,1.,0.,1.)})
    arb.update({'robot_01':(-2.,.5),'robot_02':(-.3,.5)})
    hold=arb.update({'robot_01':(-.2,.5),'robot_02':(-.3,.5)})
    assert arb.owners['lane']=='robot_02' and 'robot_01' in hold
    arb.update({'robot_01':(.2,.5),'robot_02':(-.3,.5)})
    assert arb.owners['lane']=='robot_01'  # actual occupant always wins

def test_close_robot_can_only_escape_monotonically_away():
    assert assess_path([(0.,0.),(-.5,0.),(-1.5,0.)],(0.,0.),(-1.5,0.),(.85,0.),.9,.1,.1,.66)['escape_from_close_start']
    assert assess_path([(0.,0.),(.05,0.),(-1.5,0.)],(0.,0.),(-1.5,0.),(.85,0.),.9,.1,.1,.66) is None
    assert assess_path([(0.,0.),(-1.5,0.)],(0.,0.),(-1.5,0.),(.5,0.),.9,.1,.1,.66) is None

def test_candidate_queries_do_not_preempt_each_other(monkeypatch):
    class Future:
        def add_done_callback(self,cb):self.cb=cb
        def result(self):return None
    class Client:
        def __init__(self):self.pending=[];self.sent=[]
        def server_is_ready(self):return True
        def send_goal_async(self,goal):
            assert not self.pending
            f=Future();self.pending.append(f);self.sent.append(goal.planner_id);return f
        def reject(self):
            f=self.pending.pop(0);f.cb(f)
    monkeypatch.setattr(module,'candidate_poses',lambda *a:[(-2.,-2.,0.,False),(-3.,-2.,0.,False)])
    clients={r:Client() for r in ('robot_01','robot_02')}
    m=SimpleNamespace(yield_generation=0,pose_yaw={},pose_history={r:[] for r in clients},
        zones=SimpleNamespace(zones={}),zone_config={},home_poses=[],yield_planners=clients,
        limits={'fleet':{'robot_separation_m':.9,'zone_approach_margin_m':.45},'dynamic_obstacles':{'detour_plan_timeout_s':5.}},
        get_clock=lambda:SimpleNamespace(now=lambda:Time()),record=lambda *a:None,finished=0)
    def finish():m.finished+=1;m.yield_probe=None
    m._finish_yield_probe=finish
    for name in ('_next_yield_candidate','_yield_plan_response','_yield_plan_done'):
        setattr(m,name,MethodType(getattr(Fleet,name),m))
    Fleet._start_yield_probe(m,0.,{'robot_01':(0.,0.),'robot_02':(2.,0.)},{})
    assert all(len(c.pending)==1 for c in clients.values())
    clients['robot_01'].reject()
    assert clients['robot_01'].sent==['ForwardPath','GridBased']
    assert len(clients['robot_02'].sent)==1
    for _ in range(10):
        for c in clients.values():
            if c.pending:c.reject()
    assert m.finished==1
''',encoding='utf-8')
print('Stable passage grants, verified close-start escape and sequential Nav2 yield probes implemented')
