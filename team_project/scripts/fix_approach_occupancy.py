from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
pkg=root/'ros_ws/src/cafe_autonomy/cafe_autonomy'
p=pkg/'waypoints.py'
with p.open('a',encoding='utf-8') as f:
    f.write('''

def available_approach(poses,name,side,own,peers,separation):
    """Keep explicit sides; auto selects a clear approach for either robot."""
    destination=poses[name]
    if 'approaches' not in destination:return side
    approaches=destination['approaches']
    if side!='auto':approaches={side:approaches[side]}
    if own is None:return None
    choices=[(key,p) for key,p in approaches.items()
             if all(distance((p['x'],p['y']),peer)>=separation for peer in peers)]
    return min(choices,key=lambda item:distance(own,(item[1]['x'],item[1]['y'])))[0] if choices else None
''')
p=pkg/'policy.py';s=p.read_text(encoding='utf-8');s=s.replace("    side:str='auto'","    side:str='auto'\n    assigned_side:str|None=None")
s=s.replace('def dispatch_next(self,available, kitchen_free=True):','def dispatch_next(self,available, kitchen_free=True, acceptable=None):')
s=s.replace("            self.queue.remove(rid); self.active[t.robot]=rid; t.state='ASSIGNED'", "            if acceptable is not None and not acceptable(t):continue\n            self.queue.remove(rid); self.active[t.robot]=rid; t.state='ASSIGNED'")
p.write_text(s,encoding='utf-8',newline='\n')
p=pkg/'fleet.py';s=p.read_text(encoding='utf-8')
s=s.replace('from .waypoints import read_waypoints, table_destinations','from .waypoints import read_waypoints, table_destinations, available_approach')
s=s.replace('        self.table_names=table_destinations(destinations)','        self.destinations=destinations\n        self.table_names=table_destinations(destinations)')
s=s.replace("                fingerprint=json.dumps({'robot_id':data.get('robot_id') or None,'table':table", """                side=data.get('side','auto')
                if table is not None and side!='auto' and side not in self.destinations[table].get('approaches',{}):
                    raise ValueError('Unknown destination approach '+str(side))
                fingerprint=json.dumps({'robot_id':data.get('robot_id') or None,'table':table""")
s=s.replace("        task=self.core.dispatch_next(ready,kitchen_free=not self.kitchen_busy())", """        def approach_ready(task):
            if task.table is None:return True
            chosen=available_approach(self.destinations,task.table,task.assigned_side or task.side,
                current_map_poses.get(task.robot),[p for r,p in current_map_poses.items() if r!=task.robot],
                self.limits['fleet']['robot_separation_m'])
            if chosen is None:return False
            task.assigned_side=chosen;return True
        task=self.core.dispatch_next(ready,kitchen_free=not self.kitchen_busy(),acceptable=approach_ready)""")
s=s.replace("'mode':task.mode,'side':task.side})", "'mode':task.mode,'side':task.assigned_side or task.side})")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'scripts/trial_human_flow.py';s=p.read_text(encoding='utf-8')
s=s.replace("    try:api('request',{'action':'CANCEL','request_id':rid})", "    try:\n        if not success:api('request',{'action':'CANCEL','request_id':rid})")
p.write_text(s,encoding='utf-8',newline='\n')
(root/'tests/integration/test_approach_occupancy.py').write_text('''from pathlib import Path
from cafe_autonomy.waypoints import read_waypoints,available_approach
from cafe_autonomy.policy import FleetCore

def test_other_robot_home_near_table04_south_selects_north_instead():
    points=read_waypoints(Path(__file__).resolve().parents[2]/'config/integration/waypoints.yaml')
    assert available_approach(points,'table_04','auto',(0.,0.),[(5.6,0.)],.9)=='top'
    assert available_approach(points,'table_04','bottom',(0.,0.),[(5.6,0.)],.9) is None

def test_unavailable_explicit_approach_stays_queued_without_active_goal():
    core=FleetCore();core.submit('order','table_04','robot_01',side='bottom')
    assert core.dispatch_next({'robot_01'},acceptable=lambda _:False) is None
    assert core.queue==['order'] and not core.active

def test_dispatch_preserves_assignment_independently_of_original_request_side():
    core=FleetCore();task,_=core.submit('order','table_04','robot_01')
    task.assigned_side='top'
    again,new=core.submit('order','table_04','robot_01')
    assert not new and again.assigned_side=='top' and again.side=='auto'
''',encoding='utf-8')
print('Fleet table approach occupancy and persisted side selection fixed')
